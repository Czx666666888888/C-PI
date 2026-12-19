#!/usr/bin/env python3
"""Headless vision + latest-observation UART service; never commands motion."""
import argparse
import json
import logging
import os
import signal
import struct
import subprocess
import threading
import time
from pathlib import Path
from contextlib import nullcontext

from communication.protocol import (LOCALIZATION_AGE, LOCALIZATION_BLOCK, LOCALIZATION_RING,
                                    MAX_LOCALIZATION_TARGETS, RING_IDS_FLAG, Parser, TaskCode, Type, encode)

LOG = logging.getLogger('cpi')


class Observation:
    def __init__(self):
        self.lock = threading.Lock()
        self.value = (0, 0, 0, 0)
        self.stamp = 0.0

    def set(self, value, stamp):
        with self.lock:
            self.value, self.stamp = value, stamp

    def payload(self, now, max_age):
        with self.lock:
            value, stamp = self.value, self.stamp
        age = min(65535, max(0, int((now - stamp) * 1000)))
        if not value[1] or age > max_age:
            value = (0, 0, 0, 0)
        return struct.pack('<BBhhH', *value, age)


class QRObservation:
    def __init__(self):
        self.lock = threading.Lock()
        self.text = None
        self.stamp = 0.0

    def set(self, text, stamp):
        with self.lock:
            self.text, self.stamp = text, stamp

    def payload(self, now, max_age):
        with self.lock:
            text, stamp = self.text, self.stamp
        age = min(65535, max(0, int((now - stamp) * 1000)))
        if not text or age > max_age:
            return struct.pack('<BH', 0, age)
        return struct.pack('<BH', 1, age) + text.encode('utf-8')


class LocalizationObservation:
    def __init__(self):
        self.lock = threading.Lock()
        self.stamp = None
        self.targets = b'\0\0'

    def set(self, blocks, rings, stamp, digits=()):
        blocks = blocks[:MAX_LOCALIZATION_TARGETS]
        rings = rings[:MAX_LOCALIZATION_TARGETS]
        labels = 0
        if not blocks and 0 < len(rings) <= 2 and len(digits) == len(rings):
            labels = sum(d << (2*i) for i, d in enumerate(digits))
        data = bytes((len(blocks), len(rings) | (RING_IDS_FLAG if labels else 0)))
        data += b''.join(LOCALIZATION_BLOCK.pack(*block) for block in blocks)
        data += b''.join(LOCALIZATION_RING.pack(*ring) for ring in rings)
        if labels:
            data += bytes((labels,))
        with self.lock:
            self.targets, self.stamp = data, stamp

    def clear(self):
        self.set((), (), None)

    def payload(self, now, max_age):
        with self.lock:
            targets, stamp = self.targets, self.stamp
        age = min(65535, max(0, int((now-stamp)*1000))) if stamp is not None else 65535
        return LOCALIZATION_AGE.pack(age) + (targets if age < 65535 and age <= max_age else b'\0\0')


class SerialTasks:
    def __init__(self):
        self.lock = threading.Lock()
        self.active = TaskCode.STOP
        self.revision = 0
        self.started_at = 0.0

    def snapshot(self):
        with self.lock:
            return self.active, self.revision, self.started_at

    def command(self, code, allowed, clear_results, *, restart_block=False):
        try:
            task = TaskCode(code)
        except ValueError:
            return 1
        if task not in allowed:
            return 2
        with self.lock:
            if task != self.active or (restart_block and task == TaskCode.BLOCK):
                self.active = task
                self.revision += 1
                self.started_at = time.monotonic()
                clear_results()
        return 0


def block_candidates(blocks, shape):
    """Keep all classified blocks for the C board, in camera coordinates."""
    from vision.detector import COLORS, GRIPPER_CX, GRIPPER_CY
    height, width = shape[:2]
    candidates = []
    for block in blocks:
        color = block['color']
        if color not in COLORS:
            continue
        x, y, w, h = block['box']
        # Retain the tracker's black-background rejection in full-frame mode.
        if color == 'Black' and (x <= 0 or y <= 0 or x+w >= width or y+h >= height):
            continue
        candidates.append(block)
    if len(candidates) <= MAX_LOCALIZATION_TARGETS:
        return candidates

    # Only overflow needs ranking. Use the same rounded wire pixels as the
    # controller and reserve one place per colour before filling spare slots.
    def distance(b):
        dx = round(b['dx']) - (width//2 - GRIPPER_CX)
        dy = round(b['dy']) - (GRIPPER_CY - height//2)
        return dx*dx + dy*dy

    nearest, extra = {}, []
    for block in sorted(candidates, key=distance):
        if block['color'] in nearest:
            extra.append(block)
        else:
            nearest[block['color']] = block
    free = MAX_LOCALIZATION_TARGETS - len(nearest)
    # Never turn a tie into a unique closest block by truncating its peer.
    omitted = {b['color'] for b in extra[free:]
               if distance(b) == distance(nearest[b['color']])}
    return [b for b in [*nearest.values(), *extra[:free]] if b['color'] not in omitted]


def camera_worker(config, observation, stop, preview=False, qr_observation=None,
                  position_observation=None, tasks=None, *, block_debug=False):
    # V4L2 otherwise blocks a task switch for ten seconds on a stalled USB stream.
    os.environ.setdefault('OPENCV_VIDEOIO_V4L_SELECT_TIMEOUT', '2')
    import cv2
    from vision.capture import CameraReadError, LatestCapture, reconnect_qr
    from vision.detector import COLORS, detect, detect_rings
    from vision.localization import BlockTracker, Localization
    from vision.stability import StableValue
    from vision.qr import QRDetector
    from vision.ring_digits import ring_digit
    stable_qr = StableValue(config.get('qr_stable_frames', 2))

    qr_detector = QRDetector() if not block_debug and config.get('qr_enabled', True) else None
    standalone_task = TaskCode.BLOCK if block_debug else None
    cv2.setNumThreads(2)
    cap = None
    capture = None
    primary_camera = config['camera']
    qr_camera = config.get('qr_camera') or primary_camera
    switch_camera = tasks is not None and qr_camera != primary_camera
    qr_rates = (30, 25, 15)
    qr_rate_index = 0
    qr_failures = qr_resets = 0
    qr_revision = None
    next_reset = 0.0
    active_camera = None
    camera_frame = 0
    dropped_frames = 0
    report = 0
    count = 0
    last_qr = None
    previous_block = None
    last_revision = None
    tracker = None
    scan_count = 0
    snapshot_due = 0
    snapshot_path = config.get('snapshot_path')
    video_path = config.get('video_path')
    destination = Path(snapshot_path) if snapshot_path else None
    jpeg_options = ([cv2.IMWRITE_JPEG_QUALITY, config.get('snapshot_jpeg_quality', 80)]
                    if destination and destination.suffix.lower() in ('.jpg', '.jpeg') else [])
    temporary = destination.with_name(destination.stem + '.tmp' + destination.suffix) if destination else None
    result_path = destination.with_suffix('.json') if destination and destination.suffix.lower() != '.json' else None
    result_temporary = result_path.with_suffix('.json.tmp') if result_path else None
    workers = None
    # A single mask usually has too few candidates to justify worker IPC.
    worker_count = 0 if config.get('target_color') else config.get('block_workers', 0)
    first_stamp = time.monotonic()

    def camera_for(task):
        return qr_camera if task == TaskCode.QR else primary_camera

    def release_camera():
        nonlocal cap, capture
        if capture is not None:
            if not capture.close():
                LOG.error('camera read is still blocked; waiting before reopening')
                while capture.thread.is_alive() and not stop.wait(.2):
                    pass
        elif cap is not None:
            cap.release()
        cap = capture = None

    try:
        while not stop.is_set():
            task, revision, _ = tasks.snapshot() if tasks is not None else (standalone_task, 0, 0)
            device = camera_for(task)
            dedicated_qr = switch_camera and task == TaskCode.QR
            if revision != qr_revision:
                qr_revision = revision
                qr_rate_index = qr_failures = qr_resets = 0
            try:
                if worker_count and workers is None and tasks is not None:
                    from vision.block_workers import BlockWorkers
                    workers = BlockWorkers(worker_count)
                if capture is not None and active_camera != device:
                    release_camera()
                    if stop.is_set():
                        break
                    snapshot_due = 0
                    if result_path:
                        result_path.unlink(missing_ok=True)
                if cap is None:
                    if not dedicated_qr and config.get('lock_video_fps', False):
                        try:
                            subprocess.run(['v4l2-ctl', '-d', device, '-c',
                                            'exposure_dynamic_framerate=0'],
                                           capture_output=True, check=True, timeout=2)
                        except (OSError, subprocess.SubprocessError) as error:
                            LOG.warning('could not fix camera frame rate: %s', error)
                    cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
                    if not cap.isOpened():
                        raise RuntimeError('open failed')
                    # The dedicated 058f:5608 only advertises uncompressed YUYV.
                    fmt = 'YUYV' if dedicated_qr else 'MJPG'
                    fps = qr_rates[qr_rate_index] if dedicated_qr else 30
                    fourcc = cv2.VideoWriter_fourcc(*fmt)
                    cap.set(cv2.CAP_PROP_FOURCC, fourcc)
                    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                    cap.set(cv2.CAP_PROP_FPS, fps)
                    cap.set(cv2.CAP_PROP_BUFFERSIZE, 3 if dedicated_qr else 1)
                    if video_path and not dedicated_qr and int(cap.get(cv2.CAP_PROP_FOURCC)) == fourcc:
                        cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)
                    capture = LatestCapture(cap, video_path)
                    active_camera = device
                    camera_frame = 0
                    LOG.info('camera opened %s (task %s), requested %s %d fps', device, task, fmt, fps)
                if switch_camera:
                    sample = capture.next(camera_frame, stop,
                                          interrupt=lambda: camera_for(tasks.snapshot()[0]) != device)
                else:
                    sample = capture.next(camera_frame, stop)
                if sample is None:
                    if switch_camera and not stop.is_set():
                        continue
                    break
                number, frame, stamp, captured_at = sample
                dropped_frames += number - camera_frame - 1
                camera_frame = number
                task, revision, started_at = tasks.snapshot() if tasks is not None else (standalone_task, 0, 0)
                if active_camera != camera_for(task) or stamp < started_at:
                    continue
                if frame.ndim != 3:
                    frame = cv2.imdecode(frame.reshape(-1), cv2.IMREAD_COLOR)
                    if frame is None:
                        raise RuntimeError('invalid camera JPEG')
                if frame.shape[:2] != (480, 640):
                    raise RuntimeError('camera must deliver 640x480 for existing reference')
                qr_failures = 0
                if dedicated_qr and camera_frame == 1:
                    LOG.info('QR camera first frame received at requested %d fps', fps)
                if revision != last_revision:
                    stable_qr.reset()
                    last_qr = None
                    previous_block = None
                    scan_count = 0
                    last_revision = revision
                    tracker = (BlockTracker() if task == TaskCode.BLOCK and tasks is not None
                               and config.get('xy_block_tracking') else None)
                printed_only = config.get('printed_rings_only', True)
                if worker_count and task == TaskCode.BLOCK and not (tracker and tracker.anchor):
                    from vision.block_workers import BlockWorkers, ParallelLocalization
                    if workers is None:
                        workers = BlockWorkers(worker_count)
                    localization = ParallelLocalization(frame.shape, workers, printed_only=printed_only)
                else:
                    localization = Localization(frame.shape, printed_only=printed_only)
                settings = config.get('color_detection')
                value, positions = (0, 0, 0, 0), {}
                if task in (None, TaskCode.BLOCK):
                    value, positions, annotated = detect(frame, config['target_color'], settings,
                                                         localization=localization, scan_printed=task is None,
                                                         use_localized_blocks=True, previous_block=previous_block,
                                                         tracker=tracker)
                    previous_block = localization.targets['block']
                elif task == TaskCode.RING:
                    annotated = detect_rings(frame, settings, localization)
                else:
                    annotated = frame.copy()
                result = localization.result()
                scan_qr = (task in (None, TaskCode.QR) and qr_detector is not None and qr_observation is not None
                           and scan_count % config.get('qr_every_frames', 1) == 0)
                scan_count += 1
                if scan_qr:
                    text, points = qr_detector.detect(frame)
                    confirmed = stable_qr.update(text)
                    if points is not None:
                        cv2.polylines(annotated, [points.astype('int32').reshape(-1, 2)], True, (0,255,0), 2)
                with (tasks.lock if tasks is not None else nullcontext()):
                    if tasks is not None and tasks.revision != revision:
                        continue  # A frame from the previous task must not publish results.
                    if task in (None, TaskCode.BLOCK):
                        observation.set(value, stamp)
                    if position_observation is not None and task in (None, TaskCode.BLOCK, TaskCode.RING):
                        blocks = result['blocks'] if task != TaskCode.RING else []
                        if task == TaskCode.BLOCK and tracker is None:
                            blocks = block_candidates(blocks, frame.shape)
                        # The controller owns lock continuity and the empty-frame timer.
                        rings = result['rings'] if task != TaskCode.BLOCK else []
                        digits = []
                        if task == TaskCode.RING and 0 < len(rings) <= 2:
                            digits = [ring_digit(frame, r) for r in rings]
                        position_observation.set(
                            [(COLORS.get(b['color'], 7 if b['color'] == 'White' else 0),
                              round(b['dx']), round(b['dy'])) for b in blocks],
                            [(round(r['dx']), round(r['dy'])) for r in rings], stamp, digits)
                    if scan_qr:
                        qr_observation.set(confirmed, stamp)
                        if confirmed and confirmed != last_qr:
                            LOG.info('QR confirmed: %r', confirmed)
                        last_qr = confirmed
                count += 1
                if stamp - report >= config['log_seconds']:
                    LOG.info('vision frames=%d fps=%.1f positions=%s selected=%s qr=%r',
                             count, count/max(.001, stamp-first_stamp), positions, value, last_qr)
                    report = stamp
                cv2.putText(annotated, f'Color ID: {value[0]}' if value[1] else 'Color ID: -',
                            (10, 22), cv2.FONT_HERSHEY_SIMPLEX, .55, (0,255,255), 1)
                if last_qr:
                    cv2.putText(annotated, 'QR: ' + last_qr[:60], (10, 45), cv2.FONT_HERSHEY_SIMPLEX, .55, (0,255,0), 1)
                if destination and stamp >= snapshot_due:
                    try:
                        destination.parent.mkdir(parents=True, exist_ok=True)
                        if not cv2.imwrite(str(temporary), annotated, jpeg_options):
                            raise OSError('image encode failed')
                        temporary.replace(destination)
                        if result_path:
                            published = time.time()
                            result.update(qr=last_qr, selected_color=value[0] if value[1] else None, task_code=task,
                                          camera_device=device,
                                          block_debug=block_debug, locked_color=(tracker.anchor['color'] if tracker and tracker.locked else None),
                                          frame=count, camera_frame=camera_frame, captured_at=captured_at,
                                          preview_id=str(destination.stat().st_mtime_ns),
                                          published_at=published, dropped_frames=dropped_frames,
                                          processing_ms=round((published-captured_at)*1000, 1))
                            result_temporary.write_text(json.dumps(result), encoding='utf-8')
                            result_temporary.replace(result_path)
                    except (OSError, cv2.error) as exc:
                        LOG.warning('snapshot unavailable: %s', exc)
                    snapshot_due = stamp + config.get('snapshot_seconds', 1.0)
                if preview:
                    cv2.imshow('C-PI', annotated)
                    if cv2.waitKey(1) & 0xFF in (27, ord('q')):
                        stop.set()
            except Exception as exc:
                with (tasks.lock if tasks is not None else nullcontext()):
                    observation.set((0, 0, 0, 0), time.monotonic())
                    if position_observation is not None:
                        position_observation.clear()
                if worker_count and (workers is None or (capture is not None and task == TaskCode.BLOCK)):
                    if workers is not None:
                        workers.close()
                        workers = None
                    worker_count = 0
                    LOG.warning('falling back to serial contour fitting')
                stable_qr.reset()
                previous_block = None
                last_qr = None
                if result_path:
                    try:
                        result_path.unlink(missing_ok=True)
                    except OSError as error:
                        LOG.warning('could not clear preview results: %s', error)
                if qr_observation is not None:
                    qr_observation.set(None, time.monotonic())
                LOG.warning('camera unavailable %s: %s; retrying', device, exc)
                release_camera()
                if dedicated_qr:
                    qr_rate_index = (qr_rate_index + 1) % len(qr_rates)
                    qr_failures = qr_failures + 1 if isinstance(exc, CameraReadError) else 0
                    if (qr_failures >= len(qr_rates) and qr_resets < 2
                            and time.monotonic() >= next_reset and not stop.is_set()
                            and tasks.snapshot()[:2] == (TaskCode.QR, qr_revision)):
                        qr_failures = qr_rate_index = 0
                        qr_resets += 1
                        next_reset = time.monotonic() + 30
                        LOG.warning('QR read failures: USB reconnect attempt %d/2', qr_resets)
                        try:
                            reconnect_qr(device)
                            LOG.info('QR USB reauthorized, waiting for fresh frames')
                        except (OSError, ValueError, subprocess.SubprocessError) as error:
                            LOG.error('QR USB reconnect failed: %s', error)
                    if destination:
                        try:
                            destination.unlink(missing_ok=True)
                        except OSError as error:
                            LOG.warning('could not clear stale QR preview: %s', error)
                stop.wait(min(.2, config['retry_seconds']) if dedicated_qr else config['retry_seconds'])
    finally:
        if workers is not None:
            workers.close()
        if capture is not None:
            if not capture.close():
                LOG.error('camera read did not return before exit')
        elif cap is not None:
            cap.release()
        if preview:
            cv2.destroyAllWindows()
        LOG.info('camera released')


class CoordinateSender:
    """Read both packets under the publication lock. Never repeat a valid sample."""
    def __init__(self, hz):
        self.interval = 1.0 / hz
        self.reset()

    def reset(self):
        self.due = 0
        self.last = None

    def packets(self, now, task, observation, positions, max_age):
        if now < self.due or task not in (TaskCode.BLOCK, TaskCode.RING):
            return []
        stamp = observation.stamp if task == TaskCode.BLOCK else positions.stamp
        stale = stamp is None or int((now - stamp) * 1000) > max_age
        if stamp == self.last and not stale:
            return []
        self.last = stamp
        self.due = now + (.1 if stale else self.interval)
        packets = []
        if task == TaskCode.BLOCK:
            packets.append((Type.TARGET, observation.payload(now, max_age)))
        if positions is not None:
            packets.append((Type.LOCALIZATION, positions.payload(now, max_age)))
        return packets


def run(config, mode, stop, duration=0, preview=False):
    observation = Observation()
    qr_observation = QRObservation()
    position_observation = LocalizationObservation()
    uses_serial = mode in ('combined', 'simulate')
    send_positions = uses_serial and config.get('localization_serial_enabled', True)
    tasks = SerialTasks() if uses_serial else None
    allowed = {TaskCode.STOP, TaskCode.BLOCK}
    if config.get('qr_enabled', True):
        allowed.add(TaskCode.QR)
    if send_positions:
        allowed.add(TaskCode.RING)

    def clear_results():
        stamp = time.monotonic()
        observation.set((0, 0, 0, 0), stamp)
        qr_observation.set(None, stamp)
        position_observation.clear()

    def write_frame(kind, payload):
        nonlocal seq
        frame = encode(kind, seq, payload)
        if port.out_waiting > 512:
            raise OSError('serial output backlog; dropping stale output')
        if port.write(frame) != len(frame):
            raise OSError('short write')
        seq = (seq + 1) & 0xFFFF

    start = time.monotonic()
    worker = None
    if mode != 'simulate':
        worker = threading.Thread(target=camera_worker, args=(config, observation, stop, preview,
                                  qr_observation, position_observation if send_positions else None, tasks),
                                  kwargs={'block_debug': mode == 'block-debug'}, daemon=True)
        worker.start()
    port = None
    parser = Parser()
    seq = 0
    coordinates = CoordinateSender(config.get('coordinate_hz', 30))
    retry = heartbeat_due = qr_due = report = start
    tx_target = tx_heartbeat = tx_position = rx = 0
    last_sent_qr = b''
    try:
        while not stop.is_set():
            now = time.monotonic()
            if duration and now - start >= duration:
                break
            if uses_serial and port is None and now >= retry:
                retry = now + config['retry_seconds']
                try:
                    import serial
                    port = serial.Serial(config['serial_device'], config['baud'], timeout=0,
                                         write_timeout=0.05, exclusive=True)
                    parser = Parser()
                    last_sent_qr = b''
                    qr_due = now
                    LOG.info('serial connected %s 115200/8N1', config['serial_device'])
                except (OSError, ImportError) as exc:
                    LOG.warning('serial unavailable: %s', exc)
            if port is not None:
                try:
                    for kind, received_seq, payload in parser.feed(port.read(1024)):
                        rx += 1
                        if kind == Type.TARGET_ACK:
                            LOG.info('TARGET_ACK frame_seq=%d target_seq=%d result=%d', received_seq,
                                     *struct.unpack('<HB', payload))
                        elif kind == Type.STATUS:
                            LOG.info('STATUS frame_seq=%d state=%d flags=%d error=%d', received_seq,
                                     *struct.unpack('<BHH', payload))
                        elif kind == Type.TASK_CONTROL:
                            _, old_revision, _ = tasks.snapshot()
                            status = tasks.command(payload[0], allowed, clear_results,
                                                   restart_block=config.get('xy_block_tracking', False))
                            active_task, revision, _ = tasks.snapshot()
                            if revision != old_revision:
                                coordinates.reset()
                                qr_due = now
                                last_sent_qr = b''
                            write_frame(Type.TASK_ACK, struct.pack('<HBBB', received_seq, payload[0], active_task, status))
                            LOG.info('task command=%d active=%d status=%d', payload[0], active_task, status)
                    active_task, _, _ = tasks.snapshot()
                    if mode == 'simulate':
                        if active_task == TaskCode.QR:
                            qr_observation.set('123+321', now)
                        elif active_task == TaskCode.BLOCK:
                            observation.set((1, 1, 30, -15), now)
                            position_observation.set(((3, -44, 26), (6, 65, -31)), (), now)
                        elif active_task == TaskCode.RING:
                            position_observation.set((), ((17, -82),), now)
                    outgoing = [(Type.HEARTBEAT, heartbeat_due, .5)]
                    with tasks.lock:
                        packets = coordinates.packets(time.monotonic(), active_task, observation,
                                                      position_observation if send_positions else None,
                                                      config['max_age_ms'])
                    for kind, payload in packets:
                        write_frame(kind, payload)
                        if kind == Type.TARGET:
                            tx_target += 1
                        else:
                            tx_position += 1
                    if active_task == TaskCode.QR:
                        qr_payload = qr_observation.payload(now, config.get('qr_max_age_ms', 1500))
                        due = now if qr_payload[3:] != last_sent_qr else qr_due
                        outgoing.append((Type.QR_RESULT, due, config.get('qr_interval_seconds', 0.2)))
                    for kind, due, interval in outgoing:
                        if now < due:
                            continue
                        if kind == Type.QR_RESULT:
                            payload = qr_payload
                            qr_due = now + interval
                        else:
                            payload = struct.pack('<I', int((now - start) * 1000) & 0xFFFFFFFF)
                            heartbeat_due = now + interval
                        write_frame(kind, payload)
                        if kind == Type.HEARTBEAT:
                            tx_heartbeat += 1
                        else:
                            last_sent_qr = payload[3:]
                except OSError as exc:
                    LOG.warning('serial lost: %s', exc)
                    port.close()
                    port = None
                    tasks.command(TaskCode.STOP, allowed, clear_results)
                    retry = now + config['retry_seconds']
            if uses_serial and now >= report:
                LOG.info('state serial=%s TARGET=%d HEARTBEAT=%d LOCALIZATION=%d RX=%d crc_or_header_errors=%d target=%s',
                         'connected' if port else 'offline', tx_target, tx_heartbeat, tx_position, rx, parser.errors,
                         struct.unpack('<BBhhH', observation.payload(now, config['max_age_ms'])))
                report = now + config['log_seconds']
            stop.wait(.002 if port is not None else .005)
    finally:
        stop.set()
        if port is not None:
            port.close()
        if worker:
            worker.join(timeout=4)
            if worker.is_alive():
                LOG.error('camera read did not return; process exit releases device')
        LOG.info('stopped; serial released' if uses_serial else 'recognition stopped')


def main(vision_only=False):
    parser = argparse.ArgumentParser(description='Camera color and QR recognition' if vision_only else __doc__)
    parser.add_argument('--config', default=str(Path(__file__).parent / 'config/default.json'))
    modes = ['vision', 'block-debug'] if vision_only else ['combined', 'simulate', 'vision', 'block-debug']
    parser.add_argument('--mode', choices=modes, default='vision' if vision_only else 'combined',
                        help='block-debug starts block recognition without a controller')
    if not vision_only:
        parser.add_argument('--serial-device')
    parser.add_argument('--camera', help='Camera for blocks and rings')
    parser.add_argument('--qr-camera', help='Camera used while controller task 1 is active')
    parser.add_argument('--target-color', choices=['Red', 'Yellow', 'Blue', 'Green', 'Black', 'Light Blue'])
    parser.add_argument('--preview', action='store_true', help='Optional local desktop window')
    parser.add_argument('--snapshot', help='Save latest annotated image once per second')
    parser.add_argument('--duration', type=float, default=0)
    args = parser.parse_args()
    config = json.loads(Path(args.config).read_text())
    if args.snapshot:
        config['snapshot_path'] = str(Path(args.snapshot).resolve())
    for key in ('serial_device', 'camera', 'qr_camera', 'target_color'):
        if getattr(args, key, None) is not None:
            config[key] = getattr(args, key)
    if config.get('block_workers', 0) not in range(5) or not 1 <= config.get('coordinate_hz', 30) <= 30:
        parser.error('Expected 0-4 block workers and 1-30 Hz coordinates')
    if config['baud'] != 115200 or config['retry_seconds'] < .1 or config['max_age_ms'] <= 0 or config['log_seconds'] <= 0:
        parser.error('Invalid UART/timing configuration')
    if (config.get('stable_frames', 3) < 1 or config.get('stable_tolerance_px', 35) < 0 or config.get('qr_stable_frames', 2) < 1
            or config.get('qr_every_frames', 1) < 1 or config.get('qr_interval_seconds', .2) < .1
            or config.get('qr_max_age_ms', 1500) <= 0):
        parser.error('Invalid detection/QR timing configuration')
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(message)s')
    stop = threading.Event()
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda *_: stop.set())
    run(config, args.mode, stop, args.duration, args.preview)


if __name__ == '__main__':
    main()
