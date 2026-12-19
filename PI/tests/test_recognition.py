"""Synthetic checks; field accuracy requires labeled camera samples."""
import json
import struct
import threading
import tempfile
import time
from pathlib import Path
from unittest.mock import patch
from main import block_candidates, camera_worker, run, LocalizationObservation, Observation, SerialTasks
import unittest
import cv2
import numpy as np
from main import QRObservation
from vision.detector import detect, COLORS
from vision.capture import CameraReadError
from vision.qr import QRDetector
from vision.stability import PositionAverager, StableValue
from communication.protocol import Parser, TaskCode, Type, encode, crc16

class RecognitionTests(unittest.TestCase):
    def test_qr_usb_recovery_only_after_consecutive_failed_reads(self):
        stop, tasks = threading.Event(), SerialTasks()
        tasks.command(TaskCode.QR, {TaskCode.QR}, lambda: None)
        device = '/dev/v4l/by-id/usb-058f_USB_2.0_Camera-video-index0'
        config = dict(camera='primary', qr_camera=device, target_color=None, log_seconds=5,
                      retry_seconds=.001)
        def samples():
            for _ in range(2):
                yield CameraReadError('read failed')
            yield 1, np.zeros((480, 640, 3), np.uint8), time.monotonic(), time.time()
            for _ in range(2):
                yield CameraReadError('read failed')
            reconnect.assert_not_called()
            yield CameraReadError('read failed')
            reconnect.assert_called_once_with(device)
            for _ in range(3):
                yield CameraReadError('read failed')
            stop.set()
            yield None
        with (patch('cv2.VideoCapture'), patch('vision.capture.LatestCapture') as capture,
              patch('vision.capture.reconnect_qr', side_effect=PermissionError) as reconnect):
            capture.return_value.next.side_effect = samples()
            camera_worker(config, Observation(), stop, qr_observation=QRObservation(), tasks=tasks)
            reconnect.assert_called_once_with(device)

    def test_dedicated_qr_reopens_yuyv_and_requires_fresh_confirmation(self):
        stop, tasks, qr = threading.Event(), SerialTasks(), QRObservation()
        tasks.command(TaskCode.QR, {TaskCode.QR}, lambda: None)
        image = np.zeros((480, 640, 3), np.uint8)
        def sample():
            for attempt in range(3):
                yield 1, image, time.monotonic(), time.time()
                self.assertIsNone(qr.text)
                if attempt < 2:
                    yield RuntimeError('read failed')
            yield 2, image, time.monotonic(), time.time()
            stop.set()
            yield None
        config = dict(camera='primary', qr_camera='qr', target_color=None, log_seconds=5,
                      retry_seconds=.001, lock_video_fps=True, qr_stable_frames=2)
        with (patch('cv2.VideoCapture') as video, patch('vision.capture.LatestCapture') as capture,
              patch('vision.qr.QRDetector') as detector, patch('main.subprocess.run') as controls):
            detector.return_value.detect.return_value = ('156+123', None)
            capture.return_value.next.side_effect = sample()
            camera_worker(config, Observation(), stop, qr_observation=qr, tasks=tasks)
            controls.assert_not_called()
            settings = [call.args for call in video.return_value.set.call_args_list]
            self.assertEqual([v for k, v in settings if k == cv2.CAP_PROP_FPS], [30, 25, 15])
            self.assertEqual([v for k, v in settings if k == cv2.CAP_PROP_FOURCC],
                             [cv2.VideoWriter_fourcc(*'YUYV')] * 3)
            self.assertEqual(qr.text, '156+123')

    def test_departure_qr_then_stop_restores_primary_camera(self):
        tasks, stop = SerialTasks(), threading.Event()
        allowed = {TaskCode.STOP, TaskCode.QR}
        commands = iter([TaskCode.QR, TaskCode.STOP, None])
        def next_frame(previous, event, interrupt):
            command = next(commands)
            if command is None:
                event.set()
                return None
            self.assertEqual(tasks.command(command, allowed, lambda: None), 0)
            self.assertTrue(interrupt())
            return None
        with patch('cv2.VideoCapture') as video, patch('vision.capture.LatestCapture') as capture:
            capture.return_value.next.side_effect = next_frame
            config = dict(camera='material', qr_camera='qr', target_color=None, log_seconds=5)
            camera_worker(config, Observation(), stop, qr_observation=QRObservation(), tasks=tasks)
            self.assertEqual([call.args[0] for call in video.call_args_list], ['material', 'qr', 'material'])
            self.assertEqual(capture.return_value.close.call_count, 3)

    def test_six_colors(self):
        hues = {'Red': (0,255,255), 'Yellow': (27,255,255),
                'Blue': (115,255,255), 'Green': (60,255,255),
                'Black': (0,0,20), 'Light Blue': (106,86,255)}
        for name, hsv in hues.items():
            image = np.full((480,640,3), 255, np.uint8)
            bgr = cv2.cvtColor(np.uint8([[hsv]]), cv2.COLOR_HSV2BGR)[0,0]
            image[255:296,300:341] = bgr
            before = image.copy()
            result, _, _ = detect(image, name)
            self.assertEqual(result, (COLORS[name],1,30,-15), name)
            self.assertTrue(np.array_equal(image, before))

    def test_noise_and_black_background(self):
        for background in (0,255):
            image = np.full((480,640,3), background, np.uint8)
            self.assertEqual(detect(image)[0], (0,0,0,0))
        image[10:15,10:15] = (0,0,255)
        self.assertEqual(detect(image)[0], (0,0,0,0))

    def test_stability_loss_change_and_jump(self):
        gate = StableValue(3, 10)
        self.assertIsNone(gate.update((1,1,5,5)))
        self.assertIsNone(gate.update((1,1,7,5)))
        self.assertEqual(gate.update((1,1,8,5)), (1,1,7,5))
        self.assertIsNone(gate.update((1,1,80,5)))
        self.assertIsNone(gate.update((2,1,80,5)))
        self.assertIsNone(gate.update((0,0,0,0)))
        self.assertIsNone(gate.update((1,1,8,5)))

    def test_multiple_targets_follow_position_through_order_changes(self):
        gate = PositionAverager(3, 10)
        self.assertEqual(gate.update([('Blue', -30, 9), ('Blue', 60, -22)]), [])
        self.assertEqual(gate.update([('Blue', 62, -19), ('Blue', -28, 12)]), [])
        self.assertEqual(gate.update([('Blue', 64, -16), ('Blue', -26, 15)]),
                         [('Blue', 62, -19), ('Blue', -28, 12)])
        self.assertEqual(gate.update([]), [])
        self.assertEqual(gate.update([('Blue', -26, 15)]), [])

    def test_position_averager_requires_three_mutually_close_positions(self):
        gate = PositionAverager(3, 10)
        for x in (0, 8, 16):
            self.assertEqual(gate.update([(None, x, -20)]), [])
        self.assertEqual(gate.update([(None, 19, -22)]), [])
        self.assertEqual(gate.update([(None, 22, -24)]), [(None, 19, -22)])

    def test_match_qr_defaults(self):
        config = json.loads((Path(__file__).resolve().parents[1] / 'config/default.json').read_text(encoding='utf8'))
        self.assertEqual(config['qr_every_frames'], 1)
        self.assertEqual(config['qr_stable_frames'], 2)
        self.assertEqual(config['qr_interval_seconds'], .2)
        gate = StableValue(config['qr_stable_frames'])
        code = '156+123+516+231'
        for value in (code, None, code, '234+312+423+213', code):
            self.assertIsNone(gate.update(value))
        self.assertEqual(gate.update(code), code)

    def test_qr_requires_three_consecutive_identical_reads_when_configured(self):
        gate = StableValue(3)
        for text in ('123+321', '123+321', None, '123+321', '321+123', '321+123'):
            self.assertIsNone(gate.update(text))
        self.assertEqual(gate.update('321+123'), '321+123')
        self.assertIsNone(gate.update(None))
        self.assertIsNone(gate.update('321+123'))

    def test_worker_discards_detection_if_task_is_stopped_during_processing(self):
        observation = Observation()
        stop = threading.Event()
        tasks = SerialTasks()
        allowed = {TaskCode.BLOCK, TaskCode.STOP}
        tasks.command(TaskCode.BLOCK, allowed, lambda: None)
        image = np.zeros((480, 640, 3), dtype=np.uint8)

        def detect_then_stop(frame, *args, **kwargs):
            tasks.command(TaskCode.STOP, allowed, lambda: None)
            return (3, 1, 29, 20), {}, frame

        with (patch('cv2.VideoCapture'), patch('vision.capture.LatestCapture') as capture,
              patch('vision.detector.detect', side_effect=detect_then_stop) as detector,
              patch('vision.qr.QRDetector.detect') as qr_detector):
            capture.return_value.next.side_effect = [(1, image, time.monotonic(), time.time()), None]
            config = dict(camera='fake', target_color=None, log_seconds=5, retry_seconds=.01, stable_frames=1)
            camera_worker(config, observation, stop, qr_observation=QRObservation(), tasks=tasks)
        detector.assert_called_once()
        qr_detector.assert_not_called()
        self.assertEqual(observation.value, (0, 0, 0, 0))

    def test_ring_repaired_on_first_frame_then_immediately_empty(self):
        positions, tasks = LocalizationObservation(), SerialTasks()
        tasks.command(TaskCode.RING, {TaskCode.RING}, lambda: None)
        empty = np.full((480, 640, 3), 210, np.uint8)
        image = empty.copy()
        for radius in (60, 51, 42, 33):
            cv2.circle(image, (360, 220), radius, (20, 20, 20), 2)
        image[220:222, 370:] = 210

        def frames():
            yield 1, image, time.monotonic(), time.time()
            self.assertEqual(positions.targets, struct.pack('<BBhhB', 0, 0x81, 40, 20, 3))
            yield 2, empty, time.monotonic(), time.time()
            self.assertEqual(positions.targets, bytes(2))
            yield None

        with (patch('cv2.VideoCapture'), patch('vision.capture.LatestCapture') as capture,
              patch('vision.ring_digits.ring_digit', return_value=3)):
            capture.return_value.next.side_effect = frames()
            config = dict(camera='fake', target_color=None, log_seconds=5, stable_frames=3)
            camera_worker(config, Observation(), threading.Event(), position_observation=positions, tasks=tasks)

    def test_block_task_publishes_both_outputs_from_one_frame(self):
        observation, positions = Observation(), LocalizationObservation()
        tasks = SerialTasks()
        tasks.command(TaskCode.BLOCK, {TaskCode.BLOCK}, lambda: None)
        image = np.full((480, 640, 3), 215, np.uint8)
        cv2.circle(image, (360, 220), 31, (230, 0, 0), -1)
        with patch('cv2.VideoCapture'), patch('vision.capture.LatestCapture') as capture:
            capture.return_value.next.side_effect = [(1, image, time.monotonic(), time.time()), None]
            config = dict(camera='fake', target_color=None, log_seconds=5, stable_frames=3)
            camera_worker(config, observation, threading.Event(), position_observation=positions, tasks=tasks)
        self.assertEqual(observation.value, (3, 1, 70, 40))
        self.assertEqual(struct.unpack('<HBBBhh', positions.payload(time.monotonic(), 1500))[1:],
                         (1, 0, 3, 40, 20))

    def test_competition_block_reports_all_colours_and_same_colour_peers(self):
        config = json.loads((Path(__file__).parents[1] / 'config/default.json').read_text())
        self.assertFalse(config['xy_block_tracking'])
        self.assertIsNone(config['target_color'])
        config.update(camera='fake', qr_camera='fake', snapshot_path=None, video_path=None, lock_video_fps=False)
        positions, tasks = LocalizationObservation(), SerialTasks()
        tasks.command(TaskCode.BLOCK, {TaskCode.BLOCK}, lambda: None)
        frame = np.full((480, 640, 3), 128, np.uint8)
        for center, bgr in [((320,240), (0,0,255)), ((380,240), (15,15,15)),
                            ((250,260), (15,15,15)), ((150,190), (255,0,0))]:
            cv2.circle(frame, center, 23, bgr, -1)
        with patch('cv2.VideoCapture'), patch('vision.capture.LatestCapture') as capture:
            capture.return_value.next.side_effect = [(1, frame, time.monotonic(), time.time()), None]
            camera_worker(config, Observation(), threading.Event(), position_observation=positions, tasks=tasks)
        payload = positions.payload(positions.stamp, 500)
        self.assertEqual(Parser().feed(encode(Type.LOCALIZATION, 9, payload)), [(7, 9, payload)])
        self.assertEqual(payload[2:4], bytes((4, 0)))
        self.assertCountEqual(struct.iter_unpack('<Bhh', payload[4:]),
                              [(1,0,0), (5,60,0), (5,-70,-20), (3,-170,50)])

    def test_overflow_reserves_nearest_per_colour(self):
        def block(color, dx):
            return dict(color=color, dx=dx, dy=-20, box=(300+dx,240,40,40))
        blocks = [block('Red', x) for x in range(0, 240, 30)]
        blocks += [block('Black', 240), block('Red', -30)]
        kept = block_candidates(blocks, (480,640,3))
        self.assertEqual(len(kept), 8)
        self.assertIn(blocks[-1], kept)
        self.assertIn(blocks[-2], kept)

    def test_standalone_block_debug_publishes_without_serial_or_other_detectors(self):
        stop = threading.Event()
        image = np.full((480, 640, 3), 215, np.uint8)
        cv2.circle(image, (360, 220), 31, (230, 0, 0), -1)

        def next_frame(previous, _stop):
            if previous == 0:
                return 1, image, time.monotonic(), time.time()
            stop.set()
            return None

        with tempfile.TemporaryDirectory() as folder:
            snapshot = Path(folder)/'camera.jpg'
            config = dict(camera='fake', target_color=None, log_seconds=5, retry_seconds=.1,
                          snapshot_path=str(snapshot))
            with (patch('cv2.VideoCapture'), patch('vision.capture.LatestCapture') as capture,
                  patch('serial.Serial') as serial_port, patch('vision.qr.QRDetector') as qr_detector,
                  patch('vision.localization.Localization.update_printed') as printed_rings):
                capture.return_value.next.side_effect = next_frame
                run(config, 'block-debug', stop, duration=2)
            serial_port.assert_not_called()
            qr_detector.assert_not_called()
            printed_rings.assert_not_called()
            result = json.loads(snapshot.with_suffix('.json').read_text())
            self.assertTrue(result['block_debug'])
            self.assertEqual(result['task_code'], TaskCode.BLOCK)
            self.assertEqual(result['selected_color'], 3)
            self.assertEqual((result['block']['dx'], result['block']['dy']), (40, 20))

    def test_qr_decode_and_blank(self):
        detector = QRDetector()
        self.assertIsNone(detector.detect(np.full((480,640,3),255,np.uint8))[0])
        encoder = cv2.QRCodeEncoder_create()
        qr = encoder.encode('123+321')
        qr = cv2.copyMakeBorder(qr, 4,4,4,4, cv2.BORDER_CONSTANT, value=255)
        qr = cv2.resize(qr, None, fx=8, fy=8, interpolation=cv2.INTER_NEAREST)
        image = cv2.cvtColor(qr, cv2.COLOR_GRAY2BGR)
        self.assertEqual(detector.detect(image)[0], '123+321')

    def test_qr_payload_age_utf8_and_stream(self):
        observation = QRObservation()
        observation.set('red/123+321', 10)
        payload = observation.payload(10.1,1500)
        self.assertEqual(struct.unpack('<BH',payload[:3])[0],1)
        self.assertEqual(payload[3:].decode(), 'red/123+321')
        frame = encode(Type.QR_RESULT, 7, payload)
        parser = Parser()
        self.assertEqual(parser.feed(frame[:8]), [])
        self.assertEqual(parser.feed(frame[8:]), [(6,7,payload)])
        self.assertEqual(observation.payload(12,1500)[0],0)
        for invalid in (b'', b'\x02\x00\x00', b'\x01\x00\x00\xff',
                        b'\x00\x00\x00x', b'\x01\x00\x00'+b'x'*241):
            with self.assertRaises(ValueError):
                encode(Type.QR_RESULT, 0, invalid)
        # Even valid CRC must not admit invalid UTF-8.
        raw = struct.pack('<2sBBHB', b'\xa5\x5a', 1, 6, 0, 4) + b'\x01\x00\x00\xff'
        bad = raw + struct.pack('<H',crc16(raw))
        self.assertEqual(parser.feed(bad+frame), [(6,7,payload)])


    def test_camera_worker_qr_localization_and_snapshot(self):
        qr = cv2.QRCodeEncoder_create().encode('123+321')
        qr = cv2.copyMakeBorder(qr,4,4,4,4,cv2.BORDER_CONSTANT,value=255)
        qr = cv2.resize(qr,None,fx=8,fy=8,interpolation=cv2.INTER_NEAREST)
        image = np.full((480,640,3),255,np.uint8)
        h,w = qr.shape
        image[100:100+h,200:200+w] = cv2.cvtColor(qr,cv2.COLOR_GRAY2BGR)
        cv2.circle(image, (500, 300), 28, (230, 0, 0), -1)
        stop = threading.Event()
        observation, qr_observation = Observation(), QRObservation()
        positions = LocalizationObservation()
        class Camera:
            count = 0
            def isOpened(self): return True
            def set(self,*args): pass
            def release(self): pass
            def read(self):
                stop.wait(.03)
                self.count += 1
                if qr_observation.text == '123+321' or self.count >= 100:
                    stop.set()
                return True, image.copy()
        with tempfile.TemporaryDirectory() as folder:
            snapshot = Path(folder)/'camera.jpg'
            config = dict(camera='fake', target_color=None, log_seconds=5,
                          retry_seconds=.01, qr_every_frames=1,
                          snapshot_path=str(snapshot))
            with patch('cv2.VideoCapture', return_value=Camera()):
                camera_worker(config, observation, stop, qr_observation=qr_observation,
                              position_observation=positions)
            self.assertEqual(qr_observation.text, '123+321')
            self.assertEqual(struct.unpack('<HBBBhh', positions.payload(time.monotonic(), 1500))[1:],
                             (1, 0, 3, 180, -60))
            self.assertTrue(snapshot.is_file())
            self.assertEqual(cv2.imread(str(snapshot)).shape, (480,640,3))

if __name__ == '__main__':
    unittest.main()
