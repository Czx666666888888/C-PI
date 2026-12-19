"""Drain the camera continuously and keep only the most recent frame."""
import logging
import subprocess
import threading
import time
from pathlib import Path

import cv2

LOG = logging.getLogger('cpi')


class CameraReadError(RuntimeError):
    """A failed camera read, distinct from a missed QR or processing error."""


def reconnect_qr(device):
    """Reauthorize only the dedicated 058f:5608, never its parent hub."""
    if device != '/dev/v4l/by-id/usb-058f_USB_2.0_Camera-video-index0':
        raise ValueError('unexpected QR camera path')
    node = Path(device).resolve(strict=True)
    if node.parent != Path('/dev') or not node.name.startswith('video'):
        raise ValueError('unexpected video node')
    interface = (Path('/sys/class/video4linux') / node.name / 'device').resolve(strict=True)
    usb = interface.parent
    if ((usb / 'idVendor').read_text().strip(), (usb / 'idProduct').read_text().strip()) != ('058f', '5608'):
        raise ValueError('QR USB identity mismatch')
    # Check for a replacement at the same port before each write.
    generation = usb.stat().st_ino

    def authorize(value):
        if usb.stat().st_ino != generation:
            raise OSError('USB device changed during QR reconnect')
        subprocess.run(['sudo', '-n', '/usr/bin/tee', str(usb / 'authorized')],
                       input=value, capture_output=True, check=True, timeout=1)

    try:
        authorize(b'0')
        time.sleep(2)
    finally:
        for attempt in range(3):
            try:
                authorize(b'1')
                break
            except (OSError, subprocess.SubprocessError):
                if attempt == 2:
                    raise
                time.sleep(.1)
    deadline = time.monotonic() + 1
    while not Path(device).exists() and time.monotonic() < deadline:
        time.sleep(.05)
    if not Path(device).exists():
        raise OSError('QR camera did not reappear')


class LatestCapture:
    def __init__(self, camera, video_path=None):
        self.camera = camera
        self.changed = threading.Condition()
        self.closed = threading.Event()
        self.latest = None
        self.error = None
        self.video_path = Path(video_path) if video_path else None
        self.video_tmp = self.video_path.with_suffix('.tmp') if self.video_path else None
        self.thread = threading.Thread(target=self._capture, name='camera-capture', daemon=True)
        self.thread.start()

    def _capture(self):
        number = 0
        try:
            while not self.closed.is_set():
                try:
                    ok, frame = self.camera.read()
                except cv2.error as error:
                    raise CameraReadError('read failed') from error
                if not ok:
                    raise CameraReadError('read failed')
                stamp, captured_at = time.monotonic(), time.time()
                number += 1
                with self.changed:
                    self.latest = (number, frame, stamp, captured_at)
                    self.changed.notify()
                if self.video_path:
                    try:
                        self.publish_video(frame)
                    except OSError as error:
                        LOG.warning('could not publish camera video: %s', error)
                        self.video_path = None
        except Exception as error:
            with self.changed:
                self.error = error
                self.changed.notify()
        finally:
            self.camera.release()
            if self.video_path:
                try:
                    self.video_path.unlink(missing_ok=True)
                except OSError as error:
                    LOG.warning('could not clear camera video: %s', error)

    def publish_video(self, frame):
        if frame.ndim == 3:
            ok, encoded = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 78])
            if not ok:
                return
            frame = encoded
        # OpenCV's V4L2 backend can return the original compressed MJPEG buffer.
        jpeg = frame.tobytes()
        end = jpeg.rfind(b'\xff\xd9')
        if end < 2 or not jpeg.startswith(b'\xff\xd8'):
            return
        self.video_tmp.write_bytes(jpeg[:end+2])
        self.video_tmp.replace(self.video_path)

    def next(self, after, stop, *, interrupt=None):
        with self.changed:
            while not stop.is_set():
                if interrupt is not None and interrupt():
                    return None
                if self.error is not None:
                    raise self.error
                if self.latest is not None and self.latest[0] > after:
                    return self.latest
                self.changed.wait(.1)
        return None

    def close(self):
        self.closed.set()
        self.thread.join(timeout=1)
        return not self.thread.is_alive()
