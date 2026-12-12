"""Drain the camera continuously and keep only the most recent frame."""
import logging
import threading
import time
from pathlib import Path

import cv2

LOG = logging.getLogger('cpi')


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
                ok, frame = self.camera.read()
                if not ok:
                    raise RuntimeError('read failed')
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
