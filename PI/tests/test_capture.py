import threading
import unittest
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.capture import LatestCapture


class CaptureTests(unittest.TestCase):
    def test_overwrites_queued_frames_when_processor_is_busy(self):
        reader_waiting = threading.Event()
        finish = threading.Event()
        stop = threading.Event()

        class Camera:
            def __init__(self):
                self.count = 0
                self.released = False

            def read(self):
                self.count += 1
                if self.count == 11:
                    reader_waiting.set()
                    finish.wait(2)
                return True, self.count

            def release(self):
                self.released = True

        camera = Camera()
        capture = LatestCapture(camera)
        try:
            self.assertTrue(reader_waiting.wait(1))
            number, value, _, _ = capture.next(0, stop)
            self.assertEqual((number, value), (10, 10))
        finally:
            finish.set()
            self.assertTrue(capture.close())
        self.assertTrue(camera.released)
