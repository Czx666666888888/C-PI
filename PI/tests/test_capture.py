import threading
import unittest
from unittest.mock import patch
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.capture import LatestCapture, reconnect_qr


class CaptureTests(unittest.TestCase):
    def test_reject_non_qr_device(self):
        with patch('vision.capture.subprocess.run') as run, self.assertRaises(ValueError):
            reconnect_qr('/dev/video0')
        run.assert_not_called()

    @unittest.skipIf(sys.platform == 'win32', 'Linux sysfs paths')
    def test_reauthorize_after_interruption(self):
        with (patch.object(Path, 'resolve', side_effect=[Path('/dev/video0'), Path('/usb/1-1/1-1:1.0')]),
              patch.object(Path, 'read_text', side_effect=['058f', '5608']),
              patch.object(Path, 'stat'), patch('vision.capture.subprocess.run') as run,
              patch('vision.capture.time.sleep', side_effect=InterruptedError),
              self.assertRaises(InterruptedError)):
            reconnect_qr('/dev/v4l/by-id/usb-058f_USB_2.0_Camera-video-index0')
        self.assertEqual([call.kwargs['input'] for call in run.call_args_list], [b'0', b'1'])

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
