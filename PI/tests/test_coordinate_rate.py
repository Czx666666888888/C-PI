import unittest

import cv2
import numpy as np

from main import CoordinateSender, Observation, LocalizationObservation, TaskCode, Type
from vision.block_workers import BlockWorkers, ParallelLocalization
from vision.detector import detect
from vision.localization import Localization


class RateTests(unittest.TestCase):
    def test_rate_limit_latest_only_and_expiry(self):
        sender = CoordinateSender(30)
        obs, pos = Observation(), LocalizationObservation()

        def sample(t, x):
            obs.set((1, 1, x, 0), t)
            pos.set([(1, x, 0)], [], t)

        def packets(t, task=TaskCode.BLOCK):
            return dict(sender.packets(t, task, obs, pos, 500))

        sample(1, 10)
        self.assertEqual(set(packets(1)), {Type.TARGET, Type.LOCALIZATION})
        sample(1.01, 11)
        self.assertFalse(packets(1.02))
        sample(1.03, 12)
        pair = packets(1.035)
        self.assertEqual(pair[Type.TARGET][2], 12)
        self.assertEqual(pair[Type.LOCALIZATION][5], 12)
        self.assertFalse(packets(1.1))
        expired = packets(1.54)
        self.assertEqual(expired[Type.TARGET][:6], bytes(6))
        self.assertEqual(expired[Type.LOCALIZATION][2:], bytes(2))
        self.assertFalse(packets(1.7, TaskCode.STOP))
        sender.reset()
        sample(2, 13)
        self.assertEqual(set(packets(2, TaskCode.RING)), {Type.LOCALIZATION})

    def test_parallel_matches_serial_and_reuses_buffer(self):
        workers = BlockWorkers(2)
        self.addCleanup(workers.close)
        for x in (125, 255):
            frame = np.zeros((480, 640, 3), np.uint8)
            cv2.circle(frame, (x, 180), 33, (0, 255, 0), -1)
            cv2.ellipse(frame, (390, 280), (52, 24), 25, 0, 360, (255, 0, 0), -1)
            outputs = []
            for loc in (Localization(frame.shape), ParallelLocalization(frame.shape, workers)):
                value, _, _ = detect(frame, settings={'roi': [40, 60, 520, 380]},
                                     localization=loc, scan_printed=False, use_localized_blocks=True)
                outputs.append((value, loc.result()))
            self.assertTrue(outputs[0][0][1])
            self.assertEqual(*outputs)
