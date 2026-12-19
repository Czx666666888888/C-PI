"""Run with python tools/test_hsv_preview.py. No camera or serial device needed."""
import copy
import unittest

import cv2
import numpy as np

from hsv_preview import CONFIG, COLORS, analyze, validate


class PreviewTests(unittest.TestCase):
    def test_independent_masks_and_detections(self):
        frame = np.full((480, 640, 3), 180, np.uint8)
        samples = [(0, 220, 240), (28, 220, 240), (107, 175, 167),
                   (60, 220, 240), (0, 0, 35), (106, 86, 255), (175, 220, 240)]
        for i, hsv in enumerate(samples):
            bgr = cv2.cvtColor(np.uint8([[hsv]]), cv2.COLOR_HSV2BGR)[0, 0]
            cv2.circle(frame, (90 + i % 4 * 150, 130 + i // 4 * 210), 38, bgr.tolist(), -1)
        for name in COLORS:
            with self.subTest(color=name):
                settings = copy.deepcopy(CONFIG['hsv'])
                result = analyze(frame, settings, name, [90, 130])
                self.assertCountEqual([b['color'] for b in result['blocks']], list(COLORS) + ['Red'])
                self.assertGreater(result['coverage'], 0)
                for low, high in settings[name]:
                    low[2] = high[2] = 254  # No sample has V=254.
                result = analyze(frame, settings, name, [90, 130])
                self.assertEqual(result['coverage'], 0)
                self.assertCountEqual([b['color'] for b in result['blocks']],
                                      [c for c in list(COLORS) + ['Red'] if c != name])

    def test_invalid_ranges(self):
        for low, high in [(0, 180), (120, 110), (-1, 45)]:
            settings = copy.deepcopy(CONFIG['hsv'])
            settings['Red'][1][0][0] = low
            settings['Red'][1][1][0] = high
            with self.assertRaises(ValueError):
                validate(settings)


if __name__ == '__main__':
    unittest.main()
