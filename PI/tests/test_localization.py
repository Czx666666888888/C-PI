import json
from pathlib import Path
import unittest

import cv2
import numpy as np

from vision.detector import detect
from vision.localization import BlockTracker, Localization


def locate(frame, **settings):
    localization = Localization(frame.shape)
    detect(frame, settings=settings, localization=localization)
    return localization.result()


class LocalizationTests(unittest.TestCase):
    def test_dim_blue_cap_over_dark_wall_keeps_neighbor_black(self):
        path = Path(__file__).resolve().parents[1] / 'config/default.json'
        settings = json.loads(path.read_text(encoding='utf-8'))['color_detection']
        hsv = np.full((480, 640, 3), (0, 0, 190), np.uint8)
        cv2.circle(hsv, (340, 250), 29, (40, 85, 55), -1)
        cv2.circle(hsv, (346, 250), 21, (93, 61, 81), -1)
        cv2.circle(hsv, (362, 240), 4, (40, 85, 55), -1)
        cv2.circle(hsv, (255, 250), 24, (0, 0, 60), -1)
        frame = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)
        loc = Localization(frame.shape, printed_only=True)
        detect(frame, settings=settings, localization=loc, scan_printed=False,
               use_localized_blocks=True)
        self.assertCountEqual([b['color'] for b in loc.blocks], ['Blue', 'Black'])
        centers = {b['color']: b['center'] for b in loc.blocks}
        np.testing.assert_allclose(centers['Blue'], (346, 250), atol=2)
        np.testing.assert_allclose(centers['Black'], (255, 250), atol=2)

    def test_black_face_both_sides_with_saturation_above_100(self):
        def bgr(v):
            return tuple(map(int, cv2.cvtColor(np.uint8([[[45, 108, v]]]), cv2.COLOR_HSV2BGR)[0, 0]))

        for sign in (-1, 1):
            frame = np.full((480, 640, 3), 190, np.uint8)
            cv2.circle(frame, (320, 240), 40, bgr(94), -1)
            center = (320 + sign * 13, 233)
            cv2.circle(frame, center, 33, bgr(42), -1)
            loc = Localization(frame.shape, printed_only=True)
            detect(frame, localization=loc, scan_printed=False, use_localized_blocks=True)
            self.assertEqual([b['color'] for b in loc.blocks], ['Black'])
            np.testing.assert_allclose(loc.blocks[0]['center'], center, atol=3)
            self.assertAlmostEqual(loc.blocks[0]['dx'], sign * 13, delta=3)
            self.assertAlmostEqual(loc.blocks[0]['dy'], 7, delta=3)

    def test_light_blue_face_before_whole_ellipse(self):
        def bgr(v):
            return tuple(map(int, cv2.cvtColor(np.uint8([[[100, 85, v]]]), cv2.COLOR_HSV2BGR)[0, 0]))

        for cap, side in [(168, 182), (245, 180)]:
            for sign in (-1, 1):
                frame = np.full((480, 640, 3), 190, np.uint8)
                cv2.ellipse(frame, (320, 240), (56, 36), 0, 0, 360, bgr(side), -1)
                center = (320 + sign * 24, 240)
                cv2.circle(frame, center, 32, bgr(cap), -1)
                loc = Localization(frame.shape, printed_only=True)
                detect(frame, localization=loc, scan_printed=False, use_localized_blocks=True)
                self.assertEqual([b['color'] for b in loc.blocks], ['Light Blue'])
                np.testing.assert_allclose(loc.blocks[0]['center'], center, atol=3)
                self.assertAlmostEqual(loc.blocks[0]['dx'], sign * 24, delta=3)

    def test_track_all_ids_loss_distractors_and_recovery(self):
        for code, bgr in enumerate(((0,0,255), (0,255,255), (255,0,0),
                                    (0,255,0), (0,0,0), (255,209,169)), 1):
            tracker = BlockTracker()

            def sample(x=None):
                frame = np.full((480,640,3), 128, np.uint8)
                if x is not None:
                    cv2.circle(frame, (x,250), 26, bgr, -1)
                cv2.circle(frame, (225,250), 23, (0,0,255) if code != 1 else (255,0,0), -1)
                loc = Localization(frame.shape, printed_only=True)
                value, _, _ = detect(frame, localization=loc, scan_printed=False,
                                      use_localized_blocks=True, tracker=tracker)
                return value, loc.blocks

            for x in (320, 325, 330):
                target, blocks = sample(x)
                self.assertEqual(target, (code,1,x-290,10))
                self.assertEqual([(b['dx'], b['dy']) for b in blocks], [(x-320,-10)])
            self.assertTrue(tracker.locked)
            for x in (None, 385, None):
                self.assertEqual(sample(x), ((0,0,0,0), []))
            self.assertEqual(sample(335)[0], (code,1,45,10))

    def test_provisional_loss_allows_new_color_and_ambiguous_lock_pauses(self):
        tracker = BlockTracker()
        shape = (480,640,3)
        def block(x, color):
            return dict(center=(x,240), box=(x-20,220,40,40), color=color)
        tracker.select([block(320,'Black')], shape)
        self.assertEqual(tracker.select([], shape), [])
        for _ in range(3):
            tracker.select([block(320,'Green')], shape)
        self.assertTrue(tracker.locked)
        self.assertEqual(tracker.select([block(295,'Green'),block(345,'Green')], shape), [])
        self.assertEqual(tracker.anchor['center'], (320,240))

    def test_block_color_restricts_both_packets_and_drops_old_lock(self):
        frame = np.full((480, 640, 3), 120, np.uint8)
        cv2.circle(frame, (320, 240), 35, (0, 0, 0), -1)
        cv2.circle(frame, (450, 300), 35, (255, 255, 255), -1)
        previous = {'color': 'Black', 'center': [320, 240], 'box': [285, 205, 71, 71]}
        for present in (True, False):
            cv2.circle(frame, (210, 290), 35, (0, 0, 255) if present else (120, 120, 120), -1)
            loc = Localization(frame.shape, printed_only=True)
            target, _, _ = detect(frame, 'Red', localization=loc, scan_printed=False,
                                  use_localized_blocks=True, previous_block=previous)
            result = loc.result()
            if present:
                self.assertEqual(target, (1, 1, -80, -30))
                self.assertEqual([(b['color'], b['dx'], b['dy']) for b in result['blocks']],
                                 [('Red', -110, -50)])
            else:
                self.assertEqual(target, (0, 0, 0, 0))
                self.assertEqual(result['blocks'], [])
                self.assertIsNone(result['block'])
            previous = result['block']

    def test_primary_block_keeps_identity_but_uses_current_coordinates(self):
        previous = None
        for blue, red in [((385, 240), (270, 150)), ((398, 240), (288, 225))]:
            frame = np.full((480, 640, 3), 215, np.uint8)
            cv2.circle(frame, blue, 34, (230, 0, 0), -1)
            cv2.circle(frame, red, 40, (0, 0, 240), -1)
            localization = Localization(frame.shape)
            legacy, _, _ = detect(frame, localization=localization, scan_printed=False,
                                  use_localized_blocks=True, previous_block=previous)
            result = localization.result()
            self.assertEqual(len(result['blocks']), 2)
            self.assertEqual(legacy, (3, 1, blue[0] - 290, 260 - blue[1]))
            self.assertEqual(result['blocks'][0]['center'], list(blue))
            previous = result['block']

    def test_two_round_blocks_are_reported_separately(self):
        frame = np.full((480, 640, 3), 215, np.uint8)
        cv2.circle(frame, (170, 220), 31, (230, 0, 0), -1)
        cv2.circle(frame, (318, 239), 36, (0, 0, 240), -1)
        result = locate(frame)
        self.assertEqual([block['color'] for block in result['blocks']], ['Red', 'Blue'])
        self.assertEqual(result['block'], result['blocks'][0])
        self.assertEqual(result['blocks'][1]['center'], [170, 220])

    def test_printed_targets_are_distinct_and_sorted_by_distance(self):
        frame = np.full((480, 640, 3), 215, np.uint8)
        for center, number in [((135, 175), '1'), ((335, 210), '2'), ((510, 250), '3')]:
            for radius in (62, 54, 46, 37):
                cv2.ellipse(frame, center, (radius, round(.8 * radius)), 17,
                            0, 360, (25, 25, 25), 2, cv2.LINE_AA)
            cv2.putText(frame, number, (center[0]-9, center[1]+13),
                        cv2.FONT_HERSHEY_SIMPLEX, 1, (25, 25, 25), 3)
        cv2.circle(frame, (310, 400), 54, (20, 20, 20), 28, cv2.LINE_AA)
        localization = Localization(frame.shape, printed_only=True)
        detect(frame, localization=localization)
        result = localization.result()
        self.assertEqual(len(result['rings']), 3)
        self.assertEqual(result['ring'], result['rings'][0])
        self.assertAlmostEqual(result['ring']['dx'], 15, delta=1)
        self.assertAlmostEqual(result['ring']['dy'], 30, delta=1)
        self.assertIsNone(result['block'])

    def test_circle_and_ring_offsets_from_camera_center_with_roi(self):
        frame = np.full((480, 640, 3), 225, np.uint8)
        cv2.circle(frame, (190, 180), 28, (0, 0, 240), -1)
        cv2.circle(frame, (430, 310), 45, (240, 0, 0), -1)
        cv2.circle(frame, (430, 310), 29, (225, 225, 225), -1)
        result = locate(frame, roi=[40, 30, 550, 410])
        self.assertEqual(result['frame_center'], (320, 240))
        self.assertEqual(result['block']['color'], 'Red')
        self.assertEqual(result['block']['center'], [190, 180])
        self.assertEqual((result['block']['dx'], result['block']['dy']), (-130, 60))
        self.assertEqual(result['ring']['color'], 'Blue')
        self.assertEqual((result['ring']['dx'], result['ring']['dy']), (110, -70))

    def test_ring_hole_does_not_become_a_block(self):
        frame = np.full((480, 640, 3), 225, np.uint8)
        cv2.circle(frame, (320, 240), 55, (0, 180, 0), -1)
        cv2.circle(frame, (320, 240), 39, (225, 225, 225), -1)
        result = locate(frame)
        self.assertIsNone(result['block'])
        self.assertEqual((result['ring']['dx'], result['ring']['dy']), (0, 0))

    def test_tilted_white_ring_and_rectangular_distractor(self):
        frame = np.full((480, 640, 3), 95, np.uint8)
        cv2.ellipse(frame, (410, 130), (55, 36), 26, 0, 360, (240, 240, 240), -1)
        cv2.ellipse(frame, (410, 130), (39, 25), 26, 0, 360, (95, 95, 95), -1)
        cv2.rectangle(frame, (90, 90), (155, 155), (0, 0, 240), -1)
        result = locate(frame)
        self.assertIsNone(result['block'])
        self.assertEqual(result['ring']['color'], 'White')
        self.assertAlmostEqual(result['ring']['dx'], 90, delta=1)
        self.assertAlmostEqual(result['ring']['dy'], 110, delta=1)

    def test_reject_eccentric_ring_and_less_than_half_circle_at_edge(self):
        frame = np.full((480, 640, 3), 95, np.uint8)
        cv2.circle(frame, (180, 210), 60, (0, 0, 240), -1)
        cv2.circle(frame, (199, 210), 33, (95, 95, 95), -1)
        cv2.circle(frame, (-9, 60), 45, (0, 230, 0), -1)
        result = locate(frame)
        self.assertIsNone(result['block'])
        self.assertIsNone(result['ring'])

    def test_major_arc_reconstructs_center_and_bounds(self):
        for angle in (25, 103, 210):
            with self.subTest(angle=angle):
                frame = np.full((480, 640, 3), 215, np.uint8)
                arc = cv2.ellipse2Poly((288, 204), (54, 54), 0, angle, angle+205, 1)
                cv2.fillPoly(frame, [arc], (0, 0, 240))
                block = locate(frame)['block']
                self.assertGreater(block['arc_degrees'], 180)
                self.assertAlmostEqual(block['dx'], -32, delta=1)
                self.assertAlmostEqual(block['dy'], 36, delta=1)
                self.assertAlmostEqual(block['box'][2], 109, delta=2)

    def test_major_arc_can_touch_camera_edge(self):
        frame = np.full((480, 640, 3), 215, np.uint8)
        cv2.circle(frame, (12, 170), 48, (0, 230, 0), -1)
        block = locate(frame)['block']
        self.assertGreater(block['arc_degrees'], 180)
        self.assertAlmostEqual(block['center'][0], 12, delta=1)
        self.assertAlmostEqual(block['center'][1], 170, delta=1)

    def test_reject_half_circle_and_rounded_rectangle(self):
        for angle in (35, 90, 155):
            with self.subTest(angle=angle):
                frame = np.full((480, 640, 3), 215, np.uint8)
                arc = cv2.ellipse2Poly((288, 204), (54, 54), 0, angle, angle+180, 1)
                cv2.fillPoly(frame, [arc], (0, 0, 240))
                self.assertIsNone(locate(frame)['block'])
        frame = np.full((480, 640, 3), 215, np.uint8)
        cv2.rectangle(frame, (190, 125), (369, 260), (0, 0, 240), -1)
        frame = cv2.GaussianBlur(frame, (21, 21), 5)
        self.assertIsNone(locate(frame)['block'])

    def test_oblique_top_face_excludes_same_color_sidewall(self):
        for top, wall in [((0, 0, 245), (0, 0, 115)), ((0, 0, 115), (0, 0, 245))]:
            with self.subTest(top=top):
                frame = np.full((480, 640, 3), 215, np.uint8)
                cv2.fillConvexPoly(frame, np.int32([[237, 183], [377, 183],
                                                   [339, 283], [275, 283]]), wall)
                cv2.ellipse(frame, (307, 283), (32, 14), 0, 0, 360, wall, -1)
                cv2.ellipse(frame, (307, 183), (70, 28), 0, 0, 360, top, -1)
                block = locate(frame)['block']
                self.assertIsNotNone(block['face_ellipse'])
                self.assertAlmostEqual(block['dx'], -13, delta=2)
                self.assertAlmostEqual(block['dy'], 57, delta=2)
                self.assertLess(block['box'][3], 65)

    def test_major_arc_of_tilted_top_face(self):
        for span in (180, 207):
            frame = np.full((480, 640, 3), 215, np.uint8)
            arc = cv2.ellipse2Poly((300, 185), (70, 36), 26, 25, 25+span, 1)
            cv2.fillPoly(frame, [arc], (0, 0, 240))
            block = locate(frame)['block']
            if span == 180:
                self.assertIsNone(block)
            else:
                self.assertIsNotNone(block['face_ellipse'])
                self.assertGreater(block['arc_degrees'], 180)
                self.assertAlmostEqual(block['dx'], -20, delta=2)
                self.assertAlmostEqual(block['dy'], 55, delta=2)
