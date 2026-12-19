"""Locate filled round blocks and rings from segmented foreground contours."""
from math import cos, hypot, pi, radians, sin

import cv2
import numpy as np

from vision.printed_ring import find_printed_rings
from vision.round_arc import fit_elliptic_arc, fit_major_arc, sample_boundary
from vision.top_face import face_bounds, find_black_face, find_light_blue_face, find_top_face, fit_face


def ellipse_like(contour, *, complete=False):
    outline = cv2.approxPolyDP(contour, .015 * cv2.arcLength(contour, True), True)
    if len(outline) < 6 or not cv2.isContourConvex(outline):
        return False
    center, (a, b), angle = cv2.fitEllipse(contour)
    if min(a, b) < .55 * max(a, b) or min(a, b) <= 0:
        return False
    area_ratio = cv2.contourArea(contour) / (pi * a * b / 4)
    if not .86 <= area_ratio <= 1.12:
        return False
    if not complete:
        return True
    # A partial disk with a straight chord can pass the area and convexity
    # tests. Require the entire boundary to follow the fitted ellipse here.
    dx, dy = (sample_boundary(contour) - center).T
    theta = radians(angle)
    c, s = cos(theta), sin(theta)
    radii = np.hypot((dx*c+dy*s)/(a/2), (dy*c-dx*s)/(b/2))
    return np.quantile(np.abs(radii-1), .95) <= max(.04, 2/min(a,b))


def locate_mask(mask, color, origin, frame_center, gray=None):
    """Yield shape records and their outer areas for selection across masks."""
    for job in contour_jobs(mask, color, origin, frame_center):
        result = fit_contour(job, gray)
        if result is not None:
            yield result


def contour_jobs(mask, color, origin, frame_center):
    contours, hierarchy = cv2.findContours(mask, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
    if hierarchy is None:
        return
    h, w = mask.shape
    for index, (_, _, child, parent) in enumerate(hierarchy[0]):
        if parent != -1:
            continue
        outer = contours[index]
        area = cv2.contourArea(outer)
        if not 500 <= area <= .45 * w * h:
            continue
        holes = []
        while child != -1:
            holes.append(contours[child])
            child = hierarchy[0][child][0]
        yield outer, holes, area, mask.shape, color, origin, frame_center


def find_blue_face(gray, contour, box):
    """Bridge small gaps at the rim of a dim blue cap without fitting the side wall."""
    hull = cv2.convexHull(contour)
    if cv2.contourArea(contour) < .88 * cv2.contourArea(hull):
        return None
    if len(hull) < 10 or not ellipse_like(hull):
        return None
    ellipse = cv2.fitEllipse(hull)
    a, b = ellipse[1]
    return ellipse if min(a, b) >= .75 * max(a, b) else None


def fit_contour(job, gray):
    outer, holes, area, shape, color, origin, frame_center = job
    h, w = shape
    ox, oy = origin
    x, y, bw, bh = box = cv2.boundingRect(outer)
    clipped = x == 0 or y == 0 or x+bw == w or y+bh == h
    closed_ellipse = not clipped and ellipse_like(outer)

    # Coordinates refer to the first and last pixels of the bounding box.
    cx, cy = x + (bw - 1) / 2, y + (bh - 1) / 2
    inner = max(holes, key=cv2.contourArea, default=None)
    hole_ratio = cv2.contourArea(inner) / area if inner is not None else 0
    kind = 'block'
    inner_box = None
    arc_degrees = None
    face_ellipse = None
    cap_fit = {'Black': find_black_face, 'Light Blue': find_light_blue_face,
               'Blue': find_blue_face}.get(color)
    if hole_ratio >= .08:
        if not closed_ellipse or hole_ratio > .87 or not ellipse_like(inner):
            return None
        ix, iy, iw, ih = cv2.boundingRect(inner)
        inner_center = (ix + (iw - 1) / 2, iy + (ih - 1) / 2)
        if hypot(inner_center[0] - cx, inner_center[1] - cy) > .12 * min(bw, bh):
            return None
        kind = 'ring'
        inner_box = [ix + ox, iy + oy, iw, ih]
    elif sum(cv2.contourArea(hole) for hole in holes) > .08 * area:
        return None
    elif cap_fit is not None and not clipped and gray is not None and (
            face := cap_fit(gray, outer, box)) is not None:
        # A complete outer ellipse can still include the attached side wall.
        (cx, cy), (a, b), angle = face
        x, y, bw, bh = face_bounds(face)
        face_ellipse = ((cx + ox, cy + oy), (a, b), angle)
        area = pi*a*b/4
    elif not closed_ellipse or not ellipse_like(outer, complete=True):
        # Reject sparse or very narrow blobs before running the costly fits.
        if min(bw, bh) < 19 or min(bw, bh) < .23 * max(bw, bh) or area < .38 * bw * bh:
            return None
        face = None
        if not clipped:
            fit = fit_face(outer)
            if fit is not None:
                face = fit[0]
            elif gray is not None:
                face = find_top_face(gray, outer, box)
        arc = fit_major_arc(outer, box, shape) if face is None else None
        if arc is not None and not .43 <= area / (pi * arc[2]**2) <= 1.13:
            arc = None
        if face is None and arc is None:
            fitted = fit_elliptic_arc(outer, box, shape, area)
            if fitted is not None:
                face, arc_degrees = fitted
        if face is not None:
            (cx, cy), (a, b), angle = face
            x, y, bw, bh = face_bounds(face)
            face_ellipse = ((cx + ox, cy + oy), (a, b), angle)
            area = pi*a*b/4
            if area < 500:
                return None
        else:
            if arc is None:
                return None
            cx, cy, radius, arc_degrees = arc
            x, y = round(cx-radius), round(cy-radius)
            bw, bh = round(cx+radius)-x+1, round(cy+radius)-y+1

    cx, cy = round(cx + ox, 1), round(cy + oy, 1)
    return kind, area, dict(color=color, center=[cx, cy], box=[x+ox, y+oy, bw, bh],
                           inner_box=inner_box, dx=round(cx-frame_center[0], 1),
                           dy=round(frame_center[1]-cy, 1),
                           arc_degrees=round(arc_degrees, 1) if arc_degrees is not None else None,
                           face_ellipse=face_ellipse)


class BlockTracker:
    """One BLOCK request. No predicted or cached positions are ever published."""
    def __init__(self):
        self.anchor = None
        self.hits = 0

    @property
    def locked(self):
        return self.hits >= 3

    def search(self, settings):
        # Keep the full frame coordinate system even when fitting a small crop.
        x, y, w, h = settings.get('roi', (0, 0, 640, 480))
        cx, cy = map(round, self.anchor['center'])
        radius = max(96, max(self.anchor['box'][2:]) + 48)
        left, top = max(x, cx-radius), max(y, cy-radius)
        return dict(settings, roi=[left, top, min(x+w, cx+radius)-left, min(y+h, cy+radius)-top])

    def select(self, blocks, shape):
        if self.anchor is None:
            for b in blocks:
                x, y, w, h = b['box']
                if b['color'] == 'White' or (b['color'] == 'Black' and
                        (x <= 0 or y <= 0 or x+w >= shape[1] or y+h >= shape[0])):
                    continue
                self.anchor = b
                self.hits = 1
                return [b]
            return []
        px, py = self.anchor['center']
        size = max(self.anchor['box'][2:])
        radius = min(65, max(32, .65 * size))
        near = [b for b in blocks if b['color'] == self.anchor['color']
                and hypot(b['center'][0]-px, b['center'][1]-py) <= radius
                and .5 * size <= max(b['box'][2:]) <= 2 * size]
        if len(near) != 1:
            if not self.locked:
                self.anchor = None
                self.hits = 0
            return []
        self.anchor = near[0]
        self.hits = min(3, self.hits + 1)
        return near


class Localization:
    def __init__(self, shape, *, printed_only=False):
        h, w = shape[:2]
        self.center = (w / 2, h / 2)
        self.targets = {'block': None, 'ring': None}
        self.candidates = {'block': [], 'ring': []}
        self.printed_only = printed_only
        self.printed_rings = []
        self.rings = []
        self.blocks = []

    def update(self, mask, color, origin, gray=None):
        for kind, area, target in locate_mask(mask, color, origin, self.center, gray):
            self.candidates[kind].append((area, target))

    def update_printed(self, gray, origin):
        self.printed_rings = find_printed_rings(gray, origin, self.center)

    @staticmethod
    def fills_hole(block, ring):
        x, y, w, h = block['box']
        ix, iy, iw, ih = ring['inner_box']
        return (w >= .8 * iw and h >= .8 * ih and x >= ix - 1 and y >= iy - 1
                and x + w <= ix + iw + 1 and y + h <= iy + ih + 1)

    @staticmethod
    def belongs_to_printed_ring(block, ring):
        x, y, w, h = block['box']
        rx, ry, rw, rh = ring['box']
        bx, by = block['center']
        cx, cy = ring['center']
        return (block['color'] in ('White', 'Black') and hypot(bx-cx, by-cy) < .12 * min(rw, rh)
                and rx-2 <= x and ry-2 <= y and x+w <= rx+rw+2 and y+h <= ry+rh+2)

    @staticmethod
    def same_block(first, second):
        x, y, w, h = first['box']
        bx, by, bw, bh = second['box']
        overlap = (max(0, min(x+w, bx+bw)-max(x,bx))
                   * max(0, min(y+h, by+bh)-max(y,by)))
        cx, cy = first['center']
        dx, dy = second['center']
        return overlap >= .7*min(w*h, bw*bh) and hypot(cx-dx, cy-dy) < .35*min(w,h,bw,bh)

    def prefer_block(self, previous, requested):
        """Keep the same visible block when candidate areas change between frames."""
        colored = [block for block in self.blocks if block['color'] != 'White']
        preferred = [block for block in colored if block['color'] == requested]
        eligible = preferred or colored or self.blocks
        if not eligible:
            return
        primary = min(eligible, key=lambda b: hypot(b['dx'], b['dy']))
        if previous is not None:
            px, py = previous['center']
            limit = min(65, max(12, .45 * max(previous['box'][2:])))
            same = [b for b in eligible if b['color'] == previous['color']
                    and hypot(b['center'][0]-px, b['center'][1]-py) <= limit]
            if same:
                primary = min(same, key=lambda b: hypot(b['center'][0]-px, b['center'][1]-py))
        self.blocks = [primary] + [block for block in self.blocks if block is not primary]

    def draw(self, image, *, select_primary=False, previous=None, requested=None, tracker=None,
             accept_black=None):
        rings = self.candidates['ring']
        blocks = ((area, block) for area, block in self.candidates['block']
                  if not any(self.fills_hole(block, ring) for _, ring in rings)
                  and not any(self.belongs_to_printed_ring(block, ring) for ring in self.printed_rings))
        ranked = sorted(blocks, key=lambda found: (found[1]['color'] != 'White', found[0]), reverse=True)
        # A dim blue cap can also pass the dark filter on its wider side wall.
        blue_caps = [b for _, b in ranked if b['color'] == 'Blue']
        distinct = []
        for area, block in ranked:
            # Both serial and parallel contour fitting finish before this point.
            if block['color'] == 'Black' and accept_black is not None and not accept_black(block):
                continue
            if block['color'] == 'Black' and any(self.same_block(block, b) for b in blue_caps):
                continue
            if not any(self.same_block(block, existing) for _, existing in distinct):
                distinct.append((area, block))
        self.blocks = [block for _, block in sorted(distinct, key=lambda found: -found[0])]
        if select_primary:
            self.prefer_block(previous, requested)
        if tracker is not None:
            self.blocks = tracker.select(self.blocks, image.shape)
        self.targets['block'] = self.blocks[0] if self.blocks else None
        self.rings = sorted(self.printed_rings, key=lambda ring: hypot(ring['dx'], ring['dy']))
        if not self.rings and rings and not self.printed_only:
            self.rings = [max(rings, key=lambda found: found[0])[1]]
        self.targets['ring'] = self.rings[0] if self.rings else None
        frame_center = tuple(map(int, self.center))
        white = (255, 255, 255)
        overlays = [('block', block) for block in reversed(self.blocks)]
        overlays.extend(('ring', ring) for ring in reversed(self.rings))
        for kind, target in overlays:
            ink = (255, 231, 76) if kind == 'block' else (205, 125, 255)
            x, y, w, h = target['box']
            end = (x + w - 1, y + h - 1)
            point = tuple(round(value) for value in target['center'])
            if kind == 'block':
                if target['face_ellipse'] is not None:
                    cv2.ellipse(image, target['face_ellipse'], ink, 2, cv2.LINE_AA)
                cv2.rectangle(image, (x, y), end, ink, 2)
                cv2.line(image, (x, y), end, ink, 1, cv2.LINE_AA)
                cv2.line(image, (x, end[1]), (end[0], y), ink, 1, cv2.LINE_AA)
            elif target.get('pattern') == 'printed':
                cv2.ellipse(image, target['outer_ellipse'], ink, 2, cv2.LINE_AA)
                cv2.ellipse(image, target['inner_ellipse'], ink, 1, cv2.LINE_AA)
            else:
                for bx, by, bw, bh in (target['box'], target['inner_box']):
                    cv2.ellipse(image, (bx+bw//2, by+bh//2), (bw//2, bh//2),
                                0, 0, 360, ink, 2, cv2.LINE_AA)
            if target is self.targets[kind]:
                cv2.arrowedLine(image, frame_center, point, ink, 1, cv2.LINE_AA)
            cv2.circle(image, point, 4, ink, -1, cv2.LINE_AA)
        cv2.drawMarker(image, frame_center, (18, 22, 28), cv2.MARKER_CROSS, 20, 4)
        cv2.drawMarker(image, frame_center, white, cv2.MARKER_CROSS, 20, 1)

    def result(self):
        return dict(frame_center=self.center, rings=self.rings, blocks=self.blocks, **self.targets)
