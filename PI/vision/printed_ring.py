"""Locate printed bullseyes using several near-concentric closed outlines."""
from math import hypot, pi, radians, sqrt

import cv2
import numpy as np

ANGLES = np.linspace(0, 2*np.pi, 80, endpoint=False, dtype=np.float32)
UNIT_X = np.cos(ANGLES)[:, None]
UNIT_Y = np.sin(ANGLES)[:, None]


def find_outlines(ink):
    contours, _ = cv2.findContours(ink, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
    h, w = ink.shape
    for contour in contours:
        if len(contour) < 12:
            continue
        x, y, bw, bh = cv2.boundingRect(contour)
        if min(bw, bh) < 15 or x == 0 or y == 0 or x + bw == w or y + bh == h:
            continue
        area = cv2.contourArea(contour)
        if not 130 <= area <= .80 * w * h:
            continue
        ellipse = cv2.fitEllipse(contour)
        (cx, cy), (a, b), angle = ellipse
        if min(a, b) <= 0 or min(a, b) < .40 * max(a, b):
            continue
        if not .78 <= area / (pi * a * b / 4) <= 1.15:
            continue
        # Reject irregular closed shapes even when the fitted area looks circular.
        theta = radians(angle)
        dx, dy = (contour[:, 0] - (cx, cy)).T
        cos, sin = np.cos(theta), np.sin(theta)
        radii = np.hypot((dx*cos + dy*sin)/(a/2), (dy*cos - dx*sin)/(b/2))
        if np.mean(np.abs(radii - 1) > .12) > .20:
            continue
        yield sqrt(a*b)/2, ellipse, (x, y, bw, bh)


def has_printed_bands(gray, ellipse):
    (cx, cy), (a, b), angle = ellipse
    theta = radians(angle)
    cos, sin = np.cos(theta), np.sin(theta)
    # Count alternating ink strokes on individual spokes. Evaluating them separately
    # tolerates a wrinkled pattern and rejects a single dark ring with two edge bands.
    steps = np.linspace(.43, 1.08, max(25, int(.65 * min(a, b))), dtype=np.float32)
    dx, dy = UNIT_X * (a/2), UNIT_Y * (b/2)
    x = (cx + (dx*cos - dy*sin) * steps).astype(np.float32)
    y = (cy + (dx*sin + dy*cos) * steps).astype(np.float32)
    samples = cv2.remap(gray, x, y, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    dark, light = np.percentile(samples, (10, 85), axis=1)
    ink = samples < (dark + .43 * (light-dark))[:, None]
    bands = np.count_nonzero(ink[:, 1:] & ~ink[:, :-1], axis=1) + ink[:, 0]
    return np.mean((bands >= 3) & (light-dark >= 22)) >= .40


def find_printed_rings(gray, origin, frame_center):
    ink = cv2.adaptiveThreshold(gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
                                cv2.THRESH_BINARY_INV, 35, 8)
    found = []
    collect_rings(ink, gray, origin, frame_center, found)
    # Bridge small breaks in thin strokes. Never count an edge twice across
    # masks or replace a valid original fit with a repaired one.
    cross = cv2.getStructuringElement(cv2.MORPH_CROSS, (3, 3))
    repaired = cv2.morphologyEx(ink, cv2.MORPH_CLOSE, cross)
    collect_rings(repaired, gray, origin, frame_center, found)
    return found


def collect_rings(ink, gray, origin, frame_center, found):
    outlines = sorted(find_outlines(ink), key=lambda contour: -contour[0])
    ox, oy = origin
    for index, (radius, outer, box) in enumerate(outlines):
        (x, y), (a, b), _ = outer
        if radius < 19:
            break
        if any(hypot(x + ox - t['center'][0], y + oy - t['center'][1])
               <= .25 * min(t['outer_ellipse'][1]) for t in found):
            continue

        levels = [(radius, outer, box)]
        for inner_radius, inner, inner_box in outlines[index+1:]:
            if inner_radius < .46 * radius:
                break
            (ix, iy), (ia, ib), _ = inner
            if levels[-1][0] - inner_radius < .035 * radius:
                continue  # Opposite edges of one ink stroke are usually very close.
            if hypot(ix-x, iy-y) > .09 * min(a, b):
                continue
            if abs(min(a,b)/max(a,b) - min(ia,ib)/max(ia,ib)) > .18:
                continue
            levels.append((inner_radius, inner, inner_box))

        if len(levels) < 4 or levels[-1][0] > .78 * radius or not has_printed_bands(gray, outer):
            continue

        cx, cy = np.median([level[1][0] for level in levels], axis=0).tolist()
        center = [round(cx + ox, 1), round(cy + oy, 1)]
        ix, iy, iw, ih = levels[-1][2]
        bx, by, bw, bh = box
        (inner_x, inner_y), inner_axes, angle = levels[-1][1]
        found.append(dict(color='Black', pattern='printed', center=center,
                          box=[bx+ox, by+oy, bw, bh], inner_box=[ix+ox, iy+oy, iw, ih],
                          outer_ellipse=((x+ox, y+oy), (a, b), outer[2]),
                          inner_ellipse=((inner_x+ox, inner_y+oy), inner_axes, angle),
                          dx=round(center[0] - frame_center[0], 1),
                          dy=round(frame_center[1] - center[1], 1)))
