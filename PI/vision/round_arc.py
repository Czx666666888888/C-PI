"""Recover a round block's full outline from a visible major arc."""
from math import cos, pi, radians, sin

import cv2
import numpy as np


def sample_boundary(contour):
    vertices = contour[:, 0].astype(float)
    closed = np.vstack((vertices, vertices[0]))
    distance = np.r_[0., np.cumsum(np.linalg.norm(np.diff(closed, axis=0), axis=1))]
    count = max(24, int(distance[-1]))
    steps = np.linspace(0, distance[-1], count, endpoint=False)
    return np.column_stack([np.interp(steps, distance, axis) for axis in closed.T])


def circle_proposals(points, span):
    # Spread the triples around the boundary so the true arc can supply all
    # three points even when a straight edge closes the visible part.
    anchors = points[np.arange(24) * len(points) // 24]
    for step in (4, 5, 7):
        u = np.roll(anchors, -step, axis=0) - anchors
        v = np.roll(anchors, -2*step, axis=0) - anchors
        determinant = 2 * (u[:, 0]*v[:, 1] - u[:, 1]*v[:, 0])
        valid = np.abs(determinant) > .035 * span**2
        u2 = np.sum(u[valid]**2, axis=1)
        v2 = np.sum(v[valid]**2, axis=1)
        offsets = np.column_stack((u2*v[valid, 1] - v2*u[valid, 1],
                                   v2*u[valid, 0] - u2*v[valid, 0])) / determinant[valid, None]
        radii = np.linalg.norm(offsets, axis=1)
        for center, radius in zip(anchors[valid] + offsets, radii):
            if .45 * span <= radius <= .65 * span:
                yield center, radius


def best_arc(points, tangents, inside, center, radius):
    relative = points - center
    length = np.linalg.norm(relative, axis=1)
    tangent_error = np.abs(np.sum(relative * tangents, axis=1))
    inlier = inside & (np.abs(length-radius) <= max(1.7, .027*radius))
    inlier &= tangent_error <= .49 * length
    if np.count_nonzero(inlier) < 2.8 * radius:
        return 0., inlier
    return contiguous_arc(inlier, np.arctan2(relative[:, 1], relative[:, 0]))


def contiguous_arc(inlier, phase):
    if not np.any(inlier):
        return 0., inlier
    # Bridge only tiny mask gaps. The longest run must follow the contour in
    # order, so isolated corners or separate curved pieces do not add up.
    supported = inlier | (np.roll(inlier, 1) & np.roll(inlier, -1))
    if np.all(supported):
        return 2*pi, inlier
    start = int(np.flatnonzero(~supported)[0])
    order = (np.arange(len(inlier)) + start) % len(inlier)
    flags = np.r_[False, supported[order], False].astype(int)
    begins = np.flatnonzero(np.diff(flags) == 1)
    ends = np.flatnonzero(np.diff(flags) == -1)
    angles = np.unwrap(phase[order])
    spans = np.abs(angles[ends-1] - angles[begins])
    longest = int(np.argmax(spans))
    segment = np.zeros_like(inlier)
    segment[order[begins[longest]:ends[longest]]] = True
    return spans[longest], segment & inlier


def fit_major_arc(contour, box, mask_shape):
    _, _, w, h = box
    if min(w, h) < 20 or min(w, h) < .45 * max(w, h) or len(contour) < 10:
        return None
    points = sample_boundary(contour)
    tangents = np.roll(points, -3, axis=0) - np.roll(points, 3, axis=0)
    tangents /= np.maximum(np.linalg.norm(tangents, axis=1, keepdims=True), 1e-6)
    height, width = mask_shape
    x, y = points.T
    inside = (x > 1) & (x < width-2) & (y > 1) & (y < height-2)
    best = None
    for center, radius in circle_proposals(points, max(w, h)):
        span, supported = best_arc(points, tangents, inside, center, radius)
        if span < .94*pi:
            continue
        # Refine using only the supporting arc, then measure the angle again.
        arc = points[supported] - center
        matrix = np.column_stack((2*arc, np.ones(len(arc))))
        dx, dy, intercept = np.linalg.lstsq(matrix, np.sum(arc**2, axis=1), rcond=None)[0]
        corrected = center + (dx, dy)
        radius_squared = intercept + dx*dx + dy*dy
        if radius_squared <= 0:
            continue
        radius = float(np.sqrt(radius_squared))
        span, supported = best_arc(points, tangents, inside, corrected, radius)
        if span <= pi:
            continue
        residual = np.median(np.abs(np.linalg.norm(points[supported]-corrected, axis=1)-radius))
        score = (span, -residual)
        if best is None or score > best[0]:
            best = (score, corrected, radius)
    if best is None:
        return None
    (span, _), (cx, cy), radius = best
    return float(cx), float(cy), radius, float(np.degrees(span))


def ellipse_support(points, tangents, inside, ellipse):
    center, (a, b), angle = ellipse
    c, s = cos(radians(angle)), sin(radians(angle))
    dx, dy = (points-center).T
    tx, ty = tangents.T
    x, y = (dx*c + dy*s)/(a/2), (dy*c - dx*s)/(b/2)
    radius = np.hypot(x, y)
    nx, ny = x/(a/2), y/(b/2)
    alignment = np.abs(nx*(tx*c+ty*s) + ny*(ty*c-tx*s))
    inlier = inside & (np.abs(radius-1) <= max(.042, 1.6/(min(a,b)/2)))
    inlier &= alignment <= .49 * np.hypot(nx, ny)
    return contiguous_arc(inlier, np.arctan2(y, x))


def fit_elliptic_arc(contour, box, shape, area):
    """Fit the projected outline when a tilted face is partially hidden."""
    _, _, width, height = box
    if min(width, height) < 19 or len(contour) < 16:
        return None
    points = sample_boundary(contour)
    tangents = np.roll(points, -3, axis=0) - np.roll(points, 3, axis=0)
    tangents /= np.maximum(np.linalg.norm(tangents, axis=1, keepdims=True), 1e-6)
    x, y = points.T
    inside = (x > 1) & (x < shape[1]-2) & (y > 1) & (y < shape[0]-2)
    n = len(points)
    longest = max(width, height)

    def plausible(ellipse):
        _, (a, b), _ = ellipse
        return (.28*max(a,b) <= min(a,b) <= .88*max(a,b)
                and .92*longest <= max(a,b) <= 1.38*longest
                and .43*pi*a*b/4 <= area <= 1.12*pi*a*b/4)

    best = None
    windows = [np.linspace(0, int(n*portion)-1, min(56, int(n*portion)//2), dtype=int)
               for portion in (.46, .55)]
    for start in np.arange(12)*n//12:
        for window in windows:
            indices = (start + window) % n
            ellipse = cv2.fitEllipse(points[indices].astype(np.float32))
            if not plausible(ellipse):
                continue
            angle, supported = ellipse_support(points, tangents, inside, ellipse)
            if angle < .97*pi or np.count_nonzero(supported) < 12:
                continue
            ellipse = cv2.fitEllipse(points[supported].astype(np.float32))
            if not plausible(ellipse):
                continue
            angle, _ = ellipse_support(points, tangents, inside, ellipse)
            if angle > pi and (best is None or angle > best[0]):
                best = (angle, ellipse)
    return None if best is None else (best[1], float(np.degrees(best[0])))
