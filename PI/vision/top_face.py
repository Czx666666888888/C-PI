"""Separate an oblique round top face from the attached colored side wall."""
from math import cos, hypot, pi, radians, sin

import cv2
import numpy as np

from vision.round_arc import ellipse_support, sample_boundary


RIM_PHASE = np.arange(72) * (2*pi/72)
RIM_X, RIM_Y = np.cos(RIM_PHASE), np.sin(RIM_PHASE)


def fit_face(contour):
    if len(contour) < 12:
        return None
    ellipse = cv2.fitEllipse(contour)
    center, (a, b), angle = ellipse
    if min(a, b) < 12 or min(a, b) < .26 * max(a, b):
        return None
    if not .85 <= cv2.contourArea(contour) / (pi * a * b / 4) <= 1.08:
        return None
    dx, dy = (sample_boundary(contour) - center).T
    theta = radians(angle)
    c, s = cos(theta), sin(theta)
    radii = np.hypot((dx*c+dy*s)/(a/2), (dy*c-dx*s)/(b/2))
    error = float(np.quantile(np.abs(radii-1), .85))
    if error > max(.085, 2/min(a,b)):
        return None
    return ellipse, error


def face_bounds(ellipse):
    (cx, cy), (a, b), angle = ellipse
    c, s = cos(radians(angle)), sin(radians(angle))
    rx, ry = hypot(a*c, b*s)/2, hypot(a*s, b*c)/2
    x, y = round(cx-rx), round(cy-ry)
    return x, y, round(cx+rx)-x+1, round(cy+ry)-y+1


def find_black_face(gray, contour, box):
    """Use the inner rim against the attached wall to distinguish cap from silhouette."""
    x, y, w, h = box
    size = min(w, h)
    if size < 30 or size < .55*max(w, h):
        return None
    left, top = max(0, x-6), max(0, y-6)
    crop = cv2.GaussianBlur(gray[top:y+h+6, left:x+w+6], (5, 5), 1)
    circles = cv2.HoughCircles(crop, cv2.HOUGH_GRADIENT, 1, 3, param1=26, param2=10,
                               minRadius=int(.34*size), maxRadius=int(.51*size))
    if circles is None:
        return None
    mask = np.zeros_like(crop)
    cv2.drawContours(mask, [contour], -1, 255, cv2.FILLED, offset=(-left, -top))
    cx, cy, r = circles[0, :24].T[..., None]

    def sample(scale):
        cols = np.rint(cx + scale*r*RIM_X).astype(int).clip(0, crop.shape[1]-1)
        rows = np.rint(cy + scale*r*RIM_Y).astype(int).clip(0, crop.shape[0]-1)
        return crop[rows, cols].astype(int), mask[rows, cols] != 0

    inner, inside = sample(.88)
    outer, wall = sample(1.12)
    _, attached = sample(1.22)
    edge = np.abs(inner-outer) >= 11
    # Count consistent contrast polarity on the wall. The background should be brighter.
    internal = np.maximum(((inner-outer >= 14) & wall & attached).sum(axis=1),
                          ((outer-inner >= 14) & wall & attached).sum(axis=1))
    external = ((outer-inner >= 20) & ~wall).sum(axis=1)
    valid = ((inside.sum(axis=1) >= 68) & (internal >= 14) & (external >= 19)
             & (edge.sum(axis=1) >= 50) & (r[:, 0] >= .37*size))
    valid &= pi*r[:, 0]**2 >= 500
    if not valid.any():
        return None
    scores = edge.sum(axis=1) + .6*internal
    i = np.argmax(np.where(valid, scores, -1))
    u, v, radius = map(float, circles[0, i])
    return ((u+left, v+top), (2*radius, 2*radius), 0.0)


def find_light_blue_face(gray, contour, box):
    """Seek a circular cap in either contrast polarity, including lateral views."""
    x, y, w, h = box
    if min(w, h) < 24:
        return None
    component = np.zeros((h, w), np.uint8)
    cv2.drawContours(component, [contour], -1, 255, cv2.FILLED, offset=(-x, -y))
    local = cv2.GaussianBlur(gray[y:y+h, x:x+w], (5, 5), 0)
    low, high = np.percentile(local[component != 0], (5, 95))
    if high - low < 6:
        return None
    area = cv2.contourArea(contour)
    candidates = []
    for level in np.unique(np.linspace(low, high, 11).astype(int))[1:-1]:
        for polarity in (cv2.CMP_GE, cv2.CMP_LE):
            part = cv2.bitwise_and(cv2.compare(local, int(level), polarity), component)
            padded = cv2.copyMakeBorder(part, 1, 1, 1, 1, cv2.BORDER_CONSTANT, value=0)
            distances = cv2.distanceTransform(padded, cv2.DIST_L2, 5)
            _, r, _, (i, j) = cv2.minMaxLoc(distances)
            if max(500, .24*area) <= pi*r*r <= .82*area:
                candidates.append((i-1, j-1, r))
    if len(candidates) < 3:
        return None
    points = np.asarray(candidates)
    delta = points[:, None, :] - points[None, :, :]
    same = np.sum(delta**2, axis=2) <= np.maximum(3, .16*points[:, 2:3])**2
    votes = same.sum(axis=1)
    # Prefer a broad, repeatable cap to a small disk inside the remaining side wall.
    idx = np.argmax(np.where(votes >= 3, votes * points[:, 2]**2, 0))
    if votes[idx] < 3:
        return None
    cx, cy, r = np.median(points[same[idx]], axis=0)
    # Require evidence on the inner rim as well as the outer silhouette.
    def sample(scale):
        cols = np.rint(cx + scale*r*RIM_X).astype(int)
        rows = np.rint(cy + scale*r*RIM_Y).astype(int)
        valid = (cols >= 0) & (cols < w) & (rows >= 0) & (rows < h)
        cols, rows = cols.clip(0, w-1), rows.clip(0, h-1)
        return local[rows, cols].astype(int), valid & (component[rows, cols] != 0)

    inner, inside = sample(.8)
    outer, attached = sample(1.18)
    edge = inside & attached & (np.abs(inner-outer) >= 4)
    if inside.sum() < 65 or edge.sum() < 8 or (edge | ~attached).sum() < 45:
        return None
    return ((float(cx+x), float(cy+y)), (float(2*r), float(2*r)), 0.0)


def find_top_face(gray, contour, box):
    x, y, w, h = box
    if w < 30 or h < 24:
        return None
    # Use a solid footprint to bridge small highlights and low-saturation spots.
    component = np.zeros((h, w), np.uint8)
    cv2.drawContours(component, [contour], -1, 255, cv2.FILLED, offset=(-x, -y))
    local = cv2.GaussianBlur(gray[y:y+h, x:x+w], (3, 3), 0)
    pixels = local[component != 0]
    levels = np.unique(np.percentile(pixels, (8, 16, 25, 40, 50, 60, 70, 80, 90, 96)).astype(int))
    best = None
    footprint_area = cv2.contourArea(contour)
    kernel = np.ones((3, 3), np.uint8)
    for level in levels if levels[-1] - levels[0] >= 10 else ():
        for polarity in (cv2.CMP_GE, cv2.CMP_LE):
            face_mask = cv2.compare(local, int(level), polarity)
            face_mask = cv2.bitwise_and(face_mask, component)
            face_mask = cv2.morphologyEx(face_mask, cv2.MORPH_CLOSE, kernel)
            candidates, _ = cv2.findContours(face_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for candidate in candidates:
                bx, by, bw, bh = cv2.boundingRect(candidate)
                if bw < .72*w or bh > .88*h or by > .14*h or by+bh > .93*h:
                    continue
                if cv2.contourArea(candidate) < .18 * footprint_area:
                    continue
                fit = fit_face(candidate)
                if fit is None:
                    continue
                ellipse, error = fit
                (cx, cy), axes, angle = ellipse
                if abs(cx-(w-1)/2) > .18*w:
                    continue
                score = (error + .06*(1-bw/w), -bw)
                if best is None or score < best[0]:
                    best = (score, ((cx+x, cy+y), axes, angle))
    if best is not None:
        return best[1]
    rim = find_rim(gray, component, contour, box, footprint_area)
    if rim is None:
        return None
    (cx, cy), axes, angle = rim
    return (cx+x, cy+y), axes, angle


def find_rim(gray, component, contour, box, footprint_area):
    """Verify a silhouette arc against the internal rim, regardless of its direction."""
    x, y, width, height = box
    if min(width, height) < 34 or len(contour) < 24:
        return None
    # Keep context outside the color box so its silhouette remains visible to Canny.
    left, top = max(0, x-5), max(0, y-5)
    dx0, dy0 = x-left, y-top
    crop = cv2.GaussianBlur(gray[top:y+height+5, left:x+width+5], (3, 3), 0)
    edges = cv2.Canny(crop, 13, 35)
    distance = cv2.distanceTransform(255-edges, cv2.DIST_L2, 3)
    mask = np.zeros_like(crop)
    mask[dy0:dy0+height, dx0:dx0+width] = component
    inside_distance = cv2.distanceTransform(mask, cv2.DIST_L2, 3)
    points = sample_boundary(contour) - (x, y)
    tangents = np.roll(points, -3, axis=0) - np.roll(points, 3, axis=0)
    tangents /= np.maximum(np.linalg.norm(tangents, axis=1, keepdims=True), 1e-6)
    inside = np.ones(len(points), dtype=bool)
    axis_span = max(width, height)
    length = len(points)
    proposals = []
    windows = [np.arange(0, int(length * portion), 3) for portion in (.23, .30, .38)]
    fit_points = points.astype(np.float32)
    for start in np.arange(24)*length//24:
        for window in windows:
            if len(window) < 5:
                continue
            ellipse = cv2.fitEllipse(fit_points[(start + window) % length])
            (cx, cy), (a, b), _ = ellipse
            area = pi*a*b/4
            if (.45*axis_span < max(a,b) <= 1.07*axis_span and min(a,b) >= .30*max(a,b)
                    and .26*footprint_area <= area <= .88*footprint_area
                    and 0 <= cx < width and 0 <= cy < height):
                proposals.append(ellipse)
    if not proposals:
        return None

    # Sample the image for all plausible ellipses in one pass.
    parameters = np.array([(*center, *axes, angle) for center, axes, angle in proposals])
    cx, cy, a, b, angle = parameters.T[..., None]
    largest_axis = np.maximum(a, b)
    theta = np.deg2rad(angle)
    c, s = np.cos(theta), np.sin(theta)
    dx, dy = RIM_X*a/2, RIM_Y*b/2
    dx, dy = dx*c-dy*s, dx*s+dy*c
    cols = np.rint(cx+dx).astype(int) + dx0
    rows = np.rint(cy+dy).astype(int) + dy0
    crop_h, crop_w = crop.shape
    valid = (cols >= 0) & (cols < crop_w) & (rows >= 0) & (rows < crop_h)
    cols, rows = np.clip(cols, 0, crop_w-1), np.clip(rows, 0, crop_h-1)
    inner_cols = np.clip(np.rint(cx+.86*dx).astype(int) + dx0, 0, crop_w-1)
    inner_rows = np.clip(np.rint(cy+.86*dy).astype(int) + dy0, 0, crop_h-1)
    visible = valid.sum(axis=1)
    within_block = ((mask[inner_rows, inner_cols] != 0) & valid).sum(axis=1)
    along_edge = (distance[rows, cols] <= np.maximum(2.3, .026*largest_axis)) & valid
    interior = inside_distance[rows, cols] > np.maximum(4, .044*largest_axis)
    edge_count = along_edge.sum(axis=1)
    # Require an edge inside the silhouette as well as support from the outer contour.
    supported = ((visible >= .85*len(RIM_X)) & (within_block >= .92*visible)
                 & ((along_edge & interior).sum(axis=1) >= 8) & (edge_count >= 41))
    best = None
    for index in np.flatnonzero(supported):
        ellipse = proposals[index]
        span, _ = ellipse_support(points, tangents, inside, ellipse)
        if span >= radians(115):
            score = edge_count[index] + .025*np.degrees(span)
            if best is None or score > best[0]:
                best = (score, ellipse)
    return None if best is None else best[1]
