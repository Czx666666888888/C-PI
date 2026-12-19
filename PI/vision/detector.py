"""Six-color HSV detector. Offsets are pixels: +x right, +y up."""
import cv2
import numpy as np

COLORS = {'Red': 1, 'Yellow': 2, 'Blue': 3, 'Green': 4, 'Black': 5, 'Light Blue': 6}
GRIPPER_CX, GRIPPER_CY = 290, 260
DEFAULT_HSV = {
    'Red': [[[0, 100, 50], [10, 255, 255]], [[170, 100, 50], [179, 255, 255]]],
    'Yellow': [[[20, 100, 80], [34, 255, 255]]],
    'Blue': [[[100, 130, 60], [130, 255, 255]]],
    'Green': [[[35, 80, 60], [84, 255, 255]]],
    'Black': [[[0, 0, 0], [179, 100, 115]]],
    'Light Blue': [[[85, 45, 210], [112, 129, 255]]],
}


DEFAULT_BLACK_FILTER = {'min_dark_percent': 15, 'min_contrast': 50}


def black_allowed(frame, center, box, limits, reports=None):
    """Compare the fitted face with a local annulus on the unannotated frame."""
    cx, cy = center
    rx, ry = box[2] / 2, box[3] / 2
    height, width = frame.shape[:2]
    x0, x1 = max(0, int(cx-1.5*rx)), min(width, int(cx+1.5*rx)+1)
    y0, y1 = max(0, int(cy-1.5*ry)), min(height, int(cy+1.5*ry)+1)
    if rx <= 0 or ry <= 0 or x1 <= x0 or y1 <= y0:
        return False
    # HSV V equals the maximum BGR channel. Only process the candidate crop.
    value = cv2.cvtColor(frame[y0:y1, x0:x1], cv2.COLOR_BGR2HSV)[:, :, 2]
    y, x = np.ogrid[y0:y1, x0:x1]
    r2 = ((x-cx)/rx)**2 + ((y-cy)/ry)**2
    inside = value[r2 < .85]
    outside = value[(r2 > 1.4) & (r2 < 2.25)]
    if not inside.size or not outside.size:
        return False
    dark = 100 * np.count_nonzero(inside < 75) / inside.size
    contrast = float(np.median(outside)) - float(np.median(inside))
    reasons = []
    if dark < limits['min_dark_percent']:
        reasons.append('dark')
    if contrast < limits['min_contrast']:
        reasons.append('contrast')
    if reports is not None:
        reports.append(dict(center=center, box=box, dark=round(dark, 2),
                            contrast=contrast, reasons=reasons))
    return not reasons


def select_target(positions, requested=None):
    for name in ([requested] if requested else list(COLORS)):
        if name in positions:
            dx, dy = positions[name]
            if -32768 <= dx <= 32767 and -32768 <= dy <= 32767:
                return COLORS[name], 1, int(dx), int(dy)
    return 0, 0, 0, 0


def detection_roi(frame, settings):
    h, w = frame.shape[:2]
    x0, y0, rw, rh = settings.get('roi', [0, 0, w, h])
    if min(x0, y0) < 0 or min(rw, rh) <= 0 or x0 + rw > w or y0 + rh > h:
        raise ValueError('color ROI outside frame')
    return x0, y0, rw, rh


def detect_rings(frame, settings, localization):
    x, y, w, h = detection_roi(frame, settings or {})
    gray = cv2.cvtColor(frame[y:y+h, x:x+w], cv2.COLOR_BGR2GRAY)
    localization.update_printed(gray, (x, y))
    annotated = frame.copy()
    localization.draw(annotated)
    return annotated


def detect(frame, requested=None, settings=None, *, localization=None, scan_printed=True,
           use_localized_blocks=False, previous_block=None, tracker=None, black_reports=None):
    settings = settings or {}
    limits = settings.get('black_filter', DEFAULT_BLACK_FILTER)

    def accept_black(block):
        return black_allowed(frame, block['center'], block['box'], limits, black_reports)

    if tracker is not None and tracker.anchor is not None:
        requested = tracker.anchor['color']
        settings = tracker.search(settings)
    x0, y0, rw, rh = detection_roi(frame, settings)
    ref_x, ref_y = settings.get('reference', [GRIPPER_CX, GRIPPER_CY])
    region = frame[y0:y0+rh, x0:x0+rw]
    hsv = cv2.cvtColor(region, cv2.COLOR_BGR2HSV)
    gray = cv2.cvtColor(region, cv2.COLOR_BGR2GRAY) if localization is not None else None
    annotated = frame.copy()
    positions = {}
    kernel = np.ones((3, 3), np.uint8)
    # In BLOCK mode the controller uses LOCALIZATION.blocks[0], not TARGET.
    # Filter before fitting so both packets lose the target together.
    single_color = requested if use_localized_blocks and not scan_printed else None
    for name, ranges in settings.get('hsv', DEFAULT_HSV).items():
        if name not in COLORS:
            raise ValueError('unknown color: ' + name)
        if single_color and name != single_color:
            continue
        mask = np.zeros((rh, rw), dtype=np.uint8)
        for low, high in ranges:
            mask |= cv2.inRange(hsv, np.array(low, np.uint8), np.array(high, np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        if localization is not None:
            localization.update(mask, name, (x0, y0), gray)
        if use_localized_blocks:
            continue  # Use the localized top face; no second pass over color blobs.
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        candidates = []
        for contour in contours:
            area = cv2.contourArea(contour)
            if area < settings.get('min_area', 500) or area > rw * rh * settings.get('max_area_ratio', .6):
                continue
            x, y, cw, ch = cv2.boundingRect(contour)
            # A black frame/background and QR patterns must not become a black block.
            if name == 'Black' and (x <= 0 or y <= 0 or x+cw >= rw or y+ch >= rh):
                continue
            if cv2.countNonZero(mask[y:y+ch, x:x+cw]) / (cw * ch) < (.85 if name == 'Black' else settings.get('min_fill_ratio', .55)):
                continue
            if name == 'Black' and not black_allowed(
                    frame, (x0+x+cw//2, y0+y+ch//2), (x0+x, y0+y, cw, ch), limits):
                continue
            candidates.append((area, x, y, cw, ch))
        if candidates:
            _, x, y, cw, ch = max(candidates)
            cx, cy = x0+x+cw//2, y0+y+ch//2
            positions[name] = (cx-ref_x, ref_y-cy)
            cv2.rectangle(annotated, (x0+x, y0+y), (x0+x+cw, y0+y+ch), (255, 255, 255), 2)
            cv2.putText(annotated, name, (x0+x, max(15, y0+y-5)), cv2.FONT_HERSHEY_SIMPLEX, .5, (255, 0, 255), 1)
    if localization is None:
        cv2.drawMarker(annotated, (ref_x, ref_y), (255, 255, 255))
    else:
        if scan_printed:
            localization.update_printed(gray, (x0, y0))
        if not single_color and tracker is None:
            neutral = cv2.inRange(hsv, (0, 0, 155), (179, 45, 255))
            neutral = cv2.morphologyEx(neutral, cv2.MORPH_OPEN, kernel)
            localization.update(neutral, 'White', (x0, y0), gray)
        localization.draw(annotated, select_primary=use_localized_blocks, previous=previous_block,
                          requested=requested, tracker=tracker, accept_black=accept_black)
        if use_localized_blocks:
            target = localization.targets['block']
            if target is None or target['color'] not in COLORS or (requested and target['color'] != requested):
                return (0, 0, 0, 0), positions, annotated
            cx, cy = target['center']
            positions[target['color']] = (round(cx-ref_x), round(ref_y-cy))
    return select_target(positions, requested), positions, annotated
