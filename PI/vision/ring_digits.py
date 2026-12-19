"""Conservative reading of the printed 1/2/3 inside a detected field ring."""
import cv2
import numpy as np

# Normalized 10 x 15 ink silhouettes from the field camera, in numeric order.
_MASKS = (
    "......##.. .....###.. ....####.. ########.. ########.. ......##.. ......###. ......###. ......###. ......###. ......###. ......###. ......###. .......### .......###",
    "..######.. .########. .##....##. ##.....### ##......## ##.....##. ......###. .....###.. ....###... ..####.... .####..... .##....... .##....... .######### ##########",
    "..#####... .#######.. ###...###. ##.....##. ##.....##. ......###. ....####.. ....#####. .......### .......### ##......## ##......## .##....##. .########. ..#####...",
)
_TEMPLATES = np.array([[list(line) for line in mask.split()] for mask in _MASKS]) == '#'


def _scores(gray, height):
    """Compare each digit's best orientation, keeping the original margin test."""
    ry, rx = (n // 2 for n in gray.shape)
    scores = np.zeros(len(_TEMPLATES))
    for angle in range(-15, 16, 5):
        patch = gray if not angle else cv2.warpAffine(
            gray, cv2.getRotationMatrix2D((rx, ry), angle, 1.0), (2*rx, 2*ry),
            borderMode=cv2.BORDER_REPLICATE)
        _, ink = cv2.threshold(patch, 0, 255, cv2.THRESH_BINARY_INV | cv2.THRESH_OTSU)
        left, top, w, h = cv2.boundingRect(ink)
        if not (.38*height <= h <= .64*height and .2*h <= w <= .9*h):
            continue
        mask = cv2.resize(ink[top:top+h, left:left+w], (10, 15), interpolation=cv2.INTER_AREA) > 100
        iou = (mask & _TEMPLATES).sum((1, 2)) / (mask | _TEMPLATES).sum((1, 2))
        scores = np.maximum(scores, iou)
    return scores


def ring_digit(frame, ring):
    if not ring.get('inner_box'):
        return 0
    x, y = map(round, ring['center'])
    _, _, width, height = ring['inner_box']
    rx, ry = round(width * .25), round(height * .32)
    if min(rx, ry) < 7 or x < rx or y < ry or x+rx > frame.shape[1] or y+ry > frame.shape[0]:
        return 0
    gray = cv2.cvtColor(frame[y-ry:y+ry, x-rx:x+rx], cv2.COLOR_BGR2GRAY)
    if np.ptp(gray) < 40:
        return 0
    scores = _scores(gray, height)
    second, best = scores.argsort()[-2:]
    if scores[best] < .64 or scores[best]-scores[second] < .14:
        return 0
    return int(best)+1
