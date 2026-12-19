"""Read-only six-colour preview. Forward the Pi's 8765 to localhost:18765 first."""
import argparse
import base64
import json
import sys
import threading
import time
import urllib.request
from collections import OrderedDict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np

PI = Path(__file__).resolve().parents[1] / 'PI'
sys.path.insert(0, str(PI))
from main import block_candidates
from vision.detector import COLORS, detect, detection_roi
from vision.localization import Localization

CONFIG = json.loads((PI / 'config/default.json').read_text(encoding='utf8'))['color_detection']
PAGE = Path(__file__).with_suffix('.html')
SOURCE = 'http://127.0.0.1:18765/video.mjpg'
latest = None
recent = OrderedDict()
pinned = OrderedDict()
lock = threading.Lock()


def capture():
    global latest
    while True:
        try:
            with urllib.request.urlopen(SOURCE, timeout=4) as stream:
                while line := stream.readline():
                    if not line.lower().startswith(b'content-length:'):
                        continue
                    size = int(line.split(b':')[1])
                    if not 0 < size <= 2000000:
                        break
                    stream.readline()
                    data = stream.read(size)
                    frame = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
                    if frame is not None and frame.shape[:2] == (480, 640):
                        latest = (time.monotonic(), data, frame)
        except (OSError, ValueError, cv2.error):
            pass
        time.sleep(.5)


def validate(hsv):
    if not isinstance(hsv, dict) or hsv.keys() != CONFIG['hsv'].keys():
        raise ValueError
    for color, bands in hsv.items():
        if len(bands) != len(CONFIG['hsv'][color]):
            raise ValueError
        for lo, hi in bands:
            if len(lo) != 3 or len(hi) != 3:
                raise ValueError
            for a, b, limit in zip(lo, hi, (179, 255, 255)):
                if type(a) is not int or type(b) is not int or not 0 <= a <= b <= limit:
                    raise ValueError


def analyze(frame, hsv, color, point, black_filter=None):
    validate(hsv)
    if black_filter is None:
        black_filter = CONFIG['black_filter']
    limits = {'min_dark_percent': 100, 'min_contrast': 255}
    if not isinstance(black_filter, dict) or black_filter.keys() != limits.keys():
        raise ValueError
    if any(type(v) is not int or not 0 <= v <= limits[k] for k, v in black_filter.items()):
        raise ValueError
    reports = []
    settings = dict(CONFIG, black_filter=black_filter, hsv={name: hsv[name] for name in CONFIG['hsv']})
    loc = Localization(frame.shape, printed_only=True)
    detect(frame, None, settings, localization=loc, scan_printed=False, use_localized_blocks=True,
           black_reports=reports)
    blocks = block_candidates(loc.result()['blocks'], frame.shape)
    x, y, w, h = detection_roi(frame, settings)
    pixels = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = np.zeros(frame.shape[:2], np.uint8)
    roi = pixels[y:y+h, x:x+w]
    for lo, hi in hsv[color]:
        mask[y:y+h, x:x+w] |= cv2.inRange(roi, tuple(lo), tuple(hi))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    px, py = point
    if not (0 <= px < 640 and 0 <= py < 480):
        raise ValueError
    return dict(black_reports=reports, blocks=[{k: b[k] for k in ('center', 'box', 'color')} for b in blocks],
                pixel=pixels[py, px].tolist(), point=point, coverage=round(np.count_nonzero(mask)*100/(w*h), 2),
                mask=base64.b64encode(cv2.imencode('.png', mask)[1]).decode())


def get_frame(key):
    with lock:
        if key:
            pair = pinned.get(key) or recent.get(key)
            if pair is None:
                return None
            pinned[key] = pair
            if len(pinned) > 6:
                pinned.popitem(last=False)
        else:
            pair = latest
            if not pair or time.monotonic()-pair[0] > 1:
                return None
            recent[str(pair[0])] = pair
            if len(recent) > 24:
                recent.popitem(last=False)
        return pair


class Handler(BaseHTTPRequestHandler):
    def reply(self, body, mime='application/json', status=200):
        data = body if isinstance(body, bytes) else json.dumps(body).encode()
        self.send_response(status)
        self.send_header('Content-Type', mime)
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        path = self.path.split('?')[0]
        if path == '/':
            self.reply(PAGE.read_bytes(), 'text/html; charset=utf-8')
        elif path == '/config':
            self.reply(dict(hsv=CONFIG['hsv'], reference=CONFIG['reference'], colors=COLORS,
                            black_filter=CONFIG['black_filter']))
        else:
            self.send_error(404)

    def do_POST(self):
        if self.path != '/frame' or self.headers.get_content_type() != 'application/json':
            return self.send_error(400)
        try:
            length = int(self.headers.get('Content-Length', 0))
            if not 0 < length <= 4096:
                raise ValueError
            req = json.loads(self.rfile.read(length))
            pair = get_frame(req.get('freeze'))
            if pair is None:
                return self.reply(dict(error='expired' if req.get('freeze') else 'offline'), status=503)
            stamp, data, frame = pair
            result = analyze(frame, req['hsv'], req['color'], req['point'], req.get('black_filter'))
            self.reply(dict(result, id=str(stamp), image=base64.b64encode(data).decode()))
        except (KeyError, TypeError, ValueError, IndexError):
            self.send_error(400)
        except (ConnectionResetError, BrokenPipeError, ConnectionAbortedError):
            pass

    def log_message(self, *args):
        pass


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=18766)
    args = parser.parse_args()
    cv2.setNumThreads(1)
    threading.Thread(target=capture, daemon=True).start()
    ThreadingHTTPServer(('127.0.0.1', args.port), Handler).serve_forever()
