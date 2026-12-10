"""Loopback-only preview of the recognition service's latest JPEG.

Run on the Pi and access through an SSH local port forward. Does not open a camera.
"""
import argparse
import json
import os
import socket
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

HTML = r'''<!doctype html>
<html lang="zh-CN">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>树莓派视觉定位</title>
<style>
  * { box-sizing: border-box; }
  :root { color-scheme: dark; --muted: #a9b9c9; --line: #2d3c4c; }
  body { margin: 0; background: #111923; color: #f0f5fb; font: 15px/1.55 system-ui, sans-serif; }
  main { max-width: 1200px; margin: auto; padding: clamp(12px, 3vw, 32px); }
  header, .heading, .legend { display: flex; align-items: center; gap: 12px; flex-wrap: wrap; }
  header, .heading { justify-content: space-between; }
  h1, h2, p, figure, dl, dd { margin: 0; }
  h1 { font-size: clamp(21px, 3vw, 30px); }
  h2 { font-size: 16px; }
  #status { display: flex; gap: 7px; align-items: center; color: #ffc77a; font-size: 13px; }
  #status[data-live="true"] { color: #8ce6b4; }
  #status::before { content: ""; width: 7px; height: 7px; border-radius: 50%; background: currentColor; }
  .layout { display: grid; grid-template-columns: minmax(0, 1fr) minmax(228px, .37fr); gap: 16px; margin-top: 16px; align-items: start; }
  .feed { min-width: 0; }
  .screen { position: relative; aspect-ratio: 4 / 3; background: #060a10; border: 1px solid var(--line); border-radius: 12px; overflow: hidden; }
  .screen img, .screen canvas { position: absolute; inset: 0; width: 100%; height: 100%; object-fit: contain; }
  .screen canvas { pointer-events: none; }
  figcaption { color: var(--muted); font-size: 12px; margin-top: 9px; }
  .legend { gap: 7px 14px; margin-top: 4px; font-size: 12px; color: var(--muted); }
  .legend i, h2 i { display: inline-block; width: .65em; height: .65em; margin-right: .35em; border-radius: 2px; background: var(--ink); }
  aside { display: grid; gap: 10px; min-width: 0; }
  .card { padding: 12px; background: #182330; border: 1px solid var(--line); border-radius: 10px; }
  .block { --ink: #4ce7ff; }
  .ring { --ink: #ff7dcd; }
  .state { color: var(--muted); font-size: 12px; }
  [data-found="true"] .state { color: var(--ink); }
  dl { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 8px; margin-top: 6px; }
  dt, .center { color: var(--muted); font-size: 12px; }
  dd { font-size: 22px; line-height: 1.35; font-variant-numeric: tabular-nums; }
  [data-found="true"] dd { color: var(--ink); }
  .center { margin-top: 7px; }
  .target-list { margin: 9px 0 0; padding: 7px 0 0; list-style: none; border-top: 1px solid var(--line); }
  .target-list li { color: var(--muted); margin-top: 3px; font: 12px/1.5 ui-monospace, monospace; }
  .qr output { display: block; overflow-wrap: anywhere; white-space: pre-wrap; color: var(--muted); margin-top: 5px; }
  @media (max-width: 700px) { .layout { grid-template-columns: 1fr; } aside { grid-template-columns: 1fr 1fr; } .qr { grid-column: 1 / -1; } }
  @media (max-width: 380px) { .card { padding: 8px; } .layout { gap: 10px; } header { gap: 3px 12px; } }
</style>
<main>
  <header><h1>树莓派视觉定位</h1><span id="status" role="status">正在连接</span></header>
  <div class="layout">
    <figure class="feed">
      <div class="screen">
        <img id="camera" alt="树莓派摄像头实时画面">
        <canvas id="overlay" width="640" height="480" aria-hidden="true"></canvas>
      </div>
      <figcaption>以白色十字为原点。向右为 +X，向上为 +Y。单位是像素。</figcaption>
      <div class="legend" aria-label="颜色编号"><span>颜色编号</span>
        <span><i style="--ink:#f15050"></i>1 红</span><span><i style="--ink:#f5cf4f"></i>2 黄</span>
        <span><i style="--ink:#447fe9"></i>3 蓝</span><span><i style="--ink:#4fc681"></i>4 绿</span>
        <span><i style="--ink:#080808;outline:1px solid #8999a9"></i>5 黑</span><span><i style="--ink:#67d4ec"></i>6 浅蓝</span>
      </div>
    </figure>
    <aside aria-label="识别结果">
      <section class="card block" id="block">
        <div class="heading"><h2><i></i>圆形物块</h2><span class="state">未检测</span></div>
        <dl><div><dt>ΔX / px</dt><dd class="dx">—</dd></div><div><dt>ΔY / px</dt><dd class="dy">—</dd></div></dl>
        <p class="center">圆心 —</p>
        <ul class="target-list" aria-label="其他物块的像素偏移" hidden></ul>
      </section>
      <section class="card ring" id="ring">
        <div class="heading"><h2><i></i>圆环靶标</h2><span class="state">未检测</span></div>
        <dl><div><dt>ΔX / px</dt><dd class="dx">—</dd></div><div><dt>ΔY / px</dt><dd class="dy">—</dd></div></dl>
        <p class="center">圆心 —</p>
        <ul class="target-list" aria-label="其他圆环的像素偏移" hidden></ul>
      </section>
      <section class="card qr"><h2>二维码</h2><output id="qr">未检测</output></section>
    </aside>
  </div>
</main>
<script>
  const image = document.querySelector('#camera');
  const overlay = document.querySelector('#overlay');
  const context = overlay.getContext('2d');
  const statusLabel = document.querySelector('#status');
  const qr = document.querySelector('#qr');
  const signed = value => (value > 0 ? '+' : '') + value;
  const colors = {Red:'红色', Yellow:'黄色', Blue:'蓝色', Green:'绿色', Black:'黑色', 'Light Blue':'浅蓝色', White:'白色'};
  function updateTarget(id, target) {
    const card = document.getElementById(id);
    card.dataset.found = Boolean(target);
    card.querySelector('.state').textContent = target ? (colors[target.color] || '已检测') : '未检测';
    card.querySelector('.dx').textContent = target ? signed(target.dx) : '—';
    card.querySelector('.dy').textContent = target ? signed(target.dy) : '—';
    card.querySelector('.center').textContent = target ? '圆心 (' + target.center.join(', ') + ')' : '圆心 —';
  }
  function updateTargets(id, primary, targets) {
    updateTarget(id, primary);
    if (primary && id === 'ring') {
      document.querySelector('#ring .state').textContent = targets.length > 1
        ? targets.length + ' 个 · 最近目标' : '已定位';
    }
    const list = document.querySelector('#' + id + ' .target-list');
    list.replaceChildren(...targets.slice(1).map(target => {
      const item = document.createElement('li');
      const label = id === 'ring' ? '其他圆环' : (colors[target.color] || '其他物块');
      item.textContent = label + '  ' + signed(target.dx) + ' / ' + signed(target.dy) + ' px';
      return item;
    }));
    list.hidden = targets.length < 2;
  }
  function connectVideo() {
    image.src = '/video.mjpg?t=' + Date.now();
  }
  image.addEventListener('error', () => setTimeout(connectVideo, 900));
  connectVideo();

  function line(x1, y1, x2, y2) {
    context.beginPath();
    context.moveTo(x1, y1);
    context.lineTo(x2, y2);
    context.stroke();
  }
  function ellipse(geometry) {
    const [[x, y], [width, height], angle] = geometry;
    context.beginPath();
    context.ellipse(x, y, width/2, height/2, angle*Math.PI/180, 0, 2*Math.PI);
    context.stroke();
  }
  function drawResults(data) {
    context.clearRect(0, 0, overlay.width, overlay.height);
    if (!data) return;
    const [ox, oy] = data.frame_center;
    for (const [kind, targets] of [['block', data.blocks || []], ['ring', data.rings || []]]) {
      context.strokeStyle = context.fillStyle = kind === 'block' ? '#4ce7ff' : '#ff7dcd';
      for (const [index, target] of targets.entries()) {
        const [cx, cy] = target.center;
        const [x, y, w, h] = target.box;
        context.lineWidth = 2;
        if (kind === 'block') {
          context.strokeRect(x, y, w-1, h-1);
          if (target.face_ellipse) ellipse(target.face_ellipse);
          context.lineWidth = 1;
          line(x, y, x+w-1, y+h-1);
          line(x, y+h-1, x+w-1, y);
        } else if (target.outer_ellipse) {
          ellipse(target.outer_ellipse);
          if (target.inner_ellipse) ellipse(target.inner_ellipse);
        } else {
          ellipse([[x+w/2, y+h/2], [w, h], 0]);
        }
        if (index === 0) line(ox, oy, cx, cy);
        context.beginPath();
        context.arc(cx, cy, 4, 0, 2*Math.PI);
        context.fill();
      }
    }
    for (const [color, width] of [['#18202a', 4], ['#fff', 1]]) {
      context.strokeStyle = color;
      context.lineWidth = width;
      line(ox-10, oy, ox+10, oy);
      line(ox, oy-10, ox, oy+10);
    }
    if (data.selected_color) {
      context.font = '16px system-ui, sans-serif';
      context.fillStyle = '#e8ee92';
      context.fillText('Color ID: ' + data.selected_color, 10, 22);
    }
  }
  async function refresh() {
    let data = null;
    let message = '正在等待识别';
    try {
      const response = await fetch('/localization', {cache: 'no-store', signal: AbortSignal.timeout(1500)});
      if (response.ok) {
        const result = await response.json();
        if (result.age <= .65) {
          data = result;
          message = result.block_debug ? '物块调试中' : '相机在线';
        }
      }
    } catch {
      message = '连接中断';
    }
    if (!lastOnline && data && !image.naturalWidth) {
      connectVideo();
    }
    lastOnline = Boolean(data);
    statusLabel.dataset.live = lastOnline;
    statusLabel.textContent = message;
    drawResults(data);
    updateTargets('block', data?.block, data?.blocks || []);
    updateTargets('ring', data?.ring, data?.rings || []);
    qr.textContent = data?.qr || '未检测';
    setTimeout(refresh, data ? 65 : 250);
  }
  let lastOnline = false;
  refresh();
</script>
</html>'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--image', default='/dev/shm/cpi-vision-preview.jpg')
    parser.add_argument('--video', default='/dev/shm/cpi-vision-video.jpg')
    parser.add_argument('--port', type=int, default=8765)
    args = parser.parse_args()
    image = Path(args.image)
    video = Path(args.video)
    localization = image.with_suffix('.json')

    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def do_GET(self):
            url = urlsplit(self.path)
            route = url.path
            if route == '/preview':
                self.preview(parse_qs(url.query).get('after', [''])[0])
                return
            if route == '/stream.mjpg':
                self.stream(image)
                return
            if route == '/video.mjpg':
                self.stream(video)
                return
            try:
                if route == '/':
                    content, mime = HTML.encode('utf-8'), 'text/html; charset=utf-8'
                elif route == '/image.jpg':
                    content, mime = image.read_bytes(), 'image/jpeg'
                elif route == '/status':
                    modified = image.stat().st_mtime
                    content = json.dumps(dict(modified=modified, age=time.time()-modified)).encode()
                    mime = 'application/json'
                elif route == '/localization':
                    result = json.loads(localization.read_text(encoding='utf-8'))
                    result['age'] = max(0, time.time() - result['captured_at'])
                    content = json.dumps(result).encode()
                    mime = 'application/json'
                else:
                    self.send_error(404)
                    return
            except (OSError, ValueError, KeyError):
                self.send_error(503, 'Waiting for recognition frame')
                return
            self.reply(200, content, mime)

        def reply(self, status, content=b'', mime='application/octet-stream', metadata=None):
            self.send_response(status)
            self.send_header('Content-Type', mime)
            if status != 204:
                self.send_header('Content-Length', str(len(content)))
            self.send_header('Cache-Control', 'no-store')
            if metadata is not None:
                self.send_header('X-Vision-Result', metadata)
            self.end_headers()
            try:
                self.wfile.write(content)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def preview(self, after):
            deadline = time.monotonic() + 1
            while time.monotonic() < deadline:
                try:
                    metadata = localization.read_text(encoding='utf-8')
                    result = json.loads(metadata)
                    frame_id = result['preview_id']
                    if frame_id != after and time.time() - result['captured_at'] < 2:
                        with image.open('rb') as source:
                            if str(os.fstat(source.fileno()).st_mtime_ns) == frame_id:
                                frame = source.read()
                                self.reply(200, frame, 'image/jpeg', metadata)
                                return
                except (OSError, ValueError, KeyError):
                    pass
                time.sleep(.012)
            self.reply(204)

        def stream(self, source_path):
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Connection', 'close')
            self.close_connection = True
            self.end_headers()
            self.connection.settimeout(3)
            self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.connection.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 64*1024)
            previous = None
            last_frame = time.monotonic()
            try:
                while time.monotonic() - last_frame < 5:
                    try:
                        with source_path.open('rb') as source:
                            modified = os.fstat(source.fileno()).st_mtime_ns
                            fresh = time.time() - modified/1e9 < 1
                            data = source.read() if fresh and modified != previous else None
                    except OSError:
                        data = None
                    if data:
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                         + str(len(data)).encode() + b'\r\n\r\n' + data + b'\r\n')
                        self.wfile.flush()
                        previous = modified
                        last_frame = time.monotonic()
                    time.sleep(.006)
            except (OSError, TimeoutError):
                return

        def log_message(self, *args):
            pass

    print(f'Preview ready: http://127.0.0.1:{args.port}', flush=True)
    ThreadingHTTPServer(('127.0.0.1', args.port), Handler).serve_forever()


if __name__ == '__main__':
    main()
