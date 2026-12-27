"""OPS9 Windows desktop monitor. Serial ports are receive-only."""
import argparse
import csv
import math
import queue
import threading
import time
import tkinter as tk
from collections import deque
from tkinter import filedialog, messagebox, ttk

from model import Decoder, demo_packet, map_point, state

BG = '#101827'
PANEL = '#192539'
GRID = '#2c3c53'
TEXT = '#e3ecf7'
MUTED = '#9aaec5'
CYAN = '#38d3cb'
ORANGE = '#ffbb66'


class Monitor:
    def __init__(self, root, demo=False):
        self.root = root
        root.title('C-PI · OPS9 定位调试台')
        root.geometry('1220x820')
        root.minsize(1000, 720)
        root.configure(bg=BG)
        self.events = queue.Queue(maxsize=512)
        self.stop = threading.Event()
        self.thread = None
        self.connected = self.demo = False
        self.session_source = None
        self.pose = None
        self.history = deque(maxlen=10000)
        self.origin = (0, 0, 0)
        self.counters = (0, 0, 0, 0)
        self.rate_samples = deque(maxlen=1000)
        self.dropped = 0
        self.started = time.monotonic()
        self.status_note = '选择串口后点击连接，或打开演示模式。'
        style = ttk.Style()
        style.theme_use('clam')
        style.configure('TButton', padding=(12, 7), font=('Microsoft YaHei UI', 10))
        style.configure('TCombobox', padding=5)
        self.port = tk.StringVar()
        self.mode = tk.StringVar(value='binary')
        self.status = tk.StringVar(value='未连接')
        self.cards = {}
        self.build()
        self.refresh_ports()
        root.protocol('WM_DELETE_WINDOW', self.close)
        root.after(50, self.tick)
        if demo:
            root.after(100, self.start_demo)

    def label(self, parent, text, size=10, color=TEXT, **kw):
        return tk.Label(parent, text=text, font=('Microsoft YaHei UI', size),
                        bg=kw.pop('bg', PANEL), fg=color, **kw)

    def build(self):
        header = tk.Frame(self.root, bg=BG)
        header.pack(fill='x', padx=24, pady=(18, 12))
        self.label(header, 'OPS9  /  定位调试台', 21, bg=BG).pack(side='left')
        self.status_label = tk.Label(header, textvariable=self.status, font=('Microsoft YaHei UI', 12, 'bold'),
                                     bg=BG, fg=CYAN)
        self.status_label.pack(side='right')
        bar = tk.Frame(self.root, bg=PANEL, padx=12, pady=10)
        bar.pack(fill='x', padx=24)
        self.label(bar, '端口').pack(side='left', padx=(0, 8))
        self.port_box = ttk.Combobox(bar, textvariable=self.port, width=17, state='readonly')
        self.port_box.pack(side='left')
        self.refresh_button = ttk.Button(bar, text='刷新', command=self.refresh_ports)
        self.refresh_button.pack(side='left', padx=6)
        self.mode_box = ttk.Combobox(bar, textvariable=self.mode, values=('binary', 'text'), width=9, state='readonly')
        self.mode_box.pack(side='left', padx=6)
        self.label(bar, '115200 · 8N1', color=MUTED).pack(side='left', padx=8)
        self.connect_button = ttk.Button(bar, text='连接', command=self.connect)
        self.connect_button.pack(side='left', padx=6)
        ttk.Button(bar, text='断开', command=self.disconnect).pack(side='left', padx=6)
        self.demo_button = ttk.Button(bar, text='演示模式', command=self.start_demo)
        self.demo_button.pack(side='right')
        cards = tk.Frame(self.root, bg=BG)
        cards.pack(fill='x', padx=24, pady=14)
        for i, (name, subtitle) in enumerate((('X', '前后 / mm'), ('Y', '横向 / mm'),
                                              ('Yaw', '逆时针 / °'), ('Rate', '有效报文 / Hz'))):
            cards.columnconfigure(i, weight=1)
            card = tk.Frame(cards, bg=PANEL, padx=18, pady=12)
            card.grid(row=0, column=i, sticky='ew', padx=(0 if i == 0 else 10, 0))
            self.label(card, name+'   '+subtitle, color=MUTED).pack(anchor='w')
            v = tk.StringVar(value='—')
            tk.Label(card, textvariable=v, font=('Consolas', 27, 'bold'), fg=CYAN, bg=PANEL).pack(anchor='w')
            self.cards[name] = v
        body = tk.Frame(self.root, bg=BG)
        body.pack(fill='both', expand=True, padx=24)
        left = tk.Frame(body, bg=PANEL)
        left.pack(side='left', fill='both', expand=True)
        self.label(left, '实时轨迹   +X ↑ 前进    +Y → 右移    yaw 逆时针为正', color=MUTED).pack(anchor='w', padx=12, pady=10)
        self.map = tk.Canvas(left, bg=PANEL, highlightthickness=0)
        self.map.pack(fill='both', expand=True)
        controls = tk.Frame(left, bg=PANEL)
        controls.pack(fill='x', padx=12, pady=8)
        ttk.Button(controls, text='清空轨迹', command=self.clear).pack(side='left')
        ttk.Button(controls, text='显示 XY 归零', command=self.zero_view).pack(side='left', padx=8)
        ttk.Button(controls, text='恢复显示坐标', command=self.reset_view).pack(side='left')
        right = tk.Frame(body, bg=PANEL, width=330)
        right.pack(side='right', fill='y', padx=(12, 0))
        right.pack_propagate(False)
        self.label(right, '定位与链路', 13).pack(anchor='w', padx=14, pady=(12, 5))
        self.detail = tk.StringVar(value='等待数据')
        tk.Label(right, textvariable=self.detail, justify='left', anchor='nw', bg=PANEL, fg=TEXT,
                 font=('Microsoft YaHei UI', 10), wraplength=305).pack(fill='x', padx=14)
        self.label(right, '最近 10 秒 · X / Y / yaw', color=MUTED).pack(anchor='w', padx=14, pady=(12, 2))
        self.chart = tk.Canvas(right, bg=PANEL, height=125, highlightthickness=0)
        self.chart.pack(fill='x', padx=12)
        self.label(right, '各曲线独立量程；X青 / Y橙 / yaw紫', 9, MUTED).pack(anchor='w', padx=14)
        ttk.Button(right, text='导出当前会话 CSV…', command=self.export).pack(fill='x', padx=14, pady=12)
        self.label(right, '仅接收数据 · 无运动、归零或模式切换指令\n显示归零只改本界面，设备原点不变。', 9, MUTED).pack(anchor='w', padx=14)
        self.footer = tk.StringVar()
        tk.Label(self.root, textvariable=self.footer, bg=BG, fg=MUTED, anchor='w',
                 font=('Microsoft YaHei UI', 9)).pack(fill='x', padx=24, pady=12)

    def refresh_ports(self):
        try:
            from serial.tools import list_ports
            ports = list(list_ports.comports())
            self.port_box['values'] = [p.device for p in ports]
            self.status_note = '；'.join(f'{p.device}: {p.description}' for p in ports) or '没有发现串口。'
        except ImportError:
            self.status_note = '缺少 pyserial；演示仍可运行。安装：python -m pip install pyserial'

    def reset_session(self):
        self.pose = None
        self.history.clear()
        self.rate_samples.clear()
        self.origin = (0, 0, 0)
        self.counters = (0, 0, 0, 0)
        self.dropped = 0
        self.started = time.monotonic()

    def connect(self):
        if self.connected or self.thread is not None:
            return
        if not self.port.get():
            messagebox.showinfo('选择串口', '请明确选择 OPS9 数据所在的串口。')
            return
        self.reset_session()
        self.stop.clear()
        self.demo = False
        self.session_source = self.mode.get()
        self.connected = True
        self.lock_controls(True)
        self.status_note = '正在打开串口，仅接收；请确认选择的报文格式与设备输出一致。'
        self.thread = threading.Thread(target=self.read_serial,
                                       args=(self.port.get(), self.mode.get()), daemon=True)
        self.thread.start()

    def lock_controls(self, active):
        self.port_box.configure(state='disabled' if active else 'readonly')
        self.mode_box.configure(state='disabled' if active else 'readonly')
        for button in (self.connect_button, self.refresh_button, self.demo_button):
            button.configure(state='disabled' if active else 'normal')

    def read_serial(self, port, mode):
        try:
            import serial
            decoder = Decoder(mode)
            # 不写串口；关闭流控和DTR/RTS，未主动发送模式/复位命令。
            with serial.Serial(port=None, baudrate=115200, timeout=.05,
                               xonxoff=False, rtscts=False, dsrdtr=False) as handle:
                handle.dtr = handle.rts = False
                handle.port = port
                handle.open()
                while not self.stop.is_set():
                    data = handle.read(min(max(handle.in_waiting, 1), 4096))
                    poses = decoder.feed(data, time.monotonic())
                    if data:
                        self.publish(('data', poses, (decoder.bytes, decoder.frames,
                                                     decoder.errors, decoder.discarded)))
        except Exception as exc:
            self.publish(('error', str(exc)))
        finally:
            self.publish(('closed',))

    def publish(self, event):
        try:
            self.events.put_nowait(event)
        except queue.Full:
            try:
                self.events.get_nowait()
                self.dropped += 1
            except queue.Empty:
                pass
            self.events.put_nowait(event)

    def start_demo(self):
        if self.connected or self.thread is not None:
            return
        self.reset_session()
        self.demo = self.connected = True
        self.session_source = 'demo'
        self.decoder = Decoder()
        self.lock_controls(True)
        self.status_note = '演示：合成定位数据，经真实二进制解析器；不代表实机连接。'

    def disconnect(self):
        self.stop.set()
        self.connected = self.demo = False
        if self.thread is None:
            self.lock_controls(False)

    def accept(self, poses):
        for pose in poses:
            self.pose = pose
            self.history.append(pose)
            self.rate_samples.append(pose.stamp)

    def clear(self):
        self.history.clear()

    def zero_view(self):
        if self.pose:
            self.origin = (self.pose.x_m, self.pose.y_m, 0)

    def reset_view(self):
        self.origin = (0, 0, 0)

    def tick(self):
        now = time.monotonic()
        if self.demo:
            self.accept(self.decoder.feed(demo_packet(now-self.started), now))
            self.counters = (self.decoder.bytes, self.decoder.frames, self.decoder.errors, 0)
        for _ in range(512):
            try:
                event = self.events.get_nowait()
            except queue.Empty:
                break
            if event[0] == 'data':
                self.accept(event[1])
                self.counters = event[2]
            elif event[0] == 'error':
                self.status_note = '串口错误：'+event[1]
                self.connected = False
            elif event[0] == 'closed':
                self.connected = False
        if self.thread and not self.thread.is_alive():
            self.thread = None
            self.lock_controls(False)
        self.render(now)
        self.root.after(50, self.tick)

    def render(self, now):
        status = state(self.pose, now, self.connected)
        names = {'DISCONNECTED': '未连接', 'WAITING': '等待有效报文', 'STALE': '数据超时',
                 'FAULT': '设备报告故障', 'INVALID': '定位无效', 'RECEIVING': '正在接收'}
        self.status.set(('【演示】' if self.session_source == 'demo' else '') + names[status])
        self.status_label.configure(fg=CYAN if status == 'RECEIVING' else ORANGE)
        recent = [t for t in self.rate_samples if now-t <= 2]
        rate = (len(recent)-1)/(recent[-1]-recent[0]) if len(recent)>1 and recent[-1]>recent[0] else 0
        self.cards['Rate'].set(f'{rate:.1f}')
        if self.pose:
            p = self.pose
            for key, v in zip(('X', 'Y', 'Yaw'), ((p.x_m-self.origin[0])*1000,
                              (p.y_m-self.origin[1])*1000, math.degrees(p.yaw_rad-self.origin[2]))):
                self.cards[key].set(f'{v:+.1f}')
            d = p.details
            desc = [f'数据年龄  {max(0,now-p.stamp)*1000:.0f} ms',
                    f'坐标来源  {"合成演示" if self.session_source == "demo" else self.session_source}',
                    f'设备 VALID  {"未提供" if p.valid is None else int(p.valid)}',
                    f'IMU  {d.get("imu", "未提供")}',
                    f'故障位  {hex(d["fault"]) if "fault" in d else "未提供"}',
                    f'有效报文  {self.counters[1]}    解析错误  {self.counters[2]}',
                    f'接收字节  {self.counters[0]}    跳过字节  {self.counters[3]}']
            if d:
                desc += [f'IMU good/bad  {d["imu_good"]}/{d["imu_bad"]}',
                         f'UART错误  {d["uart_errors"]}    TX丢弃  {d["tx_drops"]}']
                for axis in ('X', 'Y'):
                    a = d[axis]
                    desc += [f'{axis} 计数 {a["count"]} / RAW {a["raw"]}',
                             f'   HW {a["hardware"]} / INDEX {a["index"]}']
            self.detail.set('\n'.join(desc))
        else:
            for key in ('X', 'Y', 'Yaw'):
                self.cards[key].set('—')
            self.detail.set(f'尚无定位数据\n接收字节 {self.counters[0]}\n解析错误 {self.counters[2]}\n检查端口、格式及接线。')
        self.footer.set(self.status_note + f'  |  保留 {len(self.history)}/10000 条  |  UI队列跳过 {self.dropped}')
        self.draw_map(status)
        self.draw_chart(now)

    def draw_map(self, status):
        c = self.map
        c.delete('all')
        w, h = max(c.winfo_width(), 100), max(c.winfo_height(), 100)
        points = [map_point(p.x_m-self.origin[0], p.y_m-self.origin[1]) for p in self.history
                  if p.valid is not False and not p.details.get('fault', 0)]
        extent = max(500, max((max(abs(a), abs(b)) for a, b in points), default=0)*1.2)
        scale = (min(w, h)-65)/(2*extent)
        def screen(x, y):
            return w/2+x*scale, h/2+y*scale
        step = 10**math.floor(math.log10(extent/3))
        if extent/step > 12:
            step *= 5
        for n in range(-int(extent/step), int(extent/step)+1):
            a, b = screen(n*step, n*step)
            c.create_line(a, 20, a, h-20, fill=GRID)
            c.create_line(20, b, w-20, b, fill=GRID)
        c.create_line(w/2, h-20, w/2, 20, fill=MUTED, arrow='last')
        c.create_line(20, h/2, w-20, h/2, fill=MUTED, arrow='last')
        c.create_text(w/2+14, 16, text='+X', fill=TEXT)
        c.create_text(w-20, h/2-14, text='+Y', fill=TEXT)
        # 无效帧/大时间间隔处断开轨迹，不伪造跨失联的运动路径。
        segment = []
        previous = None
        for p in self.history:
            valid = p.valid is not False and not p.details.get('fault', 0)
            if not valid or (previous is not None and p.stamp-previous > .5):
                if len(segment) >= 4:
                    c.create_line(*segment, fill=CYAN, width=2)
                segment = []
            if valid:
                segment.extend(screen(*map_point(p.x_m-self.origin[0], p.y_m-self.origin[1])))
            previous = p.stamp
        if len(segment) >= 4:
            c.create_line(*segment, fill=CYAN, width=2)
        if self.pose:
            p = self.pose
            x, y = screen(*map_point(p.x_m-self.origin[0], p.y_m-self.origin[1]))
            color = CYAN if status == 'RECEIVING' else ORANGE
            c.create_oval(x-5, y-5, x+5, y+5, fill=color, outline='')
            c.create_line(x, y, x-30*math.sin(p.yaw_rad), y-30*math.cos(p.yaw_rad), fill=color, width=3, arrow='last')
        c.create_text(12, h-12, text=f'网格 {step:g} mm · 自动量程 · 原点仅平移显示', anchor='sw', fill=MUTED)

    def draw_chart(self, now):
        c = self.chart
        c.delete('all')
        w = max(c.winfo_width(), 100)
        data = [p for p in self.history if now-p.stamp <= 10 and p.valid is not False
                and not p.details.get('fault', 0)]
        if len(data) < 2:
            return
        for j, (color, getter) in enumerate(((CYAN, lambda p:p.x_m*1000),
                (ORANGE, lambda p:p.y_m*1000), ('#c4a0ff', lambda p:math.degrees(p.yaw_rad)))):
            values = [getter(p) for p in data]
            lo, hi = min(values), max(values)
            span = max(hi-lo, .01)
            coords = []
            previous = None
            for p, v in zip(data, values):
                if previous is not None and p.stamp-previous > .5:
                    if len(coords) >= 4:
                        c.create_line(*coords, fill=color, width=1.5)
                    coords = []
                coords.extend((10+(p.stamp-now+10)/10*(w-20), 8+j*40+28-(v-lo)/span*25))
                previous = p.stamp
            if len(coords) >= 4:
                c.create_line(*coords, fill=color, width=1.5)
            c.create_text(w-4, 8+j*40, text=f'{lo:.1f} … {hi:.1f}', fill=color, anchor='ne', font=('Consolas', 8))

    def export(self):
        if not self.history:
            messagebox.showinfo('导出', '当前没有数据。')
            return
        name = filedialog.asksaveasfilename(defaultextension='.csv', initialfile='ops_session.csv',
                                           filetypes=[('CSV', '*.csv')])
        if not name:
            return
        try:
            with open(name, 'w', newline='', encoding='utf-8-sig') as f:
                writer = csv.writer(f)
                writer.writerow(('source', 'pc_elapsed_s', 'x_m', 'y_m', 'yaw_rad', 'device_valid', 'fault_bits'))
                for p in self.history:
                    writer.writerow((self.session_source, p.stamp-self.started,
                                     p.x_m, p.y_m, p.yaw_rad, '' if p.valid is None else int(p.valid), p.details.get('fault', '')))
            self.status_note = '已导出：'+name
        except OSError as exc:
            messagebox.showerror('导出失败', str(exc))

    def close(self):
        self.stop.set()
        if self.thread:
            self.thread.join(timeout=.5)
        self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--demo', action='store_true', help='Explicit synthetic demo, no serial access')
    parser.add_argument('--smoke-seconds', type=float, default=0, help=argparse.SUPPRESS)
    args = parser.parse_args()
    root = tk.Tk()
    app = Monitor(root, args.demo)
    if args.smoke_seconds > 0:
        root.after(int(args.smoke_seconds*1000), app.close)
    root.mainloop()


if __name__ == '__main__':
    main()
