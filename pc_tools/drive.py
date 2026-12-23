"""차량 원격 조종 + 주행 기록 (노트북, 블루투스 COM 포트)

실행:  python drive.py            (기본 COM4, 9600)
       python drive.py COM5

조종 (창 빈 곳을 한 번 클릭한 뒤):
  W/↑ 앞,  S/↓ 뒤,  A/← 왼쪽,  D/→ 오른쪽  (앞+왼쪽 = 왼쪽으로 휘며 전진)
  Space 또는 Esc = 즉시 정지,  M = 표시(코너·문 등 위치 메모)
키를 떼면 바로 정지 명령을 보내고, 차도 0.3초 동안 명령이 없으면 스스로 멈춥니다 (펌웨어 "d L R").

기록: [기록 시작]을 누르면 logs/run_날짜_시각.csv 에 10 Hz 텔레메트리가 저장됩니다.
      열: pc_s, t_ms, L_mm, R_mm, F_mm, yaw_deg, ml, mr, state, vbat, mark
그래프:  python plotlog.py logs/run_....csv  -> 같은 이름의 .html
"""
import os, sys, time, queue, threading, datetime
import tkinter as tk
from tkinter import ttk
from winserial import Serial

HERE = os.path.dirname(os.path.abspath(__file__))
LOGDIR = os.path.join(HERE, 'logs')
SEND_PERIOD_MS = 100          # repeat "d L R" while a key is held (car watchdog is 300 ms)
KEYS = {'w': 'f', 'up': 'f', 's': 'b', 'down': 'b', 'a': 'l', 'left': 'l', 'd': 'r', 'right': 'r'}


def parse_tel(line):
    """telemetry 't,L,R,F,yaw,ml,mr,state[,vbat]' -> dict, else None"""
    p = line.split(',')
    if len(p) not in (8, 9) or not p[0].isdigit():
        return None
    try:
        return {'t_ms': int(p[0]), 'L': int(p[1]), 'R': int(p[2]), 'F': int(p[3]), 'yaw': float(p[4]),
                'ml': int(p[5]), 'mr': int(p[6]), 'state': p[7].strip(), 'vbat': float(p[8]) if len(p) == 9 else float('nan')}
    except ValueError:
        return None


def mix(held, v, turn):
    """held keys -> (left, right) permille"""
    f = ('f' in held) - ('b' in held)
    s = ('l' in held) - ('r' in held)          # +1 = turn left
    if f == 0 and s == 0:
        return 0, 0
    if f == 0:                                  # spin in place
        w = int(v * turn)
        return -s * w, s * w
    if s == 0:
        return f * v, f * v
    inner = int(f * v * (1 - turn))
    return (inner, f * v) if s > 0 else (f * v, inner)


class App:
    def __init__(self, root, port):
        self.root, self.ser, self.rx = root, None, queue.Queue()
        self.held, self.last_cmd, self.log, self.raw, self.mark_n, self.pending_mark = set(), None, None, None, 0, ''
        self.wlock = threading.Lock()
        root.title('차량 원격 조종 / 주행 기록')
        root.geometry('900x640')
        top = ttk.Frame(root, padding=6); top.pack(fill='x')
        ttk.Label(top, text='포트').pack(side='left')
        self.port = tk.StringVar(value=port); ttk.Entry(top, textvariable=self.port, width=8).pack(side='left', padx=4)
        self.btn_conn = ttk.Button(top, text='연결', command=self.toggle_conn); self.btn_conn.pack(side='left')
        self.st = tk.StringVar(value='연결 안 됨'); ttk.Label(top, textvariable=self.st).pack(side='left', padx=10)

        vals = ttk.Frame(root, padding=6); vals.pack(fill='x')
        self.v = {}
        for i, (k, name) in enumerate([('L', '왼쪽 mm'), ('R', '오른쪽 mm'), ('F', '정면 mm'), ('yaw', '방향 °'),
                                        ('mot', '모터 L/R'), ('state', '상태'), ('vbat', '배터리 V'), ('hz', '수신 Hz')]):
            f = ttk.Frame(vals, relief='groove', padding=4); f.grid(row=0, column=i, padx=3, sticky='nsew')
            ttk.Label(f, text=name).pack()
            self.v[k] = tk.StringVar(value='-'); ttk.Label(f, textvariable=self.v[k], font=('Consolas', 16, 'bold')).pack()
            vals.columnconfigure(i, weight=1)

        ctl = ttk.Frame(root, padding=6); ctl.pack(fill='x')
        ttk.Label(ctl, text='속도').pack(side='left')
        self.speed = tk.IntVar(value=int(sys.argv[2]) if len(sys.argv) > 2 else 350); tk.Scale(ctl, from_=100, to=1000, resolution=50, orient='horizontal', variable=self.speed, length=200, takefocus=0).pack(side='left')
        ttk.Label(ctl, text='회전 세기').pack(side='left', padx=(12, 0))
        self.turn = tk.DoubleVar(value=0.4); tk.Scale(ctl, from_=0.3, to=1.0, resolution=0.05, orient='horizontal', variable=self.turn, length=150, takefocus=0).pack(side='left')
        self.btn_log = ttk.Button(ctl, text='기록 시작', command=self.toggle_log, takefocus=0); self.btn_log.pack(side='left', padx=12)
        ttk.Button(ctl, text='표시 (M)', command=self.mark, takefocus=0).pack(side='left')
        self.logname = tk.StringVar(value=''); ttk.Label(ctl, textvariable=self.logname).pack(side='left', padx=6)

        cmd = ttk.Frame(root, padding=6); cmd.pack(fill='x')
        for c in ('status', 'params', 'sensors', 'cal', 'imu'):
            ttk.Button(cmd, text=c, command=lambda c=c: self.send(c), takefocus=0).pack(side='left', padx=2)
        ttk.Button(cmd, text='GO (자율)', command=lambda: self.send('go'), takefocus=0).pack(side='left', padx=(12, 2))
        tk.Button(cmd, text='정지', bg='#d33', fg='white', font=('', 11, 'bold'), command=self.stop_all, takefocus=0).pack(side='left', padx=2)
        ttk.Label(cmd, text='명령').pack(side='left', padx=(12, 2))
        self.cmd = tk.StringVar(); e = ttk.Entry(cmd, textvariable=self.cmd, width=24); e.pack(side='left')
        e.bind('<Return>', lambda ev: (self.send(self.cmd.get()), self.cmd.set('')))
        self.entry = e

        self.pad = tk.Label(root, text='여기를 클릭한 뒤 W A S D / 방향키로 조종 · Space = 정지 · M = 표시', bg='#223', fg='#cde', height=3, font=('', 12))
        self.pad.pack(fill='x', padx=6, pady=4)
        self.pad.bind('<Button-1>', lambda ev: self.pad.focus_set())
        self.con = tk.Text(root, height=14, bg='#111', fg='#ddd', font=('Consolas', 10)); self.con.pack(fill='both', expand=True, padx=6, pady=6)

        root.bind_all('<KeyPress>', self.key_down); root.bind_all('<KeyRelease>', self.key_up)
        root.bind('<FocusOut>', lambda ev: self.release_all())
        root.protocol('WM_DELETE_WINDOW', self.quit)
        self.n_tel, self.t_hz = 0, time.time()
        root.after(50, self.poll); root.after(SEND_PERIOD_MS, self.drive_tick)

    # ---------- serial
    def toggle_conn(self):
        if self.ser:
            self.stop_all(); self.ser.close(); self.ser = None; self.btn_conn.config(text='연결'); self.st.set('연결 끊음'); return
        self.st.set('연결 중... (블루투스는 몇 초 걸림)'); self.root.update()
        try:
            self.ser = Serial(self.port.get().strip().upper())
        except OSError as ex:
            self.st.set(str(ex)); return
        self.btn_conn.config(text='끊기'); self.st.set('연결됨 ' + self.port.get())
        threading.Thread(target=self.reader, daemon=True).start()
        self.send('tel 1')

    def reader(self):
        buf = b''
        while self.ser:
            try:
                b = self.ser.read(256)
            except OSError as ex:
                self.rx.put(('err', str(ex))); return
            if not b:
                continue
            buf += b
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                self.rx.put(('line', line.decode('ascii', 'replace').strip('\r')))

    def send(self, s):
        if not self.ser or not s:
            return
        with self.wlock:
            try:
                self.ser.write((s.strip() + '\r\n').encode())
            except OSError as ex:
                self.st.set(str(ex))
        if not s.startswith('d '):
            self.console('> ' + s)

    # ---------- driving
    def key_down(self, ev):
        if self.root.focus_get() is self.entry:
            return
        k = ev.keysym.lower()
        if k in ('space', 'escape'):
            self.stop_all(); return
        if k == 'm':
            self.mark(); return
        if k in KEYS and KEYS[k] not in self.held:
            self.held.add(KEYS[k]); self.drive_send()

    def key_up(self, ev):
        k = ev.keysym.lower()
        if k in KEYS:
            self.held.discard(KEYS[k]); self.drive_send()

    def release_all(self):
        if self.held:
            self.held.clear(); self.drive_send()

    def drive_send(self):
        l, r = mix(self.held, self.speed.get(), self.turn.get())
        if (l, r) == (0, 0) and self.last_cmd == (0, 0):
            return
        self.send('d %d %d' % (l, r)); self.last_cmd = (l, r)

    def drive_tick(self):
        if self.held:
            self.last_cmd = None; self.drive_send()     # keep the car's 300 ms watchdog fed
        self.root.after(SEND_PERIOD_MS, self.drive_tick)

    def stop_all(self):
        self.held.clear(); self.send('d 0 0'); self.send('stop'); self.last_cmd = (0, 0)

    # ---------- logging
    def toggle_log(self):
        if self.log:
            self.log.close(); self.raw.close(); self.log = self.raw = None
            self.btn_log.config(text='기록 시작'); self.logname.set(self.logname.get() + ' (저장 완료)'); return
        os.makedirs(LOGDIR, exist_ok=True)
        name = 'run_' + datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        self.log = open(os.path.join(LOGDIR, name + '.csv'), 'w', encoding='utf-8', newline='')
        self.raw = open(os.path.join(LOGDIR, name + '_raw.txt'), 'w', encoding='utf-8')
        self.log.write('pc_s,t_ms,L_mm,R_mm,F_mm,yaw_deg,ml,mr,state,vbat,mark\n')
        self.t0, self.mark_n = time.time(), 0
        self.btn_log.config(text='기록 중지'); self.logname.set('logs/' + name + '.csv')

    def mark(self):
        self.mark_n += 1; self.pending_mark = 'M%d' % self.mark_n
        self.console('*** 표시 %s' % self.pending_mark)

    # ---------- UI loop
    def console(self, s):
        self.con.insert('end', s + '\n')
        if int(self.con.index('end-1c').split('.')[0]) > 500:
            self.con.delete('1.0', '100.0')
        self.con.see('end')

    def poll(self):
        try:
            while True:
                kind, s = self.rx.get_nowait()
                if kind == 'err':
                    self.st.set('연결 오류: ' + s); self.ser = None; self.btn_conn.config(text='연결'); continue
                if self.raw:
                    self.raw.write('%.3f %s\n' % (time.time() - self.t0, s))
                d = parse_tel(s)
                if not d:
                    self.console(s); continue
                self.n_tel += 1
                self.v['L'].set(d['L']); self.v['R'].set(d['R']); self.v['F'].set(d['F']); self.v['yaw'].set('%.1f' % d['yaw'])
                self.v['mot'].set('%d/%d' % (d['ml'], d['mr'])); self.v['state'].set(d['state']); self.v['vbat'].set('%.2f' % d['vbat'])
                if self.log:
                    self.log.write('%.3f,%d,%d,%d,%d,%.2f,%d,%d,%s,%.2f,%s\n' % (time.time() - self.t0, d['t_ms'], d['L'], d['R'], d['F'], d['yaw'],
                                                                              d['ml'], d['mr'], d['state'], d['vbat'], self.pending_mark))
                    self.pending_mark = ''
        except queue.Empty:
            pass
        now = time.time()
        if now - self.t_hz >= 1.0:
            self.v['hz'].set('%.0f' % (self.n_tel / (now - self.t_hz))); self.n_tel, self.t_hz = 0, now
        self.root.after(50, self.poll)

    def quit(self):
        try:
            self.stop_all()
            if self.log:
                self.toggle_log()
            if self.ser:
                self.ser.close()
        finally:
            self.root.destroy()


if __name__ == '__main__':
    root = tk.Tk()
    App(root, sys.argv[1] if len(sys.argv) > 1 else 'COM4')
    root.mainloop()
