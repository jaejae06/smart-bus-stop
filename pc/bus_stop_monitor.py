"""
Accessible Smart Bus Stop - PC 모니터 프로그램

Arduino UNO와 UART(9600 8N1)로 연결해서
  - 1초마다 오는 상태 줄(state=... dist=... ...)을 화면에 표시하고
  - 버튼으로 명령(g, d, e, ?, tNN)을 보냅니다.

실행:  pip install pyserial
       python bus_stop_monitor.py
주의:  PlatformIO 시리얼 모니터와 동시에 같은 포트를 열 수 없습니다. 모니터를 먼저 닫으세요.
"""

import queue
import re
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox

import serial
import serial.tools.list_ports

BAUD = 9600

# 상태 이름 → (화면 표시, 색) : 보드의 NeoPixel 색과 맞춤
STATE_INFO = {
    "IDLE":      ("대기",            "#3060d0"),
    "MOVING":    ("버스 이동 중",    "#3060d0"),
    "APPROACH":  ("버스 접근 · 감속", "#e0a000"),
    "RAMP_DOWN": ("정차 · 발판 내림", "#20a040"),
    "BOARDING":  ("승차 중",          "#20a040"),
    "RAMP_UP":   ("발판 올림",        "#20a040"),
    "DEPARTING": ("출발",             "#109090"),
    "EMERGENCY": ("비상정지",         "#d02020"),
    "FAULT":     ("오류 (버스 미감지)", "#d02020"),
}

# 보드가 1초마다 보내는 상태 줄 예:
# state=MOVING dist=23.4cm pwm=150/150 temp=23.5C hum=45% light=620(OFF) board=10s eta=10.0s
STATUS_RE = re.compile(
    r"state=(?P<state>\w+)\s+dist=(?P<dist>[\d.]+)cm\s+pwm=(?P<pwm>\d+)/(?P<setpwm>\d+)\s+"
    r"temp=(?P<temp>-?[\d.]+)C\s+hum=(?P<hum>[\d.]+)%\s+light=(?P<light>\d+)\((?P<lamp>ON|OFF)\)\s+"
    r"board=(?P<board>\d+)s\s+eta=(?P<eta>[\d.]+)s"
)


class SerialLink:
    """시리얼 포트 열기/닫기, 읽기 스레드, 쓰기."""

    def __init__(self, rx_queue):
        self.ser = None
        self.rx_queue = rx_queue
        self.running = False
        self.thread = None

    @property
    def is_open(self):
        return self.ser is not None and self.ser.is_open

    def open(self, port):
        # 8N1, 흐름 제어 없음
        self.ser = serial.Serial(port, BAUD, bytesize=serial.EIGHTBITS,
                                 parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE,
                                 timeout=0.2)
        self.running = True
        self.thread = threading.Thread(target=self._reader, daemon=True)
        self.thread.start()

    def close(self):
        self.running = False
        if self.thread:
            self.thread.join(timeout=1)
        if self.ser:
            try:
                self.ser.close()
            except serial.SerialException:
                pass
        self.ser = None

    def send(self, text):
        if not self.is_open:
            raise serial.SerialException("포트가 열려 있지 않음")
        self.ser.write(text.encode("ascii"))

    def _reader(self):
        buf = b""
        while self.running:
            try:
                data = self.ser.read(256)
            except serial.SerialException as e:
                self.rx_queue.put(("error", f"포트 읽기 오류: {e}"))
                self.running = False
                break
            if not data:
                continue
            buf += data
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                text = line.decode("utf-8", errors="replace").strip()
                if text:
                    self.rx_queue.put(("line", text))


class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("배리어프리 스마트 버스 정류장 - PC 모니터")
        self.geometry("760x620")
        self.minsize(680, 560)

        self.rx = queue.Queue()
        self.link = SerialLink(self.rx)
        self.last_rx = 0.0

        self._build_ui()
        self.refresh_ports()
        self.after(50, self._poll)
        self.protocol("WM_DELETE_WINDOW", self.on_close)

    # ---------------- 화면 구성 ----------------
    def _build_ui(self):
        pad = {"padx": 6, "pady": 4}

        # 연결
        top = ttk.LabelFrame(self, text="연결 (9600 8N1)")
        top.pack(fill="x", **pad)
        ttk.Label(top, text="포트").pack(side="left", padx=4)
        self.port_var = tk.StringVar()
        self.port_box = ttk.Combobox(top, textvariable=self.port_var, width=28, state="readonly")
        self.port_box.pack(side="left", padx=4)
        ttk.Button(top, text="새로고침", command=self.refresh_ports).pack(side="left", padx=4)
        self.conn_btn = ttk.Button(top, text="연결", command=self.toggle_connect)
        self.conn_btn.pack(side="left", padx=4)
        self.conn_lbl = ttk.Label(top, text="● 연결 안 됨", foreground="#888")
        self.conn_lbl.pack(side="left", padx=8)

        # 현재 상태
        st = ttk.LabelFrame(self, text="현재 상태")
        st.pack(fill="x", **pad)
        self.state_lbl = tk.Label(st, text="-", font=("맑은 고딕", 20, "bold"),
                                  fg="white", bg="#888", width=22, pady=6)
        self.state_lbl.grid(row=0, column=0, columnspan=4, sticky="we", padx=6, pady=6)
        self.vals = {}
        fields = [("dist", "버스 거리"), ("pwm", "모터 PWM (현재/설정)"), ("temp", "온도"),
                  ("hum", "습도"), ("light", "조도 · 조명"), ("board", "정차 시간"),
                  ("eta", "예상 도착 시간")]
        for i, (key, name) in enumerate(fields):
            r, c = 1 + i // 2, (i % 2) * 2
            ttk.Label(st, text=name).grid(row=r, column=c, sticky="w", padx=8, pady=2)
            v = ttk.Label(st, text="-", font=("맑은 고딕", 11, "bold"))
            v.grid(row=r, column=c + 1, sticky="w", padx=8, pady=2)
            self.vals[key] = v
        for c in range(4):
            st.columnconfigure(c, weight=1)

        # 명령
        cmd = ttk.LabelFrame(self, text="명령")
        cmd.pack(fill="x", **pad)
        ttk.Button(cmd, text="승차 요청 (g)", command=lambda: self.send("g")).pack(side="left", padx=4, pady=6)
        ttk.Button(cmd, text="승차 완료 (d)", command=lambda: self.send("d")).pack(side="left", padx=4)
        tk.Button(cmd, text="비상정지 / 해제 (e)", bg="#d02020", fg="white",
                  activebackground="#a01010", command=lambda: self.send("e")).pack(side="left", padx=4)
        ttk.Button(cmd, text="상태 조회 (?)", command=lambda: self.send("?")).pack(side="left", padx=4)
        ttk.Label(cmd, text="  정차 시간").pack(side="left")
        self.board_var = tk.IntVar(value=10)
        ttk.Spinbox(cmd, from_=3, to=60, width=4, textvariable=self.board_var).pack(side="left", padx=2)
        ttk.Label(cmd, text="초").pack(side="left")
        ttk.Button(cmd, text="설정 (t)", command=self.set_board_time).pack(side="left", padx=4)

        # 로그
        lg = ttk.LabelFrame(self, text="로그 ([STATE] 상태 변화 · [INFO] 안내)")
        lg.pack(fill="both", expand=True, **pad)
        self.show_status = tk.BooleanVar(value=False)
        ttk.Checkbutton(lg, text="1초 상태 줄도 로그에 표시", variable=self.show_status).pack(anchor="w")
        self.log = tk.Text(lg, height=12, font=("Consolas", 10), state="disabled")
        sb = ttk.Scrollbar(lg, command=self.log.yview)
        self.log.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        self.log.pack(fill="both", expand=True)
        self.log.tag_configure("state", foreground="#1a4f8a")
        self.log.tag_configure("info", foreground="#207020")
        self.log.tag_configure("err", foreground="#c00000")
        self.log.tag_configure("tx", foreground="#888")

    # ---------------- 동작 ----------------
    def refresh_ports(self):
        ports = [f"{p.device} - {p.description}" for p in serial.tools.list_ports.comports()]
        self.port_box["values"] = ports
        if ports and not self.port_var.get():
            # Arduino / CH340 이름이 보이면 우선 선택
            pick = next((p for p in ports if "Arduino" in p or "CH340" in p or "USB" in p), ports[0])
            self.port_var.set(pick)

    def toggle_connect(self):
        if self.link.is_open:
            self.link.close()
            self._set_conn(False)
            self.write_log("연결 해제", "tx")
            return
        sel = self.port_var.get()
        if not sel:
            messagebox.showwarning("포트 없음", "포트를 선택하세요. 보드를 꽂은 뒤 '새로고침'을 누르세요.")
            return
        port = sel.split(" - ")[0]
        try:
            self.link.open(port)
        except serial.SerialException as e:
            messagebox.showerror("연결 실패",
                                 f"{port}를 열 수 없습니다.\n\n{e}\n\n"
                                 "PlatformIO 시리얼 모니터가 열려 있으면 닫고 다시 시도하세요.")
            return
        self._set_conn(True)
        self.last_rx = time.time()
        self.write_log(f"{port} 연결 (보드가 리셋되며 약 2초 뒤부터 데이터가 옵니다)", "tx")

    def _set_conn(self, on):
        self.conn_btn.configure(text="연결 해제" if on else "연결")
        self.conn_lbl.configure(text="● 연결됨" if on else "● 연결 안 됨",
                                foreground="#20a040" if on else "#888")
        if not on:
            self.state_lbl.configure(text="-", bg="#888")

    def send(self, cmd):
        try:
            self.link.send(cmd)
            self.write_log(f"> {cmd}", "tx")
        except serial.SerialException as e:
            messagebox.showwarning("전송 실패", f"보드에 연결되어 있지 않습니다.\n{e}")

    def set_board_time(self):
        try:
            sec = int(self.board_var.get())
        except (tk.TclError, ValueError):
            messagebox.showwarning("입력 오류", "정차 시간은 3~60 사이 숫자로 입력하세요.")
            return
        if not 3 <= sec <= 60:
            messagebox.showwarning("입력 오류", "정차 시간은 3~60초입니다.")
            return
        self.send(f"t{sec}")

    def write_log(self, text, tag=None):
        self.log.configure(state="normal")
        self.log.insert("end", time.strftime("%H:%M:%S ") + text + "\n", tag)
        if int(self.log.index("end-1c").split(".")[0]) > 1000:   # 로그 1000줄 유지
            self.log.delete("1.0", "200.0")
        self.log.see("end")
        self.log.configure(state="disabled")

    def handle_line(self, line):
        self.last_rx = time.time()
        m = STATUS_RE.search(line)
        if m:
            self.update_status(m.groupdict())
            if self.show_status.get():
                self.write_log(line)
            return
        if line.startswith("[STATE]"):
            self.write_log(line, "state")
        elif line.startswith("[INFO]"):
            self.write_log(line, "info")
        else:
            self.write_log(line)

    def update_status(self, d):
        name, color = STATE_INFO.get(d["state"], (d["state"], "#888"))
        self.state_lbl.configure(text=f"{name}  ({d['state']})", bg=color)
        dist = float(d["dist"])
        self.vals["dist"].configure(text="감지 안 됨" if dist >= 999 else f"{dist:.1f} cm")
        self.vals["pwm"].configure(text=f"{d['pwm']} / {d['setpwm']}")
        self.vals["temp"].configure(text=f"{d['temp']} °C")
        self.vals["hum"].configure(text=f"{d['hum']} %")
        self.vals["light"].configure(text=f"{d['light']}  (조명 {'켜짐' if d['lamp'] == 'ON' else '꺼짐'})")
        self.vals["board"].configure(text=f"{d['board']} 초")
        self.vals["eta"].configure(text=f"{d['eta']} 초")

    def _poll(self):
        # 읽기 스레드에서 받은 줄을 화면 스레드에서 처리
        try:
            while True:
                kind, payload = self.rx.get_nowait()
                if kind == "line":
                    self.handle_line(payload)
                else:
                    self.write_log(payload, "err")
                    self.link.close()
                    self._set_conn(False)
        except queue.Empty:
            pass
        # 3초 넘게 아무 데이터가 없으면 경고 (보드는 1초마다 상태를 보냄)
        if self.link.is_open and time.time() - self.last_rx > 3:
            self.conn_lbl.configure(text="● 응답 없음", foreground="#d08000")
        elif self.link.is_open:
            self.conn_lbl.configure(text="● 연결됨", foreground="#20a040")
        self.after(50, self._poll)

    def on_close(self):
        self.link.close()
        self.destroy()


if __name__ == "__main__":
    App().mainloop()
