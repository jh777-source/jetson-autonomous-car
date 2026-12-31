"""자율주행 1(실시간 맵핑) + 자율주행 2(어시스턴트: 출발/긴급정지)"""
import json
import math
import os
import queue
import re
import threading
import time
import tkinter as tk
import urllib.request

import cv2

import mission   # mission.py의 주행 값(GO_TIME 등)과 모터를 그대로 사용

DEST = {"학교": 100, "집": 200}   # 100 = 차 기준 왼쪽, 200 = 오른쪽
CM_PER_SEC = 20.0      # 처음 속도(45)로 1초 동안 가는 거리(cm)
START_HEADING = 270    # 맵에서 출발 방향: 0 위, 90 오른쪽, 180 아래, 270 왼쪽
OLLAMA_MODEL = "qwen2.5:1.5b"   # Ollama가 설치되어 있을 때만 사용
BASE_SPEED = mission.SPEED
HERE = os.path.dirname(os.path.abspath(__file__))
SIZE = 560


def understand(text):
    """문장 -> 명령 목록. 정지는 LLM을 거치지 않고 가장 먼저 처리한다."""
    t = text.strip().lower()
    if re.search(r"멈|정지|스톱|stop|그만|서줘|지\s*(마|말)", t):
        return [("stop", None)]
    if re.search(r"상태|어디", t):
        return [("status", None)]
    if re.search(r"줄여|천천|느리", t):
        return [("speed", -5)]
    if re.search(r"올려|빠르", t):
        return [("speed", 5)]
    actions = [("dest", name) for name in DEST if name in t]
    if len(actions) > 1:
        return []
    if re.search(r"출발|시작|start|^go$|가$|가자|가줘", t):
        actions.append(("start", None))
    if not actions and "목적지" in t:
        actions.append(("ask_dest", None))
    return actions


def ask_llm(text):
    prompt = ('자동차 명령을 분류해서 JSON {"intent": "..."}만 답해. intent는 '
              'stop, status, slow, fast, home, school, unknown 중 하나. 문장: ' + text)
    body = json.dumps({"model": OLLAMA_MODEL, "prompt": prompt,
                       "stream": False, "format": "json"}).encode()
    request = urllib.request.Request("http://localhost:11434/api/generate", body,
                                     {"Content-Type": "application/json"})
    with urllib.request.urlopen(request, timeout=20) as response:
        intent = json.loads(json.loads(response.read())["response"]).get("intent")
    # 출발은 LLM 판단만으로 하지 않는다 (잘못 알아들으면 차가 움직이므로)
    return {"stop": [("stop", None)], "status": [("status", None)],
            "slow": [("speed", -5)], "fast": [("speed", 5)],
            "home": [("dest", "집")], "school": [("dest", "학교")]}.get(intent, [])


def open_sensor():
    from bno066 import BNO055
    sensor = BNO055()
    # 나침반을 쓰지 않는 모드(IMUPLUS): 모터 자석의 영향을 피한다
    sensor.bus.write_byte_data(sensor.addr, sensor.OPR_MODE_ADDR, sensor.MODE_CONFIG)
    time.sleep(0.03)
    sensor.bus.write_byte_data(sensor.addr, sensor.OPR_MODE_ADDR, 0x08)
    time.sleep(0.5)
    return sensor


class App:
    def __init__(self, root):
        self.root = root
        self.running = False
        self.dest = None
        self.replies = queue.Queue()
        root.title("자율주행")

        self.canvas = tk.Canvas(root, width=SIZE, height=SIZE, bg="#d8f0f8")
        self.canvas.grid(row=0, column=0, padx=8, pady=8)

        side = tk.Frame(root)
        side.grid(row=0, column=1, sticky="ns", padx=8, pady=8)
        tk.Label(side, text="AI 어시스턴트").pack(anchor="w")
        self.chat = tk.Text(side, width=40, height=20, wrap="word", state="disabled")
        self.chat.pack(fill="both", expand=True)

        quick = tk.Frame(side)
        quick.pack(fill="x", pady=4)
        for i, word in enumerate(("현재 상태 알려줘", "속도 줄여줘", "속도 올려줘",
                                  "목적지 집", "목적지 학교")):
            tk.Button(quick, text=word, command=lambda w=word: self.say(w)).grid(
                row=i // 3, column=i % 3, sticky="ew")

        row = tk.Frame(side)
        row.pack(fill="x")
        self.entry = tk.Entry(row)
        self.entry.pack(side="left", fill="x", expand=True)
        self.entry.bind("<Return>", self.send)
        tk.Button(row, text="전송", command=self.send).pack(side="left")

        row = tk.Frame(side)
        row.pack(fill="x", pady=6)
        tk.Button(row, text="출발 (START)", bg="#1976d2", fg="white", height=3,
                  command=self.start).pack(side="left", fill="x", expand=True)
        tk.Button(row, text="긴급 정지 (E-STOP)", bg="#e53935", fg="white", height=3,
                  command=self.stop).pack(side="left", fill="x", expand=True)
        root.bind("<Escape>", lambda e: self.stop())
        root.protocol("WM_DELETE_WINDOW", self.close)

        self.cap = cv2.VideoCapture(0)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.new_run()
        self.log("안내", '"출발해", "멈춰", "집으로 가", "현재 상태 알려줘"를 입력하거나 버튼을 누르세요. Esc는 긴급 정지입니다.')
        try:
            self.sensor = open_sensor()
        except Exception as e:
            self.sensor = None
            self.log("경고", "방향 센서를 열 수 없어 맵을 그리지 않습니다: {}".format(e))
        self.timer = root.after(100, self.tick)

    # ---------- 대화 ----------
    def log(self, who, text):
        self.chat.config(state="normal")
        self.chat.insert("end", "{}: {}\n".format(who, text))
        self.chat.see("end")
        self.chat.config(state="disabled")

    def send(self, event=None):
        text = self.entry.get().strip()
        self.entry.delete(0, "end")
        if text:
            self.say(text)

    def say(self, text):
        self.log("나", text)
        actions = understand(text)
        if actions:
            self.act(actions)
            return

        def work():
            try:
                self.replies.put(ask_llm(text))
            except Exception:
                self.replies.put([])
        threading.Thread(target=work, daemon=True).start()

    def act(self, actions):
        if not actions:
            self.log("AI", "이해하지 못했어요. 출발, 멈춰, 상태, 속도, 집, 학교로 말해주세요.")
        for kind, value in actions:
            if kind == "stop":
                self.stop()
            elif kind == "start":
                self.start()
            elif kind == "status":
                self.log("AI", self.status())
            elif kind == "speed":
                mission.SPEED = max(35, min(60, mission.SPEED + value))
                self.log("AI", "속도 {}".format(mission.SPEED))
            elif kind == "dest":
                if self.state == "DONE":   # 다시 출발: 처음 상태로
                    self.new_run()
                if self.state == "LINE":
                    self.dest = value
                    self.log("AI", "목적지: {}".format(value))
                else:
                    self.log("AI", "이미 갈림길을 지나는 중이라 바꿀 수 없어요.")
            elif kind == "ask_dest":
                self.log("AI", "집과 학교 중 어디로 갈까요?")

    def status(self):
        where = {"LINE": "갈림길 전 차선 주행", "GO": "갈림길 진입", "TURN": "회전",
                 "FINAL": "목적지로 주행", "DONE": "도착"}[self.state]
        return "{}, {}, 속도 {}, 목적지 {}".format(
            "주행 중" if self.running else "정지", where, mission.SPEED, self.dest or "미정")

    # ---------- 주행 ----------
    def new_run(self):
        self.state, self.target = "LINE", None
        self.elapsed, self.stop_count = 0.0, 0
        self.x = self.y = 0.0
        self.points = [(0.0, 0.0)]
        self.start_angle = None
        self.speed_now = 0.0
        self.last = time.monotonic()
        self.draw()

    def start(self):
        if self.running:
            return
        if not self.cap.isOpened():
            self.log("경고", "카메라를 열 수 없어 출발하지 않습니다.")
            return
        if self.state == "DONE":
            self.dest = None
            self.new_run()
        self.running = True
        self.last = time.monotonic()
        self.log("AI", "출발합니다.")

    def stop(self):
        mission.drive(0, 0)
        was_running, self.running = self.running, False
        self.speed_now = 0.0
        self.log("AI", "긴급 정지했습니다." if was_running else "정지 상태입니다.")

    def step(self, frame, dt):
        """mission.py와 같은 순서: LINE -> GO -> TURN -> FINAL -> DONE"""
        # 속도를 바꿔도 같은 거리, 같은 각도가 되도록 시간을 환산
        scaled = dt * mission.SPEED / BASE_SPEED
        s = mission.SPEED
        if self.state == "LINE":
            near = {i for i, p in mission.find_markers(frame)
                    if p[:, 1].max() >= mission.MARK_Y}
            if len(near) == 1 or (near and self.dest):
                self.target = DEST[self.dest] if self.dest else near.pop()
                self.dest = next(n for n, i in DEST.items() if i == self.target)
                self.state, self.elapsed = "GO", 0.0
                self.log("AI", "마커 확인, {}(으)로 갑니다.".format(self.dest))
                return s, s
            return (0, 0) if near else mission.follow(frame)
        if self.state == "GO":
            self.elapsed += scaled
            if self.elapsed >= mission.GO_TIME:
                self.state, self.elapsed = "TURN", 0.0
            return s, s
        if self.state == "TURN":
            self.elapsed += scaled
            if self.elapsed >= mission.TURN_TIME:
                self.state = "FINAL"
            return (-s, s) if self.target == 100 else (s, -s)
        close = any(p[:, 1].max() >= mission.STOP_Y for p in mission.find_triangles(frame))
        self.stop_count = self.stop_count + 1 if close else 0
        if self.stop_count >= 3:
            self.state = "DONE"
            return 0, 0
        return mission.follow(frame)

    def record(self, dt):
        """직전 명령 속도와 방향 센서로 위치를 누적"""
        if not self.sensor:
            return
        try:
            angle = self.sensor.read_euler()[0]
        except OSError:
            return
        if self.start_angle is None:
            self.start_angle = angle
        distance = self.speed_now / BASE_SPEED * CM_PER_SEC * dt
        rad = math.radians(angle - self.start_angle)
        self.x += distance * math.sin(rad)
        self.y -= distance * math.cos(rad)
        self.heading = angle - self.start_angle
        px, py = self.points[-1]
        if math.hypot(self.x - px, self.y - py) >= 2:
            self.points.append((self.x, self.y))
            self.draw()

    def tick(self):
        try:
            while not self.replies.empty():
                self.act(self.replies.get())
            ok, frame = self.cap.read() if self.cap.isOpened() else (False, None)
            if self.running:
                now = time.monotonic()
                dt, self.last = min(now - self.last, 0.2), now
                if not ok:
                    self.log("경고", "카메라 영상이 끊겼습니다.")
                    self.stop()
                else:
                    self.record(dt)
                    l, r = self.step(frame, dt)
                    mission.drive(l, r)
                    self.speed_now = (l + r) / 2
                    if self.state == "DONE":
                        self.arrive()
        except Exception as e:
            self.log("경고", "오류: {}".format(e))
            self.stop()
        self.timer = self.root.after(10, self.tick)

    def arrive(self):
        self.running = False
        self.speed_now = 0.0
        self.draw()
        self.log("AI", "{}에 도착해서 정지했습니다.".format(self.dest))
        if len(self.points) > 1:
            path = os.path.join(HERE, "course_{}.csv".format(self.target))
            with open(path, "w") as f:
                f.writelines("{:.1f},{:.1f}\n".format(*p) for p in self.points)

    # ---------- 맵 ----------
    heading = 0.0

    def draw(self):
        self.canvas.delete("all")
        a = math.radians(START_HEADING)
        turned = [(x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a))
                  for x, y in self.points + [(self.x, self.y)]]
        xs, ys = [p[0] for p in turned], [p[1] for p in turned]
        scale = min(2.0, (SIZE - 80) / max(max(xs) - min(xs), max(ys) - min(ys), 1))
        cx, cy = (max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2
        pts = [((x - cx) * scale + SIZE / 2, (y - cy) * scale + SIZE / 2) for x, y in turned]
        flat = [v for p in pts for v in p]
        for color, width in (("#222222", 30), ("#ffd600", 3)):
            self.canvas.create_line(*flat, fill=color, width=width,
                                    capstyle="round", joinstyle="round")
        x, y = pts[-1]
        if self.state == "DONE":
            self.canvas.create_polygon(x, y - 14, x - 13, y + 10, x + 13, y + 10, fill="red")
            self.canvas.create_text(x, y + 28, text=self.dest or "")
            return
        car = []
        for turn, length in ((0, 16), (140, 12), (-140, 12)):
            rad = math.radians(START_HEADING + self.heading + turn)
            car += [x + length * math.sin(rad), y - length * math.cos(rad)]
        self.canvas.create_polygon(*car, fill="#1976d2", outline="white")

    def close(self):
        self.running = False
        mission.drive(0, 0)
        self.root.after_cancel(self.timer)
        self.cap.release()
        if self.sensor:
            self.sensor.close()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    app = App(root)
    try:
        root.mainloop()
    finally:
        mission.drive(0, 0)
