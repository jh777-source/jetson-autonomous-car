"""ROS 2 Humble 노드 모음.  실행: python3 ros_nodes.py <camera|lane|stop|control|motor|gui>"""
import glob
import json
import math
import os
import re
import sys
import time
import types
from array import array

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Float32, Int32MultiArray, String

IMAGE_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
HERE = os.path.dirname(os.path.abspath(__file__))


def settings():
    """mission.py에서 맞춰 둔 값을 읽는다 (import하면 모터가 열리므로 글자로 읽음)"""
    with open(os.path.join(HERE, "mission.py"), encoding="utf-8") as f:
        found = re.findall(r"^([A-Z_]+)\s*=\s*([\d.]+)", f.read(), re.M)
    return types.SimpleNamespace(**{k: float(v) if "." in v else int(v) for k, v in found})


# ---------------- 카메라 ----------------
class CameraNode(Node):
    def __init__(self):
        super().__init__("camera_node")
        import cv2
        self.cv2 = cv2
        self.cap = cv2.VideoCapture(0)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not self.cap.isOpened():
            raise RuntimeError("카메라를 열 수 없습니다")
        self.pub = self.create_publisher(CompressedImage, "/image/compressed", IMAGE_QOS)
        self.create_timer(1 / 20, self.tick)

    def tick(self):
        ok, frame = self.cap.read()
        if not ok:
            return
        msg = CompressedImage()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.format = "jpeg"
        data = self.cv2.imencode(".jpg", frame, [self.cv2.IMWRITE_JPEG_QUALITY, 90])[1]
        msg.data = array("B", data.tobytes())
        self.pub.publish(msg)


class ImageNode(Node):
    """영상을 받아 처리하는 노드의 공통 부분"""

    def __init__(self, name):
        super().__init__(name)
        import cv2
        import numpy as np
        self.cv2, self.np = cv2, np
        self.config = settings()
        self.create_subscription(CompressedImage, "/image/compressed", self.on_image, IMAGE_QOS)

    def on_image(self, msg):
        data = self.np.frombuffer(bytes(msg.data), self.np.uint8)
        self.process(self.cv2.imdecode(data, self.cv2.IMREAD_COLOR))


# ---------------- 인식 ----------------
class LaneNode(ImageNode):
    def __init__(self):
        super().__init__("lane_node")
        from line_tracking2 import find_center
        self.find_center = find_center
        self.pub = self.create_publisher(Float32, "/lane/error", 1)

    def process(self, frame):
        points, _ = self.find_center(frame)
        error = sum(x for x, _ in points) / len(points) - 320 if len(points) >= 5 else float("nan")
        self.pub.publish(Float32(data=float(error)))


class StopNode(ImageNode):
    def __init__(self):
        super().__init__("stop_node")
        from marker_test import find_triangles
        self.find_triangles = find_triangles
        self.count = 0
        self.pub = self.create_publisher(Int32MultiArray, "/stop_sign", 1)

    def process(self, frame):
        near = any(p[:, 1].max() >= self.config.STOP_Y for p in self.find_triangles(frame))
        self.count = self.count + 1 if near else 0
        self.pub.publish(Int32MultiArray(data=[int(self.count >= 3)]))   # 3번 연속이면 정지


# ---------------- 판단 ----------------
class ControlNode(Node):
    DEST = {"학교": 100, "집": 200}   # 100 = 왼쪽, 200 = 오른쪽
    CM_PER_SEC = 20.0

    def __init__(self):
        super().__init__("control_node")
        self.config = settings()
        self.speed = self.config.SPEED
        self.running = False
        self.wheels_pub = self.create_publisher(Int32MultiArray, "/wheels", 1)
        self.status_pub = self.create_publisher(String, "/car/status", 1)
        self.event_pub = self.create_publisher(String, "/car/event", 10)
        self.create_subscription(Float32, "/lane/error", self.on_lane, 1)
        self.create_subscription(Int32MultiArray, "/stop_sign", self.on_stop, 1)
        self.create_subscription(String, "/car/command", self.on_command, 10)
        self.junction_after = getattr(self.config, "JUNCTION_AFTER", None) or self.mapped_time()
        self.get_logger().info("갈림길 판단은 {:.0f}초 주행 뒤부터".format(self.junction_after))
        self.reset()
        self.create_timer(1 / 20, self.tick)

    def mapped_time(self):
        """맵핑 기록(course*.csv) 주행 시간의 60%. 그 전에 선을 놓치면 갈림길이 아님"""
        times = []
        for name in glob.glob(os.path.join(HERE, "course*.csv")):
            with open(name) as f:
                p = [tuple(map(float, line.split(","))) for line in f if line.strip()]
            times.append(sum(math.dist(a, b) for a, b in zip(p, p[1:])) / self.CM_PER_SEC)
        return 0.6 * sum(times) / len(times) if times else 5.0

    def reset(self):
        self.running = False
        self.line_time, self.lost_since, self.final_time = 0.0, None, 0.0
        self.told = False
        self.state, self.target, self.dest = "LINE", None, None
        self.elapsed = self.stem_run = self.branch_run = 0.0
        self.error, self.error_time = float("nan"), 0.0
        self.stop_sign = False
        self.speed_now, self.last = 0.0, time.monotonic()

    def event(self, text):
        self.event_pub.publish(String(data=text))

    def on_lane(self, msg):
        self.error, self.error_time = msg.data, time.monotonic()

    def on_stop(self, msg):
        self.stop_sign = bool(msg.data[0])

    def on_command(self, msg):
        command, _, value = msg.data.partition(":")
        if command == "start" and not self.running:
            if self.state == "DONE":
                self.reset()
            self.running, self.last = True, time.monotonic()
            self.event("출발합니다.")
        elif command == "stop":
            self.event("긴급 정지했습니다." if self.running else "정지 상태입니다.")
            self.running, self.speed_now = False, 0.0
            self.publish_wheels(0, 0)
        elif command == "reset":
            self.reset()
            self.publish_wheels(0, 0)
        elif command == "speed":
            self.speed = max(35, min(60, self.speed + int(value)))
            self.event("속도 {}".format(self.speed))
        elif command == "dest" and value in self.DEST:
            if self.state == "DONE":
                self.reset()
            if self.state == "LINE":
                self.dest = value
                self.event("목적지: {}".format(value))
            else:
                self.event("이미 갈림길을 지나는 중이라 바꿀 수 없어요.")

    def follow(self):
        # 선을 못 찾았거나 인식 결과가 0.5초 넘게 끊기면 정지
        if self.error != self.error or time.monotonic() - self.error_time > 0.5:
            return 0, 0
        turn = self.config.KP * self.error
        return (int(max(-30, min(70, self.speed + turn))),
                int(max(-30, min(70, self.speed - turn))))

    def step(self, dt):
        s = self.speed
        scaled = dt * s / self.config.SPEED      # 속도가 바뀌어도 같은 거리, 각도
        if time.monotonic() - self.error_time > 0.5:
            return 0, 0                          # 카메라가 끊기면 어느 상태든 정지
        if self.state == "LINE":
            if self.error == self.error:            # 선이 보임
                self.lost_since = None
                self.line_time += scaled
                return self.follow()
            now = time.monotonic()
            if self.lost_since is None:
                self.lost_since = now
            if now - self.lost_since < 0.3:          # 잠깐 끊긴 것은 무시
                return 0, 0
            if self.line_time >= self.junction_after and self.dest:
                self.target = self.DEST[self.dest]
                self.state, self.elapsed = "GO", 0.0
                self.event("갈림길 확인, {}(으)로 갑니다.".format(self.dest))
                return s, s
            if not self.told:
                self.told = True
                self.event("선이 안 보여 멈췄어요. 주행 {:.0f}초 (갈림길 기준 {:.0f}초), 목적지 {}".format(
                    self.line_time, self.junction_after, self.dest or "없음"))
            return 0, 0
        if self.state == "GO":
            self.elapsed += scaled
            if self.elapsed >= self.config.GO_TIME:
                self.state, self.elapsed = "TURN", 0.0
            return s, s
        if self.state == "TURN":
            self.elapsed += scaled
            if self.elapsed >= self.config.TURN_TIME:
                self.state, self.stop_sign = "FINAL", False
            return (-s, s) if self.target == 100 else (s, -s)
        if self.stop_sign:
            self.state, self.running = "DONE", False
            return 0, 0
        self.final_time += scaled
        if self.error != self.error and self.final_time < 2.0:
            return s, s          # 회전 직후 선이 아직 안 보이면 잠시 직진
        return self.follow()

    def tick(self):
        now = time.monotonic()
        dt, self.last = min(now - self.last, 0.2), now
        distance = self.speed_now / self.config.SPEED * self.CM_PER_SEC * dt
        if self.state in ("LINE", "GO"):
            self.stem_run += distance
        elif self.state == "FINAL":
            self.branch_run += distance
        l, r = self.step(dt) if self.running else (0, 0)
        self.speed_now = (l + r) / 2
        self.publish_wheels(l, r)
        keys = ("state", "running", "dest", "speed", "elapsed", "stem_run", "branch_run")
        self.status_pub.publish(String(data=json.dumps({k: getattr(self, k) for k in keys})))

    def publish_wheels(self, l, r):
        self.wheels_pub.publish(Int32MultiArray(data=[int(l), int(r)]))


# ---------------- 모터 ----------------
class MotorNode(Node):
    def __init__(self):
        super().__init__("motor_node")
        from HandsON_BuildHat_API import Motor
        self.left, self.right = Motor("E"), Motor("B")   # 왼쪽은 전진이 마이너스
        self.last = time.monotonic()
        self.create_subscription(Int32MultiArray, "/wheels", self.on_wheels, 1)
        self.create_timer(0.1, self.watchdog)

    def on_wheels(self, msg):
        self.last = time.monotonic()
        l, r = msg.data
        if l == 0 and r == 0:
            self.stop()
        else:
            self.left.start(-l)
            self.right.start(r)

    def watchdog(self):
        if time.monotonic() - self.last > 0.5:   # 명령이 끊기면 정지
            self.stop()

    def stop(self):
        self.left.stop()
        self.right.stop()


# ---------------- 화면 ----------------
def run_gui():
    """course_gui.py 화면을 그대로 쓰고, 카메라와 모터 대신 토픽으로 주고받는다"""
    config = settings()
    config.drive = lambda l, r: None
    sys.modules["mission"] = config          # 화면 프로세스는 모터를 열지 않음
    import course_gui

    course_gui.base.cv2 = types.SimpleNamespace(      # 화면 프로세스는 카메라를 열지 않음
        VideoCapture=lambda i: types.SimpleNamespace(set=lambda *a: None),
        CAP_PROP_FRAME_WIDTH=0, CAP_PROP_FRAME_HEIGHT=0, CAP_PROP_BUFFERSIZE=0)
    node = Node("gui_node")
    commands = node.create_publisher(String, "/car/command", 10)

    class RosApp(course_gui.CourseApp):
        def send_command(self, text):
            commands.publish(String(data=text))

        def start(self):
            self.send_command("start")

        def stop(self):
            self.send_command("stop")

        def restart(self):
            self.send_command("reset")

        def act(self, actions):
            if not actions:
                self.log("AI", "이해하지 못했어요. 출발, 멈춰, 상태, 속도, 집, 학교로 말해주세요.")
            for kind, value in actions:
                if kind in ("start", "stop"):
                    getattr(self, kind)()
                elif kind in ("speed", "dest"):
                    self.send_command("{}:{}".format(kind, value))
                elif kind == "status":
                    self.log("AI", self.status())
                elif kind == "ask_dest":
                    self.log("AI", "집과 학교 중 어디로 갈까요?")

        def on_status(self, msg):
            data = json.loads(msg.data)
            before = self.state
            config.SPEED_NOW = data.pop("speed")
            self.__dict__.update(data)
            if before != "DONE" and self.state == "DONE":
                self.arrive()
            else:
                self.draw()

        def status(self):
            where = {"LINE": "갈림길 전 차선 주행", "GO": "갈림길 진입", "TURN": "회전",
                     "FINAL": "목적지로 주행", "DONE": "도착"}[self.state]
            return "{}, {}, 속도 {}, 목적지 {}".format(
                "주행 중" if self.running else "정지", where,
                getattr(config, "SPEED_NOW", config.SPEED), self.dest or "미정")

        def tick(self):
            try:
                while not self.replies.empty():      # LLM 답
                    self.act(self.replies.get())
                for _ in range(10):
                    rclpy.spin_once(node, timeout_sec=0)
            finally:
                self.timer = self.root.after(30, self.tick)

        def close(self):
            self.send_command("stop")
            self.root.after_cancel(self.timer)
            self.root.destroy()

    root = course_gui.base.tk.Tk()
    app = RosApp(root)
    node.create_subscription(String, "/car/status", app.on_status, 1)
    node.create_subscription(String, "/car/event", lambda m: app.log("AI", m.data), 10)
    try:
        root.mainloop()
    finally:
        node.destroy_node()


NODES = {"camera": CameraNode, "lane": LaneNode,
         "stop": StopNode, "control": ControlNode, "motor": MotorNode}


def main():
    role = sys.argv[1] if len(sys.argv) > 1 else ""
    if role not in NODES and role != "gui":
        raise SystemExit(__doc__)
    rclpy.init()
    node = None
    try:
        if role == "gui":
            run_gui()
        else:
            node = NODES[role]()
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if isinstance(node, MotorNode):
            node.stop()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
