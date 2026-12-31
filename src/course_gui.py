"""실제 코스를 화면에 보여주고, 집/학교를 누르면 코스를 따라 주행한다."""
import glob
import json
import math
import os

import drive_gui as base
import mission

base.open_sensor = lambda: None      # 코스를 알고 있어 방향 센서는 필요 없음
LENGTHS = os.path.join(base.HERE, "lengths.json")

# 과제 그림 위의 좌표 (노란 중앙선). 출발점은 위쪽 끝, 왼쪽을 보고 출발
STEM = [(1025, 383), (780, 383), (740, 390), (712, 415), (700, 455), (690, 600),
        (682, 725), (695, 760), (730, 788), (780, 794), (835, 788), (878, 763),
        (900, 718), (908, 650), (925, 612), (955, 590), (1000, 583), (1336, 583)]
BRANCH = {"학교": [(1336, 583), (1334, 345)], "집": [(1336, 583), (1343, 825)]}
ICON = {"학교": (1540, 345), "집": (1570, 860)}


def screen(p):
    return (p[0] - 600) * 0.52 + 10, (p[1] - 270) * 0.52 + 110


def length(path):
    return sum(math.dist(a, b) for a, b in zip(path, path[1:]))


def part(path, ratio):
    """경로의 ratio(0~1)까지 잘라낸 점 목록과 진행 방향"""
    left = length(path) * max(0.0, min(1.0, ratio))
    out = [path[0]]
    for a, b in zip(path, path[1:]):
        d = math.dist(a, b)
        angle = math.atan2(b[1] - a[1], b[0] - a[0])
        if left <= d:
            out.append((a[0] + (b[0] - a[0]) * left / d, a[1] + (b[1] - a[1]) * left / d))
            break
        out.append(b)
        left -= d
    return out, angle


def load_lengths():
    """출발~갈림길, 갈림길~정지의 거리. 지난 주행 값 > 맵핑 기록 > 임시값"""
    if os.path.exists(LENGTHS):
        with open(LENGTHS) as f:
            return json.load(f)
    totals = []
    for name in glob.glob(os.path.join(base.HERE, "course*.csv")):
        with open(name) as f:
            points = [tuple(map(float, line.split(","))) for line in f if line.strip()]
        totals.append(length(points))
    total = sum(totals) / len(totals) if totals else 300.0
    ratio = length(STEM) / (length(STEM) + length(BRANCH["학교"]))
    return {"stem": total * ratio, "branch": total * (1 - ratio)}


class CourseApp(base.App):
    def __init__(self, root):
        self.lengths = load_lengths()
        super().__init__(root)
        self.canvas.bind("<Button-1>", self.on_click)
        base.tk.Button(root, text="처음부터 (차를 출발점에 놓고 누르기)",
                       command=self.restart).grid(row=1, column=0, pady=(0, 8))
        self.log("안내", "지도에서 학교나 집을 누르면 코스를 따라 출발합니다.")

    def new_run(self):
        self.stem_run = self.branch_run = 0.0
        super().new_run()

    def restart(self):
        self.stop()
        self.dest = None
        self.new_run()

    def on_click(self, event):
        for name in BRANCH:
            targets = (screen(ICON[name]), screen(BRANCH[name][-1]))
            if any(math.dist((event.x, event.y), t) < 45 for t in targets):
                self.say("{}으로 가".format(name))

    def record(self, dt):
        d = self.speed_now / base.BASE_SPEED * base.CM_PER_SEC * dt
        if self.state in ("LINE", "GO"):
            self.stem_run += d
        elif self.state == "FINAL":
            self.branch_run += d
        self.draw()

    def arrive(self):
        self.running = False
        self.speed_now = 0.0
        self.draw()
        self.log("AI", "{}에 도착해서 정지했습니다.".format(self.dest))
        # 이번에 실제로 간 거리를 저장해 다음에 차 위치를 더 정확히 표시
        if self.stem_run > 10 and self.branch_run > 5:
            self.lengths = {"stem": self.stem_run, "branch": self.branch_run}
            with open(LENGTHS, "w") as f:
                json.dump(self.lengths, f)

    def line(self, path, **options):
        self.canvas.create_line(*[v for p in path for v in screen(p)],
                                capstyle="round", joinstyle="round", **options)

    def draw(self):
        c = self.canvas
        c.delete("all")
        ends = {n: [b[0], (b[1][0], b[1][1] + (-25 if n == "학교" else 50))]
                for n, b in BRANCH.items()}
        roads = [STEM] + list(ends.values())
        for color, width in (("#d9c400", 56), ("#2b2b2b", 50), ("#ffd600", 4)):
            for road in roads:
                self.line(road, fill=color, width=width)

        # 지나온 길과 현재 위치
        state = self.state
        if state == "LINE":
            done, angle = part(STEM, min(self.stem_run / self.lengths["stem"], 0.9))
        elif state == "GO":
            start = min(self.stem_run / self.lengths["stem"], 0.9)
            done, angle = part(STEM, start + (1 - start) * self.elapsed / mission.GO_TIME)
        else:
            done, angle = part(STEM, 1)
        branch = BRANCH.get(self.dest)
        if state in ("TURN", "FINAL", "DONE") and branch:
            ratio = {"TURN": 0, "DONE": 1}.get(state, min(
                self.branch_run / self.lengths["branch"], 0.95))
            way, way_angle = part(branch, ratio)
            done += way[1:]
            if state != "TURN" or self.elapsed > mission.TURN_TIME / 2:
                angle = way_angle
        if len(done) > 1:
            self.line(done, fill="#29b6f6", width=8)

        for name, b in BRANCH.items():
            x, y = screen(b[-1])
            c.create_polygon(x - 17, y, x + 13, y - 17, x + 13, y + 17, fill="red", outline="white")
            c.create_text(x + 3, y, text="STOP", fill="white", font=("", 7, "bold"))
            self.icon(name)

        x, y = screen(done[-1])
        car = []
        for turn, size in ((0, 17), (2.4, 14), (-2.4, 14)):
            car += [x + size * math.cos(angle + turn), y + size * math.sin(angle + turn)]
        c.create_polygon(*car, fill="#1976d2", outline="white", width=2)

    def icon(self, name):
        c = self.canvas
        x, y = screen(ICON[name])
        picked = "#1976d2" if self.dest == name else "black"
        if name == "학교":
            c.create_rectangle(x - 32, y - 8, x + 32, y + 24, fill="#bbdefb", outline=picked, width=2)
            c.create_polygon(x - 14, y - 8, x, y - 24, x + 14, y - 8, fill="#ef6c4f", outline=picked)
        else:
            c.create_rectangle(x - 22, y - 4, x + 22, y + 24, fill="#f5e6b8", outline=picked, width=2)
            c.create_polygon(x - 30, y - 4, x, y - 28, x + 30, y - 4, fill="#e57399", outline=picked)
        c.create_rectangle(x - 6, y + 8, x + 6, y + 24, fill="#8d6e63")
        c.create_text(x, y + 38, text=name, fill=picked, font=("", 13, "bold"))


if __name__ == "__main__":
    root = base.tk.Tk()
    app = CourseApp(root)
    try:
        root.mainloop()
    finally:
        mission.drive(0, 0)
