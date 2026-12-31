import time

import cv2
import numpy as np
from HandsON_BuildHat_API import Motor

from line_tracking2 import find_center
from marker_test import find_markers, find_triangles

SPEED = 45
KP = 0.15
MARK_Y = 430      # 마커가 이만큼 가까우면 회전 준비
STOP_Y = 280      # 삼각형이 이만큼 가까우면 정지
GO_TIME = 2.0     # 마커 확인 후 직진 시간(초)
TURN_TIME = 1.0   # T자 회전 시간(초)

left = Motor("E")    # 왼쪽: 전진이 마이너스
right = Motor("B")


def drive(l, r):
    if l == 0 and r == 0:
        left.stop()
        right.stop()
    else:
        left.start(-l)
        right.start(r)


def follow(frame):
    points, _ = find_center(frame)
    if len(points) < 5:
        return 0, 0
    turn = KP * (np.mean([x for x, _ in points]) - 320)
    return (int(np.clip(SPEED + turn, -30, 70)),
            int(np.clip(SPEED - turn, -30, 70)))


def main():
    cap = cv2.VideoCapture(0)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    state = "LINE"    # LINE -> GO -> TURN -> FINAL -> DONE
    target = None     # 100(왼쪽) 또는 200(오른쪽)
    since = 0
    stop_count = 0

    try:
        while True:
            ret, frame = cap.read()
            if not ret:
                break
            now = time.monotonic()
            l, r = 0, 0

            if state == "LINE":
                l, r = follow(frame)
                near = {i for i, p in find_markers(frame) if p[:, 1].max() >= MARK_Y}
                if len(near) == 1:
                    target = near.pop()
                    state, since = "GO", now
                elif len(near) == 2:   # 둘 다 보이면 방향을 알 수 없어 정지
                    l, r = 0, 0
            elif state == "GO":
                l, r = SPEED, SPEED
                if now - since >= GO_TIME:
                    state, since = "TURN", now
            elif state == "TURN":
                l, r = (-SPEED, SPEED) if target == 100 else (SPEED, -SPEED)
                if now - since >= TURN_TIME:
                    state = "FINAL"
            elif state == "FINAL":
                l, r = follow(frame)
                close = any(p[:, 1].max() >= STOP_Y for p in find_triangles(frame))
                stop_count = stop_count + 1 if close else 0
                if stop_count >= 3:
                    state = "DONE"
                    l, r = 0, 0

            drive(l, r)
            text = "{} {} L:{} R:{}".format(state, target or "", l, r)
            cv2.putText(frame, text, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
            cv2.imshow("Mission", frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    finally:
        drive(0, 0)
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
