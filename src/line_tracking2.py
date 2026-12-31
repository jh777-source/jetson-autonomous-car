import cv2
import numpy as np

lower_yellow = np.array([15, 30, 50])
upper_yellow = np.array([70, 255, 255])


def find_center(frame):
    mask = cv2.inRange(cv2.cvtColor(frame, cv2.COLOR_BGR2HSV), lower_yellow, upper_yellow)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    h, w = mask.shape
    center = w // 2
    points = []
    for y in range(int(h * 0.95), int(h * 0.50), -10):  # 아래 -> 위
        half = 0.62 * y + 86  # 이 높이에서 도로 폭의 절반
        xs = np.where(mask[y] > 0)[0]
        left, right = xs[xs < center], xs[xs >= center]
        if left.size and right.size and right.min() - left.max() > half:
            found = (left.max() + right.min()) / 2
        elif left.size and not right.size:   # 왼쪽 선만 보임
            found = left.max() + half
        elif right.size and not left.size:   # 오른쪽 선만 보임
            found = right.min() - half
        else:
            continue
        center = int(np.clip(found, 0, w - 1))
        points.append((center, y))
    return points, mask


def main():
    cap = cv2.VideoCapture(0)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

    while True:
        ret, frame = cap.read()
        if not ret:
            print("카메라 영상을 읽을 수 없습니다.")
            break
        points, mask = find_center(frame)
        middle = frame.shape[1] // 2
        cv2.line(frame, (middle, 240), (middle, 480), (255, 255, 255), 2)
        for p in points:
            cv2.circle(frame, p, 5, (0, 255, 0), -1)
        if len(points) >= 5:
            error = int(np.mean([x for x, _ in points]) - middle)
            text = "Error: {}".format(error)
        else:
            text = "LANE NOT DETECTED"
        cv2.putText(frame, text, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
        cv2.imshow("Lane Tracking", frame)
        cv2.imshow("Yellow Mask", mask)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
