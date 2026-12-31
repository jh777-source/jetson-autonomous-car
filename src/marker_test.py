import cv2
import numpy as np

aruco = cv2.aruco
DICTS = {100: aruco.DICT_4X4_250, 200: aruco.DICT_7X7_250}


def find_markers(frame):
    """[(ID, 꼭짓점 4개)] 반환"""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    found = []
    for want, name in DICTS.items():
        if hasattr(aruco, "ArucoDetector"):
            detector = aruco.ArucoDetector(aruco.getPredefinedDictionary(name),
                                           aruco.DetectorParameters())
            corners, ids, _ = detector.detectMarkers(gray)
        else:
            corners, ids, _ = aruco.detectMarkers(gray, aruco.Dictionary_get(name))
        if ids is not None:
            for c, i in zip(corners, ids.flatten()):
                if i == want:
                    found.append((want, c[0].astype(int)))
    return found


def find_triangles(frame):
    """빨간 삼각형들의 꼭짓점 반환"""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, 100, 70), (10, 255, 255))
    mask |= cv2.inRange(hsv, (165, 100, 70), (179, 255, 255))
    contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
    found = []
    for c in contours:
        if cv2.contourArea(c) < 300:
            continue
        hull = cv2.convexHull(c)
        shape = cv2.approxPolyDP(hull, 0.06 * cv2.arcLength(hull, True), True)
        if len(shape) == 3:
            found.append(shape.reshape(-1, 2))
    return found


def main():
    cap = cv2.VideoCapture(0)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

    while True:
        ret, frame = cap.read()
        if not ret:
            break
        items = [("ID {}".format(i), p) for i, p in find_markers(frame)]
        items += [("STOP", p) for p in find_triangles(frame)]
        for name, pts in items:
            cv2.polylines(frame, [pts], True, (0, 255, 0), 2)
            bottom = int(pts[:, 1].max())  # 클수록 가까움
            x, y = pts.min(axis=0)
            cv2.putText(frame, "{} y={}".format(name, bottom), (int(x), max(int(y) - 8, 20)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        cv2.imshow("Marker Test", frame)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
