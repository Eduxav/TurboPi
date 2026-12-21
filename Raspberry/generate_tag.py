import cv2
import numpy as np
from pupil_apriltags import Detector

# ⚠ ajuste depois de calibrar
fx = 620
fy = 620
cx = 400
cy = 300

tag_size = 0.05  # ajuste para seu tamanho real

detector = Detector(families="tag36h11")

cap = cv2.VideoCapture(0)

while True:
    ret, frame = cap.read()
    if not ret:
        continue

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

    results = detector.detect(
        gray,
        estimate_tag_pose=True,
        camera_params=(fx, fy, cx, cy),
        tag_size=tag_size
    )

    for r in results:
        t = r.pose_t

        dist = t[2]
        lateral = t[0]

        print(f"Distância: {dist} m | Erro lateral: {lateral} m")

    cv2.imshow("Pose", frame)

    if cv2.waitKey(1) == 27:
        break

cap.release()
cv2.destroyAllWindows()
