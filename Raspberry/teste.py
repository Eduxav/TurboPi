import cv2
import time

pipeline = (
    "v4l2src device=/dev/video0 io-mode=2 ! "
    "video/x-raw,format=YUY2,width=640,height=480,framerate=30/1 ! "
    "queue max-size-buffers=1 leaky=downstream ! "
    "videoconvert n-threads=2 ! "
    "video/x-raw,format=BGR ! "
    "appsink max-buffers=1 drop=true sync=false"
)

cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)

if not cap.isOpened():
    raise RuntimeError("Falha ao abrir câmera pelo GStreamer")

frames = 300
start = time.perf_counter()

for _ in range(frames):
    ok, frame = cap.read()
    if not ok:
        raise RuntimeError("Falha ao capturar frame")

elapsed = time.perf_counter() - start
cap.release()

print(f"FPS: {frames / elapsed:.2f}")
