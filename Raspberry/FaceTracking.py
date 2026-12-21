# -----------------------
# HAILO YOLO Detector
# -----------------------
import cv2
import time
import math
import threading
import numpy as np
from pathlib import Path

from pathlib import Path
import cv2
import numpy as np

from hailo_platform import (
    HEF,
    VDevice,
    ConfigureParams,
    HailoStreamInterface,
    InferVStreams,
    InputVStreamParams,
    OutputVStreamParams,
)


class HailoYoloDetector:

    # Classes do modelo YOLOv8 COCO usado pelo Hailo Model Zoo.
    COCO_NAMES = (
        "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train",
        "truck", "boat", "traffic light", "fire hydrant", "stop sign",
        "parking meter", "bench", "bird", "cat", "dog", "horse", "sheep",
        "cow", "elephant", "bear", "zebra", "giraffe", "backpack",
        "umbrella", "handbag", "tie", "suitcase", "frisbee", "skis",
        "snowboard", "sports ball", "kite", "baseball bat", "baseball glove",
        "skateboard", "surfboard", "tennis racket", "bottle", "wine glass",
        "cup", "fork", "knife", "spoon", "bowl", "banana", "apple",
        "sandwich", "orange", "broccoli", "carrot", "hot dog", "pizza",
        "donut", "cake", "chair", "couch", "potted plant", "bed",
        "dining table", "toilet", "tv", "laptop", "mouse", "remote",
        "keyboard", "cell phone", "microwave", "oven", "toaster", "sink",
        "refrigerator", "book", "clock", "vase", "scissors", "teddy bear",
        "hair drier", "toothbrush"
    )

    def __init__(self,
                 hef_path="/usr/local/hailo/resources/models/hailo8/yolov8m.hef",
                 conf=0.35):

        self.conf = float(conf)
        self.hef_path = Path(hef_path).expanduser()
        if not self.hef_path.is_file():
            raise FileNotFoundError(f"HEF não encontrado: {self.hef_path}")

        self.hef = HEF(str(self.hef_path))

        self.vdevice = VDevice()

        configure_params = ConfigureParams.create_from_hef(
            self.hef,
            interface=HailoStreamInterface.PCIe
        )

        self.network_group = self.vdevice.configure(
            self.hef,
            configure_params
        )[0]

        self.network_group_params = self.network_group.create_params()

        # PERFORMANCE
        self.input_params = InputVStreamParams.make_from_network_group(
            self.network_group,
            quantized=True
        )

        self.output_params = OutputVStreamParams.make_from_network_group(
            self.network_group,
            # As caixas e scores do NMS precisam ser float32.
            quantized=False
        )

        self.input_info = self.hef.get_input_vstream_infos()[0]

        self.input_name = self.input_info.name

        shape = self.input_info.shape

        self.input_h = int(shape[0])
        self.input_w = int(shape[1])
        self.input_c = int(shape[2])

        # Mantém a rede ativa e os VStreams abertos. Abrir/fechar estes
        # contextos em cada frame reduz muito o FPS.
        self._lock = threading.Lock()
        self._closed = False
        self._activation_context = self.network_group.activate(
            self.network_group_params
        )
        self._activation_context.__enter__()
        self._infer_context = InferVStreams(
            self.network_group,
            self.input_params,
            self.output_params
        )
        self._infer_pipeline = self._infer_context.__enter__()

        print(
            f"[HAILO] Modelo: {self.hef_path} | Input esperado: "
            f"{self.input_w}x{self.input_h}x{self.input_c}"
        )

    def preprocess(self, frame_bgr):

        if frame_bgr is None or frame_bgr.size == 0:
            raise ValueError("Frame vazio recebido pelo detector Hailo")

        h0, w0 = frame_bgr.shape[:2]

        rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)

        # Letterbox equivalente ao usado pelo detection.py. Isso preserva a
        # proporção da câmera 640x480 ao alimentar o YOLO quadrado.
        scale = min(self.input_w / w0, self.input_h / h0)
        resized_w = max(1, int(round(w0 * scale)))
        resized_h = max(1, int(round(h0 * scale)))
        resized = cv2.resize(
            rgb,
            (resized_w, resized_h),
            interpolation=cv2.INTER_LINEAR
        )

        pad_x = (self.input_w - resized_w) // 2
        pad_y = (self.input_h - resized_h) // 2
        rgb = np.full(
            (self.input_h, self.input_w, self.input_c),
            114,
            dtype=np.uint8
        )
        rgb[pad_y:pad_y + resized_h, pad_x:pad_x + resized_w] = resized

        rgb = np.ascontiguousarray(rgb, dtype=np.uint8)
        rgb = np.expand_dims(rgb, axis=0)

        transform = {
            "orig_w": w0,
            "orig_h": h0,
            "scale": scale,
            "pad_x": pad_x,
            "pad_y": pad_y,
        }
        return rgb, transform

    def infer(self, frame_bgr):

        if self._closed:
            raise RuntimeError("Detector Hailo já foi fechado")

        inp, transform = self.preprocess(frame_bgr)
        with self._lock:
            outputs = self._infer_pipeline.infer({self.input_name: inp})

        return outputs, transform

    def detect(self, frame_bgr):

        outputs, transform = self.infer(frame_bgr)
        return self.parse_outputs(outputs, transform)

    @staticmethod
    def _normalise_class_detections(class_dets):
        """Normaliza uma saída NMS de classe para linhas [y1,x1,y2,x2,score]."""
        if class_dets is None:
            return np.empty((0, 5), dtype=np.float32)

        try:
            arr = np.asarray(class_dets, dtype=np.float32)
        except ValueError:
            return np.empty((0, 5), dtype=np.float32)
        if arr.size == 0:
            return np.empty((0, 5), dtype=np.float32)
        arr = np.squeeze(arr)
        if arr.ndim == 1:
            return arr.reshape(1, -1) if arr.size >= 5 else np.empty((0, 5))
        if arr.ndim == 2 and arr.shape[-1] >= 5:
            return arr
        if arr.ndim == 2 and arr.shape[0] >= 5:
            return arr.T
        return np.empty((0, 5), dtype=np.float32)

    def parse_outputs(self,
                      outputs,
                      transform):

        detections = []

        if not outputs:
            return detections


        out = next(iter(outputs.values()))

        # Remove a dimensão do batch.
        # O Hailo NMS pode retornar: [batch][80 classes][N detecções][5 valores]
        if isinstance(out, np.ndarray):
            if out.ndim > 0 and out.shape[0] == 1:
                out = out[0]

        elif isinstance(out, (list, tuple)):
            while (
                len(out) == 1
                and isinstance(out[0], (list, tuple, np.ndarray))
            ):
                out = out[0]
        # O NMS do Model Zoo normalmente retorna uma lista/array por classe.
        for cls_id, raw_class_dets in enumerate(out):
            class_dets = self._normalise_class_detections(raw_class_dets)

            for det in class_dets:
                if len(det) < 5:
                    continue

                ymin, xmin, ymax, xmax, score = det[:5]
                score = float(score)
                if score < self.conf:
                    continue

                # NMS costuma produzir coordenadas normalizadas. Também aceita
                # coordenadas absolutas do tensor de entrada para robustez.
                coords = np.asarray([ymin, xmin, ymax, xmax], dtype=np.float32)
                if float(np.max(np.abs(coords))) <= 1.5:
                    ymin, ymax = float(ymin) * self.input_h, float(ymax) * self.input_h
                    xmin, xmax = float(xmin) * self.input_w, float(xmax) * self.input_w

                scale = transform["scale"]
                x1 = int(round((float(xmin) - transform["pad_x"]) / scale))
                y1 = int(round((float(ymin) - transform["pad_y"]) / scale))
                x2 = int(round((float(xmax) - transform["pad_x"]) / scale))
                y2 = int(round((float(ymax) - transform["pad_y"]) / scale))

                orig_w = transform["orig_w"]
                orig_h = transform["orig_h"]
                x1 = max(0, min(orig_w - 1, x1))
                y1 = max(0, min(orig_h - 1, y1))
                x2 = max(0, min(orig_w, x2))
                y2 = max(0, min(orig_h, y2))
                if x2 <= x1 or y2 <= y1:
                    continue

                name = (
                    self.COCO_NAMES[cls_id]
                    if cls_id < len(self.COCO_NAMES)
                    else f"class_{cls_id}"
                )

                detections.append(
                    {
                        "cls": cls_id,
                        "name": name,
                        "conf": score,
                        "xyxy": (x1, y1, x2, y2),
                        "center": (
                            (x1 + x2) // 2,
                            (y1 + y2) // 2
                        ),
                        "area": max(
                            0,
                            (x2 - x1) * (y2 - y1)
                        )
                    }
                )

        return detections

    def close(self):
        if self._closed:
            return
        self._closed = True

        try:
            self._infer_context.__exit__(None, None, None)
        except Exception:
            pass
        try:
            self._activation_context.__exit__(None, None, None)
        except Exception:
            pass
        try:
            self.vdevice.release()
        except Exception:
            pass


class AsyncHailoWorker:
    """Executa o Hailo em paralelo e mantém somente o frame mais recente.

    A fila lógica tem tamanho 1: quando o Hailo ainda está ocupado, um novo
    frame substitui o frame pendente. Isso evita atraso crescente no robô.
    """

    def __init__(self, detector):
        self.detector = detector
        self._condition = threading.Condition()
        self._pending = None
        self._latest = None
        self._next_frame_id = 0
        self._running = True
        self._thread = threading.Thread(
            target=self._run,
            name="hailo-yolo-worker",
            daemon=True,
        )
        self._thread.start()

    def submit(self, frame):
        if frame is None or frame.size == 0:
            return None

        # A cópia desacopla o buffer da câmera do processamento assíncrono.
        frame_copy = np.ascontiguousarray(frame.copy())
        with self._condition:
            if not self._running:
                return None
            frame_id = self._next_frame_id
            self._next_frame_id += 1
            self._pending = (frame_id, frame_copy)
            self._condition.notify()
        return frame_id

    def get_latest(self):
        """Retorna o último pacote pronto sem bloquear o loop principal."""
        with self._condition:
            return self._latest

    def _run(self):
        while True:
            with self._condition:
                self._condition.wait_for(
                    lambda: not self._running or self._pending is not None
                )
                if not self._running:
                    return

                frame_id, frame = self._pending
                self._pending = None

            started = time.perf_counter()
            detections = None
            error = None
            try:
                detections = self.detector.detect(frame)
            except Exception as exc:
                error = exc

            packet = {
                "frame_id": frame_id,
                "detections": detections,
                "error": error,
                "latency_ms": (time.perf_counter() - started) * 1000.0,
                "completed_at": time.monotonic(),
            }
            with self._condition:
                self._latest = packet

    def close(self):
        with self._condition:
            if not self._running:
                return
            self._running = False
            self._pending = None
            self._condition.notify_all()
        self._thread.join(timeout=3.0)

# -----------------------
# EyeTracker usando Hailo
# -----------------------
class EyeTracker:
    def __init__(self, lost_timeout=3.0, device="cpu"):
        calconfig.subscribe(self)

        self.cfg = cfg

        # Kalman
        self.kalmanmedia = KalmanFilter2DMediaPipe()
        self.kalmanyolo = KalmanFilter2DYolo()

        # Servo limits
        self.servo_x_min, self.servo_x_max = self.cfg.servos.pan
        self.servo_y_min, self.servo_y_max = self.cfg.servos.tilt

        # PID/config
        self.min_speed = self.cfg.pid.min_speed
        self.target_area = self.cfg.pid.target_area
        self.deadband_x, self.deadband_y = self.cfg.pid.deadband_px
        self.modeldetect = self.cfg.detect.modeldetect

        self.servo_x_pid = PID.PID(**self.cfg.pid.servo_x.__dict__)
        self.servo_y_pid = PID.PID(**self.cfg.pid.servo_y.__dict__)

        self.scan_pan_dir = self.cfg.servos.scan.pan_init_direction
        self.scan_tilt_dir = self.cfg.servos.scan.tilt_init_direction

        # Estados
        self.last_seen = time.time()
        self.last_scan_time = time.time()
        self.last_seen_kallman = time.time()
        self.predOK = False

        # -----------------------
        # Hailo YOLO principal
        # -----------------------
        self.hailo_yolo = None
        self.hailo_worker = None
        self.hailo_enabled = False
        self._last_hailo_result_id = -1
        self._last_hailo_error_log = 0.0

        hef_path = Path(
            getattr(
                self.cfg.yolo,
                "hef_path",
                "/usr/local/hailo/resources/models/hailo8/yolov8m.hef"
            )
        )
        try:
            self.hailo_yolo = HailoYoloDetector(
                hef_path=hef_path,
                conf=float(self.cfg.yolo.confidence_threshold)
            )
            self.hailo_worker = AsyncHailoWorker(self.hailo_yolo)
            self.hailo_enabled = True
            print(f"[HAILO] Modelo carregado em worker paralelo: {hef_path}")

        except Exception as e:
            if self.hailo_worker is not None:
                self.hailo_worker.close()
                self.hailo_worker = None
            if self.hailo_yolo is not None:
                self.hailo_yolo.close()
            self.hailo_yolo = None
            self.hailo_enabled = False
            print(f"[HAILO] Falha ao carregar HEF. Fallback ativo. Erro: {e}")

        # -----------------------
        # MediaPipe fallback
        # -----------------------
        self.mp_face = mp.solutions.face_detection
        self.face = self.mp_face.FaceDetection(
            min_detection_confidence=float(self.cfg.mediapipe.confidence_threshold)
        )

        self.mp_people = MPDet(
            str(MODEL),
            score_thr=float(self.cfg.mediapipe.confidence_threshold)
        )

        # -----------------------
        # AprilTag Dock
        # -----------------------
        cx = int(self.cfg.camera.width / 2)
        cy = int(self.cfg.camera.height / 2)

        self.apriltag_detector = AprilTagDockDetector(
            tag_size_m=0.035,
            fx=self.cfg.SLAM2.Control.Dock.apriltag_fx,
            fy=self.cfg.SLAM2.Control.Dock.apriltag_fx,
            cx=cx,
            cy=cy,
            tag_id=5,
            yaw_mode="bearing_rb",
            lat_mode="from_yaw",
            hybrid_w_pixel=0.7,
            image_is_mirrored=False,
            auto_calib=False,
            auto_calib_px_gate=10,
            auto_calib_yaw_gate=0.1,
            filter_yaw=True
        )

    # -----------------------
    # Hailo YOLO
    # -----------------------
    def modeloyolo(self, frame):
        candidates = []

        if not self.hailo_enabled or self.hailo_worker is None:
            return None, None, None, None, None

        # Nunca bloqueia: entrega o frame ao worker e consulta o último
        # resultado concluído. Frames pendentes antigos são descartados.
        self.hailo_worker.submit(frame)
        packet = self.hailo_worker.get_latest()

        if packet is None:
            return self._predict_yolo(frame)

        result_id = int(packet["frame_id"])
        if result_id == self._last_hailo_result_id:
            # Não corrige o Kalman duas vezes com a mesma medição.
            return self._predict_yolo(frame)
        self._last_hailo_result_id = result_id

        if packet["error"] is not None:
            now = time.monotonic()
            if now - self._last_hailo_error_log >= 2.0:
                print(f"[HAILO] Inferência assíncrona falhou: {packet['error']}")
                self._last_hailo_error_log = now
            return self._predict_yolo(frame)

        dets = packet["detections"] or []

        for i, d in enumerate(dets):
            x1, y1, x2, y2 = d["xyxy"]
            conf = float(d["conf"])
            name = d["name"]
            area = d["area"]
            cx, cy = d["center"]

            if not self._valid_faceyolo((x1, y1, x2, y2), conf, frame):
                continue

            candidates.append(
                (i, (cx, cy), (x1, y1, x2, y2), area, name, conf)
            )

        if candidates:
            best_idx, best_center, best_box, best_area, name, conf = max(
                candidates,
                key=lambda c: c[3]
            )

            x1, y1, x2, y2 = map(int, best_box)
            cx = int((x1 + x2) / 2)
            cy = int((y1 + y2) / 2)

            w = x2 - x1
            h = y2 - y1

            kx, ky = self.kalmanyolo.correct(cx, cy)
            self.last_seen_kallman = time.time()

            return (kx, ky), (x1, y1, x2, y2), w * h, frame, candidates

        return self._predict_yolo(frame)

    # -----------------------
    # MediaPipe Face
    # -----------------------
    def modelomediapipe(self, frame):
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        results = self.face.process(rgb)

        candidates = []

        if results.detections:
            for i, det in enumerate(results.detections):
                f = self._valid_face(det, frame)

                if not f:
                    continue

                bbox = det.location_data.relative_bounding_box
                score = float(det.score[0])
                h, w, _ = frame.shape

                x1 = int(bbox.xmin * w)
                y1 = int(bbox.ymin * h)
                x2 = int((bbox.xmin + bbox.width) * w)
                y2 = int((bbox.ymin + bbox.height) * h)

                area = (x2 - x1) * (y2 - y1)
                cx = int((x1 + x2) / 2)
                cy = int((y1 + y2) / 2)

                candidates.append(
                    (i, (cx, cy), (x1, y1, x2, y2), area, "Face", score)
                )

        if candidates:
            best_idx, best_center, best_box, best_area, name, score = max(
                candidates,
                key=lambda c: c[3]
            )

            x1, y1, x2, y2 = map(int, best_box)
            cx = int((x1 + x2) / 2)
            cy = int((y1 + y2) / 2)

            w = x2 - x1
            h = y2 - y1

            kx, ky = self.kalmanmedia.correct(cx, cy)
            self.last_seen_kallman = time.time()

            return (kx, ky), (x1, y1, x2, y2), w * h, frame, candidates

        return self._predict_mediapipe(frame)

    # -----------------------
    # MediaPipe Pessoas/Objetos
    # -----------------------
    def modelomp_people(self, frame):
        candidates = []

        dets = self.mp_people.detect(frame)

        for i, d in enumerate(dets):
            x, y, w, h = map(int, d["xywh"])
            conf = float(d["score"])
            name = d["name"]

            f = self._valid_facemp_peolple((x, y, w, h), conf, name, frame)
            if not f:
                continue

            area = w * h
            cx = int(x + w / 2)
            cy = int(y + h / 2)

            candidates.append(
                (i, (cx, cy), (x, y, x + w, y + h), area, name, conf)
            )

        if candidates:
            best_idx, best_center, best_box, best_area, name, conf = max(
                candidates,
                key=lambda c: c[3]
            )

            x1, y1, x2, y2 = map(int, best_box)
            cx = int((x1 + x2) / 2)
            cy = int((y1 + y2) / 2)

            w = x2 - x1
            h = y2 - y1

            kx, ky = self.kalmanyolo.correct(cx, cy)
            self.last_seen_kallman = time.time()

            return (kx, ky), (x1, y1, x2, y2), w * h, frame, candidates

        return self._predict_yolo(frame)

    # -----------------------
    # Detector principal
    # -----------------------
    def detect(self, frame):
        """
        modeldetect:
        0 = MediaPipe Face
        1 = MediaPipe Pessoas/Objetos
        2 = Hailo YOLO

        Se Hailo falhar, cai para MediaPipe Pessoas/Objetos.
        """

        if self.modeldetect == 2:
            # Ausência de objeto não é falha: não executa MediaPipe depois do
            # Hailo em todo frame. O fallback ocorre apenas se o Hailo não
            # estiver disponível na inicialização.
            if self.hailo_enabled and self.hailo_worker is not None:
                return self.modeloyolo(frame)
            return self.modelomp_people(frame)

        elif self.modeldetect == 1:
            center, xyxy, area, framenew, candidate = self.modelomp_people(frame)
            if center:
                return center, xyxy, area, framenew, candidate

        elif self.modeldetect == 0:
            center, xyxy, area, framenew, candidate = self.modelomediapipe(frame)
            if center:
                return center, xyxy, area, framenew, candidate

        return None, None, None, frame, None

    # -----------------------
    # Tracking servo
    # -----------------------
    def trackface(self, frame, pan, tilt):
        h, w, _ = frame.shape

        center, bestbox, best_area, frame, candidate = self.detect(frame)

        if center:
            self.last_seen = time.time()
            cx, cy = center

            if abs(cx - w / 2.0) < self.deadband_x:
                cx = w / 2.0

            if abs(cy - h / 2.0) < self.deadband_y:
                cy = h / 2.0

            self.servo_x_pid.SetPoint = w / 2.0
            self.servo_x_pid.update(cx)

            self.servo_y_pid.SetPoint = h / 2.0
            self.servo_y_pid.update(cy)

            tilt -= int(self.servo_y_pid.output)
            pan += int(self.servo_x_pid.output)

            pan = max(self.servo_x_min, min(self.servo_x_max, pan))
            tilt = max(self.servo_y_min, min(self.servo_y_max, tilt))

            return (pan, tilt), bestbox, candidate

        self.servo_x_pid.clear()
        self.servo_y_pid.clear()

        return (pan, tilt), None, None

    # -----------------------
    # Dock AprilTag
    # -----------------------
    def trackdock(self, frame):
        gray = self.adjust_gamma(frame, gamma=1)
        result = self.apriltag_detector.process(gray)

        if not result.get("detected", False):
            self.servo_x_pid.clear()
            self.servo_y_pid.clear()
            return None, None

        bestbox = result["bbox_xyxy"]
        return bestbox, result

    # -----------------------
    # Scan serpentina
    # -----------------------
    def step_scan(self, pan, tilt):
        step_pan = self.cfg.servos.scan.step_size_pan
        step_tilt = self.cfg.servos.scan.step_size_tilt

        tilt += self.scan_tilt_dir * step_tilt

        if tilt > self.servo_y_max:
            tilt = self.servo_y_max
            self.scan_tilt_dir = -1
            pan += self.scan_pan_dir * step_pan

        elif tilt < self.servo_y_min:
            tilt = self.servo_y_min
            self.scan_tilt_dir = 1
            pan += self.scan_pan_dir * step_pan

        if pan > self.servo_x_max:
            pan = self.servo_x_max
            self.scan_pan_dir = -1

        elif pan < self.servo_x_min:
            pan = self.servo_x_min
            self.scan_pan_dir = 1

        return pan, tilt

    # -----------------------
    # Predição Kalman
    # -----------------------
    def _predict_yolo(self, frame):
        if np.sum(self.kalmanyolo.kf.errorCovPost) > 0:
            diagonal = np.diag(self.kalmanyolo.kf.errorCovPost)
            confmod = np.mean(diagonal)
        else:
            confmod = 10000

        pred = self.kalmanyolo.predict_only()

        if pred and \
           (time.time() - self.last_seen_kallman) < self.cfg.yolo.kallman.time_kallman_valid and \
           confmod < self.cfg.yolo.kallman.ValidkallmanPred:

            kx, ky = pred
            cv2.circle(frame, (kx, ky), 6, self.cfg.detect.color.pred, -1)
            return (kx, ky), None, None, frame, None

        return None, None, None, None, None

    def _predict_mediapipe(self, frame):
        if np.sum(self.kalmanmedia.kf.errorCovPost) > 0:
            diagonal = np.diag(self.kalmanmedia.kf.errorCovPost)
            confmod = np.mean(diagonal)
        else:
            confmod = 10000

        pred = self.kalmanmedia.predict_only()

        if pred and \
           (time.time() - self.last_seen_kallman) < self.cfg.mediapipe.kallman.time_kallman_valid and \
           confmod < self.cfg.mediapipe.kallman.ValidkallmanPred:

            kx, ky = pred
            cv2.circle(frame, (kx, ky), 6, self.cfg.detect.color.pred, -1)
            return (kx, ky), None, None, frame, None

        return None, None, None, None, None

    # -----------------------
    # Filtros anti-falso
    # -----------------------
    def _valid_face(self, detection, frame):
        bboxC = detection.location_data.relative_bounding_box
        f_h, f_w, _ = frame.shape

        x = int(bboxC.xmin * f_w)
        y = int(bboxC.ymin * f_h)
        w = int(bboxC.width * f_w)
        h = int(bboxC.height * f_h)

        score = detection.score[0] if detection.score else 0

        if score < self.cfg.mediapipe.confidence_threshold:
            return None

        area = w * h

        if area < f_w * f_h * self.cfg.mediapipe.areamin:
            return None

        ratio = w / float(h + 1e-5)

        if ratio < self.cfg.mediapipe.rationrange[0] or ratio > self.cfg.mediapipe.rationrange[1]:
            return None

        return x, y, w, h, score

    def _valid_faceyolo(self, box, conf, frame):
        f_h, f_w, _ = frame.shape
        x1, y1, x2, y2 = box

        w = x2 - x1
        h = y2 - y1

        if conf < self.cfg.yolo.confidence_threshold:
            return None

        area = w * h

        if area < f_w * f_h * self.cfg.yolo.areamin:
            return None

        ratio = w / float(h + 1e-5)

        if ratio < self.cfg.yolo.rationrange[0] or ratio > self.cfg.yolo.rationrange[1]:
            return None

        return x1, y1, w, h, conf

    def _valid_facemp_peolple(self, bbox, conf, name, frame):
        f_h, f_w, _ = frame.shape
        x, y, w, h = bbox

        if conf < self.cfg.mediapipe.confidence_threshold:
            return None

        area = w * h

        if area < f_w * f_h * self.cfg.mediapipe.areamin:
            return None

        ratio = w / float(h + 1e-5)

        if ratio < self.cfg.mediapipe.rationrange[0] or ratio > self.cfg.mediapipe.rationrange[1]:
            return None

        return x, y, w, h, conf, name

    # -----------------------
    # Imagem
    # -----------------------
    def adjust_gamma(self, image, gamma=0.7):
        inv = 1.0 / gamma
        table = np.array([
            (i / 255.0) ** inv * 255 for i in np.arange(256)
        ]).astype("uint8")

        return cv2.LUT(image, table)

    # -----------------------
    # Hot reload config
    # -----------------------
    def on_calibration_update(self, cfg_new):
        self.cfg = cfg_new

        self.min_speed = self.cfg.pid.min_speed
        self.target_area = self.cfg.pid.target_area
        self.deadband_x, self.deadband_y = self.cfg.pid.deadband_px
        self.modeldetect = self.cfg.detect.modeldetect

        self.servo_x_pid = PID.PID(**self.cfg.pid.servo_x.__dict__)
        self.servo_y_pid = PID.PID(**self.cfg.pid.servo_y.__dict__)

        self.scan_pan_dir = self.cfg.servos.scan.pan_init_direction
        self.scan_tilt_dir = self.cfg.servos.scan.tilt_init_direction

        self.servo_x_min, self.servo_x_max = self.cfg.servos.pan
        self.servo_y_min, self.servo_y_max = self.cfg.servos.tilt

        self.face = self.mp_face.FaceDetection(
            min_detection_confidence=float(self.cfg.mediapipe.confidence_threshold)
        )

    def close(self):
        if self.hailo_worker is not None:
            self.hailo_worker.close()
            self.hailo_worker = None
        if self.hailo_yolo is not None:
            self.hailo_yolo.close()
            self.hailo_yolo = None

#!/usr/bin/python3
# coding: utf-8
import sys
import os

from app_config import calconfig  # <- onde está seu C e load_config()
cfg = calconfig.load_config()

sys.path.append(cfg.paths.turbopi_root)

import cv2
import time
import math
import threading
import numpy as np
import yaml_handle
import mediapipe as mp
import HiwonderSDK.PID as PID
from collections import deque
import face_recognition  # pesado, mas necessário neste fluxo
import cv2, mediapipe as mp
from mediapipe.tasks import python
from mediapipe.tasks.python import vision
from pathlib import Path
from ultralytics import YOLO
from vision.apriltag_detector import AprilTagDockDetector
from typing import Tuple, Optional, Any, Dict

# -----------------------
# Configurações gerais
# -----------------------
MODEL = Path.home() / "FaceDetect" / "models" / "efficientdet_lite0.tflite"
assert MODEL.exists(), f"Modelo não encontrado: {MODEL}"

SAVE_DIR = cfg.paths.known_faces_dir
os.makedirs(SAVE_DIR, exist_ok=True)



def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def wrap_pi(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


   
class KalmanFilter2DMediaPipe:
    def __init__(self):
        # registrar classe
        calconfig. subscribe(self)
        self.kf = cv2.KalmanFilter(4, 2)
        self.kf.measurementMatrix = np.array([[1,0,0,0],[0,1,0,0]], np.float32)
        dt = cfg.mediapipe.kallman.dt  # assume 1 frame = 1 unidade de tempo (ajuste se FPS for baixo)
        self.kf.transitionMatrix = np.array([[1,0,dt,0],
                                             [0,1,0,dt],
                                             [0,0,1,0],
                                             [0,0,0,1]], np.float32)
        self.P = np.eye(4) *cfg.mediapipe.kallman.initial_P_diag  # grande = pouca confiança inicial

        self.kf.processNoiseCov   = np.eye(4, dtype=np.float32) * cfg.mediapipe.kallman.process_noise_q
        self.kf.measurementNoiseCov = np.eye(2, dtype=np.float32) * cfg.mediapipe.kallman.measurement_noise_r
        self.has_init = False

    def correct(self, x, y):
        m = np.array([[np.float32(x)], [np.float32(y)]])
        self.kf.correct(m)
        self.has_init = True
        p = self.kf.predict()
        return int(p[0].item()), int(p[1].item())

    def predict_only(self):
        if not self.has_init:
            return None
        p = self.kf.predict()
        return int(p[0].item()), int(p[1].item())
    
    def on_calibration_update(self, cfg):
        self.P = np.eye(4) *cfg.mediapipe.kallman.initial_P_diag  # grande = pouca confiança inicial
        self.kf.processNoiseCov   = np.eye(4, dtype=np.float32) * cfg.mediapipe.kallman.process_noise_q
        self.kf.measurementNoiseCov = np.eye(2, dtype=np.float32) * cfg.mediapipe.kallman.measurement_noise_r
        self.P = np.eye(4) *cfg.mediapipe.kallman.initial_P_diag  # grande = pouca confiança inicial

class KalmanFilter2DYolo:
    def __init__(self):
        # registrar classe
        calconfig. subscribe(self)
        self.kf = cv2.KalmanFilter(4, 2)
        self.kf.measurementMatrix = np.array([[1,0,0,0],[0,1,0,0]], np.float32)
        dt = cfg.yolo.kallman.dt  # assume 1 frame = 1 unidade de tempo (ajuste se FPS for baixo)
        self.kf.transitionMatrix = np.array([[1,0,dt,0],
                                             [0,1,0,dt],
                                             [0,0,1,0],
                                             [0,0,0,1]], np.float32)
        self.P = np.eye(4) *cfg.yolo.kallman.initial_P_diag  # grande = pouca confiança inicial

        self.kf.processNoiseCov   = np.eye(4, dtype=np.float32) * cfg.yolo.kallman.process_noise_q
        self.kf.measurementNoiseCov = np.eye(2, dtype=np.float32) * cfg.yolo.kallman.measurement_noise_r
        self.has_init = False

    def correct(self, x, y):
        m = np.array([[np.float32(x)], [np.float32(y)]])
        self.kf.correct(m)
        self.has_init = True
        p = self.kf.predict()
        return int(p[0].item()), int(p[1].item())

    def predict_only(self):
        if not self.has_init:
            return None
        p = self.kf.predict()
        return int(p[0].item()), int(p[1].item())
    def on_calibration_update(self, cfg):
        self.P = np.eye(4) *cfg.yolo.kallman.initial_P_diag  # grande = pouca confiança inicial
        self.kf.processNoiseCov   = np.eye(4, dtype=np.float32) * cfg.yolo.kallman.process_noise_q
        self.kf.measurementNoiseCov = np.eye(2, dtype=np.float32) * cfg.yolo.kallman.measurement_noise_r
        self.P = np.eye(4) *cfg.yolo.kallman.initial_P_diag  # grande = pouca confiança inicial
           
class Gesture:
    """Reconhecimento de gestos com MediaPipe Hands."""

    def __init__(self):
        
        self.gesture_num = 0
        self.__isRunning = False
        self.results_lock = False
        self.results_list = []

        self.mp_hands = mp.solutions.hands
        self.hands = self.mp_hands.Hands(
            model_complexity=0,
            min_detection_confidence=0.6,
            min_tracking_confidence=0.6
        )

    def start(self):
        self.__isRunning = True
        self.results_lock = False
        self.results_list.clear()

    def stop(self):
        self.__isRunning = False
        self.results_lock = False
        self.results_list.clear()

    # ---------- utilitários ----------
    @staticmethod
    def vector_2d_angle(v1, v2):
        """Ângulo entre dois vetores 2D, em graus, valor absoluto."""
        ang = math.degrees(math.atan2(v2[1], v2[0]) - math.atan2(v1[1], v1[0]))
        return abs(ang)

    def hand_angle(self, hand_):
        """Calcula lista de ângulos dos 5 dedos: [polegar, indicador, médio, anelar, mindinho]."""
        angle_list = []

        # thumb
        angle_ = self.vector_2d_angle(
            (int(hand_[0][0]) - int(hand_[2][0]),  int(hand_[0][1]) - int(hand_[2][1])),
            (int(hand_[3][0]) - int(hand_[4][0]),  int(hand_[3][1]) - int(hand_[4][1]))
        )
        angle_list.append(angle_)

        # index
        angle_ = self.vector_2d_angle(
            (int(hand_[0][0]) - int(hand_[6][0]),  int(hand_[0][1]) - int(hand_[6][1])),
            (int(hand_[7][0]) - int(hand_[8][0]),  int(hand_[7][1]) - int(hand_[8][1]))
        )
        angle_list.append(angle_)

        # middle
        angle_ = self.vector_2d_angle(
            (int(hand_[0][0]) - int(hand_[10][0]), int(hand_[0][1]) - int(hand_[10][1])),
            (int(hand_[11][0]) - int(hand_[12][0]), int(hand_[11][1]) - int(hand_[12][1]))
        )
        angle_list.append(angle_)

        # ring
        angle_ = self.vector_2d_angle(
            (int(hand_[0][0]) - int(hand_[14][0]), int(hand_[0][1]) - int(hand_[14][1])),
            (int(hand_[15][0]) - int(hand_[16][0]), int(hand_[15][1]) - int(hand_[16][1]))
        )
        angle_list.append(angle_)

        # pink
        angle_ = self.vector_2d_angle(
            (int(hand_[0][0]) - int(hand_[18][0]), int(hand_[0][1]) - int(hand_[18][1])),
            (int(hand_[19][0]) - int(hand_[20][0]), int(hand_[19][1]) - int(hand_[20][1]))
        )
        angle_list.append(angle_)

        return angle_list

    def classify_gesture(self, angle_list):
        """Classifica gesto (1..6) a partir da lista de ângulos."""
        gesture_num = 0
        thr_angle = 65.0
        thr_angle_s = 49.0
        thr_angle_thumb = 53.0

        if 65535.0 not in angle_list:
            if (angle_list[0] > 5) and (angle_list[1] < thr_angle_s) and (angle_list[2] > thr_angle) and \
               (angle_list[3] > thr_angle) and (angle_list[4] > thr_angle):
                gesture_num = 1
            elif (angle_list[0] > thr_angle_thumb) and (angle_list[1] < thr_angle_s) and (angle_list[2] < thr_angle_s) and \
                 (angle_list[3] > thr_angle) and (angle_list[4] > thr_angle):
                gesture_num = 2
            elif (angle_list[0] > thr_angle_thumb) and (angle_list[1] < thr_angle_s) and (angle_list[2] < thr_angle_s) and \
                 (angle_list[3] < thr_angle_s) and (angle_list[4] > thr_angle):
                gesture_num = 3
            elif (angle_list[0] > thr_angle_thumb) and (angle_list[1] < thr_angle_s) and (angle_list[2] < thr_angle_s) and \
                 (angle_list[3] < thr_angle_s) and (angle_list[4] < thr_angle_s):
                gesture_num = 4
            elif (angle_list[0] < thr_angle_s) and (angle_list[1] < thr_angle_s) and (angle_list[2] < thr_angle_s) and \
                 (angle_list[3] < thr_angle_s) and (angle_list[4] < thr_angle_s):
                gesture_num = 5
            elif (angle_list[0] < thr_angle_s) and (angle_list[1] > thr_angle) and (angle_list[2] > thr_angle) and \
                 (angle_list[3] > thr_angle) and (angle_list[4] < thr_angle_s):
                gesture_num = 6

        return gesture_num

    def run(self, img):
        """
        Processa o frame BGR, desenha marcos da mão e atualiza self.gesture_num.
        Retorna o frame anotado.
        """

        if not self.__isRunning:
            return img

        if self.results_lock:
            return img
        out = img.copy()
        h, w = img.shape[:2]
        imgRGB = cv2.cvtColor(out, cv2.COLOR_BGR2RGB)
        results = self.hands.process(imgRGB)
     

        return results

# pip install mediapipe==0.10.*  (ou versão atual)
import cv2, mediapipe as mp
from mediapipe.tasks import python
from mediapipe.tasks.python import vision

class MPDet:
    def __init__(self, model_path, score_thr=0.35):
        base = python.BaseOptions(model_asset_path=model_path)
        allow = None #["person","cat","dog","chair","couch","sofa","bed","dining table","tv","potted plant"]
        opts = vision.ObjectDetectorOptions(
            base_options=base,
            score_threshold=score_thr,
            max_results=25,
            category_allowlist=allow  # filtra só o que te interessa
        )
        self.det = vision.ObjectDetector.create_from_options(opts)

    def detect(self, frame_bgr):
        rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
        mp_img = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
        res = self.det.detect(mp_img)
        out = []
        for d in res.detections:
            cat = d.categories[0].category_name
            score = float(d.categories[0].score)
            bb = d.bounding_box  # origin_x, origin_y, width, height
            out.append({"name":cat, "score":score,
                        "xywh":[bb.origin_x, bb.origin_y, bb.width, bb.height]})
        return out


# -----------------------
# Detector (YOLO/Ultralytics)
# -----------------------
class FaceDetector:
    """
    Empacota o modelo Ultralytics para detecção e, ao detectar "person",
    tenta reconhecer o rosto com face_recognition (usando arquivos em SAVE_DIR).
    """

    def __init__(self):

        # carrega rostos conhecidos
        self.labelsPeople, self.ref_encodings, self.ref_images = self.LoadKnownFaces()


    def detectface(self, frame_bgr, bestbox):
        """
        Tenta reconhecer rostos dentro de uma ROI (BGR).
        Retorna (lista_de_nomes_detectados, frame_de_referencia_ou_None)

        E preenche:
            self.people_positions = [
                {
                    "name": <str>,
                    "cx": <int>,
                    "cy": <int>,
                    "bbox": (left, top, right, bottom)
                },
                ...
            ]
        """
        detected = []
        detected_frame = None
        self.people_positions = []  # zera lista a cada chamada

        # se não há "bestbox", não tenta detectar nada
        if not bestbox:
            return detected, detected_frame

        labelsPeople = getattr(self, "labelsPeople", [])
        ref_encodings = getattr(self, "ref_encodings", [])

        # sem base de rostos conhecidos → nada a fazer
        if not ref_encodings or not labelsPeople:
            return detected, detected_frame

        # 1) converte ROI para RGB
        person_rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)

        # 2) localiza faces
        face_locations = face_recognition.face_locations(person_rgb)
        if not face_locations:
            return detected, detected_frame

        # 3) encodings associados às mesmas posições
        face_encodings = face_recognition.face_encodings(person_rgb, face_locations)

        # 4) para cada face: tenta casar com a base conhecida
        for (top, right, bottom, left), face_encoding in zip(face_locations, face_encodings):
            name = "Unknown"
            best_ref_img = None

            # compara com todos os encodings conhecidos
            # opcional: também pode usar face_distance para escolher o melhor
            matches = face_recognition.compare_faces(ref_encodings, face_encoding)
            face_distances = face_recognition.face_distance(ref_encodings, face_encoding)

            # escolhe o índice do melhor match (menor distância)
            best_idx = None
            if len(face_distances) > 0:
                best_idx = int(np.argmin(face_distances))

            if best_idx is not None and matches[best_idx]:
                name = labelsPeople[best_idx]
                best_ref_img = self.ref_images[best_idx]

            # calcula centro do bounding box
            cx = int((left + right) / 2)
            cy = int((top + bottom) / 2)

            # guarda info dessa pessoa
            self.people_positions.append(
                dict(
                    name=name,
                    cx=cx,
                    cy=cy,
                    bbox=(left, top, right, bottom)
                )
            )

            # adiciona na lista retornada
            detected.append(name)
            # mantém compatibilidade: usa o primeiro frame de referência encontrado
            if detected_frame is None and best_ref_img is not None:
                detected_frame = best_ref_img

        return self.people_positions, detected_frame, 

    def LoadKnownFaces(self):
        """
        Lê encodings das fotos em SAVE_DIR (jpg). Nome do arquivo vira o rótulo.
        """
        diretorio = SAVE_DIR
        labels, ref_encodings, ref_images = [], [], []

        if not os.path.exists(diretorio):
            self.status_cb(f"Diretório '{diretorio}' não encontrado.")
            return labels, ref_encodings, ref_images

        for arquivo in os.listdir(diretorio):
            if not arquivo.lower().endswith(".jpg"):
                continue
            caminho_imagem = os.path.join(diretorio, arquivo)
            ref_image = face_recognition.load_image_file(caminho_imagem)
            encodings = face_recognition.face_encodings(ref_image)
            if encodings:
                ref_encodings.append(encodings[0])
                labels.append(os.path.splitext(arquivo)[0])
                ref_images.append(cv2.imread(caminho_imagem))
         
        return labels, ref_encodings, ref_images


class AutoHeadlight:
    """
    Detector simples de baixa luminosidade usando frame da câmera.

    update(frame) -> bool
        True  = ligar luz
        False = não ligar luz
    """

    def __init__(
        self,
        on_threshold: float = 0.25,
        off_threshold: float = 0.30,
        alpha: float = 0.2,
        percentile: float = 60.0,
        roi_scale: float = 0.5,
        min_v_clip: int = 0,
        max_v_clip: int = 255,
        debug: bool = False,
    ):
        """
        Parâmetros:
            on_threshold : abaixo disso liga a luz
            off_threshold: acima disso desliga a luz
            alpha        : filtro exponencial [0..1], menor = mais suave
            percentile   : percentil do canal V usado como medida de brilho
            roi_scale    : fração central da imagem usada (0.5 = centro 50%)
            min_v_clip   : clip inferior do V
            max_v_clip   : clip superior do V
            debug        : guarda infos em self.dbg
        """
        self.on_threshold = float(on_threshold)
        self.off_threshold = float(off_threshold)
        self.alpha = float(alpha)
        self.percentile = float(percentile)
        self.roi_scale = float(roi_scale)
        self.min_v_clip = int(min_v_clip)
        self.max_v_clip = int(max_v_clip)
        self.debug = bool(debug)

        self._filtered_light = None
        self._is_on = False
        self.dbg = {}

    def reset(self):
        self._filtered_light = None
        self._is_on = False
        self.dbg = {}

    def _get_center_roi(self, frame):
        h, w = frame.shape[:2]

        roi_h = max(1, int(h * self.roi_scale))
        roi_w = max(1, int(w * self.roi_scale))

        y1 = max(0, (h - roi_h) // 2)
        y2 = min(h, y1 + roi_h)
        x1 = max(0, (w - roi_w) // 2)
        x2 = min(w, x1 + roi_w)

        return frame[y1:y2, x1:x2], (x1, y1, x2, y2)

    def _measure_light(self, frame) -> float:
        roi, roi_box = self._get_center_roi(frame)

        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        v = hsv[:, :, 2].astype(np.uint8)

        if self.min_v_clip > 0 or self.max_v_clip < 255:
            v = np.clip(v, self.min_v_clip, self.max_v_clip)

        raw_light = float(np.percentile(v, self.percentile)) / 255.0

        if self._filtered_light is None:
            self._filtered_light = raw_light
        else:
            a = self.alpha
            self._filtered_light = (1.0 - a) * self._filtered_light + a * raw_light

        if self.debug:
            self.dbg = {
                "raw_light": raw_light,
                "filtered_light": self._filtered_light,
                "roi_box": roi_box,
                "percentile": self.percentile,
                "on_threshold": self.on_threshold,
                "off_threshold": self.off_threshold,
                "led_state": self._is_on,
            }

        return self._filtered_light

    def update(self, frame) -> bool:
        """
        Retorna:
            True  -> ligar LED
            False -> não ligar LED
        """
        if frame is None or frame.size == 0:
            return self._is_on

        light = self._measure_light(frame)
        # Histerese: evita ficar ligando/desligando toda hora
        if not self._is_on and light < self.on_threshold:
            self._is_on = True
        elif self._is_on and light > self.off_threshold:
            self._is_on = False

        if self.debug:
            self.dbg["led_state"] = self._is_on

        return self._is_on
