"""USB camera reader. A background thread always keeps only the newest frame,
so a 10 Hz control loop never works on old, buffered images."""
import platform
import threading
import time

import cv2

BACKENDS = {"any": cv2.CAP_ANY, "dshow": cv2.CAP_DSHOW, "msmf": cv2.CAP_MSMF, "v4l2": cv2.CAP_V4L2}


def is_stream(index):
    """camera.index may be a stream address, e.g. a phone app: http://192.168.0.12:8080/video"""
    return isinstance(index, str) and not index.strip().isdigit()


def open_capture(index, backend="auto"):
    if is_stream(index):
        return cv2.VideoCapture(index.strip())          # network stream (FFmpeg)
    if isinstance(index, str):
        index = int(index)
    if backend == "auto":
        backend = "dshow" if platform.system() == "Windows" else "any"
    cap = cv2.VideoCapture(index, BACKENDS.get(backend, cv2.CAP_ANY))
    return cap


def list_cameras(max_index=5):
    found = []
    for i in range(max_index):
        cap = open_capture(i)
        if cap is not None and cap.isOpened():
            ok, frame = cap.read()
            if ok:
                found.append((i, frame.shape[1], frame.shape[0]))
        if cap is not None:
            cap.release()
    return found


def auto_open(cc, max_index=4, rounds=4):
    """Windows may number the cameras differently from one probe to the next: use the one that delivers the
    wanted width (the overhead camera gives 2560, the laptop webcam only 1280). Probes are repeated."""
    for _ in range(rounds):
        for i in range(max_index):
            cap = open_capture(i, cc.backend)
            if cap is None:
                continue
            if cap.isOpened():
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, cc.width)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cc.height)
                ok = False
                for _ in range(5):
                    ok, frame = cap.read()
                if ok and frame.shape[1] == cc.width:
                    print(f"[camera] auto: index {i} delivers {cc.width}x{cc.height}")
                    return i, cap            # keep it open: opening again may hand out another camera
            cap.release()
            time.sleep(0.4)
    raise RuntimeError(f"No camera delivers {cc.width}x{cc.height}. Plug in the overhead camera, close Teams/Camera "
                       f"apps, or set camera.index and a lower width/height in config.yaml.")


class Camera:
    def __init__(self, cc):
        if str(cc.index) == "auto":
            index, self.cap = auto_open(cc)
        else:
            index, self.cap = cc.index, open_capture(cc.index, cc.backend)
        self.index = index
        stream = is_stream(index)
        if not self.cap.isOpened() and not stream and cc.backend == "auto" and platform.system() == "Windows":
            for other in ("msmf", "any"):  # camera busy or refused by DirectShow: try the other drivers
                self.cap.release()
                self.cap = open_capture(index, other)
                if self.cap.isOpened():
                    print(f"[camera] DirectShow failed, using {other}")
                    break
        if not self.cap.isOpened():
            if stream:
                raise RuntimeError(f"Cannot open the camera stream {index}. Is the phone app running, and are the "
                                   f"phone and laptop on the same Wi-Fi? Open the address in a browser to check.")
            raise RuntimeError(f"Cannot open camera index {index}. Run 'python run.py --check' to list cameras "
                               f"and set camera.index in config.yaml.")
        if stream:  # the phone app sets resolution, focus and exposure itself
            self._start(cc)
            return
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))  # needed for 1080p at 30 fps on most webcams
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, cc.width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cc.height)
        self.cap.set(cv2.CAP_PROP_FPS, cc.fps)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not cc.autofocus:
            self.cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)
            self.cap.set(cv2.CAP_PROP_FOCUS, cc.focus)
        if not cc.auto_exposure:
            # DirectShow/MSMF use 0.25 = manual, V4L2 uses 1 = manual
            manual = 1 if (cc.backend == "v4l2" or (cc.backend == "auto" and platform.system() == "Linux")) else 0.25
            self.cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, manual)
            self.cap.set(cv2.CAP_PROP_EXPOSURE, cc.exposure)
        self._start(cc)

    def _start(self, cc):
        self.frame = None
        self.stamp = 0.0
        self.count = 0
        self._lock = threading.Lock()
        self._run = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()
        t0 = time.monotonic()
        while self.frame is None and time.monotonic() - t0 < 5:
            time.sleep(0.05)
        if self.frame is None:
            raise RuntimeError("Camera opened but delivers no frames.")
        h, w = self.frame.shape[:2]
        print(f"[camera] index {self.index}: {w}x{h}")

    def _loop(self):
        while self._run:
            ok, frame = self.cap.read()
            if ok:
                with self._lock:
                    self.frame, self.stamp = frame, time.monotonic()
                    self.count += 1
            else:
                time.sleep(0.01)

    def read(self):
        with self._lock:
            return (None if self.frame is None else self.frame.copy()), self.stamp

    def close(self):
        self._run = False
        self._thread.join(timeout=1)
        self.cap.release()
