"""Person detectors. Each returns a list of follow_logic.Box.

- ``yolo``: Ultralytics YOLO (pip install ultralytics). Accurate, and gives a
  tracking id per person so the robot keeps following the same one.
- ``hog``: OpenCV's built-in HOG people detector. Nothing extra to install,
  but slower and much less reliable. Good for a first test only.
"""
import cv2
import numpy as np

from .follow_logic import Box


class YoloDetector:
    def __init__(self, model='yolov8n.pt', imgsz=416, conf=0.4, device='cpu'):
        try:
            from ultralytics import YOLO
        except ImportError as e:
            raise RuntimeError(
                'ultralytics is not installed. Run: '
                'pip3 install ultralytics   (add --break-system-packages on '
                'Ubuntu 24.04), or start with detector:=hog') from e
        try:
            import lap  # noqa: F401  (needed by the ByteTrack tracker)
        except ImportError as e:
            raise RuntimeError(
                "Python package 'lap' is missing (YOLO tracking needs it). Run: "
                'pip3 install lap   (add --break-system-packages on Ubuntu 24.04)') from e
        self.model = YOLO(model)  # downloads the model the first time (needs internet)
        self.imgsz = imgsz
        self.conf = conf
        self.device = device
        # Warm up once at start so download / setup errors show up right away.
        import numpy as np
        self.model.predict(np.zeros((imgsz, imgsz, 3), np.uint8), imgsz=imgsz,
                           device=device, verbose=False)

    def detect(self, frame):
        res = self.model.track(
            frame, persist=True, classes=[0], imgsz=self.imgsz,
            conf=self.conf, device=self.device, verbose=False,
            tracker='bytetrack.yaml')[0]
        boxes = []
        if res.boxes is None:
            return boxes
        ids = res.boxes.id
        for i, (xyxy, score) in enumerate(zip(res.boxes.xyxy.tolist(),
                                              res.boxes.conf.tolist())):
            tid = int(ids[i]) if ids is not None else -1
            boxes.append(Box(*xyxy, score=score, track_id=tid))
        return boxes


class HogDetector:
    def __init__(self, conf=0.4, width=480):
        if not hasattr(cv2, 'HOGDescriptor'):
            raise RuntimeError(
                f'This OpenCV ({cv2.__version__}) has no HOG detector. '
                'Use detector:=yolo, or install OpenCV 4 (sudo apt install python3-opencv)')
        self.hog = cv2.HOGDescriptor()
        self.hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
        self.conf = conf
        self.width = width  # resize to this width first, HOG is slow

    def detect(self, frame):
        h, w = frame.shape[:2]
        s = min(1.0, self.width / float(w))
        small = cv2.resize(frame, None, fx=s, fy=s) if s < 1.0 else frame
        rects, weights = self.hog.detectMultiScale(
            small, winStride=(8, 8), padding=(8, 8), scale=1.05)
        boxes = []
        for (x, y, bw, bh), score in zip(rects, np.ravel(weights).tolist()):
            if score < self.conf:
                continue
            boxes.append(Box(x / s, y / s, (x + bw) / s, (y + bh) / s,
                             score=score))
        return boxes


def make_detector(name, **kw):
    if name == 'yolo':
        return YoloDetector(model=kw.get('model', 'yolov8n.pt'),
                            imgsz=kw.get('imgsz', 416),
                            conf=kw.get('conf', 0.4),
                            device=kw.get('device', 'cpu'))
    if name == 'hog':
        return HogDetector(conf=kw.get('conf', 0.4))
    raise ValueError(f"Unknown detector '{name}', use 'yolo' or 'hog'")
