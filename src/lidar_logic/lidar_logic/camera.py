from ultralytics import YOLO
import cv2
import numpy as np

MODEL_PATH = "/home/group4/Downloads/best (1).pt"
TARGET_NAME = "sidewalk"   # <-- change if your class name differs
CONF = 0.25

model = YOLO(MODEL_PATH)

# Find class id
names = model.names  # {id: "name"}
target_id = None
for k, v in names.items():
    if v.lower() == TARGET_NAME.lower():
        target_id = int(k)
        break
if target_id is None:
    raise SystemExit(f"Class '{TARGET_NAME}' not found. model.names={names}")

cap = cv2.VideoCapture(0)
if not cap.isOpened():
    raise SystemExit("Could not open webcam")

kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))

while True:
    ok, frame = cap.read()
    if not ok:
        break

    r = model.predict(source=frame, conf=CONF, device=0, verbose=False)[0]
    annotated = r.plot()  # segmentation overlay from Ultralytics

    h, w = frame.shape[:2]
    sidewalk = np.zeros((h, w), dtype=np.uint8)

    if r.masks is not None and len(r.masks.data) > 0:
        cls = r.boxes.cls.detach().cpu().numpy().astype(int)
        confs = r.boxes.conf.detach().cpu().numpy()
        masks = r.masks.data.detach().cpu().numpy()  # (N, mh, mw) float [0..1]

        for i in range(masks.shape[0]):
            if cls[i] == target_id and confs[i] >= CONF:
                m = (masks[i] > 0.5).astype(np.uint8) * 255
                m = cv2.resize(m, (w, h), interpolation=cv2.INTER_NEAREST)
                sidewalk = cv2.bitwise_or(sidewalk, m)

    # clean up mask a bit
    sidewalk = cv2.morphologyEx(sidewalk, cv2.MORPH_CLOSE, kernel)

    # build a centerline path using distance transform (max clearance)
    if cv2.countNonZero(sidewalk) > 0:
        dist = cv2.distanceTransform(sidewalk, cv2.DIST_L2, 5)

        pts = []
        y_start = h - 1
        y_end = int(h * 0.35)   # only draw in lower ~65% of image
        step = 10

        for y in range(y_start, y_end, -step):
            row = dist[y, :]
            x = int(np.argmax(row))
            if row[x] > 2.0:  # ignore rows with no real sidewalk
                pts.append((x, y))

        if len(pts) >= 2:
            pts = np.array(pts, dtype=np.int32)
            cv2.polylines(annotated, [pts], isClosed=False, color=(0, 255, 255), thickness=3)

            # optional: draw "target" point at the top of the path
            cv2.circle(annotated, tuple(pts[-1]), 6, (0, 255, 255), -1)

    cv2.imshow("Sidewalk + Path (q to quit)", annotated)
    if cv2.waitKey(1) & 0xFF == ord("q"):
        break

cap.release()
cv2.destroyAllWindows()
