#!/usr/bin/env python3
import math
import threading
import cv2
from ultralytics import YOLO

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix

MODEL = "/home/group4/Downloads/best (1).pt"
CAM_INDEX = 0

# Set your waypoint here:
WAYPOINT_LAT = 33.5779
WAYPOINT_LON = -101.8552

# Camera horizontal FOV (adjust if needed)
HFOV_DEG = 78.0

latest = {"lat": None, "lon": None, "prev_lat": None, "prev_lon": None}

def wrap_deg(d):
    return (d + 180.0) % 360.0 - 180.0

def bearing_deg(lat1, lon1, lat2, lon2):
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    dlon = math.radians(lon2 - lon1)
    y = math.sin(dlon) * math.cos(phi2)
    x = math.cos(phi1) * math.sin(phi2) - math.sin(phi1) * math.cos(phi2) * math.cos(dlon)
    return (math.degrees(math.atan2(y, x)) + 360.0) % 360.0

def haversine_m(lat1, lon1, lat2, lon2):
    R = 6371000.0
    dphi = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dphi/2)**2 + math.cos(math.radians(lat1))*math.cos(math.radians(lat2))*math.sin(dl/2)**2
    return 2 * R * math.asin(math.sqrt(a))

class GpsSub(Node):
    def __init__(self):
        super().__init__("gps_sub")
        self.create_subscription(NavSatFix, "/gps_topic", self.cb, 10)

    def cb(self, msg: NavSatFix):
        if math.isnan(msg.latitude) or math.isnan(msg.longitude):
            return
        # shift prev
        if latest["lat"] is not None and latest["lon"] is not None:
            latest["prev_lat"] = latest["lat"]
            latest["prev_lon"] = latest["lon"]
        latest["lat"] = float(msg.latitude)
        latest["lon"] = float(msg.longitude)

def spin_ros():
    rclpy.init()
    node = GpsSub()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

def main():
    threading.Thread(target=spin_ros, daemon=True).start()

    model = YOLO(MODEL)
    cap = cv2.VideoCapture(CAM_INDEX)
    if not cap.isOpened():
        raise SystemExit("Camera open failed. Try CAM_INDEX=1 or check /dev/video*")

    while True:
        ok, frame = cap.read()
        if not ok:
            break

        r = model.predict(source=frame, conf=0.25, device=0, verbose=False)[0]
        out = r.plot()

        lat, lon = latest["lat"], latest["lon"]
        plat, plon = latest["prev_lat"], latest["prev_lon"]

        if lat is not None and lon is not None:
            # estimate heading from motion (needs you to be moving a bit)
            heading = None
            if plat is not None and plon is not None:
                if haversine_m(plat, plon, lat, lon) > 1.0:  # moved >1m
                    heading = bearing_deg(plat, plon, lat, lon)

            # bearing + distance to waypoint
            b = bearing_deg(lat, lon, WAYPOINT_LAT, WAYPOINT_LON)
            dist = haversine_m(lat, lon, WAYPOINT_LAT, WAYPOINT_LON)

            h, w = out.shape[:2]
            y = int(h * 0.65)

            if heading is not None:
                delta = wrap_deg(b - heading)  # +right, -left
                x = int((0.5 + (delta / HFOV_DEG)) * w)

                if abs(delta) <= HFOV_DEG / 2:
                    x = max(0, min(w - 1, x))
                    cv2.circle(out, (x, y), 10, (0, 255, 255), -1)
                else:
                    edge_x = 0 if delta < 0 else (w - 1)
                    cv2.circle(out, (edge_x, y), 10, (0, 255, 255), -1)

                cv2.putText(out, f"hdg={heading:.1f}  brg={b:.1f}  d={dist:.1f}m",
                            (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255,255,255), 2)
            else:
                cv2.putText(out, f"Move to get heading. brg={b:.1f} d={dist:.1f}m",
                            (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255,255,255), 2)

            cv2.putText(out, f"{lat:.6f}, {lon:.6f}", (10, 60),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255,255,255), 2)

        cv2.imshow("YOLO + Waypoint Dot (q)", out)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

    cap.release()
    cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
