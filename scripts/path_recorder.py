#!/usr/bin/env python3
"""M1 路径记录器 — 服务端记录 GPS 轨迹，WebUI 关闭也不丢失"""
import json, os, time, threading
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String

SAVE_DIR = "/home/nvidia/m1_outdoor_nav/paths"
SAVE_FILE = os.path.join(SAVE_DIR, "gps_path.json")
SAVE_INTERVAL = 2.0   # 每 2 秒存盘一次
SV_THRESHOLD = 15     # 卫星数阈值: >=15=good, >0=degraded, =0=lost


class PathRecorder(Node):
    def __init__(self):
        super().__init__("path_recorder")
        os.makedirs(SAVE_DIR, exist_ok=True)
        
        self._lock = threading.Lock()
        self._points = []          # [{lng,lat,time,quality},...]
        self._last_pos = None      # (lng, lat)
        self._last_heading = None
        self._svs_num = 0
        self._last_save = 0
        self._dirty = False
        
        # Load existing from disk
        self._load()
        
        # Subscribers
        self._fix_sub = self.create_subscription(
            NavSatFix, "/gps/fix", self._on_fix, 10
        )
        self._rtk_sub = self.create_subscription(
            String, "/gps/rtk_info", self._on_rtk_info, 10
        )
        
        # Periodic save
        self._timer = self.create_timer(SAVE_INTERVAL, self._save_timer)
        
        self.get_logger().info(f"PathRecorder 就绪 | 已加载 {len(self._points)} 点 | 阈值 {SV_THRESHOLD} 星")

    def _on_rtk_info(self, msg):
        try:
            d = json.loads(msg.data)
            self._svs_num = d.get("svs_num", 0) or 0
            self._last_heading = d.get("heading_deg", None)
        except Exception:
            pass

    def _on_fix(self, msg):
        if not msg.latitude or not msg.longitude:
            return
        lng, lat = msg.longitude, msg.latitude
        if abs(lng) < 0.01 and abs(lat) < 0.01:
            return  # 无效坐标

        self._last_pos = (lng, lat)

        # 信号评定（与 WebUI 一致）
        svs = self._svs_num
        if svs == 0:
            quality = "lost"
        elif svs < SV_THRESHOLD:
            quality = "degraded"
        else:
            quality = "good"

        if quality != "good":
            return  # 仅 good（≥15 星）记录轨迹，degraded 和 lost 都跳过

        # 去重：与上一个点距离 < 0.5m 跳过
        if self._points:
            last = self._points[-1]
            d = self._haversine(last["lng"], last["lat"], lng, lat)
            if d < 0.5:
                return

        pt = {
            "lng": round(lng, 7),
            "lat": round(lat, 7),
            "time": int(time.time() * 1000),
            "quality": quality,
        }
        
        with self._lock:
            self._points.append(pt)
            self._dirty = True

    def _save_timer(self):
        now = time.time()
        if not self._dirty:
            return
        if now - self._last_save < SAVE_INTERVAL:
            return
        self._save()

    def _save(self):
        with self._lock:
            data = json.dumps(self._points, ensure_ascii=False)
        try:
            tmp = SAVE_FILE + ".tmp"
            with open(tmp, "w") as f:
                f.write(data)
            os.replace(tmp, SAVE_FILE)
            self._last_save = time.time()
            self._dirty = False
        except Exception as e:
            self.get_logger().error(f"存盘失败: {e}")

    def _load(self):
        try:
            if os.path.exists(SAVE_FILE):
                with open(SAVE_FILE) as f:
                    self._points = json.load(f)
        except Exception:
            self._points = []

    @staticmethod
    def _haversine(lng1, lat1, lng2, lat2):
        """Haversine distance in meters"""
        from math import radians, cos, sin, asin, sqrt
        r = 6371000
        dlat = radians(lat2 - lat1)
        dlng = radians(lng2 - lng1)
        a = sin(dlat / 2) ** 2 + cos(radians(lat1)) * cos(radians(lat2)) * sin(dlng / 2) ** 2
        return 2 * r * asin(sqrt(a))


def main():
    rclpy.init()
    node = PathRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._save()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
