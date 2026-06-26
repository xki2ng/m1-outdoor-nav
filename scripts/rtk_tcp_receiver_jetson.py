#!/usr/bin/env python3.10
"""Jetson: receive full RTK JSON over TCP, publish NavSatFix + detail topic."""
import json, math, socket, threading, time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float32, String


# ── WGS-84 → GCJ-02 (高德/国测局坐标系) ──
def _transform_lat(x, y):
    ret = -100.0 + 2.0 * x + 3.0 * y + 0.2 * y * y + 0.1 * x * y + 0.2 * math.sqrt(abs(x))
    ret += (20.0 * math.sin(6.0 * x * math.pi) + 20.0 * math.sin(2.0 * x * math.pi)) * 2.0 / 3.0
    ret += (20.0 * math.sin(y * math.pi) + 40.0 * math.sin(y / 3.0 * math.pi)) * 2.0 / 3.0
    ret += (160.0 * math.sin(y / 12.0 * math.pi) + 320.0 * math.sin(y * math.pi / 30.0)) * 2.0 / 3.0
    return ret

def _transform_lng(x, y):
    ret = 300.0 + x + 2.0 * y + 0.1 * x * x + 0.1 * x * y + 0.1 * math.sqrt(abs(x))
    ret += (20.0 * math.sin(6.0 * x * math.pi) + 20.0 * math.sin(2.0 * x * math.pi)) * 2.0 / 3.0
    ret += (20.0 * math.sin(x * math.pi) + 40.0 * math.sin(x / 3.0 * math.pi)) * 2.0 / 3.0
    ret += (150.0 * math.sin(x / 12.0 * math.pi) + 300.0 * math.sin(x / 30.0 * math.pi)) * 2.0 / 3.0
    return ret

def wgs84_to_gcj02(lng, lat):
    a = 6378245.0
    ee = 0.00669342162296594323
    d_lat = _transform_lat(lng - 105.0, lat - 35.0)
    d_lng = _transform_lng(lng - 105.0, lat - 35.0)
    rad_lat = lat / 180.0 * math.pi
    magic = math.sin(rad_lat)
    magic = 1.0 - ee * magic * magic
    sqrt_magic = math.sqrt(magic)
    d_lat = (d_lat * 180.0) / ((a * (1.0 - ee)) / (magic * sqrt_magic) * math.pi)
    d_lng = (d_lng * 180.0) / (a / sqrt_magic * math.cos(rad_lat) * math.pi)
    return lng + d_lng, lat + d_lat


# ── 定位类型名称 ──
POS_TYPE_NAMES = {
    0: "无解", 1: "单点定位", 2: "伪距差分",
    4: "RTK固定", 5: "RTK浮点", 7: "固定坐标",
    16: "单点(WL)", 17: "伪距差分(WL)",
    32: "L1浮点", 33: "电离层自由", 34: "窄巷固定", 35: "窄巷浮点",
    50: "六分INS",
}


class RtkTcpReceiver(Node):
    def __init__(self):
        super().__init__("rtk_tcp_receiver")
        # Publishers created in main thread — safe to use from timer callbacks
        self.gps_pub = self.create_publisher(NavSatFix, "/gps/fix", 10)
        self.hdg_pub = self.create_publisher(Float32, "/gps/heading", 10)
        self.info_pub = self.create_publisher(String, "/gps/rtk_info", 10)

        # Thread-safe data passing: TCP thread → main thread timer
        self._lock = threading.Lock()
        self._latest = None
        self.running = True

        # Timer fires in main thread — publishes latest TCP data
        self._timer = self.create_timer(0.5, self._publish_callback)

        # TCP server
        self.server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server.bind(("0.0.0.0", 9999))
        self.server.listen(1)
        self.server.settimeout(1.0)
        self.get_logger().info("🟢 RTK TCP 接收器监听 :9999")

    def run_tcp_loop(self):
        """Runs in background thread — receives TCP data from NX bridge."""
        buf = b""
        while self.running and rclpy.ok():
            try:
                conn, addr = self.server.accept()
                self.get_logger().info(f"✅ RTK 桥接已连接: {addr}")
                buf = b""
                conn.settimeout(1.0)
                while self.running and rclpy.ok():
                    try:
                        data = conn.recv(4096)
                        if not data:
                            raise ConnectionResetError()
                        buf += data
                        while b"\n" in buf:
                            line, buf = buf.split(b"\n", 1)
                            self._store(line)
                    except socket.timeout:
                        continue
            except socket.timeout:
                continue
            except (ConnectionResetError, BrokenPipeError, OSError):
                self.get_logger().warn("RTK 桥接断连，等待重连…")

    def _store(self, raw: bytes):
        """Parse raw JSON and store in thread-safe buffer."""
        try:
            d = json.loads(raw)
        except json.JSONDecodeError:
            return
        with self._lock:
            self._latest = d

    def _publish_callback(self):
        """Timer callback — runs in main/executor thread, safe to publish."""
        with self._lock:
            d = self._latest
        if d is None:
            return

        # WGS-84 → GCJ-02 坐标转换（高德地图需要）
        gcj_lng, gcj_lat = wgs84_to_gcj02(d["lon"], d["lat"])

        # ── NavSatFix (for rosbridge / WebUI map) ──
        fix = NavSatFix()
        fix.header.stamp = self.get_clock().now().to_msg()
        fix.header.frame_id = "gps"
        fix.latitude = gcj_lat
        fix.longitude = gcj_lng
        fix.altitude = d.get("alt", 0.0)
        fix.status.status = 0 if d.get("pos_type", 0) < 34 else 1
        fix.status.service = 1
        age = d.get("sol_age_s", d.get("sol_age", 5.0))
        var = max(0.01, age * age)
        fix.position_covariance = [var, 0.0, 0.0, 0.0, var, 0.0, 0.0, 0.0, var]
        fix.position_covariance_type = 2
        self.gps_pub.publish(fix)

        # ── Heading ──
        hdg = Float32()
        hdg.data = float(d.get("heading_deg", d.get("heading", 0.0)))
        self.hdg_pub.publish(hdg)

        # ── RTK 详细数据 (JSON string for WebUI) ──
        pos_type = d.get("pos_type", 0)
        info = {
            "lat": round(gcj_lat, 8), "lon": round(gcj_lng, 8),
            "alt": round(d.get("alt", 0), 2),
            "wgs_lat": round(d["lat"], 8), "wgs_lon": round(d["lon"], 8),
            "pos_type": pos_type,
            "pos_type_name": POS_TYPE_NAMES.get(pos_type, f"未知({pos_type})"),
            "p_sol_status": d.get("p_sol_status", 0),
            "diff_age_s": round(d.get("diff_age_s", 0), 1),
            "sol_age_s": round(d.get("sol_age_s", d.get("sol_age", 0)), 1),
            "svs_num": d.get("svs_num", 0), "soln_svs_num": d.get("soln_svs_num", 0),
            "lat_std": round(d.get("lat_std", 0), 3),
            "lon_std": round(d.get("lon_std", 0), 3),
            "hgt_std": round(d.get("hgt_std", 0), 3),
            "hor_spd": round(d.get("hor_spd", 0), 3),
            "trk_gnd": round(d.get("trk_gnd", 0), 1),
            "ver_spd": round(d.get("ver_spd", 0), 3),
            "heading_deg": round(d.get("heading_deg", 0), 1),
            "pitch_deg": round(d.get("pitch_deg", 0), 1),
            "base_line": round(d.get("base_line", 0), 2),
            "undulation": round(d.get("undulation", 0), 3),
        }
        self.info_pub.publish(String(data=json.dumps(info)))


def main():
    rclpy.init()
    node = RtkTcpReceiver()
    thread = threading.Thread(target=node.run_tcp_loop, daemon=True)
    thread.start()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.running = False
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
