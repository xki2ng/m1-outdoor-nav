#!/usr/bin/env python3.10
"""
GPSD → ROS2 bridge for M1 robot RTK
SSH-tunnels to robot's GPSD (localhost:2947) and publishes NavSatFix to /gps/fix
"""
import subprocess, socket, json, time, sys, os, signal, threading

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix

ROBOT_HOST = "192.168.168.168"
ROBOT_USER = "robot"
GPSD_PORT = 2947
LOCAL_TUNNEL_PORT = 2948


class GpsdBridge(Node):
    def __init__(self):
        super().__init__("gpsd_bridge")
        self.pub = self.create_publisher(NavSatFix, "/gps/fix", 10)
        self.tunnel_proc = None
        self.sock = None
        self.running = True

    def start_tunnel(self):
        """Start SSH port forward: localhost:2948 → robot:2947"""
        cmd = [
            "ssh", "-o", "StrictHostKeyChecking=no",
            "-o", "ConnectTimeout=5",
            "-o", "ServerAliveInterval=10",
            "-o", "ExitOnForwardFailure=yes",
            "-N", "-L", f"{LOCAL_TUNNEL_PORT}:127.0.0.1:{GPSD_PORT}",
            f"{ROBOT_USER}@{ROBOT_HOST}",
        ]
        self.tunnel_proc = subprocess.Popen(
            cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
        )
        # Wait for tunnel to establish
        time.sleep(1.5)
        if self.tunnel_proc.poll() is not None:
            self.get_logger().error("SSH tunnel failed to start")
            return False
        self.get_logger().info("SSH tunnel established")
        return True

    def connect_gpsd(self):
        """Connect to GPSD via tunnel and start JSON watch"""
        try:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.sock.settimeout(5)
            self.sock.connect(("127.0.0.1", LOCAL_TUNNEL_PORT))
            self.sock.sendall(b'?WATCH={"enable":true,"json":true}\n')
            self.get_logger().info("Connected to GPSD")
            return True
        except Exception as e:
            self.get_logger().error(f"GPSD connect failed: {e}")
            return False

    def run(self):
        # Outer loop: restart everything on catastrophic (tunnel) failure
        while self.running and rclpy.ok():
            if not self.start_tunnel():
                self.get_logger().error("SSH tunnel failed, retrying in 5s...")
                time.sleep(5)
                continue

            buf = b""
            consecutive_errors = 0

            while self.running and rclpy.ok():
                # (Re)connect GPSD socket through tunnel
                if self.sock is None:
                    if not self.connect_gpsd():
                        self.get_logger().warn("GPSD connect failed, retrying in 3s...")
                        time.sleep(3)
                        continue
                    self.sock.settimeout(3)

                try:
                    chunk = self.sock.recv(4096)
                    if not chunk:
                        self.get_logger().warn("GPSD closed, reconnecting socket...")
                        self.sock.close()
                        self.sock = None
                        time.sleep(1)
                        continue
                    buf += chunk
                    consecutive_errors = 0
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        self._process_line(line.decode(errors="ignore"))
                except socket.timeout:
                    continue
                except Exception as e:
                    consecutive_errors += 1
                    self.get_logger().warn(f"Read error ({consecutive_errors}/5): {e}")
                    self.sock.close()
                    self.sock = None
                    if consecutive_errors >= 5:
                        # Tunnel may have died — restart it
                        self.stop_tunnel()
                        time.sleep(3)
                        break
                    time.sleep(2)

            # Clean up for outer loop restart
            if self.sock:
                try: self.sock.close()
                except: pass
                self.sock = None
            self.stop_tunnel()

    def _process_line(self, line):
        try:
            obj = json.loads(line)
        except json.JSONDecodeError:
            return
        if obj.get("class") != "TPV":
            return

        lat = obj.get("lat")
        lon = obj.get("lon")
        if lat is None or lon is None or (lat == 0 and lon == 0):
            return

        mode = obj.get("mode", 0)
        if mode < 2:  # No fix or 2D only → skip
            return

        msg = NavSatFix()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "gps"
        msg.latitude = lat
        msg.longitude = lon
        msg.altitude = obj.get("altMSL", obj.get("alt", 0.0)) or 0.0

        # Covariance type based on mode
        if mode == 3:
            msg.status.status = 0  # FIX
            msg.position_covariance_type = 2  # APPROXIMATED
            eph = obj.get("eph", 5.0)
            msg.position_covariance = [
                eph * eph, 0.0, 0.0,
                0.0, eph * eph, 0.0,
                0.0, 0.0, (obj.get("epv", eph) or eph) * (obj.get("epv", eph) or eph),
            ]
        elif mode == 4:
            msg.status.status = 2  # RTK FIX
            msg.position_covariance_type = 2
            eph = obj.get("eph", 0.02)
            msg.position_covariance = [
                eph * eph, 0.0, 0.0,
                0.0, eph * eph, 0.0,
                0.0, 0.0, (obj.get("epv", eph) or eph) * (obj.get("epv", eph) or eph),
            ]
        else:
            msg.status.status = -1
            msg.position_covariance_type = 0

        msg.status.service = 1  # GPS

        # Covariance diagonal
        self.pub.publish(msg)

        # Log on first fix or every 30s
        if not hasattr(self, "_last_log") or time.time() - self._last_log > 30:
            self._last_log = time.time()
            mode_str = {0: "NO_FIX", 1: "NO_FIX", 2: "2D", 3: "3D", 4: "RTK"}.get(mode, "?")
            self.get_logger().info(
                f"GPS {mode_str} lat={lat:.7f} lon={lon:.7f} alt={msg.altitude:.1f}m eph={obj.get('eph',0):.2f}m"
            )

    def stop_tunnel(self):
        if self.tunnel_proc:
            self.tunnel_proc.terminate()
            self.tunnel_proc.wait(timeout=3)
            self.tunnel_proc = None

    def shutdown(self):
        self.running = False
        if self.sock:
            try:
                self.sock.close()
            except:
                pass
        self.stop_tunnel()
        self.destroy_node()


def main():
    rclpy.init(args=sys.argv)
    node = GpsdBridge()

    # Run GPS reading in a thread
    thread = threading.Thread(target=node.run, daemon=True)
    thread.start()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
