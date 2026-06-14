#!/usr/bin/env python3
"""M1 进程管理器 — 端口驱动 + 话题验证 + 自动健康检查自愈"""
import subprocess, json, os, time, socket, threading
from http.server import HTTPServer, BaseHTTPRequestHandler

WORKSPACE = "/home/nvidia/m1_outdoor_nav"

SERVICES = {
    "webui": {
        "name": "webui",
        "port": 8000,
        "kill": ["python3 -m http.server 8000"],
        "start": f"cd {WORKSPACE}/webui && exec python3 -m http.server 8000 --bind 0.0.0.0",
        "wait": 2,
    },
    "rosbridge": {
        "name": "rosbridge",
        "port": 9090,
        "kill": ["rosbridge_websocket", "ros2 launch rosbridge"],
        "start": f"bash {WORKSPACE}/scripts/start_rosbridge.sh",
        "wait": 5,      # rosbridge takes ~3s to open port
    },
    "controller": {
        "name": "controller",
        "port": None,    # no TCP port — check via pgrep
        "topic": "/robot_state",  # ROS2 topic — ultimate liveness check
        "kill": ["m1_full_control"],  # truncated to 15 chars in /proc/pid/comm
        "start": (
            "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp && "
            "export LD_LIBRARY_PATH=/home/nvidia/genisom_robot_sdk/lib/aarch64 && "
            f"source /opt/ros/humble/setup.bash && source {WORKSPACE}/install/setup.bash && "
            "exec ros2 run m1_sdk_controller m1_full_controller"
        ),
        "pgrep": "m1_full_control",
        "wait": 3,
    },
    "gpsd_bridge": {
        "name": "GPSD桥接",
        "port": None,
        "kill": ["gpsd_ros2_bridge.py"],
        "start": (
            "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp && "
            f"source /opt/ros/humble/setup.bash && source {WORKSPACE}/install/setup.bash && "
            f"exec python3.10 {WORKSPACE}/scripts/gpsd_ros2_bridge.py"
        ),
        "pgrep": "gpsd_ros2_bridge.py",
        "wait": 4,
    },
    "rtk_receiver": {
        "name": "RTK接收器",
        "port": None,
        "topic": "/gps/fix",
        "kill": ["rtk_tcp_receiver_jetson.py"],
        "start": (
            "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp && "
            f"source /opt/ros/humble/setup.bash && source {WORKSPACE}/install/setup.bash 2>/dev/null && "
            f"exec python3.10 {WORKSPACE}/scripts/rtk_tcp_receiver_jetson.py"
        ),
        "pgrep": "rtk_tcp_receiver_jetson.py",
        "wait": 4,
    },
}

# ── Port helpers ──────────────────────────────────────────
def port_open(port, host="127.0.0.1", timeout=0.3):
    """Return True if port is accepting connections."""
    try:
        s = socket.create_connection((host, port), timeout=timeout)
        s.close()
        return True
    except (ConnectionRefusedError, OSError):
        return False

def wait_port(port, expect_open, max_wait=8, interval=0.5):
    """Wait for port to reach desired state. Returns True if reached."""
    deadline = time.time() + max_wait
    while time.time() < deadline:
        if port_open(port) == expect_open:
            return True
        time.sleep(interval)
    return False

# ── Process helpers ───────────────────────────────────────
def process_running(pattern):
    """Return True if any process matches the pattern (comm or full cmdline)."""
    # pgrep matches comm (truncated to 15 chars in /proc/PID/comm)
    if os.system(f"/usr/bin/pgrep -x '{pattern}' > /dev/null 2>&1") == 0:
        return True
    # Fallback: full cmdline for Python scripts whose comm is just 'python3'
    # Use -f for cmdline match, with word boundary to avoid partial matches
    return os.system(f"/usr/bin/pgrep -f '{pattern}' > /dev/null 2>&1") == 0

def topic_has_publisher(topic_name):
    """Return True if a ROS2 topic has at least 1 publisher."""
    try:
        out = subprocess.check_output(
            f"source /opt/ros/humble/setup.bash && ros2 topic info {topic_name} 2>&1",
            shell=True, executable="/bin/bash", timeout=5,
            env={**os.environ, "RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp"},
        ).decode()
        return "Publisher count: 0" not in out
    except Exception:
        return False

def kill_service(cfg):
    """Kill ALL matching processes. Returns True if nothing left alive."""
    for pat in cfg.get("kill", []):
        try:
            # Kill anything on the port first
            if cfg.get("port"):
                os.system(f"fuser -k -9 {cfg['port']}/tcp 2>/dev/null")
            # Kill by process name — try multiple methods for reliability
            os.system(f"/usr/bin/pkill -9 -f '{pat}' 2>/dev/null")
            os.system(f"/usr/bin/killall -9 '{pat}' 2>/dev/null")
            # Also kill any bash shells running this pattern
            os.system(f"/usr/bin/pkill -9 -f 'ros2 run.*{pat}' 2>/dev/null")
        except Exception:
            pass
    time.sleep(1.5)
    return not is_running(cfg)

def is_running(cfg):
    """Check if service is actually running (port or pgrep or topic)."""
    if cfg.get("port"):
        return port_open(cfg["port"])
    elif cfg.get("topic"):
        return topic_has_publisher(cfg["topic"])
    elif cfg.get("pgrep"):
        return process_running(cfg["pgrep"])
    return False

# ── Service lifecycle ─────────────────────────────────────
def start_service(cfg):
    """Start service if not already running. Return (ok, message)."""
    if is_running(cfg):
        return True, "已在运行"
    
    # Flush stale port holders before starting
    if cfg.get("port") and port_open(cfg["port"]):
        kill_service(cfg)
        wait_port(cfg["port"], expect_open=False, max_wait=3)
    
    # Start the service
    p = subprocess.Popen(
        cfg["start"], shell=True, executable="/bin/bash",
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        preexec_fn=os.setsid,
        env={**os.environ, "RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp"}
    )
    
    # Wait for the service to actually become available
    wait_time = cfg.get("wait", 3)
    if cfg.get("port"):
        ok = wait_port(cfg["port"], expect_open=True, max_wait=wait_time + 3)
    elif cfg.get("topic"):
        deadline = time.time() + wait_time + 5
        ok = False
        while time.time() < deadline:
            if topic_has_publisher(cfg["topic"]):
                ok = True
                break
            time.sleep(0.5)
    elif cfg.get("pgrep"):
        deadline = time.time() + wait_time + 3
        ok = False
        while time.time() < deadline:
            if process_running(cfg["pgrep"]):
                ok = True
                break
            time.sleep(0.5)
    else:
        ok = True   # no way to verify, assume OK
    
    if ok:
        return True, f"已启动 (pid={p.pid})"
    else:
        # Started but didn't come up — kill and report
        kill_service(cfg)
        return False, "启动失败"
    
def stop_service(cfg):
    """Stop service. Always returns success — killing is idempotent."""
    if not is_running(cfg):
        return True, "未运行"
    
    # First attempt
    ok = kill_service(cfg)
    
    # Retry if still alive
    if not ok:
        time.sleep(1)
        kill_service(cfg)
    
    # Wait for it to actually die
    if cfg.get("port"):
        wait_port(cfg["port"], expect_open=False, max_wait=5)
    elif cfg.get("pgrep"):
        deadline = time.time() + 6
        while time.time() < deadline:
            if not process_running(cfg["pgrep"]):
                break
            time.sleep(0.5)
    
    return True, "已停止" if not is_running(cfg) else "停止失败（进程残留）"
    
def status_service(cfg):
    """Return {running: bool, pid: None}."""
    alive = is_running(cfg)
    return {"running": alive, "pid": None}

# ── Bulk operations ───────────────────────────────────────
def start_all():
    results = {}
    for key, cfg in SERVICES.items():
        ok, msg = start_service(cfg)
        results[cfg["name"]] = msg
    return results

def stop_all():
    results = {}
    # ⚠ 不杀 webui — 网页端不能把自己关了
    for key, cfg in SERVICES.items():
        if key == "webui":
            continue
        ok, msg = stop_service(cfg)
        results[cfg["name"]] = msg
    return results

def status_all():
    return {cfg["name"]: status_service(cfg) for cfg in SERVICES.values()}

# ── Health-check watchdog ──────────────────────────────────
# Runs in background thread: every 10s, verify every service.
# If one died, restart it (up to 3 consecutive attempts to avoid thrashing).

HEALTH_INTERVAL = 10        # seconds between checks
MAX_CONSECUTIVE_RESTARTS = 3
_restart_counts = {key: 0 for key in SERVICES}  # reset on success

def health_check_loop():
    """Thread target: periodic liveness checks with auto-restart."""
    while True:
        time.sleep(HEALTH_INTERVAL)
        for key, cfg in SERVICES.items():
            if is_running(cfg):
                _restart_counts[key] = 0   # reset counter on success
                continue
            # Service is down — try to restart
            count = _restart_counts[key]
            if count >= MAX_CONSECUTIVE_RESTARTS:
                # Too many failures, skip to avoid restart storm
                continue
            name = cfg["name"]
            print(f"[health] {name} 挂了，尝试重启 (第{count+1}次)…")
            ok, msg = start_service(cfg)
            if ok:
                _restart_counts[key] = count + 1
                print(f"[health] {name} 重启成功 → {msg}")
            else:
                _restart_counts[key] = count + 1
                print(f"[health] {name} 重启失败: {msg}")

# ── HTTP handler ──────────────────────────────────────────
class Handler(BaseHTTPRequestHandler):
    def _json(self, data):
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(json.dumps(data, ensure_ascii=False).encode())

    def do_GET(self):
        if self.path == "/status":
            self._json(status_all())
        elif self.path == "/start":
            self._json(start_all())
        elif self.path == "/stop":
            self._json(stop_all())
        elif self.path == "/restart":
            stop_all()
            time.sleep(2)
            # Double-kill to ensure clean state
            for cfg in SERVICES.values():
                kill_service(cfg)
            time.sleep(2)
            self._json(start_all())
        else:
            self._json({"error": "unknown path"})

    def log_message(self, *args):
        pass

# ── Main ──────────────────────────────────────────────────
if __name__ == "__main__":
    port = 8001
    # Start health-check watchdog in background
    health_thread = threading.Thread(target=health_check_loop, daemon=True)
    health_thread.start()
    
    server = HTTPServer(("0.0.0.0", port), Handler)
    print(f"M1 进程管理 :{port}  (webui:8000 rosbridge:9090 controller) [auto-heal ON]")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        server.server_close()
