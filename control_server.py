#!/usr/bin/env python3
"""M1 进程管理器 — 端口驱动 + 话题验证 + 自动健康检查自愈"""
import subprocess, json, os, time, socket, threading
from http.server import HTTPServer, BaseHTTPRequestHandler

WORKSPACE = "/home/nvidia/m1_outdoor_nav"

FASTLIO_CONFIG = "/home/nvidia/m1_ws/install/fast_lio/share/fast_lio/config/m1_airy96.yaml"
FASTLIO_START_CMD = (
    "source /opt/ros/humble/setup.bash && "
    "source /home/nvidia/m1_ws/install/setup.bash && "
    "exec ros2 run fast_lio fastlio_mapping "
    f"--ros-args --params-file {FASTLIO_CONFIG}"
)
FASTLIO_TOPIC = "/Odometry"
FASTLIO_KILL = ["fastlio_mapping", "ros2 run fast_lio"]

NVBLOX_CONFIG = "/home/nvidia/m1_ws/src/nvblox_fastlio_bridge/config/m1_airy96_nvblox.yaml"
NVBLOX_START_CMD = (
    "source /opt/ros/humble/setup.bash && "
    "source /home/nvidia/m1_ws/install/setup.bash && "
    "exec ros2 run nvblox_fastlio_bridge nvblox_fastlio_node "
    f"--ros-args --params-file {NVBLOX_CONFIG}"
)
NVBLOX_TOPIC = "/nvblox/mesh"
NVBLOX_KILL = ["nvblox_fastlio_node", "ros2 run nvblox"]

STATIC_TF_CMD = (
    "source /opt/ros/humble/setup.bash && "
    "exec ros2 run tf2_ros static_transform_publisher "
    "0 0 0 0 0.7071 0 0.7071 body rslidar_head"
)
ZENOH_BRIDGE_CMD = (
    f"cd {WORKSPACE} && "
    "exec /usr/bin/python3.10 scripts/zenoh_lidar_bridge.py"
)
FOXGLOVE_CMD = (
    "source /opt/ros/humble/setup.bash && "
    f"source /home/nvidia/m1_ws/install/setup.bash && "
    "exec ros2 run foxglove_bridge foxglove_bridge --ros-args -p port:=8765"
)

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
    "fastlio": {
        "name": "FAST-LIO",
        "port": None,
        "kill": FASTLIO_KILL,
        "start": FASTLIO_START_CMD,
        "pgrep": "fastlio_mapping",
        "wait": 15,
        "depends_on": "zenoh_bridge",
    },
    "nvblox": {
        "name": "nvblox",
        "port": None,
        "kill": NVBLOX_KILL,
        "start": NVBLOX_START_CMD,
        "pgrep": "nvblox_fastlio_node",
        "wait": 8,
        "depends_on": "fastlio",
    },
    "static_tf": {
        "name": "static_tf",
        "port": None,
        "kill": ["static_transform_publisher.*body.*rslidar"],
        "start": STATIC_TF_CMD,
        "pgrep": "static_transform_publisher",
        "wait": 2,
    },
    "zenoh_bridge": {
        "name": "Zenoh桥接",
        "port": None,
        "kill": ["zenoh_lidar_bridge.py"],
        "start": ZENOH_BRIDGE_CMD,
        "pgrep": "zenoh_lidar_bridge.py",
        "wait": 10,
        "depends_on": "static_tf",
    },
    "foxglove_bridge": {
        "name": "Foxglove",
        "port": 8765,
        "kill": ["foxglove_bridge"],
        "start": FOXGLOVE_CMD,
        "wait": 3,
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
    """Return True if any OTHER process matches the pattern (comm or full cmdline).
    
    Uses subprocess (not os.system) so we can exclude our own pgrep child from matches.
    """
    our_pid = os.getpid()
    
    # pgrep -x: exact comm match (truncated to 15 chars in /proc/PID/comm)
    try:
        out = subprocess.check_output(
            ["/usr/bin/pgrep", "-x", pattern], text=True, timeout=2
        ).strip()
        if out:
            pids = set(out.split())
            if any(p != str(our_pid) for p in pids):
                return True
    except (subprocess.CalledProcessError, subprocess.TimeoutExpired, FileNotFoundError):
        pass
    
    # Fallback: full cmdline for Python scripts whose comm is just 'python3'
    # Exclude: ourselves, pgrep/grep wrappers, and hermes snap wrappers
    try:
        out = subprocess.check_output(
            ["/usr/bin/pgrep", "-f", pattern], text=True, timeout=2
        ).strip()
        if out:
            # Filter: exclude our own PID, pgrep child, and shell wrappers
            # pgrep -f will match the shell running 'pgrep -f pattern', so exclude
            # PIDs whose cmdline contains 'pgrep'
            raw = subprocess.check_output(
                ["ps", "-o", "pid=,args=", "-p", out.replace("\n", ",")], text=True, timeout=2
            )
            for line in raw.strip().split("\n"):
                if not line.strip():
                    continue
                parts = line.split(None, 1)
                if len(parts) < 2:
                    continue
                pid, args = parts
                if pid == str(our_pid):
                    continue
                if "pgrep" in args or "hermes-snap" in args:
                    continue
                return True
    except (subprocess.CalledProcessError, subprocess.TimeoutExpired, FileNotFoundError):
        pass
    
    return False

def topic_has_publisher(topic_name):
    """Return True if a ROS2 topic has at least 1 publisher."""
    try:
        out = subprocess.check_output(
            f"source /opt/ros/humble/setup.bash && ros2 topic info {topic_name} 2>&1",
            shell=True, executable="/bin/bash", timeout=5,
            env={**os.environ, "RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp",
             "CYCLONEDDS_URI": "file:///home/nvidia/.ros/cyclonedds.xml"},
        ).decode()
        return "Publisher count: 0" not in out
    except Exception:
        return False

def kill_service(cfg):
    """Kill ALL matching processes in parallel. Returns True if nothing left alive."""
    commands = []

    # Port kill (once, not per pattern)
    if cfg.get("port"):
        commands.append(f"fuser -k -9 {cfg['port']}/tcp 2>/dev/null")

    # Collect all kill commands for every pattern
    for pat in cfg.get("kill", []):
        commands.append(f"/usr/bin/pkill -9 -f '{pat}' 2>/dev/null")
        commands.append(f"/usr/bin/killall -9 '{pat}' 2>/dev/null")
        commands.append(f"/usr/bin/pkill -9 -f 'ros2 run.*{pat}' 2>/dev/null")

    # Fire all in parallel
    procs = []
    for cmd in commands:
        try:
            p = subprocess.Popen(cmd, shell=True,
                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            procs.append(p)
        except Exception:
            pass

    # Wait for all with short timeout
    for p in procs:
        try:
            p.wait(timeout=3)
        except subprocess.TimeoutExpired:
            p.kill()
            p.wait()

    time.sleep(0.3)  # SIGKILL takes effect near-instantly
    return not is_running(cfg)

def is_running(cfg):
    """Check if service is actually running (port or pgrep or topic)."""
    if cfg.get("port"):
        return port_open(cfg["port"])
    elif cfg.get("topic"):
        return topic_has_publisher(cfg["topic"])
    elif cfg.get("pgrep"):
        # Exclude our own control_server curl caller from matches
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
        env={**os.environ, "RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp",
             "CYCLONEDDS_URI": "file:///home/nvidia/.ros/cyclonedds.xml"}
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

    kill_service(cfg)  # parallel kill + 0.3s sleep already done inside

    # Quick confirmation — poll briefly
    if cfg.get("port"):
        wait_port(cfg["port"], expect_open=False, max_wait=3)
    elif cfg.get("pgrep"):
        deadline = time.time() + 2
        while time.time() < deadline:
            if not process_running(cfg["pgrep"]):
                break
            time.sleep(0.2)

    return True, "已停止" if not is_running(cfg) else "停止超时（残留）"
    
def status_service(cfg):
    """Return {running: bool, pid: None}."""
    alive = is_running(cfg)
    return {"running": alive, "pid": None}

# ── Bulk operations ───────────────────────────────────────
def start_all():
    results = {}
    skip = {"fastlio", "nvblox", "static_tf", "zenoh_bridge", "foxglove_bridge"}
    for key, cfg in SERVICES.items():
        if key in skip:
            continue
        ok, msg = start_service(cfg)
        results[cfg["name"]] = msg
    return results

def stop_all():
    results = {}
    skip_kill = {"fastlio", "nvblox", "static_tf", "zenoh_bridge", "foxglove_bridge"}
    for key, cfg in SERVICES.items():
        if key == "webui":
            continue
        if key in skip_kill:
            ok, msg = stop_service(cfg)
            results[cfg["name"]] = msg
            continue
        ok, msg = stop_service(cfg)
        results[cfg["name"]] = msg
    return results

def status_all():
    return {cfg["name"]: status_service(cfg) for cfg in SERVICES.values()}

def _kill_dependents(svc_name):
    """Kill any service that depends on svc_name."""
    for key, cfg in SERVICES.items():
        if cfg.get("depends_on") == svc_name:
            if is_running(cfg):
                print(f"[dep] {svc_name} 停止 → 连带停止 {cfg['name']}")
                kill_service(cfg)

# ── Health-check watchdog ──────────────────────────────────
# Runs in background thread: every 10s, verify every service.
# If one died, restart it (up to 3 consecutive attempts to avoid thrashing).

HEALTH_INTERVAL = 10        # seconds between checks
MAX_CONSECUTIVE_RESTARTS = 3
_restart_counts = {key: 0 for key in SERVICES}  # reset on success

def health_check_loop():
    """Thread target: periodic liveness checks with auto-restart."""
    skip_health = {"fastlio", "nvblox", "static_tf", "zenoh_bridge", "foxglove_bridge"}
    while True:
        time.sleep(HEALTH_INTERVAL)
        for key, cfg in SERVICES.items():
            if key in skip_health:
                continue  # skip heavy services — user-controlled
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

    def _error(self, msg, code=400):
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(json.dumps({"error": msg}).encode())

    def _service_op(self, svc_name, op):
        """Handle per-service start/stop/restart with dependency logic."""
        cfg = SERVICES.get(svc_name)
        if not cfg:
            return {"error": f"unknown service: {svc_name}"}

        if op == "start":
            # Cascade-start dependencies
            dep = cfg.get("depends_on")
            if dep:
                dep_cfg = SERVICES[dep]
                if not is_running(dep_cfg):
                    self._service_op(dep, "start")  # recursive cascade
            ok, msg = start_service(cfg)
            # Auto-start foxglove when FAST-LIO starts
            if svc_name == "fastlio" and ok:
                fg = SERVICES.get("foxglove_bridge")
                if fg and not is_running(fg):
                    start_service(fg)
            return {"ok": ok, "msg": msg}
        elif op == "stop":
            _kill_dependents(svc_name)
            ok, msg = stop_service(cfg)
            return {"ok": ok, "msg": msg}
        elif op == "restart":
            _kill_dependents(svc_name)
            kill_service(cfg)
            time.sleep(1)
            # Re-check dependency before restart
            dep = cfg.get("depends_on")
            if dep and not is_running(SERVICES[dep]):
                self._service_op(dep, "start")
            ok, msg = start_service(cfg)
            if svc_name == "fastlio" and ok:
                fg = SERVICES.get("foxglove_bridge")
                if fg and not is_running(fg):
                    start_service(fg)
            return {"ok": ok, "msg": msg}
        return {"error": f"unknown op: {op}"}

    def do_GET(self):
        path = self.path.rstrip("/")

        # Per-service endpoints: /service/<name>/<op>
        if path.startswith("/service/"):
            parts = path.split("/")
            if len(parts) >= 4:
                svc_name = parts[2]
                op = parts[3]
                self._json(self._service_op(svc_name, op))
                return

        if path == "/status":
            self._json(status_all())
        elif path == "/start":
            self._json(start_all())
        elif path == "/stop":
            self._json(stop_all())
        elif path == "/restart":
            stop_all()
            time.sleep(2)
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
