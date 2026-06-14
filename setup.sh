#!/bin/bash
# =============================================================
# M1 Outdoor Nav — 全栈部署脚本 (Jetson + NX计算板 + M1主控)
# 一键部署三台设备
# =============================================================
set -e

RED='\033[0;31m'; GREEN='\033[0;32m'; YELLOW='\033[1;33m'; CYAN='\033[0;36m'; NC='\033[0m'
info()  { echo -e "${GREEN}[✓]${NC} $1"; }
warn()  { echo -e "${YELLOW}[!]${NC} $1"; }
err()   { echo -e "${RED}[✗]${NC} $1"; }
header(){ echo -e "\n${CYAN}╔══ $1 ══╗${NC}"; }

# =============================================================
# 0. 用户配置 — 部署前必须修改
# =============================================================
# --- 高德地图 (https://console.amap.com) ---
AMAP_KEY="YOUR_AMAP_KEY"
AMAP_SECURITY="YOUR_AMAP_SECURITY_CODE"

# --- M1 主控 ---
M1_IP="192.168.168.168"
M1_USER="robot"
M1_PASS="bot"

# --- NX 计算板 ---
NX_IP="192.168.168.100"
NX_USER="robot"
NX_PASS="1"
NX_SUDO_PASS="1"

# --- Jetson 网络 ---
WIFI_SSID="Tenda_033696"
WIFI_PASS="YOUR_WIFI_PASSWORD"
WIFI_IP="192.168.0.200/24"
WIFI_GW="192.168.0.1"
ETH_IP="192.168.168.50/24"

PROJECT_DIR="$(cd "$(dirname "$0")" && pwd)"

echo "╔══════════════════════════════════════════════╗"
echo "║   M1 Outdoor Nav — 全栈部署                    ║"
echo "║   铜锤M1 四足机器人户外导航系统                  ║"
echo "╚══════════════════════════════════════════════╝"
echo ""
echo "  目标: Jetson($(hostname)) + NX(${NX_IP}) + M1(${M1_IP})"
echo ""

# =============================================================
# 1. 基础依赖 (所有机器都需要)
# =============================================================
header "1. 安装 sshpass (跨机部署工具)"

if ! command -v sshpass &>/dev/null; then
    sudo apt update -qq && sudo apt install -y -qq sshpass
fi
info "sshpass 就绪"

# =============================================================
# 2. Jetson 本地部署
# =============================================================
header "2. Jetson 本地部署"

# 2a. ROS2 依赖
info "安装 ROS2 包..."
sudo apt install -y -qq \
    ros-humble-rosbridge-server \
    ros-humble-foxglove-bridge \
    ros-humble-tf2-ros \
    ros-humble-tf2-tools \
    ros-humble-rosidl-runtime-py 2>/dev/null || warn "部分ROS2包需手动安装"

# 2b. Python 依赖
info "安装 Python 依赖..."
python3 -m pip install --user --quiet zenoh websocket-client pyserial 2>/dev/null || true

# 2c. 构建 C++ 控制器
info "构建 C++ 控制器..."
source /opt/ros/humble/setup.bash
cd "$PROJECT_DIR"
if [ ! -f install/setup.bash ]; then
    if ! command -v colcon &>/dev/null; then
        sudo apt install -y -qq python3-colcon-common-extensions
    fi
    colcon build --packages-select m1_sdk_controller --symlink-install 2>&1 | tail -5
fi
info "C++ 控制器就绪"

# 2d. 高德地图密钥
if [ "$AMAP_KEY" != "YOUR_AMAP_KEY" ]; then
    sed -i "s|key=[a-f0-9]*|key=$AMAP_KEY|" webui/index.html
    sed -i "s|securityJsCode:'[a-f0-9]*'|securityJsCode:'$AMAP_SECURITY'|" webui/index.html
    info "高德密钥已配置"
else
    warn "高德密钥未配置，请编辑 webui/index.html (key= 和 securityJsCode)"
fi

# 2e. 无显示器桌面 (ToDesk)
if [ ! -f /etc/X11/xorg.conf.bak ]; then
    sudo cp /etc/X11/xorg.conf /etc/X11/xorg.conf.bak 2>/dev/null || true
fi
sudo cp "$PROJECT_DIR/deploy/xorg-headless.conf" /etc/X11/xorg.conf
info "Xorg 无头配置已部署"

# 2f. systemd 服务
mkdir -p ~/.config/systemd/user
sed "s|/home/nvidia/m1_outdoor_nav|$PROJECT_DIR|g" \
    "$PROJECT_DIR/deploy/m1-control-server.service" \
    > ~/.config/systemd/user/m1-control-server.service
systemctl --user daemon-reload
systemctl --user enable m1-control-server.service
sudo loginctl enable-linger "$USER" 2>/dev/null || true
info "systemd 服务已配置"

# 2g. LiDAR Zenoh 路由
ZENOH_ROUTE="192.168.144.0/24 via 192.168.168.168"
sudo ip route add $ZENOH_ROUTE 2>/dev/null || true
sudo mkdir -p /etc/networkd-dispatcher/routable.d
echo "#!/bin/bash
ip route add $ZENOH_ROUTE 2>/dev/null || true" | sudo tee /etc/networkd-dispatcher/routable.d/50-zenoh-lidar > /dev/null
sudo chmod +x /etc/networkd-dispatcher/routable.d/50-zenoh-lidar
info "LiDAR Zenoh 路由已配置"

# 2h. 固定 IP (netplan)
NETPLAN="/etc/netplan/01-m1-wifi.yaml"
if [ ! -f "$NETPLAN" ] && [ "$WIFI_SSID" != "YOUR_WIFI_SSID" ]; then
    sudo tee "$NETPLAN" > /dev/null << EOF
network:
  version: 2
  renderer: networkd
  wifis:
    wlan0:
      dhcp4: no
      addresses: [$WIFI_IP]
      routes:
        - to: default
          via: $WIFI_GW
      nameservers:
        addresses: [114.114.114.114, 8.8.8.8]
      access-points:
        "$WIFI_SSID":
          password: "$WIFI_PASS"
  ethernets:
    eth0:
      dhcp4: no
      addresses: [$ETH_IP]
EOF
    sudo netplan apply 2>/dev/null || warn "netplan apply 失败"
fi
info "Jetson 本地部署完成"

# =============================================================
# 3. NX 计算板部署 (192.168.168.100)
# =============================================================
header "3. NX 计算板部署 ($NX_IP)"

NX_SSH="sshpass -p '$NX_PASS' ssh -o StrictHostKeyChecking=no -o ConnectTimeout=5 $NX_USER@$NX_IP"

# 测试连接
if ! $NX_SSH "echo OK" 2>/dev/null; then
    warn "NX 计算板不可达, 跳过"
else
    info "NX 连接成功"

    # 3a. 推送 rtk_tcp_bridge_nx.py
    sshpass -p "$NX_PASS" scp -o StrictHostKeyChecking=no \
        "$PROJECT_DIR/scripts/rtk_tcp_bridge_nx.py" \
        "$NX_USER@$NX_IP:~/rtk_tcp_bridge_nx.py"
    info "rtk_tcp_bridge_nx.py 已推送"

    # 3b. 安装依赖
    $NX_SSH "pip3 install --user rclpy 2>/dev/null || true"
    info "NX Python 依赖就绪"

    # 3c. 创建 systemd 用户服务
    $NX_SSH "mkdir -p ~/.config/systemd/user"
    echo "[Unit]
Description=RTK TCP Bridge (NX → Jetson)
After=network.target

[Service]
Type=simple
ExecStart=/opt/runtime/env.bash -c 'python3 /home/robot/rtk_tcp_bridge_nx.py'
Restart=always
RestartSec=5

[Install]
WantedBy=default.target" | sshpass -p "$NX_PASS" ssh -o StrictHostKeyChecking=no "$NX_USER@$NX_IP" \
        "cat > /tmp/rtk-bridge.service && mkdir -p ~/.config/systemd/user && cp /tmp/rtk-bridge.service ~/.config/systemd/user/rtk-tcp-bridge.service"

    $NX_SSH "systemctl --user daemon-reload && systemctl --user enable rtk-tcp-bridge.service"
    info "NX systemd 服务已配置"

    # 3d. 启用 linger
    $NX_SSH "echo '$NX_SUDO_PASS' | sudo -S loginctl enable-linger $NX_USER 2>/dev/null || true"
    info "NX linger 已启用"

    # 3e. 检查时钟
    NX_TIME=$($NX_SSH "date '+%Y-%m-%d %H:%M:%S'" 2>/dev/null || echo "unknown")
    JETSON_TIME=$(date '+%Y-%m-%d %H:%M:%S')
    echo "  NX 时钟: $NX_TIME"
    echo "  Jetson:  $JETSON_TIME"

    # 3f. 启动服务
    $NX_SSH "systemctl --user restart rtk-tcp-bridge.service" 2>/dev/null || true
    info "NX 部署完成"
fi

# =============================================================
# 4. M1 主控验证 (192.168.168.168)
# =============================================================
header "4. M1 主控验证 ($M1_IP)"

M1_SSH="sshpass -p '$M1_PASS' ssh -o StrictHostKeyChecking=no -o ConnectTimeout=5 $M1_USER@$M1_IP"

if ! $M1_SSH "echo OK" 2>/dev/null; then
    warn "M1 主控不可达, 跳过"
else
    info "M1 连接成功"

    # 4a. 验证 SDK WebSocket 端口
    if $M1_SSH "ss -tlnp | grep -q 8081" 2>/dev/null; then
        info "SDK WebSocket :8081 运行中"
    else
        warn "SDK WebSocket :8081 未检测到"
    fi

    # 4b. 验证 Zenoh LiDAR 服务
    if $M1_SSH "ss -tlnp | grep -q 7447" 2>/dev/null; then
        info "Zenoh :7447 运行中"
    else
        warn "Zenoh :7447 未检测到 (LiDAR桥接可能不可用)"
    fi

    info "M1 主控验证完成"
fi

# =============================================================
# 5. 启动 & 验证
# =============================================================
header "5. 启动服务"

systemctl --user restart m1-control-server.service 2>/dev/null || true
sleep 3

echo ""
echo "╔══════════════════════════════════════════════╗"
echo "║  🎉 部署完成！                               ║"
echo "║                                              ║"
echo "║  Jetson:  $(hostname)                        ║"
echo "║  WebUI:   http://${WIFI_IP%/*}:8000           ║"
echo "║  Rosbridge: ws://${WIFI_IP%/*}:9090           ║"
echo "║  Foxglove:  ws://${WIFI_IP%/*}:8765           ║"
echo "║                                              ║"
echo "║  查看日志:                                    ║"
echo "║  journalctl --user -u m1-control-server -f   ║"
echo "╚══════════════════════════════════════════════╝"
