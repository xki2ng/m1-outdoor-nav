#!/bin/bash
# =============================================================
# M1 Outdoor Nav — 一键部署脚本
# 用于全新 Jetson Orin NX + M1 机器人环境
# =============================================================
set -e

RED='\033[0;31m'; GREEN='\033[0;32m'; YELLOW='\033[1;33m'; NC='\033[0m'
info()  { echo -e "${GREEN}[✓]${NC} $1"; }
warn()  { echo -e "${YELLOW}[!]${NC} $1"; }
err()   { echo -e "${RED}[✗]${NC} $1"; }
header(){ echo -e "\n${YELLOW}=== $1 ===${NC}"; }

# ---- 需要手动配置的部分 ----
# 高德地图密钥 (去 https://console.amap.com 申请)
AMAP_KEY="YOUR_AMAP_KEY_HERE"
AMAP_SECURITY="YOUR_AMAP_SECURITY_CODE"
# GitHub token (用于后续更新)
GITHUB_TOKEN=""
# WiFi 配置
WIFI_SSID="Tenda_033696"
WIFI_PASS="YOUR_WIFI_PASSWORD"
# Jetson IP
WIFI_IP="192.168.0.200/24"
WIFI_GW="192.168.0.1"
ETH_IP="192.168.168.50/24"

echo "╔══════════════════════════════════════════════╗"
echo "║   M1 Outdoor Nav — 一键部署                   ║"
echo "║   铜锤M1 四足机器人户外导航系统                ║"
echo "╚══════════════════════════════════════════════╝"
echo ""

# =============================================================
# 1. 基础依赖
# =============================================================
header "1/7 安装系统依赖"

sudo apt update -qq
sudo apt install -y -qq python3-pip git curl jq net-tools
info "系统基础依赖已安装"

# =============================================================
# 2. ROS2 依赖 (假设 ROS2 Humble 已安装)
# =============================================================
header "2/7 安装 ROS2 依赖"

if ! command -v ros2 &>/dev/null; then
    err "ROS2 未安装！请先安装 ROS2 Humble"
    err "https://docs.ros.org/en/humble/Installation.html"
    exit 1
fi

sudo apt install -y -qq \
    ros-humble-rosbridge-server \
    ros-humble-foxglove-bridge \
    ros-humble-tf2-ros \
    ros-humble-tf2-tools \
    ros-humble-rosidl-runtime-py \
    ros-humble-sensor-msgs-py 2>/dev/null || true
info "ROS2 包已安装"

# =============================================================
# 3. Python 依赖
# =============================================================
header "3/7 安装 Python 依赖"

python3 -m pip install --user --quiet \
    zenoh \
    websocket-client \
    pyserial \
    transforms3d 2>/dev/null || warn "部分 pip 包可能需要手动安装"
info "Python 依赖已安装"

# =============================================================
# 4. 构建 C++ 节点
# =============================================================
header "4/7 构建 C++ 控制器"

source /opt/ros/humble/setup.bash
cd "$(dirname "$0")"

if [ -f install/setup.bash ]; then
    info "已有构建缓存，跳过 (如需重构建请 rm -rf install/ build/)"
else
    # 检查并安装 colcon
    if ! command -v colcon &>/dev/null; then
        sudo apt install -y -qq python3-colcon-common-extensions
    fi

    colcon build --packages-select m1_sdk_controller --symlink-install 2>&1 | tail -3
    info "C++ 控制器构建完成"
fi

# =============================================================
# 5. 配置
# =============================================================
header "5/7 配置系统"

PROJECT_DIR="$(pwd)"

# --- 高德地图密钥 ---
if [ "$AMAP_KEY" != "YOUR_AMAP_KEY_HERE" ]; then
    sed -i "s|key=[a-f0-9]*|key=$AMAP_KEY|" webui/index.html
    sed -i "s|securityJsCode:'[a-f0-9]*'|securityJsCode:'$AMAP_SECURITY'|" webui/index.html
    info "高德地图密钥已配置"
else
    warn "高德地图密钥未设置，请手动编辑 webui/index.html"
    warn "  - key= 行 (约788行)"
    warn "  - securityJsCode 行 (约11行)"
fi

# --- 无显示器桌面 ---
if [ ! -f /etc/X11/xorg.conf.bak ]; then
    sudo cp /etc/X11/xorg.conf /etc/X11/xorg.conf.bak 2>/dev/null || true
fi
sudo cp deploy/xorg-headless.conf /etc/X11/xorg.conf
info "Xorg 无头配置已部署 (ToDesk 无屏幕可用)"

# --- systemd 服务 ---
mkdir -p ~/.config/systemd/user
# 修正服务文件中的路径
sed "s|/home/nvidia/m1_outdoor_nav|$PROJECT_DIR|g" m1-control-server.service > ~/.config/systemd/user/m1-control-server.service
systemctl --user daemon-reload
systemctl --user enable m1-control-server.service
sudo loginctl enable-linger "$USER" 2>/dev/null || warn "linger 未启用 (非 systemd 系统?)"
info "systemd 服务已配置"

# =============================================================
# 6. 网络
# =============================================================
header "6/7 配置网络"

# LiDAR Zenoh 路由 (持久化)
ZENOH_ROUTE="192.168.144.0/24 via 192.168.168.168"
if ! grep -q "$ZENOH_ROUTE" /etc/networkd-dispatcher/routable.d/50-zenoh-lidar 2>/dev/null; then
    sudo mkdir -p /etc/networkd-dispatcher/routable.d
    echo "#!/bin/bash
ip route add $ZENOH_ROUTE 2>/dev/null || true" | sudo tee /etc/networkd-dispatcher/routable.d/50-zenoh-lidar > /dev/null
    sudo chmod +x /etc/networkd-dispatcher/routable.d/50-zenoh-lidar
    info "LiDAR Zenoh 路由已持久化"
else
    info "LiDAR Zenoh 路由已存在"
fi

# 立即添加路由
sudo ip route add $ZENOH_ROUTE 2>/dev/null || warn "Zenoh 路由添加失败 (网络接口未就绪?)"

# WiFi 固定IP (netplan)
NETPLAN_FILE="/etc/netplan/01-m1-wifi.yaml"
if [ ! -f "$NETPLAN_FILE" ] && [ "$WIFI_SSID" != "YOUR_WIFI_SSID" ]; then
    sudo tee "$NETPLAN_FILE" > /dev/null << EOFNETPLAN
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
EOFNETPLAN
    sudo netplan apply 2>/dev/null || warn "Netplan apply 失败"
    info "固定IP已配置 ($WIFI_IP)"
else
    warn "WiFi 未配置，请手动设置 netplan 或编辑此脚本"
fi

# =============================================================
# 7. 启动验证
# =============================================================
header "7/7 启动与验证"

systemctl --user start m1-control-server.service 2>/dev/null || true
sleep 3

echo ""
echo "╔══════════════════════════════════════════════╗"
echo "║  部署完成！                                  ║"
echo "║                                              ║"
echo "║  WebUI:    http://${WIFI_IP%/*}:8000          ║"
echo "║  Rosbridge: ws://${WIFI_IP%/*}:9090           ║"
echo "║  Foxglove:  ws://${WIFI_IP%/*}:8765           ║"
echo "║                                              ║"
echo "║  服务状态:                                    ║"
echo "║  systemctl --user status m1-control-server   ║"
echo "║                                              ║"
echo "║  查看日志:                                    ║"
echo "║  journalctl --user -u m1-control-server -f   ║"
echo "╚══════════════════════════════════════════════╝"
