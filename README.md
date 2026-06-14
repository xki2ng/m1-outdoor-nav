# 铜锤M1 四足机器人户外导航系统

> Jetson Orin NX + ROS2 Humble 全栈控制与导航平台

## 系统架构

```
┌──────────────────────── Jetson Orin NX (192.168.0.200 / 192.168.168.50) ─┐
│                                                                          │
│  control_server.py (进程管理器 + 健康自愈)                                │
│  ├── m1_full_controller (C++ ROS2 节点)                                   │
│  │   ├── SDK WebSocket → 机器人主控 (192.168.168.168:8081)               │
│  │   ├── 手柄控制 (摇杆 + 按钮映射)                                       │
│  │   ├── 机器人状态监控 (电池/IMU/故障/CPU温度)                           │
│  │   └── 安全防护 (急停/状态转换保护)                                     │
│  ├── rosbridge_websocket (:9090) → WebUI 实时通信                        │
│  ├── rtk_tcp_receiver_jetson (:9999) ← NX计算板 RTK 六分云差分           │
│  ├── gpsd_ros2_bridge (SSH隧道 → 机器人GPSD串口)                          │
│  ├── zenoh_lidar_bridge (Zenoh → ROS2 双Ariy96 LiDAR)                    │
│  └── foxglove_bridge (:8765) → Foxglove 3D可视化                         │
│                                                                          │
│  WebUI (:8000) — CoreUI暗色主题                                          │
│  ├── D-Pad 方向控制 + 速度滑块 (直行/转向/横移)                           │
│  ├── 高德地图 (GPS中心/WGS→GCJ坐标转换/路径记录/RTK状态)                  │
│  ├── 机器人状态面板 (电池/姿态/故障)                                       │
│  └── 快速动作 (首尾反转/锁定姿态/灯光)                                    │
│                                                                          │
└──────────────────────────────────────────────────────────────────────────┘
                                  │
                                  │ TCP :9999
                                  ▼
┌──────────────────── NX 计算板 (192.168.168.100) ─────────────────────────┐
│  rtk_tcp_bridge_nx.py                                                    │
│  ├── 六分 GPS Driver (六分云差分, WGS-84, 2Hz)                           │
│  └── → TCP JSON (30+字段: bestnav + heading)                             │
└──────────────────────────────────────────────────────────────────────────┘
                                  │
                                  │ SDK WebSocket
                                  ▼
┌──────────────────── M1 机器人主控 (192.168.168.168) ─────────────────────┐
│  genisom_robot_sdk v0.1.1                                                │
│  ├── 运动控制 (速度/姿态/步态)                                             │
│  ├── 双 Livox Ariy96 LiDAR (Zenoh 192.168.144.144:8081)                  │
│  └── GPSD 串口 (/dev/ttyS4, 115200)                                      │
└──────────────────────────────────────────────────────────────────────────┘
```

## 目录结构

```
m1_outdoor_nav/
├── README.md                    ← 本文件
├── control_server.py            ← 进程管理器 (主入口)
├── start_all.sh                 ← 全栈启动脚本
├── start_web_system.sh          ← Web系统启动
├── emergency_stop.sh            ← 紧急停止
│
├── src/
│   ├── m1_sdk_controller/       ← C++ ROS2 控制器
│   │   ├── src/m1_full_controller.cpp  (主控制器: 手柄/状态/速度)
│   │   ├── msg/                 (RobotState/LuxData/McData/FaultInfo)
│   │   └── srv/                 (SetMode/SetSpeed/SetStance/...)
│   ├── m1_sdk_bridge_py/        ← Python SDK 桥接
│   └── dual_lidar_fusion/       ← 双雷达融合节点
│
├── scripts/
│   ├── zenoh_lidar_bridge.py    ← Zenoh→ROS2 LiDAR桥接
│   ├── rtk_tcp_receiver_jetson.py ← Jetson端RTK接收 (WGS→GCJ)
│   ├── rtk_tcp_bridge_nx.py     ← NX端RTK发送
│   ├── gpsd_ros2_bridge.py      ← GPSD→ROS2桥接
│   ├── gps_bridge.py            ← GPS备用桥接
│   ├── start_rosbridge.sh       ← Rosbridge启动
│   └── start_zenoh_bridge.sh    ← Zenoh桥接启动
│
├── webui/
│   ├── index.html               ← WebUI (CoreUI暗色, 控制+地图)
│   └── vendor/                  ← 前端依赖 (roslib.js, CoreUI, Bootstrap)
│
├── config/
│   └── m1_fastlio.yaml          ← FAST-LIO配置
│
├── deploy/
│   ├── m1-control-server.service ← systemd 用户服务
│   ├── xorg-headless.conf        ← 无显示器Xorg配置
│   └── install_rosbridge.sh      ← Rosbridge安装脚本
│
└── docs/
    └── SDK_FULL_API.md           ← SDK完整API文档
```

## 部署指南

> 在全新的 Jetson Orin NX + M1 机器人上部署

### 前置条件

- Jetson Orin NX (JetPack 5.x+, Ubuntu 22.04)
- ROS2 Humble + CycloneDDS
- Python 3.10+
- 机器人主控 192.168.168.168:8081 可达
- NX 计算板 192.168.168.100 可达

### 1. 克隆仓库

```bash
git clone https://github.com/xki2ng/m1_outdoor_nav.git ~/m1_outdoor_nav
cd ~/m1_outdoor_nav
```

### 2. 安装 ROS2 依赖

```bash
# Rosbridge
./deploy/install_rosbridge.sh

# 安装 Python 依赖
pip install pyserial websocket-client zenoh

# 构建 C++ 控制器
cd ~/m1_outdoor_nav
colcon build --packages-select m1_sdk_controller
```

### 3. 配置网络

Jetson 需要同时访问两个网络：
- **机器人内网 (192.168.168.x)**: 有线连接
- **WiFi (192.168.0.x)**: Tenda_033696 (或其他)

```bash
# 固定 IP (修改 /etc/netplan/...)
# 有线: 192.168.168.50/24 (网关 192.168.168.1)
# WiFi: 192.168.0.200/24 (网关 192.168.0.1)
# LiDAR Zenoh路由: sudo ip route add 192.168.144.0/24 via 192.168.168.168
```

### 4. 配置六分GPS认证

编辑 `scripts/rtk_tcp_receiver_jetson.py` 和 NX 计算板 `/ota/sixents_config.ini`：

```ini
# /ota/sixents_config.ini (NX计算板, root权限)
AK=你的AK
AS=你的AS
dev_id=V1P1-B3
dev_type=A8D-KD
enable_crt=1
```

### 5. 配置高德地图密钥

编辑 `webui/index.html`，替换两处：
- `key=你的高德Key` (约788行)
- `securityJsCode='你的安全密钥'` (约11行)

### 6. 配置无显示器运行

```bash
# 复制 Xorg 配置 (使 ToDesk 无屏幕也能渲染桌面)
sudo cp deploy/xorg-headless.conf /etc/X11/xorg.conf
sudo cp /etc/X11/xorg.conf /etc/X11/xorg.conf.bak  # 备份
```

### 7. 设置开机自启

```bash
# systemd 用户服务
mkdir -p ~/.config/systemd/user
cp deploy/m1-control-server.service ~/.config/systemd/user/
systemctl --user daemon-reload
systemctl --user enable m1-control-server.service
systemctl --user start m1-control-server.service

# 启用 linger (用户退出后服务继续运行)
sudo loginctl enable-linger $USER
```

### 8. 启动

```bash
# 全栈启动 (除FAST-LIO外)
./start_web_system.sh

# 或单独启动 control_server
python3 control_server.py
```

启动后访问:
- **WebUI**: http://192.168.0.200:8000
- **Rosbridge**: ws://192.168.0.200:9090
- **Foxglove**: ws://192.168.0.200:8765
- **ToDesk**: 远程桌面

## 安全注意事项

### 机器人安全
1. **状态转换**: Stand → Crawl → LieDown，禁止 Stand → LieDown (损坏底盘)
2. **急停**: B1按钮或WebUI急停 > 10秒后自动恢复
3. **中高速禁止横移**: linPct > 60% 时横移自动归零
4. **默认速度**: 25% 直行 + 25% 转向

### 手柄映射

| 输入 | 功能 |
|------|------|
| 左摇杆上下 (轴1) | 前进/后退 |
| 左摇杆左右 (轴0) | 横移 |
| 右摇杆左右 (轴2) | 转向 |
| B0 | 暂停/恢复 |
| B1 | 急停 |
| B2 | 前灯 |
| B3 | 后灯 |

## FAST-LIO 建图 (可选)

```bash
# 先启动 LiDAR 桥接
python3 scripts/zenoh_lidar_bridge.py &

# 启动 FAST-LIO
source /opt/ros/humble/setup.bash
source ~/m1_ws/install/setup.bash
ros2 launch fast_lio mapping_mid360.launch.py config_file:=config/m1_fastlio.yaml
```

> 需要机器人运动 2-3 分钟让 IMU 充分激励，FAST-LIO 才能收敛。

## RTK 定位数据流

```
NX计算板: sixents_gps_driver (domain 66, Zenoh)
    → rtk_tcp_bridge_nx.py (TCP :9999)
    → Jetson: rtk_tcp_receiver_jetson.py (WGS→GCJ)
    → /gps/fix (NavSatFix) + /gps/rtk_info (JSON String)
    → rosbridge → WebUI 高德地图
```

## 相关链接

- M1 SDK: https://github.com/zsibot/genisom_robot_sdk
- FAST-LIO: https://github.com/OmerMersin/FAST_LIO_GPU
- CoreUI: https://coreui.io

## License

MIT
