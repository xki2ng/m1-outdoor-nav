# 部署备忘录 — M1 户外导航项目

> 这是多次调试、故障排错和现场测试积累的关键知识。重装部署时务必过一遍。

## 安全准则

### 机器人状态转换
- **必须**: Stand → Crawl → LieDown
- **禁止**: Stand → LieDown（会损坏底盘结构件）
- **禁止**: LieDown 状态下发送速度指令
- **急停后恢复**: B1急停 > 10秒后自动恢复，或手动发送暂停解除

### 速度限制
- 默认速度: 25% 直行 + 25% 转向
- **中高速(linPct > 60%)禁止横移** — 防止高速侧翻
- 摇杆输出 = 摇杆值 × 速度条百分比，提供精细控制
- 低速(0.05-0.5 m/s)建议用步态(Gait)，高速(>0.5 m/s)用轮式(通用模式)

## 网络拓扑

```
┌── 192.168.0.0/24 (WiFi: Tenda_033696) ───┐
│                                            │
│  Jetson WiFi: 192.168.0.200 (固定IP)       │
│  ToDesk / SSH / WebUI 接入点               │
│                                            │
│  ┌─ Jetson 有线: 192.168.168.50 ──────────┐│
│  │  机器人内网 192.168.168.0/24           ││
│  │                                         ││
│  │  M1 主控:   192.168.168.168 (bot)      ││
│  │  NX 计算板:  192.168.168.100 (robot)    ││
│  │  LiDAR Zenoh: 192.168.144.144:8081     ││
│  └─────────────────────────────────────────┘│
└─────────────────────────────────────────────┘
```

### LiDAR Zenoh 路由
```bash
sudo ip route add 192.168.144.0/24 via 192.168.168.168
```
> 注意: 只订阅前雷达 (front_lidar)，同时订阅前后双雷达会导致带宽饱和、严重丢包。

## 关键密码

| 设备 | 地址 | 用户 | 密码 |
|------|------|------|------|
| M1 主控 | 192.168.168.168 | robot | bot |
| NX 计算板 | 192.168.168.100 | robot | 1 |
| NX sudo | 同上 | - | 1 |
| Jetson | 192.168.0.200 | nvidia | - |

## 六分 GPS/RTK 配置

### NX 计算板端
- 配置文件: `/ota/sixents_config.ini` (root权限)
- Launch: `/opt/runtime/robot_egg_launch.yaml`
- 环境: `source /opt/runtime/env.bash` (ROS_DOMAIN_ID=66, rmw_zenoh_cpp)
- SDK 认证: AK=3415840608, dev=V1P1-B3/A8D-KD
- 控制台: bss-user.sixents.com, 实例 254791763, 账号 xnmpsyh001
- SDK 端口 4401 (硬编码，非文档的 8002)

### 认证故障 (-301)
- 状态码 1205 → 不影响基础定位 (pos_type=2, 2-5m精度)
- 需联系智身/六分科技解决云差分激活
- `/sixents_config.ini` 中 `enable_crt=1` 需正确设置

### RTC 时钟漂移
NX 断电后时钟可能回退到 1970 或 2025-11-24，导致:
- robot-launcher 崩溃
- SDK 认证异常
- GPS 数据假死

修复:
```bash
sudo timedatectl set-ntp false
sudo date -s "2026-06-14 16:00:00"  # 替换为正确时间
sudo hwclock -w
sudo timedatectl set-ntp true
```

## 进程管理

### 主进程管理器
`control_server.py` 负责:
- 启动/停止/重启所有子服务
- **ROS2 topic 发布者计数**验证 (而非 pgrep，根除假阳性)
- 10秒健康检查自愈循环
- HTTP API: `/start`, `/stop`, `/status`, `/restart/<name>`

### 管理的服务
1. `m1_full_controller` — C++ 主控制器
2. `rosbridge_websocket` — :9090
3. `rtk_tcp_receiver_jetson` — RTK 接收
4. `gpsd_ros2_bridge` — GPSD 桥接
5. `foxglove_bridge` — :8765 (可选)

### systemd 用户服务
```bash
systemctl --user status m1-control-server.service
journalctl --user -u m1-control-server.service -f
```

### NX 端服务
```bash
# NX 计算板 (192.168.168.100)
systemctl --user status rtk-tcp-bridge.service
```

## 手柄映射

| 输入 | 轴 | 功能 | 备注 |
|------|-----|------|------|
| 左摇杆 Y | 轴1 | 前进/后退 | 前=-1, 后=+1 |
| 左摇杆 X | 轴0 | 横移 | 左=-1, 右=+1 |
| 右摇杆 X | 轴2 | 转向 | 左=-1, 右=+1 |
| B0 | - | 暂停/恢复 | |
| B1 | - | 急停 | 10秒后自动恢复 |
| B2 | - | 前灯 | |
| B3 | - | 后灯 | |

- 8% 死区防漂移
- 摇杆输出 × 速度条上限 = 实际指令值

## 坐标系统

### WGS-84 → GCJ-02 (火星坐标)
- 六分 GPS 输出: WGS-84
- 高德地图: GCJ-02
- **转换在 Jetson 端 rtk_tcp_receiver_jetson.py 中完成**
- 不转换会导致约 500m 偏移(向西)

### RTK 数据流
```
NX: sixents_gps_driver (domain 66, Zenoh)
  → rtk_tcp_bridge_nx.py (:9999, 30+字段 JSON)
  → Jetson: rtk_tcp_receiver_jetson.py (WGS→GCJ)
  → /gps/fix (sensor_msgs/NavSatFix)
  → /gps/rtk_info (std_msgs/String, JSON)
  → rosbridge → WebUI 地图
```

### WebUI 地图
- 默认 GPS 居中 (gpsCenterMode=true)
- 路径记录: 0.5m 间距阈值, CSV 导出含 WGS 坐标
- 过滤 GPS 静止漂移

## FAST-LIO 建图注意事项

### 启动命令
```bash
source /opt/ros/humble/setup.bash
source ~/m1_ws/install/setup.bash
ros2 launch fast_lio mapping_mid360.launch.py config_file:=/home/nvidia/m1_outdoor_nav/config/m1_fastlio.yaml
```

### 关键配置项
- `lid_topic: /livox/lidar`
- `imu_topic: /livox/imu`
- `lidar_type: 5` (RoboSense Airy96)
- `scan_line: 96`
- `extrinsic_T: [0.0, 0.0, 0.0]` (LiDAR 和 IMU 同位)
- `extrinsic_R: [1,0,0; 0,1,0; 0,0,1]` (identity, 需根据安装调整)
- `extrinsic_est_en: false`

### IMU 激励
- **机器人需运动 2-3 分钟** IMU 才能充分激励
- FAST-LIO 收敛前里程计会漂移，属正常现象
- 刚开始走动时 path 会跑偏，持续运动后收敛

### Zenoh 桥接
- 脚本: `scripts/zenoh_lidar_bridge.py`
- 发布话题: `/livox/lidar` (~6-8Hz), `/livox/imu` (~140Hz)
- LiDAR IMU 重力轴: Y 轴 (LiDAR 非标准安装方向)
- LiDAR 坐标系 → ROS 坐标系旋转: 待确定 (当前使用 identity)

### TF 树 (待定)
```
map → camera_init → body(=rslidar_head) → base_link
```
- `body` = `rslidar_head` = LiDAR 安装位置
- `base_link` = 机器人身体中心
- 当前所有变换为 identity，需根据 LiDAR 安装方向确定

### Foxglove 可视化
- 连接类型: **Foxglove WebSocket** (非 Rosbridge)
- 端口: 8765
- 显示帧: body / camera_init
- 空场景: 添加 3D 面板 → 订阅话题

## 无显示器远程桌面

```bash
# /etc/X11/xorg.conf
Section "Device"
    Driver      "nvidia"
    Option      "AllowEmptyInitialConfiguration" "true"
    Option      "ConnectedMonitor" "DFP-0"
EndSection
```

> 无需 DP 诱骗器。ToDesk 可正常抓取桌面。

## SDK 已知问题

1. **C++ 段错误**: SDK 回调有线程安全问题，Python wrapper 稳定
2. **车身高低无效果**: 客服确认 M1 无高度调节能力
3. **正膝模式不支持**: SDK 无此接口
4. **TOF 传感器**: SDK 不暴露，仅内部控制闭环使用
5. **停车/暂停语义**: 速度置零即可 (SDK 无显式 Stop 接口)

## 常见故障排查

| 现象 | 原因 | 解决 |
|------|------|------|
| WebUI 无响应 | controller 挂了 | control_server 自愈, 或手动 `systemctl --user restart` |
| GPS 坐标卡死 | NX 时钟漂移 | 修正 NX 时钟 (见上) |
| RTK 无数据 | NX 桥接崩溃 | 检查 NX: `systemctl --user status rtk-tcp-bridge` |
| LiDAR 无数据 | Zenoh 路由丢失 | `ip route add 192.168.144.0/24 via 192.168.168.168` |
| 手柄漂移 | 死区太小 | 阈值 8% 已设定, 检查手柄校准 |
| ToDesk 黑屏 | 无显示器 | 检查 `/etc/X11/xorg.conf` 中 ConnectedMonitor |
| rosbridge 启动慢 | 正常 | 单独 7 秒, 全栈 14 秒 |
| 坐标系偏移 | WGS→GCJ 未转换 | 确认 rtk_tcp_receiver_jetson.py 在线 |
| DDS 发现隔离 | domain 不匹配 | Jetson: domain 0 + Cyclone; NX: domain 66 + Zenoh |
| NX 桥接看不到数据 | domain/env 问题 | `source /opt/runtime/env.bash` |

## 重启后自动恢复清单

- ✅ m1-control-server.service (Jetson, systemd 用户服务)
- ✅ rtk-tcp-bridge.service (NX, systemd 用户服务)
- ✅ ToDesk (systemd 系统服务)
- ✅ Xorg headless config (xorg.conf)
- ✅ 固定 IP (192.168.0.200 WiFi, 192.168.168.50 有线)
- ❌ LiDAR Zenoh 路由 (需手动添加, 或加入启动脚本)
- ❌ FAST-LIO (需手动启动)
- ❌ Foxglove bridge (需手动启动)
