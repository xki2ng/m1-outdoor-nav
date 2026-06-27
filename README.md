# M1 四足机器人户外导航系统

基于 ROS2 Humble 的 M1 四足机器人户外自主导航系统，包含 RTK GPS 定位、FAST-LIO 激光里程计、Web 远程控制面板。

## 硬件架构

```
M1 主控 (192.168.168.168)     Jetson Orin NX (192.168.168.100)
├── 运动控制 SDK :8081         ├── 六分 RTK GPS 驱动
├── Zenoh LiDAR 桥 :7447       ├── FAST-LIO 里程计
└── IMU / 电池 / 状态          ├── Nav2 导航栈
                               └── Web 控制面板 :8000
```

## 目录结构

```
m1_outdoor_nav/
├── src/                    # ROS2 功能包
│   └── m1_sdk_controller/  # M1 SDK 控制器节点
├── scripts/                # 启动脚本 & 桥接
│   ├── static_tfs.py       # 静态 TF 发布
│   ├── zenoh_lidar_bridge_np.py  # LiDAR/IMU Zenoh 桥接
│   ├── start_cartographer.sh     # Cartographer 启动
│   └── tunnel.sh           # SSH 反向隧道
├── config/                 # 配置文件
│   ├── m1_airy96_3d.lua    # Cartographer 配置
│   └── ...                 # FAST-LIO/Nav2 配置
├── webui/                  # Web 远程控制面板
│   ├── index.html          # 主页面 (高德地图)
│   └── vendor/             # 前端依赖
├── control_server.py       # 进程管理 & API 服务 :8001
├── auth_server.py          # 认证代理 (部署在公网)
├── path_recorder.py        # GPS 轨迹记录
└── docs/                   # 文档
```

## 快速开始

### 1. 启动机器人端服务

```bash
sudo systemctl start m1-control-server   # 主控服务 (8000/8001/9090)
```

### 2. 建立公网隧道（可选）

```bash
# 在本机执行，将 8001/9090 反向代理到公网服务器
bash scripts/tunnel.sh
```

### 3. 部署公网认证代理（可选）

```bash
# 在公网服务器上
scp auth_server.py admin@your-server:~/
scp -r webui/ admin@your-server:~/
ssh admin@your-server
python3 auth_server.py --port 8443
```

### 4. 访问 Web 控制面板

- **本机**: http://192.168.0.200:8000/
- **公网**: http://your-server-ip:8443/ (需要认证)

## 认证配置

修改 `auth_server.py` 中的 `AUTH_USER` 和 `AUTH_PASS` 变量。
修改 `scripts/tunnel.sh` 中的 `SSHPASS` 变量。

## 技术栈

- **OS**: Ubuntu 22.04 (Jetson Orin NX)
- **ROS2**: Humble, CycloneDDS, Domain 66
- **SLAM**: FAST-LIO, Cartographer
- **导航**: Nav2
- **地图**: 高德 JSAPI v2 (GCJ-02)
- **通信**: Zenoh (LiDAR), rosbridge (WebSocket)
- **定位**: 六分科技 RTK GPS (±2cm)

## 安全注意事项

- 所有密码/凭据已从代码中移除，用 `YOUR_*_HERE` 占位
- 部署前需修改 `auth_server.py` 和 `scripts/tunnel.sh` 中的凭据
- M1 安全规则：Stand → Crawl → LieDown，禁止 Stand → LieDown
