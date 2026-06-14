# 铜锤M1 SDK完整功能清单

基于 genisom_robot_sdk 的完整API分析

---

## 📋 SDK功能分类

### 1. 连接管理
| 功能 | API | 说明 |
|------|-----|------|
| 连接 | `Connect(ip, port, block, handler)` | WebSocket连接 |
| 断开 | `Disconnect(block, handler)` | 断开连接 |
| 获取控制权 | `TakeControl(timeout_ms)` | 独占控制 |
| 释放控制权 | `ReleaseControl(timeout_ms)` | 释放控制 |
| 连接状态 | `IsConnected()` | 检查连接 |

### 2. 基本姿态控制
| 功能 | API | 说明 | 状态 |
|------|-----|------|------|
| 站立 | `StandUp()` | 从任何姿态站立 | ✅ 已实现 |
| 卧倒 | `LieDown()` | 躺下（需先匍匐） | ✅ 已实现 |
| 匍匐 | `Crawl()` | 低姿态 | ✅ 已实现 |
| 锁定 | `Locked()` | 关节保持当前位置 | 🔧 待实现 |
| 急停 | `SoftEmergencyStop(on)` | 紧急停止 | ✅ 已实现 |

### 3. 特殊姿态
| 功能 | API | 说明 | 模式 |
|------|-----|------|------|
| 爬高台 | `Climb()` | 爬高台动作 | 通用模式 |
| 瘦身 | `Slim()` | 过窄门 | 通用模式 |
| 步态 | `Gait()` | 精细化步态 | 通用模式 |
| 挡鼠板 | `DSB()` | 过挡鼠板 | 通用模式 |
| 调头 | `ReverseHeadTail()` | 180度调头 | 任意模式 |

### 4. 运动控制 ⭐ 核心
| 功能 | API | 参数 | 说明 |
|------|-----|------|------|
| **移动** | `Move(left_right, forward_back, yaw, height)` | 百分比 [-1.0, 1.0] | **持续1秒，需重复发送** |
| 转向 | `Turn(direction)` | 0=恢复, 1=左, 2=右 | 仅原地模式 |
| 头部控制 | `ControlHead(left_right, up_down)` | 探头/抬头 | 仅原地模式 |
| 高低姿态 | `HighLowStance(stance)` | 调整站立高度 | 通用模式 |

### 5. 速度和模式
| 功能 | API | 参数 | 说明 |
|------|-----|------|------|
| 速度等级 | `SetSpeed(speed_level)` | 1=低, 2=中, 3=高 | 影响Move速度 |
| 模式切换 | `SetMode(mode)` | 1=通用, 2=原地, 3=登阶 | 运行模式 |

**速度映射**：
```
低速 (1):
  - forward/back: [-1.0, 1.0] → [-1.0, +1.0] m/s
  - left/right:   [-1.0, 1.0] → [-0.5, +0.5] m/s
  - yaw:          [-1.0, 1.0] → [-1.5, +1.5] rad/s

中速 (2):
  - forward/back: [-1.0, 1.0] → [-2.0, +2.0] m/s
  - left/right:   [-1.0, 1.0] → [-0.5, +0.5] m/s
  - yaw:          [-1.0, 1.0] → [-1.5, +1.5] rad/s

高速 (3):
  - forward/back: [-1.0, 1.0] → [-3.0, +3.0] m/s
  - left/right:   [-1.0, 1.0] → [-0.5, +0.5] m/s (低速时)
  - yaw:          [-1.0, 1.0] → [-1.5, +1.5] rad/s (低速时)
```

### 6. 灯光控制
| 功能 | API | 说明 |
|------|-----|------|
| 前补光灯 | `FrontLight(on)` | 手动控制 |
| 后补光灯 | `BackLight(on)` | 手动控制 |
| 自动补光 | `AutoModeLight(on)` | 自动模式 |

### 7. 数据上报配置
| 功能 | API | 说明 |
|------|-----|------|
| IMU配置 | `SetImuConfig(freq)` | 设置IMU上报频率 |
| 光照配置 | `SetLuxConfig(on)` | 光照强度上报 |
| 运动数据 | `SetMcConfig(on)` | 50Hz运动数据 |
| 速度上报 | `SetSpeedReportConfig(on, freq)` | 速度数据 |
| 关节状态 | `SetJointStateConfig(on)` | 关节状态 |

### 8. 数据回调 (IDataCallback)
| 回调 | 类型 | 频率 | 数据 |
|------|------|------|------|
| `OnMcData` | MotionData | 50Hz | 位置、姿态、速度 |
| `OnImuData` | ImuData | 可配 | IMU加速度、角速度 |
| `OnRobotStateData` | RobotState | 1Hz | 状态、电池、温度 |
| `OnSpeedData` | SpeedData | 可配 | 速度信息 |
| `OnJointStateData` | JointStateData | 可配 | 12个关节状态 |
| `OnLuxData` | LuxData | 1Hz | 光照强度 |
| `OnFaultData` | FaultDatas | 事件 | 故障信息 |
| `OnControlLost` | ControlLostInfo | 事件 | 控制权丢失 |
| `OnControlAvailable` | ControlAvailableInfo | 事件 | 控制权可用 |

### 9. 其他
| 功能 | API | 说明 |
|------|-----|------|
| 相机码率 | `UpdateCameraBitrate(bitrate)` | 调整相机码率 |

---

## 🎯 Web控制台需要实现的功能

### 优先级1（核心控制）
- ✅ **连接管理** - 连接/断开/状态显示
- ✅ **基本姿态** - 站立/匍匐/卧倒
- ✅ **急停** - 紧急停止按钮
- 🔧 **实时遥控** - WASD键盘 / 虚拟摇杆 → Move()
- 🔧 **速度切换** - 低/中/高速按钮

### 优先级2（状态监控）
- 🔧 **实时数据显示**
  - 位置 (x, y, z)
  - 姿态 (roll, pitch, yaw)
  - 速度 (vx, vy, wz)
  - 电池电量
  - 温度
  - 故障状态

### 优先级3（高级功能）
- 🔧 **特殊姿态** - 爬台/瘦身/挡鼠板
- 🔧 **灯光控制** - 前后补光灯
- 🔧 **模式切换** - 通用/原地/登阶
- 🔧 **头部控制** - 探头/抬头（原地模式）

### 优先级4（建图相关）
- 🔧 **3D可视化**
  - FAST-LIO点云地图
  - 机器人轨迹
  - 实时位置
- 🔧 **建图控制**
  - 开始/停止建图
  - 保存地图
  - 加载地图

---

## 📊 数据结构

### MotionData (50Hz)
```cpp
float quat[4];           // 姿态四元数 [w,x,y,z]
float v_world[3];        // 世界坐标速度 [x,y,z] m/s
float position[3];       // 世界坐标位置 [x,y,z] m
float omega_world[3];    // 世界坐标角速度 [x,y,z] rad/s
float v_body[3];         // 机体坐标速度
float omega_body[3];     // 机体坐标角速度
```

### RobotState (1Hz)
```cpp
BatteryData battery;     // 双电池数据
  - power1/power2        // 电量百分比
  - voltage1/voltage2    // 电压 V
  - current1/current2    // 电流 A
  - temperature1/temp2   // 温度
  - present1/present2    // 是否存在
```

### JointStateData
```cpp
JointState joints[12];   // 12个关节
  - position             // 位置
  - velocity             // 速度
  - torque               // 扭矩
```

---

## 🚀 实施计划

### Step 1: 完善Python SDK Bridge (30分钟)
**文件**: `m1_sdk_bridge_py/m1_sdk_bridge_node.py`

**需要添加**:
1. **cmd_vel → Move() 持续发送**
   ```python
   # 定时器20Hz发送Move命令
   # 如果cmd_vel超时500ms，发送(0,0,0)停止
   ```

2. **完整数据发布**
   ```python
   # /odom - 从MotionData
   # /joint_states - 从JointStateData
   # /battery_state - 从RobotState
   # /robot_diagnostics - 故障信息
   ```

3. **所有服务**
   ```python
   # /stand_up, /crawl, /lie_down ✅
   # /set_speed, /set_mode
   # /front_light, /back_light
   # /climb, /slim, /dsb, /gait
   ```

### Step 2: rosbridge + foxglove (10分钟)
```bash
sudo apt install ros-humble-rosbridge-server ros-humble-foxglove-bridge
```

### Step 3: Web前端开发 (2小时)
- React + roslib.js
- 虚拟摇杆
- 3D可视化 (Three.js / Foxglove)

---

**你想先做哪一步？我建议按顺序来：**
1. 先完善Python SDK Bridge（让所有功能可用）
2. 启动rosbridge
3. 开发Web前端

开始吗？
