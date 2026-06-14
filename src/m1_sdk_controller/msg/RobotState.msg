# M1 机器人全状态
int32 motion_status         # MotionStatus 枚举值
int32 sport_mode            # SportMode 枚举值
int32 speed_level           # SpeedLevel 枚举值
float32 speed_line          # 前进速度 m/s
float32 speed_translation   # 横移速度 m/s
float32 speed_angle         # 旋转速度 rad/s
float32 mile_data           # 累计里程 m
int32 control_source        # 控制源 APP=1 SDK=2 OTHER=3
int32 head_direction        # 头部方向 HEAD=1 TAIL=2
float32 head_angle          # 头部角度
float32 battery_power1      # 电池1 电量 %
float32 battery_power2      # 电池2 电量 %
float32 battery_voltage1    # 电池1 电压 V
float32 battery_voltage2    # 电池2 电压 V
float32 battery_current1    # 电池1 电流 A
float32 battery_current2    # 电池2 电流 A
float32 battery_temp1       # 电池1 温度 °C
float32 battery_temp2       # 电池2 温度 °C
bool battery_present1       # 电池1 是否在位
bool battery_present2       # 电池2 是否在位
int32 front_fill_light      # 前灯 ON=1 OFF=2
int32 back_fill_light       # 后灯
int32 software_emergency_status  # 软急停 STOP=2 RECOVER=1
int32 hardware_emergency_status  # 硬急停
string[] joint_names        # 关节名
float32[] joint_temps       # 关节温度 °C
float32 cpu_temp            # Jetson CPU 温度 °C
