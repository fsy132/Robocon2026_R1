# 2026-07-05 Robot_Control_R1 main.cpp 整理记录

本文档用于说明当前 `Robot_Control_R1` 工程的下位机代码结构、CAN 电机分配、SBUS 遥控器通道、GPIO 继电器输出和常用参数修改位置。后期开新对话或交给队友维护时，可以先上传本文档，让协作者快速了解当前工程状态。

## 2026-07-05 模块拆分更新

当前已经把 `main.cpp` 中的主要运动控制逻辑拆到 `MDK-ARM/User/app`，调试参数集中放在 `User/app/robot_control_params.h`。

| 路径 | 作用 |
| --- | --- |
| `User/app/robot_control_params.h` | 底盘、升降台、龙门架、吸夹、夹爪总成、备用机械臂和 PID 的主要调试参数 |
| `User/app/chassis_control.*` | 底盘四轮运动学、速度低通、目标角同步 |
| `User/app/sbus_motion.*` | SBUS 动作分发、CH10 使能/失能、备用机械臂目标管理 |
| `User/app/lift_control.*` | 升降台 `motor5/motor6` 手动速度积分和限幅 |
| `User/app/lift_extend_control.*` | CAN2 0x205 龙门架平动两点控制 |
| `User/app/suction_claw_control.*` | CAN2 0x203/0x204 吸夹翻转和 CH6 继电器 |
| `User/app/claw_assembly_control.*` | CH7 夹爪总成状态机，控制 CAN1 0x205/0x206 和 PD14 |

`main.cpp` 现在主要保留 HAL 初始化、串口/CAN 回调、PID 初始化、电机对象绑定、模块初始化、主循环调度和少量兼容旧调参接口的薄包装函数。

## 当前工程结构

当前工程已经拆出 `User/app` 模块。主循环和硬件回调仍在 `Core/Src/main.cpp`，SBUS 解析和通道映射放在 `User/sbus`，各机构控制放在 `User/app`。

| 路径 | 作用 |
| --- | --- |
| `Core/Src/main.cpp` | HAL 初始化、SBUS 接收调度入口、CAN 回调、PID 初始化、模块初始化、2ms 主循环和 CAN 周期发送 |
| `User/sbus/sbus.cpp` | SBUS 25 字节帧解析，更新 `SBUS_CH.CH1~CH16` |
| `User/sbus/sbus_control.cpp` | 将 SBUS 原始值映射成控制量 `G_SbusValue` |
| `User/sbus/sbus_control.h` | 处理后的 SBUS 控制量结构体 |
| `User/wheel_chassis/dvc_motor.*` | C620/C610 电机类和 PID 控制 |
| `User/wheel_chassis/drv_can.*` | CAN 管理对象和发送封装 |
| `User/wheel_chassis/alg_pid.*` | PID 算法 |
| `Core/Src/gpio.c` | GPIO 初始化，包含 PD13/PD14/PD15/PH10 继电器输出 |
| `Core/Src/usart.c` | USART1 SBUS、USART2 调试、UART7 陀螺仪、UART8 红外/预留串口 |

## 工程定位

```text
工程目录：
  D:\Robocon\Robot_Control_R1_hongwai\Robot_Control_R1\MDK-ARM

Keil 工程：
  Robot_Control_R1.uvprojx

核心文件：
  Core/Src/main.cpp

工具链：
  Keil + STM32CubeMX + STM32 HAL

主控板：
  大疆 A 板 / STM32F427

遥控器：
  富斯 ST16

接收机：
  富斯 SR8

主控入口：
  USART1 接 SBUS

辅助调试：
  USART2 115200，当前 SBUS/gyro 调试发送语句默认注释
```

## main.cpp 当前职责

`main.cpp` 目前主要保留：

1. HAL 初始化和 `main()` 主循环。
2. USART1 SBUS 单字节接收、帧同步和解析入口。
3. CAN1/CAN2 电机反馈回调。
4. 底盘四个 3508 万向轮控制。
5. 升降台两个 3508 控制。
6. CAN2 0x205 龙门架平动伸缩控制。
7. CAN2 0x203/0x204 吸夹装置翻转控制。
8. CAN1 0x205/0x206 夹爪总成伸缩和翻转状态机。
9. PD13/PD14/PD15/PH10 继电器输出。
10. 备用机械臂相关预留逻辑。
11. UART7 陀螺仪、UART8 红外/预留串口相关接收框架。
12. 电机 PID 初始化、CAN 初始化、2ms 周期 PID 计算和 CAN 发送。

## main() 调度节奏

主循环中每隔约 2ms 执行一次核心控制：

```text
检查 SBUS 是否有新帧
  -> Sbus_Update()
  -> SbusControl_ProcessData()

2ms 周期：
  -> execute_sbus_motion_commands()
  -> 各电机 TIM_PID_PeriodElapsedCallback()
  -> TIM_CAN_PeriodElapsedCallback()
```

`execute_sbus_motion_commands()` 是遥控器控制的主要入口。

## CAN1 电机分配

CAN1 负责底盘四个 3508 和夹爪总成两个 2006。当前不使用达妙电机。

| 对象 | CAN ID | 电机/电调 | 用途 | 控制方式 |
| --- | --- | --- | --- | --- |
| `motor1` | `0x201` | M3508 + C620 | 底盘左前 | 角度闭环 |
| `motor2` | `0x202` | M3508 + C620 | 底盘左后 | 角度闭环 |
| `motor3` | `0x203` | M3508 + C620 | 底盘右后 | 角度闭环 |
| `motor4` | `0x204` | M3508 + C620 | 底盘右前 | 角度闭环 |
| `claw_extend_motor` | `0x205` | M2006 + C610 | CH7 夹爪伸缩 | 角度闭环 |
| `claw_flip_motor` | `0x206` | M2006 + C610 | CH7 夹爪翻转 | 角度闭环 |

CAN1 回调入口：

```text
CAN1_Call_Back()
```

CAN1 初始化入口：

```text
motor_can_init()
```

## CAN2 电机分配

CAN2 负责升降台、龙门架平动伸缩和吸夹翻转。当前不使用达妙电机。

| 对象 | CAN ID | 电机/电调 | 用途 | 控制方式 |
| --- | --- | --- | --- | --- |
| `motor5` | `0x201` | M3508 + C620 | 升降台左侧电机 | 角度闭环 |
| `motor6` | `0x202` | M3508 + C620 | 升降台右侧电机 | 角度闭环 |
| `suction_claw_left_motor` | `0x203` | M3508 + C620 | 吸夹翻转左电机 | 角度闭环 |
| `suction_claw_right_motor` | `0x204` | M3508 + C620 | 吸夹翻转右电机 | 角度闭环，和 0x203 反向 |
| `lift_extend_motor` | `0x205` | M3508 + C620 | 龙门架平动伸缩 | 角度闭环 |

CAN2 回调入口：

```text
CAN2_Call_Back()
```

CAN2 初始化入口：

```text
motor_can_init()
```

## GPIO 继电器分配

这些 GPIO 都是高电平触发继电器。`MX_GPIO_Init()` 中当前配置为推挽输出，PD13/PD14/PD15/PH10 为上拉输出，初始输出低电平。

| 引脚 | 当前用途 | 控制通道 | 逻辑 |
| --- | --- | --- | --- |
| `PD13` | CH7 高档第三步输出 | CH7 | 翻转并等待 1 秒后拉高；离开高档或 SBUS 断联拉低 |
| `PD14` | CH7 夹爪总成夹取继电器 | CH7 | CH7 到夹住/收回阶段时拉高，回到打开阶段拉低 |
| `PD15` | 吸夹装置吸盘继电器 | CH6 | CH6 中档/高档拉高，默认档拉低 |
| `PH10` | 吸夹装置夹爪继电器 | CH6 | CH6 高档拉高，默认档/中档拉低 |

CH6 当前三档含义：

```text
CH6 = 1792，拨到最上面，默认档:
  吸盘和夹爪都不工作，PD15=0，PH10=0。

CH6 = 992，中档:
  只打开吸盘，PD15=1，PH10=0。

CH6 = 192，拨到最下面，高档:
  吸盘工作，同时夹爪闭合，PD15=1，PH10=1。
```

## USART 分配

| 串口 | 当前配置 | 用途 |
| --- | --- | --- | --- |
| `USART1` | 100000, 9B, Even, 2 stop | SBUS 遥控器输入 |
| `USART2` | 115200, 8N1 | 调试输出，当前主要发送语句已注释 |
| `UART7` | 9600, 8N1 | 陀螺仪接收框架 |
| `UART8` | 115200, 8N1 | 串口红外学习/发射模块 |

注意：SBUS 使用 8E2 风格数据，但 STM32 HAL 开偶校验时通常配置为 `UART_WORDLENGTH_9B + UART_PARITY_EVEN`，这里不要被 CubeMX 回滚成 8B。

## UART8 红外学习模块

当前已换成串口红外学习/发射模块，不再是 ASC60K 串口透明传输。A 板通过 UART8 给模块发送协议命令，由模块发射已经学习好的内部码。实测模块在 `115200, 8N1` 下有回应，因此 UART8 和串口助手均使用 `115200, 8N1`。接线为主板 UART8 TX 接模块 RXD，主板 UART8 RX 接模块 TXD，GND 共地，模块使用 5V 供电。

当前 KEY 按键发送的是内部码发射命令：

```cpp
#define RC_IR8_ROLE                    RC_IR8_ROLE_TX
#define RC_IR8_KEY1_ACTIVE_HIGH        1U
#define RC_IR8_KEY2_ACTIVE_HIGH        1U
#define RC_IR8_KEY3_ACTIVE_HIGH        1U
#define RC_IR8_KEY4_ENABLED            0U
#define RC_IR8_KEY4_ACTIVE_HIGH        0U
#define RC_IR8_KEY_HIGH_THRESHOLD      1400U
#define RC_IR8_KEY_LOW_THRESHOLD       1200U
#define RC_IR8_TX_PERIOD_MS            500U
#define RC_IR8_FRAME_HEAD              0x68U
#define RC_IR8_FRAME_LEN_INTERNAL_L    0x08U
#define RC_IR8_FRAME_LEN_INTERNAL_H    0x00U
#define RC_IR8_FRAME_MARK              0xFFU
#define RC_IR8_CMD_INTERNAL_SEND       0x12U
#define RC_IR8_FRAME_TAIL              0x16U
#define RC_IR8_KEY1_CODE               0x00U
#define RC_IR8_KEY2_CODE               0x01U
#define RC_IR8_KEY3_CODE               0x02U
#define RC_IR8_KEY4_CODE               0x03U
```

KEY 映射：

| 遥控器按键 | SBUS 通道 | 模块内部码组 | 发送命令 |
| --- | --- | --- | --- |
| 未按键 | - | - | 不发送命令 |
| `KEY1` | CH13 | 第 1 组 | `68 08 00 FF 12 00 11 16` |
| `KEY2` | CH12 | 第 2 组 | `68 08 00 FF 12 01 12 16` |
| `KEY3` | CH15 | 第 3 组 | `68 08 00 FF 12 02 13 16` |
| `KEY4` | CH14 | 当前停用 | 不发送命令 |

发送逻辑是按住哪个 KEY，就每 `500ms` 重发一次对应内部码发射命令；未按键时不发送命令。当前只使用 KEY1~KEY3；KEY4/CH14 已停用，不再触发红外发送。使用前需要先让红外学习模块把要发射的红外码学习到内部码第 1~3 组。

如果用 USB-TTL 直连红外模块做串口调试，串口助手设置为 `115200` 波特率、`8` 数据位、`None` 校验、`1` 停止位，并选择 HEX 显示。直接发送 `68 08 00 FF 12 01 12 16` 应触发内部码第 2 组发射。

学习流程：

1. 用 USB-TTL 连接真正要安装到 A 板上的红外学习模块：USB-TTL TXD 接模块 RXD，USB-TTL RXD 接模块 TXD，GND 共地，模块接 5V。
2. 串口助手设置 `115200, 8N1, HEX`。
3. 发送对应组的学习命令。
4. 立刻用原红外遥控器对准模块接收头，按下要学习的按键。
5. 学习完成后，发送对应组的发射命令测试。

| 模块内部码组 | 学习命令 | 发射测试命令 |
| --- | --- | --- |
| 第 1 组 | `68 08 00 FF 10 00 0F 16` | `68 08 00 FF 12 00 11 16` |
| 第 2 组 | `68 08 00 FF 10 01 10 16` | `68 08 00 FF 12 01 12 16` |
| 第 3 组 | `68 08 00 FF 10 02 11 16` | `68 08 00 FF 12 02 13 16` |
| 第 4 组 | `68 08 00 FF 10 03 12 16` | `68 08 00 FF 12 03 14 16` |

## SBUS 通道表

SBUS 原始范围按当前代码约定：

```text
最小值：192
中位值：992
最大值：1792
```

当前主要通道：

| 通道 | 用途 | 代码位置 |
| --- | --- | --- |
| CH1 | 底盘左右平移 `Vy` | `SbusControl_ProcessData()` |
| CH2 | 底盘前后平移 `Vx` | `SbusControl_ProcessData()` |
| CH3 | 升降台手动速度 | `LiftPercent` |
| CH4 | 底盘旋转 `W` | `SbusControl_ProcessData()` |
| CH5 | 吸夹翻转开关 | `Arm_Axis4` |
| CH6 | 吸盘/夹爪继电器三档 | `SuctionClawControl_UpdateRelay()` |
| CH7 | 夹爪总成状态机 | `ClawAssemblyControl_Update()` |
| CH8 | CAN1 0x205 缩回请求 | `get_ch8_retract_request()` |
| CH9 | 龙门架平动两点 | `Arm_Axis3` |
| CH10 | 整车使能 | `Aux2` |
| CH11 | CH5 吸夹翻转角度微调 | `Arm_Axis5` |
| CH12 | 红外发送 `KEY2` | `IR8_UpdateKeyTx()` |
| CH13 | 红外发送 `KEY1` | `IR8_UpdateKeyTx()` |
| CH14 | 红外发送 `KEY4` | `IR8_UpdateKeyTx()` |
| CH15 | 红外发送 `KEY3` | `IR8_UpdateKeyTx()` |
| CH16 | CH7 夹爪翻转 0x206 角度微调 | `Arm_Axis6` |

断连保护：

```text
SBUS_CH.ConnectState = 0 时：
  Vx/Vy/W 清零
  LiftPercent 清零
  Arm_Axis3/4/5 清零
  Aux2 = -100，等效 CH10 失能
```

## CH10 整车使能

CH10 通过 `Aux2` 映射到 `-100~100`。当前主控判断为：

```cpp
if (G_SbusValue.Aux2 >= -50.0f)
{
    // 底盘、升降台、龙门架平动、吸夹翻转进入控制
}
else
{
    // 底盘刹停，目标同步到当前位置，防止重新使能时突跳
}
```

也就是说，CH10 在最低档附近为失能，拨离最低档后进入使能。

注意：CH6、CH7、CH8 的继电器/夹爪总成逻辑是在 CH10 判断前执行的，当前不完全受 CH10 限制；CH8 现在只作为 CAN1 0x205 缩回请求。

## 底盘控制

底盘调试参数主要分三层：

```text
遥控器原始值 -> SBUS 百分比指令 -> 底盘目标轮速 -> 电机 PID
```

### 1. 公共调试参数

位置：`User/app/robot_control_params.h`

```cpp
#define RC_MAX_WHEEL_SPEED        15.0f
#define RC_CHASSIS_CONTROL_DT     0.002f
#define RC_CHASSIS_STOP_DEADZONE  0.01f
#define RC_CHASSIS_FILTER_ALPHA   0.12f
#define RC_CHASSIS_K              0.25f
#define RC_CHASSIS_FINE_STICK_RATIO 0.50f
#define RC_CHASSIS_FINE_SPEED_RATIO 0.25f
#define RC_CHASSIS_ANGLE_KP       8.0f
#define RC_CHASSIS_OMEGA_KP       1500.0f
#define RC_CHASSIS_OMEGA_KI       700.0f
#define RC_CHASSIS_OMEGA_I_OUT_MAX 2000.0f
#define RC_CHASSIS_OMEGA_OUT_MAX  8000.0f
```

含义：

| 参数 | 当前值 | 作用 | 调试方向 |
| --- | --- | --- | --- |
| `RC_MAX_WHEEL_SPEED` | `15.0f` | 单轮最大目标速度，单位 rad/s | 整车太快/太猛就减小；速度不够就增大 |
| `RC_CHASSIS_CONTROL_DT` | `0.002f` | 底盘控制周期，2ms | 需要和主循环/控制调用周期一致 |
| `RC_CHASSIS_STOP_DEADZONE` | `0.01f` | 底盘目标速度接近 0 时进入锁死保持 | 抖动可适当增大，回中不灵敏可适当减小 |
| `RC_CHASSIS_FILTER_ALPHA` | `0.12f` | 一阶低通系数 | 越小越柔，越大响应越快 |
| `RC_CHASSIS_K` | `0.25f` | 旋转分配系数 | 原地旋转太弱就增大，太猛就减小 |
| `RC_CHASSIS_FINE_STICK_RATIO` | `0.50f` | 摇杆前 50% 行程作为精细区 | 想精细区更大就增大，想更早进入快速区就减小 |
| `RC_CHASSIS_FINE_SPEED_RATIO` | `0.25f` | 精细区末端只输出 25% 速度 | 精细区太慢就增大，太快就减小 |
| `RC_CHASSIS_ANGLE_KP` | `8.0f` | 底盘角度环 P | 越大锁车越硬，过大可能抖动 |
| `RC_CHASSIS_OMEGA_KP` | `1500.0f` | 底盘速度环 P | 越大越有力，过大可能发抖 |
| `RC_CHASSIS_OMEGA_KI` | `700.0f` | 底盘速度环 I | 持续抗负载能力，过大可能发热 |
| `RC_CHASSIS_OMEGA_OUT_MAX` | `8000.0f` | C620 电流命令限幅 | 越大越硬，电机/电调更热 |

### 2. 遥控器到速度指令

位置：`User/sbus/sbus_control.cpp`

摇杆映射：

```text
CH2 -> Vx，前后
CH1 -> Vy，左右
CH4 -> W，旋转
```

SBUS 原始值范围：

```text
SBUS_RAW_MIN = 192
SBUS_RAW_MID = 992
SBUS_RAW_MAX = 1792
CTRL_RANGE_MAX = 100.0f
```

摇杆先映射到 `-100~100`，再经过两段曲线：

```text
0% ~ 50% 摇杆行程：
  只输出 0% ~ 25% 速度，用于缓慢稳定移动和精细对准。

50% ~ 100% 摇杆行程：
  从 25% 速度快速爬升到 100% 速度，用于快速移动。
```

底盘摇杆百分比死区：

```cpp
if (fabs(mapped_vx) < 8.0f) mapped_vx = 0.0f;
if (fabs(mapped_vy) < 8.0f) mapped_vy = 0.0f;
if (fabs(mapped_w)  < 8.0f) mapped_w  = 0.0f;
```

位置：`User/app/sbus_motion.cpp`

百分比指令换算成底盘速度：

```cpp
target_vx_raw = -(G_SbusValue.Vx / 100.0f) * RC_MAX_WHEEL_SPEED;
target_vy_raw =  (G_SbusValue.Vy / 100.0f) * RC_MAX_WHEEL_SPEED;
target_w_raw  =  (G_SbusValue.W  / 100.0f) * RC_MAX_WHEEL_SPEED;
```

旋转还有一层死区：

```cpp
const float w_deadzone = 3.0f;
```

CH10 使能：

```text
G_SbusValue.Aux2 >= -50.0f：
  底盘允许运动

G_SbusValue.Aux2 < -50.0f：
  底盘目标同步到当前位置，整车失能
```

### 3. 四轮运动学和限幅

位置：`User/app/chassis_control.cpp`

四轮实际布置：

```text
motor1 = 左前
motor2 = 左后
motor3 = 右后
motor4 = 右前
```

四轮目标分配：

```cpp
target_FL = -vx_f + vy_f + w_f * K;
target_FR =  vx_f + vy_f + w_f * K;
target_RL = -vx_f - vy_f + w_f * K;
target_RR =  vx_f - vy_f + w_f * K;
```

其中 `K = RC_CHASSIS_K`。

如果任意轮超过 `RC_MAX_WHEEL_SPEED`，四个轮速会按比例整体缩放：

```text
最大轮速 > RC_MAX_WHEEL_SPEED：
  四轮目标按最大轮速比例缩小
```

目标角累加后写入：

```cpp
motor1 -> target_FL
motor4 -> target_FR
motor2 -> target_RL
motor3 -> target_RR
```

摇杆回中且 CH10 仍使能时，底盘不再同步当前位置，而是保持最后一次 `chassis_target_angle[]` 并持续下发给四个轮子：

```text
vx/vy/w 都低于 RC_CHASSIS_STOP_DEADZONE：
  vx_f/vy_f/w_f 清零
  四轮目标角保持不变
  角度闭环持续锁住底盘
```

### 4. 底盘 PID

位置：`Core/Src/main.cpp`，`motor_pid_init()`。

当前底盘四个 M3508 使用同一组 PID：

```cpp
motor1~motor4.PID_Angle:
  Kp = RC_CHASSIS_ANGLE_KP = 8.0f
  Ki = 0.0f
  Kd = 0.0f
  输出限幅 = RC_MAX_WHEEL_SPEED
  dt = RC_CHASSIS_CONTROL_DT

motor1~motor4.PID_Omega:
  Kp = RC_CHASSIS_OMEGA_KP = 1500.0f
  Ki = RC_CHASSIS_OMEGA_KI = 700.0f
  Kd = 0.0f
  积分限幅 = RC_CHASSIS_OMEGA_I_OUT_MAX = 2000.0f
  输出限幅 = RC_CHASSIS_OMEGA_OUT_MAX = 8000.0f
  dt = RC_CHASSIS_CONTROL_DT
```

### 5. 常见现象和优先调参

启动太猛、轻推就窜：

```text
1. 减小 RC_MAX_WHEEL_SPEED
2. 减小 RC_CHASSIS_FILTER_ALPHA
3. 增大摇杆死区 8.0f
4. 减小 PID_Angle Kp
```

响应太慢、跟手差：

```text
1. 增大 RC_CHASSIS_FILTER_ALPHA
2. 适当增大 RC_MAX_WHEEL_SPEED
3. 适当增大 PID_Angle Kp
```

原地旋转太弱/太猛：

```text
1. 调 RC_CHASSIS_K
2. 调 target_w_raw 前的 W 比例
3. 检查 w_deadzone = 3.0f 是否过大
```

松杆后仍抖动或慢慢爬：

```text
1. 增大摇杆死区 8.0f
2. 增大 RC_CHASSIS_STOP_DEADZONE
3. 检查 SBUS 中位是否接近 992
```

如果底盘方向异常，优先检查：

```text
1. motor1~motor4 的 CAN ID 是否和实际位置一致。
2. CH1/CH2/CH4 映射方向是否符合遥控器习惯。
3. target_vx_raw 前面的负号是否符合前后方向。
4. ChassisControl_Move() 的四轮运动学符号。
5. RC_MAX_WHEEL_SPEED、PID 参数和 RC_CHASSIS_FILTER_ALPHA 是否过大。
```

## 升降台控制

升降台由 CAN2 的 `motor5/motor6` 控制。

```text
motor5 = 升降台左侧电机，CAN2 0x201
motor6 = 升降台右侧电机，CAN2 0x202
```

当前 CH3 逻辑：

```text
CH3 中位：
  升降台保持当前位置。

CH3 值变大：
  升降台上升。

CH3 值变小：
  升降台下降。
```

核心代码：

```cpp
lift_target_rad -= (G_SbusValue.LiftPercent / 100.0f) * lift_manual_speed * CHASSIS_CONTROL_DT;
motor5.Set_Target_Angle(-lift_target_rad);
motor6.Set_Target_Angle(lift_target_rad);
```

限制参数：

```cpp
#define LIFT_MAX_ANGLE (10.0f * PI)
float lift_manual_speed = 5.0f;
```

`10.0f * PI` 表示输出轴约 5 圈行程。后续如果加重物导致举不起来，优先检查机械传动、供电、电调电流限制，再适当调大升降台 PID 或减小速度指令。

## CH9 龙门架平动伸缩

龙门架平动伸缩电机：

```text
lift_extend_motor
CAN2 0x205
M3508 + C620
```

当前 CH9 两点逻辑：

```text
上电固定起点 -> 自动正转 2 圈，到 CH9=192 对应的伸出固定点。
CH9=192 或 992 -> 保持伸出固定点。
CH9=1792 -> 从伸出固定点反转 3 圈。
```

核心参数：

```cpp
const float lift_extend_direction = 1.0f;
const float lift_extend_home_to_fixed_angle = 2.0f * 2.0f * PI;
const float lift_extend_retract_angle = 3.0f * 2.0f * PI;
```

如果实际方向反了，修改：

```cpp
const float lift_extend_direction = -1.0f;
```

注意：龙门架平动目标更新在 CH10 使能分支内，CH10 失能时目标会同步到当前位置。

## CH5 + CH11 吸夹翻转

吸夹翻转电机：

```text
suction_claw_left_motor  = CAN2 0x203
suction_claw_right_motor = CAN2 0x204
两个电机目标方向相反
```

CH5 负责基础翻转：

```cpp
const float suction_claw_flip_angle = (110.0f / 360.0f) * 2.0f * PI;
```

也就是 CH5 使能后基础翻转 110 度。

CH11 负责做位置型微调，并且不需要 CH5 或 CH10 作为使能条件；只要 SBUS 正常，上电初始化后就可以微调：

```cpp
#define RC_SUCTION_CLAW_FINE_DIRECTION   -1.0f
#define RC_SUCTION_CLAW_FINE_LIMIT       ((30.0f / 180.0f) * PI)
```

逻辑：

```text
CH5 未使能：
  目标角 = 翻转原点 + CH11 旋钮位置对应的微调角。

CH5 使能：
  目标角 = 110 度基础角 + CH11 旋钮位置对应的微调角。

CH10 失能但 SBUS 正常：
  CH5 基础翻转不执行，CH11 仍可在翻转原点附近微调。

SBUS 断联：
  不再响应 CH11，目标同步到当前位置。

CH11 中位：
  微调角为 0。

CH11 从中位正向旋转：
  按旋钮偏离中位的比例正向微调。

CH11 从中位反向旋转：
  按旋钮偏离中位的比例反向微调。

CH11 微调限幅：
  满量程对应 ±30 度，旋钮转多少，微调角度就跟着转多少。

CH11 微调方向：
  当前 `RC_SUCTION_CLAW_FINE_DIRECTION = -1.0f`，如果方向又反了，改成 `1.0f`。
```

## CH6 吸盘/夹爪继电器

CH6 直接控制 PD15 和 PH10，不通过 `G_SbusValue.Arm_Axis3`。

```text
PD15 = 吸盘继电器
PH10 = 吸夹装置夹爪继电器
```

当前逻辑：

```text
CH6=1792，拨到最上面，默认档:
  PD15=0，PH10=0，吸盘和夹爪都不工作。

CH6=992，中档:
  PD15=1，PH10=0，只打开吸盘。

CH6=192，拨到最下面，高档:
  PD15=1，PH10=1，吸盘工作，同时夹爪闭合。
```

当前代码用两个原始值阈值划分三档：

```text
raw_ch6 >= 1400:
  最上方默认档，PD15=0，PH10=0。

600 < raw_ch6 < 1400:
  中档，PD15=1，PH10=0。

raw_ch6 <= 600:
  最下方高档，PD15=1，PH10=1。
```

断连时：

```text
PD15=0
PH10=0
```

## CH7 夹爪总成状态机

CH7 控制 CAN1 0x205、CAN1 0x206 和 PD14。

```text
claw_extend_motor = CAN1 0x205，夹爪伸缩
claw_flip_motor   = CAN1 0x206，夹爪翻转
PD14              = 夹爪闭合继电器
```

CH7 三档：

```text
CH7=192:
  夹爪松开，伸出状态，翻转回原位。

CH7=992:
  夹爪闭合，伸出状态，翻转回原位。

CH7=1792:
  夹爪保持闭合，先翻转，再延时，然后保持 0x206 翻转位。
  进入第三步后 PD13 拉高。
  0x205 自动缩回一部分；剩余缩回由 CH8 单独控制。
```

当前关键参数：

```cpp
#define RC_CLAW_EXTEND_DIRECTION     -1.0f
#define RC_CLAW_FLIP_DIRECTION        1.0f
#define RC_CLAW_EXTEND_ANGLE          (2.2f * 2.0f * PI)
#define RC_CLAW_FLIP_ANGLE            (0.3f * 2.0f * PI)
#define RC_CLAW_EXTEND_AUTO_RETRACT_RATIO 0.50f
#define RC_CLAW_EXTEND_SLOW_SPEED     7.0f
#define RC_CLAW_EXTEND_OMEGA_KP       4000.0f
#define RC_CLAW_EXTEND_OMEGA_KI       500.0f
#define RC_CLAW_EXTEND_OMEGA_I_OUT_MAX 10000.0f
#define RC_CLAW_EXTEND_OMEGA_OUT_MAX  10000.0f
#define RC_CLAW_FLIP_FINE_DIRECTION   1.0f
#define RC_CLAW_FLIP_FINE_LIMIT       ((60.0f / 180.0f) * PI)
#define RC_CLAW_FLIP_SLOW_SPEED       2.0f
#define RC_CLAW_FLIP_OMEGA_KP         5000.0f
#define RC_CLAW_FLIP_OMEGA_KI         500.0f
#define RC_CLAW_FLIP_OMEGA_I_OUT_MAX  10000.0f
#define RC_CLAW_FLIP_OMEGA_OUT_MAX    10000.0f
#define RC_CLAW_HIGH_FLIP_WAIT_MS     1000U
```

CAN1 0x205 伸缩电机使用慢速大力配置：

```text
RC_CLAW_EXTEND_SLOW_SPEED:
  角度环输出限幅，也就是 0x205 的目标速度上限；当前为 7.0 rad/s，数值越小越慢。

RC_CLAW_EXTEND_AUTO_RETRACT_RATIO:
  CH7 高档第三步自动缩回比例；当前为 0.50，也就是先自动缩回一半，剩下由 CH8 决定。

RC_CLAW_EXTEND_OMEGA_OUT_MAX:
  速度环输出限幅，也就是 C610 电流命令上限；当前为 10000，按最大电流命令使用。

RC_CLAW_EXTEND_TIMEOUT_MS:
  当前为 7000 ms。因为 0x205 行程为 2.2 圈，慢速后需要更长超时时间。
```

CH16 微调逻辑：

```text
CH16 旋钮中位：
  0x206 使用基础翻转角 RC_CLAW_FLIP_ANGLE。

CH16 正向偏离中位：
  在当前翻转目标上增加微调角。

CH16 反向偏离中位：
  在当前翻转目标上减少微调角。
```

CH16 微调不需要 CH7 作为使能判断。上电初始化后，只要 SBUS 正常，CH16 就会叠加到 0x206 当前状态的基础目标上：

```text
CH7 打开/夹住：
  0x206 目标 = 翻转原位 + CH16 微调角。

CH7 高档/收回：
  0x206 目标 = 翻转位 + CH16 微调角。
```

CH16 只影响 0x206 翻转电机，不影响 0x205 伸缩。

CH8 只控制 CAN1 0x205 缩回请求：

```text
CH8 <= 1192 或 SBUS 断联：
  CH7 高档第三步时，0x205 保持在自动缩回后的部分缩回位置。

CH8 > 1192 且 SBUS 正常：
  如果 CH7 已处于高档/收回档保持状态，0x205 继续缩回到完全缩回位。
  0x206 继续保持翻转位 + CH16 微调角。

PD13 不由 CH8 控制；它由 CH7 高档第三步控制。
```

CH7 置于高档/收回时，0x206 使用慢速大力配置：

```text
RC_CLAW_FLIP_SLOW_SPEED:
  角度环输出限幅，也就是 0x206 的目标速度上限；当前为 2.0 rad/s，数值越小越慢。

RC_CLAW_FLIP_OMEGA_OUT_MAX:
  速度环输出限幅，也就是 C610 电流命令上限；当前为 10000，按最大电流命令使用。

RC_CLAW_FLIP_OMEGA_KP / RC_CLAW_FLIP_OMEGA_KI:
  提高带载和顶住时的出力能力，当前用于让 0x206 慢速动作但力气尽量打满。
```

如果 0x205 伸缩方向反了，修改：

```cpp
#define RC_CLAW_EXTEND_DIRECTION 1.0f
```

如果 0x206 翻转方向反了，修改：

```cpp
#define RC_CLAW_FLIP_DIRECTION -1.0f
```

如果 CH16 微调方向反了，修改：

```cpp
#define RC_CLAW_FLIP_FINE_DIRECTION -1.0f
```

## CH8 控制 0x205 缩回

CH8 现在只作为 CAN1 0x205 的缩回请求，不控制 PD13。

```text
CH8 > 1192 且 SBUS 正常：
  0x205 从部分缩回位置继续缩回到完全缩回位

否则：
  CH7 高档第三步时，0x205 保持在部分缩回位置
```

PD13 由 CH7 高档第三步控制：翻转完成并等待 1 秒后拉高。

## PID 参数位置

PID 初始化集中在 `motor_pid_init()`。

### 底盘 PID

```cpp
motor1~motor4.PID_Angle:
  Kp = RC_CHASSIS_ANGLE_KP = 8.0f
  Ki = 0.0f
  Kd = 0.0f
  输出限幅 = RC_MAX_WHEEL_SPEED
  dt = RC_CHASSIS_CONTROL_DT

motor1~motor4.PID_Omega:
  Kp = RC_CHASSIS_OMEGA_KP = 1500.0f
  Ki = RC_CHASSIS_OMEGA_KI = 700.0f
  Kd = 0.0f
  积分限幅 = RC_CHASSIS_OMEGA_I_OUT_MAX = 2000.0f
  输出限幅 = RC_CHASSIS_OMEGA_OUT_MAX = 8000.0f
  dt = RC_CHASSIS_CONTROL_DT
```

底盘最大轮速：

```cpp
#define RC_MAX_WHEEL_SPEED 15.0f
```

启动太猛时，优先调：

```text
1. RC_MAX_WHEEL_SPEED
2. 底盘角度环 Kp
3. 底盘速度环 Kp
4. RC_CHASSIS_FILTER_ALPHA
```

### 升降台 PID

```cpp
motor5/motor6.PID_Angle:
  Kp = 35.0f
  输出限幅 = 10.0f

motor5/motor6.PID_Omega:
  Kp = 800.0f
  Ki = 50.0f
```

### 龙门架平动 PID

```cpp
lift_extend_motor.PID_Angle:
  Kp = 15.0f
  输出限幅 = 40.0f

lift_extend_motor.PID_Omega:
  Kp = 800.0f
  Ki = 50.0f
```

### 吸夹翻转 PID

```cpp
suction_claw_left_motor/right_motor.PID_Angle:
  Kp = 15.0f
  输出限幅 = 6.0f

PID_Omega:
  Kp = 800.0f
  Ki = 50.0f
```

### CH7 夹爪总成 PID

```cpp
claw_extend_motor.PID_Angle:
  Kp = 15.0f
  输出限幅 = RC_CLAW_EXTEND_SLOW_SPEED = 7.0f

claw_extend_motor.PID_Omega:
  Kp = RC_CLAW_EXTEND_OMEGA_KP = 4000.0f
  Ki = RC_CLAW_EXTEND_OMEGA_KI = 500.0f
  积分限幅 = RC_CLAW_EXTEND_OMEGA_I_OUT_MAX = 10000.0f
  输出限幅 = RC_CLAW_EXTEND_OMEGA_OUT_MAX = 10000.0f

claw_flip_motor.PID_Angle:
  Kp = 15.0f
  输出限幅 = RC_CLAW_FLIP_SLOW_SPEED = 2.0f

claw_flip_motor.PID_Omega:
  Kp = RC_CLAW_FLIP_OMEGA_KP = 5000.0f
  Ki = RC_CLAW_FLIP_OMEGA_KI = 500.0f
  积分限幅 = RC_CLAW_FLIP_OMEGA_I_OUT_MAX = 10000.0f
  输出限幅 = RC_CLAW_FLIP_OMEGA_OUT_MAX = 10000.0f
```

## 常用参数修改位置

当前主要调试参数已经集中到：

```text
MDK-ARM/User/app/robot_control_params.h
```

下面旧条目中的具体数值仍可作为说明参考，但实际修改时优先改 `robot_control_params.h` 中对应的 `RC_*` 宏。

### 底盘最大速度

位置：`User/app/robot_control_params.h`

```cpp
#define RC_MAX_WHEEL_SPEED 15.0f
```

### 底盘启动柔和程度

位置：`User/app/robot_control_params.h`

```cpp
#define RC_CHASSIS_FILTER_ALPHA 0.12f
```

`RC_CHASSIS_FILTER_ALPHA` 越小，加速越柔和；越大，响应越快。

### 升降台最大行程

位置：`Core/Src/main.cpp`

```cpp
#define LIFT_MAX_ANGLE (10.0f * PI)
```

### 升降台手动速度

位置：`execute_sbus_motion_commands()`

```cpp
float lift_manual_speed = 5.0f;
```

### 龙门架平动圈数

位置：`execute_sbus_motion_commands()`

```cpp
const float lift_extend_home_to_fixed_angle = 2.0f * 2.0f * PI;
const float lift_extend_retract_angle = 3.0f * 2.0f * PI;
```

### 吸夹翻转角度

位置：`execute_sbus_motion_commands()`

```cpp
const float suction_claw_flip_angle = (110.0f / 360.0f) * 2.0f * PI;
```

### 吸夹翻转微调方向和范围

位置：`execute_sbus_motion_commands()`

```cpp
#define RC_SUCTION_CLAW_FINE_DIRECTION   -1.0f
#define RC_SUCTION_CLAW_FINE_LIMIT       ((30.0f / 180.0f) * PI)
```

`RC_SUCTION_CLAW_FINE_DIRECTION` 控制 CH11 微调方向；`RC_SUCTION_CLAW_FINE_LIMIT` 是 CH11 满量程对应的微调角度，当前满量程为 ±30 度。

### CH6 吸盘/夹爪继电器三档阈值

位置：`User/app/robot_control_params.h`

```cpp
#define RC_CH6_HIGH_POSITION_MAX_RAW     600U
#define RC_CH6_DEFAULT_POSITION_MIN_RAW  1400U
```

`raw_ch6 <= 600` 对应拨到最下面的高档，吸盘和夹爪都开启；`raw_ch6 >= 1400` 对应拨到最上面的默认档，吸盘和夹爪都关闭；中间区间只开启吸盘。

### CH7 夹爪伸缩/翻转圈数

位置：`User/app/robot_control_params.h`

```cpp
#define RC_CLAW_EXTEND_ANGLE     (2.2f * 2.0f * PI)
#define RC_CLAW_FLIP_ANGLE       (0.3f * 2.0f * PI)
#define RC_CLAW_FLIP_FINE_LIMIT  ((60.0f / 180.0f) * PI)
```

## 调试流程建议

### 1. 先确认 SBUS

```text
1. USART1 必须是 100000、9B、Even、2 stop。
2. `SBUS_CH.ConnectState` 应为 1。
3. CH1~CH16 原始值应在 192/992/1792 附近变化。
4. USART2 打印默认注释，必要时再临时打开。
```

### 2. 再确认 CH10 使能

```text
1. CH10 最低档时底盘和升降台不应动作。
2. CH10 拨离最低档后，底盘、升降台、CH5、CH9 开始响应。
3. 如果使能瞬间底盘跳动，检查 Chassis_SyncTargetToNow() 和当前位置反馈。
```

### 3. 底盘单独调试

```text
1. 架空底盘。
2. 只小幅拨 CH1/CH2/CH4。
3. 确认前后、左右、旋转方向。
4. 方向反了先查摇杆映射，再查 `ChassisControl_Move()` 四轮分配符号。
```

### 4. 升降台调试

```text
1. 先不放重物。
2. CH3 中位时必须保持当前位置。
3. CH3 变大应上升，变小应下降。
4. 两个电机互相较劲时，检查 motor5/motor6 目标符号。
```

### 5. 龙门架平动调试

```text
1. 确认 CAN2 0x205 单独在线。
2. 上电初始位置要固定。
3. CH10 使能后应先到 CH9=192 固定点，也就是从初始位伸出 2 圈。
4. CH9 切到 1792 后应从固定点反转 3 圈。
5. 方向反了改 lift_extend_direction。
```

### 6. 吸夹翻转调试

```text
1. 确认 CAN2 0x203/0x204 ID 正确。
2. CH5 使能后应翻转到 110 度。
3. 两个电机应反向配合，不应互相打架。
4. CH11 从中位正/反向旋转时，微调角度应按比例正/反向变化。
5. 微调方向反了，优先改 `RC_SUCTION_CLAW_FINE_DIRECTION` 的正负号。
```

### 7. CH6 吸盘/夹爪继电器调试

```text
1. CH6=1792，拨到最上面默认档时，PD15/PH10 都应为低。
2. CH6=992，中档时，PD15 应为高，PH10 应为低。
3. CH6=192，拨到最下面高档时，PD15/PH10 都应为高。
4. 如果继电器是低电平触发，需要整体反相 GPIO 输出。
```

### 8. CH7 夹爪总成调试

```text
1. 先单独确认 CAN1 0x205 伸缩方向。
2. 再确认 CAN1 0x206 翻转方向。
3. CH7=192 应松开并保持伸出。
4. CH7=992 应 PD14 拉高夹住。
5. CH7=1792 应先翻转，等待 1 秒，然后 PD13 拉高、0x205 自动缩回一部分、0x206 保持翻转位。
6. CH7=1792 状态下，CH8 大于阈值时 0x205 继续缩回到完全缩回位；CH8 回到低位时 0x205 回到部分缩回位置。
7. 从 1792 回 992 时，应保持/恢复伸出，再翻回原位。
8. 从 992 回 192 时，PD14 拉低松开。
```

## 风险点

### CubeMX 回滚配置

曾经出现过 CubeMX 重新生成后把 USART1 数据位、PD13 上下拉等配置带回错误状态。重新生成后重点检查：

```text
USART1:
  BaudRate = 100000
  WordLength = UART_WORDLENGTH_9B
  Parity = UART_PARITY_EVEN
  StopBits = UART_STOPBITS_2

PD13/PD14/PD15/PH10:
  GPIO_MODE_OUTPUT_PP
  GPIO_PULLUP
  初始输出低电平
```

### CAN ID 冲突

```text
同一条 CAN 总线上不能有两个电调使用同一个 ID。
当前 CAN2 的 0x203/0x204 已用于吸夹翻转 M3508。
当前 CAN2 的 0x205 已用于龙门架平动 M3508。
当前 CAN1 的 0x205/0x206 已用于 CH7 夹爪总成 M2006。
```

### 上电零点

当前多个机构以上电时电机当前位置作为零点或固定起点：

```text
升降台 motor5/motor6
龙门架平动 lift_extend_motor
吸夹翻转 suction_claw_left/right
CH7 夹爪伸缩和翻转
```

上电前机械位置必须固定，否则代码中的“2 圈、3 圈、110 度”等目标会跟着整体偏移。

### 机械限位

第一次测试新的圈数不要直接放大：

```text
1. 先架空或拆负载。
2. 把圈数临时改小，例如 0.2 圈。
3. 确认方向正确后再恢复实际圈数。
4. 任何机构接近硬限位时，先停机，不要靠 PID 硬顶。
```

### 继电器触发电平

当前代码按高电平触发继电器写：

```text
GPIO_PIN_SET = 继电器吸合
GPIO_PIN_RESET = 继电器释放
```

如果换成低电平触发继电器，需要把对应 `HAL_GPIO_WritePin()` 输出逻辑反过来。

## 后续建议拆分

前六项已经拆到 `User/app`：

1. `chassis_control.h/.cpp`：底盘万向轮运动学、目标同步、速度限幅。
2. `sbus_motion.h/.cpp`：`execute_sbus_motion_commands()` 的动作分发主体。
3. `lift_control.h/.cpp`：升降台 motor5/motor6 手动速度控制。
4. `lift_extend_control.h/.cpp`：CAN2 0x205 龙门架平动两点状态。
5. `suction_claw_control.h/.cpp`：CAN2 0x203/0x204 翻转和 CH6 继电器。
6. `claw_assembly_control.h/.cpp`：CH7 夹爪总成状态机。

当前还可以继续整理的是 `board_debug.h/.cpp`：USART2 调试输出、UART7/UART8 状态打印和临时测试语句。

因为当前大量使用 C++ 电机类，建议后续继续拆成 `.cpp/.h`，不要强行改成 `.c/.h`。
