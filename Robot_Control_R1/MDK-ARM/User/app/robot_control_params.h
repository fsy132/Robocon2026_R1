#ifndef ROBOT_CONTROL_PARAMS_H
#define ROBOT_CONTROL_PARAMS_H

#include "drv_math.h"

// 底盘几何和指令整形。/ Chassis geometry and command shaping.
#define RC_M3508_GEAR_RATIO                 19.0f          // M3508 输出轴减速比。/ M3508 output gearbox ratio.
#define RC_M2006_GEAR_RATIO                 36.0f          // M2006 输出轴减速比。/ M2006 output gearbox ratio.
#define RC_MAX_WHEEL_SPEED                  15.0f          // 底盘单轮最大目标速度，单位 rad/s。/ Max wheel target speed in rad/s.
#define RC_CHASSIS_CONTROL_DT               0.002f         // 底盘控制周期，单位 s。/ Chassis control period in seconds.
#define RC_CHASSIS_STOP_DEADZONE            0.01f          // 底盘停止判断死区。/ Dead zone used to detect chassis stop.
#define RC_CHASSIS_FILTER_ALPHA             0.12f          // 速度一阶低通系数，越小启动越柔。/ First-order speed filter alpha; smaller is softer.
#define RC_CHASSIS_K                        0.25f          // 旋转分配系数，约等于轮距/轴距组合参数。/ Rotation distribution factor from chassis geometry.
#define RC_CHASSIS_FINE_STICK_RATIO         0.50f          // 前半段摇杆行程用于精细移动。/ Stick ratio reserved for fine motion.
#define RC_CHASSIS_FINE_SPEED_RATIO         0.2f          // 精细段末端对应的最大速度比例。/ Speed ratio at the end of fine motion.
#define RC_CHASSIS_ANGLE_KP                 8.0f           // 底盘角度环 P，越大锁车越硬。/ Chassis angle-loop P gain.
#define RC_CHASSIS_OMEGA_KP                 1500.0f        // 底盘速度环 P。/ Chassis speed-loop P gain.
#define RC_CHASSIS_OMEGA_KI                 700.0f         // 底盘速度环 I。/ Chassis speed-loop I gain.
#define RC_CHASSIS_OMEGA_I_OUT_MAX          2000.0f        // 底盘速度环积分输出限幅。/ Chassis speed-loop integral limit.
#define RC_CHASSIS_OMEGA_OUT_MAX            8000.0f        // 底盘 C620 电流命令限幅。/ Chassis C620 current command limit.

// SBUS 继电器和开关阈值。/ SBUS relay and switch thresholds.
#define RC_CH8_RETRACT_THRESHOLD            1192U          // CH8 大于该值时请求 CAN1 0x205 缩回。/ CH8 retracts CAN1 0x205 above this value.
#define RC_CH6_HIGH_POSITION_MAX_RAW        600U           // CH6 拨到最下方高档时的最大原始值，吸盘和夹爪同时开启。/ Physical bottom/high stage: suction and claw both on.
#define RC_CH6_DEFAULT_POSITION_MIN_RAW     1400U          // CH6 拨到最上方默认档时的最小原始值，吸盘和夹爪关闭；中间值只开吸盘。/ Physical top/default stage: both off; middle stage: suction only.
#define RC_CH7_LOW_THRESHOLD                600U           // CH7 低于该值为打开档。/ CH7 below this value means open stage.
#define RC_CH7_HIGH_THRESHOLD               1400U          // CH7 高于等于该值为收回档，中间为夹住档。/ CH7 at or above this value means stowed; middle means clamped.

// 升降台参数。/ Lift platform parameters.
#define RC_LIFT_MAX_ANGLE                   (15.0f * PI)   // 升降台最大目标角，输出轴约 5 圈。/ Max lift target angle, about 5 output-shaft turns.
#define RC_LIFT_MANUAL_SPEED                5.0f           // CH3 满量程手动速度，单位 rad/s。/ Full-scale manual speed from CH3 in rad/s.

// CAN2 0x205 龙门架平动。/ CAN2 0x205 gantry translation.
#define RC_LIFT_EXTEND_DIRECTION            1.0f           // 平动方向，方向反了改为 -1.0f。/ Translation direction; set to -1.0f if reversed.
#define RC_LIFT_EXTEND_HOME_TO_FIXED_ANGLE  (1.8f * 2.0f * PI) // 上电起点到伸出固定点的角度。/ Angle from power-on origin to fixed extended point.
#define RC_LIFT_EXTEND_RETRACT_ANGLE        (5.0f * 2.0f * PI) // 从伸出固定点反向收回的角度。/ Reverse travel angle from fixed extended point.
#define RC_LIFT_EXTEND_DONE_ERROR           (0.15f * 2.0f * PI) // 判断到位的允许误差。/ Allowed error for considering the motion done.
#define RC_LIFT_EXTEND_INIT_DELAY_TICKS     200U           // 上电初始化后允许判定到位的延迟，按 2ms 周期计数。/ Delay before homing can finish, counted in 2 ms ticks.

// CAN2 0x203/0x204 吸夹翻转和 CH6 继电器。/ CAN2 0x203/0x204 suction claw flip and CH6 relay.
#define RC_SUCTION_CLAW_FLIP_ANGLE          ((98.0f / 360.0f) * 2.0f * PI) // CH5 使能后的基础翻转角。/ Base flip angle after CH5 is enabled.
#define RC_SUCTION_CLAW_FINE_DIRECTION      -1.0f          // CH11 微调方向，方向反了改为 1.0f。/ CH11 fine-adjust direction; set to 1.0f if reversed.
#define RC_SUCTION_CLAW_FINE_LIMIT          ((60.0f / 180.0f) * PI) // CH11 满量程位置微调角。/ Full-scale position fine-adjust angle from CH11.

// UART8 串口红外学习/发射模块。/ UART8 serial IR learning/transmit module.
#define RC_IR8_ROLE_RX                      0U             // 接收板。/ Receiver board.
#define RC_IR8_ROLE_TX                      1U             // 发送板。/ Sender board.
#define RC_IR8_ROLE                         RC_IR8_ROLE_TX // 本板角色；A 板接红外模块发给电脑时使用 TX。/ Set this board role.
#define RC_IR8_PAYLOAD                      "123"          // 接收模式下匹配的测试内容，最长不超过 16 字节。/ Test payload for RX mode.
#define RC_IR8_KEY1_ACTIVE_HIGH             1U             // KEY1/CH13 高于阈值视为按下。/ KEY1/CH13 is active-high.
#define RC_IR8_KEY2_ACTIVE_HIGH             1U             // KEY2/CH12 高于阈值视为按下。/ KEY2/CH12 is active-high.
#define RC_IR8_KEY3_ACTIVE_HIGH             1U             // KEY3/CH15 高于阈值视为按下。/ KEY3/CH15 is active-high.
#define RC_IR8_KEY4_ENABLED                 0U             // 当前不使用 KEY4。/ KEY4 is currently disabled.
#define RC_IR8_KEY4_ACTIVE_HIGH             0U             // KEY4/CH14 实测为空闲高、按下低。/ KEY4/CH14 is active-low by measurement.
#define RC_IR8_KEY_HIGH_THRESHOLD           1400U          // KEY 高电平按下阈值。/ Active-high key press threshold.
#define RC_IR8_KEY_LOW_THRESHOLD            1200U          // KEY4 空闲高，低于该值视为按下。/ KEY4 is idle-high; below this value means pressed.
#define RC_IR8_TX_PERIOD_MS                 500U           // 红外模块命令发送周期。/ IR module command transmit period.
#define RC_IR8_FRAME_HEAD                   0x68U          // 红外学习模块协议帧头。/ IR learning module frame header.
#define RC_IR8_FRAME_LEN_INTERNAL_L         0x08U          // 内部码命令帧长度低字节。/ Internal-code command frame length low byte.
#define RC_IR8_FRAME_LEN_INTERNAL_H         0x00U          // 内部码命令帧长度高字节。/ Internal-code command frame length high byte.
#define RC_IR8_FRAME_MARK                   0xFFU          // 协议固定标记。/ Fixed protocol mark.
#define RC_IR8_FRAME_TAIL                   0x16U          // 协议帧尾。/ Protocol frame tail.
#define RC_IR8_CMD_INTERNAL_SEND            0x12U          // 内部码发射命令。/ Internal-code transmit command.
#define RC_IR8_NO_KEY_CODE                  0xFFU          // 未按键时不发送命令。/ No command when no key is pressed.
#define RC_IR8_KEY1_CODE                    0x00U          // CH13 -> KEY1 -> 内部码第 1 组。/ Internal code group 1.
#define RC_IR8_KEY2_CODE                    0x01U          // CH12 -> KEY2 -> 内部码第 2 组。/ Internal code group 2.
#define RC_IR8_KEY3_CODE                    0x02U          // CH15 -> KEY3 -> 内部码第 3 组。/ Internal code group 3.
#define RC_IR8_KEY4_CODE                    0x03U          // CH14 -> KEY4 -> 内部码第 4 组。/ Internal code group 4.

// CAN1 0x205/0x206 夹爪总成。/ CAN1 0x205/0x206 claw assembly.
#define RC_CLAW_EXTEND_DIRECTION            -1.0f          // 夹爪伸缩方向，方向反了改为 1.0f。/ Claw extension direction; set to 1.0f if reversed.
#define RC_CLAW_FLIP_DIRECTION              1.0f           // 夹爪翻转方向，方向反了改为 -1.0f。/ Claw flip direction; set to -1.0f if reversed.
#define RC_CLAW_EXTEND_ANGLE                (2.2f * 2.0f * PI) // 夹爪伸出/缩回目标角。/ Claw extension/retraction target angle.
#define RC_CLAW_FLIP_ANGLE                  (0.6f * 2.0f * PI) // 夹爪翻转目标角。/ Claw flip target angle.
#define RC_CLAW_EXTEND_AUTO_RETRACT_RATIO   0.01f          // 0.6   CH7 高档第三步自动缩回比例，剩余由 CH8 缩回。/ Auto retract ratio before CH8 full retract.
#define RC_CLAW_EXTEND_SLOW_SPEED           7.0f           // 0x205 角度环输出限幅，单位 rad/s；数值越小伸缩越慢。/ Lower is slower.
#define RC_CLAW_EXTEND_OMEGA_KP             4000.0f        // 0x205 速度环 P，堵转/带载时快速顶到最大电流。/ Strong speed-loop P gain.
#define RC_CLAW_EXTEND_OMEGA_KI             500.0f         // 0x205 速度环 I，持续负载时补力。/ Strong speed-loop I gain.
#define RC_CLAW_EXTEND_OMEGA_I_OUT_MAX      10000.0f       // 0x205 速度环积分输出限幅。/ Integral output limit.
#define RC_CLAW_EXTEND_OMEGA_OUT_MAX        10000.0f       // 0x205 C610 最大电流命令限幅。/ C610 max current command limit.
#define RC_CLAW_FLIP_FINE_DIRECTION         1.0f           // CH16 对 0x206 翻转微调方向，方向反了改为 -1.0f。/ CH16 claw flip fine direction.
#define RC_CLAW_FLIP_FINE_LIMIT             ((90.0f / 180.0f) * PI) // CH16 满量程位置微调角。/ Full-scale CH16 position fine-adjust angle.
#define RC_CLAW_FLIP_SLOW_SPEED             2.0f           // 0x206 角度环输出限幅，单位 rad/s；数值越小翻转越慢。/ Lower is slower.
#define RC_CLAW_FLIP_OMEGA_KP               5000.0f        // 0x206 速度环 P，堵转/带载时快速顶到最大电流。/ Strong speed-loop P gain.
#define RC_CLAW_FLIP_OMEGA_KI               500.0f         // 0x206 速度环 I，持续负载时补力。/ Strong speed-loop I gain.
#define RC_CLAW_FLIP_OMEGA_I_OUT_MAX        10000.0f       // 0x206 速度环积分输出限幅。/ Integral output limit.
#define RC_CLAW_FLIP_OMEGA_OUT_MAX          10000.0f       // 0x206 C610 最大电流命令限幅。/ C610 max current command limit.
#define RC_CLAW_ANGLE_DONE_ERROR            (0.08f * 2.0f * PI) // 夹爪动作到位允许误差。/ Allowed error for claw motion done.
#define RC_CLAW_EXTEND_TIMEOUT_MS           7000U          // 伸缩动作超时，单位 ms。/ Extension/retraction timeout in ms.
#define RC_CLAW_FLIP_TIMEOUT_MS             5000U          // 翻转动作超时，单位 ms。/ Flip timeout in ms.
#define RC_CLAW_HIGH_FLIP_WAIT_MS           1000U          // 高档翻转完成后进入保持状态前的等待时间。/ Wait time after high-stage flip before holding.

// 备用机械臂调试参数。/ Backup arm tuning.
#define RC_BACKUP_M3508_SPEED               3.0f           // 备用 M3508 目标角增量速度。/ Backup M3508 target-angle increment speed.
#define RC_BACKUP_M2006_SPEED               5.0f           // 备用 M2006 差动目标角增量速度。/ Backup M2006 differential target-angle increment speed.
#define RC_BACKUP_M3508_MAX_ANGLE           (3.5f * 2.0f * PI) // 备用 M3508 软限位。/ Backup M3508 soft angle limit.
#define RC_BACKUP_M2006_MAX_ANGLE           (5.0f * 2.0f * PI) // 备用 M2006 软限位。/ Backup M2006 soft angle limit.

#endif
