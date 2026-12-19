#ifndef _ROBOT_CONFIG_H_
#define _ROBOT_CONFIG_H_

#include "stdint.h"

// 以下参数未注明单位者 均采用国际单位制

#define ROBOT_NAME "hero"
enum RobotNumber
{
    ROBOT_NUMBER_HERO = 1,
    ROBOT_NUMBER_ENGINEER = 2,
    ROBOT_NUMBER_INFANTRY3 = 3,
    ROBOT_NUMBER_INFANTRY4 = 4,
    ROBOT_NUMBER_INFANTRY5 = 5,
    ROBOT_NUMBER_DRONE = 6,
    ROBOT_NUMBER_SENTRY = 7,
};
#define ROBOT_NUMBER ROBOT_NUMBER_HERO

#define WHEEL_RADIUS (0.075f)
#define MECANUM_RADIUS (0.275f) // 麦轮轮组外接圆半径
#define ROBOT_WEIGHT (30)       // 机器人重量 用于动能回收时计算动能

#define GIMBAL_BOARD_OFFSET_X (0.06f)  // 云台C板到云台轴心的*水平前后向*距离 靠前为正值
#define GIMBAL_BOARD_OFFSET_Y (0)      // 云台C板到云台轴心的*水平左右向*距离 靠左为正值
#define GIMBAL_BOARD_OFFSET_Z (0.055f) // 云台C板到云台轴心的*垂直*距离 靠上为正值

#define CHASSIS_SPEED (2.5f)
#define CHASSIS_MOTOR_MAX_RPM (6500)           // rpm
#define CHASSIS_SPIN_SPEED (360.f)             // deg/s
#define CHASSIS_SLIDE_CONSTRAIN_INTERVAL (1.f) // 打滑抑制速度区间 轮速设定值不会超过观测值±此值
#define CHASSIS_SPEED_RAMP (3.f)               // 加速度

#define RC_VTM_Switch_PAD_CTRL 0
#define RC_VTM_Switch_COMPUTER_CTRL 2
#define RC_VTM_Switch_DISABLE_CTRL 1

#define RC_DBUS_S2_PAD_CTRL 1
#define RC_DBUS_S2_COMPUTER_CTRL 2
#define RC_DBUS_S2_DISABLE_CTRL 3

#define PITCH_INIT_ENCODER (6860)
#define PITCH_MAX_ENCODER (PITCH_INIT_ENCODER + 780)
#define PITCH_MIN_ENCODER (PITCH_INIT_ENCODER - 530)

#define PITCH_DEGREE_TO_ENCODER(enc) ((float)enc / 360.f * 8192.f + PITCH_INIT_ENCODER)
#define PITCH_ENCODER_TO_DEGREE(enc) (((float)enc - PITCH_INIT_ENCODER) / 8192.f * 360.f)
#define PITCH_INIT_DEGREE PITCH_ENCODER_TO_DEGREE(PITCH_INIT_ENCODER)
#define PITCH_MAX_DEGREE PITCH_ENCODER_TO_DEGREE(PITCH_MAX_ENCODER)
#define PITCH_MIN_DEGREE PITCH_ENCODER_TO_DEGREE(PITCH_MIN_ENCODER)

#define YAW_INIT_ENCODER (2124) // 对应Yaw轴电机编码器数值

#define PITCH_SENSITY_MOUSE (0.05f)
#define YAW_SENSITY_MOUSE (0.05f)
#define YAW_SENSITY_PAD (120.f)     // deg/s

#define FEEDING_AMMO_PER_TURN 6 // 拨弹盘每圈弹量
#define SHOOTING_FREQ 1         // 射击频率

#define VISION_CHASSIS_SPEED_SCALE 0.8f // 视觉预瞄的速度补偿系数 具体见Vision_PathPreview

// 0x1:
// DBUS链路
#define BOARD_COMM_DBUS_PAD_CANID   0x010
#define BOARD_COMM_DBUS_MOUSE_CANID 0x011
#define BOARD_COMM_DBUS_KEY_CANID   0x012
// 图传链路
#define BOARD_COMM_VTM_MOUSE_CANID  0x013
#define BOARD_COMM_VTM_KEY_CANID    0x014
#define BOARD_COMM_VTM_Pad_CANID    0x015
// 视觉自瞄链路
#define BOARD_COMM_RC_VISION_MOUSE_CANID 0x016
#define BOARD_COMM_RC_VISION_KEY_CANID   0x017
// SBUS链路
#define BOARD_COMM_SBUS_RAW1_CANID 0x018
#define BOARD_COMM_SBUS_RAW2_CANID 0x019
#define BOARD_COMM_SBUS_RAW3_CANID 0x01A

// 0x2:
// YAW电流转发
#define BOARD_COMM_GIMBAL_YAW_OUTPUT_CANID 0x020
#define BOARD_COMM_CHASSIS_YAWDATA_CANID 0X021
// 0x3:
// 状态机、错误标志
#define BOARD_COMM_CHASSIS_ERROR_CANID      0x030
#define BOARD_COMM_CHASSIS_STATE_CANID      0x031
#define BOARD_COMM_GIMBAL_ERROR_CANID       0x032
#define BOARD_COMM_GIMBAL_STATE_CANID       0x033
#define BOARD_COMM_GIMBAL_SHOOTING_CANID    0x034
#define BOARD_COMM_CHASSIS_SHOOTING_CANID   0x035
// 0x4:
// 反馈、UI
#define BOARD_COMM_CHASSIS_ODOMETER_SPEED_CANID     0x40
#define BOARD_COMM_GIMBAL_FUSION_INS_SPEED_CANID    0x41
#define BOARD_COMM_GIMBAL_DEBUGDATA_CANID           0x43

#define BOARF_COMM_GIMBAL_UIDATA_CANID              0X45

#define REFEREE_CAN_MAX_LEN 192
#define REFEREE_CAN_MAX_PACKET (REFEREE_CAN_MAX_LEN / 8)                             // 假设最多分24包(8字节×24=192)
#define REFEREE_CAN_BUF1_BASE_ID 0x300                                               // 发送端起始ID，与发送端约定
#define REFEREE_CAN_BUF2_BASE_ID (REFEREE_CAN_BUF1_BASE_ID + REFEREE_CAN_MAX_PACKET) // 发送端起始ID，与发送端约定

#define ERR_CHASSIS_INERTIAL_INIT (1 << 0)
#define ERR_CHASSIS_OTHER (1 << 15)
#define ERR_GIMBAL_INERTIAL_INIT (1 << 0 << 16)
#define ERR_GIMBAL_INERTIACALI_INIT (1 << 1 << 16)  //云台惯量初始化
#define ERR_GIMBAL_OTHER (1 << 15 << 16)

// 新增错误标志 与Daemon.Errorflag传的不一样
#define ERR_FEEDER_STUCK (1 << 1)         // 第1位：拨盘卡弹
#define ERR_FEEDER_FATAL_FAILURE (1 << 2) // 第2位：拨盘反转失败
#define CLEAR_FATAL_ERROR (1 << 3)        // 第3位：反转成功 清除严重错误

/* ==================== 2026 构型改造（新构型） ==================== */

// 整车状态：由底盘板根据 DT7 右拨杆 S2 判定
#define ROBOT_STATE_DISABLE 0 // S2 中位（DBUS 值 3）：全车失能
#define ROBOT_STATE_A       1 // S2 上（DBUS 值 1）：使能，未装发射机构
#define ROBOT_STATE_B       2 // S2 下（DBUS 值 2）：使能，已装发射机构

// DT7 DBUS 开关数值：1 = 上，2 = 下，3 = 中
#define RC_DBUS_S2_STATE_A 1
#define RC_DBUS_S2_STATE_B 2
#define RC_DBUS_S2_DISABLE 3
#define RC_DBUS_S1_UP      1
#define RC_DBUS_S1_DOWN    2
#define RC_DBUS_S1_MIDDLE  3

// NUC 连接方式：1 = UART（发射机构板 USART1），0 = USB CDC
#define USE_NUC_UART 1

// 状态B调试宏：
// 0 = 正常：状态B由小电脑键鼠控制，小电脑 yaw/pitch 指令经 CAN 发给底盘
// 1 = 调试：状态B不使用小电脑的 yaw/pitch 控制，改由人 + 遥控器控制
// 当前已开启调试模式（=1）
#define DEBUG_STATE_B_MANUAL_CTRL 1

// 继电器（底盘板 GPIO，TODO：按实际接线修改端口和引脚）
#define RELAY_GPIO_Port  GPIOB
#define RELAY_Pin        GPIO_PIN_1
#define RELAY_ON_LEVEL   GPIO_PIN_SET
#define RELAY_OFF_LEVEL  GPIO_PIN_RESET
// 左上方俯仰拨轮（原小陀螺控制，DBUS CH4）动作判定死区
#define RELAY_WHEEL_TRIGGER_DELTA 100

// 大 pitch / 小 pitch 达妙 DM4310，接底盘板 CAN2（与上下板通信共总线，CAN2 不能关闭）
// TODO：按达妙上位机中设置的 CAN ID / Master ID 修改
// RxID = 反馈报文 ID（Master ID），TxID = 控制报文 ID（CAN ID）
// 注意：Master ID 不能选 0x010~0x07F 之间，会与上下板报文冲突（原占位 0x011/0x012 已与旧报文冲突）
#define BIG_PITCH_DM4310_RX_ID    0x003
#define BIG_PITCH_DM4310_TX_ID    0x001
#define SMALL_PITCH_DM4310_RX_ID  0x004
#define SMALL_PITCH_DM4310_TX_ID  0x002
#define BIG_PITCH_DM4310_DIR      (1.0f) // 反馈方向；电机安装方向相反时改为 -1
#define SMALL_PITCH_DM4310_DIR    (1.0f)
#define DM4310_MIT_KP             0.0f // 外部 PID 输出力矩，电机内部 MIT 的 kp/kd 置 0
#define DM4310_MIT_KD             0.0f
#define DM4310_MIT_MAX_TORQUE     3.0f // N·m，初始保守限幅，实机确认后调整

// 手动 pitch 摇杆参数
// 大 pitch 为增量式：摇杆偏转越大幅度越大，目标角按此速度积分，松手后停在当前位置
#define BIG_PITCH_MANUAL_SPEED_DEG   120.0f // deg/s（满杆），可按手感调整
// 小 pitch（状态 B 调试宏开启时）仍为位置映射：相对进入状态时角度中心的 ±范围（度）
#define SMALL_PITCH_MANUAL_RANGE_DEG 10.0f

// 反馈有效超时
#define GIMBAL_IMU_TIMEOUT_MS 100U
#define GIMBAL_NUC_CMD_TIMEOUT_MS 100U

// 云台控制 PID 参数（初始值，实机需整定）
// yaw：位置环输出目标角速度(deg/s)，速度环输出 GM6020 电流指令
#define YAW_POS_KP        0.0f
#define YAW_POS_KI        0.0f
#define YAW_POS_KD        0.0f
#define YAW_POS_MAX_OUT   360.0f
#define YAW_SPEED_KP      30.0f
#define YAW_SPEED_KI      0.0f
#define YAW_SPEED_KD      0.0f
#define YAW_SPEED_MAX_OUT 16000.0f
// 大 pitch（DM4310，控制整个脖子，负载较重）：位置环输出目标角速度(deg/s)，速度环输出力矩(N·m)
// 注意：大/小 pitch 的 PID 参数各自独立，不要共用（两者惯量/负载不同），需分别整定
// 当前位置环 kP 沿用文件里现有的 0（调试时清零状态），需要位置闭环时自行改成非 0
#define BIG_PITCH_POS_KP        0.0f
#define BIG_PITCH_POS_KI        0.0f
#define BIG_PITCH_POS_KD        0.0f
#define BIG_PITCH_POS_MAX_OUT   180.0f // 位置环输出上限，即目标角速度上限(deg/s)
#define BIG_PITCH_SPEED_KP      0.02f
#define BIG_PITCH_SPEED_KI      0.0f
#define BIG_PITCH_SPEED_KD      0.0f
#define BIG_PITCH_SPEED_MAX_OUT 5.0f   // 速度环输出上限，实际还会被 DM4310_MIT_MAX_TORQUE 限幅

// 小 pitch（DM4310，微调发射机构，负载较轻）：仅控制小 pitch，参数独立于 BIG_PITCH_*
#define SMALL_PITCH_POS_KP        0.0f
#define SMALL_PITCH_POS_KI        0.0f
#define SMALL_PITCH_POS_KD        0.0f
#define SMALL_PITCH_POS_MAX_OUT   180.0f
#define SMALL_PITCH_SPEED_KP      0.015f
#define SMALL_PITCH_SPEED_KI      0.0f
#define SMALL_PITCH_SPEED_KD      0.0f
#define SMALL_PITCH_SPEED_MAX_OUT 5.0f

// ===== 新增上下板 CAN 报文（原有 0x010~0x045 报文保持不动） =====
// 底盘板 -> 发射机构板：整车状态通知
// [0] RobotState, [1] isMaster, [2] relayOn, [3] debug宏, [4] isEnable
#define BOARD_COMM_CHASSIS_ROBOT_STATE_CANID 0x036
// 发射机构板 -> 底盘板：发射机构 IMU 角速度
// [0..3] yaw角速度(deg/s), [4..7] pitch角速度(deg/s)
#define BOARD_COMM_SHOOTER_IMU_RATE_CANID 0x046
// 发射机构板 -> 底盘板：发射机构 IMU 姿态（高频，状态 B 闭环用）
// [0..3] yaw(deg), [4..7] pitch(deg)
#define BOARD_COMM_SHOOTER_IMU_ATT_CANID 0x047
// 发射机构板 -> 底盘板：小电脑 yaw/pitch 指令
// 0x050: 位置(rad) yaw,pitch；0x051: 速度(rad/s) yaw,pitch；0x052: 加速度(rad/s^2) yaw,pitch
// 0x053: [0]yaw模式 [1]yaw使能位 [2]pitch模式 [3]pitch使能位 [4]NUC状态 [5]序号
#define BOARD_COMM_NUC_GIMBAL_CMD_POS_CANID  0x050
#define BOARD_COMM_NUC_GIMBAL_CMD_VEL_CANID  0x051
#define BOARD_COMM_NUC_GIMBAL_CMD_ACC_CANID  0x052
#define BOARD_COMM_NUC_GIMBAL_CMD_MODE_CANID 0x053
// 底盘板 -> 发射机构板：底盘读取的 yaw/pitch（度）
// [0..3] yaw(deg), [4..7] pitch(deg)
#define BOARD_COMM_CHASSIS_GIMBAL_FB_CANID 0x060
// 底盘板 -> 发射机构板：底盘姿态四元数（NUC 协议用），两帧
#define BOARD_COMM_CHASSIS_QUAT0_CANID 0x061 // [0..3] q0, [4..7] q1
#define BOARD_COMM_CHASSIS_QUAT1_CANID 0x062 // [0..3] q2, [4..7] q3
// 调试宏开启的状态 B：底盘板把 DT7 原始 DBUS 拆三帧转发给发射机构板（格式同原 0x010~0x012）
#define BOARD_COMM_DEBUG_DBUS_PAD_CANID   0x070
#define BOARD_COMM_DEBUG_DBUS_MOUSE_CANID 0x071
#define BOARD_COMM_DEBUG_DBUS_KEY_CANID   0x072

#endif
