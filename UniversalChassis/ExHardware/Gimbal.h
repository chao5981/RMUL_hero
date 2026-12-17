#ifndef _GIMBAL_H_
#define _GIMBAL_H_

/**
 * @attention   采用UTF-8字符集编码
 */

#include "stm32f4xx_hal.h"
#include "stdint.h"

#include "DjiMotor.h"
#include "DM4310.h"

typedef enum
{
    VISION_MODE_ARMOR = 0x3B,
    VISION_MODE_POWER_RUNE_LITTLE = 0x6D,
    VISION_MODE_POWER_RUNE_BIG = 0x9E
} VisionMode_t;

typedef struct
{
    GM6020_t MotorYaw;
    DM4310_t MotorBigPitch;
    DM4310_t MotorSmallPitch;

    int FrictionOn;
    int ShootingOn;
    int isBoxOn;

    int isBossMode;

    int isNucOnline;
    int AimingOn;
    VisionMode_t VisionMode;
    // int AimingInvRotateEnable;
    int VisionTargetID;
    int ShootingPremision;

    /* 发射机构 IMU 姿态（原有 0x045 报文，pitch/yaw，单位：度） */
    float Pitch;
    float Yaw;
    uint32_t LastImuTick;

    /* 发射机构 IMU 角速度（新增 0x046 报文，单位：度/秒） */
    float ShooterYawRate;
    float ShooterPitchRate;
    uint32_t LastShooterRateTick;

    /* 发射机构 IMU 姿态（新增 0x047 高频报文，单位：度；状态 B 闭环反馈） */
    float ShooterImuYawDeg;
    float ShooterImuPitchDeg;
    uint32_t LastShooterImuTick;

    /* 各轴反馈（供 ControllerTask 和发射机构板 NUC 回传使用） */
    float YawEncoderDeg;
    float BigPitchEncDeg;
    float SmallPitchEncDeg;

    /* 小电脑 yaw/pitch 指令（发射机构板转发，0x050~0x053） */
    float NucYawPosRad;
    float NucPitchPosRad;
    float NucYawVelRad;
    float NucPitchVelRad;
    float NucYawAccRad;
    float NucPitchAccRad;
    uint8_t NucYawMode;
    uint8_t NucYawFlags;
    uint8_t NucPitchMode;
    uint8_t NucPitchFlags;
    uint8_t NucRunning;
    uint8_t NucSeq;
    uint32_t NucCmdTick;

    /* 构型改造状态 / 继电器 */
    int RobotState;
    int RelayOn;

    /* 云台三轴控制 PID（全部在底盘板计算） */
    PID_t YawPosPID;
    PID_t YawSpeedPID;
    PID_t BigPitchPosPID;
    PID_t BigPitchSpeedPID;
    PID_t SmallPitchPosPID;
    PID_t SmallPitchSpeedPID;

    int ControlInitialized;
    int ControlEnabled;
    int LastControlState;

    /* 发射机构板回传的 FusionINS 速度时间戳（状态 A 无发射机构板，不能用于打滑抑制） */
    uint32_t LastFusionSpeedTick;

    uint32_t LastOnlineTick;
} Gimbal_t;

void Gimbal_Init(void);
void GimbalBoard_ReceiveDBUS(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void GimbalBoard_ReceiveSBUS(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void GimbalBoard_ReceiveVTM(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void GimbalBoard_ReceiveRcVision(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void GimbalBoard_ReceiveYawOutput(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void GimbalBoard_ReceiveError(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void GimbalBoard_ReceiveState(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void GimbalBoard_ReceiveShooting(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void GimbalBoard_ReceiveDebugData(CAN_RxHeaderTypeDef *canheader, uint8_t data[8]);
void GimbalBoard_ReceiveFusionInsSpeed(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void GimbalBoarf_ReceiveUIData(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);

/* 新增：发射机构板 -> 底盘板报文 */
void GimbalBoard_ReceiveShooterImuRate(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void GimbalBoard_ReceiveShooterImuAtt(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void GimbalBoard_ReceiveNucCmdPos(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void GimbalBoard_ReceiveNucCmdVel(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void GimbalBoard_ReceiveNucCmdAcc(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void GimbalBoard_ReceiveNucCmdMode(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);

void GimbalBoard_SendError(void);
void GimbalBoard_SendShootingState(void);
void GimbalBoard_SendState(void);
void GimbalBoard_SendSpeed(void);
void GimbalBoard_SendYawData(void);
void GimbalBoard_SendReferee(const uint8_t *RefereeRxBuf);
void Gimbal_Output(void);

/* 新增：底盘板 -> 发射机构板报文 */
void GimbalBoard_SendRobotState(void);
void GimbalBoard_SendGimbalFeedback(void);
void GimbalBoard_SendChassisQuatFrame0(void);
void GimbalBoard_SendChassisQuatFrame1(void);
/* 调试宏开启的状态 B 下，把 DT7 原始 DBUS 转发给发射机构板（复用原 0x010~0x012 格式） */
void GimbalBoard_SendDBUSRaw(void);

/* 新增：底盘板云台控制 */
void Gimbal_ControlInit(void);
void Gimbal_ControlUpdate(void);

/* 继电器 GPIO */
void Relay_Init(void);
void Relay_Set(int on);
int Relay_Get(void);
void Relay_TriggerOnce(void);

extern Gimbal_t Gimbal;

#endif
