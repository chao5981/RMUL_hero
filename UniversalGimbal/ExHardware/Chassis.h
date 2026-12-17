#ifndef _CHASSIS_H_
#define _CHASSIS_H_

/**
 * @attention   采用UTF-8字符集编码
 */

#include "stm32f4xx_hal.h"
#include "stdint.h"
#include "ShootingTask.h"

typedef struct
{
    uint32_t LastOnlineTick;

    int isSpinMode;

    /* 新构型：底盘板状态通知（0x036） */
    int RobotState;
    int isEnable;
    int isMaster;
    int RelayOn;
    int DebugManual;
    uint32_t LastStateTick;

    /* 新构型：底盘板读取的 yaw/pitch（0x060，供回传小电脑） */
    float GimbalFbYaw;
    float GimbalFbPitch;
    uint32_t LastGimbalFbTick;

    /* 新构型：底盘姿态四元数（0x061/0x062，供 NUC 协议） */
    float ChassisQ[4];
    uint32_t LastChassisQTick;
} Chassis_t;

void ChassisBoard_ReceiveError(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void ChassisBoard_ReceiveState(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void ChassisBoard_ReceiveShootingError(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void ChassisBoard_ReceiveSpeed(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void ChassisBoard_ReceiveYawData(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void GimbalBoard_ReceiveRefereeBuf1(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void GimbalBoard_ReceiveRefereeBuf2(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);

/* 新构型新增接收 */
void ChassisBoard_ReceiveDBUSRaw(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void ChassisBoard_ReceiveRobotState(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void ChassisBoard_ReceiveGimbalFeedback(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void ChassisBoard_ReceiveChassisQuat0(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void ChassisBoard_ReceiveChassisQuat1(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);

void ChassisBoard_SendDBUS(void);
void ChassisBoard_SendSBUS(void);
void ChassisBoard_SendVTM(void);
void ChassisBoard_SendRcVision(void);
void ChassisBoard_SendYawOutput(float YawCurrentSet);
void ChassisBoard_SendError(void);
void ChassisBoard_SendState(void);
void ChassisBoard_SendShooting(GimbalCommand_e cmd);
void ChassisBoard_SendFusionInsSpeed(void);
void ChassisBoard_SendDebug(void);

/* 新构型新增发送 */
void ChassisBoard_SendNucGimbalCommand(void);
void ChassisBoard_SendShooterImuRate(float YawRateDeg, float PitchRateDeg);
void ChassisBoard_SendShooterImuAtt(float YawDeg, float PitchDeg);

extern Chassis_t Chassis;

#endif
