#ifndef _SHOOTING_TASK_H_
#define _SHOOTING_TASK_H_

/**
 * @attention   采用UTF-8字符集编码
 */

#include "stdint.h"
#include "cmsis_os.h"

#include "DjiMotor.h"
#include "UniversalPID.h"
#include "UniversalFilter.h"

#define SHOOTING_FRI_L 0
#define SHOOTING_FRI_R 1

// #define FRICTIONSETSPEED 4800
// #define FRICTIONDEPLOYSETSPEED 7000
#define RULESETSINITPEED    12.f
#define MYSETINITLOWESTSPEED 11.f

#define HXJSERVO_YAW_ANGLE_INIT     87.0
#define HXJSERVO_PITCH_ANGLE_INIT   135.0
#define HXJSERVO_YAW_ANGLE_TARGET   -114.0
#define HXJSERVO_PITCH_ANGLE_TARGET 105.0

/**
 * @brief 向底盘发送的命令
 */
typedef enum 
{
    GIMBAL_CMD_DISABLE          = 0,    // 0. 禁用拨弹盘
    GIMBAL_CMD_ENABLE           = 1,    // 1. 使能拨弹盘
    GIMBAL_CMD_SHOOT_ONE        = 2,    // 2. 请求发射一次
    //GIMBAL_CMD_CLEAR_STUCK      = 3,    // 3. 清除卡弹计数器
    //GIMBAL_CMD_MANUAL_RESET     = 4,    // 4. 致命错误中手动复位
} GimbalCommand_e;

typedef struct
{
    struct
    {
        M3508_t Motor;
        LPF_1stOrderIIR_t SpeedFilter;
        PID_t SpeedPID;
    } Friction[2];

    struct
    {
        M3508_t Motor;
        PID_t SpeedPID;
    } Friction_Synchronize[2];
    
    struct
    {
        int PrevTick;
    } Feeding;

    struct 
    {
        int SightYawOn;
        int PreSightYaw;

        int SightPitchOn;
        int PreSightPitch;
    } Sight;

    int Feeding_Period_Tick;

    int isFritionRealOn;

    uint8_t Errflag;

    uint32_t LastFeedingTick;

} Shooting_t;

void ShootingTask(void const *argument);

extern int FRICTIONDEPLOYSETSPEED;
extern int FRICTIONSETSPEED;

extern Shooting_t Shooting;

#endif
