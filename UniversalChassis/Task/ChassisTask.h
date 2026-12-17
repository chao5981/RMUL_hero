#ifndef _CHASSIS_TASK_H_
#define _CHASSIS_TASK_H_

/**
 * @attention   采用UTF-8字符集编码
 */

#include "stdint.h"
#include "cmsis_os.h"

#include "UniversalPID.h"
#include "DjiMotor.h"

#define WHEEL_FL 0 // Wheel Front Left
#define WHEEL_FR 1 // Wheel Front Right
#define WHEEL_RL 2 // Wheel Rear Left
#define WHEEL_RR 3 // Wheel Rear Right

typedef struct
{
    struct
    {
        M3508_t Motor;
        GM6020_t YawMotor;
        PID_t SpeedPID;
        uint32_t ForwardDierction;
        float PowerEsm; // 轮子当前功率，单位W
    } Wheel[4];

    struct
    {
        struct
        {
            int Set;
            int Real;
        } FB;
        struct
        {
            int Set;
            int Real;
        } LR;
        struct
        {
            int Set;
            int Real;
        } CCW_CW; // Counter clockwise  Clockwise
    } Move;       // RPM

    float HurtFeedbackAngle;

    float ChassisEsmPower; // 底盘当前功率，单位W

    float PowerLimitValue; // 功率限制值，单位W
    PID_t FollowPID;
} Chassis_t;

void ChassisTask(void const *argument);

extern Chassis_t Chassis;

#endif
