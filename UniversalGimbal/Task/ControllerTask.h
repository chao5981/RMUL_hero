#ifndef _CONTROLLER_TASK_H_
#define _CONTROLLER_TASK_H_

/**
 * @attention   采用UTF-8字符集编码
 */

#include "stdint.h"
#include "cmsis_os.h"

#include "MouseKeyboard.h"
#include "VisionTask.h"

#define RC_DBUS_S2_PAD_CTRL 1
#define RC_DBUS_S2_COMPUTER_CTRL 2
#define RC_DBUS_S2_DISABLE_CTRL 3

#define RC_SBUS_ET08A_SC_PAD_CTRL 1
#define RC_SBUS_ET08A_SC_COMPUTER_CTRL 3
#define RC_SBUS_ET08A_SC_DISABLE_CTRL 2

#define RC_VTM_Switch_PAD_CTRL 0
#define RC_VTM_Switch_COMPUTER_CTRL 2
#define RC_VTM_Switch_DISABLE_CTRL 1

#define RC_COMPUTERDATA_FROM_VTM 1
#define RC_COMPUTERDATA_FROM_PC 2

typedef struct
{
    int isEnable;   //仅映射使能拨杆
    int isMaster;   //总开关 不失能且无严重错误
    int isSpinMode;

    struct
    {
        Key_t Up;
        Key_t Down;
    } PadS1;
    int FrictionOn;
    int ShootingOn;
    int LastShootingOn;
    int isBossMode; // 老板键 开启后忽略裁判系统的限制

    int AimingOn;
    VisionMode_t VisionMode;

    struct
    {
        struct
        {
            float Set;
            float Real;
        } FB; // Front Back
        struct
        {
            float Set;
            float Real;
        } LR; // Left Right
    } Move;   // m/s

    struct
    {
        float Yaw;
        float Pitch;
        float YawVisionOffset;
        float PitchVisionOffset;
        float YawVisionOffset_LittlePowerRune;
        float PitchVisionOffset_LittlePowerRune;
    } View; // degree

    struct 
    {
        uint8_t isUseNUC;
        uint8_t YawCtrlMode;
        uint8_t PitchCtrlMode;
    } GimbalCtrlMode;
    
    uint8_t ComputerDataSource;

    int isGimbalLockOn;
} Controller_t;

void ControllerTask(void const *argument);
uint8_t Controller_IsNormalControlEnabled(void);

extern Controller_t Controller;

#endif
