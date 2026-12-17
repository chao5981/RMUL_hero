#ifndef _UI_TASK_H_
#define _UI_TASK_H_

/**
 * @attention   采用UTF-8字符集编码
 */

#include "stdint.h"
#include "cmsis_os.h"

#define UI_COLOR_MAIN 0 // 红蓝主色
#define UI_COLOR_YELLOW 1
#define UI_COLOR_GREEN 2
#define UI_COLOR_ORANGE 3
#define UI_COLOR_PURPLISH_RED 4 // 紫红色
#define UI_COLOR_PINK 5
#define UI_COLOR_CYAN 6 // 青色
#define UI_COLOR_BLACK 7
#define UI_COLOR_WHITE 8

typedef struct
{
    struct
    {
        uint8_t FrictionOn;
        uint8_t SpinMode;
        uint8_t AimingOn;
        uint8_t ShootingState;
        uint8_t AimingLocked;
    } State;
    struct
    {
        uint8_t FrictionOn;
        uint8_t SpinMode;
        uint8_t AimingOn;
        uint8_t ShootingState;
        uint8_t AimingLocked;
    } LastState;
    uint8_t IsStateChanged;
    uint8_t IsForceUpdate;
} UiState_t;

void UiTask(void const *argument);

extern UiState_t UiState;

#endif
