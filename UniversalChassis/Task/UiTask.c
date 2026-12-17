/**
 * @attention   采用UTF-8字符集编码
 * @file        UiTask.c
 * @brief       UI显示任务
 * @authors     北工大PIP战队 季可斌
 * @version     v1.0
 * @date        2026-03-30
 * @details     负责操作手界面(UI)的状态管理与动态刷新。
 *              - 每周期轮询机器人状态 (摩擦轮、小陀螺、自瞄、射击、视觉锁定)状态发生变化时才刷新 dynamic1
 *              - 实时刷新 dynamic2 更新超级电容能量等动态数值
 *              - 防止操作手意外清除所有ui，每10秒强制重新初始化并全量刷新一次
 */

#include "Header.h"

#include "ui.h"

UiState_t UiState = {0};

typedef enum
{
    ENABLE_TO_SHOOT = 0xA8,
    DISABLE_TO_SHOOT = 0xB0
} ShootingPremision_t;

uint32_t PreviousWakeTime;

void UiInit(void)
{
    ui_init_g_Ungroup();
    ui_init_g_dynamic1();
    ui_init_g_dynamic2();
    ui_init_g_text1();
    ui_init_g_text2();
}

void UiStateUpdate(void)
{
    UiState.LastState.FrictionOn = UiState.State.FrictionOn;
    UiState.LastState.SpinMode = UiState.State.SpinMode;
    UiState.LastState.AimingOn = UiState.State.AimingOn;
    UiState.LastState.ShootingState = UiState.State.ShootingState;
    UiState.LastState.AimingLocked = UiState.State.AimingLocked;

    UiState.State.FrictionOn = Gimbal.FrictionOn + ChassisShooting.isFritionRealOn;
    UiState.State.SpinMode = Controller.isSpinMode;
    UiState.State.AimingOn = Gimbal.AimingOn;
    UiState.State.ShootingState = ChassisShooting.State;
    UiState.State.AimingLocked = Gimbal.ShootingPremision;
    ui_g_dynamic1_friction_state->color = UiState.State.FrictionOn ? (ChassisShooting.isFritionRealOn ? UI_COLOR_GREEN :UI_COLOR_PURPLISH_RED) : UI_COLOR_WHITE;
    ui_g_dynamic1_spin_state->color = UiState.State.SpinMode ? UI_COLOR_GREEN : UI_COLOR_WHITE;
    ui_g_dynamic1_aiming_state->color = UiState.State.AimingOn ? UI_COLOR_GREEN : UI_COLOR_WHITE;
    ui_g_dynamic1_shooting_state->color = UiState.State.ShootingState == FEEDER_STATE_FATAL_ERROR ? UI_COLOR_PURPLISH_RED : UI_COLOR_WHITE;
    ui_g_dynamic1_lock_state->color = (UiState.State.AimingLocked == ENABLE_TO_SHOOT) ? UI_COLOR_GREEN : UI_COLOR_WHITE;
    UiState.IsStateChanged = (UiState.State.FrictionOn != UiState.LastState.FrictionOn) ||
                             (UiState.State.SpinMode != UiState.LastState.SpinMode) ||
                             (UiState.State.AimingOn != UiState.LastState.AimingOn) ||
                             (UiState.State.ShootingState != UiState.LastState.ShootingState) ||
                             (UiState.State.AimingLocked != UiState.LastState.AimingLocked);
    ui_g_dynamic2_yaw_float->number = (int)(Gimbal.Yaw * 1000);
    ui_g_dynamic2_pitch_float->number = (int)(Gimbal.Pitch * 1000);
    // ui_g_dynamic2_roll_float->number = (int)(Gimbal.Roll * 1000
    ui_g_dynamic2_supercap_float->number = (int)(PowerControl.Cap->Rx.capEnergy * 1000);
    ui_g_dynamic2_scapline->end_x = ui_g_dynamic2_scapline->start_x + (int)(PowerControl.Cap->Rx.capEnergy * 1.5);
}

void UiUpdateAll(void)
{
    ui_update_g_Ungroup();
    ui_update_g_dynamic1();
    ui_update_g_dynamic2();
    ui_update_g_text1();
    ui_update_g_text2();
}

/// @brief 动态ui 状态发生变化才更新。防止出现意外，所有ui 5秒强制刷新一次。
/// @param argument
void UiTask(void const *argument)
{
    PreviousWakeTime = osKernelSysTick();

    ui_self_id = Referee.RobotStatus.RobotId;

    UiInit();
    // UiStateUpdate();
    // UiUpdateAll();

    uint32_t LastForceUpdateTick = HAL_GetTick();

    while (1)
    {
        uint32_t NowTick = HAL_GetTick();
        ui_self_id = Referee.RobotStatus.RobotId;

        osDelayUntil(&PreviousWakeTime, 100);

        UiStateUpdate();
        if (UiState.IsStateChanged)
        {
            ui_update_g_dynamic1();
        }

        UiState.IsForceUpdate = (NowTick - LastForceUpdateTick >= 10000);
        if (UiState.IsForceUpdate)
        {
            UiInit();
            LastForceUpdateTick = NowTick;
        }
        ui_update_g_dynamic2();
    }
}
