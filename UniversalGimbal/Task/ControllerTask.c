/**
 * @attention   采用UTF-8字符集编码
 * @brief       机器人遥控任务（发射机构板，新构型）
 * @authors     北工大PIP战队 樊郡捷
 * @version     v2.0
 * @details     新构型下发射机构板不再直接接遥控接收机：
 *              - 使能/状态来自底盘板 0x036 报文（仅状态 B 使能）；
 *              - 调试宏关闭：使用小电脑键鼠（NUC 0xB201/0xB202 -> Mouse/Keyboard）；
 *              - 调试宏开启：使用底盘板转发的 DT7 原始 DBUS（S1 控制摩擦轮/开火）。
 *              本任务只负责摩擦轮使能和开火请求，yaw/pitch 控制已移到底盘板。
 */

#include "header.h"

#define CONTROLLER_TASK_UPDATE_TICK 10

Controller_t Controller = {0};

uint8_t Controller_IsNormalControlEnabled(void)
{
    return (uint8_t)(Controller.isMaster == SET);
}

static void Controller_MouseKeyboard(void)
{
    if (Key_Update(&Mouse.R) == KEY_PRESSED)
        Controller.AimingOn = SET;
    else
        Controller.AimingOn = RESET;

    /* 摩擦轮开关：兼容键盘 R 与 F 长按 */
    if (Key_Update(&Keyboard.R) == KEY_LONG_PRESS ||
        Key_Update(&Keyboard.F) == KEY_LONG_PRESS)
        Controller.FrictionOn = !Controller.FrictionOn;

    if (Key_Update(&Mouse.L) == KEY_PRESSED && Controller.FrictionOn == SET)
        Controller.ShootingOn = SET;
    else
        Controller.ShootingOn = RESET;

    if (Key_Update(&Keyboard.V) == KEY_LONG_PRESS)
    {
        if (Controller.VisionMode == VISION_MODE_ARMOR)
            Controller.VisionMode = VISION_MODE_POWER_RUNE_LITTLE;
        else if (Controller.VisionMode == VISION_MODE_POWER_RUNE_LITTLE)
            Controller.VisionMode = VISION_MODE_POWER_RUNE_BIG;
        else
            Controller.VisionMode = VISION_MODE_ARMOR;
    }

    if (Key_Update(&Keyboard.B) == KEY_LONG_PRESS)
        Controller.isBossMode = !Controller.isBossMode;
}

static void Controller_Pad_DBUS(void)
{
    /* 调试模式：S1 上长按(释放)切摩擦轮，S1 下按住开火；拨轮已改为继电器触发，不用于瞄准 */
    Controller.AimingOn = RESET;

    Controller.PadS1.Up.Value = (RC_DBUS.Pad.S1 == RC_DBUS_S1_UP);
    if (Key_Update(&Controller.PadS1.Up) == KEY_LONG_PRESS)
        Controller.FrictionOn = !Controller.FrictionOn;

    Controller.PadS1.Down.Value = (RC_DBUS.Pad.S1 == RC_DBUS_S1_DOWN);
    if (Key_Update(&Controller.PadS1.Down) == KEY_PRESSED && Controller.FrictionOn == SET)
        Controller.ShootingOn = SET;
    else
        Controller.ShootingOn = RESET;
}

void ControllerTask(void const *argument)
{
    uint32_t PreviousWakeTime = osKernelSysTick();

    Mouse_Init();
    Keyboard_Init();

    Controller.isEnable = RESET;
    Controller.isMaster = RESET;
    Controller.FrictionOn = RESET;
    Controller.ShootingOn = RESET;
    Controller.AimingOn = RESET;
    Controller.isBossMode = RESET;
    Controller.VisionMode = VISION_MODE_ARMOR;
    Controller.PadS1.Up.Value = 0;
    Controller.PadS1.Down.Value = 0;

    Key_Init(&Controller.PadS1.Up, 0);
    Key_Init(&Controller.PadS1.Down, 0);

    /* NUC 键鼠（0xB201/0xB202）映射到全局 Mouse/Keyboard */
    NUC.EnableKeyBoardCtrl = 1;

    while (1)
    {
        osDelayUntil(&PreviousWakeTime, CONTROLLER_TASK_UPDATE_TICK);

        uint32_t NowTick = HAL_GetTick();

        /* 使能状态来自底盘板状态通知 */
        int stateBEnabled = (Chassis.LastStateTick != 0) &&
                            ((NowTick - Chassis.LastStateTick) <= 200U) &&
                            (Chassis.RobotState == ROBOT_STATE_B) &&
                            (Chassis.isEnable != 0);

        Controller.isEnable = stateBEnabled ? SET : RESET;
        Controller.isMaster = (Controller.isEnable && !Daemon.ErrorFlag) ? SET : RESET;

        if (!Controller.isMaster)
        {
            Controller.FrictionOn = RESET;
            Controller.ShootingOn = RESET;
            Controller.AimingOn = RESET;
            continue;
        }

#if DEBUG_STATE_B_MANUAL_CTRL
        if ((NowTick - RC_DBUS.LastOnlineTick) > 100U)
        {
            /* 调试模式下遥控数据超时，松开所有拨杆状态避免“卡住开火” */
            Controller.PadS1.Up.Value = 0;
            Controller.PadS1.Down.Value = 0;
            Key_Update(&Controller.PadS1.Up);
            Key_Update(&Controller.PadS1.Down);
            Controller.AimingOn = RESET;
            Controller.ShootingOn = RESET;
        }
        else
        {
            Controller_Pad_DBUS();
        }
#else
        Controller_MouseKeyboard();
#endif
    }
}
