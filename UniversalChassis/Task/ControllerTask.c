/**
 * @attention   采用UTF-8字符集编码
 * @brief       机器人遥控任务（新构型）
 * @authors     北工大PIP战队 樊郡捷
 * @version     v2.0
 * @details     DT7 接收机直连底盘板 USART3（DBUS）。
 *              S2 实际方向：上(值1)=状态A，中(值3)=失能，下(值2)=状态B。
 *              状态A：遥控控制底盘、yaw、大pitch；小pitch保持；禁止拨弹。
 *              状态B：宏关=小电脑键鼠控制（yaw/小pitch由NUC指令）；宏开=遥控器控制。
 *              左上方俯仰拨轮（CH4，原小陀螺）动作一次 -> 继电器锁存吸合。
 *              新规（调试相关）：
 *                1) 进入失能（S2 中位/遥控掉线）瞬间锁存大 pitch 编码器角度，
 *                   状态 B 的大 pitch 保持到该角度（见 ViewBigPitchDisableHold）。
 *                2) 状态 A / B 均禁止小陀螺（isSpinMode 恒为 RESET）。
 *              摇杆：左摇杆横=CH2 yaw、纵=CH3 pitch；右摇杆=底盘平移(CH0/CH1)。
 */

#include "header.h"

#define CONTROLLER_TASK_UPDATE_TICK 10

Controller_t Controller = {0};

uint8_t Controller_IsNormalControlEnabled(void)
{
    /* 状态 A 未装发射机构：发射机构板不存在/未供电，其错误位（高 16 位）不应影响底盘。
       状态 B 两板都在，错误位全部参与判断。 */
    uint32_t relevantErrors = Daemon.ErrorFlag;
    if (Controller.RobotState == ROBOT_STATE_A)
        relevantErrors &= 0x0000FFFFU;

    return (uint8_t)((Controller.isEnable == SET) &&
                     (Controller.RobotState != ROBOT_STATE_DISABLE) &&
                     (relevantErrors == 0U));
}

/// @brief 读取大 pitch 编码器角度（度，已按 BIG_PITCH_DM4310_DIR 修正方向）
/// @note  与 Gimbal.c 里 Gimbal.BigPitchEncDeg 的算法一致，调试时可对照两者
static float Controller_GetBigPitchEncoderDeg(void)
{
    return RAD2DEG(Gimbal.MotorBigPitch.MIT_Data.RealPosRad) * BIG_PITCH_DM4310_DIR;
}

/// @brief 大 pitch 编码器反馈是否在线（最近收到过 DM4310 反馈）
/// @note  锁存“失能位置”前先判断，避免上电还没收到反馈时把 0 当成角度锁存
static int Controller_BigPitchFeedbackValid(void)
{
    uint32_t now = HAL_GetTick();
    return (Gimbal.MotorBigPitch.LastOnlineTick != 0) &&
           ((now - Gimbal.MotorBigPitch.LastOnlineTick) <= MOTOR_FEEDBACK_TIMEOUT_MS);
}

/// @brief 锁存“失能位置”：把当前大 pitch 编码器角度记录下来
/// @return 1=本次锁存成功；0=反馈不在线，未锁存
static int Controller_LatchBigPitchDisableHold(void)
{
    if (!Controller_BigPitchFeedbackValid())
        return 0;

    Controller.ViewBigPitchDisableHold = Controller_GetBigPitchEncoderDeg();
    Controller.ViewBigPitchDisableHoldValid = 1;
    return 1;
}

static void Controller_UpdatePadMovement(void)
{
    Controller.Move.FB.Set.Raw = (RC_DBUS.Pad.CH1 - 1024) / 660.f * CHASSIS_SPEED;
    Controller.Move.LR.Set.Raw = -(RC_DBUS.Pad.CH0 - 1024) / 660.f * CHASSIS_SPEED;
    Controller.isSpinMode = RESET;
}

static void Controller_UpdateManualGimbal(void)
{
    /* 左摇杆横向：yaw 目标角速度积分 */
    if (Controller.ViewReady && abs(RC_DBUS.Pad.CH2 - 1024) > 4)
    {
        Controller.View.Yaw +=
            -(RC_DBUS.Pad.CH2 - 1024) / 660.f * YAW_SENSITY_PAD *
            (CONTROLLER_TASK_UPDATE_TICK / 1000.f);
    }

    /* 左摇杆纵向：按状态映射到大 pitch（A）或小 pitch（B 调试宏开启） */
    if (Controller.ViewReady)
    {
        int stick = RC_DBUS.Pad.CH3 - 1024;
        if (abs(stick) <= 20)
            stick = 0;
        float ratio = stick / 660.f;

        if (Controller.RobotState == ROBOT_STATE_A)
        {
            float target = Controller.View.BigPitchCenter +
                           ratio * BIG_PITCH_MANUAL_RANGE_DEG;
            target = ConstrainF(target,
                                Controller.View.BigPitchCenter + BIG_PITCH_MANUAL_RANGE_DEG,
                                Controller.View.BigPitchCenter - BIG_PITCH_MANUAL_RANGE_DEG);
            Controller.View.BigPitch = target;
        }
#if DEBUG_STATE_B_MANUAL_CTRL
        else if (Controller.RobotState == ROBOT_STATE_B)
        {
            float target = Controller.View.SmallPitchCenter +
                           ratio * SMALL_PITCH_MANUAL_RANGE_DEG;
            target = ConstrainF(target,
                                Controller.View.SmallPitchCenter + SMALL_PITCH_MANUAL_RANGE_DEG,
                                Controller.View.SmallPitchCenter - SMALL_PITCH_MANUAL_RANGE_DEG);
            Controller.View.SmallPitch = target;
        }
#endif
    }
}

static void Controller_UpdateMouseKeyboard(void)
{
    /* 状态B正常模式：键鼠来自小电脑（RC_Vision 0x016/0x017） */
    RC_Vision.EnableKeyBoardCtrl = 1;

    float MoveFB = 0, MoveLR = 0;

    if (Key_Update(&Keyboard.W) == KEY_PRESSED && Key_Update(&Keyboard.C) != KEY_PRESSED)
        MoveFB += CHASSIS_SPEED * 0.5f;
    else if (Key_Update(&Keyboard.W) == KEY_PRESSED && Key_Update(&Keyboard.C) == KEY_PRESSED)
        MoveFB += CHASSIS_SPEED * 0.25f;
    if (Key_Update(&Keyboard.S) == KEY_PRESSED && Key_Update(&Keyboard.C) != KEY_PRESSED)
        MoveFB += -CHASSIS_SPEED * 0.5f;
    else if (Key_Update(&Keyboard.S) == KEY_PRESSED && Key_Update(&Keyboard.C) == KEY_PRESSED)
        MoveFB += -CHASSIS_SPEED * 0.25f;
    if (Key_Update(&Keyboard.A) == KEY_PRESSED && Key_Update(&Keyboard.C) != KEY_PRESSED)
        MoveLR += CHASSIS_SPEED * 0.5f;
    else if (Key_Update(&Keyboard.A) == KEY_PRESSED && Key_Update(&Keyboard.C) == KEY_PRESSED)
        MoveLR += CHASSIS_SPEED * 0.25f;
    if (Key_Update(&Keyboard.D) == KEY_PRESSED && Key_Update(&Keyboard.C) != KEY_PRESSED)
        MoveLR += -CHASSIS_SPEED * 0.5f;
    else if (Key_Update(&Keyboard.D) == KEY_PRESSED && Key_Update(&Keyboard.C) == KEY_PRESSED)
        MoveLR += -CHASSIS_SPEED * 0.25f;

    if (MoveFB != 0 && MoveLR != 0)
    {
        MoveFB /= SQRT2;
        MoveLR /= SQRT2;
    }

    if (Key_Update(&Keyboard.Shift) == KEY_PRESSED &&
        PowerControl.Cap->Rx.capEnergy > 0.3f * 255.0f &&
        Key_Update(&Keyboard.C) != KEY_PRESSED)
    {
        Controller.isRapid = SET;
        MoveFB *= 2;
        MoveLR *= 2;
        Chassis.PowerLimitValue = Referee.RobotStatus.ChassisPowerLimit * 2;
    }
    else
    {
        Controller.isRapid = RESET;
        Chassis.PowerLimitValue = Referee.RobotStatus.ChassisPowerLimit * 0.8f - 5;
    }

    Controller.Move.FB.Set.Raw = MoveFB;
    Controller.Move.LR.Set.Raw = MoveLR;

    /* 状态 B 禁止小陀螺（用户确认）：键盘 Ctrl 不再切换底盘自转。
       如需恢复：在这里重新根据 Keyboard.Ctrl 置位/复位 isSpinMode，
       恢复 ChassisTask.c 里被注释掉的小陀螺分支，并删除主循环里的统一强制复位。 */
    Controller.isSpinMode = RESET;

    if (Key_Update(&Keyboard.Z) == KEY_LONG_PRESS)
        Controller.isHurtFeedbackOn = !Controller.isHurtFeedbackOn;
}

static void Controller_UpdateNucTargets(void)
{
    uint32_t now = HAL_GetTick();
    int nucValid = (Gimbal.NucCmdTick != 0) &&
                   ((now - Gimbal.NucCmdTick) <= GIMBAL_NUC_CMD_TIMEOUT_MS) &&
                   (Gimbal.NucRunning != 0);

    if (!nucValid)
    {
        Controller.View.YawRateFF = 0.0f;
        Controller.View.PitchRateFF = 0.0f;
        return;
    }

    const float dt = CONTROLLER_TASK_UPDATE_TICK / 1000.f;

    /* yaw 指令（rad -> deg）；与参考仓库一致：模式决定位置/速度，enable 位仅用于速度前馈 */
    if (Gimbal.NucYawMode == 0 || Gimbal.NucYawMode == 2)
    {
        Controller.View.Yaw = RAD2DEG(Gimbal.NucYawPosRad);
        Controller.View.YawRateFF =
            (Gimbal.NucYawFlags & 0x02U) ? RAD2DEG(Gimbal.NucYawVelRad) : 0.0f;
    }
    else if (Gimbal.NucYawMode == 1)
    {
        Controller.View.Yaw += RAD2DEG(Gimbal.NucYawVelRad) * dt;
        Controller.View.YawRateFF = RAD2DEG(Gimbal.NucYawVelRad);
    }

    /* pitch 指令只作用到小 pitch（rad -> deg） */
    if (Gimbal.NucPitchMode == 0 || Gimbal.NucPitchMode == 2)
    {
        Controller.View.SmallPitch = RAD2DEG(Gimbal.NucPitchPosRad);
        Controller.View.PitchRateFF =
            (Gimbal.NucPitchFlags & 0x02U) ? RAD2DEG(Gimbal.NucPitchVelRad) : 0.0f;
    }
    else if (Gimbal.NucPitchMode == 1)
    {
        Controller.View.SmallPitch += RAD2DEG(Gimbal.NucPitchVelRad) * dt;
        Controller.View.PitchRateFF = RAD2DEG(Gimbal.NucPitchVelRad);
    }
}

static void Controller_LatchView(int state)
{
    if (state == ROBOT_STATE_A)
    {
        /* 状态 A：yaw / 大 pitch 编码器反馈。
           进入 A 时把大 pitch 摇杆中心锁在当前角，之后左摇杆纵向在中心 ±范围 内控制。 */
        Controller.View.Yaw = Motor_GetPositionDegree(&Gimbal.MotorYaw);
        Controller.View.BigPitch = Controller_GetBigPitchEncoderDeg();
        Controller.View.BigPitchCenter = Controller.View.BigPitch;
        Controller.View.SmallPitch =
            RAD2DEG(Gimbal.MotorSmallPitch.MIT_Data.RealPosRad) * SMALL_PITCH_DM4310_DIR;
        Controller.View.SmallPitchCenter = Controller.View.SmallPitch;
        Controller.ViewReady = 1;
    }
    else if (state == ROBOT_STATE_B)
    {
        /* 状态 B 的大 pitch 保持目标 = 进入失能时锁存的位置，不是进入 B 时的当前角。
           调试看：Controller.View.BigPitch 应等于 Controller.ViewBigPitchDisableHold。
           上电后若没经历过失能（Valid=0），退回用当前角并补锁存一次。 */
        if (Controller.ViewBigPitchDisableHoldValid)
        {
            Controller.View.BigPitch = Controller.ViewBigPitchDisableHold;
        }
        else
        {
            Controller.View.BigPitch = Controller_GetBigPitchEncoderDeg();
            Controller.ViewBigPitchDisableHold = Controller.View.BigPitch;
            Controller.ViewBigPitchDisableHoldValid = 1;
        }
        Controller.View.BigPitchCenter = Controller.View.BigPitch;

        /* yaw / 小 pitch 等发射机构 IMU 有效后再初始化 */
        uint32_t now = HAL_GetTick();
        if (Gimbal.LastShooterImuTick != 0 &&
            (now - Gimbal.LastShooterImuTick) <= GIMBAL_IMU_TIMEOUT_MS)
        {
            Controller.View.Yaw = Gimbal.ShooterImuYawDeg;
            Controller.View.SmallPitch = Gimbal.ShooterImuPitchDeg;
            Controller.View.SmallPitchCenter = Gimbal.ShooterImuPitchDeg;
            Controller.ViewReady = 1;
        }
        else
        {
            Controller.View.Yaw = 0.0f;
            Controller.View.SmallPitch = 0.0f;
            Controller.View.SmallPitchCenter = 0.0f;
            Controller.ViewReady = 0;
        }
    }
    else
    {
        /* 进入失能（S2 中位 / 遥控掉线）：锁存此刻大 pitch 的编码器角度 = “失能位置”。
           注意控制顺序：随后 Gimbal_ControlUpdate 会给 DM4310 发 Disable（不保持力矩），
           所以这里锁存的就是失能瞬间的位置；之后进入状态 B 时大 pitch 保持到该角度。 */
        Controller_LatchBigPitchDisableHold();
        Controller.ViewReady = 0;
    }

    Controller.View.YawRateFF = 0.0f;
    Controller.View.PitchRateFF = 0.0f;
}

void ControllerTask(void const *argument)
{
    uint32_t PreviousWakeTime = osKernelSysTick();

    Mouse_Init();
    Keyboard_Init();
    RC_DBUS_Init();
    RC_Vision_Init();

    Controller.isEnable = RESET;
    Controller.RobotState = ROBOT_STATE_DISABLE;
    Controller.ViewReady = 0;
    /* 大 pitch “失能位置”锁存：上电清零，等第一次进入失能（或上电就在失能且反馈上线）时锁存 */
    Controller.ViewBigPitchDisableHold = 0.0f;
    Controller.ViewBigPitchDisableHoldValid = 0;
    Controller.isSpinMode = RESET;
    Controller.isRapid = RESET;
    Controller.isHurtFeedbackOn = SET;
    Controller.Move.FB.Set.Raw = 0;
    Controller.Move.LR.Set.Raw = 0;
    Controller.Move.FB.Set.Limited = 0;
    Controller.Move.LR.Set.Limited = 0;
    Controller.Move.FB.Set.Ramped = 0;
    Controller.Move.LR.Set.Ramped = 0;
    Controller.Move.FB.Real = 0;
    Controller.Move.LR.Real = 0;

    int LastState = ROBOT_STATE_DISABLE;
    int wheelInitialized = 0;
    int wheelPrev = 1024;

    while (1)
    {
        osDelayUntil(&PreviousWakeTime, CONTROLLER_TASK_UPDATE_TICK);

        uint32_t NowTick = HAL_GetTick();
        int rcOnline = (NowTick - RC_DBUS.LastOnlineTick) < 100;

        int newState = ROBOT_STATE_DISABLE;
        if (rcOnline)
        {
            if (RC_DBUS.Pad.S2 == RC_DBUS_S2_STATE_A)
                newState = ROBOT_STATE_A;
            else if (RC_DBUS.Pad.S2 == RC_DBUS_S2_STATE_B)
                newState = ROBOT_STATE_B;
            else
                newState = ROBOT_STATE_DISABLE;
        }

        Controller.RobotState = newState;
        Controller.isEnable = (newState != ROBOT_STATE_DISABLE) ? SET : RESET;

        /* 继电器：左上方俯仰拨轮（原小陀螺，CH4）波动一次即锁存吸合 */
        if (rcOnline)
        {
            if (!wheelInitialized)
            {
                wheelPrev = RC_DBUS.Pad.CH4;
                wheelInitialized = 1;
            }
            if (abs(RC_DBUS.Pad.CH4 - wheelPrev) > RELAY_WHEEL_TRIGGER_DELTA)
            {
                Relay_TriggerOnce();
            }
            wheelPrev = RC_DBUS.Pad.CH4;
        }

        /* 状态切换：锁存目标角，清 PID（由 Gimbal 控制任务检测状态变化后清） */
        if (newState != LastState)
        {
            Controller_LatchView(newState);
            Controller.isSpinMode = RESET;
            Controller.isRapid = RESET;
            LastState = newState;
        }

        /* 状态 B：等发射机构 IMU 有效，再锁存当前姿态作为初始目标 */
        if (newState == ROBOT_STATE_B && !Controller.ViewReady)
        {
            if (Gimbal.LastShooterImuTick != 0 &&
                (NowTick - Gimbal.LastShooterImuTick) <= GIMBAL_IMU_TIMEOUT_MS)
            {
                Controller.View.Yaw = Gimbal.ShooterImuYawDeg;
                Controller.View.SmallPitch = Gimbal.ShooterImuPitchDeg;
                Controller.View.SmallPitchCenter = Gimbal.ShooterImuPitchDeg;
                Controller.ViewReady = 1;
            }
        }

        if (newState == ROBOT_STATE_DISABLE)
        {
            Controller.Move.FB.Set.Raw = 0;
            Controller.Move.LR.Set.Raw = 0;
            Controller.isSpinMode = RESET;
            Controller.isRapid = RESET;
            Controller.ViewReady = 0;
            Controller.View.YawRateFF = 0;
            Controller.View.PitchRateFF = 0;
            RC_Vision.EnableKeyBoardCtrl = 0;

            /* 上电后一直处于失能（状态没变过、LatchView 没被调用）时，
               等大 pitch 反馈上线后锁存一次作为“失能位置”。
               已经有锁存值就不再更新，确保记录的是“进入失能瞬间”的角度。 */
            if (!Controller.ViewBigPitchDisableHoldValid)
                Controller_LatchBigPitchDisableHold();
        }
        else if (newState == ROBOT_STATE_A ||
                 (newState == ROBOT_STATE_B && DEBUG_STATE_B_MANUAL_CTRL))
        {
            /* 遥控器控制 */
            Controller_UpdatePadMovement();
            Controller_UpdateManualGimbal();
            RC_Vision.EnableKeyBoardCtrl = 0;

#if DEBUG_STATE_B_MANUAL_CTRL
            if (newState == ROBOT_STATE_B)
                GimbalBoard_SendDBUSRaw();
#endif
        }
        else /* 状态 B 正常模式：小电脑键鼠 */
        {
            Controller_UpdateMouseKeyboard();
            if (Controller.ViewReady)
                Controller_UpdateNucTargets();
        }

        /* 新规：状态 A / 状态 B 均禁止小陀螺自转，这里统一强制复位，
           避免任何状态源残留置位（调试时 Keil Watch 看 Controller.isSpinMode 应恒为 0）。 */
        Controller.isSpinMode = RESET;

        /* 打滑抑制依赖发射机构板回传的 FusionINS 速度（0x041）。
           状态 A 发射机构板不在/未供电，不能在速度=0 时把底盘限制到 ±1m/s，
           所以仅在状态 B 且速度数据新鲜时启用打滑抑制。 */
        int fusionSpeedOk = (Controller.RobotState == ROBOT_STATE_B) &&
                            (Gimbal.LastFusionSpeedTick != 0) &&
                            ((NowTick - Gimbal.LastFusionSpeedTick) <= 200U);
        if (fusionSpeedOk)
        {
            Controller.Move.FB.Set.Limited = ConstrainF(
                Controller.Move.FB.Set.Raw,
                FusionINS.Robot.Speed.FB + CHASSIS_SLIDE_CONSTRAIN_INTERVAL,
                FusionINS.Robot.Speed.FB - CHASSIS_SLIDE_CONSTRAIN_INTERVAL);
            Controller.Move.LR.Set.Limited = ConstrainF(
                Controller.Move.LR.Set.Raw,
                FusionINS.Robot.Speed.LR + CHASSIS_SLIDE_CONSTRAIN_INTERVAL,
                FusionINS.Robot.Speed.LR - CHASSIS_SLIDE_CONSTRAIN_INTERVAL);
        }
        else
        {
            Controller.Move.FB.Set.Limited = Controller.Move.FB.Set.Raw;
            Controller.Move.LR.Set.Limited = Controller.Move.LR.Set.Raw;
        }
        RampF(Controller.Move.FB.Set.Limited, &Controller.Move.FB.Set.Ramped,
              CHASSIS_SPEED_RAMP * (CONTROLLER_TASK_UPDATE_TICK / 1000.f));
        RampF(Controller.Move.LR.Set.Limited, &Controller.Move.LR.Set.Ramped,
              CHASSIS_SPEED_RAMP * (CONTROLLER_TASK_UPDATE_TICK / 1000.f));

        /* 向发射机构板同步状态以及底盘姿态（yaw/pitch 反馈在 ChassisTask 2ms 发送） */
        GimbalBoard_SendRobotState();
        GimbalBoard_SendChassisQuatFrame0();
        GimbalBoard_SendChassisQuatFrame1();
    }
}
