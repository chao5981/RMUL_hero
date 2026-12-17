/**
 * @attention   采用UTF-8字符集编码
 * @brief       云台接口（新构型：yaw + 大 pitch + 小 pitch 全部在底盘板控制）
 * @authors     北工大PIP战队 樊郡捷
 * @version     v2.0
 * @details     负责实现上下板通信逻辑、三轴云台闭环、继电器控制。
 *              状态 A：yaw/大pitch 用编码器反馈；小pitch 使能并保持位置。
 *              状态 B：yaw/小pitch 用发射机构 IMU 反馈；大pitch 保持位置。
 */

#include "header.h"

Gimbal_t Gimbal;

/* ===================== 继电器 GPIO ===================== */

void Relay_Init(void)
{
    /* TODO: 若 RELAY_GPIO_Port 不是 GPIOB，请同步修改这里的时钟使能 */
    __HAL_RCC_GPIOB_CLK_ENABLE();

    GPIO_InitTypeDef GPIO_InitStruct = {0};
    HAL_GPIO_WritePin(RELAY_GPIO_Port, RELAY_Pin, RELAY_OFF_LEVEL);
    GPIO_InitStruct.Pin = RELAY_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(RELAY_GPIO_Port, &GPIO_InitStruct);

    Gimbal.RelayOn = 0;
}

void Relay_Set(int on)
{
    Gimbal.RelayOn = on ? 1 : 0;
    HAL_GPIO_WritePin(RELAY_GPIO_Port, RELAY_Pin, on ? RELAY_ON_LEVEL : RELAY_OFF_LEVEL);
}

int Relay_Get(void)
{
    return Gimbal.RelayOn;
}

/// @brief 继电器触点只吸合一次，之后保持（用户要求不自动关闭）
void Relay_TriggerOnce(void)
{
    if (!Gimbal.RelayOn)
        Relay_Set(1);
}

/* ===================== 初始化 ===================== */

void Gimbal_ControlInit(void)
{
    DM4310_Init(&Gimbal.MotorBigPitch, BIG_PITCH_DM4310_RX_ID, BIG_PITCH_DM4310_TX_ID,
                DM4310_MIT_KP, DM4310_MIT_KD);
    DM4310_Init(&Gimbal.MotorSmallPitch, SMALL_PITCH_DM4310_RX_ID, SMALL_PITCH_DM4310_TX_ID,
                DM4310_MIT_KP, DM4310_MIT_KD);

    PID_InitStruct_t PID_InitParam = {0};
    PID_InitParam.DeltaTime = 0.002f;
    PID_InitParam.DifferentialFreqDiv = 1;

    // yaw 位置环：输入目标角(deg) 与编码器/IMU 角(deg)，输出目标角速度(deg/s)
    PID_InitParam.kP = YAW_POS_KP;
    PID_InitParam.kI = YAW_POS_KI;
    PID_InitParam.kD = YAW_POS_KD;
    PID_InitParam.CircleResolution = 360.0f;
    PID_InitParam.MaxError = 180.0f;
    PID_InitParam.MaxOutput = YAW_POS_MAX_OUT;
    PID_InitParam.I_Max = 0.0f;
    PID_InitParam.DeadBand = 0.0f;
    PID_InitParam.IntegralBand = 0.0f;
    PID_Init(&Gimbal.YawPosPID, &PID_InitParam);

    // yaw 速度环：输入角速度(deg/s)，输出 GM6020 电流指令
    PID_InitParam.kP = YAW_SPEED_KP;
    PID_InitParam.kI = YAW_SPEED_KI;
    PID_InitParam.kD = YAW_SPEED_KD;
    PID_InitParam.CircleResolution = 0.0f;
    PID_InitParam.MaxError = 1000.0f;
    PID_InitParam.MaxOutput = YAW_SPEED_MAX_OUT;
    PID_InitParam.I_Max = 0.0f;
    PID_InitParam.DeadBand = 0.0f;
    PID_InitParam.IntegralBand = 1000.0f;
    PID_Init(&Gimbal.YawSpeedPID, &PID_InitParam);

    /* ================= 大 pitch PID（独立参数：BIG_PITCH_*，见 RobotConfig.h） ================= */
    // 大 pitch 位置环：输入角度(deg)，输出目标角速度(deg/s)
    PID_InitParam.kP = BIG_PITCH_POS_KP;
    PID_InitParam.kI = BIG_PITCH_POS_KI;
    PID_InitParam.kD = BIG_PITCH_POS_KD;
    PID_InitParam.CircleResolution = 0.0f;
    PID_InitParam.MaxError = 180.0f;
    PID_InitParam.MaxOutput = BIG_PITCH_POS_MAX_OUT;
    PID_InitParam.I_Max = 0.0f;
    PID_InitParam.DeadBand = 0.0f;
    PID_InitParam.IntegralBand = 0.0f;
    PID_Init(&Gimbal.BigPitchPosPID, &PID_InitParam);

    // 大 pitch 速度环：输入角速度(deg/s)，输出力矩(N·m)
    PID_InitParam.kP = BIG_PITCH_SPEED_KP;
    PID_InitParam.kI = BIG_PITCH_SPEED_KI;
    PID_InitParam.kD = BIG_PITCH_SPEED_KD;
    PID_InitParam.MaxError = 1000.0f;
    PID_InitParam.MaxOutput = BIG_PITCH_SPEED_MAX_OUT;
    PID_InitParam.I_Max = 0.0f;
    PID_InitParam.DeadBand = 0.0f;
    PID_InitParam.IntegralBand = 1000.0f;
    PID_Init(&Gimbal.BigPitchSpeedPID, &PID_InitParam);

    /* ================= 小 pitch PID（独立参数：SMALL_PITCH_*，见 RobotConfig.h） ================= */
    // 小 pitch 位置环：输入角度(deg)，输出目标角速度(deg/s)
    PID_InitParam.kP = SMALL_PITCH_POS_KP;
    PID_InitParam.kI = SMALL_PITCH_POS_KI;
    PID_InitParam.kD = SMALL_PITCH_POS_KD;
    PID_InitParam.CircleResolution = 0.0f;
    PID_InitParam.MaxError = 180.0f;
    PID_InitParam.MaxOutput = SMALL_PITCH_POS_MAX_OUT;
    PID_InitParam.I_Max = 0.0f;
    PID_InitParam.DeadBand = 0.0f;
    PID_InitParam.IntegralBand = 0.0f;
    PID_Init(&Gimbal.SmallPitchPosPID, &PID_InitParam);

    // 小 pitch 速度环：输入角速度(deg/s)，输出力矩(N·m)
    PID_InitParam.kP = SMALL_PITCH_SPEED_KP;
    PID_InitParam.kI = SMALL_PITCH_SPEED_KI;
    PID_InitParam.kD = SMALL_PITCH_SPEED_KD;
    PID_InitParam.MaxError = 1000.0f;
    PID_InitParam.MaxOutput = SMALL_PITCH_SPEED_MAX_OUT;
    PID_InitParam.I_Max = 0.0f;
    PID_InitParam.DeadBand = 0.0f;
    PID_InitParam.IntegralBand = 1000.0f;
    PID_Init(&Gimbal.SmallPitchSpeedPID, &PID_InitParam);

    Gimbal.LastControlState = ROBOT_STATE_DISABLE;
    Gimbal.ControlEnabled = 0;
    Gimbal.ControlInitialized = 1;
}

void Gimbal_Init(void)
{
    GM6020_Init(&Gimbal.MotorYaw, 1);

    Gimbal.LastOnlineTick = 0;
    Gimbal.LastImuTick = 0;
    Gimbal.LastShooterRateTick = 0;
    Gimbal.NucCmdTick = 0;
    Gimbal.RobotState = ROBOT_STATE_DISABLE;

    Gimbal_ControlInit();
    Relay_Init();
}

/* ===================== 旧板间报文接收（保留） ===================== */

/// @brief 接收云台转发的DBUS数据 将其重组成完整数据包后 交由DBUS模块进行解析（新构型不再使用）
void GimbalBoard_ReceiveDBUS(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
{
    static unsigned DbusCanMessageFlag = 0;

    switch (canHeader->StdId)
    {
    case BOARD_COMM_DBUS_PAD_CANID:
        memcpy(&DbusBuf[0], &data[0], 6);
        memcpy(&DbusBuf[16], &data[6], 2);
        DbusCanMessageFlag |= (1 << 0);
        break;
    case BOARD_COMM_DBUS_MOUSE_CANID:
        memcpy(&DbusBuf[6], &data[0], 8);
        DbusCanMessageFlag |= (1 << 1);
        break;
    case BOARD_COMM_DBUS_KEY_CANID:
        memcpy(&DbusBuf[14], &data[0], 2);
        DbusCanMessageFlag |= (1 << 2);
        break;
    default:
        break;
    }

    if (DbusCanMessageFlag == 0x7)
    {
        DbusCanMessageFlag = 0;
        RC_DBUS_RxCallback();
    }
}

void GimbalBoard_ReceiveSBUS(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
{
    static unsigned SbusCanMessageFlag = 0;
    static uint32_t SbusAssemblyStartTick = 0;

    extern uint8_t SbusBuf[25];

    switch (canHeader->StdId)
    {
    case BOARD_COMM_SBUS_RAW1_CANID:
        SbusCanMessageFlag = 0;
        SbusAssemblyStartTick = HAL_GetTick();
        memcpy(&SbusBuf[1], data, 8);
        SbusCanMessageFlag = 1U << 0;
        break;
    case BOARD_COMM_SBUS_RAW2_CANID:
        if (SbusCanMessageFlag != 0 && HAL_GetTick() - SbusAssemblyStartTick <= 10)
        {
            memcpy(&SbusBuf[9], data, 8);
            SbusCanMessageFlag |= 1U << 1;
        }
        break;
    case BOARD_COMM_SBUS_RAW3_CANID:
        if (SbusCanMessageFlag != 0 && HAL_GetTick() - SbusAssemblyStartTick <= 10)
        {
            memcpy(&SbusBuf[17], data, 7);
            SbusCanMessageFlag |= 1U << 2;
        }
        break;
    default:
        break;
    }

    if (SbusCanMessageFlag == 0x7)
    {
        SbusCanMessageFlag = 0;
        SbusBuf[0] = 0x0F;
        SbusBuf[24] = 0x00;
        RC_SBUS_RxCallback();
    }
}

void GimbalBoard_ReceiveVTM(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
{
    static unsigned VtmCanMessageFlag = 0;

    switch (canHeader->StdId)
    {
    case BOARD_COMM_VTM_MOUSE_CANID:
        memcpy(&VtmBuf[8], &data[0], 8);
        VtmCanMessageFlag |= (1 << 0);
        break;
    case BOARD_COMM_VTM_KEY_CANID:
        memcpy(&VtmBuf[16], &data[0], 5);
        VtmCanMessageFlag |= (1 << 1);
        break;
    case BOARD_COMM_VTM_Pad_CANID:
        memcpy(&VtmBuf[0], &data[0], 8);
        VtmCanMessageFlag |= (1 << 2);
    default:
        break;
    }

    if (VtmCanMessageFlag == 0x7)
    {
        VtmCanMessageFlag = 0;
        RC_VTM_RxCallback();
    }
}

void GimbalBoard_ReceiveRcVision(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
{
    static unsigned RcVisionCanMessageFlag = 0;

    switch (canHeader->StdId)
    {
    case BOARD_COMM_RC_VISION_MOUSE_CANID:
        memcpy(&RC_Vision_RxBuf[0], &data[0], 8);
        RcVisionCanMessageFlag |= (1 << 0);
        break;
    case BOARD_COMM_RC_VISION_KEY_CANID:
        memcpy(&RC_Vision_RxBuf[8], &data[0], 2);
        RcVisionCanMessageFlag |= (1 << 1);
        break;
    default:
        break;
    }

    if (RcVisionCanMessageFlag == 0x3)
    {
        RcVisionCanMessageFlag = 0;
        RC_Vision_RxCallback();
    }
}

/// @brief 旧构型云台板下发的 yaw 电流指令；新构型 yaw 由底盘板自己闭环，这里不再执行
void GimbalBoard_ReceiveYawOutput(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
{
    (void)canHeader;
    (void)data;
}

void GimbalBoard_ReceiveError(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
{
    switch (canHeader->StdId)
    {
    case BOARD_COMM_GIMBAL_ERROR_CANID:
        Daemon.ErrorFlag &= ~0xFFFF0000;
        Daemon.ErrorFlag |= ((data[0] << 8) | data[1]) << 16;
        Gimbal.LastOnlineTick = HAL_GetTick();
        break;
    default:
        break;
    }
}

void GimbalBoard_ReceiveState(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
{
    switch (canHeader->StdId)
    {
    case BOARD_COMM_GIMBAL_STATE_CANID:
        Gimbal.FrictionOn = (data[0] & (1 << 0)) ? SET : RESET;
        Gimbal.ShootingOn = (data[0] & (1 << 1)) ? SET : RESET;
        Gimbal.AimingOn = (data[0] & (1 << 2)) ? SET : RESET;
        Gimbal.isNucOnline = (data[0] & (1 << 4) ? SET : RESET);
        Gimbal.isBoxOn = (data[0] & (1 << 5) ? SET : RESET);
        Gimbal.isBossMode = (data[0] & (1 << 6) ? SET : RESET);
        Gimbal.VisionMode = (VisionMode_t)data[1];
        Gimbal.VisionTargetID = data[2] - 10;
        Gimbal.ShootingPremision = data[3];
        ChassisShooting.isFritionRealOn = data[4];
        break;
    default:
        break;
    }
}

void GimbalBoard_ReceiveShooting(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
{
    switch (canHeader->StdId)
    {
    case BOARD_COMM_GIMBAL_SHOOTING_CANID:
    {
        uint8_t command0 = data[0];
        GimbalCommand_e gimbalcmd = (GimbalCommand_e)command0;
        ChassisShooting_OnCANReceive(gimbalcmd, data);
        break;
    }
    default:
        break;
    }
}

void GimbalBoard_ReceiveDebugData(CAN_RxHeaderTypeDef *canheader, uint8_t data[8])
{
    switch (canheader->StdId)
    {
    case BOARD_COMM_GIMBAL_DEBUGDATA_CANID:
        memcpy(DebugData.TempValue, data, 8);
        break;
    default:
        break;
    }
}

void GimbalBoard_ReceiveFusionInsSpeed(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
{
    switch (canHeader->StdId)
    {
    case BOARD_COMM_GIMBAL_FUSION_INS_SPEED_CANID:
        FusionINS.Robot.Speed.FB = (int16_t)((data[0] << 8) | data[1]) / 32768.f * 4.f;
        FusionINS.Robot.Speed.LR = (int16_t)((data[2] << 8) | data[3]) / 32768.f * 4.f;
        FusionINS.World.Speed.X = (int16_t)((data[4] << 8) | data[5]) / 32768.f * 4.f;
        FusionINS.World.Speed.Y = (int16_t)((data[6] << 8) | data[7]) / 32768.f * 4.f;
        Gimbal.LastFusionSpeedTick = HAL_GetTick();
        break;
    default:
        break;
    }
}

void GimbalBoarf_ReceiveUIData(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
{
    switch (canHeader->StdId)
    {
    case BOARF_COMM_GIMBAL_UIDATA_CANID:
        memcpy(&Gimbal.Pitch, &data[0], 4);
        memcpy(&Gimbal.Yaw, &data[4], 4);
        Gimbal.LastImuTick = HAL_GetTick();
        break;
    default:
        break;
    }
}

/* ===================== 新增报文接收（发射机构板 -> 底盘板） ===================== */

void GimbalBoard_ReceiveShooterImuRate(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
{
    switch (canHeader->StdId)
    {
    case BOARD_COMM_SHOOTER_IMU_RATE_CANID:
        memcpy(&Gimbal.ShooterYawRate, &data[0], 4);
        memcpy(&Gimbal.ShooterPitchRate, &data[4], 4);
        Gimbal.LastShooterRateTick = HAL_GetTick();
        break;
    default:
        break;
    }
}

void GimbalBoard_ReceiveShooterImuAtt(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
{
    switch (canHeader->StdId)
    {
    case BOARD_COMM_SHOOTER_IMU_ATT_CANID:
        memcpy(&Gimbal.ShooterImuYawDeg, &data[0], 4);
        memcpy(&Gimbal.ShooterImuPitchDeg, &data[4], 4);
        Gimbal.LastImuTick = HAL_GetTick();
        Gimbal.LastShooterImuTick = Gimbal.LastImuTick;
        break;
    default:
        break;
    }
}

void GimbalBoard_ReceiveNucCmdPos(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
{
    switch (canHeader->StdId)
    {
    case BOARD_COMM_NUC_GIMBAL_CMD_POS_CANID:
        memcpy(&Gimbal.NucYawPosRad, &data[0], 4);
        memcpy(&Gimbal.NucPitchPosRad, &data[4], 4);
        Gimbal.NucCmdTick = HAL_GetTick();
        break;
    default:
        break;
    }
}

void GimbalBoard_ReceiveNucCmdVel(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
{
    switch (canHeader->StdId)
    {
    case BOARD_COMM_NUC_GIMBAL_CMD_VEL_CANID:
        memcpy(&Gimbal.NucYawVelRad, &data[0], 4);
        memcpy(&Gimbal.NucPitchVelRad, &data[4], 4);
        Gimbal.NucCmdTick = HAL_GetTick();
        break;
    default:
        break;
    }
}

void GimbalBoard_ReceiveNucCmdAcc(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
{
    switch (canHeader->StdId)
    {
    case BOARD_COMM_NUC_GIMBAL_CMD_ACC_CANID:
        memcpy(&Gimbal.NucYawAccRad, &data[0], 4);
        memcpy(&Gimbal.NucPitchAccRad, &data[4], 4);
        Gimbal.NucCmdTick = HAL_GetTick();
        break;
    default:
        break;
    }
}

void GimbalBoard_ReceiveNucCmdMode(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
{
    switch (canHeader->StdId)
    {
    case BOARD_COMM_NUC_GIMBAL_CMD_MODE_CANID:
        Gimbal.NucYawMode = data[0];
        Gimbal.NucYawFlags = data[1];
        Gimbal.NucPitchMode = data[2];
        Gimbal.NucPitchFlags = data[3];
        Gimbal.NucRunning = data[4];
        Gimbal.NucSeq = data[5];
        Gimbal.NucCmdTick = HAL_GetTick();
        break;
    default:
        break;
    }
}

/* ===================== 板间发送（原有报文保留） ===================== */

void GimbalBoard_SendError(void)
{
    BoardCommCanMail_t *ErrorMail = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (ErrorMail != NULL)
    {
        ErrorMail->ID = BOARD_COMM_CHASSIS_ERROR_CANID;
        ErrorMail->DLC = 2;
        ErrorMail->Data[0] = (uint8_t)(Daemon.ErrorFlag >> 8);
        ErrorMail->Data[1] = (uint8_t)(Daemon.ErrorFlag);
        osMailPut(BoardCommTxMailQueue, ErrorMail);
    }
}

void GimbalBoard_SendState(void)
{
    BoardCommCanMail_t *StateMail = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (StateMail != NULL)
    {
        StateMail->ID = BOARD_COMM_CHASSIS_STATE_CANID;
        StateMail->DLC = 1;
        StateMail->Data[0] = ((Controller.isSpinMode ? 1 : 0) << 0);
        osMailPut(BoardCommTxMailQueue, StateMail);
    }
}

void GimbalBoard_SendShootingState(void)
{
    BoardCommCanMail_t *StateMail = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (StateMail != NULL)
    {
        StateMail->ID = BOARD_COMM_CHASSIS_SHOOTING_CANID;
        StateMail->DLC = 1;
        StateMail->Data[0] = ChassisShooting.Errflag;
        osMailPut(BoardCommTxMailQueue, StateMail);
    }
}

void GimbalBoard_SendSpeed(void)
{
    BoardCommCanMail_t *SpeedMail = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (SpeedMail != NULL)
    {
        SpeedMail->ID = BOARD_COMM_CHASSIS_ODOMETER_SPEED_CANID;
        SpeedMail->DLC = 8;
        memcpy(&SpeedMail->Data[0], (uint8_t *)&Controller.Move.FB.Real, 4);
        memcpy(&SpeedMail->Data[4], (uint8_t *)&Controller.Move.LR.Real, 4);
        osMailPut(BoardCommTxMailQueue, SpeedMail);
    }
}

void GimbalBoard_SendReferee(const uint8_t *RefereeRxBuf)
{
    static int BufUsing = 0;

    int dataLen = (RefereeRxBuf[1]) | (RefereeRxBuf[2] << 8);
    int totalLen = 5 + 2 + dataLen + 2;

    BufUsing = BufUsing == 0 ? 1 : 0;

    int offset = 0;
    unsigned int packIndex = 0;
    while (offset < totalLen)
    {
        BoardCommCanMail_t *pMail = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
        if (pMail != NULL)
        {
            pMail->ID = (BufUsing ? REFEREE_CAN_BUF1_BASE_ID : REFEREE_CAN_BUF2_BASE_ID) + packIndex;

            uint8_t remain = totalLen - offset;
            pMail->DLC = (remain > 8) ? 8 : remain;

            memcpy(pMail->Data, &RefereeRxBuf[offset], pMail->DLC);
            osMailPut(BoardCommTxMailQueue, pMail);
        }
        offset += 8;
        packIndex++;
    }
}

void GimbalBoard_SendYawData(void)
{
    BoardCommCanMail_t *YawDataMail =
        (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (YawDataMail != NULL)
    {
        YawDataMail->ID = BOARD_COMM_CHASSIS_YAWDATA_CANID;
        YawDataMail->DLC = 8;
        memcpy(&YawDataMail->Data[0], (uint8_t *)&Gimbal.MotorYaw.Position.Real, 2);
        memcpy(&YawDataMail->Data[2], (uint8_t *)&Gimbal.MotorYaw.Speed.Real, 2);
        memcpy(&YawDataMail->Data[4], (uint8_t *)&Gimbal.MotorYaw.Current.Real, 2);
        YawDataMail->Data[6] = (uint8_t)Gimbal.MotorYaw.Temperature;
        YawDataMail->Data[7] =
            (uint8_t)((Gimbal.MotorYaw.LastOnlineTick != 0U) &&
                      ((HAL_GetTick() -
                        Gimbal.MotorYaw.LastOnlineTick) <=
                       MOTOR_FEEDBACK_TIMEOUT_MS));
        if (osMailPut(BoardCommTxMailQueue, YawDataMail) != osOK)
            osMailFree(BoardCommTxMailQueue, YawDataMail);
    }
}

/* ===================== 新增发送（底盘板 -> 发射机构板） ===================== */

void GimbalBoard_SendRobotState(void)
{
    BoardCommCanMail_t *Mail = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (Mail != NULL)
    {
        Mail->ID = BOARD_COMM_CHASSIS_ROBOT_STATE_CANID;
        Mail->DLC = 8;
        Mail->Data[0] = (uint8_t)Controller.RobotState;
        Mail->Data[1] = (uint8_t)Controller_IsNormalControlEnabled();
        Mail->Data[2] = (uint8_t)Gimbal.RelayOn;
        Mail->Data[3] = (uint8_t)DEBUG_STATE_B_MANUAL_CTRL;
        Mail->Data[4] = (uint8_t)Controller.isEnable;
        Mail->Data[5] = 0;
        Mail->Data[6] = 0;
        Mail->Data[7] = 0;
        osMailPut(BoardCommTxMailQueue, Mail);
    }
}

void GimbalBoard_SendGimbalFeedback(void)
{
    BoardCommCanMail_t *Mail = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (Mail != NULL)
    {
        float yaw, pitch;
        if (Controller.RobotState == ROBOT_STATE_B)
        {
            yaw = Gimbal.ShooterImuYawDeg;     // 发射机构 IMU yaw
            pitch = Gimbal.ShooterImuPitchDeg; // 发射机构 IMU pitch
        }
        else
        {
            yaw = Gimbal.YawEncoderDeg;
            pitch = Gimbal.BigPitchEncDeg;
        }
        Mail->ID = BOARD_COMM_CHASSIS_GIMBAL_FB_CANID;
        Mail->DLC = 8;
        memcpy(&Mail->Data[0], &yaw, 4);
        memcpy(&Mail->Data[4], &pitch, 4);
        osMailPut(BoardCommTxMailQueue, Mail);
    }
}

/// @brief 调试模式：把 DT7 原始 DBUS 拆成 3 帧发给发射机构板（格式与原云台->底盘转发一致）
void GimbalBoard_SendDBUSRaw(void)
{
    BoardCommCanMail_t *PadMail = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (PadMail != NULL)
    {
        PadMail->ID = BOARD_COMM_DEBUG_DBUS_PAD_CANID;
        PadMail->DLC = 8;
        memcpy(&PadMail->Data[0], &DbusBuf[0], 6);
        memcpy(&PadMail->Data[6], &DbusBuf[16], 2);
        osMailPut(BoardCommTxMailQueue, PadMail);
    }

    BoardCommCanMail_t *MouseMail = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (MouseMail != NULL)
    {
        MouseMail->ID = BOARD_COMM_DEBUG_DBUS_MOUSE_CANID;
        MouseMail->DLC = 8;
        memcpy(&MouseMail->Data[0], &DbusBuf[6], 8);
        osMailPut(BoardCommTxMailQueue, MouseMail);
    }

    BoardCommCanMail_t *KeyMail = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (KeyMail != NULL)
    {
        KeyMail->ID = BOARD_COMM_DEBUG_DBUS_KEY_CANID;
        KeyMail->DLC = 2;
        memcpy(&KeyMail->Data[0], &DbusBuf[14], 2);
        osMailPut(BoardCommTxMailQueue, KeyMail);
    }
}

void GimbalBoard_SendChassisQuatFrame0(void)
{
    BoardCommCanMail_t *Mail = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (Mail != NULL)
    {
        Mail->ID = BOARD_COMM_CHASSIS_QUAT0_CANID;
        Mail->DLC = 8;
        memcpy(&Mail->Data[0], &Inertial.Q[0], 4);
        memcpy(&Mail->Data[4], &Inertial.Q[1], 4);
        osMailPut(BoardCommTxMailQueue, Mail);
    }
}

void GimbalBoard_SendChassisQuatFrame1(void)
{
    BoardCommCanMail_t *Mail = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (Mail != NULL)
    {
        Mail->ID = BOARD_COMM_CHASSIS_QUAT1_CANID;
        Mail->DLC = 8;
        memcpy(&Mail->Data[0], &Inertial.Q[2], 4);
        memcpy(&Mail->Data[4], &Inertial.Q[3], 4);
        osMailPut(BoardCommTxMailQueue, Mail);
    }
}

void Gimbal_Output(void)
{
    DjiMotor_CanID_0x1FE_Output();
}

/* ===================== 三轴云台闭环控制（2ms） ===================== */

static void Gimbal_ClearControlPIDs(void)
{
    PID_Clear(&Gimbal.YawPosPID);
    PID_Clear(&Gimbal.YawSpeedPID);
    PID_Clear(&Gimbal.BigPitchPosPID);
    PID_Clear(&Gimbal.BigPitchSpeedPID);
    PID_Clear(&Gimbal.SmallPitchPosPID);
    PID_Clear(&Gimbal.SmallPitchSpeedPID);
}

void Gimbal_ControlUpdate(void)
{
    if (!Gimbal.ControlInitialized)
        Gimbal_ControlInit();

    int state = Controller.RobotState;
    uint32_t now = HAL_GetTick();

    /* 编码器反馈（用于状态 A，以及 DT4310 本身的速度反馈） */
    Gimbal.YawEncoderDeg = Motor_GetPositionDegree(&Gimbal.MotorYaw);
    Gimbal.BigPitchEncDeg =
        RAD2DEG(Gimbal.MotorBigPitch.MIT_Data.RealPosRad) * BIG_PITCH_DM4310_DIR;
    Gimbal.SmallPitchEncDeg =
        RAD2DEG(Gimbal.MotorSmallPitch.MIT_Data.RealPosRad) * SMALL_PITCH_DM4310_DIR;

    /* 给 UI/调试用的姿态显示：状态 B 用发射机构 IMU，状态 A/失能用编码器 */
    if (state == ROBOT_STATE_B)
    {
        Gimbal.Yaw = Gimbal.ShooterImuYawDeg;
        Gimbal.Pitch = Gimbal.ShooterImuPitchDeg;
    }
    else
    {
        Gimbal.Yaw = Gimbal.YawEncoderDeg;
        Gimbal.Pitch = Gimbal.BigPitchEncDeg;
    }

    int controlOn = Controller_IsNormalControlEnabled();

    if (state != Gimbal.LastControlState || controlOn != Gimbal.ControlEnabled)
    {
        Gimbal_ClearControlPIDs();
        if (!controlOn)
        {
            DM4310_Disable(&Gimbal.MotorBigPitch);
            DM4310_Disable(&Gimbal.MotorSmallPitch);
        }
        Gimbal.LastControlState = state;
        Gimbal.ControlEnabled = controlOn;
    }

    if (!controlOn)
    {
        Gimbal.MotorYaw.Current.Set = 0;
        Gimbal_Output();
        return;
    }

    int imuOk = (Gimbal.LastShooterImuTick != 0) &&
                ((now - Gimbal.LastShooterImuTick) <= GIMBAL_IMU_TIMEOUT_MS);

    /* ---------------- Yaw ---------------- */
    float yawAngle, yawRate, yawTarget, yawRateFF;
    if (state == ROBOT_STATE_A)
    {
        yawAngle = Gimbal.YawEncoderDeg;
        yawRate = Gimbal.MotorYaw.Speed.Real * 6.0f; // rpm -> deg/s
        yawTarget = Controller.View.Yaw;
        yawRateFF = 0.0f;
    }
    else
    {
        yawAngle = Gimbal.ShooterImuYawDeg;
        yawRate = Gimbal.ShooterYawRate;
        yawTarget = Controller.View.Yaw;
        yawRateFF = Controller.View.YawRateFF;
    }

    if (state == ROBOT_STATE_B && (!imuOk || !Controller.ViewReady))
    {
        Gimbal.MotorYaw.Current.Set = 0;
    }
    else
    {
        PID_AngleCalc(&Gimbal.YawPosPID, yawAngle, yawTarget);
        PID_Calc(&Gimbal.YawSpeedPID, yawRate, Gimbal.YawPosPID.Output + yawRateFF);
        Gimbal.MotorYaw.Current.Set =
            (int)ConstrainF(Gimbal.YawSpeedPID.Output, 16000.0f, -16000.0f);
    }

    /* ---------------- 大 Pitch（状态 A 闭环，状态 B 保持位置） ---------------- */
    {
        float bigAngle = Gimbal.BigPitchEncDeg;
        float bigRate =
            RAD2DEG(Gimbal.MotorBigPitch.MIT_Data.RealVelRad) * BIG_PITCH_DM4310_DIR;
        PID_Calc(&Gimbal.BigPitchPosPID, bigAngle, Controller.View.BigPitch);
        PID_Calc(&Gimbal.BigPitchSpeedPID, bigRate, Gimbal.BigPitchPosPID.Output);
        float torque = ConstrainF(Gimbal.BigPitchSpeedPID.Output,
                                  DM4310_MIT_MAX_TORQUE, -DM4310_MIT_MAX_TORQUE);

        Gimbal.MotorBigPitch.MIT_Data.kp = DM4310_MIT_KP;
        Gimbal.MotorBigPitch.MIT_Data.kd = DM4310_MIT_KD;
        Gimbal.MotorBigPitch.MIT_Data.TargetPos = Gimbal.MotorBigPitch.MIT_Data.RealPosRad;
        Gimbal.MotorBigPitch.MIT_Data.TargetVel = 0.0f;
        Gimbal.MotorBigPitch.MIT_Data.TorqueFF = torque * BIG_PITCH_DM4310_DIR;
        DM4310_MitOutput(&Gimbal.MotorBigPitch);
    }

    /* ---------------- 小 Pitch（状态 A 保持位置，状态 B 闭环） ---------------- */
    {
        float smallAngle, smallRate, smallRateFF;
        int valid = 1;

        if (state == ROBOT_STATE_A)
        {
            smallAngle = Gimbal.SmallPitchEncDeg;
            smallRate =
                RAD2DEG(Gimbal.MotorSmallPitch.MIT_Data.RealVelRad) * SMALL_PITCH_DM4310_DIR;
            smallRateFF = 0.0f;
        }
        else
        {
            smallAngle = Gimbal.ShooterImuPitchDeg;
            smallRate = Gimbal.ShooterPitchRate;
            smallRateFF = Controller.View.PitchRateFF;
            if (!imuOk || !Controller.ViewReady)
                valid = 0;
        }

        float torque = 0.0f;
        if (valid)
        {
            PID_Calc(&Gimbal.SmallPitchPosPID, smallAngle, Controller.View.SmallPitch);
            PID_Calc(&Gimbal.SmallPitchSpeedPID, smallRate,
                     Gimbal.SmallPitchPosPID.Output + smallRateFF);
            torque = ConstrainF(Gimbal.SmallPitchSpeedPID.Output,
                                DM4310_MIT_MAX_TORQUE, -DM4310_MIT_MAX_TORQUE);
        }
        else
        {
            PID_Clear(&Gimbal.SmallPitchPosPID);
            PID_Clear(&Gimbal.SmallPitchSpeedPID);
        }

        Gimbal.MotorSmallPitch.MIT_Data.kp = DM4310_MIT_KP;
        Gimbal.MotorSmallPitch.MIT_Data.kd = DM4310_MIT_KD;
        Gimbal.MotorSmallPitch.MIT_Data.TargetPos =
            Gimbal.MotorSmallPitch.MIT_Data.RealPosRad;
        Gimbal.MotorSmallPitch.MIT_Data.TargetVel = 0.0f;
        Gimbal.MotorSmallPitch.MIT_Data.TorqueFF = torque * SMALL_PITCH_DM4310_DIR;
        DM4310_MitOutput(&Gimbal.MotorSmallPitch);
    }

    Gimbal_Output();
}
