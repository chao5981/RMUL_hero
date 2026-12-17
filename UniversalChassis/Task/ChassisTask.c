/**
 * @attention   采用UTF-8字符集编码
 * @brief       底盘任务
 * @authors     北工大PIP战队 樊郡捷
 * @version     v1.0
 * @date        2024-10-14
 * @details     底盘控制器的更新任务
 *              实现了麦轮平台运动学和小陀螺
 *              实现了量纲的归一化
 */

#include "header.h"

#define CHASSIS_TASK_UPDATE_TICK 2

Chassis_t Chassis;

void Chassis_FollowPID_Calc(PID_t *pid, float real, float set);
void Chassis_Mecanum(void);
void Chassis_InvMecanumWithMoveConstrain(void);
void Chassis_MotorOutput(void);
void Chassis_Disable(void);
float Chassis_MotorDetect(void);
void Chassis_PowerControl(void);
void Chassis_RealPoewerCalculate(void);

float MotorYawPosDegree;
float YawInitPosDegree;
float ChassisGimbalAngle;
float ChassisGimbalAngleSin, ChassisGimbalAngleCos;

float Chassis_MotorDetect(void) // 底盘麦轮脱机检测
{
    float Wheel_Set = 0;
    int Wheel_ErrorID = 0;

    // 遍历四个麦轮，检测是否脱机
    for (Wheel_ErrorID = 0; Wheel_ErrorID < 4; Wheel_ErrorID++)
    {
        DjiMotor_OfflineDetect(DjiMotor_CanID_0x200_List[Wheel_ErrorID]);
        // 如果有麦轮脱机，则跳出循环
        if (DjiMotor_CanID_0x200_List[Wheel_ErrorID]->isOffline == SET)
        {
            break;
        }
    }
    // 根据脱机的麦轮，设置轮子的角度
    switch (Wheel_ErrorID)
    {
    case WHEEL_FL:
    case WHEEL_RR:
        Wheel_Set = 45.f + (atan2f(-Controller.Move.LR.Set.Ramped, Controller.Move.FB.Set.Ramped) * 57.f);
        break;
    case WHEEL_FR:
    case WHEEL_RL:
        Wheel_Set = -45.f + (atan2f(-Controller.Move.LR.Set.Ramped, Controller.Move.FB.Set.Ramped) * 57.f);
        break;
    default:
        Wheel_Set = 0;
        break;
    }
    return Wheel_Set;
}
void ChassisTask(void const *argument)
{
    uint32_t PreviousWakeTime = osKernelSysTick();

    float FB, LR, CCW_CW;
    Chassis.HurtFeedbackAngle = 0;

    PID_InitStruct_t PID_InitParam = {0};
    PID_InitParam.DeltaTime = CHASSIS_TASK_UPDATE_TICK / 1000.f;

    M3508_Init(&Chassis.Wheel[WHEEL_FL].Motor, 1);
    M3508_Init(&Chassis.Wheel[WHEEL_FR].Motor, 2);
    M3508_Init(&Chassis.Wheel[WHEEL_RL].Motor, 3);
    M3508_Init(&Chassis.Wheel[WHEEL_RR].Motor, 4);

    // 轮组电机速度环PID
    PID_InitParam.kP = 7; // 10
    PID_InitParam.kI = 0.03;
    PID_InitParam.kD = 0.02; // 0
    PID_InitParam.MaxError = CHASSIS_MOTOR_MAX_RPM;
    PID_InitParam.MaxOutput = 14000;
    PID_InitParam.I_Max = 2000;
    PID_InitParam.DeadBand = 10; // 0
    PID_InitParam.IntegralBand = CHASSIS_MOTOR_MAX_RPM;
    PID_Init(&Chassis.Wheel[WHEEL_FL].SpeedPID, &PID_InitParam);
    PID_Init(&Chassis.Wheel[WHEEL_FR].SpeedPID, &PID_InitParam);
    PID_Init(&Chassis.Wheel[WHEEL_RL].SpeedPID, &PID_InitParam);
    PID_Init(&Chassis.Wheel[WHEEL_RR].SpeedPID, &PID_InitParam);

    // 底盘跟随位置环PID
    // 跟随环采用分段参数 PID参数在计算函数中根据误差大小赋值
    PID_InitParam.kP = 0;
    PID_InitParam.kI = 0;
    PID_InitParam.kD = 0;
    PID_InitParam.CircleResolution = 360;
    PID_InitParam.MaxError = 180;
    PID_InitParam.MaxOutput = 360;
    PID_InitParam.DeadBand = 1; // 左右各 度的死区 如果更改下面自瞄判断处需要同步更改
    PID_Init(&Chassis.FollowPID, &PID_InitParam);

    osDelay(1000);

    while (1)
    {
        osDelayUntil(&PreviousWakeTime, CHASSIS_TASK_UPDATE_TICK);

        /* 新构型：yaw / 大 pitch / 小 pitch 的闭环控制全部在底盘板（2ms） */
        Gimbal_ControlUpdate();

        uint32_t NowTick = HAL_GetTick();
        // 获取底盘和云台间角度差和其正余弦
        MotorYawPosDegree = Motor_GetPositionDegree(&Gimbal.MotorYaw);
        YawInitPosDegree = YAW_INIT_ENCODER * 360.f / Gimbal.MotorYaw.EncoderResolution;
        ChassisGimbalAngle = AngleDiffF(YawInitPosDegree, MotorYawPosDegree, Gimbal.MotorYaw.EncoderResolution);
        // arm_sin_cos_f32(ChassisGimbalAngle, &ChassisGimbalAngleSin, &ChassisGimbalAngleCos);
        ChassisGimbalAngleSin = sinf(DEG2RAD(ChassisGimbalAngle));
        ChassisGimbalAngleCos = cosf(DEG2RAD(ChassisGimbalAngle));
        // 麦伦正运动学 该数据将提供给惯导
        Chassis_Mecanum();
        // 底盘坐标系转换为云台坐标系
        FB = Chassis.Move.FB.Real * ChassisGimbalAngleCos + Chassis.Move.LR.Real * -ChassisGimbalAngleSin;
        LR = Chassis.Move.FB.Real * ChassisGimbalAngleSin + Chassis.Move.LR.Real * ChassisGimbalAngleCos;
        // 计算在水平面内投影的速度
        Controller.Move.FB.Real = FB / 60.f / Chassis.Wheel->Motor.GearRatio * (2 * PI * WHEEL_RADIUS) * arm_cos_f32(DEG2RAD(Inertial.Pitch));
        Controller.Move.LR.Real = LR / 60.f / Chassis.Wheel->Motor.GearRatio * (2 * PI * WHEEL_RADIUS) * arm_cos_f32(DEG2RAD(Inertial.Roll));
        GimbalBoard_SendSpeed();
        GimbalBoard_SendYawData();
        GimbalBoard_SendGimbalFeedback();

        // 使能控制
        if (!Controller_IsNormalControlEnabled())
        {
            Chassis_Disable();
            continue;
        }

        // 麦伦逆运动学
        // 云台坐标系转换为底盘坐标系
        FB = Controller.Move.FB.Set.Ramped * ChassisGimbalAngleCos + Controller.Move.LR.Set.Ramped * ChassisGimbalAngleSin;
        LR = Controller.Move.FB.Set.Ramped * -ChassisGimbalAngleSin + Controller.Move.LR.Set.Ramped * ChassisGimbalAngleCos;
        /* 底盘旋转（CCW_CW）来源。新规：状态 A / 状态 B 均禁止小陀螺自转。
           - 状态 A：yaw 反馈用编码器（相对底盘），跟随或自转都会和 yaw 闭环打架 -> 不做旋转（CCW_CW=0）。
           - 状态 B：yaw 反馈用发射机构 IMU（绝对角），保留正常跟随环；小陀螺自转已禁用。
             调试：状态 B 下键盘 Ctrl 不再生效，Controller.isSpinMode 恒为 0。
           （失能状态已在前面的 !Controller_IsNormalControlEnabled() 分支 return） */
        if (Controller.RobotState == ROBOT_STATE_A)
        {
            CCW_CW = 0;
        }
        else /* ROBOT_STATE_B：只做正常跟随，禁止小陀螺 */
        {
            // 掉轮检测
            float Wheel_Set = Chassis_MotorDetect();
            if (Wheel_Set != 0)
            {
                Wheel_Set += fabsf(AngleDiffF(YawInitPosDegree + Wheel_Set, MotorYawPosDegree, 360)) > 100 ? 180 : 0;
                Chassis.HurtFeedbackAngle = 0;
            }
            if (Wheel_Set == 0)
            {
                if (((NowTick - Referee.LastHurtTick.Front < 150) ||
                     (NowTick - Referee.LastHurtTick.Left < 150) ||
                     (NowTick - Referee.LastHurtTick.Right < 150) ||
                     (NowTick - Referee.LastHurtTick.Back < 150)) &&
                    PowerControl.Cap->Rx.capEnergy > 255 * 0.5f &&
                    Controller.isHurtFeedbackOn)
                {
                    Chassis.HurtFeedbackAngle += 360 * (CHASSIS_TASK_UPDATE_TICK / 1000.f);
                }
                else
                {
                    RampF(0, &Chassis.HurtFeedbackAngle, 120 * (CHASSIS_TASK_UPDATE_TICK / 1000.f));
                }
            }
            // 自瞄跟随死区
            Chassis.FollowPID.DeadBand = Gimbal.AimingOn ? 10 : 1; // 死区要初始化同步更改

            Chassis_FollowPID_Calc(&Chassis.FollowPID, MotorYawPosDegree, YawInitPosDegree + Wheel_Set + Chassis.HurtFeedbackAngle);
            CCW_CW = Chassis.FollowPID.Output;
        }
        /* 原小陀螺分支（Controller.isSpinMode==SET 时按 CHASSIS_SPIN_SPEED 自转）已停用：
           else
           {
               float time_sec = NowTick / 1000.f;
               if (PowerControl.Cap->Rx.capEnergy > 20)
                   CCW_CW = CHASSIS_SPIN_SPEED * (1.6f + 0.2f * sinf(5.0f * time_sec));
               else
                   CCW_CW = CHASSIS_SPIN_SPEED;
           }
           如需恢复：恢复 ControllerTask.c 中键盘 Ctrl 对 isSpinMode 的置位，
           并删除其主循环里的统一强制复位（Controller.isSpinMode = RESET）。 */

        Chassis.Move.FB.Set = FB / (2 * PI * WHEEL_RADIUS) * Chassis.Wheel->Motor.GearRatio * 60.f;
        Chassis.Move.LR.Set = LR / (2 * PI * WHEEL_RADIUS) * Chassis.Wheel->Motor.GearRatio * 60.f;
        Chassis.Move.CCW_CW.Set = DEG2RAD(CCW_CW) * MECANUM_RADIUS / (2 * PI * WHEEL_RADIUS) * Chassis.Wheel->Motor.GearRatio * 60.f;

        Chassis_InvMecanumWithMoveConstrain();

        // float SpeedError = powf(powf(Controller.Move.FB.Real - FusionINS.Robot.Speed.FB, 2) + powf(Controller.Move.LR.Real - FusionINS.Robot.Speed.LR, 2), 0.5);
        for (int i = 0; i < 4; i++)
        {
            // Chassis.Wheel[i].SpeedPID.MaxOut = 14000 - Constrain(SpeedError * f1, 12800, 0);
            Motor_SpeedPID_Calc(&Chassis.Wheel[i].Motor, &Chassis.Wheel[i].SpeedPID);
        }
        // Chassis_PowerLimitControl();//功率控制:使用for循环遍历四个电机，计算功率估计值，根据功率估计值计算目标电流值
        // if (PowerControl.Cap->OutputVoltage.Real < 21)
        //     CurrentLimit -= 3000 * (CHASSIS_TASK_UPDATE_TICK / 1000.f);
        // if (PowerControl.Cap->OutputVoltage.Real > 22)
        //     CurrentLimit += 3000 * (CHASSIS_TASK_UPDATE_TICK / 1000.f);

        //        if (PowerControl.Cap->Rx.capEnergy < 255 * 0.3f) // 超级电容电量低于30%时降低底盘功率
        //            CurrentLimit -= 3000 * (CHASSIS_TASK_UPDATE_TICK / 1000.f);
        //        else
        //            CurrentLimit += 1500 * (CHASSIS_TASK_UPDATE_TICK / 1000.f);
        //        CurrentLimit = ConstrainF(CurrentLimit, 40000, 8000);
        //        Chassis_PowerLimitControl();

        // Chassis.Wheel[WHEEL_FL].Motor.Current.Set = 0;麦轮脱机检测调试
        // Chassis_RealPoewerCalculate();
        // Chassis_PowerControl();
        Chassis_MotorOutput();
    }
}

void Chassis_FollowPID_Calc(PID_t *pid, float real, float set)
{
    // 过零点时优先转劣弧
    float error = AngleDiffF(set, real, 360);
    float AbsError = fabsf(error);

    if (AbsError > 120)
    {
        pid->kP = 15.f;
        pid->kD_ddt = 0;
    }
    else if (AbsError > 60)
    {
        pid->kP = 13.5f;
        pid->kD_ddt = 0.1f / pid->DeltaTime;
    }
    else if (AbsError > 30)
    {
        pid->kP = 12.f;
        pid->kD_ddt = 0.38f / pid->DeltaTime;
    }
    else
    {
        pid->kP = 12.f;
        pid->kD_ddt = 0.58f / pid->DeltaTime;
    }

    // 将误差控制为0 相当于将电机角度控制为YAW_INIT_ENCODER 且error已经为劣弧因此无需调用PID_AngleCalc
    PID_Calc(pid, error, 0);
}

void Chassis_Mecanum(void)
{
    Chassis.Move.FB.Real = (Chassis.Wheel[WHEEL_FL].Motor.Speed.Real +
                            Chassis.Wheel[WHEEL_RL].Motor.Speed.Real +
                            (-Chassis.Wheel[WHEEL_RR].Motor.Speed.Real) +
                            (-Chassis.Wheel[WHEEL_FR].Motor.Speed.Real)) /
                           4;
    Chassis.Move.LR.Real = (-Chassis.Wheel[WHEEL_FL].Motor.Speed.Real +
                            Chassis.Wheel[WHEEL_RL].Motor.Speed.Real +
                            -(-Chassis.Wheel[WHEEL_RR].Motor.Speed.Real) +
                            (-Chassis.Wheel[WHEEL_FR].Motor.Speed.Real)) /
                           4;
    Chassis.Move.CCW_CW.Real = (-Chassis.Wheel[WHEEL_FL].Motor.Speed.Real +
                                -Chassis.Wheel[WHEEL_RL].Motor.Speed.Real +
                                (-Chassis.Wheel[WHEEL_RR].Motor.Speed.Real) +
                                (-Chassis.Wheel[WHEEL_FR].Motor.Speed.Real)) /
                               4;
}

/// @brief 为了保证运动合成后任何轮组都不超速运转 在优先保证小陀螺转速的情况下限制平移速度
/// @param
void Chassis_InvMecanumWithMoveConstrain(void)
{
    // 脉轮运动学的平移分量
    int MoveFbLr[4];
    MoveFbLr[WHEEL_FL] = Chassis.Move.FB.Set - Chassis.Move.LR.Set;
    MoveFbLr[WHEEL_RL] = Chassis.Move.FB.Set + Chassis.Move.LR.Set;
    MoveFbLr[WHEEL_RR] = Chassis.Move.FB.Set - Chassis.Move.LR.Set;
    MoveFbLr[WHEEL_FR] = Chassis.Move.FB.Set + Chassis.Move.LR.Set;

    if (abs(Chassis.Move.CCW_CW.Set) > CHASSIS_MOTOR_MAX_RPM)
    {
        if (Chassis.Move.CCW_CW.Set > 0)
            Chassis.Move.CCW_CW.Set = CHASSIS_MOTOR_MAX_RPM;
        else
            Chassis.Move.CCW_CW.Set = -CHASSIS_MOTOR_MAX_RPM;
    }

    int MaxRPM = 0;
    do
    {
        Chassis.Wheel[WHEEL_FL].Motor.Speed.Set = (MoveFbLr[WHEEL_FL] - Chassis.Move.CCW_CW.Set);
        Chassis.Wheel[WHEEL_RL].Motor.Speed.Set = (MoveFbLr[WHEEL_RL] - Chassis.Move.CCW_CW.Set);
        Chassis.Wheel[WHEEL_RR].Motor.Speed.Set = -(MoveFbLr[WHEEL_RR] + Chassis.Move.CCW_CW.Set);
        Chassis.Wheel[WHEEL_FR].Motor.Speed.Set = -(MoveFbLr[WHEEL_FR] + Chassis.Move.CCW_CW.Set);

        MaxRPM = 0;
        for (int i = 0; i < 4; i++)
        {
            if (abs(Chassis.Wheel[i].Motor.Speed.Set) > MaxRPM)
                MaxRPM = abs(Chassis.Wheel[i].Motor.Speed.Set);
        }

        if (MaxRPM > CHASSIS_MOTOR_MAX_RPM)
        {
            float RpmZoomFactor = CHASSIS_MOTOR_MAX_RPM / (float)MaxRPM;
            for (int i = 0; i < 4; i++)
                MoveFbLr[i] *= RpmZoomFactor;
        }
    } while (MaxRPM > CHASSIS_MOTOR_MAX_RPM);
}

void Chassis_MotorOutput(void)
{
    DjiMotor_CanID_0x200_Output();
}

float Chassis_WheelPowerLimitFactor_Calc(float AvailablePower, float ConsumePower)
{
    float factor = 1.0f;
    if (ConsumePower > AvailablePower)
        factor = AvailablePower / ConsumePower;
    return factor;
}

void Chassis_RealPoewerCalculate(void)
{
    float TotalPower = 0.0f;
    for (int i = 0; i < 4; i++)
    {
        if (Chassis.Wheel[i].Motor.isOffline)
            continue;
        Chassis.Wheel[i].PowerEsm = DjiMotor_PowerEstimate(&Chassis.Wheel[i].Motor, PowerControl.param[0], PowerControl.param[1], PowerControl.consparam / 4.f);
        TotalPower += Chassis.Wheel[i].PowerEsm;
    }
    Chassis.ChassisEsmPower = TotalPower;
}

float Max_Power_Caculate(void)
{
    uint16_t powerBuff = 0;   // 能量值
    uint16_t fullBuffSet = 0; // 能量上限目标
    uint16_t baseBuffSet = 0; // 能量下限目标
    float Min_MaxPower = 0;   // 能量上限的最小值
    float baseMaxPower = 0;
    float fullMaxPower = 0;
    float Base_Error = 0;
    float Full_Error = 0;

    // 如果超级电容在线且能量没有耗尽，则用超级电容的剩余能量
    if (SuperCap_Checkconnect()&&SuperCap.Rx.capEnergy!=0&&SuperCap.Rx.errorCode==0)
    {
        powerBuff = SuperCap.Rx.capEnergy;
        fullBuffSet = 220;  //220
        baseBuffSet = 80;   //80
    }
    else // 如果超级电容断线，则用裁判系统的剩余能量
    {
        powerBuff = Referee.PowerHeatData.BufferEnergy;
        fullBuffSet = 50;   //50
        baseBuffSet = 30;   //30

    }

    Min_MaxPower = Referee.RobotStatus.ChassisPowerLimit * 0.8f;

    // kp*(sprtf(Es)-sprtf(Ef))，计算能量偏差
    Base_Error = (sqrtf(baseBuffSet) - sqrtf(powerBuff)) * 50.0f;
    Full_Error = (sqrtf(fullBuffSet) - sqrtf(powerBuff)) * 50.0f;

    baseMaxPower = fmaxf(Referee.RobotStatus.ChassisPowerLimit - Base_Error, Min_MaxPower); // 计算功率上限
    fullMaxPower = fmaxf(Referee.RobotStatus.ChassisPowerLimit - Full_Error, Min_MaxPower);

    //baseMaxPower = fmaxf(30 - Base_Error, Min_MaxPower); // 计算功率上限
    //fullMaxPower = fmaxf(30 - Full_Error, Min_MaxPower);
    // 钳位用户设置的功率
    return ConstrainF(Chassis.PowerLimitValue, baseMaxPower, fullMaxPower);
}

void Chassis_PowerControl(void)
{
    float totalError = 0;
    float powerLimit = Max_Power_Caculate();
    //DebugData.Value[1] = powerLimit;
    //DebugData.Value[2]=Chassis.ChassisEsmPower;
    if (Chassis.ChassisEsmPower < powerLimit)
        return;

    // 计算整体的轮速误差
    for (int i = 0; i < 4; i++)
    {
        if (Chassis.Wheel[i].Motor.isOffline)
            continue;
        totalError += fabs(Chassis.Wheel[i].SpeedPID.Error[0]);
    }

    float K;
    if (totalError < 15.f)
    {
        K = 0;
        totalError = 1; // 防止为0除错
    }
    else if (totalError < 20.f)
        K = (totalError - 15.f) / 5.f;
    else
        K = 1;

    // 依照误差对每个轮子进行功率分配
    for (int i = 0; i < 4; i++)
    {
        if (Chassis.Wheel[i].PowerEsm < 0 || Chassis.Wheel[i].Motor.isOffline)
            continue;

        float TargetPower = (K * fabs(Chassis.Wheel[i].SpeedPID.Error[0]) / totalError +
                             (1 - K) * Chassis.Wheel[i].PowerEsm / Chassis.ChassisEsmPower) *
                            powerLimit;

        DjiMotor_PowerControl_Calc(&Chassis.Wheel[i].Motor,
                                   TargetPower,
                                   PowerControl.param[0],
                                   PowerControl.param[1],
                                   PowerControl.consparam / 4.f);
        Chassis.Wheel[i].Motor.Current.Set = ConstrainF(Chassis.Wheel[i].Motor.Current.Set, Chassis.Wheel[i].SpeedPID.MaxOut, -Chassis.Wheel[i].SpeedPID.MaxOut);
    }
}

void Chassis_Disable(void)
{
    Chassis.Wheel[WHEEL_FL].Motor.Current.Set = 0;
    Chassis.Wheel[WHEEL_FR].Motor.Current.Set = 0;
    Chassis.Wheel[WHEEL_RL].Motor.Current.Set = 0;
    Chassis.Wheel[WHEEL_RR].Motor.Current.Set = 0;
    Chassis_MotorOutput();

    PID_Clear(&Chassis.Wheel[WHEEL_FL].SpeedPID);
    PID_Clear(&Chassis.Wheel[WHEEL_FR].SpeedPID);
    PID_Clear(&Chassis.Wheel[WHEEL_RL].SpeedPID);
    PID_Clear(&Chassis.Wheel[WHEEL_RR].SpeedPID);
    PID_Clear(&Chassis.FollowPID);
}

// void Chassis_PowerLimitControl(void)
//{
//     float TotalCurrent = abs(Chassis.Wheel[WHEEL_FL].Motor.Current.Set) +
//                          abs(Chassis.Wheel[WHEEL_FR].Motor.Current.Set) +
//                          abs(Chassis.Wheel[WHEEL_RL].Motor.Current.Set) +
//                          abs(Chassis.Wheel[WHEEL_RR].Motor.Current.Set);

//    if (TotalCurrent > CurrentLimit)
//    {
//        float CurrentZoomFactor = CurrentLimit / (float)TotalCurrent;
//        for (int i = 0; i < 4; i++)
//        {
//            Chassis.Wheel[i].Motor.Current.Set *= CurrentZoomFactor;
//        }
//    }

//    // Chassis.Wheel[WHEEL_FL].Motor.Current.Set = ConstrainF(Chassis.Wheel[WHEEL_FL].Motor.Current.Set, Current_Limit, -Current_Limit);
//    // Chassis.Wheel[WHEEL_FR].Motor.Current.Set = ConstrainF(Chassis.Wheel[WHEEL_FR].Motor.Current.Set, Current_Limit, -Current_Limit);
//    // Chassis.Wheel[WHEEL_RL].Motor.Current.Set = ConstrainF(Chassis.Wheel[WHEEL_RL].Motor.Current.Set, Current_Limit, -Current_Limit);
//    // Chassis.Wheel[WHEEL_RR].Motor.Current.Set = ConstrainF(Chassis.Wheel[WHEEL_RR].Motor.Current.Set, Current_Limit, -Current_Limit);
//}
