/**
 * @attention   采用UTF-8字符集编码
 * @brief       射击火控任务
 * @authors     北工大PIP战队 樊郡捷(1.0) 李岢锦（2.0）
 * @version     v2.0
 * @date        2025-9-19
 * @details     v1.0：实现了定频射击 卡弹检测
 *              v2.0：配合底盘状态机火控 增加致命错误处理 接收底盘错误标志
 */

#include "header.h"

#define SHOOTING_TASK_UPDATE_TICK 2
#define FEEDING_PERIOD_TICK (1000 * 1 / SHOOTING_FREQ)
#define FEEDING_AIMINGON_PERIOD_TICK (300 * 2 / SHOOTING_FREQ)

Shooting_t Shooting;

// 底盘错误标志位，控制是否允许发射
int isFeederReady;
int isFatalError = 1;

// 摩擦轮速度设定 根据规则设定大概转速 同环境下先打几发校准射速防止超射速
int FRICTIONDEPLOYSETSPEED = 6500;
int FRICTIONSETSPEED = 4300;

// static int PrevEnableState = RESET;

void Shooting_FrictionSpeedPID_Calc(int frictionNum);
void Shooting_FrictionSynchronizedPID_Calc(void);
void ChassisShootingErrors(void);
void Shooting_MotorOutput(void);
void Shooting_Disable(void);
void SelfAdaptInitSpeed(void);


void ShootingTask(void const *argument)
{
    uint32_t PreviousWakeTime = osKernelSysTick();

    Shooting.Feeding.PrevTick = 0;

    PID_InitStruct_t PID_InitParam = {0};
    PID_InitParam.DeltaTime = SHOOTING_TASK_UPDATE_TICK / 1000.f;

    M3508_Init(&Shooting.Friction[SHOOTING_FRI_L].Motor, 1);
    M3508_Init(&Shooting.Friction[SHOOTING_FRI_R].Motor, 2);

    // 摩擦轮采用分段参数 PID参数在计算函数中根据误差大小赋值
    PID_InitParam.kP = 7.2;
    PID_InitParam.kI = 10;
    PID_InitParam.kD = 0.00004;
    PID_InitParam.MaxError = FLOAT_MAX_VAL;
    PID_InitParam.MaxOutput = 10000;
    PID_InitParam.I_Max = 200;
    PID_InitParam.DeadBand = 0;
    PID_InitParam.IntegralBand = 600;
    PID_Init(&Shooting.Friction[SHOOTING_FRI_L].SpeedPID, &PID_InitParam);
    PID_Init(&Shooting.Friction[SHOOTING_FRI_R].SpeedPID, &PID_InitParam);
    LPF_1stOrderIIR_Init(&Shooting.Friction[SHOOTING_FRI_L].SpeedFilter, SHOOTING_TASK_UPDATE_TICK / 1000.f, 12);
    LPF_1stOrderIIR_Init(&Shooting.Friction[SHOOTING_FRI_R].SpeedFilter, SHOOTING_TASK_UPDATE_TICK / 1000.f, 12);

    PID_InitParam.kP = 10;
    PID_InitParam.kI = 0;
    PID_InitParam.kD = 0.001; // 0.0006
    PID_InitParam.MaxError = FLOAT_MAX_VAL;
    PID_InitParam.MaxOutput = 10000;
    PID_InitParam.I_Max = 200;
    PID_InitParam.DeadBand = 0;
    PID_InitParam.IntegralBand = 800;
    PID_Init(&Shooting.Friction_Synchronize[SHOOTING_FRI_L].SpeedPID, &PID_InitParam);
    PID_Init(&Shooting.Friction_Synchronize[SHOOTING_FRI_R].SpeedPID, &PID_InitParam);

    int PrevEnableState = SET;
    Shooting.isFritionRealOn = RESET;

    uint32_t lastshootcmdtick = 0;

    ChassisBoard_SendShooting(GIMBAL_CMD_ENABLE);

    while (1)
    {
        osDelayUntil(&PreviousWakeTime, SHOOTING_TASK_UPDATE_TICK);

        // 检查底盘拨弹盘状态
        ChassisShootingErrors();

        // 底盘使能命令：边沿检测
         if (Controller.isEnable != PrevEnableState)
        {
            if (Controller.isMaster == RESET)
                ChassisBoard_SendShooting(GIMBAL_CMD_DISABLE);

            if (Controller.isMaster == SET && PrevEnableState == RESET)
                ChassisBoard_SendShooting(GIMBAL_CMD_ENABLE);

            PrevEnableState = Controller.isMaster;
        }

        // 当前处于失能状态：电平处理
        if (Controller.isEnable == RESET)
        {
            Shooting_Disable();
            continue;
        }

        // 定频射击指令发送控制
        uint32_t NowTick = HAL_GetTick();
        Shooting.Feeding_Period_Tick = Controller.AimingOn ? FEEDING_AIMINGON_PERIOD_TICK : FEEDING_PERIOD_TICK;

        if (Controller.ShootingOn && Controller.FrictionOn && isFeederReady &&
            Referee.PowerHeatData.Shooter42mmBarrelHeat < 105 &&
            HAL_GetTick() - Shooting.LastFeedingTick > Shooting.Feeding_Period_Tick &&
            (!Controller.AimingOn ||
             (Controller.AimingOn && NUC.FireCtrl.isFireAllowed &&
              NUC.State == NUC_STATE_RUNNING)))
        {
            ChassisBoard_SendShooting(GIMBAL_CMD_SHOOT_ONE);
            Shooting.LastFeedingTick = HAL_GetTick();
        }

        SelfAdaptInitSpeed();
        //DetectAllowance42mm();

        // 摩擦轮控制
        if (Controller.FrictionOn == SET && isFatalError != 0 && Controller.isMaster == SET && isFeederReady != 0)
        {
                Shooting.Friction[SHOOTING_FRI_L].Motor.Speed.Set = FRICTIONSETSPEED;
                Shooting.Friction[SHOOTING_FRI_R].Motor.Speed.Set = -FRICTIONSETSPEED;
        }
        else
        {
            Shooting.Friction[SHOOTING_FRI_L].Motor.Speed.Set = 0;
            Shooting.Friction[SHOOTING_FRI_R].Motor.Speed.Set = 0;
        }

        if (Referee.GameStatus.GameProgress != 4)
        {
            SelfAdaptInitSpeed();
        }
        
        Shooting_FrictionSpeedPID_Calc(SHOOTING_FRI_L);
        Shooting_FrictionSpeedPID_Calc(SHOOTING_FRI_R);
        Shooting_FrictionSynchronizedPID_Calc();
        
        Shooting_MotorOutput();

        if (Shooting.Friction[0].Motor.Speed.Real > 1000 && Shooting.Friction[1].Motor.Speed.Real < -1000)
            Shooting.isFritionRealOn = SET;
        else
            Shooting.isFritionRealOn = RESET;
    }
}

/// @brief 自适应弹速，在开赛前打一轮弹丸，调整非部署和部署下的转速设定（.h中设定）
/// @param  
void SelfAdaptInitSpeed(void)
{
    if (Referee.GameStatus.GameProgress != 4)
    {
        if (Referee.ShootData.InitialSpeed != 0)
        {
            if (Controller.FrictionOn && Referee.ShootData.InitialSpeed > RULESETSINITPEED)
                FRICTIONSETSPEED -= 50;
            else if (Controller.FrictionOn && Referee.ShootData.InitialSpeed < MYSETINITLOWESTSPEED)
                FRICTIONSETSPEED += 20;
        }    
    }
    else
    {
        if (Referee.ShootData.InitialSpeed != 0)
        {
            if (Controller.FrictionOn && Referee.ShootData.InitialSpeed > RULESETSINITPEED)
                FRICTIONSETSPEED -= 50;
        }
    }
}

/// @brief 接收底盘发来的错误标志 调整错误标志位
/// @param
void ChassisShootingErrors(void)
{
    if (Shooting.Errflag & ERR_FEEDER_FATAL_FAILURE)
    {
        isFeederReady = 0;
        isFatalError = 0;
    }
    else
    {
        isFatalError = 1;

        // 在没有致命错误的前提下，再检查是否有 普通卡弹错误、超热临界
        if (Shooting.Errflag & ERR_FEEDER_STUCK)
            isFeederReady = 0;
        else
        {
            DjiMotor_OfflineDetect(&Shooting.Friction[0].Motor);
            DjiMotor_OfflineDetect(&Shooting.Friction[1].Motor);

            if (Shooting.Friction[0].Motor.isOffline == SET || Shooting.Friction[1].Motor.isOffline == SET)
                isFeederReady = 0;
            else
                isFeederReady = 1;
        }
    }
}

void Shooting_FrictionSpeedPID_Calc(int frictionNum)
{
    PID_Calc(&Shooting.Friction[frictionNum].SpeedPID, Shooting.Friction[frictionNum].Motor.Speed.Real, Shooting.Friction[frictionNum].Motor.Speed.Set);
}

void Shooting_FrictionSynchronizedPID_Calc(void)
{
    float TargetSpeed = (Shooting.Friction[SHOOTING_FRI_L].Motor.Speed.Real + (-Shooting.Friction[SHOOTING_FRI_R].Motor.Speed.Real)) / 2;
    PID_Calc(&Shooting.Friction_Synchronize[SHOOTING_FRI_L].SpeedPID, Shooting.Friction[SHOOTING_FRI_L].Motor.Speed.Real, TargetSpeed);
    PID_Calc(&Shooting.Friction_Synchronize[SHOOTING_FRI_R].SpeedPID, Shooting.Friction[SHOOTING_FRI_R].Motor.Speed.Real, -TargetSpeed);

    Shooting.Friction[SHOOTING_FRI_L].Motor.Current.Set = Shooting.Friction[SHOOTING_FRI_L].SpeedPID.Output + Shooting.Friction_Synchronize[SHOOTING_FRI_L].SpeedPID.Output;
    Shooting.Friction[SHOOTING_FRI_R].Motor.Current.Set = Shooting.Friction[SHOOTING_FRI_R].SpeedPID.Output + Shooting.Friction_Synchronize[SHOOTING_FRI_R].SpeedPID.Output;
}

void Shooting_MotorOutput(void)
{
    DjiMotor_CanID_0x200_Output();
}

void Shooting_Disable(void)
{
    Shooting.Friction[SHOOTING_FRI_L].Motor.Current.Set = 0;
    Shooting.Friction[SHOOTING_FRI_R].Motor.Current.Set = 0;
    Shooting_MotorOutput();
}
