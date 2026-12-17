/**
 * @attention   采用UTF-8字符集编码
 * @brief       射击火控任务
 * @authors     北工大PIP战队 樊郡捷(1.0) 李岢锦（2.1） 段淇文 (2.2)
 * @version     v2.0
 * @date        2025-11-18
 * @details     v1.0：实现了定频射击 卡弹检测
 *              v2.0：使用状态机对状态进行维护 增加致命错误处理 通过daemontask将错误标志上传云台板
 *              v2.1：优化卡弹恢复逻辑 新增接口专门用于上下板火控通信
 *              v2.2：优化切换执行逻辑
 */

#include "header.h"

#define SHOOTING_TASK_UPDATE_TICK 2
#define FEEDING_PERIOD_TICK (1000 * 1 / SHOOTING_FREQ)
#define FEEDING_COMPENSATE_ANGLE  0

volatile ChassisShooting_t ChassisShooting;

static uint32_t LastErrBackTick = 0;
static uint8_t LastErrFlag = 0xFF;
static float FeederZeroOffset = 0.0f;
static uint32_t LastYawSendTick = 0;

static void Shooting_CheckStuck(void);   // 卡弹检测
void Shooting_Disable(void);             // 执行失能，带自动复位
static void Shooting_Calibrating(void);  // 零点反转校准
void Shooting_Idle();                    // 执行空闲
void Shooting_FatalErr();                // 直接断电，不进行任何操作
static void Feeding_Once(void);          // 执行一次发射
void LEDStateChange(LEDState_e LED);     // LED切换
static void Shooting_StateActions(void); // 执行相应状态行为
static void Shooting_StateTrans(void);   // 处理状态转移
static void Shooting_StateSend(void);    // 降低错误标志发射频率，防止堵占
void Shooting_MotorOutput(void);         // 拨弹盘电机

void ChassisShooting_OnCANReceive(GimbalCommand_e cmd, uint8_t *data); // 通信接口

/// @brief 执行一次发射
/// @param
float extra = 0;
static void Feeding_Once(void)
{
    if (ChassisShooting.StuckCounter > 0)
    {
        ChassisShooting.StuckCounter--;
    }
    ChassisShooting.Motor.Position.UnwrapedAfterGear.Set -= (360.f / FEEDING_AMMO_PER_TURN + FEEDING_COMPENSATE_ANGLE);
    ChassisShooting.LastFeedingTick = HAL_GetTick();
    ChassisShooting.PendingShots--;
}

void ShootingTask(void const *argument)
{
    uint32_t PreviousWakeTime = osKernelSysTick();

    PID_InitStruct_t PID_InitParam = {0};
    PID_InitParam.DeltaTime = SHOOTING_TASK_UPDATE_TICK / 1000.f;

    M3508P100_Init(&ChassisShooting.Motor, 7);

    PID_InitParam.kP = 160; //300
    PID_InitParam.kI = 0;
    PID_InitParam.kD = 0;
    PID_InitParam.MaxError = FLOAT_MAX_VAL;
    PID_InitParam.MaxOutput = 5000;    //10000
    PID_InitParam.I_Max = 0;
    PID_InitParam.DeadBand = 0;
    PID_InitParam.IntegralBand = FLOAT_MAX_VAL;
    PID_Init(&ChassisShooting.PositionPID, &PID_InitParam);

    PID_InitParam.kP = 20;   //7
    PID_InitParam.kI = 25;  //32
    PID_InitParam.kD = 0;    //0.05
    PID_InitParam.MaxError = FLOAT_MAX_VAL;
    PID_InitParam.MaxOutput = 14000;    //14000
    PID_InitParam.I_Max = 1500;        //10000
    PID_InitParam.DeadBand = 0;
    PID_InitParam.IntegralBand = 2000;  //8000
    PID_Init(&ChassisShooting.SpeedPID, &PID_InitParam);

    // 状态初始化
    ChassisShooting.State = FEEDER_STATE_IDLE;
    ChassisShooting.Calibrating_Phase = 0;
    ChassisShooting.isEnable = 0;
    FeederZeroOffset = 0.0f;

    osDelay(500);

    while (1)
    {
        osDelayUntil(&PreviousWakeTime, SHOOTING_TASK_UPDATE_TICK);
        uint32_t Nowtick = HAL_GetTick();

        Motor_UpdateUnwrap(&ChassisShooting.Motor); // 更新拨弹盘的累计角度->解卷绕 注意采样定理

        /* 新构型：状态 A（未装发射机构）禁止拨弹 */
        if (Controller.RobotState != ROBOT_STATE_B)
        {
            ChassisShooting.isEnable = 0;
            ChassisShooting.PendingShots = 0;
        }

        if (!Controller_IsNormalControlEnabled())
        {
            Shooting_Disable();
            Shooting_StateSend();
            Shooting_MotorOutput();
            continue;
        }

        Shooting_StateActions(); // 执行状态行为

        Shooting_StateTrans(); // 更新状态

        Shooting_StateSend(); // 向云台发送错误标志

        // 非失能才进行PID解算
        if (ChassisShooting.State == FEEDER_STATE_CALIBRATING && ChassisShooting.Calibrating_Phase == 0)
        {
            ChassisShooting.Motor.Speed.Set = CALIBRATING_SPEED;
            PID_Calc(&ChassisShooting.SpeedPID, ChassisShooting.Motor.Speed.Real, ChassisShooting.Motor.Speed.Set);
            ChassisShooting.Motor.Current.Set = ChassisShooting.SpeedPID.Output;
        }
        else if (ChassisShooting.State != FEEDER_STATE_DISABLED)
        {
            Motor_UnwrapedAfterGearPositionPID_Calc(&ChassisShooting.Motor, &ChassisShooting.PositionPID, &ChassisShooting.SpeedPID);
        }
        
        Shooting_MotorOutput();
    }
}

/// @brief 执行相应状态行为
/// @param
static void Shooting_StateActions(void)

{
    uint32_t NowTick = HAL_GetTick();
    switch (ChassisShooting.State)
    {
    case FEEDER_STATE_DISABLED:
    {
        Shooting_Disable();
        break;
    }
    case FEEDER_STATE_CALIBRATING:
    {   
        Shooting_Calibrating();
        LEDStateChange(LED_B);
        break;
    }
    case FEEDER_STATE_IDLE:
    {
        LEDStateChange(LED_DISABLE);
        Shooting_Idle();
        break;
    }
    case FEEDER_STATE_RUNNING:
    {
        // 卡弹检测
        Shooting_CheckStuck();

        // 存在待发射弹丸
        if (ChassisShooting.PendingShots > 0)
        {
            LEDStateChange(LED_G);
            Feeding_Once();
        }
        break;
    }
    case FEEDER_STATE_REVERSING:
    {
        LEDStateChange(LED_B); // 点亮蓝灯

        if (ChassisShooting.PrevState != FEEDER_STATE_REVERSING)
        {
            float per_degree = 360.f / FEEDING_AMMO_PER_TURN;

            float target_degree = roundf(ChassisShooting.StuckPosition / per_degree) * per_degree;

            // 保证反转
            if (target_degree >= ChassisShooting.StuckPosition)
            {
                target_degree += per_degree;
            }
            ChassisShooting.Motor.Position.UnwrapedAfterGear.Set = target_degree;
        }
        break;
    }
    case FEEDER_STATE_FORWARDING_RECOVERY:
    {
        LEDStateChange(LED_B);
        
        // 仅在刚进入该状态时，设置一次正转恢复的目标
        if (ChassisShooting.PrevState != FEEDER_STATE_FORWARDING_RECOVERY)
            ChassisShooting.Motor.Position.UnwrapedAfterGear.Set = ChassisShooting.OriginalTarget;
        break;
    }
    case FEEDER_STATE_FATAL_ERROR:
    {
        LEDStateChange(LED_R); // 点亮红灯

        Shooting_FatalErr();
        break;
    }
    default:
        break;
    }
}

/// @brief 状态判断和切换
/// @param
static void Shooting_StateTrans(void)
{
    uint32_t NowTick = HAL_GetTick();

    if (ChassisShooting.State != ChassisShooting.PrevState)
    {
        ChassisShooting.PrevState = ChassisShooting.State;
        ChassisShooting.StateChangeTick = NowTick;
    }

    switch (ChassisShooting.State)
    {
    case FEEDER_STATE_DISABLED:
    {
        if (ChassisShooting.isEnable)
        {
            ChassisShooting.State = FEEDER_STATE_CALIBRATING;
            ChassisShooting.StateChangeTick = NowTick; // 立即记录进入校准的时间，防止下帧 StateActions 读到旧值
        }
        break;
    }
    case FEEDER_STATE_CALIBRATING:
    {
        if (!ChassisShooting.isEnable)
        {
            ChassisShooting.State = FEEDER_STATE_DISABLED;
            ChassisShooting.Calibrating_Phase = 0;
            break;
        }

        if (ChassisShooting.Calibrating_Phase == 2)
        {
            ChassisShooting.State = FEEDER_STATE_IDLE;
            ChassisShooting.Calibrating_Phase = 0;
        }
        break;
    }
    case FEEDER_STATE_IDLE:
    {
        if (!ChassisShooting.isEnable)
        {
            ChassisShooting.State = FEEDER_STATE_DISABLED;
        }
        else if (ChassisShooting.PendingShots > 0)
        {
            ChassisShooting.State = FEEDER_STATE_RUNNING;
        }
        break;
    }
    case FEEDER_STATE_RUNNING:
    {
        if (!ChassisShooting.isEnable)
        {
            ChassisShooting.State = FEEDER_STATE_DISABLED;
        }
        else if (ChassisShooting.PendingShots == 0)
        {
            float Error = ChassisShooting.Motor.Position.UnwrapedAfterGear.Set - ChassisShooting.Motor.Position.UnwrapedAfterGear.Real;
            if (fabsf(Error) < 0.05f * 360.f / FEEDING_AMMO_PER_TURN)
            {
                ChassisShooting.State = FEEDER_STATE_IDLE;
            }
        }
        break;
    }
    case FEEDER_STATE_REVERSING:
    {
        if (!ChassisShooting.isEnable)
        {
            ChassisShooting.State = FEEDER_STATE_DISABLED;
            break;
        }

        float Error = ChassisShooting.Motor.Position.UnwrapedAfterGear.Set - ChassisShooting.Motor.Position.UnwrapedAfterGear.Real;

        // 检查反转是否成功到达目标
        if (fabsf(Error) < 0.05f * 360.f / FEEDING_AMMO_PER_TURN)
        {
            // 反转成功，卡弹解决
            CLEAR_BIT(ChassisShooting.Errflag, ERR_FEEDER_STUCK);
            ChassisShooting.StuckCounter = 0;
            ChassisShooting.State = FEEDER_STATE_IDLE;
        }
        // 反转超时，尝试正转
        else if (NowTick - ChassisShooting.StateChangeTick > STUCK_REVERSING_TIME)
        {
            ChassisShooting.State = FEEDER_STATE_FORWARDING_RECOVERY;
        }
        break;
    }
    case FEEDER_STATE_FORWARDING_RECOVERY:
    {
        if (!ChassisShooting.isEnable)
        {
            ChassisShooting.State = FEEDER_STATE_DISABLED;
            break;
        }

        float Error = ChassisShooting.Motor.Position.UnwrapedAfterGear.Set - ChassisShooting.Motor.Position.UnwrapedAfterGear.Real;

        // 检查正转是否成功
        if (fabsf(Error) < 0.05f * 360.f / FEEDING_AMMO_PER_TURN)
        {
            // 正转成功，卡弹解决
            CLEAR_BIT(ChassisShooting.Errflag, ERR_FEEDER_STUCK);
            ChassisShooting.StuckCounter = 0;
            ChassisShooting.State = FEEDER_STATE_IDLE;
        }
        // 正转超时，致命错误
        else if (NowTick - ChassisShooting.StateChangeTick > STUCK_REVERSING_TIME)
        {
            // CLEAR_BIT(Daemon.ErrorFlag, ERR_FEEDER_STUCK);
            SET_BIT(ChassisShooting.Errflag, ERR_FEEDER_FATAL_FAILURE);
            ChassisShooting.State = FEEDER_STATE_FATAL_ERROR;
        }
        break;
    }
    case FEEDER_STATE_FATAL_ERROR:
    {
        // 只有手动失能才会改变状态
        if (!ChassisShooting.isEnable)
        {
            ChassisShooting.StuckCounter = 0;
            ChassisShooting.PendingShots = 0;

            CLEAR_BIT(ChassisShooting.Errflag, ERR_FEEDER_STUCK);
            CLEAR_BIT(ChassisShooting.Errflag, ERR_FEEDER_FATAL_FAILURE);

            ChassisShooting.State = FEEDER_STATE_DISABLED;
        }
    }
    default:
        break;
    }
}

/// @brief 降低错误标志发射频率 防止堵占
/// @param
static void Shooting_StateSend(void)
{
    uint32_t NowTick = HAL_GetTick();

    uint8_t IsStateChanged = (ChassisShooting.Errflag != LastErrFlag);
    uint8_t Timeout = (NowTick - LastErrBackTick >= 100);

    // 错误标志变化或者到时后再发送
    if (IsStateChanged || Timeout)
    {
        GimbalBoard_SendShootingState();

        LastErrFlag = ChassisShooting.Errflag;
        LastErrBackTick = NowTick;
    }
}

/// @brief LED切换
/// @param LED
void LEDStateChange(LEDState_e LED)
{
    if (LED == LED_R)
    {
        HAL_GPIO_WritePin(GPIOH, GPIO_PIN_10, GPIO_PIN_RESET); // 蓝灯灭
        HAL_GPIO_WritePin(GPIOH, GPIO_PIN_11, GPIO_PIN_RESET); // 绿灯灭
        HAL_GPIO_WritePin(GPIOH, GPIO_PIN_12, GPIO_PIN_SET);   // 红灯亮
    }
    else if (LED == LED_G)
    {
        HAL_GPIO_WritePin(GPIOH, GPIO_PIN_12, GPIO_PIN_RESET); // 红灯灭
        HAL_GPIO_WritePin(GPIOH, GPIO_PIN_10, GPIO_PIN_RESET); // 蓝灯灭
        HAL_GPIO_WritePin(GPIOH, GPIO_PIN_11, GPIO_PIN_SET);   // 绿灯亮
    }
    else if (LED == LED_B)
    {
        HAL_GPIO_WritePin(GPIOH, GPIO_PIN_12, GPIO_PIN_RESET); // 红灯灭
        HAL_GPIO_WritePin(GPIOH, GPIO_PIN_11, GPIO_PIN_RESET); // 绿灯灭
        HAL_GPIO_WritePin(GPIOH, GPIO_PIN_10, GPIO_PIN_SET);   // 蓝灯亮
    }
    else
    {
        HAL_GPIO_WritePin(GPIOH, GPIO_PIN_12, GPIO_PIN_RESET); // 红灯灭
        HAL_GPIO_WritePin(GPIOH, GPIO_PIN_11, GPIO_PIN_RESET); // 绿灯灭
        HAL_GPIO_WritePin(GPIOH, GPIO_PIN_10, GPIO_PIN_RESET); // 蓝灯灭
    }
}

/// @brief 卡弹检测
/// @param
void Shooting_CheckStuck(void)
{
    float Error = ChassisShooting.Motor.Position.UnwrapedAfterGear.Set - ChassisShooting.Motor.Position.UnwrapedAfterGear.Real;

    uint32_t NowTick = HAL_GetTick();

    if ((NowTick - ChassisShooting.Motor.LastOnlineTick < 200) &&
        (NowTick - ChassisShooting.LastFeedingTick > 500) &&
        (-Error > 0.25f * 360.f / FEEDING_AMMO_PER_TURN) &&
        (fabsf(ChassisShooting.Motor.Current.Real) > 0.8f * ChassisShooting.SpeedPID.MaxOut))
    {
        // 点燃卡弹标志
        SET_BIT(ChassisShooting.Errflag, ERR_FEEDER_STUCK);

        // 更新卡弹计数器
        ChassisShooting.StuckCounter = 1;

        // 更新卡弹时间
        ChassisShooting.LastStuckTick = NowTick;

        // 清空发射队列
        ChassisShooting.PendingShots = 0;

        // 记录卡弹时电机信息
        ChassisShooting.StuckPosition = ChassisShooting.Motor.Position.UnwrapedAfterGear.Real;
        ChassisShooting.OriginalTarget = ChassisShooting.Motor.Position.UnwrapedAfterGear.Set;

        // 状态切换到反转中
        ChassisShooting.State = FEEDER_STATE_REVERSING;
    }
}

void Shooting_Idle()
{
    float current_degree = ChassisShooting.Motor.Position.UnwrapedAfterGear.Real - FeederZeroOffset;    // 当前角度
    float per_degree = 360.f / FEEDING_AMMO_PER_TURN;                                                   // 每弹角度
    float target_degree = roundf(current_degree / per_degree) * per_degree + FeederZeroOffset + FEEDING_COMPENSATE_ANGLE;          // 最近位置

    ChassisShooting.Motor.Position.UnwrapedAfterGear.Set = target_degree;

    // Shooting_MotorOutput();
}

void Shooting_FatalErr()
{
    ChassisShooting.Motor.Current.Set = 0;
}

void Shooting_MotorOutput(void)
{
    DjiMotor_CanID_0x1FF_Output();
    // DjiMotor_CanID_0x200_Output();
}

void Shooting_Disable(void)
{
    ChassisShooting.Motor.Current.Set = 0;
}

static void Shooting_Calibrating(void)
{
    uint32_t NowTick = HAL_GetTick();

    if (ChassisShooting.Calibrating_Phase == 0)
    {
        if (NowTick - ChassisShooting.StateChangeTick < 500)
        {
            return;
        }

        if (fabsf(ChassisShooting.Motor.Current.Real) > CALIBRATING_CURRENT || NowTick - ChassisShooting.StateChangeTick >= 5000)
        {
            float current_degree = ChassisShooting.Motor.Position.UnwrapedAfterGear.Real;
            ChassisShooting.Motor.Position.UnwrapedAfterGear.Set = current_degree - CALIBRATING_OFFSET_ANGLE;

            ChassisShooting.Calibrating_Phase = 1;
        }
    }
    else if (ChassisShooting.Calibrating_Phase == 1)
    {
        float Error = ChassisShooting.Motor.Position.UnwrapedAfterGear.Set - ChassisShooting.Motor.Position.UnwrapedAfterGear.Real;

        if (fabsf(Error) < 2.0f)
        {
            FeederZeroOffset = ChassisShooting.Motor.Position.UnwrapedAfterGear.Real;

            ChassisShooting.Calibrating_Phase = 2;
        }
    }
}

/// @brief 通信接口 接收云台发来的标志
/// @param cmd
/// @param data
void ChassisShooting_OnCANReceive(GimbalCommand_e cmd, uint8_t *data)
{
    /* 新构型：状态 A（未装发射机构）禁止拨弹，只接受状态 B 的射击命令 */
    if (Controller.RobotState != ROBOT_STATE_B)
    {
        ChassisShooting.isEnable = 0;
        ChassisShooting.PendingShots = 0;
        return;
    }

    switch (cmd)
    {
    case GIMBAL_CMD_ENABLE:
        ChassisShooting.isEnable = 1;
        break;
    case GIMBAL_CMD_DISABLE:
        ChassisShooting.isEnable = 0;
        break;
    case GIMBAL_CMD_SHOOT_ONE:
        if (ChassisShooting.PendingShots < 1)
        {
            ChassisShooting.PendingShots++;
        }
        break;
        // case GIMBAL_CMD_CLEAR_STUCK:
        // ChassisShooting.StuckCounter = 0;
        // break;
        // case GIMBAL_CMD_MANUAL_RESET:
        // if (ChassisShooting.State == FEEDER_STATE_FATAL_ERROR)
        //{
        // ChassisShooting.State == FEEDER_STATE_IDLE;
        // ChassisShooting.StuckCounter == 0;
        // CLEAR_BIT(Daemon.ErrorFlag, ERR_FEEDER_STUCK);
        // CLEAR_BIT(Daemon.ErrorFlag, ERR_FEEDER_FATAL_FAILURE);
        //}
        // break;
    default:
        break;
    }
}
