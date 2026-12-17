/**
 * @attention   采用UTF-8字符集编码
 * @brief       调试任务
 * @authors     北工大PIP战队 樊郡捷
 * @version     v1.1
 * @date        2025-02-27
 * @details     发送数据供上位机绘制曲线
 *              由于云台板两个uart接口被占用，改为向底盘转发debug数据
 *              注意由于类型转换，小的浮点数读取不到
 */

#include "header.h"

#define DEBUG_TASK_UPDATE_TICK 2

volatile DebugData_t DebugData;

static uint32_t LastDebugDataBackTick = 0;

// extern float temph;
// float Vision_YawPathPreview(void);
// float Vision_YawSpinAiming(void);
// float Vision_YawSpinAimingFunction(float phase);
// float Vision_YawSpinTargetPhase(void);

static void DebugDataSend(void)
{

    uint32_t NowTick = HAL_GetTick();
    uint8_t Timeout = (NowTick - LastDebugDataBackTick >= 0);

    if (Timeout)
    {
        // for (int i = 0; i < 4; i++)
        // {
        //     float temp = DebugData.Value[i];

        //     if (temp > 32767.0f)
        //     {
        //         temp = 32767.0f;
        //     }
        //     else if (temp < -32768.0f)
        //     {
        //         temp = -32768.0f;
        //     }

        //     DebugData.SendValue[i] = (int16_t)temp;
        // }

        ChassisBoard_SendDebug();
        LastDebugDataBackTick = NowTick;
    }
}

void DebugTask(void const *argument)
{
    uint32_t PreviousWakeTime = osKernelSysTick();

    DebugData.Head = 0; // 0x55AA55AA
    DebugData.Tail = 0X7f800000;

    while (1)
    {
        uint32_t NowTick = HAL_GetTick();
        osDelayUntil(&PreviousWakeTime, DEBUG_TASK_UPDATE_TICK);

        //DebugData.Value[0] = Gimbal.Pitch.SpeedPID.P;             //Shooting.Friction_Synchronize.SpeedPID.P //Shooting.Friction[0].Motor.Speed.Real
        DebugData.Value[0] = Gimbal.Pitch.Motor.Current.Real;     //Shooting.Friction_Synchronize.SpeedPID.P //Shooting.Friction[0].Motor.Speed.Real
        DebugData.Value[1] = Shooting.Friction[SHOOTING_FRI_R].Motor.Current.Real;               //Shooting.Friction_Synchronize.SpeedPID.D
        DebugData.Value[2] = Shooting.Friction[SHOOTING_FRI_L].Motor.Current.Real;  
        DebugData.Value[3] = 0;
        DebugData.Value[4] = 0;
        DebugData.Value[5] = 0;

        //DebugData.Value[6] = Shooting.Friction[0].Motor.Speed.Real;
        // DebugData.Value[0] = Referee.ShootData.InitialSpeed; //-Shooting.Friction[1].Motor.Speed.Real

        /* 新构型：USART1 已用于新版 NUC 协议，不能再发旧的二进制调试帧；
           如需调试数据请通过 CAN 0x043 转发（chassis 侧接收）。 */
        // DebugDataSend();
    }
    // DebugData.Value[0] = Gimbal.Pitch.PositionPID.Error[0];
    // DebugData.Value[1] = Gimbal.Pitch.PositionPID.Output;
    // DebugData.Value[2] = Gimbal.Pitch.SpeedPID.Output;
    // DebugData.Value[3] = Vision_ShootingControl();
    // DebugData.Value[4] = Vision.AmmoSpeed;
    // DebugData.Value[5] = Vision_YawSpinAimingFunction(Vision_YawSpinTargetPhase());

    // DebugData.Value[0] = Controller.View.Yaw;   //位置设定值
    // DebugData.Value[1] = Inertial.Yaw;          //位置实际值
    // DebugData.Value[2] = Gimbal.Yaw.SpeedPID.Output;  //速度设定值
    // DebugData.Value[3] = Inertial.Gyro[AZ];     //速度实际值

    // DebugData.Value[0] = Inertial.Gyro[AZ];
    // DebugData.Value[1] = Gimbal.Yaw.PositionPID.Output;
    // DebugData.Value[2] = 0;
    // DebugData.Value[3] = 0;
}
