/**
 * @attention   采用UTF-8字符集编码
 * @brief       调试任务
 * @authors     北工大PIP战队 樊郡捷
 * @version     v1.0
 * @date        2024-10-14
 * @details     发送数据供上位机绘制曲线
 *              由于云台C板两个uart接口被占用，底盘接收云台转发的debug数据
 */

#include "header.h"

#define DEBUG_TASK_UPDATE_TICK 10

volatile DebugData_t DebugData;

void DebugTask(void const *argument)
{
    uint32_t PreviousWakeTime = osKernelSysTick();

    DebugData.Head = 0;//0x55AA55AA
    DebugData.Tail = 0X7f800000;

    while (1)
    {
        osDelayUntil(&PreviousWakeTime, DEBUG_TASK_UPDATE_TICK);
        
        
        
        DebugData.Value[0] = Gimbal.MotorYaw.Current.Real; 
        DebugData.Value[1] = 0;
        DebugData.Value[2] = 0;
        DebugData.Value[3] = 0;

        
        //DebugData.Value[4] = (float)Controller.isSpinMode;                                               
        DebugData.Value[5] = (float)Chassis.Move.CCW_CW.Set / Chassis.Wheel[WHEEL_FL].Motor.GearRatio; // 设定旋转轮速(rpm)

        HAL_UART_Transmit_DMA(&huart1, (uint8_t *)&DebugData, 40);

        //CDC_Transmit_FS((uint8_t *)&DebugData, sizeof(DebugData));
    }
}

    // DebugData.Value[0] = SuperCap.Rx.chassisPower; //ChassisShooting.PositionPID.Error[0];
    // DebugData.Value[1] = Referee.PowerHeatData.BufferEnergy; //ChassisShooting.PositionPID.P;
    // DebugData.Value[2] = PowerControl.Cap->Rx.capEnergy; //ChassisShooting.Motor.Position.UnwrapedAfterGear.Set;
    // DebugData.Value[3] = Chassis.Move.CCW_CW.Real; //ChassisShooting.Motor.Position.UnwrapedAfterGear.Real;

// DebugData.Value[0] = Chassis.Wheel[0].Motor.Speed.Set;  //ChassisShooting.Motor.Position.Set;//FusionINS.Robot.Speed.FB;
// DebugData.Value[1] = Chassis.Wheel[0].Motor.Speed.Real; //ChassisShooting.Motor.Position.Real;
// DebugData.Value[2] = Chassis.Wheel[0].SpeedPID.P;       //ChassisShooting.Motor.Speed.Set;
// DebugData.Value[3] = Chassis.Wheel[0].SpeedPID.I;       //ChassisShooting.Motor.Speed.Real;
// DebugData.Value[4] = Chassis.Wheel[0].SpeedPID.D;
// DebugData.Value[5] = Chassis.ChassisGimbalAngle;

// DebugData.Value[0] = ChassisShooting.Motor.Speed.Set;
// DebugData.Value[1] = ChassisShooting.Motor.Speed.Real;
// DebugData.Value[2] = ChassisShooting.SpeedPID.P;
// DebugData.Value[3] = ChassisShooting.SpeedPID.I;
// DebugData.Value[4] = ChassisShooting.SpeedPID.D;
// DebugData.Value[5] = 10.f;

//DebugData.Value[0] = ChassisShooting.PositionPID.Error[0];
//DebugData.Value[1] = ChassisShooting.PositionPID.P;
//DebugData.Value[2] = ChassisShooting.Motor.Position.UnwrapedAfterGear.Set;
//DebugData.Value[3] = ChassisShooting.Motor.Position.UnwrapedAfterGear.Real;
//DebugData.Value[4] = ChassisShooting.Motor.Current.Real;
//DebugData.Value[5] = ChassisShooting.SpeedPID.Error[0];

    // DebugData.Value[0] = Chassis.Wheel[0].SpeedPID.P; //ChassisShooting.PositionPID.Error[0];
    // DebugData.Value[1] = Chassis.Wheel[0].SpeedPID.I; //ChassisShooting.PositionPID.P;
    // DebugData.Value[2] = Chassis.Wheel[0].SpeedPID.D; //ChassisShooting.Motor.Position.UnwrapedAfterGear.Set;
    // DebugData.Value[3] = Chassis.Wheel[0].SpeedPID.Error[0]; //ChassisShooting.Motor.Position.UnwrapedAfterGear.Real;
    // DebugData.Value[4] = Chassis.Wheel[0].SpeedPID.Output;
    // DebugData.Value[5] = Chassis.Wheel[0].Motor.Speed.Set;
