/**
 * @attention   采用UTF-8字符集编码
 * @brief       功率控制任务
 * @authors     北工大PIP战队 严博凯
 * @version     v1.0
 * @date        2024-10-23
 * @details
 */

#include "header.h"

#define POWER_CONTROL_TASK_UPDATE_TICK 20

PowerControl_t PowerControl = {0};

void PowerControlTask(void const *argument)
{
    uint32_t PreviousWakeTime = osKernelSysTick();

    PowerControl.Cap = &SuperCap;

    PowerControl.consparam = 2.78f;

    float initParam[2];
    initParam[0] = 0.0563292131f;
    initParam[1] = 3.77035546f;
    RLS_init(&PowerControl.RLS_PowerModel, 2, 1e-5f, 0.999f, initParam);
    PowerControl.param = RLS_getParamsVector(&PowerControl.RLS_PowerModel);

    while (1)
    {
        osDelayUntil(&PreviousWakeTime, POWER_CONTROL_TASK_UPDATE_TICK);

        // 超级电容通信部分
        PowerControl.Cap->Tx.enableDCDC = 1;
        PowerControl.Cap->Tx.systemRestart = 0;
        PowerControl.Cap->Tx.feedbackRefereePowerLimit = Referee.RobotStatus.ChassisPowerLimit;
        PowerControl.Cap->Tx.feedbackRefereeEnergyBuffer = Referee.PowerHeatData.BufferEnergy;
        PowerControl.Cap->Tx.resv0 = 0;
        memset(PowerControl.Cap->Tx.resv1, 0, sizeof(PowerControl.Cap->Tx.resv1));

//        SuperCap_SendMessage();

        // 功率模型参数更新

        float sample[2] = {0};
        float ChassisIdealPower = 0.f; // 理论上电机的功率，就是扭矩乘以角速度

        for (int i = 0; i < 4; i++)
        {
            if (Chassis.Wheel[i].Motor.isOffline == SET)
                continue;
            float Omega = RPM2RadsAfterGear(Chassis.Wheel[i].Motor.Speed.Real, &Chassis.Wheel[i].Motor);
            float Torque = DjiMotor_Current_Command2Real(&Chassis.Wheel[i].Motor, Chassis.Wheel[i].Motor.Current.Set) * Chassis.Wheel[i].Motor.TorqueConstant;

            ChassisIdealPower += Omega * Torque;
            sample[OMEGA] += fabsf(Omega);
            sample[TORQUE] += powf(Torque, 2.f);
        }

        RLS_update(&PowerControl.RLS_PowerModel, sample, PowerControl.Cap->Rx.chassisPower - ChassisIdealPower - PowerControl.consparam);
    }
}
