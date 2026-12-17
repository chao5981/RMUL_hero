/**
 * @attention   采用UTF-8字符集编码
 * @brief       守护进程任务（发射机构板，新构型）
 * @authors     北工大PIP战队 樊郡捷
 * @version     v2.0
 * @date        2026-XX-XX
 * @details     新构型下发射机构板没有本地遥控接收机，
 *              去掉原“遥控掉线重启”逻辑；仅保留错误/状态同步与 CPU 统计。
 */

#include "header.h"

Daemon_t Daemon;

volatile int IdleCounter = 0;

void IdleTask(void const *argument)
{
    HAL_TIM_Base_Start(&htim7); // 1MHz计数

    while (1)
    {
        int CounterVal = __HAL_TIM_GetCounter(&htim7);
        while (CounterVal == __HAL_TIM_GetCounter(&htim7))
            ;
        IdleCounter++;
    }
}

void DaemonTask(void const *argument)
{
    uint32_t PreviousWakeTime = osKernelSysTick();

    Daemon.ErrorFlag = 0;
    Daemon.CpuUsage = 0;

    osThreadDef(Idle, IdleTask, osPriorityIdle, 0, 128);
    osThreadCreate(osThread(Idle), NULL);

    while (1)
    {
        osDelayUntil(&PreviousWakeTime, 100);

        Daemon.CpuUsage = 100.f - (IdleCounter / 1000000.f / 0.1f * 100.f);
        IdleCounter = 0;

        ChassisBoard_SendError(); // 将发射机构板错误标志同步到底盘板
        ChassisBoard_SendState();
    }
}
