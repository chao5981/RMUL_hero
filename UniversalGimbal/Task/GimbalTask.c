/**
 * @attention   采用UTF-8字符集编码
 * @brief       云台任务（新构型已停用）
 * @authors     北工大PIP战队 樊郡捷
 * @version     v3.0
 * @details     新构型下 yaw / 大 pitch / 小 pitch 的 PID 全部移到底盘板；
 *              发射机构板（原云台板）不再驱动 GM6020，也不再做惯量辨识。
 *              此处保留空实现以兼容 Gimbal_InertialInit.c 的链接引用。
 */

#include "header.h"

Gimbal_t Gimbal;

void Gimbal_YawPID_Calc(void)
{
}

void Gimbal_PitchPID_CalcWithConstrain(void)
{
}

void Gimbal_Yaw_AngleCtrl(void)
{
}

void Gimbal_Pitch_AngleCtrl(void)
{
}

void Gimbal_Motor_Output(void)
{
}

void Gimbal_Disable(void)
{
}

void GimbalTask(void const *argument)
{
    while (1)
    {
        osDelay(100);
    }
}
