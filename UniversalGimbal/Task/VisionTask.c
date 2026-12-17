/**
 * @attention   采用UTF-8字符集编码
 * @brief       小电脑通信任务（发射机构板）
 * @authors     北工大PIP战队 刘诗厚
 * @version     v3.0
 * @date        2026-XX-XX
 * @details     新构型：发射机构板只负责接收小电脑数据并转发给底盘板，
 *              不再在本地做 yaw/pitch 控制。yaw/小pitch 的闭环在底盘板。
 */

#include "header.h"

Vision_t Vision;

void VisionTask(void const *argument)
{
    uint32_t PrevWakeTick = HAL_GetTick();

    Vision.NUC = &NUC;
    Vision.VisionMode = VISION_MODE_ARMOR;
    Vision.DecisionMode = DECISION_MODE_SCREEN;

    while (1)
    {
        /* UART 回调会置位信号；1ms 超时保证即使无数据也周期处理超时/发送 */
        osSignalWait(0x0001, 1U);

        NUC_Process();

        /* 每 10ms 把小电脑的 yaw/pitch 指令打包转发给底盘板 */
        if ((HAL_GetTick() - PrevWakeTick) >= 10U)
        {
            PrevWakeTick = HAL_GetTick();
            ChassisBoard_SendNucGimbalCommand();
        }
    }
}
