/**
 * @attention   采用UTF-8字符集编码
 * @brief       NUC数据收发
 * @authors     北工大PIP战队 刘诗厚
 * @version     v2.0
 * @date        2025-12-26
 * @details     键位的提取上做了修改，上位机把所有的键位发送出来了,留出调试空间？而且上位机把鼠标的控制和云台自瞄耦合在一起了，所以下位机还需要做特化处理
 */

#include "header.h"

uint8_t DbusBuf[18];
RC_DBUS_t RC_DBUS = {0};

void RC_DBUS_Init(void)
{
    RC_DBUS.Pad.CH0 = 1024;
    RC_DBUS.Pad.CH1 = 1024;
    RC_DBUS.Pad.CH2 = 1024;
    RC_DBUS.Pad.CH3 = 1024;
    RC_DBUS.Pad.CH4 = 1024;
    RC_DBUS.Pad.S1 = 3;
    RC_DBUS.Pad.S2 = 3;

    RC_DBUS.Key.Raw = 0;
    RC_DBUS.Mouse.L = 0;
    RC_DBUS.Mouse.R = 0;
    RC_DBUS.Mouse.X = 0;
    RC_DBUS.Mouse.Y = 0;
    RC_DBUS.Mouse.Z = 0;

    RC_DBUS.LastOnlineTick = 0;

    RC_DBUS.UpdateCounter = 0;
    RC_DBUS.LastFreqUpdateTick = 0;
    RC_DBUS.Freq = 0;

    /* DT7 接收机直接接在底盘板 USART3（C 板 DBUS 口） */
    HAL_UART_Receive_DMA(&huart3, DbusBuf, 18);
}

void RC_DBUS_RxCallback(void)
{
    RC_DBUS.Pad.CH0 = (DbusBuf[0] | (DbusBuf[1] << 8)) & 0x07ff;                             // Channel 0
    RC_DBUS.Pad.CH1 = ((DbusBuf[1] >> 3) | (DbusBuf[2] << 5)) & 0x07ff;                      // Channel 1
    RC_DBUS.Pad.CH2 = ((DbusBuf[2] >> 6) | (DbusBuf[3] << 2) | (DbusBuf[4] << 10)) & 0x07ff; // Channel 2
    RC_DBUS.Pad.CH3 = ((DbusBuf[4] >> 1) | (DbusBuf[5] << 7)) & 0x07ff;                      // Channel 3
    RC_DBUS.Pad.CH4 = DbusBuf[16] | (DbusBuf[17] << 8);
    RC_DBUS.Pad.S1 = ((DbusBuf[5] >> 4) & 0x000C) >> 2; // SwitCH left
    RC_DBUS.Pad.S2 = ((DbusBuf[5] >> 4) & 0x0003);      // SwitCH right

    RC_DBUS.Mouse.X = DbusBuf[6] | (DbusBuf[7] << 8);   // Mouse X axis
    RC_DBUS.Mouse.Y = DbusBuf[8] | (DbusBuf[9] << 8);   // Mouse Y axis
    RC_DBUS.Mouse.Z = DbusBuf[10] | (DbusBuf[11] << 8); // Mouse Z axis
    RC_DBUS.Mouse.L = DbusBuf[12];                      // Mouse Left Is Press
    RC_DBUS.Mouse.R = DbusBuf[13];                      // Mouse Right Is Press
    RC_DBUS.Key.Raw = DbusBuf[14] | (DbusBuf[15] << 8); // KeyBoard value

    uint32_t NowTick = HAL_GetTick();
    RC_DBUS.LastOnlineTick = NowTick;

    /* 新构型：DT7 的键鼠通道不再写入全局 Mouse/Keyboard；
       状态 B 的键鼠统一来自小电脑（RC_Vision，0x016/0x017）。 */

    RC_DBUS.UpdateCounter++;
    if (NowTick - RC_DBUS.LastFreqUpdateTick > 2000)
    {
        RC_DBUS.Freq = RC_DBUS.UpdateCounter * 1000 / (NowTick - RC_DBUS.LastFreqUpdateTick);
        RC_DBUS.UpdateCounter = 0;
        RC_DBUS.LastFreqUpdateTick = NowTick;
    }
}
