/**
 * @attention   采用UTF-8字符集编码
 * @brief       NUC数据收发
 * @authors     北工大PIP战队 刘诗厚
 * @version     v2.0
 * @date        2025-12-26
 * @details     键位的提取上做了修改，上位机把所有的键位发送出来了,留出调试空间？而且上位机把鼠标的控制和云台自瞄耦合在一起了，所以下位机还需要做特化处理
 */

#include "header.h"

uint8_t RC_Vision_RxBuf[10] = {0};
RC_Vision_t RC_Vision;

extern osThreadId VisionHandle;

void RC_Vision_Init(void)
{
    RC_Vision.UpdateCounter = 0;
    RC_Vision.LastFreqUpdateTick = 0;
    RC_Vision.Freq = 0;

    RC_Vision.LastOnlineTick = 0;
}

void RC_Vision_RxCallback(void)
{
    uint32_t NowTick = HAL_GetTick();

    RC_Vision.Mouse.X = RC_Vision_RxBuf[0] | (RC_Vision_RxBuf[1] << 8); // Mouse X axis
    RC_Vision.Mouse.Y = RC_Vision_RxBuf[2] | (RC_Vision_RxBuf[3] << 8); // Mouse Y axis
    RC_Vision.Mouse.Z = RC_Vision_RxBuf[4] | (RC_Vision_RxBuf[5] << 8); // Mouse Z axis
    RC_Vision.Mouse.L = RC_Vision_RxBuf[6];                             // Mouse Left Is Press
    RC_Vision.Mouse.R = RC_Vision_RxBuf[7];                             // Mouse Right Is Press
    RC_Vision.Key.Raw = RC_Vision_RxBuf[8] | (RC_Vision_RxBuf[9] << 8); // KeyBoard value

    if (RC_Vision.EnableKeyBoardCtrl)
    {
        Mouse.X = (int)(RC_Vision.Mouse.X * 0.5f);
        Mouse.Y = (int)(RC_Vision.Mouse.Y * 0.5f);
        Mouse.Z = RC_Vision.Mouse.Z | Mouse.Z;
        Mouse.L.Value = RC_Vision.Mouse.L;
        Mouse.R.Value = RC_Vision.Mouse.R;

        Keyboard.W.Value = RC_Vision.Key.Code.W;
        Keyboard.S.Value = RC_Vision.Key.Code.S;
        Keyboard.A.Value = RC_Vision.Key.Code.A;
        Keyboard.D.Value = RC_Vision.Key.Code.D;
        Keyboard.Shift.Value = RC_Vision.Key.Code.Shift;
        Keyboard.Ctrl.Value = RC_Vision.Key.Code.Ctrl;
        Keyboard.Q.Value = RC_Vision.Key.Code.Q;
        Keyboard.E.Value = RC_Vision.Key.Code.E;
        Keyboard.R.Value = RC_Vision.Key.Code.R;
        Keyboard.F.Value = RC_Vision.Key.Code.F;
        Keyboard.G.Value = RC_Vision.Key.Code.G;
        Keyboard.Z.Value = RC_Vision.Key.Code.Z;
        Keyboard.X.Value = RC_Vision.Key.Code.X;
        Keyboard.C.Value = RC_Vision.Key.Code.C;
        Keyboard.V.Value = RC_Vision.Key.Code.V;
        Keyboard.B.Value = RC_Vision.Key.Code.B;
    }

    RC_Vision.UpdateCounter++;
    if (NowTick - RC_Vision.LastFreqUpdateTick > 2000)
    {
        RC_Vision.Freq = RC_Vision.UpdateCounter * 1000 / (NowTick - RC_Vision.LastFreqUpdateTick);
        RC_Vision.UpdateCounter = 0;
        RC_Vision.LastFreqUpdateTick = NowTick;
    }

    RC_Vision.LastOnlineTick = NowTick;
}
