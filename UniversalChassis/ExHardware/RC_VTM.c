/**
 * @attention   采用UTF-8字符集编码
 * @brief       RM图传链路控制器(VTM) 接收函数
 * @authors     北工大PIP战队 樊郡捷
 * @version     v1.0
 * @date        2024-10-14
 * @details
 */

#include "header.h"
#include "RC_VTM.h"

uint8_t VtmBuf[21];
RC_VTM_t RC_VTM = {0};

void RC_VTM_Init(void)
{

    RC_VTM.Pad.CH0 = 1024;
    RC_VTM.Pad.CH1 = 1024;
    RC_VTM.Pad.CH2 = 1024;
    RC_VTM.Pad.CH3 = 1024;
    RC_VTM.Pad.CH4 = 1024;
    RC_VTM.Pad.S1 = 0;
    RC_VTM.Pad.S2 = 0;
    RC_VTM.Pad.Switch = 0;
    RC_VTM.Pad.Stop = 0;
    RC_VTM.Pad.Trigger = 0;

    RC_VTM.Key.Raw = 0;
    RC_VTM.Mouse.L = 0;
    RC_VTM.Mouse.R = 0;
    RC_VTM.Mouse.M = 0;
    RC_VTM.Mouse.X = 0;
    RC_VTM.Mouse.Y = 0;
    RC_VTM.Mouse.Z = 0;

    RC_VTM.PackageCount = 0;
    RC_VTM.StickyCount = 0;
    RC_VTM.ErrorCount = 0;
    RC_VTM.LastOnlineTick = 0;
}

void RC_VTM_RxCallback(void)
{
    if (VtmBuf[0] != 0xA9 || VtmBuf[1] != 0x53)
        //	|| CRC16_VerifyChecksum(VtmBuf, 21)
        return;
    RC_VTM.Pad.CH0 = (VtmBuf[2] | VtmBuf[3] << 8) & 0x07ff;
    RC_VTM.Pad.CH1 = (VtmBuf[3] >> 3 | VtmBuf[4] << 5) & 0x07ff;
    RC_VTM.Pad.CH2 = (VtmBuf[4] >> 6 | VtmBuf[5] << 2 | VtmBuf[6] << 10) & 0x07ff;
    RC_VTM.Pad.CH3 = ((VtmBuf[6] >> 1) | (VtmBuf[7] << 7)) & 0x07ff;
    RC_VTM.Pad.Switch = (VtmBuf[7] >> 4) & 0x0003;
    RC_VTM.Pad.Stop = (VtmBuf[7] >> 6) & 0x0001;
    RC_VTM.Pad.S1 = (VtmBuf[7] >> 7) & 0x0001 == 1;
    RC_VTM.Pad.S2 = VtmBuf[8] & 0x0001;
    RC_VTM.Pad.CH4 = (VtmBuf[8] >> 1 | VtmBuf[9] << 7) & 0x07ff;
    RC_VTM.Pad.Trigger = (VtmBuf[9] >> 4) & 0x0001;
    RC_VTM.Mouse.X = (VtmBuf[10] | VtmBuf[11] << 8);
    RC_VTM.Mouse.Y = (VtmBuf[12] | VtmBuf[13] << 8);
    RC_VTM.Mouse.Z = (VtmBuf[14] | VtmBuf[15] << 8);
    RC_VTM.Mouse.L = (VtmBuf[16]) & 0x0003;
    RC_VTM.Mouse.R = (VtmBuf[16] >> 2) & 0x0003;
    RC_VTM.Mouse.M = (VtmBuf[16] >> 4) & 0x0003;
    RC_VTM.Key.Raw = (VtmBuf[17] | VtmBuf[18] << 8) & 0xffff;
    RC_VTM.PackageCount++;

    uint32_t NowTick = HAL_GetTick();

    if (RC_VTM.EnableKeyBoardCtrl)
    {
        Mouse.X = RC_VTM.Mouse.X;
        Mouse.Y = RC_VTM.Mouse.Y;
        Mouse.Z = RC_VTM.Mouse.Z;
        Mouse.L.Value = RC_VTM.Mouse.L;
        Mouse.R.Value = RC_VTM.Mouse.R;

        Keyboard.W.Value = RC_VTM.Key.Code.W;
        Keyboard.S.Value = RC_VTM.Key.Code.S;
        Keyboard.A.Value = RC_VTM.Key.Code.A;
        Keyboard.D.Value = RC_VTM.Key.Code.D;
        Keyboard.Shift.Value = RC_VTM.Key.Code.Shift;
        Keyboard.Ctrl.Value = RC_VTM.Key.Code.Ctrl;
        Keyboard.Q.Value = RC_VTM.Key.Code.Q;
        Keyboard.E.Value = RC_VTM.Key.Code.E;
        Keyboard.R.Value = RC_VTM.Key.Code.R;
        Keyboard.F.Value = RC_VTM.Key.Code.F;
        Keyboard.G.Value = RC_VTM.Key.Code.G;
        Keyboard.Z.Value = RC_VTM.Key.Code.Z;
        Keyboard.X.Value = RC_VTM.Key.Code.X;
        Keyboard.C.Value = RC_VTM.Key.Code.C;
        Keyboard.V.Value = RC_VTM.Key.Code.V;
        Keyboard.B.Value = RC_VTM.Key.Code.B;
    }

    RC_VTM.LastOnlineTick = NowTick;
    RC_VTM.UpdateCounter++;
    if (NowTick - RC_VTM.LastFreqUpdateTick > 2000)
    {
        RC_VTM.Freq = RC_VTM.UpdateCounter * 1000 / (NowTick - RC_VTM.LastFreqUpdateTick);
        RC_VTM.UpdateCounter = 0;
        RC_VTM.LastFreqUpdateTick = NowTick;
    }
}
