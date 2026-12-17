/**
 * @file    RC_SBUS.c
 * @author  北工大PIP战队　李岢锦
 * @brief   SBUS航模协议解析
 *          控制器映射函数
 * @version 0.1
 * @date    2026-07-13
 * @details 所有从通道直接读取的数据范围都是363~1694
 *          不同的遥控器只需要写不同的映射函数
 *          SBUS接收部分是通用的
 */

#include"header.h"

RC_SBUS_t RC_SBUS = { 0 };

uint8_t SbusBuf[SBUS_FRAME_LENGTH];
uint8_t SbusForwardBuf[SBUS_FRAME_LENGTH - 2];

volatile uint32_t RC_SBUS_FrameSequence = 0;
extern UART_HandleTypeDef huart3;

void RC_SBUS_ET08A(void);

void RC_SBUS_Init(void)
{
    for (int i = 0; i < SBUS_CHANNEL_NUM; i++)
    {
        RC_SBUS.CH[i] = 1024;
    }

    RC_SBUS.SW1 = 0;
    RC_SBUS.SW2 = 0;
    RC_SBUS.FailSafe = 1;

    RC_SBUS.LastOnlineTick = 0;
    RC_SBUS.UpdateCounter = 0;
    RC_SBUS.LastFreqUpdateTick = 0;
    RC_SBUS.Freq = 0;
    
    HAL_UART_Receive_DMA(&huart3, SbusBuf, SBUS_FRAME_LENGTH);
}

void RC_SBUS_RxCallback(void)
{
    if (SbusBuf[0] != 0x0F || SbusBuf[24] != 0x00)
    {
        return;
    }

    RC_SBUS.CH[0]  = ((SbusBuf[1] | SbusBuf[2] << 8) & 0x07FF);
    RC_SBUS.CH[1]  = ((SbusBuf[2] >> 3 | SbusBuf[3] << 5) & 0x07FF);
    RC_SBUS.CH[2]  = ((SbusBuf[3] >> 6 | SbusBuf[4] << 2 | SbusBuf[5] << 10) & 0x07FF);
    RC_SBUS.CH[3]  = ((SbusBuf[5] >> 1 | SbusBuf[6] << 7) & 0x07FF);
    RC_SBUS.CH[4]  = ((SbusBuf[6] >> 4 | SbusBuf[7] << 4) & 0x07FF);
    RC_SBUS.CH[5]  = ((SbusBuf[7] >> 7 | SbusBuf[8] << 1 | SbusBuf[9] << 9) & 0x07FF);
    RC_SBUS.CH[6]  = ((SbusBuf[9] >> 2 | SbusBuf[10] << 6) & 0x07FF);
    RC_SBUS.CH[7]  = ((SbusBuf[10] >> 5 | SbusBuf[11] << 3) & 0x07FF);
    RC_SBUS.CH[8]  = ((SbusBuf[12] | SbusBuf[13] << 8) & 0x07FF);
    RC_SBUS.CH[9]  = ((SbusBuf[13] >> 3 | SbusBuf[14] << 5) & 0x07FF);
    RC_SBUS.CH[10] = ((SbusBuf[14] >> 6 | SbusBuf[15] << 2 | SbusBuf[16] << 10) & 0x07FF);
    RC_SBUS.CH[11] = ((SbusBuf[16] >> 1 | SbusBuf[17] << 7) & 0x07FF);
    RC_SBUS.CH[12] = ((SbusBuf[17] >> 4 | SbusBuf[18] << 4) & 0x07FF);
    RC_SBUS.CH[13] = ((SbusBuf[18] >> 7 | SbusBuf[19] << 1 | SbusBuf[20] << 9) & 0x07FF);
    RC_SBUS.CH[14] = ((SbusBuf[20] >> 2 | SbusBuf[21] << 6) & 0x07FF);
    RC_SBUS.CH[15] = ((SbusBuf[21] >> 5 | SbusBuf[22] << 3) & 0x07FF);

    RC_SBUS.SW1 = (SbusBuf[23] >> 0) & 0x01;
    RC_SBUS.SW2 = (SbusBuf[23] >> 1) & 0x01;
    RC_SBUS.FailSafe = (SbusBuf[23] >> 3) & 0x01;
		
	uint32_t NowTick = HAL_GetTick();
	RC_SBUS.LastOnlineTick = NowTick;
    RC_SBUS.NewFrameFlag = 1;

    // if (RC_SBUS.FailSafe == 0)
    // {
    //     
    //     RC_SBUS_ET08A();

    //     RC_SBUS.UpdateCounter++;
    //     if (NowTick - RC_SBUS.LastFreqUpdateTick > 2000)
    //     {
    //         RC_SBUS.Freq = RC_SBUS.UpdateCounter * 1000 / (NowTick - RC_SBUS.LastFreqUpdateTick);
    //         RC_SBUS.UpdateCounter = 0;
    //         RC_SBUS.LastFreqUpdateTick = NowTick;
    //     }
    // }

    if (RC_SBUS.FailSafe != 0)
    {
        RC_SBUS.Pad.SC = RC_SBUS_ET08A_SC_DISABLE_CTRL;
        RC_SBUS.Pad.CH0 = 1024;
        RC_SBUS.Pad.CH1 = 1024;
        RC_SBUS.Pad.CH2 = 1024;
        RC_SBUS.Pad.CH3 = 1024;
        return;
    }

    // 如果后续使用别的遥控器，在这里调用对应的映射函数
    RC_SBUS_ET08A();

    memcpy(SbusForwardBuf, &SbusBuf[1], sizeof(SbusForwardBuf));

    RC_SBUS_FrameSequence++;
    //ChassisBoard_SendSBUS();
}

/**
 * @brief 天地飞遥控器控制映射
 */
void RC_SBUS_ET08A(void)
{
    // 四个摇杆
    RC_SBUS.Pad.CH0 = RC_SBUS.CH[0];    // 右摇杆 左右
    RC_SBUS.Pad.CH1 = RC_SBUS.CH[1];    // 左摇杆 上下
    RC_SBUS.Pad.CH2 = RC_SBUS.CH[2];    // 右摇杆 上下
    RC_SBUS.Pad.CH3 = RC_SBUS.CH[3];    // 左摇杆 左右

    // 两个两档开关
    if (RC_SBUS.CH[4] < 1024)
        RC_SBUS.Pad.SA = 1;
    else
        RC_SBUS.Pad.SA = 2;

    if (RC_SBUS.CH[5] < 1024)
        RC_SBUS.Pad.SD = 1;
    else
        RC_SBUS.Pad.SD = 2;

    // 两个旋钮 但由于通道限制只能分配一个旋钮 这里给到LD
    RC_SBUS.Pad.LD = RC_SBUS.CH[6];

    // 两个三档开关
    // 根据天地飞的手册，需要在遥控器上开启“姿态模式”
    // 在该模式下，通过读取CH[7]的值来逆解出SB和SC的值
    uint16_t CH7 = RC_SBUS.CH[7];
    if      (CH7 < 186)  { RC_SBUS.Pad.SC = 1; RC_SBUS.Pad.SB = 1; }
    else if (CH7 < 384)  { RC_SBUS.Pad.SC = 2; RC_SBUS.Pad.SB = 1; }
    else if (CH7 < 640)  { RC_SBUS.Pad.SC = 3; RC_SBUS.Pad.SB = 1; }
    else if (CH7 < 896)  { RC_SBUS.Pad.SC = 1; RC_SBUS.Pad.SB = 2; }
    else if (CH7 < 1151) { RC_SBUS.Pad.SC = 2; RC_SBUS.Pad.SB = 2; }
    else if (CH7 < 1407) { RC_SBUS.Pad.SC = 3; RC_SBUS.Pad.SB = 2; }
    else if (CH7 < 1663) { RC_SBUS.Pad.SC = 1; RC_SBUS.Pad.SB = 3; }
    else if (CH7 < 1860) { RC_SBUS.Pad.SC = 2; RC_SBUS.Pad.SB = 3; }
    else                 { RC_SBUS.Pad.SC = 3; RC_SBUS.Pad.SB = 3; }

    // 至此8通道全部用完
    // 未使用的全部强行置于中位
    RC_SBUS.Pad.RD = 1024;
    RC_SBUS.Pad.CH4 = 1024;
}