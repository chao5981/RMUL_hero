#ifndef _RC_SBUS_H_
#define _RC_SBUS_H_

/**
 * @attention   采用UTF-8字符集编码
 * @brief       航模标准SBUS接收头文件
 * @details     16比例通道+2开关通道+失控保护
 */

#include "stm32f4xx_hal.h"
#include "stdint.h"

#define SBUS_FRAME_LENGTH   25
#define SBUS_CHANNEL_NUM    16

#define RC_SBUS_ET08A_SC_PAD_CTRL 1
#define RC_SBUS_ET08A_SC_COMPUTER_CTRL 3
#define RC_SBUS_ET08A_SC_DISABLE_CTRL 2

typedef struct 
{
    // 纯接收 与实际手柄映射无关
    uint16_t CH[SBUS_CHANNEL_NUM];
    uint8_t SW1;
    uint8_t SW2;
    uint8_t FailSafe;

    struct 
    {
        uint16_t CH0;
        uint16_t CH1;
        uint16_t CH2;
        uint16_t CH3;
        uint16_t CH4;

        uint16_t SA;
        uint16_t SB;
        uint16_t SC;
        uint16_t SD;
        
        uint16_t LD;
        uint16_t RD;
    } Pad;  // 航模遥控器基本都这些

    uint32_t LastOnlineTick;
    int UpdateCounter;
    uint32_t LastFreqUpdateTick;
    int Freq;
} RC_SBUS_t;

void RC_SBUS_Init(void);
void RC_SBUS_RxCallback(void);

extern uint8_t SbusBuf[SBUS_FRAME_LENGTH];
extern RC_SBUS_t RC_SBUS;

#endif // !_RC_SBUS_H_
