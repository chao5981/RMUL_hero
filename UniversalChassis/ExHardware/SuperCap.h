#ifndef _SUPER_CAP_H_
#define _SUPER_CAP_H_

/**
 * @attention   采用UTF-8字符集编码
 */

#include "stdint.h"
#include "cmsis_os.h"

#define SUPERCAP_CAPACITY (5.f) // 5F

#define ERROR_UNDER_VOLTAGE 0b00000001
#define ERROR_OVER_VOLTAGE 0b00000010
#define ERROR_BUCK_BOOST 0b00000100
#define ERROR_SHORT_CIRCUIT 0b00001000
#define ERROR_HIGH_TEMPERATURE 0b00010000
#define ERROR_NO_POWER_INPUT 0b00100000
#define ERROR_CAPACITOR 0b01000000 // 电容不同故障的对应位

#define SUPERCAP_OFFLINE_THRESHOLD 500U // 断连检测阈值(单位：ms)

typedef struct
{
    struct
    {
        uint8_t errorCode;
        float chassisPower;
        uint16_t chassisPowerLimit;
        uint8_t capEnergy;
    } Rx;

    __packed struct
    {
        uint8_t enableDCDC : 1;
        uint8_t systemRestart : 1;
        uint8_t resv0 : 6;
        uint16_t feedbackRefereePowerLimit;
        uint16_t feedbackRefereeEnergyBuffer;
        uint8_t resv1[3];
    } Tx;

    uint32_t LastOnlineTick;
} SuperCap_t;

void SuperCap_RxCallback(uint8_t data[8]);
void SuperCap_SendMessage(void);
uint8_t SuperCap_Checkconnect(void);

extern SuperCap_t SuperCap;

#endif
