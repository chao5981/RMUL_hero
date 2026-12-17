#ifndef _CALIBRATION_UTILS_H_
#define _CALIBRATION_UTILS_H_

/**
 * @attention   采用UTF-8字符集编码
 */

#include "stdint.h"

uint8_t Calibration_IsFinite(float Value);
uint8_t Calibration_IsFiniteArray(const float* Data, uint32_t Length);
uint16_t Calibration_GetChecksum(const void* Data, uint16_t Length);

#endif
