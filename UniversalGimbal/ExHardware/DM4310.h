#ifndef _DM4310_H_
#define _DM4310_H_

/**
 * @attention   采用UTF-8字符集编码
 */

#include "UniversalMotor.h"

#define DM_P_MIN    -12.5f
#define DM_P_MAX    12.5f
#define DM_V_MIN    -30.f
#define DM_V_MAX    30.f
#define DM_T_MIN    -10.f
#define DM_T_MAX    10.f

typedef Motor_t DM4310_t;

void DM4310_Init(DM4310_t* motor, int RxID, int TxID, float kP, float kD);
void DM4310_TryUpdate(int ID, uint8_t data[8]);
void DM4310_Update(DM4310_t* motor, uint8_t data[8]);
void DM4310_MitOutput(DM4310_t* motor);
void DM4310_Enable(DM4310_t* motor);
void DM4310_Disable(DM4310_t* motor);
void DM4310_SetZero(DM4310_t* motor);

//static uint16_t float_to_uint(float x, float x_min, float x_max, int bits);
//static float uint_to_float(int x_int, float x_min, float x_max, int bits);
#endif
