#ifndef _DJI_MOTOR_H_
#define _DJI_MOTOR_H_

/**
 * @attention   采用UTF-8字符集编码
 */

#include "UniversalMotor.h"

#define GM6020_TORQUE_CONSTANT          (0.741f)
#define GM6020_CURRENT_FULL_SCALE       (3.0f)
#define GM6020_CURRENT_COUNT_FULL_SCALE (16384.0f)
#define GM6020_TORQUE_PER_COUNT \
    (GM6020_TORQUE_CONSTANT * GM6020_CURRENT_FULL_SCALE / \
     GM6020_CURRENT_COUNT_FULL_SCALE)

typedef Motor_t DjiMotor_t;
typedef DjiMotor_t M3508_t;
typedef DjiMotor_t M2006_t;
typedef DjiMotor_t GM6020_t;

void M3508_Init(M3508_t *motor, int ID);
void M3508P14_Init(M3508_t *motor, int ID);
void M3508P100_Init(M3508_t *motor, int ID);
void M2006_Init(M2006_t *motor, int ID);
void GM6020_Init(GM6020_t *motor, int ID);
void DjiMotor_Update(DjiMotor_t *motor, uint8_t data[8]);
void DjiMotor_CanID_0x1FF_Output(void);
void DjiMotor_CanID_0x200_Output(void);
void DjiMotor_CanID_0x2FF_Output(void);
void DjiMotor_CanID_0x1FE_Output(void);
void DjiMotor_CanID_0x2FE_Output(void);
void DjiMotor_OfflineDetect(DjiMotor_t *motor);
float DjiMotor_Current_Command2Real(DjiMotor_t *motor, int32_t raw);
float DjiMotor_PowerEstimate(Motor_t *motor, float param0, float param1, float param2);
void DjiMotor_PowerControl_Calc(Motor_t *motor, float PowerTarget, float param0, float param1, float param2);

extern Motor_t *DjiMotor_CanID_0x1FF_List[4];
extern Motor_t *DjiMotor_CanID_0x200_List[4];
extern Motor_t *DjiMotor_CanID_0x2FF_List[3];
extern Motor_t *DjiMotor_CanID_0x1FE_List[4];
extern Motor_t *DjiMotor_CanID_0x2FE_List[3];

#endif
