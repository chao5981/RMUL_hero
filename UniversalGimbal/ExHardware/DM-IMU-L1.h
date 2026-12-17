#ifndef _DM_IMU_L1_
#define _DM_IMU_L1_

/**
 * @attention   采用UTF-8字符集编码
 */

#include "stm32f4xx_hal.h"
#include "stdint.h"

#define ACCEL_CAN_MAX   (235.2f)
#define ACCEL_CAN_MIN   (-235.2f)
#define GYRO_CAN_MAX    (34.88f)
#define GYRO_CAN_MIN    (-34.88f)
#define PITCH_CAN_MAX   (90.0f)
#define PITCH_CAN_MIN   (-90.0f)
#define ROLL_CAN_MAX    (180.0f)
#define ROLL_CAN_MIN    (-180.0f)
#define YAW_CAN_MAX     (180.0f)
#define YAW_CAN_MIN     (-180.0f)
#define Quaternion_MIN  (-1.0f)
#define Quaternion_MAX  (1.0f)

#define CMD_READ    0
#define CMD_WRITE   1

typedef enum 
{
	REBOOT_IMU              = 0,
	ACCEL_DATA              = 1,
	GYRO_DATA               = 2,
	EULER_DATA              = 3,
	QUAT_DATA               = 4,
	SET_ZERO                = 5,
	ACCEL_CALI              = 6,
	GYRO_CALI               = 7,
	MAG_CALI                = 8,
	CHANGE_COM              = 9,
	SET_DELAY               = 10,
	CHANGE_ACTIVE           = 11,
	SET_BAUD                = 12,
	SET_CAN_ID              = 13,
	SET_MST_ID              = 14,
	DATA_OUTPUT_SELECTION   = 15,
	SAVE_PARAM              = 254,
	RESTORE_SETTING         = 255
} DM_IMU_Reg_ID_e;

typedef enum
{
	CAN_BAUD_1M     = 0,
	CAN_BAUD_500K   = 1,
	CAN_BAUD_400K   = 2,
	CAN_BAUD_250K   = 3,
	CAN_BAUD_200K   = 4,
	CAN_BAUD_100K   = 5,
	CAN_BAUD_50K    = 6,
	CAN_BAUD_25K    = 7
	
} DM_IMU_Baudrate_e;

typedef struct 
{
    uint8_t TX_ID;  // 控制报文的CANID 对应CANID
    uint8_t RX_ID;  // 反馈报文的CANID 对应MasterID

    float Pitch;
    float Roll;
    float Yaw;

    float Gyro[3];
    float Accel[3];

    float Q[4];

    float Cur_temp;

} DM_IMU_t;

void DM_IMU_Init(DM_IMU_t *DM_IMU, uint8_t TX_ID, uint8_t RX_ID);
void DM_IMU_OutputCMD(DM_IMU_t *DM_IMU, uint8_t Reg_ID, uint8_t WR_ID, uint32_t DATA);
void DM_IMU_UpdateAccel(DM_IMU_t *DM_IMU, uint8_t* Data);
void DM_IMU_UpdateGyro(DM_IMU_t *DM_IMU, uint8_t* Data);
void DM_IMU_UpdateEuler(DM_IMU_t *DM_IMU, uint8_t* Data);
void DM_IMU_UpdateQuaternion(DM_IMU_t *DM_IMU, uint8_t* Data);
void DM_IMU_UpdateData(DM_IMU_t *DM_IMU, uint8_t* Data);

void DM_IMU_Change_to_Active(DM_IMU_t *DM_IMU, uint32_t Delay);
void DM_IMU_Change_to_Request(DM_IMU_t *DM_IMU);
void DM_IMU_ReBoot(DM_IMU_t *DM_IMU);

void DM_IMU_Request_Accel(DM_IMU_t *DM_IMU);
void DM_IMU_Request_Gyro(DM_IMU_t *DM_IMU);
void DM_IMU_Request_Euler(DM_IMU_t *DM_IMU);
void DM_IMU_Request_Quat(DM_IMU_t *DM_IMU);

void DM_IMU_SetBaud(DM_IMU_t *DM_IMU, DM_IMU_Baudrate_e Baud);
void DM_IMU_SetCANID(DM_IMU_t *DM_IMU, uint8_t CAN_ID);
void DM_IMU_SetMSTID(DM_IMU_t *DM_IMU, uint8_t MST_ID);
void DM_IMU_Save_Parameters(DM_IMU_t *DM_IMU);
void DM_IMU_RestoreSet(DM_IMU_t *DM_IMU);

#endif // !_DM_IMU_L1_
