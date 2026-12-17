#ifndef _HXJ_SERVO_H_
#define _HXJ_SERVO_H_

/**
 * @attention   采用UTF-8字符集编码
 * 
 */

#include "stm32f4xx_hal.h"
#include "stdint.h"
#include "string.h"
#include "math.h"
 
#define FSUS_CMD_ROTATE 8
#define FSUS_PACK_REQUEST_HEADER 0x4c12
#define FSUS_PACK_RESPONSE_MAX_SIZE 350 //返回的响应数据包最长的长度

#define SW_UART_PORT    GPIOF
#define SW_UART_PIN     GPIO_PIN_1

typedef struct
{  
    uint8_t *buffer;    // 缓冲区
    uint16_t head;      // 队首指针
    uint16_t tail;      // 队尾指针
    uint16_t size;      // 环形队列的尺寸
} RingBufferTypeDef_t;

typedef struct 
{
    uint8_t  servo_id;  //id
    float    angle;     //目标角度 最小单位0.1 范围-180°～180°
    uint16_t interval;  //时间间隔 单位ms
    float    velocity;  //目标转速
    uint16_t t_acc;     //加速时间
    uint16_t t_dec;     //减速时间
    uint16_t power;     //执行功率 单位mw 默认0

    struct
    {
        UART_HandleTypeDef *huartX;
        RingBufferTypeDef_t  *sendBuf;
        //RingBufferTypeDef_t *recvBuf;
    } Usart_DataTypeDef_t;

    struct 
    {
        uint8_t  cmdID;
        uint16_t size;
        uint8_t  *content;
        uint8_t  isSync;
    } RingBufferDef_t;
} HXJservo_t;

typedef struct 
{
    uint16_t    header;
    uint8_t     cmdId;
    uint16_t    size;  // 统一使用16位长度
    uint8_t     content[FSUS_PACK_RESPONSE_MAX_SIZE];
    uint8_t     checksum;
    uint8_t     status;
    uint8_t     isSync;  //同步标志
} PackageTypeDef_t;

void HXJservo_Init(HXJservo_t *servo, UART_HandleTypeDef *huart, uint8_t ID, float AngleInit);
void HXJservo_SetAngle(HXJservo_t *servo, float angle);

void RingBuffer_Init(RingBufferTypeDef_t* ringBuf, uint16_t capacity, uint8_t *buffer);
void SendPackage(HXJservo_t *servo);
void PackageHandleRingBuffer(PackageTypeDef_t *pkg, RingBufferTypeDef_t *ringBuf);
void RingBuffer_WriteByte(RingBufferTypeDef_t *ringBuf, uint8_t value);
void RingBuffer_WriteShort(RingBufferTypeDef_t *ringBuf, int16_t value);
void RingBuffer_WriteUShort(RingBufferTypeDef_t *ringBuf, uint16_t value);
void RingBuffer_WriteByteArray(RingBufferTypeDef_t *ringBuf, uint8_t* src, uint16_t size);
void RingBuffer_Push(RingBufferTypeDef_t *ringBuf, uint8_t value);
uint8_t RingBuffer_Pop(RingBufferTypeDef_t *ringBuf);
uint8_t RingBuffer_IsEmpty(RingBufferTypeDef_t *ringBuf);
uint8_t RingBuffer_IsFull(RingBufferTypeDef_t *ringBuf);
uint16_t RingBuffer_GetByteUsed(RingBufferTypeDef_t *ringBuf);
uint8_t RingBuffer_GetChecksum(RingBufferTypeDef_t *ringBuf);

//void DWT_Init(void);
void Soft_UART_SendByte(uint8_t data);
#endif 
