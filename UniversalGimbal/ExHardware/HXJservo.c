/**
 * @attention   采用UTF-8字符集编码
 * @brief       华鑫京总线舵机接口
 * @author      北工大PIP战队   李岢锦
 * @version     1.0
 * @date        2026-01-31
 * @details     华鑫京科技UART总线舵机的通用维护函数
 *              目前该库只实现多舵机的单圈角度控制 官方例程提供更多模式 我懒得移植了
 *              由于目前C板所有UART接口均有占用 Gemini大人拿GPIO手搓了一个虚拟UART串口 实测能用
 *              其原理是DWT计数　缺点是会导致的短暂的CPU占用拉满　所以不要把设定角度放在循环里一直读取
 *              目前用的这个GPIO引脚是PF1 在C板上是可配置IO接口的６号引脚（见用户手册）
 *              当然正常的UART控制也是可以用的，初始化的时候把对应的huart传进来就好了（用虚拟串口的话传NULL）
 * 
 */

#include "gpio.h"
#include "header.h"

#define SERVO_TX_BUF_SIZE 128
static uint8_t  g_servo_tx_buffer[SERVO_TX_BUF_SIZE + 1]; 
static RingBufferTypeDef_t g_servo_tx_ringbuf;
static uint8_t  g_is_buffer_initialized = 0;    // 防止重复初始化

void HXJservo_Init(HXJservo_t *servo, UART_HandleTypeDef *huart, uint8_t ID, float AngleInit)
{
    servo->servo_id = ID;
    servo->angle = AngleInit;
    servo->interval = 500;     //默认1s
    servo->velocity = 0;
    servo->t_acc = 0;
    servo->t_dec = 0;
    servo->power = 0;

    servo->Usart_DataTypeDef_t.huartX = huart;

    if (g_is_buffer_initialized == 0)
    {
        RingBuffer_Init(&g_servo_tx_ringbuf, SERVO_TX_BUF_SIZE, g_servo_tx_buffer);
        g_is_buffer_initialized = 1;
    }

    servo->Usart_DataTypeDef_t.sendBuf = &g_servo_tx_ringbuf;
}

void HXJservo_SetAngle(HXJservo_t *servo, float angle)
{
    const uint8_t size = 7;
    servo->RingBufferDef_t.size = size;
    uint8_t buffer[size + 1];
    RingBufferTypeDef_t ringbuf;
    RingBuffer_Init(&ringbuf, size, buffer);

    if (angle > 180.0f)
    {
        servo->angle = 180.0f;
    }else if (angle < -180.0f)
    {
        servo->angle = -180.0f;
    }
    else
    {
        servo->angle = angle;
    }

    RingBuffer_WriteByte(&ringbuf, servo->servo_id);
    RingBuffer_WriteShort(&ringbuf, (int16_t)(10*servo->angle));
    RingBuffer_WriteUShort(&ringbuf, servo->interval);
    RingBuffer_WriteUShort(&ringbuf, servo->power);

    servo->RingBufferDef_t.cmdID  = FSUS_CMD_ROTATE;
    servo->RingBufferDef_t.isSync = 0;
    servo->RingBufferDef_t.content = buffer + 1;

    SendPackage(servo);
}

// 创建队列
void RingBuffer_Init(RingBufferTypeDef_t *ringBuf, uint16_t capacity, uint8_t *buffer)
{
	ringBuf->buffer = buffer;
	ringBuf->head = 0;
	ringBuf->tail = 0;
	// 尺寸size需要比容量capacity大一
	ringBuf->size = capacity + 1;
	// 数值初始化置为0
	for (uint16_t i=0; i<ringBuf->size; i++)
    {
		ringBuf->buffer[i] = 0;
	}
}

void SendPackage(HXJservo_t *servo)
{
    static PackageTypeDef_t pkg;

    pkg.header = FSUS_PACK_REQUEST_HEADER;
    pkg.cmdId  = servo->RingBufferDef_t.cmdID;
    pkg.size   = servo->RingBufferDef_t.size;
    pkg.isSync = servo->RingBufferDef_t.isSync;

    memcpy(pkg.content, servo->RingBufferDef_t.content, servo->RingBufferDef_t.size);
    PackageHandleRingBuffer(&pkg, servo->Usart_DataTypeDef_t.sendBuf);

    uint8_t value;
    while (RingBuffer_GetByteUsed(servo->Usart_DataTypeDef_t.sendBuf))
    {
        value = RingBuffer_Pop(servo->Usart_DataTypeDef_t.sendBuf);
        //HAL_UART_Transmit(servo->Usart_DataTypeDef_t.huartX, &value, sizeof(value), 2);
        Soft_UART_SendByte(value);
    }
}

// 统一数据包处理
void PackageHandleRingBuffer(PackageTypeDef_t *pkg, RingBufferTypeDef_t *ringBuf) 
{
    uint8_t checksum;
    RingBuffer_WriteUShort(ringBuf, pkg->header);// 写入帧头
    RingBuffer_WriteByte(ringBuf, pkg->cmdId);// 写入指令ID
    
    if (pkg->isSync || pkg->size > 255) {
        RingBuffer_WriteByte(ringBuf, 0xFF);
        RingBuffer_WriteUShort(ringBuf, pkg->size);// 写入包的长度
    } else {
        RingBuffer_WriteByte(ringBuf, (uint8_t)pkg->size);// 写入包的长度
    }
    
    RingBuffer_WriteByteArray(ringBuf, pkg->content, pkg->size);// 写入内容主题
    checksum = RingBuffer_GetChecksum(ringBuf);// 计算校验和
    RingBuffer_WriteByte(ringBuf, checksum);// 写入校验和
}


/***    字符处理相关    ***/


// 写入单个字节
void RingBuffer_WriteByte(RingBufferTypeDef_t *ringBuf, uint8_t value)
{
    RingBuffer_Push(ringBuf, value);
}

// 写入有符号Short整数(两个字节)
void RingBuffer_WriteShort(RingBufferTypeDef_t *ringBuf, int16_t value)
{
    uint8_t *p = (uint8_t *)&value;
    RingBuffer_WriteByteArray(ringBuf, p, 2);
}

// 写入无符号Short整数(两个字节)
void RingBuffer_WriteUShort(RingBufferTypeDef_t *ringBuf, uint16_t value)
{
	uint8_t *p= (uint8_t *)&value;
	RingBuffer_WriteByteArray(ringBuf, p, 2);
}

// 写入字节数组
void RingBuffer_WriteByteArray(RingBufferTypeDef_t *ringBuf, uint8_t* src, uint16_t size)
{
	for(uint16_t idx=0; idx<size; idx++)
    {
		RingBuffer_Push(ringBuf, src[idx]);
	}
}

// 写入队尾元素
void RingBuffer_Push(RingBufferTypeDef_t *ringBuf, uint8_t value) 
{
    if (RingBuffer_IsFull(ringBuf)) 
    {
        return; // 直接返回避免覆盖
    }
    ringBuf->tail = (ringBuf->tail + 1) % ringBuf->size;
    ringBuf->buffer[ringBuf->tail] = value;
}

// 弹出队首元素
uint8_t RingBuffer_Pop(RingBufferTypeDef_t *ringBuf)
{
	uint8_t temp;
	if(RingBuffer_IsEmpty(ringBuf))
    {
		return 0;
	}
	else{
		ringBuf->head =(ringBuf->head + 1)%ringBuf->size;
		temp = ringBuf->buffer[ringBuf->head];
		ringBuf->buffer[ringBuf->head] = 0;
		return temp;
	}
}

// 判断环形队列是否为空
uint8_t RingBuffer_IsEmpty(RingBufferTypeDef_t *ringBuf)
{
    uint16_t  Capacity;
    uint16_t  ByteUsed;

    Capacity = ringBuf->size - 1;

    ByteUsed = RingBuffer_GetByteUsed(ringBuf);

    if (ByteUsed == 0)
    {
        return 1;
    }
    else
    {
        return 0;
    } 
}

uint8_t RingBuffer_IsFull(RingBufferTypeDef_t *ringBuf)
{
    uint16_t  ByteFree;
    uint16_t  Capacity;
    uint16_t  ByteUsed;

    Capacity = ringBuf->size - 1;
    ByteUsed = RingBuffer_GetByteUsed(ringBuf);
    ByteFree = Capacity - ByteUsed;

    if (ByteFree == 0)
    {
        return 1;
    }
    else
    {
        return 0;
    } 
}

uint16_t RingBuffer_GetByteUsed(RingBufferTypeDef_t *ringBuf) 
{
    if (ringBuf->head <= ringBuf->tail) 
    {
        return ringBuf->tail - ringBuf->head;
    } 
    else 
    {
        return ringBuf->size - (ringBuf->head - ringBuf->tail);
    }
}

// 计算校验和
uint8_t RingBuffer_GetChecksum(RingBufferTypeDef_t *ringBuf) 
{
    uint16_t nByte = RingBuffer_GetByteUsed(ringBuf);
    uint32_t bSum = 0;
    for (uint16_t i = 0; i < nByte; i++) {
        uint16_t rbIdx = (ringBuf->head + i + 1) % ringBuf->size;
        bSum = (bSum + ringBuf->buffer[rbIdx]) % 256;
    }
    return (uint8_t)bSum;
}

/***        虚拟UART串口相关         ***/

// void DWT_Init(void)
// {
//     if (!(CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk))
//     {
//         CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
//     }
//     DWT->CYCCNT = 0;
//     DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
// }

void Soft_UART_SendByte(uint8_t data)
{
    uint32_t bit_cycles = SystemCoreClock / 115200;

    uint32_t cycle_start;

    __disable_irq();

    SW_UART_PORT->BSRR = (uint32_t)SW_UART_PIN << 16;

    cycle_start = DWT->CYCCNT;

    while ((int32_t)(DWT->CYCCNT - cycle_start) < bit_cycles);

    for (int i = 0; i < 8; i++)
    {
        cycle_start += bit_cycles;
        
        if (data & 0x01)
        {
            SW_UART_PORT->BSRR = SW_UART_PIN;
        }
        else
        {
            SW_UART_PORT->BSRR = (uint32_t)SW_UART_PIN << 16;
        }
        data >>= 1;
        while ((int32_t)(DWT->CYCCNT - cycle_start) < bit_cycles);
        
    }
    
    cycle_start += bit_cycles;

    SW_UART_PORT->BSRR = SW_UART_PIN;
    while ((int32_t)(DWT->CYCCNT - cycle_start) < bit_cycles);

    __enable_irq();

    uint32_t delayTicks = 50 * (SystemCoreClock / 1000000);
    uint32_t startTick = DWT->CYCCNT;
    while ((DWT->CYCCNT - startTick) < delayTicks);
}
