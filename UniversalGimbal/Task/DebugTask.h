#ifndef _DEBUG_TASK_H_
#define _DEBUG_TASK_H_

/**
 * @attention   采用UTF-8字符集编码
 */

#include "stdint.h"
#include "cmsis_os.h"

#define DEBUG_MODE_NORMAL 0
#define DEBUG_MODE_FFT 1
#define DEBUG_MODE DEBUG_MODE_NORMAL

typedef struct
{
    uint32_t Head;
    float Value[6];
    // int16_t SendValue[4];
    uint32_t Tail;
} DebugData_t;

void DebugTask(void const *argument);

extern volatile DebugData_t DebugData;

#endif
