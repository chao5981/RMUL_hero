#ifndef _POWER_TASK_H_
#define _POWER_TASK_H_

/**
 * @attention   采用UTF-8字符集编码
 */

#include "stdint.h"
#include "cmsis_os.h"

#define OMEGA 0
#define TORQUE 1

typedef struct
{
    SuperCap_t *Cap;

    float *param;
    float consparam;

    RLS_t RLS_PowerModel;

} PowerControl_t;

void PowerControlTask(void const *argument);

extern PowerControl_t PowerControl;

#endif
