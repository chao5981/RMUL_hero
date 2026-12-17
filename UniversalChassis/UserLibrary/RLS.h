#ifndef __RLS_H_
#define __RLS_H_

#include <stdint.h>
#include "Universal.h"

typedef struct
{
    uint32_t dim;
    float lambda;
    float delta;
    matrix_t trans;          /* 协方差矩阵 P (row-major) */
    matrix_t gain;          /* 当前增益向量 K */
    matrix_t params;        /* 参数向量 θ */
    matrix_t defaultParams; /* 初始参数备份 */
    float output;            /* 最近估计输出 y_hat = φ^T θ */
    uint32_t lastUpdate;
} RLS_t;

/* 初始化 RLS 实例 */
int RLS_init(RLS_t *rls, uint32_t dim, float delta, float lambda, const float *initParams);

/* 重置：P = I * delta, params = 0, gain 清零 */
void RLS_reset(RLS_t *rls);

/* 执行一次更新：返回参数向量 θ（长度 dim） */
float *RLS_update(RLS_t *rls, const float *sampleVector, float actualOutput);

/* 复制设置参数向量 */
void RLS_setParamVector(RLS_t *rls, const float *updatedParams);

/* 获取参数向量指针 */
float *RLS_getParamsVector(RLS_t *rls);

/* 获取最后的估计输出 */
float RLS_getOutput(RLS_t *rls);

/* 释放内部资源 */
void RLS_free(RLS_t *rls);

#endif
