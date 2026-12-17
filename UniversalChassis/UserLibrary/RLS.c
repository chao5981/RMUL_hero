/**
 * @attention   采用UTF-8字符集编码
 * @brief       RLS算法
 * @authors     北工大PIP战队 刘诗厚
 * @version     v1.0
 * @date        2025-11-19
 * @details     使用递归二乘法做自适应控制，初步打算部署到底盘的功率控制当中看看效果
 */

#include "Header.h"

int RLS_init(RLS_t *rls, uint32_t dim, float delta, float lambda, const float *initParams)
{
    if (!rls || dim == 0)
        return -1;
    /* 校验参数：lambda 必须在 (0,1]，delta 必须大于 0 */
    if (!(lambda > 0.0f && lambda <= 1.0f) || !(delta > 0.0f))
        return -2;

    rls->dim = dim;
    rls->lambda = lambda;
    rls->delta = delta;
    rls->lastUpdate = 0;

    MAT_INIT(rls->trans, dim, dim);
    MAT_INIT(rls->gain, dim, 1);
    MAT_INIT(rls->params, dim, 1);
    MAT_INIT(rls->defaultParams, dim, 1);

    if (initParams != NULL)
    {
        memcpy(rls->params.pData, initParams, sizeof(float) * dim);
        memcpy(rls->defaultParams.pData, initParams, sizeof(float) * dim);
    }

    RLS_reset(rls);
    return 0;
}

/* 重置：P = I * delta，params = 0，gain 清零 */
void RLS_reset(RLS_t *rls)
{
    if (rls == NULL)
        return;

    uint32_t d = rls->dim;
    /* P = I * delta */
    for (uint32_t i = 0; i < d; ++i)
    {
        for (uint32_t j = 0; j < d; ++j)
        {
            rls->trans.pData[i * d + j] = (i == j) ? rls->delta : 0.0f;
        }
    }

    for (uint32_t i = 0; i < d; ++i)
    {
        rls->gain.pData[i] = 0.0f;
    }

    rls->output = 0.0f;
    rls->lastUpdate = HAL_GetTick();
}

/* 向量点乘 */
static float vec_dot(const float *a, const float *b, uint32_t d)
{
    float s = 0.0f;
    for (uint32_t i = 0; i < d; ++i)
        s += a[i] * b[i];
    return s;
}

/* 执行一次 RLS 更新，按照上文数学公式实现。注意数值稳定性：当分母接近 0 时用小值替代。 */
float *RLS_update(RLS_t *rls, const float *sampleVector, float actualOutput)
{
    if (rls == NULL || sampleVector == NULL)
        return NULL;

    uint32_t d = rls->dim;
    const float eps = 1e-9f;

    /* tmp = P * para */
    matrix_t para, tmp;
    MAT_INIT(para, d, 1);
    MAT_INIT(tmp, d, 1);
    memcpy(para.pData, sampleVector, sizeof(float) * d);
    MAT_MPY(rls->trans, para, &tmp);

    /* denom = lambda + para^T * tmp */
    float denom = rls->lambda + vec_dot(sampleVector, tmp.pData, d);
    if (denom <= eps)
        denom = eps;

    /* gain = tmp / denom */
    for (uint32_t i = 0; i < d; ++i)
        rls->gain.pData[i] = tmp.pData[i] / denom;

    /* y_hat = para^T * params */
    float y_hat = vec_dot(sampleVector, rls->params.pData, d);
    float err = actualOutput - y_hat;

    /* params = params + gain * err */
    for (uint32_t i = 0; i < d; ++i)
        rls->params.pData[i] += rls->gain.pData[i] * err;

    matrix_t para_T;
    MAT_INIT(para_T, 1, d);
    MAT_TRS(para, &para_T);
    /* P = (P - gain * para^T * P) / lambda */
    matrix_t tmp2, tmp3;
    MAT_INIT(tmp2, 1, d);
    MAT_INIT(tmp3, d, d);

    MAT_MPY(para_T, rls->trans, &tmp2); /* tmp2 = para^T * P */
    MAT_MPY(rls->gain, tmp2, &tmp3);    /* tmp3 = gain * para^T * P */

    for (uint32_t i = 0; i < d * d; ++i)
        rls->trans.pData[i] = (rls->trans.pData[i] - tmp3.pData[i]) / rls->lambda;

    /* cleanup */
    MAT_DEINIT(para);
    MAT_DEINIT(tmp);
    MAT_DEINIT(para_T);
    MAT_DEINIT(tmp2);
    MAT_DEINIT(tmp3);

    rls->output = y_hat;
    rls->lastUpdate = HAL_GetTick();
    return rls->params.pData;
}

/* 复制设置参数向量 */
void RLS_setParamVector(RLS_t *rls, const float *updatedParams)
{
    if (rls == NULL || updatedParams == NULL)
        return;
    memcpy(rls->params.pData, updatedParams, sizeof(float) * rls->dim);
    memcpy(rls->defaultParams.pData, updatedParams, sizeof(float) * rls->dim);
}

float *RLS_getParamsVector(RLS_t *rls)
{
    if (rls == NULL)
        return NULL;
    return rls->params.pData;
}

float RLS_getOutput(RLS_t *rls)
{
    if (rls == NULL)
        return 0.0f;
    return rls->output;
}

/* 释放内部分配的内存 */
void RLS_free(RLS_t *rls)
{
    if (rls == NULL)
        return;
    MAT_DEINIT(rls->trans);
    MAT_DEINIT(rls->gain);
    MAT_DEINIT(rls->params);
    MAT_DEINIT(rls->defaultParams);
}
