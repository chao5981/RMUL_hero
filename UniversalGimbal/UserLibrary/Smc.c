/**
 * @attention   采用UTF-8字符集编码
 * @brief       自适应滑模控制算法实现
 * @authors     北工大PIP战队
 * @version     v1.0
 * @date        2025-10-28
 */


#include "header.h"



float Jm, u_eq_acc, u_rob_acc, b_es, B, G;


/* 辅助函数原型（文件内） */
static float clampf_fast(float v, float lo, float hi);
static uint8_t is_valid_float(float value);
static void rls_update(SMC_Controller_t *smc,
                       const float phi_vec[SMC_RLS_MAX_PARAMS], float y);
static void symmetrize_and_limit_P(
    float P[SMC_RLS_MAX_PARAMS][SMC_RLS_MAX_PARAMS], uint8_t parameter_count);

void SMC_Init(SMC_Controller_t *smc, uint8_t axis, const SMC_Params_t *params)
{
    smc->axis = axis;
    smc->params = *params;

    /* 初始化状态 */
    smc->state.position = 0;
    smc->state.velocity = 0;
    smc->state.target_pos = 0;
    smc->state.target_vel = 0;
    smc->state.mass_estimate = (params->mass_max + params->mass_min) / 2;
    smc->state.control_output = 0;
    smc->state.sliding_surface = 0;
    smc->state.prev_velocity = 0;
    smc->state.prev_target_vel = 0;
    smc->state.measured_torque = 0;
    smc->state.torque_valid = 0;
    smc->state.measured_accel = 0.0f;
    smc->state.accel_valid = 0;
    smc->inertia_identification_enabled = 1;
    smc->gravity_identification_enabled = 1;
    smc->rls.parameter_count = 3U;

    /* 初始化 RLS：初始 theta 取中间值（theta_min/theta_max）或小值 */
    float theta0[SMC_RLS_MAX_PARAMS];
    for (int i = 0; i < SMC_RLS_MAX_PARAMS; ++i)
    {
        /* 若用户未设边界（theta_min >= theta_max），则使用 0/小正数初值 */
        if (smc->params.theta_min[i] < smc->params.theta_max[i])
            theta0[i] = 0.5f * (smc->params.theta_min[i] + smc->params.theta_max[i]);
        else
            theta0[i] = 0.0f;
    }
    SMC_ResetRLS(smc, theta0);
}

void SMC_UpdateState(SMC_Controller_t *smc, float pos, float vel)
{
    smc->state.position = pos;
    smc->state.velocity = vel;
}

float SMC_ComputeOutput(SMC_Controller_t *smc, float target_pos, float target_vel)
{
    /* 更新目标值 */
    smc->state.target_pos = target_pos;
    smc->state.target_vel = target_vel;

    /* 计算跟踪误差及其导数 */
    float pos_error = smc->state.target_pos - smc->state.position;
    float vel_error = smc->state.target_vel - smc->state.velocity;

    /* 计算滑模面 s = e_dot + lambda * e */
    smc->state.sliding_surface = vel_error + smc->params.lambda * pos_error;

    /* 等效项计算（角加速度级 u_eq_acc）
     * 若 target_vel 很小（位置控制场景），用近似 u_eq_acc = -lambda * vel
     * 否则用差分估计目标加速度： accel_des = (target_vel - prev_target_vel)/dt
     * u_eq_acc = accel_des + lambda*(target_vel - vel)
     */

    /* 位置控制：目标速度近似为 0 */
    u_eq_acc = -smc->params.lambda * smc->state.velocity;

    smc->state.prev_target_vel = smc->state.target_vel;

    /* 鲁棒项（角加速度量） */
    u_rob_acc = smc->params.eta * SAT(smc->state.sliding_surface, smc->params.phi);

    /* 估算角加速度（用于 RLS）——优先使用外部传入的测量角加速度，否则用速度差分估计 */
    float accel_meas;
    if (smc->state.accel_valid)
    {
        accel_meas = smc->state.measured_accel;
        /* 如果是一次性标志，上层可选择不清除以保持持续有效；这里清除以避免重复使用过时数据 */
        smc->state.accel_valid = 0;
    }
    else
    {
        accel_meas = (smc->state.velocity - smc->state.prev_velocity) / smc->params.dt;
    }
    smc->state.prev_velocity = smc->state.velocity;

    /* 如果上层喂入测得力矩，则用 RLS 更新参数 */
    if (smc->state.torque_valid)
    {
        float phi_vec[SMC_RLS_MAX_PARAMS] = {
            smc->inertia_identification_enabled ? accel_meas : 0.0f,
            0.0f, 0.0f};
        if (smc->axis == AXIS_PITCH && smc->gravity_identification_enabled)
        {
            phi_vec[1] = sinf(smc->state.position);
            phi_vec[2] = cosf(smc->state.position);
        }
        else if (smc->axis == AXIS_YAW && smc->inertia_identification_enabled)
        {
            phi_vec[1] = smc->state.velocity;
            phi_vec[2] =
                tanhf(smc->state.velocity / YAW_COULOMB_SMOOTH_SPEED);
        }
        float regressor_norm = 0.0f;
        for (uint8_t i = 0; i < smc->rls.parameter_count; ++i)
            regressor_norm += phi_vec[i] * phi_vec[i];
        if (smc->axis == AXIS_YAW &&
            fabsf(smc->state.velocity) < YAW_IDENTIFY_MIN_SPEED)
            regressor_norm = 0.0f;
        if (regressor_norm >= RLS_EXCITATION_MIN)
            rls_update(smc, phi_vec, smc->state.measured_torque);
        /* 清除标志，等待下次测量 */
        smc->state.torque_valid = 0;
    }

    /* 读取参数估计（若尚未估计则 theta 为 0 或初始值） */
    Jm = smc->state.mass_estimate;
    if (!(Jm > 0))
        Jm = smc->params.mass_min;
    /* 重力力矩包含安装零位偏差：G = Gs*sin(pos) + Gc*cos(pos)。 */
    G = 0.0f;
    if (smc->axis == AXIS_PITCH)
        G = smc->rls.theta[1] * sinf(smc->state.position) +
            smc->rls.theta[2] * cosf(smc->state.position);

    float tau = Jm * (u_eq_acc + u_rob_acc) + G;
    smc->state.control_output = tau;
    return smc->state.control_output;
}

void SMC_UpdateParams(SMC_Controller_t *smc, const SMC_Params_t *params)
{
    smc->params = *params;
}

float SMC_GetMassEstimate(const SMC_Controller_t *smc)
{
    return smc->state.mass_estimate;
}

/* ----------------- RLS / 辅助函数实现 ----------------- */
void SMC_SetMeasuredTorque(SMC_Controller_t *smc, float torque)
{
    smc->state.measured_torque = torque;
    smc->state.torque_valid = 1;
}

void SMC_SetMeasuredAccel(SMC_Controller_t *smc, float ang_accel)
{
    smc->state.measured_accel = ang_accel;
    smc->state.accel_valid = 1;
}

void SMC_Identify(SMC_Controller_t *smc, float position, float velocity,
                  float accel, float torque)
{
    if (smc == NULL || !is_valid_float(position) || !is_valid_float(velocity) ||
        !is_valid_float(accel) || !is_valid_float(torque))
        return;

    if (smc->axis == AXIS_YAW &&
        fabsf(velocity) < YAW_IDENTIFY_MIN_SPEED)
        return;

    /* 线性参数模型 y=phi^T*theta：
     * Pitch: tau=J*alpha+Gs*sin(theta)+Gc*cos(theta)
     * Yaw:   tau=J*alpha+B*omega+Fc*tanh(omega/omega_s)
     * tanh 将库仑摩擦的 sign(omega) 在零速附近平滑化，避免不连续回归量。 */
    float phi_vec[SMC_RLS_MAX_PARAMS] = {accel, 0.0f, 0.0f};
    if (!smc->inertia_identification_enabled)
        phi_vec[0] = 0.0f;
    if (smc->axis == AXIS_PITCH && smc->gravity_identification_enabled)
    {
        phi_vec[1] = sinf(position);
        phi_vec[2] = cosf(position);
    }
    else if (smc->axis == AXIS_YAW && smc->inertia_identification_enabled)
    {
        phi_vec[1] = velocity;
        phi_vec[2] = tanhf(velocity / YAW_COULOMB_SMOOTH_SPEED);
    }

    /* 回归向量能量不足时不更新，避免无激励样本放大参数漂移。 */
    float regressor_norm = 0.0f;
    for (uint8_t i = 0; i < smc->rls.parameter_count; ++i)
        regressor_norm += phi_vec[i] * phi_vec[i];
    if (regressor_norm < RLS_EXCITATION_MIN)
        return;

    smc->state.position = position;
    smc->state.velocity = velocity;
    smc->state.measured_accel = accel;
    smc->state.measured_torque = torque;
    rls_update(smc, phi_vec, torque);
}

void SMC_SetInertiaIdentificationEnabled(SMC_Controller_t *smc, uint8_t enabled)
{
    if (smc != NULL)
        smc->inertia_identification_enabled = enabled ? 1U : 0U;
}

void SMC_SetGravityIdentificationEnabled(SMC_Controller_t *smc, uint8_t enabled)
{
    if (smc != NULL)
        smc->gravity_identification_enabled = enabled ? 1U : 0U;
}

void SMC_GetEstimatedParams(
    const SMC_Controller_t *smc, float out_theta[SMC_RLS_MAX_PARAMS])
{
    if (smc == NULL || out_theta == NULL)
        return;

    for (int i = 0; i < SMC_RLS_MAX_PARAMS; ++i)
        out_theta[i] = smc->rls.theta[i];
}

void SMC_ResetRLS(
    SMC_Controller_t *smc, const float theta0[SMC_RLS_MAX_PARAMS])
{
    /* 初始化 theta 和 P */
    for (int i = 0; i < SMC_RLS_MAX_PARAMS; ++i)
    {
        smc->rls.theta[i] = theta0 ? theta0[i] : 0.0f;
        for (int j = 0; j < SMC_RLS_MAX_PARAMS; ++j)
            smc->rls.P[i][j] = 0.0f;
        if (i < smc->rls.parameter_count)
            smc->rls.P[i][i] =
                smc->params.rls_P0 > 0 ? smc->params.rls_P0 : 1e3f;
    }
    /* 仅有效参数维度设置初始协方差，未使用的维度保持为零。 */
    smc->rls.initialized = 1;
    if (theta0 != NULL && theta0[0] > 0.0f)
    {
        smc->state.mass_estimate =
            clampf_fast(theta0[0], smc->params.mass_min,
                        smc->params.mass_max);
    }
}

/* ---------- 辅助实现：简单工具与 RLS 更新 ---------- */
static float clampf_fast(float v, float lo, float hi)
{
    if (v < lo)
        return lo;
    if (v > hi)
        return hi;
    return v;
}

static uint8_t is_valid_float(float value)
{
    return (uint8_t)((value == value) && (value < 3.4028235e38f) &&
                     (value > -3.4028235e38f));
}

/**
 * @brief 消除浮点运算导致的协方差非对称，并限制其数值范围。
 * @note 对角线保留最小幅值，防止后续增益计算完全失去可更新性。
 */
static void symmetrize_and_limit_P(
    float P[SMC_RLS_MAX_PARAMS][SMC_RLS_MAX_PARAMS],
    uint8_t parameter_count)
{
    for (uint8_t i = 0; i < parameter_count; ++i)
    {
        for (uint8_t j = i + 1; j < parameter_count; ++j)
        {
            float s = 0.5f * (P[i][j] + P[j][i]);
            P[i][j] = P[j][i] = s;
        }
    }
    for (uint8_t i = 0; i < parameter_count; ++i)
    {
        for (uint8_t j = 0; j < parameter_count; ++j)
        {
            if (P[i][j] > RLS_P_MAX)
                P[i][j] = RLS_P_MAX;
            if (P[i][j] < -RLS_P_MAX)
                P[i][j] = -RLS_P_MAX;
            if (i == j && fabsf(P[i][j]) < RLS_P_MIN)
                P[i][j] = (P[i][j] >= 0) ? RLS_P_MIN : -RLS_P_MIN;
        }
    }
}

/**
 * @brief 使用遗忘因子递归最小二乘法更新一次参数与协方差。
 * @param phi_vec 当前样本的回归向量 phi。
 * @param y 当前样本的实测力矩 tau。
 *
 * 核心递推：
 *   K = P*phi / (lambda_f + phi^T*P*phi)
 *   theta = theta + K*(y - phi^T*theta)
 *   P = (P - K*phi^T*P) / lambda_f
 */
static void rls_update(
    SMC_Controller_t *smc,
    const float phi_vec[SMC_RLS_MAX_PARAMS], float y)
{
    uint8_t parameter_count = smc->rls.parameter_count;
    float forgetting = smc->params.rls_forgetting;
    if (!is_valid_float(forgetting))
        forgetting = RLS_FORGETTING_MIN;
    forgetting = clampf_fast(forgetting, RLS_FORGETTING_MIN, RLS_FORGETTING_MAX);

    /* 先缓存 P*phi，供归一化分母和增益 K 共同使用。 */
    float Pphi[SMC_RLS_MAX_PARAMS] = {0};
    for (uint8_t i = 0; i < parameter_count; ++i)
        for (uint8_t j = 0; j < parameter_count; ++j)
            Pphi[i] += smc->rls.P[i][j] * phi_vec[j];

    /* 归一化分母过小或非有限时拒绝本次更新，避免数值发散。 */
    float phiPphi = 0;
    for (uint8_t i = 0; i < parameter_count; ++i)
        phiPphi += phi_vec[i] * Pphi[i];
    float denom = forgetting + phiPphi;
    if (!is_valid_float(denom) || denom < RLS_DENOM_EPS)
        return;

    /* RLS 增益：当前不确定度越高、激励越强，样本权重越大。 */
    float K[SMC_RLS_MAX_PARAMS] = {0};
    for (uint8_t i = 0; i < parameter_count; ++i)
        K[i] = Pphi[i] / denom;

    /* 力矩预测残差 e = y - phi^T*theta。 */
    float phi_theta = 0;
    for (uint8_t i = 0; i < parameter_count; ++i)
        phi_theta += phi_vec[i] * smc->rls.theta[i];
    float e = y - phi_theta;

    /* 用预测残差修正参数估计。 */
    for (uint8_t i = 0; i < parameter_count; ++i)
        smc->rls.theta[i] += K[i] * e;

    /* 更新协方差；lambda_f<1 时逐步降低旧样本的权重。 */
    float newP[SMC_RLS_MAX_PARAMS][SMC_RLS_MAX_PARAMS] = {{0}};
    for (uint8_t i = 0; i < parameter_count; ++i)
    {
        for (uint8_t j = 0; j < parameter_count; ++j)
        {
            /* phi^T*P 的第 j 个分量。 */
            float phT_P_j = 0.0f;
            for (uint8_t k = 0; k < parameter_count; ++k)
                phT_P_j += phi_vec[k] * smc->rls.P[k][j];
            newP[i][j] = smc->rls.P[i][j] - K[i] * phT_P_j;
        }
    }
    for (uint8_t i = 0; i < parameter_count; ++i)
        for (uint8_t j = 0; j < parameter_count; ++j)
            smc->rls.P[i][j] = newP[i][j] / forgetting;

    /* 抑制长期递推中的舍入误差和协方差异常增长。 */
    symmetrize_and_limit_P(smc->rls.P, parameter_count);


    /* 参数投影到预设物理范围，避免瞬态异常样本产生不可用结果。 */
    for (uint8_t i = 0; i < parameter_count; ++i)
    {
        if (smc->params.theta_min[i] < smc->params.theta_max[i])
        {
            smc->rls.theta[i] = clampf_fast(smc->rls.theta[i], smc->params.theta_min[i], smc->params.theta_max[i]);
        }
    }

    /* theta[0] 始终代表 J，同步到控制器使用的惯量估计字段。 */
    float J_est = smc->rls.theta[0];
    J_est = clampf_fast(J_est, smc->params.mass_min, smc->params.mass_max);
    smc->state.mass_estimate = J_est;
}
