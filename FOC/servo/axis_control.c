/**
 * @file axis_control.c
 * @brief 电流、速度和位置控制。
 */
#include "axis_control.h"
#include <math.h>
#include <string.h>

#ifdef AXIS_BOARD_TIMING
#include "stm32g4xx.h"
extern volatile uint32_t axis_loop_peak[3];
#define START_LOOP() uint32_t started = DWT->CYCCNT
#define END_LOOP(i)                                                                                    \
    do                                                                                                 \
    {                                                                                                  \
        uint32_t dt = DWT->CYCCNT - started;                                                           \
        if (dt > axis_loop_peak[i])                                                                    \
            axis_loop_peak[i] = dt;                                                                    \
    } while (0)
#else
#define START_LOOP() ((void)0)
#define END_LOOP(i) ((void)0)
#endif

#define TAU 6.28318530718f
#define RAD_PER_RPM (TAU / 60.0f)
#define DEG_PER_RAD (360.0f / TAU)

/**
 * @brief 对标量作对称限幅。
 * @param[in] x 待限值
 * @param[in] limit 非负幅值上限
 * @return 返回区间 [-limit, limit] 内的值。
 */
static inline float bound(float x, float limit)
{
    return x > limit ? limit : (x < -limit ? -limit : x);
}

/**
 * @brief 计算含前馈的离散 PID，暂不裁剪总输出。
 * @param[in,out] state 调节器历史
 * @param[in] coeff 离散系数
 * @param[in] ref 目标值
 * @param[in] measurement 反馈值
 * @param[in] feedforward 前馈量
 * @return 更新积分与微分历史，返回限幅前的输出。
 * @note 梯形积分，微分仅作用于测量值以避免目标阶跃冲击。先叠加前馈，再由实际的标量或电压圆饱和量回退本拍积分。
 */
static float pid(AxisPid *state, const AxisPidCoeffs *coeff, float ref, float measurement,
                 float feedforward)
{
    const float error = ref - measurement;
    if (!state->initialized)
    {
        state->previous_measurement = measurement;
        state->previous_error = error;
        state->initialized = 1;
    }
    if (coeff->d_scale != 0)
    {
        state->derivative = coeff->d_keep * state->derivative -
                            coeff->d_scale * (measurement - state->previous_measurement);
    }
    state->integral =
        bound(state->integral + coeff->half_ki_dt * (error + state->previous_error), coeff->i_limit);
    state->previous_measurement = measurement;
    state->previous_error = error;
    return coeff->kp * error + state->integral + state->derivative + feedforward;
}

/**
 * @brief 按实际饱和量撤回同向积分增量。
 * @param[in,out] state 调节器状态
 * @param[in] old 上拍积分
 * @param[in] excess 限幅前后之差
 * @note 只修正本拍继续加深饱和的积分。
 */
static void unwind(AxisPid *state, float old, float excess)
{
    const float change = state->integral - old;
    if (change * excess > 0)
    {
        state->integral -= bound(excess, fabsf(change));
    }
}

/**
 * @brief 对单轴 PID 输出限幅并修正积分。
 * @param[in,out] state 调节器历史
 * @param[in] coeff 离散系数
 * @param[in] ref 目标值
 * @param[in] measurement 反馈值
 * @param[in] feedforward 前馈量
 * @param[in] limit 输出幅值上限
 * @return 返回限幅结果并更新调节器历史。
 */
static float scalar_pid(AxisPid *state, const AxisPidCoeffs *coeff, float ref, float measurement,
                        float feedforward, float limit)
{
    const float old = state->integral;
    const float u = pid(state, coeff, ref, measurement, feedforward);
    const float out = bound(u, limit);
    unwind(state, old, u - out);
    return out;
}

/**
 * @brief 将旋转坐标系电压变换为居中的三相参考电压。
 * @param[in] sn 电角度正弦
 * @param[in] cs 电角度余弦
 * @param[in] vd d 轴电压（V）
 * @param[in] vq q 轴电压（V）
 * @return 返回注入公共偏移后的三相电压（V）。
 * @note 逆 Park、逆 Clarke 得到三相参考，减去最大值和最小值的中点以居中占空比。
 */
static AxisVoltage svm(float sn, float cs, float vd, float vq)
{
    const float a = vd * cs - vq * sn;
    const float beta = 0.866025404f * (vd * sn + vq * cs);
    const float b = beta - 0.5f * a;
    const float c = -beta - 0.5f * a;
    const float high = a > b ? a : b, low = a < b ? a : b;
    const float mid = 0.5f * ((high > c ? high : c) + (low < c ? low : c));
    return (AxisVoltage){a - mid, b - mid, c - mid};
}

/**
 * @brief 按给定电角度生成三相调制电压。
 * @param[in] radians 电角度（rad）
 * @param[in] vd d 轴电压（V）
 * @param[in] vq q 轴电压（V）
 * @return 返回三相电压参考值（V）。
 */
AxisVoltage axis_modulate(float radians, float vd, float vq)
{
    return svm(sinf(radians), cosf(radians), vd, vq);
}

/**
 * @brief 对单圈电角度做象限归约和多项式近似。
 * @param[in] radians 电角度（rad）
 * @param[out] sn 正弦
 * @param[out] cs 余弦
 * @note 通过 sn、cs 分别返回正弦和余弦。
 * @note 把单圈电角度归约到最近的象限，令多项式自变量落在 ±π/4 内，避免中断中两次调用三角函数库。
 */
static void phase_sincos(float radians, float *sn, float *cs)
{
    const int quadrant = (int)(radians * (4 / TAU) + 0.5f);
    const float x = radians - quadrant * (TAU / 4);
    const float z = x * x;
    const float a =
        x + x * z * (-1.0f / 6 + z * (1.0f / 120 + z * (-1.0f / 5040 + z * (1.0f / 362880))));
    const float b = 1 + z * (-0.5f + z * (1.0f / 24 + z * (-1.0f / 720 + z * (1.0f / 40320))));
    switch (quadrant & 3)
    {
        case 0:
            *sn = a;
            *cs = b;
            break;
        case 1:
            *sn = b;
            *cs = -a;
            break;
        case 2:
            *sn = -a;
            *cs = -b;
            break;
        default:
            *sn = -b;
            *cs = a;
            break;
    }
}

/**
 * @brief 清除控制器历史和外环分频进度。
 * @param[in,out] state 当前伺服状态
 * @note 清除激活标志，下一次外环更新按首拍处理。
 */
static void reset_loops(AxisState *state)
{
    memset(&state->loops, 0, sizeof(state->loops));
    state->loops.first_speed = state->loops.first_position = 1;
    state->speed_ticks = state->position_ticks = 0;
    state->active = 0;
}

/**
 * @brief 在配置生效后重建闭环与电流滤波状态。
 * @param[in,out] state 当前伺服状态
 * @note 复位环路，按编码器当前位置初始化位置反馈。
 */
void axis_reconfigure(AxisState *state)
{
    /* 保留标定原点、多圈位置和已锁存的故障。 */
    reset_loops(state);
    memset(state->current_lp, 0, sizeof(state->current_lp));
    memset(state->current_notch, 0, sizeof(state->current_notch));
    state->ia = state->ib = state->ic = 0;
    state->rpm = 0;
    state->position_deg = state->encoder.motor_position_rad * DEG_PER_RAD;
}

/**
 * @brief 将位置误差和轨迹前馈转换为速度目标。
 * @param[in,out] state 伺服状态
 * @param[in] config 配置
 * @param[in] degrees 电机轴目标角度（°）
 * @note 更新限幅后的 target_rpm（转/分）。
 */
static void position_loop(AxisState *state, const AxisConfig *config, float degrees)
{
    AxisLoops *loops = &state->loops;
    /* 进入位置环时没有可用的轨迹差分，首拍禁用速度前馈，避免把初始位置差当作速度。 */
    float ff = loops->first_position ? 0
                                     : (degrees - loops->prior_degrees) *
                                           (config->p.position_hz / 6.0f) * config->p.position_ff;
    loops->prior_degrees = degrees;
    loops->first_position = 0;
    loops->target_rpm = scalar_pid(&loops->position, &config->position, degrees, state->position_deg,
                                   bound(ff, config->p.position_rpm), config->p.position_rpm);
}

/**
 * @brief 合并速度调节、惯量前馈和负载扰动补偿。
 * @param[in,out] state 伺服状态
 * @param[in] config 运行配置
 * @param[in] ref 转速目标（rpm）
 * @param[in] limit 电流限幅（A）
 * @param[in] bias 偏置电流（A）
 * @note 更新去除主站偏置后的保持值 target_iq（A）。
 */
static void speed_loop(AxisState *state, const AxisConfig *config, float ref, float limit, float bias)
{
    AxisLoops *loops = &state->loops;
    const AxisParams *params = &config->p;
    const float omega = state->rpm * RAD_PER_RPM;
    if (params->speed_ff)
    {
        float accel =
            loops->first_speed ? 0 : (ref - loops->prior_rpm) * (RAD_PER_RPM * params->speed_hz);
        /* 目标转速差分估算加速度，惯量项与黏性摩擦项相加得到所需转矩，再用 Kt 换算电流。 */
        float torque = params->inertia * accel + params->friction * ref * RAD_PER_RPM;
        loops->ff_a = bound(params->speed_ff * torque * config->inv_kt, params->ff_limit_a);
    }
    /* 用上个速度周期的实测平均 Iq 估算负载，避免使用本拍尚未施加的指令。 */
    if (params->dob_on && !loops->first_speed && loops->iq_samples)
    {
        float residual = params->kt * (loops->iq_sum / loops->iq_samples) - params->friction * omega -
                         params->inertia * (omega - loops->prior_omega) * params->speed_hz;
        loops->load_nm += config->dob_alpha * (residual - loops->load_nm);
        loops->load_nm = bound(loops->load_nm, params->kt * config->iq_limit);
        loops->dob_a = bound(params->dob_gain * loops->load_nm * config->inv_kt, params->dob_limit_a);
    }
    loops->first_speed = 0;
    loops->prior_omega = omega;
    loops->prior_rpm = ref;
    /* 速度 PID、DOB、模型前馈和主站偏置共用同一个可用电流预算。
     * 积分器在本周期的实际限值上抗饱和，偏置只在电流环最后叠加一次。 */
    loops->speed.integral = bound(loops->speed.integral, limit);
    loops->target_iq = scalar_pid(&loops->speed, &config->speed, ref, state->rpm,
                                  loops->ff_a + loops->dob_a + bias, limit) -
                       bias;
}

/**
 * @brief 按电流环拍数分频推进位置环与速度环。
 * @param[in,out] state 状态
 * @param[in] config 配置
 * @param[in] cmd 指令
 * @param[in] limit 可用 q 轴电流（A）
 * @note 更新到期外环的反馈与目标，未到期时保持上次输出。
 */
static void outer_loops(AxisState *state, const AxisConfig *config, AxisCommand cmd, float limit)
{
    AxisLoops *loops = &state->loops;
    const AxisParams *params = &config->p;
    /* 分频重合时按位置、速度、电流顺序执行，避免额外一拍的指令延迟。 */
    if (++state->position_ticks >= config->position_div)
    {
        state->position_ticks = 0;
        state->position_deg += config->position_alpha *
                               (state->encoder.motor_position_rad * DEG_PER_RAD - state->position_deg);
        if (state->active && cmd.mode == AXIS_POSITION)
        {
            float prior = loops->position.integral;
            {
                START_LOOP();
                position_loop(state, config, cmd.degrees);
                END_LOOP(2);
            }
            if (limit < config->iq_limit && (loops->position.integral - prior) * loops->target_iq > 0)
            {
                loops->position.integral = prior;
            }
            ++state->position_updates;
        }
    }
    if (++state->speed_ticks >= config->speed_div)
    {
        state->speed_ticks = 0;
        float rpm = state->encoder.velocity_rpm;
        state->rpm += config->speed_alpha * (rpm - state->rpm);
        if (state->active && cmd.mode >= AXIS_SPEED)
        {
            float ref = bound(cmd.mode == AXIS_POSITION ? loops->target_rpm + cmd.bias_rpm : cmd.rpm,
                              params->max_rpm);
            {
                START_LOOP();
                speed_loop(state, config, ref, limit, cmd.bias_nm * config->inv_kt);
                END_LOOP(1);
            }
            ++state->speed_updates;
        }
        loops->iq_sum = 0;
        loops->iq_samples = 0;
    }
}

/**
 * @brief 分别调节 d、q 轴电流并约束合成电压。
 * @param[in,out] state 伺服状态
 * @param[in] config 运行配置
 * @param[in] id_ref d 轴目标电流（A）
 * @param[in] voltage_limit 合成电压上限（V）
 * @note 更新 vd、vq 及两轴积分状态。
 * @note 解耦项用电角速度。电压圆饱和时等比缩放两轴，按各轴差额回退积分。
 */
static void current_loop(AxisState *state, const AxisConfig *config, float id_ref, float voltage_limit)
{
    AxisLoops *loops = &state->loops;
    float ff_d = 0, ff_q = 0;
    if (config->p.dq_ff)
    {
        const float we = state->rpm * (RAD_PER_RPM * config->p.encoder.poles);
        ff_d = -we * config->p.lq * state->iq;
        ff_q = we * (config->p.ld * state->id + config->p.flux);
    }
    state->loops.d.integral = bound(state->loops.d.integral, voltage_limit);
    state->loops.q.integral = bound(state->loops.q.integral, voltage_limit);
    const float old_d = loops->d.integral, old_q = loops->q.integral;
    const float d = pid(&loops->d, &config->d, id_ref, state->id, ff_d);
    const float q = pid(&loops->q, &config->q, state->applied_iq, state->iq, ff_q);
    /* 先比较平方值，仅超出电压圆时才求平方根，两轴共用缩放因子以保持矢量方向。 */
    const float norm2 = d * d + q * q;
    if (norm2 > voltage_limit * voltage_limit)
    {
        const float scale = voltage_limit / sqrtf(norm2);
        state->vd = d * scale;
        state->vq = q * scale;
        unwind(&loops->d, old_d, d - state->vd);
        unwind(&loops->q, old_q, q - state->vq);
    }
    else
    {
        state->vd = d;
        state->vq = q;
    }
}

/**
 * @brief 清零本拍电压和实际电流给定。
 * @param[in,out] state 伺服状态
 * @note 退出已激活的环路，硬件门控由板级处理。
 */
static void neutral(AxisState *state)
{
    state->applied_iq = state->vd = state->vq = 0;
    state->volts = (AxisVoltage){0, 0, 0};
    if (state->active)
    {
        reset_loops(state);
    }
}

/**
 * @brief 对单相电流执行可选陷波和低通。
 * @param[in,out] state 滤波状态
 * @param[in] config 运行配置
 * @param[in] i 相序
 * @param[in] x 输入电流（A）
 * @param[in] last 上次输出（A）
 * @return 返回滤波后的相电流（A）。
 */
static float phase_filter(AxisState *state, const AxisConfig *config, unsigned i, float x, float last)
{
    if (config->p.current_notch_hz)
    {
        x = sense_filter(&config->filters.current_notch, &state->current_notch[i], x);
    }
    if (config->p.current_lp_hz)
    {
        return sense_filter(&config->filters.current_lp, &state->current_lp[i], x);
    }
    return last + config->current_alpha * (x - last);
}

/**
 * @brief 更新编码器反馈并检查当前位置基准与使能条件。
 * @param[in,out] state 伺服状态
 * @param[in] config 当前配置
 * @param[in] cmd 控制指令
 * @param[in] sample 本拍电流、电压及编码器样本
 * @return 反馈可用且无锁存故障时返回 1，否则清零指令输出并返回 0。
 * @note 载波中断先更新反馈。停机也跟踪圈数，短坏帧禁止本拍输出。
 */
int axis_feedback(AxisState *state, const AxisConfig *config, AxisCommand cmd, AxisSample sample)
{
    int moving = cmd.enabled && ((cmd.mode == AXIS_SPEED && fabsf(cmd.rpm) > 5) ||
                                 (cmd.mode == AXIS_POSITION && fabsf(state->loops.target_rpm) > 5) ||
                                 (cmd.mode == AXIS_MANUAL && fabsf(cmd.vq) > 0.1f));
    state->aligned = config->p.encoder.calibrated != 0;
    int valid = encoder_step(&state->encoder, config, sample.count, sample.valid, moving);
    if (!state->encoder.trip && cmd.enabled && valid)
    {
        if (!state->aligned)
        {
            state->encoder.trip = ENC_CONFIG;
        }
        else if (cmd.mode == AXIS_POSITION && !state->encoder.homed)
        {
            state->encoder.trip = ENC_REFERENCE;
        }
        else if (state->encoder.status == ENC_PLL && config->p.pll_on)
        {
            state->encoder.trip = ENC_PLL;
        }
    }
    if (state->encoder.trip)
    {
        state->fault = 1;
    }
    if (!valid || state->fault)
    {
        neutral(state);
    }
    return valid && !state->fault;
}

/**
 * @brief 顺序执行一拍反馈检查与闭环计算。
 * @param[in,out] state 伺服状态
 * @param[in] config 当前配置
 * @param[in] cmd 控制指令
 * @param[in] sample 本拍电流、电压及编码器样本
 * @note 更新软件控制状态和电压参考，不直接写硬件。
 */
void axis_tick(AxisState *state, const AxisConfig *config, AxisCommand cmd, AxisSample sample)
{
    if (axis_feedback(state, config, cmd, sample))
    {
        axis_drive(state, config, cmd, sample);
    }
}

/**
 * @brief 按保护限值、指令和三相采样的顺序检查输入。
 * @param[in] cmd 本拍指令
 * @param[in] sample 三相电流样本
 * @return 所有输入通过检查时返回 1。
 */
static inline int validate_inputs(const AxisCommand *cmd, const AxisSample *sample)
{
    if (cmd->supervised)
    {
        if (!axis_finite(cmd->iq_cap) || cmd->iq_cap < 0)
        {
            return 0;
        }
        if (!axis_finite(cmd->current_cap) || cmd->current_cap < 0)
        {
            return 0;
        }
    }
    if (cmd->mode > AXIS_POSITION || !axis_finite(cmd->rpm) || !axis_finite(cmd->degrees))
    {
        return 0;
    }
    if (!axis_finite(cmd->bias_rpm) || !axis_finite(cmd->bias_nm) || !axis_finite(cmd->torque_cap_nm))
    {
        return 0;
    }
    if (!axis_finite(cmd->vq) || !axis_finite(cmd->torque_nm))
    {
        return 0;
    }

    if (!axis_finite(sample->ia) || !axis_finite(sample->ib) || !axis_finite(sample->ic))
    {
        return 0;
    }
    if (fabsf(cmd->degrees) > 1.0e8f)
    {
        return 0;
    }
    if (fabsf(sample->ia) > 1000 || fabsf(sample->ib) > 1000 || fabsf(sample->ic) > 1000)
    {
        return 0;
    }
    return 1;
}

/**
 * @brief 在反馈有效时执行滤波、坐标变换、多速率控制及调制。
 * @param[in,out] state 伺服状态
 * @param[in] config 当前配置
 * @param[in] cmd 控制指令
 * @param[in] sample 本拍电流、电压及编码器样本
 * @note 更新三相电压指令与闭环状态，异常时撤销输出。
 */
void axis_drive(AxisState *state, const AxisConfig *config, AxisCommand cmd, AxisSample sample)
{
    state->applied_iq = 0;
    const float voltage_limit = axis_voltage_limit(config, sample.bus_v);
    if (cmd.enabled && !voltage_limit)
    {
        state->encoder.trip = ENC_BUS;
        state->fault = 1;
        neutral(state);
        return;
    }
    if (!validate_inputs(&cmd, &sample))
    {
        state->encoder.trip = ENC_CONFIG;
        state->fault = 1;
        neutral(state);
        return;
    }
    if (!cmd.enabled || state->fault)
    {
        neutral(state);
    }
    else if (!state->active || cmd.mode != state->last_mode)
    {
        reset_loops(state);
        state->last_mode = cmd.mode;
        state->active = 1;
    }
    state->ia = phase_filter(state, config, 0, sample.ia, state->ia);
    state->ib = phase_filter(state, config, 1, sample.ib, state->ib);
    state->ic = phase_filter(state, config, 2, sample.ic, state->ic);
    /* 在配置上限、热保护余量和主站转矩限幅中取最严格的一项。 */
    float limit = config->iq_limit;
    if (cmd.supervised && cmd.iq_cap < limit)
    {
        limit = cmd.iq_cap;
    }
    if (cmd.torque_cap_nm > 0 && cmd.torque_cap_nm * config->inv_kt < limit)
    {
        limit = cmd.torque_cap_nm * config->inv_kt;
    }
    if (!state->active)
    {
        outer_loops(state, config, cmd, limit);
        return;
    }

    /* Park 对齐电流采样中心，逆 Park 对齐 PWM 等效电压中心。 */
    float sn, cs;
    phase_sincos(state->encoder.park_rad, &sn, &cs);
    /* 三输入等幅 Clarke 去除零序，再按采样时刻的电角度旋转到 dq。 */
    const float alpha = (2 * state->ia - state->ib - state->ic) * (1.0f / 3.0f);
    const float beta = (state->ib - state->ic) * 0.577350269f;
    state->id = alpha * cs + beta * sn;
    state->iq = beta * cs - alpha * sn;
    if (config->p.dob_on && cmd.mode >= AXIS_SPEED)
    {
        state->loops.iq_sum += state->iq;
        ++state->loops.iq_samples;
    }
    outer_loops(state, config, cmd, limit);
    if (cmd.mode == AXIS_MANUAL)
    {
        state->vd = 0;
        state->vq = bound(cmd.vq, voltage_limit);
    }
    else
    {
        if (cmd.mode == AXIS_TORQUE)
        {
            state->loops.target_iq = bound(cmd.torque_nm * config->inv_kt, config->iq_limit);
        }
        /* 外环保持值与本拍实际参考分离。偏置每拍只加一次，降额不等下次外环。 */
        float id_ref = cmd.supervised ? bound(config->p.id_a, cmd.current_cap) : config->p.id_a;
        state->loops.speed.integral = bound(state->loops.speed.integral, limit);
        /* 去偏后的保持值不再二次裁剪，否则降额时第二拍起偏置无法抵消。 */
        state->applied_iq = bound(state->loops.target_iq + cmd.bias_nm * config->inv_kt, limit);
        {
            START_LOOP();
            current_loop(state, config, id_ref, voltage_limit);
            END_LOOP(0);
        }
    }
    if (state->encoder.park_rad != state->encoder.inverse_rad)
    {
        phase_sincos(state->encoder.inverse_rad, &sn, &cs);
    }
    state->volts = svm(sn, cs, state->vd, state->vq);
}
