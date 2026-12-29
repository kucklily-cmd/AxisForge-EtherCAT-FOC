/**
 * @file axis_protection.c
 * @brief 电气、热负荷和运行时限保护。
 */
#include "axis_protection.h"
#include <math.h>

/* 下标必须与 AxisCause 一致，低位故障优先上报。 */
static const uint16_t codes[PF_COUNT] = {
    0x5441,      0x5442,     BUS_CURRENT,   0x2320,   0x3210,  0x3220,     0xFF10,     0xFF11,
    0xFF12,      0xFF13,     BUS_SCHEDULER, 0xFF20,   BUS_SPI, BUS_SENSOR, BUS_SPEED,  BUS_POSITION,
    BUS_FOLLOW,  BUS_TORQUE, 0x4310,        0x4210,   0xFF14,  0xFF15,     BUS_CONFIG, 0xFF21,
    BUS_TIMEOUT, BUS_SYNC,   BUS_DATA,      BUS_STOP, 0x2311,  0x7121,     0x2350};

/**
 * @brief 按位号优先级选择对外报告的故障。
 * @param[in] bits 故障位图
 * @return 返回最高优先级故障码，无故障返回 0。
 */
uint16_t axis_fault_code(uint32_t bits)
{
    for (unsigned i = 0; i < PF_COUNT; ++i)
    {
        if (bits & PF_BIT(i))
        {
            return codes[i];
        }
    }
    return 0;
}

/**
 * @brief 将对外故障码映射到内部故障位。
 * @param[in] code 故障码
 * @return 返回故障掩码，未知非零码归入配置故障。
 */
uint32_t axis_fault_bit(uint16_t code)
{
    for (unsigned i = 0; i < PF_COUNT; ++i)
    {
        if (codes[i] == code)
        {
            return PF_BIT(i);
        }
    }
    return code ? PF_BIT(PF_CONFIG) : 0;
}

/**
 * @brief 按故障组合选择停机方式。
 * @param[in] bits 故障位图
 * @return 返回正常、受控停机、快速停机或立即关断动作。
 */
unsigned axis_fault_action(uint32_t bits)
{
    if (bits & (PF_BIT(PF_SUSTAINED) - 1u))
    {
        return PROTECT_OFF;
    }
    if (bits & (PF_BIT(PF_STALL) | PF_BIT(PF_SUSTAINED)))
    {
        return PROTECT_QUICK;
    }
    return bits ? PROTECT_STOP : PROTECT_OK;
}

/**
 * @brief 记录本次新增故障及其运行现场。
 * @param[in,out] f 锁存记录
 * @param[in] bits 故障位图
 * @param[in] event 现场快照
 * @return 出现新故障时更新记录并返回 1，否则返回 0。
 * @note 只在故障上升沿执行固定上限的记录。后续更高优先级事件只更新最高码。
 */
int axis_fault_capture(AxisFault *f, uint32_t bits, const AxisIncident *event)
{
    uint32_t fresh = bits & ~f->latched;
    if (!fresh)
    {
        return 0;
    }
    AxisIncident *slot = &f->latest;
    *slot = *event;
    slot->causes = fresh;
    if (!f->latched)
    {
        f->origin = *slot;
        f->first = axis_fault_code(fresh);
    }
    for (unsigned i = 0; i < PF_COUNT; ++i)
    {
        if (fresh & PF_BIT(i))
        {
            ++f->count[i];
            ++f->total;
        }
    }
    f->latched |= fresh;
    f->highest = axis_fault_code(f->latched);
    f->action = axis_fault_action(f->latched);
    ++f->head;
    return 1;
}

/**
 * @brief 清除已解除且被确认的故障。
 * @param[in,out] f 故障记录
 * @param[in] bits 申请清除的掩码
 * @details 保留仍活跃的故障，重新计算最高优先级与动作。
 */
void axis_fault_clear(AxisFault *f, uint32_t bits)
{
    f->latched &= ~(bits & ~f->active);
    f->highest = axis_fault_code(f->latched);
    f->action = axis_fault_action(f->latched);
    if (!f->latched)
    {
        f->first = 0;
    }
}

/**
 * @brief 检查电流、零偏、三相和及母线电压。
 * @param[in,out] s 保护状态
 * @param[in] p 阈值
 * @param[in] v 采样快照
 * @param[in] prior 上一拍故障位
 * @return 更新不平衡计数并返回本拍电气故障位图。
 * @note 三相使用刚完成的原始转换及已校准增益，保护不等待相电流低通。
 *       同一母线故障在迟滞带内维持激活，丢样单独编码。
 */
uint32_t axis_electrical(AxisProtection *s, const AxisProtectionParams *p,
                         const volatile AxisSenseMonitor *v, uint32_t prior)
{
    uint32_t errors = 0;
    float sum = 0;
    for (unsigned i = 0; i < 3; ++i)
    {
        float a = v->amps[i];
        if (!v->raw[i] || v->raw[i] >= 4095 || !axis_finite(a))
        {
            errors |= PF_BIT(PF_SAMPLE);
        }
        if (!v->zero_valid || !axis_finite(v->zero[i]) || fabsf(v->zero[i] - 2048) > p->zero_tol)
        {
            errors |= PF_BIT(PF_OFFSET);
        }
        if (fabsf(a) >= p->trip_a)
        {
            errors |= PF_BIT(PF_CURRENT);
        }
        sum += a;
    }
    if (fabsf(sum) > p->sum_a)
    {
        if (s->balanced < p->sum_ticks)
        {
            ++s->balanced;
        }
        if (s->balanced >= p->sum_ticks)
        {
            errors |= PF_BIT(PF_SUM);
        }
    }
    else
    {
        s->balanced = 0;
    }
    float bus = v->bus_raw_v;
    if (!v->bus_valid || !axis_finite(bus))
    {
        errors |= PF_BIT(PF_BUS);
    }
    else
    {
        if (bus >= p->ov - ((prior & PF_BIT(PF_HIGH)) ? p->bus_hyst : 0))
        {
            errors |= PF_BIT(PF_HIGH);
        }
        if (bus <= p->uv + ((prior & PF_BIT(PF_LOW)) ? p->bus_hyst : 0))
        {
            errors |= PF_BIT(PF_LOW);
        }
    }
    return errors;
}

/**
 * @brief 按毫秒估算热负荷并判断持续过流与堵转。
 * @param[in,out] s 保护状态
 * @param[in] cfg 配置
 * @param[in] x 负载测量
 * @param[in] temperature_limit 温度允许比例
 * @return 更新电流和转矩限值，返回负载故障位图。
 * @note 每毫秒一步。相电流幅值平方等效于平衡三相下的 Id² + Iq²。
 *       超连续电流累加归一化热量，低于连续值按余量冷却，不把热量当作温度。
 */
uint32_t axis_load_step(AxisProtection *s, const AxisConfig *cfg, AxisLoad x, float temperature_limit)
{
    const AxisProtectionParams *p = &cfg->p.protect;
    float cont2 = p->continuous_a * p->continuous_a;
    float peak2 = p->peak_a * p->peak_a;
    float square = x.powered ? x.mean_square : 0;
    if (!axis_finite(square) || square < 0)
    {
        return PF_BIT(PF_DQ);
    }
    s->equivalent_a = sqrtf(square);
    if (square > cont2)
    {
        s->heat = fminf(2, s->heat + (square - cont2) / ((peak2 - cont2) * p->heat_ms));
    }
    else
    {
        s->heat -= s->heat * (1 - square / cont2) / p->cool_ms;
    }
    if (s->heat >= 1)
    {
        s->hot_load = 1;
    }
    else if (s->heat <= p->heat_reset)
    {
        s->hot_load = 0;
    }
    uint32_t faults = s->hot_load ? PF_BIT(PF_LOAD) : 0;
    if (square > peak2)
    {
        if (++s->peak_ms >= p->peak_ms)
        {
            faults |= PF_BIT(PF_SUSTAINED);
        }
    }
    else
    {
        s->peak_ms = 0;
    }

    /* CST 与静止 CSP 允许保持力矩，仍累积热量。仅在有明确运动意图时判堵转。 */
    int motion = 0;
    if (x.mode == AXIS_SPEED)
    {
        motion = fabsf(x.request_rpm) >= p->stall_ref;
    }
    else if (x.mode == AXIS_POSITION && x.moving_position)
    {
        motion = fabsf(x.error_deg) >= p->stall_deg;
    }
    if (x.powered && motion && fabsf(x.rpm) <= p->stall_speed &&
        s->equivalent_a >= p->continuous_a * p->stall_ratio)
    {
        if (++s->stall_ms >= p->stall_ms)
        {
            faults |= PF_BIT(PF_STALL);
        }
    }
    else
    {
        s->stall_ms = 0;
    }

    float peak = fminf(cfg->p.current_a, p->peak_a);
    /* 热负荷在 0.7 到 1 之间时，将电流上限从峰值线性降至持续值。 */
    float heat_cap =
        1 - fminf(1, fmaxf(0, (s->heat - 0.7f) / 0.3f)) * (1 - fminf(1, p->continuous_a / peak));
    s->thermal = fminf(1, fmaxf(0, temperature_limit));
    float cap = fminf(s->thermal, heat_cap);
    /* 收紧立即生效，冷却只允许按斜率恢复，禁止回写用户参数。 */
    s->fraction = fminf(cap, s->fraction + p->rise_s * 0.001f);
    s->allowed_a = s->fraction * peak;
    s->allowed_iq = sqrtf(fmaxf(0, s->allowed_a * s->allowed_a - cfg->p.id_a * cfg->p.id_a));
    float rated = cfg->torque_per_unit * cfg->p.torque_limit;
    if (rated > 0)
    {
        s->allowed_iq = fminf(s->allowed_iq, rated * cfg->inv_kt);
    }
    s->allowed_nm = s->allowed_iq * cfg->p.kt;
    return faults;
}

/**
 * @brief 检查单个心跳是否停止更新。
 * @param[in] now 本次心跳计数
 * @param[in] previous 上次心跳计数
 * @param[in,out] age 停滞时间（ms）
 * @param[in] limit 允许停滞毫秒数
 * @return 更新 age，达到门限返回 1，否则返回 0。
 */
static int overdue(uint32_t now, uint32_t previous, uint32_t *age, unsigned limit)
{
    if (now != previous)
    {
        *age = 0;
    }
    else if (*age < limit)
    {
        ++*age;
    }
    return *age >= limit;
}

/**
 * @brief 检查各任务心跳和实时预算。
 * @param[in,out] s 健康记录
 * @param[in] b 心跳
 * @param[in] limit 超时门限
 * @param[in] need_current 检查电流环
 * @param[in] need_ecat 检查通信服务
 * @param[in] overrun 超时执行
 * @return 保存当前心跳并返回异常任务位图。
 * @note 时间基准在 TIM6，主循环只能提交活性证明，不能替自己判断超时。
 */
uint32_t axis_watch_check(AxisHealth *s, AxisHeartbeats b, unsigned limit, int need_current,
                          int need_ecat, int overrun)
{
    unsigned flags = 0;
    if (overdue(b.adc, s->prior.adc, &s->age.adc, 2))
    {
        flags |= WD_ADC;
    }
    if (!need_current)
    {
        s->age.current = 0;
    }
    else if (overdue(b.current, s->prior.current, &s->age.current, 2))
    {
        flags |= WD_FOC;
    }
    if (overdue(b.main, s->prior.main, &s->age.main, limit))
    {
        flags |= WD_MAIN;
    }
    if (overdue(b.temperature, s->prior.temperature, &s->age.temperature, limit))
    {
        flags |= WD_TEMP;
    }
    if (!need_ecat)
    {
        s->age.ethercat = 0;
    }
    else if (overdue(b.ethercat, s->prior.ethercat, &s->age.ethercat, limit))
    {
        flags |= WD_ECAT;
    }
    if (overrun)
    {
        flags |= WD_BUDGET;
    }
    s->prior = b;
    s->unhealthy = flags;
    return flags;
}
