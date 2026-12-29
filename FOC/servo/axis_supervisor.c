/**
 * @file axis_supervisor.c
 * @brief 按 ADC、TIM6 和主循环分配保护任务。
 */
#include "axis_board.h"
#include "axis_supervisor.h"
#include "bsp.h"
#include <math.h>

/* ADC 与 TIM6 同抢占级。监督状态由这两个中断串行更新。
 * 主循环只发布完整的双温度快照和任务心跳，确认操作由调用者短暂保护。 */
AxisSupervisor axis_guard;
/* 第一维是双缓冲槽，第二维按电机、驱动板排列，两个通道完成后一起发布。 */
static AxisTemperature readings[2][2];
static volatile unsigned published;
static volatile AxisHeartbeats beats;
static volatile uint32_t refresh, late_count, checked;
static uint32_t last_request, started, task_revision, current_samples;
/* ADC 累加有效拍的电流平方和，TIM6 每毫秒求平均并清空窗口。 */
static float square_sum, prior_position;
static uint32_t motion_hold;
static volatile uint8_t running, network_started;
static uint8_t issued, adc_error, need_fresh;

/**
 * @brief 统计保护任务的最长耗时。
 * @param[in,out] dest 历史峰值
 * @param[in] start 起始 DWT 计数
 * @details 按 CPU 周期更新峰值。
 */
static void peak(uint32_t *dest, uint32_t start)
{
    uint32_t dt = DWT->CYCCNT - start;
    if (dt > *dest)
    {
        *dest = dt;
    }
}

/**
 * @brief 获取前台最近发布的一对温度记录。
 * @return 返回快照首地址，通道 0 为电机，通道 1 为驱动板。
 */
const AxisTemperature *axis_ntc_latest(void)
{
    return readings[published];
}

/**
 * @brief 检查温度通道状态和数据时效。
 * @param[in] index 温度通道号
 * @return 温度（℃），无效或过期时返回 NAN。
 */
float axis_temperature_read(unsigned index)
{
    if (index > 1)
    {
        return NAN;
    }
    const AxisTemperature *v = &axis_ntc_latest()[index];
    return v->status == NTC_OK && HAL_GetTick() - v->stamp < axis_config()->p.protect.stale_ms
               ? v->celsius
               : NAN;
}

/**
 * @brief 读取可选的驱动器硬件故障输入。
 * @return 返回硬件故障状态，未启用硬件接口时返回 0。
 */
static int driver_fault(void)
{
#if AXIS_USE_HW_TRIP
    return axis_hw_trip_asserted();
#else
    return 0;
#endif
}

/**
 * @brief 对照软件使能状态检查 TIM1 相输出与主输出位。
 * @param[in] on 软件使能标志
 * @return 硬件状态与预期不一致时返回 1，否则返回 0。
 */
static int output_bad(int on)
{
    uint32_t mask = TIM1->CCER & AXIS_PHASES;
    return on ? (mask != AXIS_PHASES || !(TIM1->BDTR & TIM_BDTR_MOE)) : mask != 0;
}

/**
 * @brief 为新增故障保存关断前后的运行信息。
 * @param[in] bits 故障位图
 * @param[in] on 关断前使能状态
 * @details 更新故障历史并通知总线诊断模块。
 * @note 立即关断时先撤输出再记录。快照保留关断前的使能标志和上次完整闭环结果。
 */
static void remember(uint32_t bits, int on)
{
    AxisFault *f = &axis_guard.faults;
    if (!(bits & ~f->latched))
    {
        return;
    }
    const AxisTemperature *t = axis_ntc_latest();
    AxisIncident event = {.stamp = HAL_GetTick(),
                          .tick = axis_monitor.samples,
                          .mode = axis_command.mode,
                          .al = axis_bus.al_state,
                          .status = axis_bus.drive_state,
                          .cycles = axis_monitor.cycles,
                          .pwm = on,
                          .ia = axis_sense.amps[0],
                          .ib = axis_sense.amps[1],
                          .ic = axis_sense.amps[2],
                          .id = axis_monitor.id,
                          .iq = axis_monitor.iq,
                          .target = axis_monitor.iq_target,
                          .volts = axis_sense.bus_valid ? axis_sense.bus_raw_v : NAN,
                          .motor_c = t[0].celsius,
                          .board_c = t[1].celsius,
                          .load = axis_guard.limit.heat,
                          .rpm = axis_monitor.rpm,
                          .position = axis_monitor.motor_deg};
    if (axis_fault_capture(f, bits, &event))
    {
        axis_net_record((uint16_t)f->highest);
    }
}

/**
 * @brief 汇总快速、慢速、本地和通信故障。
 * @details 更新当前仍存在的故障位图 active。
 */
static void active_sources(void)
{
    axis_guard.faults.active =
        axis_guard.fast | axis_guard.slow | axis_guard.local | axis_guard.network;
}

/**
 * @brief 锁存本地控制器或编码器异常。
 * @param[in] code 故障码
 * @param[in] powered 关断前使能状态
 * @details 更新本地故障位和现场记录。
 */
void axis_supervisor_local(uint16_t code, int powered)
{
    axis_guard.local |= axis_fault_bit(code);
    active_sources();
    remember(axis_guard.local, powered);
}

/**
 * @brief 同步总线故障状态。
 * @param[in] code 总线故障码
 * @details 更新通信故障位，保留其他来源仍占用的故障。
 */
void axis_supervisor_link(uint16_t code)
{
    uint32_t prev = axis_guard.network;
    axis_guard.network = axis_fault_bit(code);
    active_sources();
    if (code)
    {
        remember(axis_guard.network, bsp_pwm_is_enable());
    }
    else
    {
        axis_fault_clear(&axis_guard.faults, prev & ~(axis_guard.physical | axis_guard.local));
    }
}

/**
 * @brief 按故障等级和反馈可信度选择停机路径。
 * @param[in] bits 新增物理保护位
 * @details 请求受控减速或直接关断，并记录故障现场。
 * @note 受控或快速减速仅允许已使能、反馈可信的总线闭环继续。
 *       一旦出现更高优先级错误，跳过减速；禁止通过此机制重新开通。
 */
static void protect(uint32_t bits)
{
    AxisSupervisor *g = &axis_guard;
    int powered = bsp_pwm_is_enable();
    g->physical |= bits;
    g->limit.stable_ms = 0;
    unsigned action = axis_fault_action(g->physical);
    int feedback_ready = powered && axis_remote && axis_monitor.energized && !axis_monitor.fault &&
                         !axis_monitor.calibrating;
    int can_decelerate = feedback_ready && action < PROTECT_OFF && !g->fast && !axis_esc_fault;
    if (can_decelerate && g->limit.allowed_iq > 0 && g->stop_ms < axis_config()->p.stop_ms)
    {
        g->stopping = action;
    }
    else
    {
        g->stopping = 0;
        if (powered || (TIM1->CCER & AXIS_PHASES))
        {
            bsp_pwm_switch_off();
        }
    }
    remember(bits, powered);
    if (!g->stopping)
    {
        g->faults.action = PROTECT_OFF;
    }
}

/**
 * @brief 取得当前应上报给驱动状态机的物理故障。
 * @return 返回故障码，无故障或仍在带电受控减速时返回 0。
 */
uint16_t axis_supervisor_code(void)
{
    if (!axis_guard.physical || (axis_guard.stopping && bsp_pwm_is_enable()))
    {
        return 0;
    }
    return axis_fault_code(axis_guard.physical);
}

/**
 * @brief 核对保护配置、采样健康、限流余量和输出状态。
 * @return 满足保护侧开通条件返回 1，否则返回 0。
 */
int axis_supervisor_permit(void)
{
    const AxisSupervisor *g = &axis_guard;
    if (!AXIS_PROTECTION_CONFIRMED || !g->verified || !g->ready)
    {
        return 0;
    }
    if (g->fast || g->slow || g->physical || g->local || g->network || driver_fault())
    {
        return 0;
    }
    /* NaN 也必须拒绝，不能改成仅判断 <= 0。 */
    if (!(g->limit.allowed_iq > 0) || !axis_sense.bus_valid)
    {
        return 0;
    }
    if (!(TIM1->BDTR & TIM_BDTR_MOE) || output_bad(bsp_pwm_is_enable()))
    {
        return 0;
    }
    return !axis_monitor.calibrating || g->limit.fraction >= 1;
}

/**
 * @brief 在停机且故障源稳定消失后处理确认请求。
 * @param[in] local 非零时同时确认本地故障。
 * @return 接受确认返回 1，条件不足返回 0，不主动使能。
 */
int axis_supervisor_ack(int local)
{
    AxisSupervisor *g = &axis_guard;
    if (bsp_pwm_is_enable() || g->fast || g->slow || driver_fault())
    {
        return 0;
    }
    if (!g->ready || g->limit.allowed_iq <= 0 || !axis_sense.bus_valid)
    {
        return 0;
    }
    if (g->physical && g->limit.stable_ms < axis_config()->p.protect.reset_ms)
    {
        return 0;
    }
    uint32_t released = g->physical;
    if (local)
    {
        released |= g->local;
        g->local = 0;
    }
    g->physical = g->stopping = g->stop_ms = 0;
    active_sources();
    axis_fault_clear(&g->faults, released);
    return 1;
}

/**
 * @brief 初始化保护状态、温度快照和心跳记录。
 * @details 建立保护初值，在目标板上检查复位原因。
 */
void axis_supervisor_init(void)
{
    running = network_started = 0;
    axis_guard = (AxisSupervisor){0};
    axis_guard.verified = AXIS_PROTECTION_CONFIRMED;
    axis_guard.limit.fraction = 1;
    beats = (AxisHeartbeats){0};
    refresh = checked = late_count = current_samples = motion_hold = 0;
    square_sum = prior_position = 0;
    published = task_revision = issued = adc_error = need_fresh = 0;
    for (unsigned i = 0; i < 2; ++i)
    {
        readings[0][i] = (AxisTemperature){.celsius = NAN, .raw_c = NAN};
    }
#if defined(STM32G474xx)
    axis_guard.health.reset_flags = RCC->CSR;
    RCC->CSR |= RCC_CSR_RMVF;
    if (axis_guard.health.reset_flags & (RCC_CSR_IWDGRSTF | RCC_CSR_WWDGRSTF))
    {
        protect(PF_BIT(PF_WATCHDOG));
    }
#endif
}

/**
 * @brief 启动运行监测并等待首份新温度数据。
 * @details 记录起始时间，按编译选项启动独立看门狗。
 */
void axis_supervisor_begin(void)
{
    started = HAL_GetTick();
    need_fresh = 1;
#if AXIS_USE_IWDG
    /* 仅软件启动，不改 Option Bytes。LSI/64，重装 499，标称约 1 s。
     * 写入同步期间由后续健康检查处理，绝不在中断里等待 SR。 */
    IWDG->KR = 0xCCCC;
    IWDG->KR = 0x5555;
    IWDG->PR = 4;
    IWDG->RLR = 499;
    axis_guard.watchdog_on = 1;
#endif
    running = 1;
}

/**
 * @brief 在保护参数切换后要求重新采样。
 * @details 清除就绪标志，保留热负荷和故障锁存。
 */
void axis_supervisor_reconfigure(void)
{
    /* 参数切换只在停机态。热负荷和故障锁存不会随应用参数被清零。 */
    ++task_revision;
    axis_guard.ready = 0;
    need_fresh = 1;
    started = HAL_GetTick();
}

/**
 * @brief 报告一次 EtherCAT 前台服务进度。
 * @details 递增协议栈心跳并标记通信服务已启动。
 */
void axis_supervisor_ethercat(void)
{
    ++beats.ethercat;
    network_started = 1;
}

/**
 * @brief 在主循环轮询温度 DMA 并处理喂狗许可。
 * @details 发布双路温度快照，按健康检查结果和编译配置喂狗。
 * @note 主循环每次尝试收取上一帧。样本时间来自 DMA 完成回调，不在任务延迟时补造样本。
 */
void axis_supervisor_service(void)
{
    static uint32_t applied;
    if (!running)
    {
        return;
    }

    uint32_t now = HAL_GetTick();
    const AxisParams *p = &axis_config()->p;

    ++beats.main;

    /* 只有 TIM6 完成新一轮健康检查，主循环才有一次喂狗机会。 */
    if (checked != refresh && !axis_guard.health.unhealthy)
    {
#if AXIS_USE_IWDG
        if (IWDG->SR == 0)
        {
            IWDG->KR = 0xAAAA;
            ++axis_guard.health.feeds;
        }
#endif
        checked = refresh;
    }

    int request = !issued || now - last_request >= (unsigned)p->protect.sample_ms;
    if (request)
    {
        issued = 1;
        last_request = now;
    }

    uint16_t raw[2] = {0};
    uint32_t stamp = now;

    /* 请求心跳只说明调度正常，采样有效性另按 DMA 时间戳判断。 */
    int fresh = bsp_adc_temperature_poll(raw, &stamp, request);
    if (request)
    {
        ++beats.temperature;
    }
    if (!fresh || (fresh < 0 && adc_error))
    {
        return;
    }

    uint32_t start = DWT->CYCCNT;
    if (fresh < 0)
    {
        ++axis_guard.dma_errors;
        adc_error = 1;
    }

    unsigned next = 1u - published;
    int reset = (applied != task_revision);
    for (unsigned i = 0; i < 2; ++i)
    {
        AxisTemperature *t = &readings[next][i];
        *t = readings[published][i];
        if (reset)
        {
            t->samples = 0;
        }
        axis_temperature_update(t, &p->ntc[i], raw[i], stamp, (unsigned)p->protect.sample_ms,
                                adc_error ? NTC_DMA : 0);
    }
    applied = task_revision;
    __DMB();
    published = next;
    need_fresh = 0;
    peak(&axis_guard.health.peak_temperature, start);
}

/**
 * @brief 逐拍检查电气量、驱动器和输出状态。
 * @details 更新快速故障位、ADC 心跳及负载平方和。
 */
void axis_supervisor_fast(void)
{
    if (!running)
    {
        return;
    }
    uint32_t start = DWT->CYCCNT;
    AxisSupervisor *g = &axis_guard;
    const AxisProtectionParams *p = &axis_config()->p.protect;
    int on = bsp_pwm_is_enable();
    uint32_t bits = 0;
    if (on || (axis_sense.zero_valid && !axis_sense.busy))
    {
        bits = axis_electrical(&g->limit, p, &axis_sense, g->fast);
    }
    if (driver_fault())
    {
        bits |= PF_BIT(PF_DRIVER);
    }
    if (output_bad(on))
    {
        bits |= PF_BIT(PF_PWM);
    }
    if (axis_esc_fault)
    {
        bits |= PF_BIT(PF_SPI);
    }
    if (g->fast != bits)
    {
        g->fast = bits;
        active_sources();
    }
    if (bits && (on || output_bad(on) || (bits & ~g->physical & (PF_BIT(PF_DRIVER) | PF_BIT(PF_SPI)))))
    {
        protect(bits);
    }
    if (on && !bits)
    {
        float a = axis_sense.amps[0], b = axis_sense.amps[1], c = axis_sense.amps[2];
        square_sum += (a * a + b * b + c * c) * (2.0f / 3);
        ++current_samples;
    }
    ++beats.adc;
    peak(&g->health.peak_fast, start);
}

/**
 * @brief 检查闭环电流矢量及电压计算结果。
 * @param[in] s 当前伺服状态
 * @details 有效时更新电流环心跳，异常时触发保护。
 */
void axis_supervisor_dq(const AxisState *s)
{
    if (!running || !s->active)
    {
        return;
    }
    float i2 = s->id * s->id + s->iq * s->iq;
    float trip = axis_config()->p.protect.trip_a;
    if (!axis_finite(i2) || i2 >= trip * trip || !axis_finite(s->vd) || !axis_finite(s->vq))
    {
        protect(PF_BIT(PF_DQ));
    }
    else
    {
        ++beats.current;
    }
}

/**
 * @brief  检查最近一毫秒的控制时限和任务进度。
 * @param[in] p 保护门限
 * @param[in] on 软件使能状态
 * @return 异常任务位图，零表示本轮检查通过。
 */
static uint32_t check_progress(const AxisProtectionParams *p, int on)
{
    AxisSupervisor *g = &axis_guard;
    /* 采样/主循环进度独立检查。非 OP 也运行 MainLoop，不把主站掉线当作死机。 */
    uint32_t late =
        axis_monitor.overruns + axis_monitor.late_intervals + axis_monitor.half_period_misses;
    if (late != late_count)
    {
        ++g->health.late;
    }
    else
    {
        g->health.late = 0;
    }
    late_count = late;
    return axis_watch_check(&g->health, beats, (unsigned)p->health_ms, on && !axis_monitor.calibrating,
                            network_started && !axis_esc_fault, g->health.late >= p->late_limit);
}

/**
 * @brief 每毫秒汇总温度、负载、心跳和停机进度。
 * @details 更新降额限值、就绪状态、故障位和恢复计时。
 */
void axis_supervisor_ms(void)
{
    if (!running)
    {
        return;
    }
    uint32_t start = DWT->CYCCNT;
    const AxisConfig *cfg = axis_config();
    const AxisProtectionParams *p = &cfg->p.protect;
    AxisSupervisor *g = &axis_guard;
    AxisProtection *s = &g->limit;
    const AxisTemperature *t = axis_ntc_latest();
    uint32_t now = HAL_GetTick(), bits = 0, warnings = 0;
    int on = bsp_pwm_is_enable();
    int warming = need_fresh && now - started < p->stale_ms;
    g->sensor_age = now - (need_fresh ? started : t[0].stamp);
    int stale = g->sensor_age >= p->stale_ms;
    float fraction = 1;
    int good = !need_fresh && !stale;
    for (unsigned i = 0; i < 2; ++i)
    {
        if (!warming && (stale || t[i].status != NTC_OK))
        {
            bits |= PF_BIT(PF_MOTOR_NTC + i);
        }
        if (t[i].samples < 3 || t[i].status != NTC_OK)
        {
            good = 0;
        }
        if (t[i].hot)
        {
            bits |= PF_BIT(PF_MOTOR + i);
        }
        if (t[i].warning)
        {
            warnings |= PF_BIT(PF_MOTOR + i);
        }
        if (t[i].status == NTC_OK)
        {
            fraction = fminf(fraction, t[i].fraction);
        }
    }
    if (!g->verified)
    {
        warnings |= PF_BIT(PF_CONFIG);
    }
    uint32_t flags = check_progress(p, on);
    if (flags)
    {
        bits |= PF_BIT(PF_HEALTH);
    }
    if (flags & (WD_ADC | WD_FOC | WD_BUDGET))
    {
        bits |= PF_BIT(PF_DEADLINE);
    }
    if (!flags)
    {
        ++refresh;
    }
    if (axis_esc_fault)
    {
        bits |= PF_BIT(PF_SPI);
    }
    if (driver_fault())
    {
        bits |= PF_BIT(PF_DRIVER);
    }
    if (output_bad(on))
    {
        bits |= PF_BIT(PF_PWM);
    }

    float position = axis_command.degrees;
    if (on && axis_command.mode == AXIS_POSITION && fabsf(position - prior_position) > 0.00001f)
    {
        motion_hold = (uint32_t)p->stall_ms + 10;
    }
    else if (!on || axis_command.mode != AXIS_POSITION)
    {
        motion_hold = 0;
    }
    else if (motion_hold)
    {
        --motion_hold;
    }
    prior_position = position;
    AxisLoad load = {.mean_square = current_samples ? square_sum / current_samples : 0,
                     .powered = on || current_samples != 0,
                     .mode = axis_command.mode,
                     .rpm = axis_monitor.velocity_rad_s * (60 / ENC_TAU),
                     .request_rpm = axis_command.rpm,
                     .error_deg = position - axis_monitor.motor_deg,
                     .moving_position = motion_hold != 0};
    current_samples = 0;
    square_sum = 0;
    bits |= axis_load_step(s, cfg, load, fraction);
    if (s->heat >= 0.7f)
    {
        warnings |= PF_BIT(PF_LOAD);
    }
    if (on && (axis_monitor.calibrating || axis_command.mode == AXIS_MANUAL) && s->fraction < 1)
    {
        bits |= PF_BIT(PF_CANCEL);
    }
    g->slow = bits;
    g->faults.warnings = warnings;
    active_sources();
    ++g->ms;
    g->ready = good && !flags && !g->fast && !bits;
    if (g->stopping && !on)
    {
        g->stopping = 0;
    }
    if (g->stopping && (++g->stop_ms >= cfg->p.stop_ms || !s->allowed_iq))
    {
        protect(PF_BIT(PF_CANCEL));
    }
    if (bits && (on || (bits & ~g->physical)))
    {
        protect(bits);
    }
    if (!bits && !g->fast && good)
    {
        if (s->stable_ms < p->reset_ms)
        {
            ++s->stable_ms;
        }
    }
    else
    {
        s->stable_ms = 0;
    }
    if (!g->faults.latched)
    {
        if (s->fraction < 1)
        {
            g->faults.action = PROTECT_LIMIT;
        }
        else
        {
            g->faults.action = warnings ? PROTECT_WARNING : PROTECT_OK;
        }
    }
    peak(&g->health.peak_ms, start);
}
