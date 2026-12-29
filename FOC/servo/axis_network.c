/**
 * @file axis_network.c
 * @brief EtherCAT 过程数据与伺服中断之间的同步。
 */
#include "axis_network.h"
#include "axis_board.h"
#include "axis_supervisor.h"
#include "bsp.h"

/* PDI 与 SYNC0 同优先级。PDI 先暂存，应用事件只发布完整且新鲜的映像。
 * ADC 优先级更高，用槽号切换读取已提交的一个槽，禁止在 ADC 内访问 ESC。 */
/* tick 用控制拍判断超时，received 和 latched 用 DWT 计数分别记录接收与锁存时刻。 */
typedef struct
{
    AxisRx rx;
    uint32_t tick, received, latched;
} NetworkFrame;

/* pending 等待同步事件，frames 的两个槽由发布序号最低位交替选择。 */
static NetworkFrame pending, frames[2];
static volatile uint32_t published;
static uint32_t consumed;
static volatile uint16_t external_error;
static uint8_t have_rx, have_sync, pending_valid, bad_sync, bad_rx, repeated;
static uint16_t last_sequence;
static volatile uint32_t last_sync_tick;
static AxisDrive drive;
volatile AxisLinkMonitor axis_bus;
volatile uint32_t axis_exti_start;
volatile AxisFaultLog axis_fault_log;
volatile uint32_t axis_loop_peak[3];
int32_t axis_limits[2] = {-2000000000, 2000000000};

/**
 * @brief 保留诊断指标的最大值。
 * @param[in,out] peak 历史峰值
 * @param[in] value 本次测量
 * @details 当测量值更大时更新峰值。
 */
static void maximum(volatile uint32_t *peak, uint32_t value)
{
    if (value > *peak)
    {
        *peak = value;
    }
}

/**
 * @brief 将最近的板级反馈和停机原因转换成总线测量值。
 * @return 返回电机轴角度、速度、有效 Iq、标定状态与故障码。
 */
static AxisMeasurement measure(void)
{
    AxisMeasurement fb = {axis_monitor.motor_deg,
                          axis_monitor.velocity_rad_s * (60 / ENC_TAU),
                          axis_monitor.energized ? axis_monitor.iq : 0,
                          0,
                          axis_monitor.homed,
                          axis_monitor.aligned};
    if (axis_monitor.fault)
    {
        switch (axis_monitor.trip)
        {
            case ENC_DEADLINE:
                fb.fault = BUS_SCHEDULER;
                break;
            case ENC_CURRENT:
                fb.fault = BUS_CURRENT;
                break;
            case ENC_ESC:
                fb.fault = BUS_SPI;
                break;
            case ENC_OVERSPEED:
                fb.fault = BUS_SPEED;
                break;
            case ENC_CONFIG:
                fb.fault = BUS_CONFIG;
                break;
            case ENC_REFERENCE:
                fb.fault = BUS_POSITION;
                break;
            default:
                fb.fault = BUS_SENSOR;
                break;
        }
    }
    return fb;
}

/**
 * @brief 记录故障历史并通知前台发送紧急报文。
 * @param[in] reason 故障码
 * @details 更新最多四条历史与首发现场信息，最后递增序号。
 * @note 新锁存的故障写入历史，主循环通过 sequence 变化识别待发送的 EMCY。
 */
void axis_net_record(uint16_t reason)
{
    AxisMeasurement fb = measure();
    for (unsigned i = 3; i; --i)
    {
        axis_fault_log.history[i] = axis_fault_log.history[i - 1];
    }
    if (axis_fault_log.count < 4)
    {
        ++axis_fault_log.count;
    }
    axis_fault_log.history[0] = reason | ((uint32_t)axis_monitor.trip << 16);
    axis_fault_log.code = reason;
    axis_fault_log.tick = axis_monitor.samples;
    axis_fault_log.position_deg = fb.degrees;
    axis_fault_log.rpm = fb.rpm;
    axis_fault_log.iq = fb.iq;
    axis_fault_log.control = drive.rx.control;
    __DMB();
    ++axis_fault_log.sequence;
}

/**
 * @brief 复位通信诊断、驱动状态与帧序号。
 * @details 清除远程控制标志和待处理传输错误。
 */
void axis_net_init(void)
{
    axis_supervisor_link(0);
    axis_bus = (AxisLinkMonitor){0};
    axis_fault_log = (AxisFaultLog){0};
    drive = (AxisDrive){0};
    axis_remote = 0;
    external_error = 0;
    published = consumed = 0;
}

/**
 * @brief 在新 OP 会话中接管控制并丢弃旧指令。
 * @param[in] dc 是否使用分布式时钟
 * @details 关闭输出并重置收帧状态，保留已有故障。
 */
void axis_net_enter(int dc)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    bsp_pwm_switch_off();
    axis_command = (AxisCommand){0};
    uint16_t prior = drive.error;
    drive = (AxisDrive){0};
    drive.error = prior;
    drive.state = prior ? DRIVE_FAULT : DRIVE_DISABLED;
    drive.previous_control = 0x80; /* 新会话须先看到复位位为低。 */
    frames[published & 1].rx = (AxisRx){0};
    have_rx = have_sync = pending_valid = bad_sync = bad_rx = repeated = 0;
    axis_bus.dc = dc != 0;
    last_sync_tick = axis_monitor.samples;
    external_error = 0;
    consumed = published;
    axis_bus.drive_state = drive.state;
    axis_remote = 1;
    __set_PRIMASK(mask);
}

/**
 * @brief 退出远程控制并撤销总线命令。
 * @param[in] reason 退出原因
 * @details 释放控制权，关闭输出，按需保留故障码。
 */
void axis_net_leave(uint16_t reason)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (axis_remote)
    {
        bsp_pwm_switch_off();
        frames[published & 1].rx = (AxisRx){0};
        if (reason && !drive.error)
        {
            axis_supervisor_link(reason);
            drive.error = reason;
        }
        drive.state = drive.error ? DRIVE_FAULT : DRIVE_NOT_READY;
        axis_bus.drive_state = drive.state;
        drive.output = (AxisCommand){0};
        axis_command = (AxisCommand){0};
        axis_remote = axis_bus.running = axis_bus.dc = 0;
        pending_valid = 0;
    }
    __set_PRIMASK(mask);
}

/**
 * @brief 暂存尚未处理的首个通信错误。
 * @param[in] cause 待报告的错误码
 * @details 写入 external_error，等待控制中断处理。
 */
void axis_net_error(uint16_t cause)
{
    if (!external_error)
    {
        external_error = cause;
    }
}

/**
 * @brief 响应本地停止请求。
 * @details 立即关闭 PWM，远程会话中另提交停止错误。
 */
void axis_net_cancel(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (axis_remote)
    {
        axis_net_error(BUS_STOP);
    }
    bsp_pwm_switch_off();
    __set_PRIMASK(mask);
}

/**
 * @brief 在接收回调中检查周期和调试帧序号。
 * @param[in] rx 新帧
 * @param[in] cycles 到达时的 DWT 计数
 * @param[in] debug 调试映射
 * @details 更新接收统计并暂存待锁存的有效帧。
 */
void axis_net_receive(AxisRx rx, uint32_t cycles, int debug)
{
    if (!axis_remote)
    {
        return;
    }
    const AxisParams *p = &axis_config()->p;
    ++axis_bus.rx_count;
    if (have_rx)
    {
        uint32_t dt = cycles - axis_bus.last_rx;
        uint32_t nominal = (uint32_t)p->cycle_us * TIMER1_CLK_MHz;
        axis_bus.rx_period_cycles = dt;
        axis_bus.rx_jitter_cycles = dt > nominal ? dt - nominal : nominal - dt;
        if (!axis_bus.dc &&
            axis_sync_check(dt, nominal, (uint32_t)p->jitter_us * TIMER1_CLK_MHz, &bad_rx))
        {
            axis_net_error(BUS_SYNC);
        }
        if (debug && last_sequence == rx.sequence)
        {
            if (++repeated >= 3)
            {
                repeated = 0;
                axis_net_error(BUS_DATA);
            }
            return;
        }
    }
    last_sequence = rx.sequence;
    repeated = 0;
    axis_bus.last_rx = cycles;
    have_rx = 1;
    if (pending_valid)
    {
        ++axis_bus.overwritten;
    }
    pending = (NetworkFrame){rx, axis_monitor.samples, cycles, 0};
    pending_valid = 1;
}

/**
 * @brief 统计 SYNC0 软件回调间隔及其相对 ADC 的相位。
 * @param[in] cycles 回调时的 DWT 计数
 * @details 更新同步诊断，连续超差时提交故障。
 * @note DWT 时间是 CPU 进入回调时刻，含排队延时，不能替代 DC 硬件时间戳。
 */
void axis_net_sync(uint32_t cycles)
{
    if (!axis_remote || !axis_bus.dc)
    {
        return;
    }
    const AxisParams *p = &axis_config()->p;
    uint32_t nominal = (uint32_t)p->cycle_us * TIMER1_CLK_MHz;
    uint32_t tolerance = (uint32_t)p->jitter_us * TIMER1_CLK_MHz;
    if (have_sync)
    {
        uint32_t dt = cycles - axis_bus.last_sync;
        uint32_t error = dt < nominal ? nominal - dt : dt - nominal;
        axis_bus.sync_period_cycles = dt;
        axis_bus.sync_error_cycles = (int32_t)(dt - nominal);
        maximum(&axis_bus.peak_jitter_cycles, error);
        if (error > tolerance)
        {
            ++axis_bus.jitter_events;
        }
        if (axis_sync_check(dt, nominal, tolerance, &bad_sync))
        {
            axis_net_error(BUS_SYNC);
        }
    }
    have_sync = 1;
    ++axis_bus.sync_count;
    axis_bus.last_sync = cycles;
    last_sync_tick = axis_monitor.samples;
    axis_bus.sync_phase = cycles - axis_irq_start;
    maximum(&axis_bus.peak_sync_phase, axis_bus.sync_phase);
}

/**
 * @brief 在同步事件中发布未过期的过程数据。
 * @details 写入备用槽并切换发布序号，缺帧或超时另行记录。
 */
void axis_net_cycle(void)
{
    if (!axis_remote)
    {
        return;
    }
    if (!pending_valid)
    {
        ++axis_bus.missed_sync;
        return;
    }
    pending_valid = 0;
    if (axis_monitor.samples - pending.tick >= axis_config()->timeout_ticks)
    {
        axis_net_error(BUS_TIMEOUT);
        return;
    }
    pending.latched = DWT->CYCCNT;
    uint32_t next = published + 1;
    /* 先复制完整帧再发布序号。即使此时被 ADC 抢占，读者也只会使用上一帧。 */
    frames[next & 1] = pending;
    __DMB();
    published = next;
}

/**
 * @brief 在短临界区复制最近发布的指令。
 * @return 返回接收帧副本，未锁存的暂存帧不可见。
 */
AxisRx axis_net_last_rx(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    AxisRx result = frames[published & 1].rx;
    __set_PRIMASK(mask);
    return result;
}

/**
 * @brief 取得同一控制拍的运动反馈并叠加保护状态。
 * @return 返回包含状态字、故障码与诊断位的发送帧。
 */
AxisTx axis_net_feedback(void)
{
    /* 复制短快照后再换算，防止位置和速度来自不同拍。 */
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    AxisMeasurement fb = measure();
    AxisDrive snapshot = drive;
    uint32_t sample = axis_irq_start;
    __set_PRIMASK(mask);
    AxisTx tx = axis_feedback_pdo(&snapshot, axis_config(), fb);
    if (axis_guard.faults.warnings)
    {
        tx.status |= 0x80u;
    }
    if (axis_guard.limit.fraction < 1 && axis_guard.ready)
    {
        tx.status |= 0x800u;
    }
    if (axis_guard.stopping && snapshot.output.enabled)
    {
        tx.status |= 0x80u;
    }
    else if (axis_guard.faults.highest)
    {
        tx.error = (uint16_t)axis_guard.faults.highest;
        tx.status = (tx.status & 0x0280u) | (snapshot.state == DRIVE_REACTION ? 15u : 8u);
    }
    tx.cycles = sample;
    tx.flags |= (uint16_t)(axis_bus.dc << 4) | (uint16_t)(axis_monitor.locked << 5);
    return tx;
}

/**
 * @brief  读取 ADC 尚未使用的最新 PDO 快照并记录传输延时。
 * @param[in] start 进入通信处理时的 DWT 周期计数
 * @return 当前控制拍可用的指令地址，没有新帧时返回 NULL。
 * @note   ADC 优先级高于发布任务，返回的槽地址只在本拍使用。
 */
static inline const AxisRx *consume_frame(uint32_t start)
{
    const AxisRx *rx = NULL;
    uint32_t seq = published;

    if (seq != consumed)
    {
        __DMB();
        const NetworkFrame *frame = &frames[seq & 1];
        /* 无符号序号差大于 1 说明有已发布的指令未被控制环消费。 */
        if (seq - consumed != 1)
        {
            axis_net_error(BUS_DATA);
        }
        consumed = seq;
        rx = &frame->rx;
        maximum(&axis_bus.peak_latch_delay, start - frame->latched);
        maximum(&axis_bus.peak_rx_delay, start - frame->received);
        axis_bus.consumed_rx_cycle = frame->received;
        ++axis_bus.valid_frames;
    }
    return rx;
}

/**
 * @brief 在 ADC 中断消费最新指令并推进总线驱动状态。
 * @details 更新 axis_command、PWM 门控、通信统计和故障状态。
 * @note 仅 ADC 更新状态机和运动参考。新命令第一次生效在锁存之后的 ADC 拍。
 */
void axis_net_sample(void)
{
    uint32_t start = DWT->CYCCNT;
    const AxisConfig *cfg = axis_config();
    const AxisRx *rx = consume_frame(start);
    AxisMeasurement fb = measure();
    uint16_t prior = drive.error;
    uint16_t error = external_error;
    external_error = 0;
    if (axis_esc_fault)
    {
        error = BUS_SPI;
    }
    else if (axis_bus.dc && axis_monitor.samples - last_sync_tick >= cfg->timeout_ticks)
    {
        error = BUS_SYNC;
        if (!prior)
        {
            ++axis_bus.lost_dc;
        }
    }
    else if (drive.output.enabled && !bsp_pwm_is_enable() && !fb.fault)
    {
        error = BUS_STOP;
    }
    /* 只有明确复位沿且底层已冷却才可解除本地锁存。传感器故障仍须工装 ACK。 */
    if (drive.state == DRIVE_FAULT && rx)
    {
        int reset_edge = (rx->control & 0x8fu) == 0x80u && !(drive.previous_control & 0x80u);
        if (reset_edge && !error && !fb.fault && !axis_guard.local)
        {
            axis_supervisor_ack(0);
        }
    }
    if (axis_supervisor_code())
    {
        error = axis_supervisor_code();
    }
    if (axis_guard.stopping && drive.output.enabled && !fb.fault && !error)
    {
        if (drive.state != DRIVE_QUICK)
        {
            drive.state = DRIVE_QUICK;
            drive.stop_ticks = 0;
            drive.output = (AxisCommand){.mode = AXIS_SPEED,
                                         .enabled = 1,
                                         .rpm = fb.rpm,
                                         .torque_cap_nm = drive.target.torque_cap_nm};
        }
        drive.controlled = axis_guard.stopping == PROTECT_STOP;
    }
    axis_link_step(&drive, cfg, fb, rx, error, axis_limits[0], axis_limits[1]);
    if (axis_guard.stopping && !drive.output.enabled)
    {
        axis_guard.stopping = 0;
        axis_drive_fault(&drive, axis_supervisor_code());
    }
    axis_command = drive.output;
    if (drive.output.enabled)
    {
        if (!bsp_pwm_is_enable())
        {
            bsp_pwm_switch_on();
        }
        if (!bsp_pwm_is_enable())
        {
            axis_drive_fault(&drive, axis_guard.verified ? BUS_SENSOR : BUS_CONFIG);
            axis_command = drive.output;
        }
        else if (rx)
        {
            ++axis_bus.commands;
        }
    }
    else if (bsp_pwm_is_enable())
    {
        bsp_pwm_switch_off();
    }
    if (!prior && drive.error)
    {
        if (drive.error == BUS_TIMEOUT)
        {
            ++axis_bus.timeouts;
        }
        axis_supervisor_link(drive.error);
    }
    if (prior && !drive.error)
    {
        axis_supervisor_link(0);
    }
    axis_bus.drive_state = drive.state;
    axis_bus.timed_out = drive.error == BUS_TIMEOUT;
    axis_bus.running = drive.output.enabled;
    axis_bus.age_ticks = drive.age;
    axis_bus.reference_deg = drive.output.degrees;
    maximum(&axis_bus.peak_transport, DWT->CYCCNT - start);
}
