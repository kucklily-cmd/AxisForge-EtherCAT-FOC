/**
 * @file axis_link.c
 * @brief CiA 402 驱动状态机、指令整形与过程数据映射。
 */
#include "axis_link.h"
#include <math.h>
#include <stddef.h>

/**
 * @brief 将两个小端序的 16 位字合成有符号数。
 * @param[in] words 低字和高字
 * @return 返回有符号 32 位整数。
 * @note STM32 与 ESC 均为小端。先按无符号拼接，避免负数高字左移溢出。
 */
static int32_t signed_pair(const uint16_t *words)
{
    uint32_t bits = words[0] | ((uint32_t)words[1] << 16);
    return bits > INT32_MAX ? -1 - (int32_t)~bits : (int32_t)bits;
}

/**
 * @brief 根据映射类型解析主站下发的过程数据。
 * @param[in] words 接收字数组
 * @param[in] mapping 布局编号
 * @return 返回解包后的 AxisRx。
 */
AxisRx axis_unpack(const uint16_t *words, unsigned mapping)
{
    AxisRx rx = {0};
    rx.control = words[0];
    if (mapping == LINK_SPEED)
    {
        rx.mode = LINK_CSV;
        rx.velocity = signed_pair(words + 1);
    }
    else
    {
        rx.position = signed_pair(words + 1);
        rx.mode = LINK_CSP;
        if (mapping == LINK_MIXED || mapping == LINK_DEBUG)
        {
            rx.velocity = signed_pair(words + 3);
            rx.mode = (int8_t)(words[5] & 0xffu);
            rx.torque = (int16_t)words[6];
            rx.position_offset = signed_pair(words + 7);
            rx.velocity_offset = signed_pair(words + 9);
            rx.torque_offset = (int16_t)words[11];
            if (mapping == LINK_DEBUG)
            {
                rx.sequence = words[12];
            }
        }
    }
    return rx;
}

/**
 * @brief 按映射布局组织从站反馈。
 * @param[out] words 过程数据字数组
 * @param[in] mapping 布局编号
 * @param[in] tx 反馈快照
 * @details 按字写入 words，保留协议规定的字段顺序。
 */
void axis_pack(uint16_t *words, unsigned mapping, AxisTx tx)
{
    uint32_t first = (uint32_t)(mapping == LINK_SPEED ? tx.velocity : tx.position);
    words[0] = tx.status;
    words[1] = (uint16_t)first;
    words[2] = (uint16_t)(first >> 16);
    if (mapping == LINK_MIXED || mapping == LINK_DEBUG)
    {
        words[3] = (uint16_t)tx.velocity;
        words[4] = (uint16_t)((uint32_t)tx.velocity >> 16);
        words[5] = (uint8_t)tx.mode;
        words[6] = (uint16_t)tx.torque;
        words[7] = tx.error;
        words[8] = (uint16_t)tx.following;
        words[9] = (uint16_t)((uint32_t)tx.following >> 16);
        words[10] = tx.flags;
        if (mapping == LINK_DEBUG)
        {
            words[11] = tx.sequence;
            words[12] = (uint16_t)tx.cycles;
            words[13] = (uint16_t)(tx.cycles >> 16);
            words[14] = (uint16_t)tx.iq_ma;
        }
    }
}

/**
 * @brief 检查指令方向与位置限位并换算为控制单位。
 * @param[in] rx 目标
 * @param[in] cfg 配置
 * @param[in] minimum 下限（万分之一度）
 * @param[in] maximum 上限（万分之一度）
 * @param[in] actual 线上位置值
 * @param[out] cmd 内部控制指令
 * @return 通过 cmd 返回指令，返回 1 表示通过，0 表示限位，-1 表示配置或模式无效。
 * @note 位置沿用电机轴万分之一度，速度 rpm，转矩为额定转矩的千分比。
 */
int axis_translate(AxisRx rx, const AxisConfig *cfg, int32_t minimum, int32_t maximum, int32_t actual,
                   AxisCommand *cmd)
{
    *cmd = (AxisCommand){0};
    int positive, negative;
    /* 先扩展到 64 位再叠加偏置，防止带符号加法在限位判断之前溢出。 */
    int64_t position = (int64_t)rx.position + rx.position_offset;
    int64_t velocity = (int64_t)rx.velocity + rx.velocity_offset;
    int torque = (int)rx.torque + rx.torque_offset;
    if (rx.mode != LINK_CST && rx.torque_offset && !cfg->torque_per_unit)
    {
        return -1;
    }
    cmd->bias_nm = rx.torque_offset * cfg->torque_per_unit;
    switch (rx.mode)
    {
        case LINK_CSP:
            if (position < minimum || position > maximum)
            {
                return 0;
            }
            cmd->mode = AXIS_POSITION;
            cmd->degrees = (float)position * 0.0001f - cfg->p.home_deg;
            cmd->bias_rpm = (float)rx.velocity_offset;
            positive = position > actual;
            negative = position < actual;
            break;
        case LINK_CSV:
            cmd->mode = AXIS_SPEED;
            cmd->rpm = (float)velocity;
            positive = velocity > 0;
            negative = velocity < 0;
            break;
        case LINK_CST:
            if (cfg->torque_per_unit <= 0)
            {
                return -1;
            }
            cmd->mode = AXIS_TORQUE;
            cmd->bias_nm = 0;
            cmd->torque_nm = torque * cfg->torque_per_unit;
            positive = torque > 0;
            negative = torque < 0;
            break;
        default:
            return -1;
    }
    return minimum < maximum && !(actual >= maximum && positive) && !(actual <= minimum && negative);
}

/**
 * @brief 在相邻 CSP 目标之间推进一拍线性插值。
 * @param[in,out] ramp 插值状态
 * @param[in] measured 实测角度（°）
 * @param[in] target 目标角度（°）
 * @param[in] ticks 总拍数
 * @param[in] fresh 新目标
 * @return 返回本拍位置参考（°）并更新剩余拍数。
 * @note ADC 独占插值状态。提前到达的新点从当前参考续接，末拍精确落点，
 *       丢帧期间保持端点，绝不无限外推。
 */
float axis_ramp(AxisRamp *ramp, float measured, float target, uint16_t ticks, int fresh)
{
    if (!ramp->tracking || fresh)
    {
        ramp->origin = ramp->tracking ? ramp->reference : measured;
        ramp->target = target;
        ramp->remaining = ticks;
        ramp->tracking = 1;
    }
    if (ramp->remaining)
    {
        --ramp->remaining;
    }
    ramp->reference = ramp->remaining ? ramp->target + (ramp->origin - ramp->target) *
                                                           ((float)ramp->remaining / ticks)
                                      : ramp->target;
    return ramp->reference;
}

/**
 * @brief 按 32 位有符号范围饱和取整。
 * @param[in] value 待转换值
 * @return 返回整数，非有限值返回 0。
 * @note 单位转换先饱和再取整。INT32_MAX 在 float 中会向上舍入至 2^31。
 */
int32_t axis_i32(float value)
{
    if (!axis_finite(value))
    {
        return 0;
    }
    if (value >= 2147483648.0f)
    {
        return INT32_MAX;
    }
    if (value <= -2147483648.0f)
    {
        return INT32_MIN;
    }
    return (int32_t)(value + (value >= 0 ? 0.5f : -0.5f));
}

/**
 * @brief 按 16 位有符号范围饱和取整。
 * @param[in] value 待转换值
 * @return 返回整数，非有限值返回 0。
 */
int16_t axis_i16(float value)
{
    int32_t rounded = axis_i32(value);
    if (rounded > INT16_MAX)
    {
        return INT16_MAX;
    }
    if (rounded < INT16_MIN)
    {
        return INT16_MIN;
    }
    return (int16_t)rounded;
}

/**
 * @brief 叠加主站原点偏置并换算位置单位。
 * @param[in] cfg 偏置
 * @param[in] degrees 电机轴角度（°）
 * @return 返回以万分之一度计的位置，尚未取整。
 */
float axis_user_motor(const AxisConfig *cfg, float degrees)
{
    return (degrees + cfg->p.home_deg) * 10000.0f;
}

/**
 * @brief 组装 CiA 402 状态字并换算运动反馈。
 * @param[in] drive 驱动状态
 * @param[in] cfg 配置
 * @param[in] fb 本地测量快照
 * @return 返回待打包的 AxisTx。
 */
AxisTx axis_feedback_pdo(const AxisDrive *drive, const AxisConfig *cfg, AxisMeasurement fb)
{
    static const uint16_t status[] = {0, 0x40, 0x21, 0x23, 0x27, 0x07, 0x0f, 0x08};
    AxisTx tx = {0};
    tx.status = status[drive->state];
    if (drive->state != DRIVE_NOT_READY)
    {
        tx.status |= 0x200;
    }
    if (drive->output.enabled)
    {
        tx.status |= 0x10;
    }
    if (drive->limited)
    {
        tx.status |= 0x800;
    }
    if (drive->warning)
    {
        tx.status |= 0x80;
    }
    if (drive->state == DRIVE_ENABLED && !drive->halt && !drive->limited)
    {
        tx.status |= 0x1000;
    }
    tx.position = axis_i32(axis_user_motor(cfg, fb.degrees));
    tx.velocity = axis_i32(fb.rpm);
    tx.torque = cfg->torque_per_unit > 0 ? axis_i16(fb.iq * cfg->p.kt / cfg->torque_per_unit) : 0;
    tx.iq_ma = axis_i16(fb.iq * 1000);
    tx.mode = drive->rx.mode >= LINK_CSP && drive->rx.mode <= LINK_CST ? drive->rx.mode : 0;
    tx.following = axis_i32(drive->following_deg * 10000);
    tx.error = drive->error;
    tx.flags = fb.calibrated | (fb.homed << 1) | ((cfg->torque_per_unit > 0) << 2) | (drive->halt << 3);
    tx.sequence = drive->rx.sequence;
    return tx;
}

/**
 * @brief 检查是否允许主站取得控制权。
 * @param[in] state 从站状态
 * @param[in] outputs 输出更新状态
 * @param[in] dc 是否使用分布式时钟
 * @param[in] require_dc 同步配置
 * @param[in] event_irq 运行与事件条件
 * @param[in] cycle_ns 同步周期（ns）
 * @param[in] nominal_us 配置周期（μs）
 * @return 会话条件及周期匹配时返回 1，否则返回 0。
 * @note 支持 SM2 事件和 DC SYNC0。禁止靠重复读取过程 RAM 刷新看门狗。
 */
int axis_session_allowed(int state, int outputs, int dc, int require_dc, int event_irq,
                         uint32_t cycle_ns, uint32_t nominal_us)
{
    /* 只有 OP 态且过程输出与事件中断都已开启，才允许刷新指令。 */
    if (state != 8 || !outputs || !event_irq)
    {
        return 0;
    }
    if (dc)
    {
        return cycle_ns == nominal_us * 1000u;
    }
    return !require_dc;
}

/**
 * @brief 统计连续周期偏差超限次数。
 * @param[in] period 周期
 * @param[in] nominal 标称周期
 * @param[in] tolerance 允许的周期偏差
 * @param[in,out] consecutive 连续超差次数
 * @return 更新 consecutive，连续三次超限返回 1，否则返回 0。
 */
int axis_sync_check(uint32_t period, uint32_t nominal, uint32_t tolerance, uint8_t *consecutive)
{
    uint32_t error = period < nominal ? nominal - period : period - nominal;
    if (error > tolerance)
    {
        if (*consecutive < 3)
        {
            ++*consecutive;
        }
    }
    else
    {
        *consecutive = 0;
    }
    return *consecutive >= 3;
}

/**
 * @brief 清空运动指令并离开使能状态。
 * @param[in,out] d 驱动状态
 * @param[in] next 下一状态
 * @details 更新状态机并清除斜坡、跟随误差和停机计数。
 */
static void disable(AxisDrive *d, DriveState next)
{
    d->output = d->target = (AxisCommand){0};
    d->state = next;
    d->ramp.tracking = d->halt = d->limited = d->controlled = 0;
    d->over_torque_ticks = d->following_ticks = d->stop_ticks = 0;
    d->following_deg = 0;
}

/**
 * @brief 锁存本次故障并进入故障反应阶段。
 * @param[in,out] d 驱动状态
 * @param[in] error 故障码
 * @details 首次故障撤销输出并记录原因，已有故障保持原码。
 */
void axis_drive_fault(AxisDrive *d, uint16_t error)
{
    if (d->error)
    {
        return;
    }
    d->error = error;
    disable(d, DRIVE_REACTION);
}

/**
 * @brief 按控制字和复位边沿推进 CiA 402 状态机。
 * @param[in,out] d 驱动状态
 * @param[in] word 控制字
 * @param[in] fb 当前反馈
 * @details 更新驱动状态和使能、暂停或快速停机指令。
 * @note 每个新过程映像最多推进一次状态。0x000F 不能跳过 Shutdown。
 *       切模式必须先撤使能，故障确认必须是 bit7 上升沿且不能同时使能。
 */
static void transition(AxisDrive *d, uint16_t word, AxisMeasurement fb)
{
    const unsigned command = word & 0x8f;
    int rising = (word & 128) && !(d->previous_control & 128);
    d->previous_control = word;
    if (d->state == DRIVE_FAULT)
    {
        if (rising && !fb.fault && !(word & 0x0f))
        {
            d->error = 0;
            disable(d, DRIVE_DISABLED);
        }
        return;
    }
    if (!(word & 2) || (word & 128))
    {
        disable(d, DRIVE_DISABLED);
        return;
    }
    if (d->state == DRIVE_QUICK)
    {
        return;
    }
    if (!(word & 4))
    {
        if (d->state == DRIVE_ENABLED)
        {
            d->state = DRIVE_QUICK;
            d->stop_ticks = 0;
            d->output = (AxisCommand){.mode = AXIS_SPEED,
                                      .enabled = 1,
                                      .rpm = fb.rpm,
                                      .torque_cap_nm = d->target.torque_cap_nm};
        }
        else
        {
            disable(d, DRIVE_DISABLED);
        }
        return;
    }
    if ((word & 0x87) == 6)
    {
        disable(d, DRIVE_READY);
        return;
    }
    if (command == 7)
    {
        if (d->state >= DRIVE_READY)
        {
            disable(d, DRIVE_ON);
        }
        return;
    }
    if (command != 15 || d->state == DRIVE_DISABLED)
    {
        return;
    }
    if (d->state == DRIVE_READY)
    {
        d->state = DRIVE_ON;
        return;
    }
    if (d->state == DRIVE_ON)
    {
        d->state = DRIVE_ENABLED;
        d->output.enabled = 1;
        d->output.degrees = fb.degrees;
        d->output.rpm = 0;
    }
    d->halt = (word & 0x100) != 0;
}

/**
 * @brief 在一拍内按变化率向目标逼近。
 * @param[in] value 当前值
 * @param[in] target 目标
 * @param[in] rate 每秒允许变化量
 * @return 返回不越过目标的下一拍值。
 */
static float approach(float value, float target, float rate)
{
    float step = rate * (1.0f / AXIS_HZ);
    if (target > value + step)
    {
        return value + step;
    }
    if (target < value - step)
    {
        return value - step;
    }
    return target;
}

/**
 * @brief 裁剪运动目标并记录限幅事件。
 * @param[in] value 输入
 * @param[in] limit 幅值上限
 * @param[in,out] d 驱动状态
 * @return 返回限幅值，裁剪时置 limited 标志。
 */
static float clamp(float value, float limit, AxisDrive *d)
{
    if (fabsf(value) <= limit)
    {
        return value;
    }
    d->limited = 1;
    return value > 0 ? limit : -limit;
}

/**
 * @brief  根据已校验的目标推进一拍插值、减速与转矩斜坡。
 * @param[in,out] d 驱动状态和本拍参考
 * @param[in] cfg 当前生效配置
 * @param[in] fb 反馈快照，暂停时从当前转速开始减速
 * @param[in] fresh 收到新目标时重建插值段
 * @param[in] entering 本拍新使能
 * @param[in] was_halted 前一拍是否暂停
 */
static inline void shape_output(AxisDrive *d, const AxisConfig *cfg, const AxisMeasurement *fb,
                                int fresh, int entering, int was_halted)
{
    const AxisParams *p = &cfg->p;
    /* Halt 保持使能，CSP/CSV 以速度斜坡趋零，CST 退至零转矩。 */
    AxisCommand *out = &d->output;
    out->mode = d->target.mode;
    if (entering && out->mode == AXIS_SPEED)
    {
        out->rpm = fb->rpm;
    }
    out->torque_cap_nm = d->target.torque_cap_nm;
    if (d->halt && out->mode == AXIS_POSITION)
    {
        if (!was_halted)
        {
            out->rpm = fb->rpm;
        }
        out->mode = AXIS_SPEED;
        d->ramp.tracking = 0;
        d->following_deg = 0;
        d->following_ticks = 0;
    }
    if (out->mode == AXIS_POSITION)
    {
        if (!fb->homed)
        {
            axis_drive_fault(d, BUS_POSITION);
            return;
        }
        out->degrees = axis_ramp(&d->ramp, fb->degrees, d->target.degrees,
                                 p->interpolate ? cfg->cycle_ticks : 1, fresh);
        out->rpm = 0;
        d->following_deg = out->degrees - fb->degrees;
        if (fabsf(d->following_deg) > p->follow_deg)
        {
            if (++d->following_ticks >= p->following_ms * (AXIS_HZ / 1000))
            {
                axis_drive_fault(d, BUS_FOLLOW);
            }
        }
        else
        {
            d->following_ticks = 0;
        }
    }
    else if (out->mode == AXIS_SPEED)
    {
        float target = d->halt ? 0 : d->target.rpm;
        if (target * out->rpm < 0)
        {
            target = 0;
        }
        float slew_rpm = fabsf(target) > fabsf(out->rpm) ? p->accel : p->decel;
        out->rpm = approach(out->rpm, target, slew_rpm);
    }
    if (!out->enabled)
    {
        return;
    }
    out->bias_rpm = approach(out->bias_rpm, d->halt ? 0 : d->target.bias_rpm, p->accel);
    float slew = cfg->torque_per_unit * p->torque_slew;
    out->bias_nm = approach(out->bias_nm, d->halt ? 0 : d->target.bias_nm, slew);
    out->torque_nm = approach(out->torque_nm, d->halt ? 0 : d->target.torque_nm, slew);
}

/**
 * @brief 执行一拍通信保护、状态转换和运动目标整形。
 * @param[in,out] d 状态
 * @param[in] cfg 配置
 * @param[in] fb 反馈
 * @param[in] fresh 新指令，无新帧时为 NULL
 * @param[in] transport_error 通信错误
 * @param[in] low 位置下限
 * @param[in] high 位置限位
 * @details 更新驱动状态和本拍输出 d->output。
 * @note 20 kHz 只消费已经锁存的新快照。超时与故障不依赖主站下一次中断。
 */
void axis_link_step(AxisDrive *d, const AxisConfig *cfg, AxisMeasurement fb, const AxisRx *fresh,
                    uint16_t transport_error, int32_t low, int32_t high)
{
    const AxisParams *p = &cfg->p;
    if (d->state == DRIVE_REACTION)
    {
        d->state = DRIVE_FAULT;
    }
    if (d->state == DRIVE_NOT_READY)
    {
        d->state = DRIVE_DISABLED;
    }
    if (fresh)
    {
        d->age = 0;
    }
    else if (d->age < cfg->timeout_ticks)
    {
        ++d->age;
    }
    d->warning = d->age > cfg->cycle_ticks;
    if (!transport_error && d->age >= cfg->timeout_ticks)
    {
        transport_error = BUS_TIMEOUT;
    }
    if (transport_error || fb.fault)
    {
        axis_drive_fault(d, transport_error ? transport_error : fb.fault);
        if (fresh)
        {
            d->previous_control = fresh->control;
        }
        return;
    }
    int entering = !d->output.enabled;
    int was_halted = d->halt;
    if (fresh)
    {
        transition(d, fresh->control, fb);
        d->rx = *fresh;
    }
    if (!d->output.enabled)
    {
        return;
    }
    if (!fb.calibrated)
    {
        axis_drive_fault(d, BUS_CONFIG);
        return;
    }
    if (fabsf(fb.rpm) > p->encoder.overspeed)
    {
        axis_drive_fault(d, BUS_SPEED);
        return;
    }
    /* 反馈超限连续 5 ms 才锁存，避免单点采样噪声误报。快速过流另由本地保护处理。 */
    float rated = cfg->torque_per_unit * p->torque_limit;
    if (rated > 0 && fabsf(fb.iq * p->kt) > 1.2f * rated)
    {
        if (++d->over_torque_ticks >= AXIS_HZ / 200)
        {
            axis_drive_fault(d, BUS_TORQUE);
            return;
        }
    }
    else
    {
        d->over_torque_ticks = 0;
    }
    if (d->state == DRIVE_QUICK)
    {
        d->output.rpm = approach(d->output.rpm, 0, d->controlled ? p->decel : p->quick_decel);
        if (!d->output.rpm && fabsf(fb.rpm) < 2)
        {
            disable(d, DRIVE_DISABLED);
        }
        else if (++d->stop_ticks >= p->stop_ms * (AXIS_HZ / 1000))
        {
            axis_drive_fault(d, BUS_STOP);
        }
        return;
    }

    int32_t actual = axis_i32(axis_user_motor(cfg, fb.degrees));
    if (fresh)
    {
        AxisCommand target;
        int ok = axis_translate(*fresh, cfg, low, high, actual, &target);
        if (ok <= 0)
        {
            axis_drive_fault(d, ok ? BUS_CONFIG : BUS_POSITION);
            return;
        }
        if (!entering && d->target.mode != target.mode)
        {
            axis_drive_fault(d, BUS_DATA);
            return;
        }
        if (target.mode == AXIS_POSITION && !d->halt)
        {
            /* 首次使能或暂停恢复时以实测位置为基准，正常跟踪时只比较相邻目标。 */
            int restarting = entering || was_halted;
            float origin = restarting ? fb.degrees : d->last_target;
            float delta = target.degrees - origin;
            if (!fb.homed || fabsf(delta) > (restarting ? p->enable_deg : p->step_deg))
            {
                axis_drive_fault(d, BUS_POSITION);
                return;
            }
            d->last_target = target.degrees;
        }
        d->limited = 0;
        target.rpm = clamp(target.rpm, p->max_rpm, d);
        target.bias_rpm = clamp(target.bias_rpm, p->max_rpm, d);
        float torque_cap = cfg->iq_limit * p->kt;
        float rated_cap = cfg->torque_per_unit * p->torque_limit;
        if (rated_cap > 0 && rated_cap < torque_cap)
        {
            torque_cap = rated_cap;
        }
        target.torque_cap_nm = torque_cap;
        target.torque_nm = clamp(target.torque_nm, torque_cap, d);
        target.bias_nm = clamp(target.bias_nm, torque_cap, d);
        d->target = target;
    }
    shape_output(d, cfg, &fb, fresh != NULL, entering, was_halted);
    if (!d->output.enabled)
    {
        return;
    }

    /* 插值期间即使没有新帧，也要检查运动方向，阻止继续向越限侧运动。 */
    const AxisCommand *out = &d->output;
    if (actual >= high && (out->rpm > 0 || out->torque_nm > 0 || out->bias_rpm > 0 || out->bias_nm > 0))
    {
        axis_drive_fault(d, BUS_POSITION);
    }
    else if (actual <= low &&
             (out->rpm < 0 || out->torque_nm < 0 || out->bias_rpm < 0 || out->bias_nm < 0))
    {
        axis_drive_fault(d, BUS_POSITION);
    }
}
