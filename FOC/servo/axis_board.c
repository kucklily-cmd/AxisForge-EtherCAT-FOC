/**
 * @file axis_board.c
 * @brief 板级伺服调度与参数管理。
 */
#include "axis_board.h"
#include "axis_store.h"
#include "axis_supervisor.h"
#include "axis_calibration.h"
#include <stddef.h>
#include "bsp.h"
#include <math.h>
#include <string.h>

#if PWM_FREQUENCY != AXIS_HZ || AXIS_COUNTS != MT6701_COUNTER_MAX
#error Servo configuration must match TIM1 and the encoder
#endif
#if USER_MOTOR != AXIS_D2208 && USER_MOTOR != AXIS_D4006
#error Define a supported motor profile
#endif
#define PROFILE                                                                                        \
    ((AXIS_SCHEMA << 24) | (USER_MOTOR << 16) | (USER_HW_VERSION_MAIN << 8) | USER_HW_VERSION_SUB1)
volatile uint8_t axis_remote;
volatile uint32_t axis_irq_start;
volatile AxisMailbox axis_mailbox;
volatile AxisMonitor axis_monitor;
volatile AxisCommand axis_command;
static AxisState servo;
/* 主循环编辑 draft，控制中断只读 active 指向的配置，另一份用于准备下一次切换。 */
static AxisParams draft;
static AxisConfig banks[2];
static AxisConfig *volatile active;
static volatile uint8_t saving;
volatile AxisTrace axis_trace = {0, 1, 0, 0};
volatile AxisTraceRow axis_records[AXIS_TRACE_N];
volatile AxisSenseMonitor axis_sense;
static SenseWindow window;
/* collecting 仅覆盖中断采集阶段，busy 还覆盖主循环校验与提交结果的阶段。 */
static volatile uint8_t collecting;
static uint32_t cal_start;
static uint16_t cal_id;
static float cal_reference;
static AxisHistory bus_lp, bus_notch;
static uint32_t filter_revision;

volatile uint8_t axis_esc_fault;
static EncoderCalibration calibration;
/* 依次表示需要重建位置基准、等待前台拟合、等待确认拟合结果。 */
static volatile uint8_t reset_geometry, fit_pending, review_pending;
static uint32_t revision;

/**
 * @brief 按当前版本、旧版前缀的顺序恢复参数。
 * @param[out] params 待填充的参数副本
 * @return 当前版本返回 1，旧版返回 4、3 或 2，无有效记录返回 0。
 * @note 版本 2 的字段为新版完整前缀，仅在电机和板号一致、CRC 正确时迁移。
 */
static int load_params(AxisParams *params)
{
    if (axis_store_load(params, sizeof(*params), PROFILE))
    {
        return 1;
    }
    axis_defaults(params, USER_MOTOR);
    if (axis_store_load(params, offsetof(AxisParams, ntc), (PROFILE & 0xffffffu) | (4u << 24)))
    {
        return 4;
    }
    if (axis_store_load(params, offsetof(AxisParams, cycle_us), (PROFILE & 0xffffffu) | (3u << 24)))
    {
        return 3;
    }
    if (axis_store_load(params, offsetof(AxisParams, encoder), (PROFILE & 0xffffffu) | (2u << 24)))
    {
        if (params->max_rpm > params->encoder.overspeed)
        {
            params->encoder.overspeed = params->max_rpm;
        }
        return 2;
    }
    return 0;
}

/**
 * @brief 初始化周期计数、保护、通信和控制参数。
 * @note 建立首份生效配置，存储记录无效时使用电机默认值。
 */
void axis_board_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    active = &banks[0];

    axis_supervisor_init();
    axis_net_init();

    axis_sense = (AxisSenseMonitor){0};
    collecting = 0;
    filter_revision = 0;
    servo = (AxisState){0};
    calibration = (EncoderCalibration){0};
    axis_monitor = (AxisMonitor){0};
    review_pending = reset_geometry = fit_pending = revision = 0;

    int loaded = load_params(&draft);
    if (loaded && axis_prepare(active, &draft, USER_MOTOR) == AXIS_OK)
    {
        axis_monitor.loaded_at_boot = loaded;
    }
    else
    {
        axis_monitor.storage_warning = 1;
        axis_defaults(&draft, USER_MOTOR);
        if (axis_prepare(active, &draft, USER_MOTOR) != AXIS_OK)
        {
            Error_Handler();
        }
    }
    axis_monitor.revision = 1;
}

/**
 * @brief 取得控制中断当前使用的配置。
 * @return 返回只读指针，配置切换后应重新获取。
 */
const AxisConfig *axis_config(void)
{
    return active;
}

/**
 * @brief 检查编码器反馈能否用于使能。
 * @return 测速窗口已满、反馈正常且满足锁相要求时返回 1。
 */
static int healthy(void)
{
    return servo.encoder.initialized && servo.encoder.status == ENC_OK &&
           servo.encoder.window_length == ENC_WINDOW && !reset_geometry &&
           (!active->p.pll_on || servo.encoder.locked);
}

/**
 * @brief 综合控制权、保护、标定和反馈状态判断能否开通。
 * @return 允许开通返回 1，否则返回 0，不直接操作 PWM。
 */
int axis_pwm_allowed(void)
{
    /* 总线初始化后只允许 OP 请求或受工装联锁约束的标定开通功率级。 */
    if (!axis_supervisor_permit())
    {
        return 0;
    }
    if (axis_bus.al_state && !axis_monitor.calibrating && !(axis_remote && axis_bus.al_state == 8))
    {
        return 0;
    }
    if (axis_remote && !axis_command.enabled)
    {
        return 0;
    }

    /* 仅采样构建、写 Flash 或故障期间均禁止开通。 */
    if (AXIS_SENSE_ONLY || saving || axis_monitor.fault || axis_esc_fault)
    {
        return 0;
    }
    if (axis_sense.busy || !axis_sense.zero_valid || !healthy())
    {
        return 0;
    }
    if (fit_pending || review_pending)
    {
        return 0;
    }

    if (axis_monitor.calibrating)
    {
        return 1;
    }
    if (!active->p.encoder.calibrated)
    {
        return 0;
    }
    return axis_command.mode != AXIS_POSITION || servo.encoder.homed;
}

/**
 * @brief 检查软件使能标志和 TIM1 相输出位。
 * @return 两者均已关闭时返回 1。
 */
static int stopped(void)
{
    /* 判断停机时排除持续触发 ADC 的 CH4。 */
    return !bsp_pwm_is_enable() && !(TIM1->CCER & AXIS_PHASES);
}

/**
 * @brief 在 ADC 中断内换算采样、执行快速保护并累积标定数据。
 * @param[in] raw 三相电流和母线电压的 ADC 码
 * @note 更新 axis_sense，收满一窗后通知主循环。
 * @note 采集期间只有 ADC 中断写窗口，收满后先完成内存写入，再清 collecting 交给主循环。
 */
void axis_adc_frame(const uint16_t raw[4])
{
    const AxisConfig *cfg = active;
    const AxisParams *p = &cfg->p;
    if (filter_revision != axis_monitor.revision)
    {
        bus_lp.ready = bus_notch.ready = 0;
        filter_revision = axis_monitor.revision;
    }
    for (unsigned i = 0; i < 4; ++i)
    {
        axis_sense.raw[i] = raw[i];
    }
    if (raw[0] == 0 || raw[1] == 0 || raw[2] == 0 || raw[0] >= 4095 || raw[1] >= 4095 || raw[2] >= 4095)
    {
        ++axis_sense.clipped;
    }
    /* 板级电流采样极性为负，按零偏减原始码换算，三相分别应用增益。 */
    axis_sense.amps[0] = (axis_sense.zero[0] - raw[0]) * I_SCALE * p->ia_gain;
    axis_sense.amps[1] = (axis_sense.zero[1] - raw[1]) * I_SCALE * p->ib_gain;
    axis_sense.amps[2] = (axis_sense.zero[2] - raw[2]) * I_SCALE * p->ic_gain;
    if (raw[3] && raw[3] < 4095)
    {
        float v = raw[3] * U_SCALE * p->bus_gain;
        axis_sense.bus_raw_v = v;
        if (p->bus_notch_hz)
        {
            v = sense_filter(&cfg->filters.bus_notch, &bus_notch, v);
        }
        if (p->bus_lp_hz)
        {
            v = sense_filter(&cfg->filters.bus_lp, &bus_lp, v);
        }
        axis_sense.bus_v = v;
        axis_sense.bus_valid = 1;
    }
    else
    {
        ++axis_sense.lost_bus;
        axis_sense.bus_valid = 0;
        axis_sense.bus_raw_v = axis_sense.bus_v = NAN;
        bus_lp.ready = bus_notch.ready = 0;
    }
    axis_supervisor_fast();
    if (collecting)
    {
        sense_push(&window, raw);
        if (window.n == SENSE_FRAMES)
        {
            __DMB();
            collecting = 0;
        }
    }
}

/**
 * @brief 在停机状态下提交一次异步采样标定。
 * @param[in] id 零偏用 0，增益用 500～503
 * @param[in] ref 工装参考电流（A）或电压（V）
 * @return 返回受理结果，AXIS_OK 仅表示开始采集。
 * @note 零偏标定要求三相无电流。窗口稳定性检查无法区分恒定电流和传感器偏置。
 */
static AxisResult start_window(uint16_t id, float ref)
{
    if (id && (id < 500 || id > 503))
    {
        return AXIS_UNKNOWN_ID;
    }
    if (id && (!axis_finite(ref) || (id == 503 ? ref < 1 : fabsf(ref) < 0.05f)))
    {
        return AXIS_REFERENCE;
    }
    if (id && id != 503 && !axis_sense.zero_valid)
    {
        return AXIS_REFERENCE;
    }
    memset(&window, 0, sizeof(window));
    cal_id = id;
    cal_reference = ref;
    cal_start = HAL_GetTick();
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (axis_remote || !stopped())
    {
        __set_PRIMASK(mask);
        return AXIS_BUSY;
    }
    /* 重做零偏立即撤销旧资格，保留旧数值供排查。超时和取消也必须重新采样。 */
    if (!id)
    {
        axis_sense.zero_valid = 0;
    }
    axis_sense.gain = 0;
    axis_sense.busy = 1;
    axis_sense.result = AXIS_BUSY;
    __DMB();
    collecting = 1;
    __set_PRIMASK(mask);
    return AXIS_OK;
}

/**
 * @brief 计算零偏或增益。
 * @return 返回标定结果，零偏直接生效，增益只写入草稿。
 */
static AxisResult finish_window(void)
{
    if (axis_remote || !stopped())
    {
        return AXIS_BUSY;
    }
    float mean[4], sigma[4];
    unsigned ch = cal_id ? cal_id - 500u : 0;
    /* 零偏标定同时检查三相（掩码 0x07），增益标定只检查工装施加参考量的通道。 */
    const unsigned channels = cal_id ? 1u << ch : 0x07u;
    int stable = sense_stats(&window, mean, sigma, channels);
    for (unsigned i = 0; i < 4; ++i)
    {
        axis_sense.mean[i] = mean[i];
        axis_sense.sigma[i] = sigma[i];
    }
    if (!stable)
    {
        return AXIS_UNSTABLE;
    }
    if (!cal_id)
    {
        for (unsigned i = 0; i < 3; ++i)
        {
            if (fabsf(mean[i] - 2048.0f) > active->p.protect.zero_tol)
            {
                axis_sense.zero_valid = 0;
                axis_supervisor_local(0xFF11, 0);
                return AXIS_REFERENCE;
            }
        }
        uint32_t mask = __get_PRIMASK();
        __disable_irq();
        for (unsigned i = 0; i < 3; ++i)
        {
            axis_sense.zero[i] = mean[i];
        }
        axis_sense.zero_valid = 1;
        ++axis_monitor.revision;
        __set_PRIMASK(mask);
        return AXIS_OK;
    }
    /* 母线没有电流零偏项。先用标称比例换算，再以参考量除以它，避免重复乘入旧增益。 */
    float nominal, min_signal;
    if (ch == 3)
    {
        nominal = mean[ch] * U_SCALE;
        min_signal = 1.0f;
    }
    else
    {
        nominal = (axis_sense.zero[ch] - mean[ch]) * I_SCALE;
        min_signal = 32 * I_SCALE;
    }
    float gain;
    if (!sense_gain(cal_reference, nominal, min_signal, &gain))
    {
        return AXIS_REFERENCE;
    }
    axis_sense.gain = gain;
    return axis_set(&draft, cal_id, gain);
}

/**
 * @brief 检查采样进度、控制权变化与超时。
 * @note 结束时填写 result 并清除 busy，成功与否另查结果。
 */
static void service_window(void)
{
    if (!axis_sense.busy)
    {
        return;
    }
    if (collecting && HAL_GetTick() - cal_start < 100u && !axis_remote)
    {
        return;
    }
    if (collecting)
    {
        collecting = 0;
        axis_sense.result = axis_remote ? AXIS_BUSY : AXIS_TIMEOUT;
    }
    else
    {
        __DMB();
        axis_sense.result = finish_window();
    }
    /* 无论成功、超时还是控制权变化，本次请求均已结束。 */
    axis_sense.busy = 0;
}

/**
 * @brief 撤销受编码器几何参数变化影响的标定。
 * @param[in,out] params 编码器参数草稿
 * @note 清除标定有效位和相关零点、误差记录。
 */
static void invalidate(EncoderParams *params)
{
    params->calibrated = params->index_valid = params->motor_valid = 0;
    params->motor_zero = params->joint_index = params->user_zero = 0;
    params->residual = params->repeat_error = params->electric_zero = 0;
}

/**
 * @brief 检查写权限并更新单项参数草稿。
 * @param[in] id 参数号
 * @param[in] value 新值
 * @return 返回写入结果，几何关系变化时撤销相关标定。
 */
static AxisResult stage_value(uint16_t id, float value)
{
    if (id == 600 || id == 601 || (id >= 605 && id <= 607) || (id >= 609 && id <= 613))
    {
        return AXIS_RANGE;
    }
    float old;
    if (axis_get(&draft, id, &old) != AXIS_OK)
    {
        return AXIS_UNKNOWN_ID;
    }
    AxisResult result = axis_set(&draft, id, value);
    if (result != AXIS_OK || old == value)
    {
        return result;
    }
    if (id == 602 || id == 614 || (id >= 700 && id <= 731))
    {
        invalidate(&draft.encoder);
    }
    if (id == 603 || id == 604)
    {
        draft.encoder.index_valid = 0;
        draft.encoder.user_zero = 0;
    }
    return AXIS_OK;
}

/**
 * @brief 处理本地工装的标定、置零、回零与故障确认。
 * @param[in] op 操作码
 * @param[in] key 工装确认值
 * @return 返回操作结果，启动标定后由 ADC 中断继续推进。
 * @note 工装命令要求停机、本地控制权和健康反馈。
 */
static AxisResult fixture(AxisOperation op, uint16_t key)
{
    if (key != AXIS_FIXTURE_KEY)
    {
        return AXIS_REFERENCE;
    }
    if (op != AXIS_ACK && memcmp(&draft.encoder, &active->p.encoder, sizeof(EncoderParams)))
    {
        return AXIS_BUSY;
    }
    if (op == AXIS_CAL_START && review_pending)
    {
        return AXIS_BUSY;
    }
    if (op == AXIS_CAL_START)
    {
        calibration_begin(&calibration);
    }
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    AxisResult result = AXIS_REFERENCE;
    if (axis_remote || !stopped() || saving)
    {
        result = AXIS_BUSY;
    }
    else if (healthy() && fabsf(servo.encoder.window_rpm) < 1 && !axis_esc_fault)
    {
        if (op == AXIS_ACK && axis_supervisor_ack(1))
        {
            axis_reconfigure(&servo);
            servo.encoder.trip = 0;
            servo.fault = axis_monitor.fault = 0;
            axis_command = (AxisCommand){0};
            result = AXIS_OK;
        }
        else if (!servo.fault && op == AXIS_CAL_START && active->p.encoder.cal_v > 0 &&
                 axis_sense.bus_valid && axis_sense.zero_valid && !AXIS_SENSE_ONLY)
        {
            axis_command = (AxisCommand){0};
            axis_monitor.calibrating = 1;
            servo.encoder.homed = 0;
            bsp_pwm_switch_on();
            if (bsp_pwm_is_enable())
            {
                result = AXIS_OK;
            }
            else
            {
                axis_monitor.calibrating = 0;
            }
        }
        else if (!servo.fault && active->p.encoder.calibrated)
        {
            float angle = servo.encoder.corrected_count * ENC_RAD;
            if (op == AXIS_MOTOR_ZERO)
            {
                draft.encoder.motor_zero = angle;
                draft.encoder.motor_valid = 1;
                result = AXIS_OK;
            }
            else if (op == AXIS_JOINT_ZERO)
            {
                draft.encoder.joint_index = angle;
                draft.encoder.index_valid = 1;
                draft.encoder.user_zero = 0;
                result = AXIS_OK;
            }
            else if (op == AXIS_HOME && encoder_home(&servo.encoder, &active->p.encoder))
            {
                servo.position_deg = axis_monitor.position = 0;
                axis_monitor.homed = 1;
                result = AXIS_OK;
            }
            else if (op == AXIS_USER_ZERO && servo.encoder.homed)
            {
                if (fabsf(servo.encoder.joint_rad) <= 10000)
                {
                    draft.encoder.user_zero = servo.encoder.joint_rad;
                    result = AXIS_OK;
                }
            }
        }
    }
    __set_PRIMASK(mask);
    if (op == AXIS_CAL_START && result != AXIS_OK)
    {
        calibration.stage = CAL_IDLE;
    }
    return result;
}

/**
 * @brief 在备用区准备配置，停机后切换生效指针。
 * @return 校验错误、AXIS_BUSY 或 AXIS_OK。
 */
static AxisResult apply_configuration(void)
{
    AxisConfig *next = (active == banks) ? &banks[1] : &banks[0];
    AxisResult result = axis_prepare(next, &draft, USER_MOTOR);
    if (result != AXIS_OK)
    {
        return result;
    }

    /* 先在备用区完成参数校验和系数计算，临界区内复查停机条件后再切换指针。 */
    const EncoderParams *a = &active->p.encoder, *b = &next->p.encoder;
    int lut_changed = memcmp(a->lut, b->lut, sizeof(a->lut));

    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (stopped() && !axis_remote)
    {
        if (a->poles != b->poles || a->direction != b->direction || a->index_valid != b->index_valid ||
            a->joint_index != b->joint_index || a->calibrated != b->calibrated ||
            a->electric_zero != b->electric_zero || a->ratio != b->ratio ||
            a->output_sign != b->output_sign || a->lut_on != b->lut_on || lut_changed)
        {
            reset_geometry = 1;
            axis_monitor.homed = axis_monitor.aligned = 0;
        }

        __DMB();

        if (memcmp(active->p.ntc, next->p.ntc, sizeof(active->p.ntc)) ||
            memcmp(&active->p.protect, &next->p.protect, sizeof(active->p.protect)))
        {
            axis_supervisor_reconfigure();
        }
        active = next;
        review_pending = 0;
        ++axis_monitor.revision;
    }
    else
    {
        result = AXIS_BUSY;
    }
    __set_PRIMASK(mask);
    return result;
}

/**
 * @brief 保存生效参数，写 Flash 期间用 saving 阻止开通。
 * @return AXIS_BUSY、AXIS_STORAGE 或 AXIS_OK。
 */
static AxisResult save_configuration(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();

    saving = !axis_remote && stopped() && !review_pending;
    __set_PRIMASK(mask);

    if (!saving)
    {
        return AXIS_BUSY;
    }
    int ok = axis_store_save(&active->p, sizeof(AxisParams), PROFILE);
    saving = 0;
    return ok ? AXIS_OK : AXIS_STORAGE;
}

/**
 * @brief 在主循环统一处理参数、标定与存储请求。
 * @param[in] op 操作码
 * @param[in] id 参数编号或工装确认值
 * @param[in,out] value 读操作输出生效值或草稿值，写操作或增益标定提供输入值
 * @return 返回 AxisResult，读操作通过 value 回填结果。
 */
AxisResult axis_parameter(AxisOperation op, uint16_t id, float *value)
{
    if (__get_IPSR())
    {
        return AXIS_CONTEXT;
    }
    if (op == AXIS_CAL_ABORT && axis_monitor.calibrating)
    {
        bsp_pwm_switch_off();
        return AXIS_OK;
    }

    if (axis_monitor.calibrating || fit_pending)
    {
        return AXIS_BUSY;
    }

    if (op == AXIS_CANCEL)
    {
        collecting = 0;
        axis_sense.result = AXIS_BUSY;
        axis_sense.busy = 0;
        return AXIS_OK;
    }
    if (axis_sense.busy)
    {
        return AXIS_BUSY;
    }

    switch (op)
    {
        case AXIS_CAL_START:
        case AXIS_MOTOR_ZERO:
        case AXIS_JOINT_ZERO:
        case AXIS_HOME:
        case AXIS_ACK:
        case AXIS_USER_ZERO:
            return fixture(op, id);
        case AXIS_CAL_CLEAR:
            if (!stopped() || axis_remote || id != AXIS_FIXTURE_KEY)
            {
                return AXIS_BUSY;
            }
            invalidate(&draft.encoder);
            return AXIS_OK;
        case AXIS_ZERO:
            return start_window(0, 0);
        case AXIS_GAIN:
            return id && value ? start_window(id, *value) : AXIS_REFERENCE;
        case AXIS_READ:
            return value ? axis_get(&active->p, id, value) : AXIS_RANGE;
        case AXIS_READ_DRAFT:
            return value ? axis_get(&draft, id, value) : AXIS_RANGE;
        case AXIS_WRITE:
            return value ? stage_value(id, *value) : AXIS_RANGE;
        case AXIS_DEFAULTS:
            axis_defaults(&draft, USER_MOTOR);
            return AXIS_OK;
        case AXIS_DISCARD:
            draft = active->p;
            review_pending = 0;
            return AXIS_OK;
        case AXIS_RELOAD:
        {
            AxisParams saved;
            if (!load_params(&saved))
            {
                return AXIS_STORAGE;
            }
            draft = saved;
            return AXIS_OK;
        }
        case AXIS_APPLY:
            return apply_configuration();
        case AXIS_SAVE:
            return save_configuration();
        default:
            return AXIS_BAD_OP;
    }
}

/**
 * @brief 在主循环推进温度监测、采样标定、编码器拟合和调试邮箱。
 * @note 更新各任务结果，邮箱处理完后清除请求。
 */
void axis_service(void)
{
    axis_supervisor_service();
    service_window();
    if (fit_pending)
    {
        __DMB();
        int ok = calibration_fit(&calibration, &draft.encoder);
        axis_monitor.cal_peak = calibration.peak;
        axis_monitor.cal_rms = calibration.rms;
        axis_monitor.cal_repeat = calibration.repeat;
        axis_monitor.inferred_poles = calibration.inferred_poles;
        if (!ok)
        {
            uint32_t mask = __get_PRIMASK();
            __disable_irq();
            servo.encoder.trip = ENC_QUALITY;
            servo.fault = axis_monitor.fault = 1;
            axis_monitor.trip = ENC_QUALITY;
            axis_supervisor_local(BUS_SENSOR, 0);
            __set_PRIMASK(mask);
        }
        review_pending = ok;
        fit_pending = 0;
    }
    /* 调试器最后写 request 发起请求，主循环写完结果才释放邮箱。 */
    uint32_t request = axis_mailbox.request;
    if (!request)
    {
        return;
    }
    float value = axis_mailbox.value;
    axis_mailbox.result = request <= AXIS_USER_ZERO
                              ? axis_parameter((AxisOperation)request, axis_mailbox.id, &value)
                              : AXIS_BAD_OP;
    axis_mailbox.value = value;
    __DMB();
    axis_mailbox.request = AXIS_IDLE;
}

/**
 * @brief 按录波模式和抽取间隔保存当前控制拍。
 * @param[in] spi_start 编码器读帧开始时的 DWT 计数
 * @note 更新录波缓冲区、已存行数和采集状态。
 * @note 1 立即辨识录波，2 等待闭环，3 外部拖动测角，4 等待控制环后记录三环。status 1 采集中，2 已完成，3 无效或中止，4 等待激活。
 */
static void trace_sample(uint32_t spi_start)
{
    static uint32_t step, skip, prior_cycle;
    static uint8_t mode, capture, control;
    if (axis_trace.request)
    {
        step = axis_trace.stride;
        mode = servo.last_mode;
        skip = 0;
        axis_trace.count = 0;
        const uint32_t request = axis_trace.request;
        capture = request == 3;
        control = request == 4;
        uint32_t max_stride = capture ? 2000u : control ? 200u : 20u;
        axis_trace.status =
            (step && step <= max_stride && request <= 4) ? (request == 2 || control ? 4u : 1u) : 3u;
        axis_trace.request = 0;
    }
    if (axis_trace.status == 4 && servo.active)
    {
        mode = servo.last_mode;
        axis_trace.status = 1;
    }
    if (axis_trace.status != 1)
    {
        return;
    }
    uint32_t n = axis_trace.count;
    const uint32_t dt = axis_irq_start - prior_cycle;
    prior_cycle = axis_irq_start;
    /* 外部工装拖动转子，用同一缓冲区采集原始计数和 SPI 起始时间戳。 */
    if (capture)
    {
        if (n >= AXIS_TRACE_N || !stopped() || axis_remote || servo.encoder.status != ENC_OK ||
            servo.fault || (n && (dt < 4250 || dt > 12750)))
        {
            axis_trace.status = 3;
            return;
        }
        if (skip)
        {
            --skip;
            return;
        }
        skip = step - 1;
        axis_records[n] = (AxisTraceRow){0, 0, 0, 0, 0, 0, servo.encoder.raw_count, spi_start};
        axis_trace.count = ++n;
        if (n == AXIS_TRACE_N)
        {
            axis_trace.status = 2;
        }
        return;
    }
    if (n >= AXIS_TRACE_N || !servo.active || !servo.aligned ||
        (!control && active->p.encoder.prediction) || mode != servo.last_mode ||
        !axis_sense.bus_valid || axis_sense.raw[0] < 8 || axis_sense.raw[1] < 8 ||
        axis_sense.raw[2] < 8 || axis_sense.raw[0] > 4087 || axis_sense.raw[1] > 4087 ||
        axis_sense.raw[2] > 4087 || (n && (dt < 4250 || dt > 12750)))
    {
        axis_trace.status = 3;
        return;
    }
    if (skip)
    {
        --skip;
        return;
    }
    skip = step - 1;
    /* 调试模式复用 32 KiB 缓冲，无额外常驻数组。按控制拍记录实际采纳的指令。 */
    if (control)
    {
        axis_records[n] =
            (AxisTraceRow){servo.applied_iq,
                           servo.iq,
                           mode == AXIS_POSITION ? servo.loops.target_rpm : axis_command.rpm,
                           servo.rpm,
                           axis_command.degrees,
                           servo.position_deg,
                           axis_bus.valid_frames,
                           axis_irq_start};
    }
    else
    {
        axis_records[n] = (AxisTraceRow){
            axis_sense.amps[0],
            axis_sense.amps[1],
            axis_sense.amps[2],
            servo.vd,
            servo.vq,
            axis_sense.bus_raw_v,
            (unsigned)(encoder_wrap(servo.encoder.corrected_count * ENC_RAD -
                                    active->p.encoder.electric_zero / active->p.encoder.poles) /
                           ENC_RAD +
                       0.5f) &
                (AXIS_COUNTS - 1u),
            axis_irq_start};
    }
    axis_trace.count = ++n;
    if (n == AXIS_TRACE_N)
    {
        axis_trace.status = 2;
    }
}

/**
 * @brief 统计控制阶段的最长耗时。
 * @param[in,out] high 历史峰值
 * @param[in] start 起始 DWT 计数
 * @note 原位更新峰值，单位为 CPU 周期。
 */
static void peak(volatile uint32_t *high, uint32_t start)
{
    uint32_t cycles = DWT->CYCCNT - start;
    if (cycles > *high)
    {
        *high = cycles;
    }
}

/**
 * @brief 关断输出并记录板级故障。
 * @param[in] cause 本次停机原因
 * @note 锁存故障，清零电压指令并中止进行中的标定。
 */
static void trip(EncoderStatus cause)
{
    if (cause == ENC_DEADLINE || cause == ENC_TRACK_LOST)
    {
        servo.encoder.homed = axis_monitor.homed = 0;
    }
    if (!servo.encoder.trip)
    {
        servo.encoder.trip = cause == ENC_OFFLINE ? ENC_LINK : cause;
    }
    servo.fault = axis_monitor.fault = 1;
    axis_monitor.trip = servo.encoder.trip;
    int powered = bsp_pwm_is_enable();
    bsp_pwm_switch_off();
    if (!axis_guard.local)
    {
        uint16_t code = cause == ENC_DEADLINE    ? BUS_SCHEDULER
                        : cause == ENC_OVERSPEED ? BUS_SPEED
                        : cause == ENC_BUS       ? 0xFF13
                        : cause == ENC_CURRENT   ? BUS_CURRENT
                        : cause == ENC_ESC       ? BUS_SPI
                        : cause == ENC_REFERENCE ? BUS_POSITION
                        : cause == ENC_CONFIG    ? BUS_CONFIG
                        : cause == ENC_ABORT     ? BUS_STOP
                                                 : BUS_SENSOR;
        axis_supervisor_local(code, powered);
    }
    servo.volts = (AxisVoltage){0};
    if (axis_monitor.calibrating)
    {
        calibration_abort(&calibration, cause);
        axis_monitor.calibrating = 0;
    }
}

/**
 * @brief 检查本拍联锁条件并推进编码器标定。
 * @param[in] config 生效配置
 * @param[in] sample 本拍采样
 * @param[in] valid 反馈是否有效
 * @note 生成标定电压，结束时关断输出并提交拟合或报错。
 */
static void run_calibration(const AxisConfig *config, AxisSample sample, int valid)
{
    EncoderStatus permit = ENC_OK;
    if (axis_remote || !bsp_pwm_is_enable())
    {
        permit = ENC_ABORT;
    }
    else if (!valid)
    {
        permit = servo.encoder.trip ? servo.encoder.trip : servo.encoder.status;
    }
    else if (!axis_sense.zero_valid || !axis_voltage_limit(config, sample.bus_v))
    {
        permit = ENC_BUS;
    }
    else
    {
        for (unsigned i = 0; i < 3; ++i)
        {
            if (!axis_sense.raw[i] || axis_sense.raw[i] >= 4095)
            {
                permit = ENC_CURRENT;
            }
        }
    }
    calibration_tick(&calibration, config, sample, permit);
    if (calibration.stage == CAL_FAILED)
    {
        trip(calibration.reason);
    }
    else if (calibration.stage == CAL_FIT)
    {
        bsp_pwm_switch_off();
        servo.volts = (AxisVoltage){0};
        __DMB();
        fit_pending = 1;
        axis_monitor.calibrating = 0;
    }
    else
    {
        const float limit = axis_voltage_limit(config, sample.bus_v);
        servo.volts = axis_modulate(calibration.command_rad, fminf(calibration.voltage_v, limit), 0);
    }
}

/**
 * @brief 汇总本拍闭环、编码器和标定状态。
 * @param[in] spi_start 本拍 SPI 读帧开始时的周期计数
 * @note 更新 axis_monitor，按需记录波形。
 */
static void publish_feedback(uint32_t spi_start)
{
    axis_monitor.fault = servo.fault;
    axis_monitor.aligned = servo.aligned;
    axis_monitor.rpm = servo.rpm;
    axis_monitor.position = servo.position_deg;
    axis_monitor.motor_deg = servo.encoder.motor_position_rad * (360 / ENC_TAU);
    axis_monitor.energized = servo.active && bsp_pwm_is_enable();
    axis_monitor.ia = servo.ia;
    axis_monitor.ib = servo.ib;
    axis_monitor.ic = servo.ic;
    axis_monitor.id = servo.id;
    axis_monitor.iq = servo.iq;
    axis_monitor.iq_target = servo.active ? servo.applied_iq : 0;
    axis_monitor.vd = servo.vd;
    axis_monitor.vq = servo.vq;
    axis_monitor.speed_ff_a = servo.loops.ff_a;
    axis_monitor.dob_a = servo.loops.dob_a;
    const EncoderState *feedback = &servo.encoder;
    axis_monitor.bad_frames = feedback->rejected;
    axis_monitor.status = feedback->status;
    axis_monitor.trip = feedback->trip;
    axis_monitor.homed = feedback->homed;
    axis_monitor.locked = feedback->locked;
    axis_monitor.raw_count = feedback->raw_count;
    axis_monitor.corrected_count = feedback->corrected_count;
    axis_monitor.position_counts = feedback->position_counts;
    axis_monitor.mechanical_rad = feedback->mechanical_rad;
    axis_monitor.electrical_rad = feedback->electrical_rad;
    axis_monitor.park_rad = feedback->park_rad;
    axis_monitor.inverse_rad = feedback->inverse_rad;
    axis_monitor.velocity_rad_s = feedback->velocity_rad_s;
    axis_monitor.electrical_rad_s = feedback->electrical_rad_s;
    axis_monitor.joint_rad = feedback->joint_rad;
    axis_monitor.user_rad = feedback->user_rad;
    axis_monitor.innovation_rad = feedback->innovation_rad;
    axis_monitor.unlocks = feedback->unlocks;
    axis_monitor.cal_stage = calibration.stage;
    axis_monitor.cal_reason = calibration.reason;
    axis_monitor.volts = servo.volts;
    ++axis_monitor.samples;
    if (axis_trace.request || axis_trace.status == 1 || axis_trace.status == 4)
    {
        trace_sample(spi_start);
    }
}

/**
 * @brief 在电流零偏有效后执行一拍板级伺服控制。
 * @note 更新控制状态、三相比较值和监测数据。
 * @note 先处理反馈和故障，再写 CCR，最后发布监测快照，避免诊断工作延迟输出。
 */
void axis_board_sample(void)
{
    const AxisConfig *cfg = active;
    if (revision != axis_monitor.revision)
    {
        if (reset_geometry)
        {
            EncoderStatus fault = servo.encoder.trip;
            servo.encoder = (EncoderState){0};
            servo.encoder.trip = fault;
            reset_geometry = 0;
        }
        axis_reconfigure(&servo);
        revision = axis_monitor.revision;
    }
    /* 用于调制的是本拍未滤波母线电压，监控显示使用的滤波值不参与占空比计算。 */
    AxisSample sample = {0};
    sample.ia = axis_sense.amps[0];
    sample.ib = axis_sense.amps[1];
    sample.ic = axis_sense.amps[2];
    sample.bus_v = axis_sense.bus_valid ? axis_sense.bus_raw_v : 0;
    peak(&axis_monitor.peak_adc, axis_irq_start);
    uint32_t start = DWT->CYCCNT;
    uint32_t spi_start = start;
    sample.valid = bsp_encoder_read(&sample.count);
    peak(&axis_monitor.peak_spi, start);
    start = DWT->CYCCNT;
    if (axis_remote)
    {
        axis_net_sample();
    }
    AxisCommand cmd = axis_command;
    cmd.supervised = 1;
    cmd.current_cap = axis_guard.limit.allowed_a;
    cmd.iq_cap = axis_guard.limit.allowed_iq;
    cmd.enabled = bsp_pwm_is_enable() && !axis_monitor.calibrating;
    int valid = axis_feedback(&servo, cfg, cmd, sample);
    peak(&axis_monitor.peak_feedback, start);
    start = DWT->CYCCNT;
    if (axis_esc_fault)
    {
        trip(ENC_ESC);
    }
    else if (axis_monitor.calibrating)
    {
        run_calibration(cfg, sample, valid);
        peak(&axis_monitor.peak_calibration, start);
    }
    else if (valid)
    {
        axis_drive(&servo, cfg, cmd, sample);
        axis_supervisor_dq(&servo);
        peak(&axis_monitor.peak_drive, start);
    }
    if (servo.fault && cmd.enabled)
    {
        trip(servo.encoder.trip ? servo.encoder.trip : ENC_CONFIG);
    }
    if (!bsp_pwm_is_enable())
    {
        servo.volts = (AxisVoltage){0};
    }
    /* 标定、手动、三闭环共享同一母线样本。缺帧或禁能时三相回到中点。 */
    bsp_pwm_write(servo.volts, sample.bus_v);
    /* 写比较值的预算是半个载波周期，整个中断另由 axis_irq_timing 检查。 */
    const uint32_t written = DWT->CYCCNT - axis_irq_start;
    if (written > axis_monitor.peak_write_cycles)
    {
        axis_monitor.peak_write_cycles = written;
    }
    if (written >= TIMER1_CLK_MHz * (500000u / AXIS_HZ))
    {
        ++axis_monitor.half_period_misses;
        if (bsp_pwm_is_enable())
        {
            trip(ENC_DEADLINE);
        }
    }
    /* 统计最近被采纳的总线目标年龄。插值中间帧不等于位置环实际执行帧。 */
    if (axis_remote && servo.active && axis_bus.running && axis_bus.valid_frames)
    {
        if ((cmd.mode == AXIS_POSITION && !servo.position_ticks) ||
            (cmd.mode == AXIS_SPEED && !servo.speed_ticks))
        {
            peak(&axis_monitor.peak_outer_delay, axis_bus.consumed_rx_cycle);
        }
    }
    publish_feedback(spi_start);
}

/**
 * @brief 由 TIM6 每毫秒检查系统健康与 ADC 进度。
 * @note 使能期间若采样停滞则记录丢拍并关断输出。
 * @note TIM6 独立检查 ADC 进度。ADC 整体停摆时，靠载波计数的超时无法推进。
 */
void axis_watchdog_1ms(void)
{
    static uint32_t prior;
    axis_supervisor_ms();
    if (!axis_sense.zero_valid || AXIS_SENSE_ONLY)
    {
        return;
    }
    if (prior == axis_monitor.samples && bsp_pwm_is_enable())
    {
        ++axis_monitor.missing_adc;
        trip(ENC_DEADLINE);
    }
    prior = axis_monitor.samples;
}

/**
 * @brief 统计 ADC 中断耗时与相邻中断间隔。
 * @param[in] start 本次中断入口的 DWT 计数
 * @note 更新峰值与超限次数，使能期间严重迟到或超预算时停机。
 */
void axis_irq_timing(uint32_t start)
{
    static uint32_t previous;
    const uint32_t budget = TIMER1_CLK_MHz * (1000000u / AXIS_HZ);
    const uint32_t elapsed = DWT->CYCCNT - start;
    if (previous)
    {
        uint32_t interval = start - previous;
        uint32_t jitter = interval > budget ? interval - budget : budget - interval;
        if (interval > axis_monitor.peak_interval)
        {
            axis_monitor.peak_interval = interval;
        }
        if (jitter > axis_monitor.peak_jitter)
        {
            axis_monitor.peak_jitter = jitter;
        }
    }
    int late = previous && start - previous > budget + budget / 2u;
    if (late)
    {
        ++axis_monitor.late_intervals;
        servo.encoder.homed = axis_monitor.homed = 0;
    }
    if ((late || elapsed >= budget) && bsp_pwm_is_enable())
    {
        trip(ENC_DEADLINE);
    }
    previous = start;
    axis_monitor.cycles = elapsed;
    if (elapsed > axis_monitor.peak_cycles)
    {
        axis_monitor.peak_cycles = elapsed;
    }
    if (elapsed >= budget)
    {
        ++axis_monitor.overruns;
    }
}
