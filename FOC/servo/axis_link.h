/**
 * @file axis_link.h
 * @brief CiA 402 驱动状态机、指令整形与过程数据映射。
 */
#ifndef AXIS_LINK_H
#define AXIS_LINK_H
#include "axis_control.h"

/* 四种固定映射。混合映射保留原有前 12 字节，追加转矩及故障码。 */
enum
{
    LINK_MIXED,
    LINK_POSITION,
    LINK_SPEED,
    LINK_DEBUG
};

/* CiA 402 运行模式编号，分别对应周期同步位置、速度和转矩控制。 */
enum
{
    LINK_CSP = 8,
    LINK_CSV = 9,
    LINK_CST = 10
};

/* 主站下发的 RxPDO。电机轴位置以万分之一度计，速度为 rpm，转矩为额定值的千分比。 */
typedef struct
{
    int32_t position, velocity;
    int16_t torque;
    uint16_t control;
    int8_t mode;
    int32_t position_offset, velocity_offset;
    int16_t torque_offset;
    uint16_t sequence;
} AxisRx;

/* 从站反馈的 TxPDO。位置、速度、转矩沿用接收单位，调试映射另带序号、时间戳和 Iq。 */
typedef struct
{
    int32_t position, velocity;
    int16_t torque;
    uint16_t status, error;
    int8_t mode;
    int32_t following;
    uint16_t flags, sequence;
    uint32_t cycles;
    int16_t iq_ma;
} AxisTx;

/* 通信诊断。接收与同步时刻用 DWT 周期计数，指令年龄用 ADC 控制拍数。 */
typedef struct
{
    uint32_t valid_frames, commands, timeouts, missed_sync, overwritten;
    uint32_t rx_period_cycles, sync_period_cycles, peak_jitter_cycles;
    uint32_t age_ticks;
    float reference_deg;
    uint8_t dc, timed_out, running;
    uint32_t sync_count, sync1_count, lost_dc, jitter_events, rx_count, last_sync, last_rx;
    /* 发布到消费、收帧到消费、反馈年龄及两个外部中断的耗时峰值。 */
    uint32_t peak_latch_delay, peak_rx_delay, peak_feedback_age, peak_sync_irq, peak_pdi_irq;
    uint32_t peak_pdo_in, peak_pdo_out, peak_spi3, peak_transport, peak_sync_phase;
    /* 分别统计 SPI、间接寄存器、FIFO、初始化异常及丢弃的紧急报文。 */
    uint32_t spi_errors, csr_errors, fifo_errors, init_errors, emcy_dropped;
    uint32_t rx_jitter_cycles, sync_phase, peak_exti_dispatch;
    int32_t sync_error_cycles;
    uint16_t al_code;
    uint8_t al_state, drive_state;
    uint32_t consumed_rx_cycle; /* ADC 最近一次实际取走的帧到达时刻 */
} AxisLinkMonitor;

/* CiA 402 驱动状态，枚举顺序需与 axis_feedback_pdo 中的状态字表一致。 */
typedef enum
{
    DRIVE_NOT_READY,
    DRIVE_DISABLED,
    DRIVE_READY,
    DRIVE_ON,
    DRIVE_ENABLED,
    DRIVE_QUICK,
    DRIVE_REACTION,
    DRIVE_FAULT
} DriveState;

enum
{
    /* 通信层与本地控制共用的故障码，按故障来源映射到保护位图。 */
    BUS_DATA = 0x6300,
    BUS_CONFIG = 0x6320,
    BUS_SENSOR = 0x7300,
    BUS_SPEED = 0x7310,
    BUS_POSITION = 0x7320,
    BUS_SPI = 0x7500,
    BUS_TIMEOUT = 0x8130,
    BUS_SYNC = 0x8700,
    BUS_TORQUE = 0x8300,
    BUS_FOLLOW = 0x8611,
    BUS_SCHEDULER = 0x5220,
    BUS_CURRENT = 0x2310,
    BUS_STOP = 0xFF01
};

/* 通信层读取的电机轴反馈，角度为度，速度为 rpm，q 轴电流为 A。 */
typedef struct
{
    float degrees, rpm, iq;
    uint16_t fault;
    uint8_t homed, calibrated;
} AxisMeasurement;

/* CSP 插值区间。origin 为起点，target 为终点，reference 为本拍参考，remaining 为剩余拍数。 */
typedef struct
{
    float origin, target, reference;
    uint16_t remaining;
    uint8_t tracking;
} AxisRamp;

/* 驱动状态机上下文。target 保存换算后的目标，output 保存经过插值或斜率限制的本拍指令。 */
typedef struct
{
    DriveState state;
    AxisRamp ramp;
    AxisRx rx;
    AxisCommand target, output;
    /* 指令年龄和各超时计数以控制拍为单位。 */
    uint32_t age, stop_ticks, following_ticks, over_torque_ticks;
    float following_deg, last_target;
    uint16_t error, previous_control;
    uint8_t limited, halt, warning, controlled;
} AxisDrive;

int32_t axis_i32(float value);
int16_t axis_i16(float value);
float axis_user_motor(const AxisConfig *cfg, float degrees);
AxisTx axis_feedback_pdo(const AxisDrive *drive, const AxisConfig *cfg, AxisMeasurement feedback);
void axis_drive_fault(AxisDrive *drive, uint16_t error);
void axis_link_step(AxisDrive *drive, const AxisConfig *cfg, AxisMeasurement feedback,
                    const AxisRx *fresh, uint16_t transport_error, int32_t low, int32_t high);
int axis_sync_check(uint32_t period, uint32_t nominal, uint32_t tolerance, uint8_t *consecutive);
int axis_session_allowed(int state, int outputs, int dc, int require_dc, int event_irq,
                         uint32_t cycle_ns, uint32_t nominal_us);
AxisRx axis_unpack(const uint16_t *words, unsigned mapping);
void axis_pack(uint16_t *words, unsigned mapping, AxisTx feedback);
int axis_translate(AxisRx input, const AxisConfig *cfg, int32_t minimum, int32_t maximum,
                   int32_t actual, AxisCommand *output);
float axis_ramp(AxisRamp *ramp, float measured, float target, uint16_t ticks, int fresh);
#endif
