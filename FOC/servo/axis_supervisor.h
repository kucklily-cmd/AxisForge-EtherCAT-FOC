/**
 * @file axis_supervisor.h
 * @brief 按 ADC、TIM6 和主循环分配保护任务。
 */
#ifndef AXIS_SUPERVISOR_H
#define AXIS_SUPERVISOR_H
#include "axis_protection.h"

/* 保护协调状态。快慢检查提供当前故障，物理、本地及通信故障按各自条件确认。 */
typedef struct
{
    AxisFault faults;
    AxisProtection limit;
    AxisHealth health;
    /* 前五项是按来源分开的故障位图，随后是样本年龄（ms）和 DMA 错误数。 */
    uint32_t fast, slow, physical, local, network, sensor_age, dma_errors;
    uint32_t ms, stop_ms, ready, verified, watchdog_on, stopping;
} AxisSupervisor;

extern AxisSupervisor axis_guard;
void axis_supervisor_init(void);
void axis_supervisor_begin(void);
void axis_supervisor_service(void);
void axis_supervisor_ms(void);
void axis_supervisor_fast(void);
void axis_supervisor_dq(const AxisState *s);
void axis_supervisor_local(uint16_t code, int powered);
void axis_supervisor_link(uint16_t code);
void axis_supervisor_reconfigure(void);
int axis_supervisor_permit(void);
int axis_supervisor_ack(int local);
uint16_t axis_supervisor_code(void);
void axis_supervisor_ethercat(void);
const AxisTemperature *axis_ntc_latest(void);
float axis_temperature_read(unsigned index);
void axis_net_record(uint16_t code);
#endif
