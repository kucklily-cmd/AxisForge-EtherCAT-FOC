/**
 * @file axis_network.h
 * @brief EtherCAT 过程数据与伺服中断之间的同步。
 */
#ifndef AXIS_NETWORK_H
#define AXIS_NETWORK_H
#include "axis_link.h"

/* 总线故障快照。history 最新记录在前，高 16 位为本地停机原因，低 16 位为故障码。 */
typedef struct
{
    uint32_t sequence, tick, history[4];
    uint16_t code, count, control;
    float position_deg, rpm, iq;
} AxisFaultLog;

extern volatile uint32_t axis_exti_start;
extern volatile AxisFaultLog axis_fault_log;
extern volatile AxisLinkMonitor axis_bus;
/* 按电流环、速度环、位置环的顺序记录峰值耗时，单位为 CPU 周期。 */
extern volatile uint32_t axis_loop_peak[3];
/* 主站坐标系下的位置下限与上限，单位为万分之一度。 */
extern int32_t axis_limits[2];

void axis_net_init(void);
void axis_net_enter(int dc);
void axis_net_leave(uint16_t reason);
void axis_net_receive(AxisRx rx, uint32_t cycles, int debug);
void axis_net_sync(uint32_t cycles);
void axis_net_cycle(void);
void axis_net_sample(void);
void axis_net_cancel(void);
void axis_net_error(uint16_t cause);
AxisTx axis_net_feedback(void);
AxisRx axis_net_last_rx(void);
const AxisConfig *axis_config(void);
#endif
