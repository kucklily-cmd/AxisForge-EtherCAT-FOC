/**
 * @file axis_sense.h
 * @brief 采样滤波与标定统计。
 */
#ifndef AXIS_SENSE_H
#define AXIS_SENSE_H

#include <stdint.h>

/* 每次标定累计一整窗数据，缺失通道用超出 12 位量程的码值标记。 */
#define SENSE_FRAMES 256u
#define SENSE_INVALID 65535u

/* 二阶滤波系数。b0～b2 为前向系数，a1、a2 为反馈系数，分母首项归一为 1。 */
typedef struct
{
    float b0, b1, b2, a1, a2;
} AxisBiquad;

/* 每个通道独立的两个延迟状态，ready 为 0 时用首个样本初始化。 */
typedef struct
{
    float z1, z2;
    uint8_t ready;
} AxisHistory;

/* 电流与母线分别配置低通和陷波，三相电流共享系数但各自保存历史。 */
typedef struct
{
    AxisBiquad current_lp, current_notch, bus_lp, bus_notch;
} AxisFilters;

/* 标定窗口。按 A、B、C、母线顺序保存和、平方和与极值，n 表示已收帧数。 */
typedef struct
{
    uint32_t sum[4], squares[4];
    uint16_t low[4], high[4], n;
} SenseWindow;

/* 采样与标定结果。raw、mean、sigma 均以 ADC 计数表示，zero 仅对应三相电流。 */
typedef struct
{
    float mean[4], sigma[4], zero[3], gain;
    uint16_t raw[4];
    /* 未滤波相电流（A）、校准后未滤波母线电压与滤波后的监测电压（V）。 */
    float amps[3], bus_raw_v, bus_v;
    uint32_t lost_bus, clipped, result;
    /* busy 只表示标定未结束，零偏是否可用由 zero_valid 表示。 */
    uint8_t bus_valid, zero_valid, busy;
} AxisSenseMonitor;

void sense_design(AxisBiquad *f, float hz, float notch_q, float fs);
float sense_filter(const AxisBiquad *f, AxisHistory *s, float x);
void sense_push(SenseWindow *w, const uint16_t raw[4]);
int sense_stats(const SenseWindow *w, float mean[4], float sigma[4], unsigned mask);
int sense_gain(float reference, float nominal, float min_signal, float *gain);

#endif
