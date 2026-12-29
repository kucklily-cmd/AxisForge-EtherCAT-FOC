/**
 * @file axis_temperature.h
 * @brief NTC 阻值换算、温度滤波与热降额。
 */
#ifndef AXIS_TEMPERATURE_H
#define AXIS_TEMPERATURE_H
#include "axis_params.h"

/* 区分等待首帧、正常、开路、短路、量程异常、DMA 故障与样本过期。 */
enum
{
    NTC_WAIT,
    NTC_OK,
    NTC_OPEN,
    NTC_SHORT,
    NTC_RANGE,
    NTC_DMA,
    NTC_STALE
};

/* 单路热敏电阻状态。raw_c 为换算温度，celsius 为低通结果，rate 为温升速率（℃/s）。 */
typedef struct
{
    float raw_c, celsius, ohms, rate, peak, fraction;
    /* 前两次原始温度，和本次样本一起做三点中值滤波。 */
    float last, older;
    uint32_t stamp, warn_ms, hot_ms, rejected;
    uint16_t adc;
    uint8_t status, samples, warning, hot, have_peak;
} AxisTemperature;

uint8_t axis_ntc_convert(const AxisNtcParams *p, uint16_t adc, float *ohms, float *celsius);
void axis_temperature_update(AxisTemperature *s, const AxisNtcParams *p, uint16_t adc, uint32_t now,
                             unsigned period, uint8_t fault);
#endif
