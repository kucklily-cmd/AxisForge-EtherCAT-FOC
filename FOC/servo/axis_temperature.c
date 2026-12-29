/**
 * @file axis_temperature.c
 * @brief NTC 阻值换算、温度滤波与热降额。
 */
#include "axis_temperature.h"
#include <math.h>

/**
 * @brief 由分压码和 NTC 参数计算阻值与温度。
 * @param[in] p 通道参数
 * @param[in] adc  12 位采样码
 * @param[out] ohms 阻值（Ω）
 * @param[out] celsius 温度（℃）
 * @return 返回通道状态，ohms 和 celsius 分别写入阻值与温度，异常时为 NAN。
 * @note 仅在主循环执行。分压激励与 ADC 参考同源时电源项相消。
 *       high_side=1 表示 NTC 接激励端，开短路对应的 ADC 端点也随之翻转。
 */
uint8_t axis_ntc_convert(const AxisNtcParams *p, uint16_t adc, float *ohms, float *celsius)
{
    *ohms = *celsius = NAN;
    if (adc > 4095)
    {
        return NTC_RANGE;
    }
    unsigned code = p->high_side ? 4095u - adc : adc;
    if (code <= 2)
    {
        return NTC_SHORT;
    }
    if (code >= 4093)
    {
        return NTC_OPEN;
    }
    if (!(p->series > 0 && p->r25 > 0 && p->beta > 0))
    {
        return NTC_RANGE;
    }
    float r = p->series * code / (4095 - code);
    float inverse = 1.0f / 298.15f + logf(r / p->r25) / p->beta;
    if (!(inverse > 0) || !axis_finite(inverse))
    {
        return NTC_RANGE;
    }
    float t = 1.0f / inverse - 273.15f + p->offset;
    if (!axis_finite(t) || t < p->min_c || t > p->max_c)
    {
        return NTC_RANGE;
    }
    *ohms = r;
    *celsius = t;
    return NTC_OK;
}

/**
 * @brief 选取连续三个温度样本的中间值。
 * @param[in] a 第一个温度样本
 * @param[in] b 第二个温度样本
 * @param[in] c 第三个温度样本
 * @return 返回中位数。
 */
static float median(float a, float b, float c)
{
    return fmaxf(fminf(a, b), fminf(fmaxf(a, b), c));
}

/**
 * @brief 处理单路温度滤波、告警、过热和降额。
 * @param[in,out] s 当前温度通道的运行状态
 * @param[in] p NTC 热敏电阻及温度保护配置
 * @param[in] adc 采样值
 * @param[in] now 当前采样时刻（ms）
 * @param[in] period 采样周期（ms）
 * @param[in] fault 采集故障
 * @details 更新温度、状态和允许电流比例，异常时比例置零。
 */
void axis_temperature_update(AxisTemperature *s, const AxisNtcParams *p, uint16_t adc, uint32_t now,
                             unsigned period, uint8_t fault)
{
    unsigned dt = s->samples ? now - s->stamp : period;
    if (!dt || dt > 2 * period)
    {
        dt = period;
    }

    s->stamp = now;
    s->adc = adc;
    s->status = fault ? fault : axis_ntc_convert(p, adc, &s->ohms, &s->raw_c);

    /*检查温度传感器故障*/
    if (s->status != NTC_OK)
    {
        s->samples = 0;
        s->fraction = 0;
        s->ohms = s->celsius = s->raw_c = s->rate = NAN;
        ++s->rejected;
        return;
    }

    /*中值滤波*/
    float t = s->raw_c;
    if (!s->samples)
    {
        s->celsius = s->older = s->last = t;
        s->rate = 0;
    }
    float good = median(t, s->last, s->older);

    if ((t > fmaxf(s->last, s->older) + 5 || t < fminf(s->last, s->older) - 5) && good != t)
    {
        ++s->rejected;
    }
    s->older = s->last;
    s->last = t;
    if (s->samples < 3)
    {
        ++s->samples;
    }

    /*一阶低通滤波*/
    float previous = s->celsius;
    s->celsius += (good - previous) * dt / (p->tau_ms + dt);
    s->rate = (s->celsius - previous) * (1000.0f / dt);
    if (!s->have_peak || good > s->peak)
    {
        s->peak = good;
    }
    s->have_peak = 1;
    /* 升温保护取中值和低通中的较高值，降温时保留热惯性。
     * 停机阈值持续确认期间先降至零。只有低于恢复阈值才解除热源状态。 */
    t = fmaxf(good, s->celsius);

    /*温度告警与回差机制
    warn_c 告警温度，confirm_ms 告警确认时间，hyst_c 温度回差*/
    if (t >= p->warn_c)
    {
        if (s->warn_ms < p->confirm_ms)
        {
            s->warn_ms += dt;
        }
        if (s->warn_ms >= p->confirm_ms)
        {
            s->warning = 1;
        }
    }
    else
    {
        s->warn_ms = 0;
        /* 低于告警阈值一个回差后才解除，避免边界抖动。 */
        if (t <= p->warn_c - p->hyst_c)
        {
            s->warning = 0;
        }
    }
    if (t >= p->stop_c)
    {
        if (s->hot_ms < p->confirm_ms)
        {
            s->hot_ms += dt;
        }
        if (s->hot_ms >= p->confirm_ms)
        {
            s->hot = 1;
        }
    }
    else
    {
        s->hot_ms = 0;
        if (t <= p->recover_c)
        {
            s->hot = 0;
        }
    }
    //计算允许电流比例（降额）
    if (s->hot)
    {
        s->fraction = 0;
        return;
    }
    float ratio = (p->stop_c - t) / (p->stop_c - p->reduce_c);
    s->fraction = fmaxf(0, fminf(1, ratio));
}
