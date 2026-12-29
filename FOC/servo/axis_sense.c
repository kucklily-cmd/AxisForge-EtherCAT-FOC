/**
 * @file axis_sense.c
 * @brief 采样滤波与标定统计。
 */
#include "axis_sense.h"
#include <math.h>

/**
 * @brief 预计算二阶低通或陷波系数。
 * @param[out] f 滤波器系数
 * @param[in] hz 特征频率（Hz）
 * @param[in] notch_q 陷波品质因数
 * @param[in] fs 采样频率（Hz）
 * @note 系数写入 f，频率为 0 时直通。
 * @note 预畸变后做双线性变换，Q 为 0 时设计巴特沃斯低通，非零时设计陷波。参数由 axis_prepare 校验。
 */
void sense_design(AxisBiquad *f, float hz, float notch_q, float fs)
{
    if (hz == 0)
    {
        *f = (AxisBiquad){1, 0, 0, 0, 0};
        return;
    }
    const double k = tan(3.141592653589793 * hz / fs);
    const double k2 = k * k;
    const double d = k * (notch_q ? 1.0 / notch_q : 1.4142135623730951);
    const double norm = 1.0 / (1.0 + d + k2);
    f->a1 = (float)(2.0 * (k2 - 1.0) * norm);
    f->a2 = (float)((1.0 - d + k2) * norm);
    f->b0 = f->b2 = (float)((notch_q ? 1.0 + k2 : k2) * norm);
    f->b1 = notch_q ? f->a1 : 2 * f->b0;
}

/**
 * @brief 用二阶滤波器处理一个样本。
 * @param[in] f 系数
 * @param[in,out] s 本通道历史
 * @param[in] x 当前输入
 * @return 更新延迟状态并返回滤波结果。
 * @note 采用转置直接Ⅱ型结构，首拍按恒定输入的稳态值初始化两个延迟项，避免从零爬升。
 */
float sense_filter(const AxisBiquad *f, AxisHistory *s, float x)
{
    if (!s->ready)
    {
        s->z1 = x * (1 - f->b0);
        s->z2 = x * (f->b2 - f->a2);
        s->ready = 1;
    }
    float y = f->b0 * x + s->z1;
    s->z1 = f->b1 * x - f->a1 * y + s->z2;
    s->z2 = f->b2 * x - f->a2 * y;
    return y;
}

/**
 * @brief 向标定窗口累加一帧原始数据。
 * @param[in,out] w 统计窗口
 * @param[in] raw 三相电流和母线 ADC 码
 * @note 更新和、平方和、极值与帧数，满窗后停止累加。
 * @note 256 个 12 位样本的平方和可用 32 位无符号数保存。缺样码只影响对应通道的合格判定。
 */
void sense_push(SenseWindow *w, const uint16_t raw[4])
{
    if (w->n >= SENSE_FRAMES)
    {
        return;
    }
    for (unsigned i = 0; i < 4; ++i)
    {
        uint32_t x = raw[i];
        if (!w->n || x < w->low[i])
        {
            w->low[i] = (uint16_t)x;
        }
        if (x > w->high[i])
        {
            w->high[i] = (uint16_t)x;
        }
        if (x <= 4095)
        {
            w->sum[i] += x;
            w->squares[i] += x * x;
        }
    }
    ++w->n;
}

/**
 * @brief 计算整窗均值和标准差，检查选中通道的稳定性。
 * @param[in] w 采样窗口
 * @param[out] mean 四路平均 ADC 码
 * @param[out] sigma 四路标准差（ADC 码）
 * @param[in] mask 低四位指定需检查的通道
 * @return 满窗时填写 mean 和 sigma，所有选中通道合格返回 1，否则返回 0。
 */
int sense_stats(const SenseWindow *w, float mean[4], float sigma[4], unsigned mask)
{
    if (w->n != SENSE_FRAMES)
    {
        return 0;
    }
    int ok = 1;
    for (unsigned i = 0; i < 4; ++i)
    {
        double m = (double)w->sum[i] / SENSE_FRAMES;
        /* 均值平方与平方均值接近时容易丢失精度，在前台用双精度计算方差。 */
        double variance = (double)w->squares[i] / SENSE_FRAMES - m * m;
        mean[i] = (float)m;
        sigma[i] = sqrtf((float)variance);
        if ((mask & (1u << i)) &&
            (w->low[i] < 8 || w->high[i] > 4087 || w->high[i] - w->low[i] > 64 || sigma[i] > 8))
        {
            ok = 0;
        }
    }
    return ok;
}

/**
 * @brief 以工装参考量校正采样比例。
 * @param[in] reference 参考电流（A）或电压（V）
 * @param[in] nominal 同单位的标称测量值
 * @param[in] min_signal 允许的最小信号幅值
 * @param[out] gain 校正增益
 * @return 通过幅值和增益范围检查后写入 gain 并返回 1，否则返回 0。
 */
int sense_gain(float reference, float nominal, float min_signal, float *gain)
{
    if (!(fabsf(nominal) >= min_signal))
    {
        return 0;
    }
    float k = reference / nominal;
    if (!(k >= 0.5f && k <= 1.5f))
    {
        return 0;
    }
    *gain = k;
    return 1;
}
