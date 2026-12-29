/**
 * @file    axis_calibration.h
 * @brief   编码器双向扫角标定
 */
#ifndef AXIS_CALIBRATION_H
#define AXIS_CALIBRATION_H
#include "axis_control.h"

#define CAL_SEGMENTS 16

/* 标定分为电压爬升、正反向扫角和前台拟合，失败时记录具体原因。 */
typedef enum
{
    CAL_IDLE,
    CAL_RAMP,
    CAL_FORWARD,
    CAL_REVERSE,
    CAL_FIT,
    CAL_READY,
    CAL_FAILED
} CalStage;

/* 正反向扫描共用同一组电角度点，两个端点相差一个电周期。 */
typedef struct
{
    volatile CalStage stage;
    EncoderStatus reason;
    uint32_t elapsed, tick;
    int point;
    /* 定子指令角（rad）、励磁电压（V）及展开单圈读数用的计数历史。 */
    float command_rad, voltage_v, start_count, unwrapped, previous;
    /* 每个角度点末段样本的和、最小值与最大值。 */
    float sum, low, high;
    float forward[CAL_SEGMENTS + 1], reverse[CAL_SEGMENTS + 1];
    float inferred_poles, peak, rms, repeat, direction, offset_rad;
} EncoderCalibration;

/* 20 kHz 只推进一个节拍。拟合在断电后的前台完成。 */
void calibration_begin(EncoderCalibration *cal);
void calibration_abort(EncoderCalibration *cal, EncoderStatus reason);
void calibration_tick(EncoderCalibration *cal, const AxisConfig *config, AxisSample sample,
                      EncoderStatus interlock);
int calibration_fit(EncoderCalibration *cal, EncoderParams *draft);
#endif
