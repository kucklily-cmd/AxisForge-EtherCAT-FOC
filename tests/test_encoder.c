#include "axis_calibration.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static AxisConfig config(unsigned poles)
{
    AxisParams params;
    AxisConfig result;
    axis_defaults(&params, AXIS_D2208);
    params.pll_on = 1;
    params.encoder.poles = poles;
    params.encoder.cal_v = 0.1f;
    assert(axis_prepare(&result, &params, AXIS_D2208) == AXIS_OK);
    return result;
}

/* 用多项式 x^6+x+1 独立执行长除法，核对帧校验。 */
static unsigned packet(unsigned count, unsigned flags)
{
    unsigned frame = (count << 10) | (flags << 6), remainder = frame;
    for (int bit = 23; bit >= 6; --bit)
        if (remainder & (1u << bit)) remainder ^= 0x43u << (bit - 6);
    return frame | remainder;
}

static void transport(void)
{
    uint16_t raw = 0;
    for (unsigned i = 0; i < AXIS_COUNTS; ++i) {
        unsigned frame = packet(i, 0);
        assert(encoder_decode(frame, &raw) == ENC_OK && raw == i);
        assert(encoder_decode(frame ^ 1, &raw) == ENC_CRC);
    }
    assert(encoder_decode(packet(732, 1), &raw) == ENC_FIELD);
    assert(encoder_decode(packet(732, 2), &raw) == ENC_FIELD);
    assert(encoder_decode(packet(732, 4), &raw) == ENC_OK);
    assert(encoder_decode(packet(732, 8), &raw) == ENC_TRACK_LOST);
    assert(encoder_decode(0xffffff, &raw) == ENC_OFFLINE);
}

static void calibrate(int sign, unsigned poles)
{
    AxisConfig cfg = config(poles);
    EncoderCalibration cal;
    calibration_begin(&cal);
    AxisSample sample = {.bus_v = 12, .valid = ENC_OK};
    for (unsigned i = 0; i < 73000; ++i) {
        sample.count = (unsigned)(int)lroundf(16320 + sign * cal.command_rad / (ENC_RAD * poles)) & 16383;
        calibration_tick(&cal, &cfg, sample, ENC_OK);
    }
    assert(cal.stage == CAL_FIT && cal.voltage_v == 0);
    EncoderCalibration bad = cal;
    EncoderParams params = cfg.p.encoder;
    params.poles = poles + 1;
    assert(!calibration_fit(&bad, &params) && !params.calibrated);
    bad = cal;
    bad.reverse[7] += AXIS_COUNTS / (4 * poles);
    assert(!calibration_fit(&bad, &cfg.p.encoder) && bad.reason == ENC_QUALITY);
    assert(calibration_fit(&cal, &cfg.p.encoder));
    assert(cal.direction == sign && cal.rms < 0.0065f && cal.peak < 0.01f);
    EncoderState state = {0};
    assert(encoder_step(&state, &cfg, 16320, ENC_OK, 0));
    assert(fabsf(encoder_arc(state.electrical_rad)) < 0.002f);
    assert(!encoder_home(&state, &cfg.p.encoder));
    cfg.p.encoder.index_valid = 1;
    cfg.p.encoder.joint_index = state.corrected_count * ENC_RAD;
    assert(encoder_home(&state, &cfg.p.encoder));
    cfg.p.encoder.ratio = 10;
    cfg.p.encoder.output_sign = -1;
    cfg.p.encoder.user_zero = 1;
    for (int i = 1; i <= 50000; ++i)
        assert(encoder_step(&state, &cfg, (16320 + sign * i) & 16383, ENC_OK, 0));
    assert(state.position_counts == 50000 && state.locked);
    assert(fabsf(state.user_rad + 50000 * ENC_RAD / 10 + 1) < 1e-5f);
    assert(!encoder_home(&state, &cfg.p.encoder));
    for (int i = 49999; i >= -50000; --i)
        assert(encoder_step(&state, &cfg, (16320 + sign * i) & 16383, ENC_OK, 0));
    assert(state.position_counts == -50000 && state.velocity_rad_s < 0);
}

static void faults(void)
{
    AxisConfig cfg = config(7);
    EncoderState state = {0};
    encoder_step(&state, &cfg, 16383, ENC_OK, 0);
    assert(!encoder_step(&state, &cfg, 0, ENC_CRC, 0));
    assert(encoder_step(&state, &cfg, 1, ENC_OK, 0) && state.position_counts == 2);
    assert(!encoder_step(&state, &cfg, 4096, ENC_OK, 0) && state.raw_count == 1);
    for (int i = 0; i < 3; ++i) encoder_step(&state, &cfg, 0, ENC_OFFLINE, 0);
    assert(state.trip == ENC_LINK && !state.initialized);
    for (int i = 0; i < 100; ++i) encoder_step(&state, &cfg, 1, ENC_OK, 0);
    assert(state.locked && state.trip && !state.homed);
    state = (EncoderState){0};
    for (int i = 0; i < 3100; ++i) encoder_step(&state, &cfg, 17, ENC_OK, 1);
    assert(state.trip == ENC_FROZEN);
    state = (EncoderState){0};
    for (int i = 0; i < 12; ++i) encoder_step(&state, &cfg, i*100, ENC_OK, 0);
    assert(state.trip == ENC_OVERSPEED);
    state = (EncoderState){0};
    cfg.p.encoder.unlock_rad = 0.02f;
    for (int i = 0; i < 100; ++i) encoder_step(&state, &cfg, 0, ENC_OK, 0);
    for (int i = 0; i < 8; ++i) encoder_step(&state, &cfg, 150, ENC_OK, 0);
    assert(!state.locked && state.unlocks);
    for (int i = 0; i < 1200; ++i) encoder_step(&state, &cfg, 150, ENC_OK, 0);
    assert(state.locked);
    EncoderCalibration cal;
    calibration_begin(&cal);
    cal.elapsed = 4*AXIS_HZ;
    calibration_tick(&cal, &cfg, (AxisSample){.valid=ENC_OK}, ENC_OK);
    assert(cal.reason == ENC_TIMEOUT && !cal.voltage_v);
    calibration_begin(&cal);
    calibration_tick(&cal, &cfg, (AxisSample){.ia=1,.valid=ENC_OK}, ENC_OK);
    assert(cal.reason == ENC_CURRENT && !cal.voltage_v);
}

static void compensate(void)
{
    AxisConfig cfg = config(7);
    AxisParams params = cfg.p;
    params.encoder.lut_on = 1;
    params.encoder.lut[0] = -8;
    params.encoder.lut[31] = -4;
    assert(fabsf(encoder_correct(&params.encoder, 16383) - AXIS_COUNTS + 9) < 0.01f);
    params.encoder.prediction = 2;
    params.encoder.sensor_us = 35;
    params.encoder.read_skew_us = 10;
    params.encoder.pwm_us = 50;
    params.encoder.filter_us = 5;
    assert(axis_prepare(&cfg, &params, AXIS_D2208) == AXIS_OK);
    EncoderState state = {.locked=1, .velocity_rad_s=100, .window_rpm=950, .acceleration_rad_s2=1000};
    encoder_predict(&state, &cfg);
    assert(fabsf(state.park_rad - 0.0140014f) < 1e-6f);
    assert(fabsf(state.inverse_rad - 0.05251969f) < 1e-6f);
    state.velocity_rad_s = 1000;
    encoder_predict(&state, &cfg);
    assert(state.inverse_rad == params.encoder.phase_limit);
    state.window_rpm = -1;
    encoder_predict(&state, &cfg);
    assert(!state.park_rad && !state.inverse_rad);
    params.encoder.direction = 0;
    assert(axis_prepare(&cfg, &params, AXIS_D2208) == AXIS_RANGE);
    params.encoder.direction = 1;
    params.encoder.poles = 2.5f;
    assert(axis_prepare(&cfg, &params, AXIS_D2208) == AXIS_RANGE);
    params.encoder.poles = 7;
    params.encoder.calibrated = 1;
    params.encoder.residual = 1;
    assert(axis_prepare(&cfg, &params, AXIS_D2208) == AXIS_LIMIT);
}

int main(void)
{
    transport();
    for (int sign = -1; sign <= 1; sign += 2) {
        calibrate(sign, 1);
        calibrate(sign, 7);
        calibrate(sign, 32);
    }
    faults();
    compensate();
    puts("MT6701 + calibration + observer + prediction: PASS");
    return 0;
}
