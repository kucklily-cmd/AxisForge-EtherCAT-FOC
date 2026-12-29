/**
 * @file axis_params.c
 * @brief 参数表与实时系数预计算。
 */
#include "axis_params.h"
#include <stddef.h>
#include <string.h>
#include <math.h>

#define TAU 6.28318530718f
#define FIELD(id, member, unit, lo, hi) {id, offsetof(AxisParams, member), lo, hi}
#define PID_FIELDS(id, m, out, in)                                                                     \
    FIELD(id, m.kp, out "/" in, 0, 1000), FIELD(id + 1, m.ki, out "/" in "/s", 0, 100000),             \
        FIELD(id + 2, m.kd, out "*s/" in, 0, 10), FIELD(id + 3, m.d_hz, "Hz", 0.1f, 9000),             \
        FIELD(id + 4, m.i_limit, out, 0, 10000)

const AxisField axis_fields[] = {
    PID_FIELDS(100, d, "V", "A"),
    PID_FIELDS(110, q, "V", "A"),
    PID_FIELDS(120, speed, "A", "rpm"),
    PID_FIELDS(130, position, "rpm", "deg"),
    FIELD(200, speed_hz, "Hz", 100, 2000),
    FIELD(201, position_hz, "Hz", 50, 1000),
    FIELD(210, current_a, "A", 0.01f, 1.5f),
    FIELD(211, position_rpm, "rpm", 1, 10000),
    FIELD(212, max_rpm, "rpm", 1, 10000),
    FIELD(213, id_a, "A", -1.5f, 1.5f),
    FIELD(220, current_tau_ms, "ms", 0, 5),
    FIELD(221, speed_tau_ms, "ms", 0, 500),
    FIELD(222, position_tau_ms, "ms", 0, 500),
    FIELD(300, kt, "Nm/A", 0.00001f, 100),
    FIELD(301, ld, "H", 0, 1),
    FIELD(302, lq, "H", 0, 1),
    FIELD(303, flux, "Wb", 0, 1),
    FIELD(304, inertia, "kg*m^2", 0, 10),
    FIELD(305, friction, "Nm*s/rad", 0, 10),
    FIELD(306, rs, "ohm", 0, 100),
    FIELD(400, pll_on, "bool", 0, 1),
    FIELD(401, pll_hz, "Hz", 1, 500),
    FIELD(402, pll_damping, "1", 0.5f, 1.5f),
    FIELD(410, dq_ff, "bool", 0, 1),
    FIELD(411, position_ff, "1", 0, 1),
    FIELD(412, speed_ff, "1", 0, 1),
    FIELD(413, ff_limit_a, "A", 0, 1.5f),
    FIELD(420, dob_on, "bool", 0, 1),
    FIELD(421, dob_hz, "Hz", 0.1f, 500),
    FIELD(422, dob_gain, "1", 0, 1),
    FIELD(423, dob_limit_a, "A", 0, 1.5f),
    FIELD(500, ia_gain, "1", 0.5f, 1.5f),
    FIELD(501, ib_gain, "1", 0.5f, 1.5f),
    FIELD(502, ic_gain, "1", 0.5f, 1.5f),
    FIELD(503, bus_gain, "1", 0.5f, 1.5f),
    FIELD(510, current_lp_hz, "Hz", 0, 8000),
    FIELD(511, bus_lp_hz, "Hz", 0, 8000),
    FIELD(512, current_notch_hz, "Hz", 0, 8000),
    FIELD(513, bus_notch_hz, "Hz", 0, 8000),
    FIELD(514, notch_q, "1", 0.5f, 30),
    FIELD(600, encoder.bits, "bit", 14, 14),
    FIELD(601, encoder.direction, "sign", -1, 1),
    FIELD(602, encoder.poles, "pairs", 1, 32),
    FIELD(603, encoder.ratio, "1", 1, 1000),
    FIELD(604, encoder.output_sign, "sign", -1, 1),
    FIELD(605, encoder.motor_zero, "rad", 0, 6.284),
    FIELD(606, encoder.electric_zero, "rad", 0, 6.284),
    FIELD(607, encoder.joint_index, "rad", 0, 6.284),
    FIELD(608, encoder.user_zero, "rad", -10000, 10000),
    FIELD(609, encoder.calibrated, "bool", 0, 1),
    FIELD(610, encoder.residual, "rad", 0, 4),
    FIELD(611, encoder.repeat_error, "rad", 0, 4),
    FIELD(612, encoder.index_valid, "bool", 0, 1),
    FIELD(613, encoder.motor_valid, "bool", 0, 1),
    FIELD(614, encoder.lut_on, "bool", 0, 1),
    FIELD(615, encoder.sensor_us, "us", 0, 500),
    FIELD(616, encoder.read_skew_us, "us", -100, 100),
    FIELD(617, encoder.pwm_us, "us", 0, 500),
    FIELD(618, encoder.phase_limit, "rad", 0, 0.8),
    FIELD(619, encoder.prediction, "order", 0, 2),
    FIELD(620, encoder.overspeed, "rpm", 100, 12000),
    FIELD(621, encoder.jump, "count", 8, 2048),
    FIELD(622, encoder.bad_limit, "frame", 1, 8),
    FIELD(623, encoder.freeze_ms, "ms", 10, 2000),
    FIELD(624, encoder.unlock_rad, "rad", 0.02, 3),
    FIELD(625, encoder.cal_v, "V", 0, 2),
    FIELD(626, encoder.cal_error, "rad", 0.01, 0.5),
    FIELD(627, encoder.filter_us, "us", 0, 2000),
    FIELD(628, encoder.home_tol, "rad", 0.001, 0.3),
    FIELD(629, encoder.speed_cutoff, "Hz", 0, 400),
    FIELD(700, encoder.lut[0], "count", -128, 128),
    FIELD(701, encoder.lut[1], "count", -128, 128),
    FIELD(702, encoder.lut[2], "count", -128, 128),
    FIELD(703, encoder.lut[3], "count", -128, 128),
    FIELD(704, encoder.lut[4], "count", -128, 128),
    FIELD(705, encoder.lut[5], "count", -128, 128),
    FIELD(706, encoder.lut[6], "count", -128, 128),
    FIELD(707, encoder.lut[7], "count", -128, 128),
    FIELD(708, encoder.lut[8], "count", -128, 128),
    FIELD(709, encoder.lut[9], "count", -128, 128),
    FIELD(710, encoder.lut[10], "count", -128, 128),
    FIELD(711, encoder.lut[11], "count", -128, 128),
    FIELD(712, encoder.lut[12], "count", -128, 128),
    FIELD(713, encoder.lut[13], "count", -128, 128),
    FIELD(714, encoder.lut[14], "count", -128, 128),
    FIELD(715, encoder.lut[15], "count", -128, 128),
    FIELD(716, encoder.lut[16], "count", -128, 128),
    FIELD(717, encoder.lut[17], "count", -128, 128),
    FIELD(718, encoder.lut[18], "count", -128, 128),
    FIELD(719, encoder.lut[19], "count", -128, 128),
    FIELD(720, encoder.lut[20], "count", -128, 128),
    FIELD(721, encoder.lut[21], "count", -128, 128),
    FIELD(722, encoder.lut[22], "count", -128, 128),
    FIELD(723, encoder.lut[23], "count", -128, 128),
    FIELD(724, encoder.lut[24], "count", -128, 128),
    FIELD(725, encoder.lut[25], "count", -128, 128),
    FIELD(726, encoder.lut[26], "count", -128, 128),
    FIELD(727, encoder.lut[27], "count", -128, 128),
    FIELD(728, encoder.lut[28], "count", -128, 128),
    FIELD(729, encoder.lut[29], "count", -128, 128),
    FIELD(730, encoder.lut[30], "count", -128, 128),
    FIELD(731, encoder.lut[31], "count", -128, 128),
    FIELD(800, cycle_us, "us", 500, 20000),
    FIELD(801, timeout_ms, "ms", 2, 500),
    FIELD(802, require_dc, "bool", 0, 1),
    FIELD(803, interpolate, "bool", 0, 1),
    FIELD(804, rated_mnm, "mNm", 0, 100000),
    FIELD(805, rated_ma, "mA", 0, 100000),
    FIELD(806, efficiency, "1", 0.01, 1),
    FIELD(807, torque_limit, "permille", 1, 3000),
    FIELD(808, accel, "rpm/s", 1, 100000),
    FIELD(809, decel, "rpm/s", 1, 100000),
    FIELD(810, quick_decel, "rpm/s", 1, 100000),
    FIELD(811, torque_slew, "permille/s", 1, 100000),
    FIELD(812, follow_deg, "deg", 0.01, 3600),
    FIELD(813, enable_deg, "deg", 0.001, 10),
    FIELD(814, jitter_us, "us", 1, 10000),
    FIELD(815, stop_ms, "ms", 10, 3000),
    FIELD(816, following_ms, "ms", 1, 2000),
    FIELD(817, step_deg, "deg", 0.01, 360),
    FIELD(818, home_deg, "deg", -100000, 100000),
    FIELD(900, ntc[0].r25, "ohm", 100, 1000000),
    FIELD(901, ntc[0].beta, "K", 500, 10000),
    FIELD(902, ntc[0].series, "ohm", 100, 1000000),
    FIELD(903, ntc[0].high_side, "bool", 0, 1),
    FIELD(904, ntc[0].offset, "degC", -30, 30),
    FIELD(905, ntc[0].tau_ms, "ms", 0, 2000),
    FIELD(906, ntc[0].min_c, "degC", -80, 50),
    FIELD(907, ntc[0].max_c, "degC", 40, 250),
    FIELD(908, ntc[0].warn_c, "degC", 10, 200),
    FIELD(909, ntc[0].reduce_c, "degC", 10, 220),
    FIELD(910, ntc[0].stop_c, "degC", 10, 230),
    FIELD(911, ntc[0].recover_c, "degC", 0, 200),
    FIELD(912, ntc[0].hyst_c, "degC", 0.1, 20),
    FIELD(913, ntc[0].confirm_ms, "ms", 10, 1000),
    FIELD(920, ntc[1].r25, "ohm", 100, 1000000),
    FIELD(921, ntc[1].beta, "K", 500, 10000),
    FIELD(922, ntc[1].series, "ohm", 100, 1000000),
    FIELD(923, ntc[1].high_side, "bool", 0, 1),
    FIELD(924, ntc[1].offset, "degC", -30, 30),
    FIELD(925, ntc[1].tau_ms, "ms", 0, 2000),
    FIELD(926, ntc[1].min_c, "degC", -80, 50),
    FIELD(927, ntc[1].max_c, "degC", 40, 250),
    FIELD(928, ntc[1].warn_c, "degC", 10, 200),
    FIELD(929, ntc[1].reduce_c, "degC", 10, 220),
    FIELD(930, ntc[1].stop_c, "degC", 10, 230),
    FIELD(931, ntc[1].recover_c, "degC", 0, 200),
    FIELD(932, ntc[1].hyst_c, "degC", 0.1, 20),
    FIELD(933, ntc[1].confirm_ms, "ms", 10, 1000),
    FIELD(950, protect.sample_ms, "ms", 5, 50),
    FIELD(951, protect.stale_ms, "ms", 15, 500),
    FIELD(952, protect.rise_s, "1/s", 0.01, 5),
    FIELD(953, protect.continuous_a, "A", 0.01, 1.5),
    FIELD(954, protect.peak_a, "A", 0.02, 1.5),
    FIELD(955, protect.trip_a, "A", 0.03, 6),
    FIELD(956, protect.peak_ms, "ms", 10, 5000),
    FIELD(957, protect.heat_ms, "ms", 100, 120000),
    FIELD(958, protect.cool_ms, "ms", 100, 300000),
    FIELD(959, protect.heat_reset, "1", 0.01, 0.6),
    FIELD(960, protect.stall_ref, "rpm", 1, 5000),
    FIELD(961, protect.stall_speed, "rpm", 0.1, 1000),
    FIELD(962, protect.stall_deg, "deg", 0.01, 1000),
    FIELD(963, protect.stall_ratio, "1", 0.1, 1),
    FIELD(964, protect.stall_ms, "ms", 20, 30000),
    FIELD(965, protect.uv, "V", 1, 48),
    FIELD(966, protect.ov, "V", 2, 50),
    FIELD(967, protect.bus_hyst, "V", 0.01, 10),
    FIELD(968, protect.sum_a, "A", 0.01, 5),
    FIELD(969, protect.sum_ticks, "frame", 1, 2000),
    FIELD(970, protect.reset_ms, "ms", 10, 10000),
    FIELD(971, protect.health_ms, "ms", 10, 250),
    FIELD(972, protect.late_limit, "frame", 1, 100),
    FIELD(973, protect.zero_tol, "count", 1, 1024),
};
const unsigned axis_field_count = sizeof(axis_fields) / sizeof(axis_fields[0]);

/**
 * @brief 检查单精度数的指数位。
 * @param[in] x 待检查值
 * @return 有限值返回 1，无穷大或非数返回 0。
 */
int axis_finite(float x)
{
    uint32_t bits;
    memcpy(&bits, &x, sizeof(bits));
    return (bits & 0x7f800000u) != 0x7f800000u;
}

/**
 * @brief 在按编号升序排列的参数表中二分查找。
 * @param[in] id 参数编号
 * @return 返回字段描述，未找到返回 NULL。
 */
static const AxisField *lookup(uint16_t id)
{
    /* 仅在前台按 ID 查找。表序由主机测试约束，Flash 偏移独立于排序。 */
    unsigned left = 0, right = axis_field_count;
    while (left < right)
    {
        unsigned mid = left + (right - left) / 2;
        if (id == axis_fields[mid].id)
        {
            return &axis_fields[mid];
        }
        if (id < axis_fields[mid].id)
        {
            right = mid;
        }
        else
        {
            left = mid + 1;
        }
    }
    return NULL;
}

/**
 * @brief 检查单个参数的范围及离散取值要求。
 * @param[in] f 字段描述
 * @param[in] value 候选值
 * @return 通过返回 1，否则返回 0。
 */
static int valid(const AxisField *f, float value)
{
    if (!axis_finite(value) || value < f->min || value > f->max)
    {
        return 0;
    }
    if (f->id == 903 || f->id == 923 || f->id == 913 || f->id == 933 || f->id == 950 || f->id == 951 ||
        f->id == 956 || f->id == 964 || (f->id >= 969 && f->id <= 973))
    {
        return (float)(unsigned)value == value;
    }
    if (f->id >= 800 && f->id <= 811 && f->id != 806)
    {
        return (float)(unsigned)value == value;
    }
    if (f->id == 601 || f->id == 604)
    {
        return value == -1 || value == 1;
    }
    if (f->id == 602 || f->id == 609 || (f->id >= 612 && f->id <= 614) || f->id == 619 || f->id == 622)
    {
        return (float)(unsigned)value == value;
    }
    if (f->id >= 510 && f->id <= 513 && value != 0 && value < 50)
    {
        return 0;
    }
    if (f->id == 400 || f->id == 410 || f->id == 420)
    {
        return value == 0 || value == 1;
    }
    if (f->id == 200 || f->id == 201)
    {
        return (float)(unsigned)value == value;
    }
    return 1;
}

/**
 * @brief 按编号读取参数副本中的字段。
 * @param[in] p 参数副本
 * @param[in] id 参数编号
 * @param[out] value 成功时接收字段值
 * @return 通过 value 回填数值，返回读取结果。
 */
AxisResult axis_get(const AxisParams *p, uint16_t id, float *value)
{
    const AxisField *f = lookup(id);
    if (!f)
    {
        return AXIS_UNKNOWN_ID;
    }
    memcpy(value, (const char *)p + f->offset, sizeof(*value));
    return AXIS_OK;
}

/**
 * @brief 按编号检查并修改参数副本。
 * @param[in,out] p 参数副本
 * @param[in] id 参数编号
 * @param[in] value 候选值
 * @return 返回写入结果，成功时只修改指定字段。
 */
AxisResult axis_set(AxisParams *p, uint16_t id, float value)
{
    const AxisField *f = lookup(id);
    if (!f)
    {
        return AXIS_UNKNOWN_ID;
    }
    if (!valid(f, value))
    {
        return AXIS_RANGE;
    }
    memcpy((char *)p + f->offset, &value, sizeof(value));
    return AXIS_OK;
}

/**
 * @brief 按电机型号填入控制、采样、总线和保护默认值。
 * @param[out] p 默认参数
 * @param[in] motor 电机型号
 * @note 将默认值写入 p。
 */
void axis_defaults(AxisParams *p, unsigned motor)
{
    /* 将旧版按拍定义的 Ki 换算为连续增益，电流环按 20 kHz，外环按 100 Hz。 */
    const int large = motor == AXIS_D4006;
    memset(p, 0, sizeof(*p));
    p->current_a = large ? 1.5f : 0.6f;
    p->position_rpm = 200;
    p->max_rpm = 1800;
    p->d = (AxisGains){large ? 0.03f : 0.3f, large ? 2 : 12, 0, 1000, 6};
    p->q = p->d;
    p->speed = (AxisGains){0.12f, 0.15f, 0, 15, p->current_a};
    p->position = (AxisGains){0.85f, 0.15f, 0, 10, p->position_rpm};
    p->speed_hz = p->position_hz = 100;
    p->current_tau_ms = 0.5f;
    p->speed_tau_ms = 50;
    p->position_tau_ms = 100;
    p->ia_gain = p->ib_gain = p->ic_gain = p->bus_gain = 1;
    p->bus_lp_hz = 200;
    p->notch_q = 5;
    /* 仅用于主机仿真和离线调试。板级确认开关默认禁止功率输出。 */
    p->ntc[0].r25 = 10000.0f;
    p->ntc[0].beta = 3380.0f;
    p->ntc[0].series = 10000.0f;
    p->ntc[0].high_side = 0.0f;
    p->ntc[0].offset = 0.0f;
    p->ntc[0].tau_ms = 200.0f;
    p->ntc[0].min_c = -30.0f;
    p->ntc[0].max_c = 150.0f;
    p->ntc[0].warn_c = 60.0f;
    p->ntc[0].reduce_c = 70.0f;
    p->ntc[0].stop_c = 85.0f;
    p->ntc[0].recover_c = 50.0f;
    p->ntc[0].hyst_c = 3.0f;
    p->ntc[0].confirm_ms = 50.0f;
    /* 两路初值相同，保存和标定保持独立。 */
    p->ntc[1] = p->ntc[0];
    p->protect.sample_ms = 10.0f;
    p->protect.stale_ms = 60.0f;
    p->protect.rise_s = 0.3f;
    p->protect.continuous_a = large ? 0.9f : 0.35f;
    p->protect.peak_a = large ? 1.5f : 0.6f;
    p->protect.trip_a = large ? 2.4f : 1.1f;
    p->protect.peak_ms = 100.0f;
    p->protect.heat_ms = 3000.0f;
    p->protect.cool_ms = 10000.0f;
    p->protect.heat_reset = 0.35f;
    p->protect.stall_ref = 40.0f;
    p->protect.stall_speed = 3.0f;
    p->protect.stall_deg = 4.0f;
    p->protect.stall_ratio = 0.8f;
    p->protect.stall_ms = 500.0f;
    p->protect.uv = 8.0f;
    p->protect.ov = 16.0f;
    p->protect.bus_hyst = 1.0f;
    p->protect.sum_a = large ? 0.55f : 0.25f;
    p->protect.sum_ticks = 20.0f;
    p->protect.reset_ms = 300.0f;
    p->protect.health_ms = 100.0f;
    p->protect.late_limit = 3.0f;
    p->protect.zero_tol = 512.0f;
    p->cycle_us = 1000;
    p->rated_ma = 0.0000f;
    p->efficiency = 1.0000f;
    p->torque_limit = 1000.0000f;
    p->accel = 1000.0000f;
    p->decel = 1500.0000f;
    p->quick_decel = 3000.0000f;
    p->torque_slew = 5000.0000f;
    p->follow_deg = 15.0000f;
    p->enable_deg = 0.2500f;
    p->jitter_us = 200.0000f;
    p->stop_ms = 1000.0000f;
    p->following_ms = 50.0000f;
    p->step_deg = 10.0000f;
    p->home_deg = 0.0000f;
    p->timeout_ms = 10;
    p->interpolate = 1;
    p->encoder.bits = 14;
    p->encoder.direction = 1;
    p->encoder.poles = 7;
    p->encoder.ratio = 1;
    p->encoder.output_sign = 1;
    p->encoder.phase_limit = 0.25;
    p->encoder.overspeed = 6000;
    p->encoder.jump = 256;
    p->encoder.bad_limit = 3;
    p->encoder.freeze_ms = 150;
    p->encoder.unlock_rad = 0.6;
    p->encoder.cal_error = 0.2;
    p->encoder.home_tol = 0.05;
    p->kt = 0.01f;
    p->pll_hz = 60;
    p->pll_damping = 0.707f;
    p->dob_hz = 5;
    p->dob_gain = 0.25f;
    p->dob_limit_a = p->ff_limit_a = 0.1f * p->current_a;
}

/**
 * @brief 按实际环路频率离散化 PID 系数。
 * @param[in] g 连续增益
 * @param[in] hz 更新频率
 * @param[in] limit 物理限幅
 * @return 返回积分、微分及积分限幅系数。
 */
static AxisPidCoeffs coefficients(AxisGains g, float hz, float limit)
{
    const float keep = hz / (hz + TAU * g.d_hz);
    AxisPidCoeffs c = {g.kp, 0.5f * g.ki / hz, keep, g.kd * TAU * g.d_hz * keep,
                       fminf(g.i_limit, limit)};
    return c;
}

/**
 * @brief 在前台检查参数间约束并预计算实时控制系数。
 * @param[out] dst 准备好的配置，仅成功后可发布
 * @param[in] p 候选参数
 * @param[in] motor 电机型号
 * @return 返回校验结果，仅 AXIS_OK 时可发布 dst。
 */
AxisResult axis_prepare(AxisConfig *dst, const AxisParams *p, unsigned motor)
{
    if (motor != AXIS_D2208 && motor != AXIS_D4006)
    {
        return AXIS_MODEL;
    }
    for (unsigned i = 0; i < axis_field_count; ++i)
    {
        float v;
        memcpy(&v, (const char *)p + axis_fields[i].offset, sizeof(v));
        if (!valid(&axis_fields[i], v))
        {
            return AXIS_RANGE;
        }
    }
    for (unsigned i = 0; i < 2; ++i)
    {
        const AxisNtcParams *n = &p->ntc[i];
        if (n->min_c >= n->recover_c || n->recover_c + n->hyst_c > n->warn_c ||
            n->warn_c + n->hyst_c > n->reduce_c || n->reduce_c + n->hyst_c > n->stop_c ||
            n->stop_c >= n->max_c)
        {
            return AXIS_LIMIT;
        }
    }
    const AxisProtectionParams *guard = &p->protect;
    const float motor_limit_a = motor == AXIS_D4006 ? 1.5f : 0.6f;
    if (guard->continuous_a >= guard->peak_a || guard->peak_a >= guard->trip_a ||
        guard->peak_a > motor_limit_a)
    {
        return AXIS_LIMIT;
    }
    if (guard->stall_ref <= guard->stall_speed || guard->uv + 2 * guard->bus_hyst >= guard->ov)
    {
        return AXIS_LIMIT;
    }
    if (guard->stale_ms < 3 * guard->sample_ms || guard->health_ms < 2 * guard->sample_ms)
    {
        return AXIS_LIMIT;
    }
    if (guard->heat_ms <= guard->peak_ms || guard->peak_a <= fabsf(p->id_a))
    {
        return AXIS_LIMIT;
    }
    /* 速度环必须整除电流环频率，位置环必须整除速度环频率，才能用整数拍分频。 */
    if (AXIS_HZ % (unsigned)p->speed_hz || (unsigned)p->speed_hz % (unsigned)p->position_hz ||
        p->speed.d_hz >= 0.5f * p->speed_hz || p->position.d_hz >= 0.5f * p->position_hz ||
        p->dob_hz >= 0.5f * p->speed_hz)
    {
        return AXIS_RATE;
    }
    if (p->current_a > motor_limit_a || fabsf(p->id_a) >= p->current_a ||
        p->position_rpm > p->max_rpm || p->dob_limit_a > p->current_a || p->ff_limit_a > p->current_a)
    {
        return AXIS_LIMIT;
    }
    if ((p->dq_ff && (!p->ld || !p->lq || !p->flux)) || ((p->speed_ff || p->dob_on) && !p->inertia))
    {
        return AXIS_MODEL;
    }

    /* 0x60C2 以 100 us 为单位，超时至少覆盖两个过程数据周期。 */
    if ((unsigned)p->cycle_us % 100u || p->timeout_ms * 1000 < 2 * p->cycle_us)
    {
        return AXIS_RATE;
    }
    if (p->enable_deg > p->follow_deg || p->quick_decel < p->decel || p->jitter_us >= p->cycle_us)
    {
        return AXIS_LIMIT;
    }
    dst->cycle_ticks = (uint16_t)((unsigned)p->cycle_us / (1000000u / AXIS_HZ));
    dst->timeout_ticks = (uint16_t)(p->timeout_ms * (AXIS_HZ / 1000u));
    dst->torque_per_unit = p->rated_mnm * 1e-6f;
    const EncoderParams *encoder = &p->encoder;
    if (encoder->speed_cutoff >= p->speed_hz * 0.5f ||
        encoder->cal_v > (motor == AXIS_D4006 ? 0.3f : 2.0f) || encoder->overspeed < p->max_rpm)
    {
        return AXIS_LIMIT;
    }
    if (encoder->jump < encoder->overspeed * (AXIS_COUNTS / (60.0f * AXIS_HZ)) ||
        (!encoder->calibrated && (encoder->motor_valid || encoder->index_valid)))
    {
        return AXIS_LIMIT;
    }
    if (encoder->electric_zero >= TAU || encoder->motor_zero >= TAU || encoder->joint_index >= TAU ||
        (encoder->prediction && !p->pll_on))
    {
        return AXIS_LIMIT;
    }
    if ((encoder->calibrated &&
         (encoder->residual > encoder->cal_error || encoder->repeat_error > encoder->cal_error)))
    {
        return AXIS_LIMIT;
    }
    /* 以传感器测量时刻为起点。滤波使电流对应更早时刻，PWM 则在稍后生效。 */
    dst->sensor_to_current_s =
        (encoder->sensor_us - encoder->read_skew_us - encoder->filter_us) * 1e-6f;
    dst->sensor_to_pwm_s = (encoder->sensor_us - encoder->read_skew_us + encoder->pwm_us) * 1e-6f;
    dst->speed_to_rad_s = TAU * AXIS_HZ / AXIS_COUNTS;
    sense_design(&dst->filters.current_lp, p->current_lp_hz, 0, AXIS_HZ);
    sense_design(&dst->filters.bus_lp, p->bus_lp_hz, 0, AXIS_HZ);
    sense_design(&dst->filters.current_notch, p->current_notch_hz, p->notch_q, AXIS_HZ);
    sense_design(&dst->filters.bus_notch, p->bus_notch_hz, p->notch_q, AXIS_HZ);
    dst->p = *p;
    dst->speed_div = AXIS_HZ / (unsigned)p->speed_hz;
    dst->position_div = AXIS_HZ / (unsigned)p->position_hz;
    dst->v_limit = AXIS_BUS_V * 0.577350269f;
    /* 先为 d 轴给定保留电流余量，再按电流圆计算 q 轴上限。 */
    dst->iq_limit = sqrtf(p->current_a * p->current_a - p->id_a * p->id_a);
    dst->align_v = motor == AXIS_D4006 ? 0.3f : 2.0f;
    dst->d = coefficients(p->d, AXIS_HZ, dst->v_limit);
    dst->q = coefficients(p->q, AXIS_HZ, dst->v_limit);
    dst->speed = coefficients(p->speed, p->speed_hz, dst->iq_limit);
    dst->position = coefficients(p->position, p->position_hz, p->position_rpm);
    dst->current_alpha = 1 / (1 + p->current_tau_ms * (AXIS_HZ / 1000.0f));
    dst->speed_alpha = 1 / (1 + p->speed_tau_ms * p->speed_hz * 0.001f);
    if (encoder->speed_cutoff > 0)
    {
        dst->speed_alpha = 1 - expf(-TAU * encoder->speed_cutoff / p->speed_hz);
    }
    dst->position_alpha = 1 / (1 + p->position_tau_ms * p->position_hz * 0.001f);
    dst->dob_alpha = TAU * p->dob_hz / (p->speed_hz + TAU * p->dob_hz);
    const float wt = TAU * p->pll_hz / AXIS_HZ;
    dst->pll_phase_gain = 2 * p->pll_damping * wt;
    dst->pll_speed_gain = wt * wt;
    dst->inv_kt = 1 / p->kt;
    return AXIS_OK;
}
