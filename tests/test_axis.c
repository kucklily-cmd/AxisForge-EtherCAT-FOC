/* 仅使用主机构造的可复现样本，不依赖 STM32 头文件和真实 PWM。 */
#include "axis_control.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

#define TAU 6.28318530718f
#define CLOSE(x, y, tol) assert(fabsf((x) - (y)) <= (tol))

static const AxisSample still = {.bus_v = 12, .valid = 1};

static AxisConfig prepare(AxisParams p)
{
    AxisConfig c;
    assert(axis_prepare(&c, &p, AXIS_D2208) == AXIS_OK);
    return c;
}

static void run(AxisState *s, const AxisConfig *c, AxisCommand cmd,
                AxisSample sample, unsigned n)
{
    for (unsigned i = 0; i < n; ++i) {
        axis_tick(s, c, cmd, sample);
        assert(!s->fault);
        assert(hypotf(s->vd, s->vq) <= c->v_limit + 1e-5f);
        assert(fabsf(s->loops.target_iq) <= c->iq_limit + 1e-6f);
        assert(fabsf(s->volts.u) <= AXIS_BUS_V / 2 + 1e-5f);
        assert(fabsf(s->volts.v) <= AXIS_BUS_V / 2 + 1e-5f);
        assert(fabsf(s->volts.w) <= AXIS_BUS_V / 2 + 1e-5f);
    }
}

static void parameters(void)
{
    AxisParams p;
    AxisConfig c;
    float value;
    axis_defaults(&p, AXIS_D4006);
    assert(axis_prepare(&c, &p, AXIS_D4006) == AXIS_OK);
    assert(c.align_v == 0.3f && c.iq_limit == 1.5f);
    assert(axis_prepare(&c, &p, AXIS_D2208) == AXIS_LIMIT);
    axis_defaults(&p, AXIS_D2208);
    c = prepare(p);
    assert(c.align_v == 2 && c.iq_limit == 0.6f);
    assert(c.speed_div == 200 && c.position_div == 200);
    CLOSE(2 * c.q.half_ki_dt, 0.0006f, 1e-8f);
    CLOSE(2 * c.speed.half_ki_dt, 0.0015f, 1e-8f);
    assert(!p.pll_on && !p.dob_on && !p.speed_ff && !p.position_ff && !p.dq_ff);
    assert(axis_field_count * sizeof(float) == sizeof(p));
    for (unsigned i = 0; i < axis_field_count; ++i) {
        const AxisField *f = &axis_fields[i];
        if (i) assert(axis_fields[i-1].id < f->id);
        for (unsigned j = 0; j < i; ++j) {
            assert(axis_fields[j].id != f->id);
            assert(axis_fields[j].offset != f->offset);
        }
        assert(axis_get(&p, f->id, &value) == AXIS_OK);
        assert(value >= f->min && value <= f->max);
        assert(axis_set(&p, f->id, NAN) == AXIS_RANGE);
        assert(axis_set(&p, f->id, INFINITY) == AXIS_RANGE);
        assert(axis_set(&p, f->id, value) == AXIS_OK);
    }
    assert(axis_set(&p, 0xffff, 0) == AXIS_UNKNOWN_ID);
    assert(axis_get(&p, 0xffff, &value) == AXIS_UNKNOWN_ID);
    assert(axis_set(&p, 400, 0.5f) == AXIS_RANGE && !p.pll_on);
    assert(axis_set(&p, 200, 123.5f) == AXIS_RANGE && p.speed_hz == 100);
    assert(axis_set(&p, 200, 300) == AXIS_OK);
    assert(axis_prepare(&c, &p, AXIS_D2208) == AXIS_RATE);
    p.speed_hz = 500;
    p.position_hz = 200;
    assert(axis_prepare(&c, &p, AXIS_D2208) == AXIS_RATE);
    p.position_hz = 100;
    p.speed.d_hz = 250;
    assert(axis_prepare(&c, &p, AXIS_D2208) == AXIS_RATE);
    p.speed.d_hz = 15;
    p.id_a = p.current_a;
    assert(axis_prepare(&c, &p, AXIS_D2208) == AXIS_LIMIT);
    p.id_a = 0;
    p.dq_ff = 1;
    assert(axis_prepare(&c, &p, AXIS_D2208) == AXIS_MODEL);
    p.dq_ff = 0;
    p.dob_on = 1;
    assert(axis_prepare(&c, &p, AXIS_D2208) == AXIS_MODEL);
    p.dob_on = 0;
    p.speed_ff = 1;
    assert(axis_prepare(&c, &p, AXIS_D2208) == AXIS_MODEL);
    p.speed_ff = 0;
    p.kt = NAN;
    assert(axis_prepare(&c, &p, AXIS_D2208) == AXIS_RANGE);
}

static void alignment_and_faults(void)
{
    AxisParams p;
    axis_defaults(&p, AXIS_D2208);
    AxisConfig c = prepare(p);
    AxisState s = {0};
    AxisCommand cmd = {.enabled = 1, .mode = AXIS_MANUAL, .vq = 1};
    AxisSample in = {.bus_v = 12, .valid = 1, .count = 250};
    axis_tick(&s, &c, cmd, in);
    assert(!s.aligned && s.vd == 0 && s.vq == 0 && s.encoder.trip == ENC_CONFIG);
    s = (AxisState){0};
    p.encoder.calibrated = 1;
    c = prepare(p);
    run(&s, &c, cmd, in, 1);
    assert(s.aligned && s.vq == 1);
    for (int n = 1; n <= 3; ++n) {
        axis_tick(&s, &c, cmd, (AxisSample){0});
        assert(!s.active && s.fault == (n == 3));
        assert(s.volts.u == 0 && s.volts.v == 0 && s.volts.w == 0);
    }
    axis_tick(&s, &c, cmd, in);
    assert(s.fault && !s.active);
    cmd.enabled = 0;
    axis_tick(&s, &c, cmd, (AxisSample){.bus_v = 12, .valid = 1, .count = AXIS_COUNTS});
    assert(s.fault);
    s.encoder.trip = 0;
    s.fault = 0;
    run(&s, &c, cmd, in, 1);
    assert(!s.active && s.vq == 0 && s.vd == 0);
    cmd.enabled = 1;
    cmd.vq = NAN;
    axis_tick(&s, &c, cmd, in);
    assert(s.fault && s.vq == 0);
}

static void schedule_and_modes(void)
{
    AxisParams p;
    axis_defaults(&p, AXIS_D2208);
    p.encoder.calibrated = 1;
    p.speed_hz = 500;
    p.position_hz = 100;
    p.position_ff = 1;
    p.position.kp = p.position.ki = 0;
    AxisConfig c = prepare(p);
    AxisState s = {.aligned = 1};
    s.encoder.homed = 1;
    AxisCommand cmd = {.enabled = 1, .mode = AXIS_POSITION, .degrees = 50};
    for (unsigned n = 1; n <= AXIS_HZ; ++n) {
        run(&s, &c, cmd, still, 1);
        assert(s.speed_updates == n / 40 && s.position_updates == n / 200);
    }
    assert(s.loops.target_rpm == 0);
    cmd.degrees += 0.6f;
    run(&s, &c, cmd, still, 200);
    CLOSE(s.loops.target_rpm, 10, 1e-4f);
    CLOSE(s.loops.target_iq, c.iq_limit, 1e-6f);
    cmd.mode = AXIS_SPEED;
    cmd.rpm = -1;
    run(&s, &c, cmd, still, 39);
    assert(!s.loops.position.initialized && !s.loops.speed.initialized);
    assert(s.loops.target_iq == 0);
    run(&s, &c, cmd, still, 1);
    assert(s.loops.target_iq < 0 && s.loops.speed.integral < 0);
    cmd.mode = AXIS_TORQUE;
    cmd.torque_nm = 0.003f;
    run(&s, &c, cmd, still, 1);
    CLOSE(s.loops.target_iq, 0.3f, 1e-6f);
    assert(s.loops.speed.integral == 0 && s.loops.q.integral > 0);
    cmd.enabled = 0;
    run(&s, &c, cmd, still, 1);
    assert(!s.active && s.loops.q.integral == 0 && !s.loops.q.initialized);
    assert(s.volts.u == 0 && s.volts.v == 0 && s.volts.w == 0);
}

static void pid_and_limits(void)
{
    AxisParams p;
    axis_defaults(&p, AXIS_D2208);
    p.encoder.calibrated = 1;
    p.current_tau_ms = 0;
    p.q.kd = 0.001f;
    AxisConfig c = prepare(p);
    AxisState s = {.aligned = 1};
    AxisCommand cmd = {.enabled = 1, .mode = AXIS_TORQUE};
    run(&s, &c, cmd, still, 1);
    cmd.torque_nm = 0.004f;
    run(&s, &c, cmd, still, 1);
    assert(s.loops.q.derivative == 0);
    AxisSample current = {.bus_v = 12, .valid = 1, .ib = 0.1f, .ic = -0.1f};
    run(&s, &c, cmd, current, 1);
    const float d = s.loops.q.derivative;
    assert(d < 0);
    run(&s, &c, cmd, current, 1);
    CLOSE(s.loops.q.derivative, d * c.q.d_keep, 1e-5f);

    p.id_a = 0.36f;
    p.d.kp = p.q.kp = 100;
    p.q.kd = 0;
    c = prepare(p);
    CLOSE(c.iq_limit, 0.48f, 1e-6f);
    axis_reconfigure(&s);
    cmd.torque_nm = 10;
    run(&s, &c, cmd, still, 1000);
    CLOSE(s.loops.target_iq, c.iq_limit, 1e-6f);
    CLOSE(hypotf(s.vd, s.vq), c.v_limit, 1e-5f);
    CLOSE(s.loops.q.integral, 0, 1e-5f);
    CLOSE(s.loops.d.integral, 0, 1e-5f);
    cmd.torque_nm = -10;
    run(&s, &c, cmd, still, 1);
    assert(s.vq < 0);
    cmd.torque_nm = 0;
    run(&s, &c, cmd, still, 2);
    CLOSE(s.vq, 0, 0.001f);
}

/* 模拟转子每拍正反移动 4 个计数并施加已知 q 轴负载，三相平衡电流独立于固件坐标变换生成。 */
static void tracking_and_compensation(int direction)
{
    AxisParams p;
    axis_defaults(&p, AXIS_D2208);
    p.encoder.calibrated = 1;
    p.current_tau_ms = p.speed_tau_ms = p.position_tau_ms = 0;
    p.pll_on = p.dq_ff = p.speed_ff = p.dob_on = 1;
    p.speed.kp = p.speed.ki = p.d.kp = p.d.ki = p.q.kp = p.q.ki = 0;
    p.ld = 0.0003f;
    p.lq = 0.0005f;
    p.flux = 0.001f;
    p.inertia = 1e-5f;
    p.friction = 1e-5f;
    p.dob_gain = 0.5f;
    p.dob_limit_a = 0.2f;
    AxisConfig c = prepare(p);
    AxisState s = {.aligned = 1};
    const int step = direction * 4;
    const float rpm = step * (60.0f * AXIS_HZ / AXIS_COUNTS);
    const float wm = rpm * TAU / 60, we = wm * AXIS_POLE_PAIRS;
    const float iq = direction * 0.3f, id = 0.1f;
    AxisCommand cmd = {.enabled = 1, .mode = AXIS_SPEED, .rpm = rpm};
    for (int i = 0; i <= (int)AXIS_HZ; ++i) {
        unsigned count = (unsigned)(i * step) % AXIS_COUNTS;
        float a = TAU * (count * AXIS_POLE_PAIRS % AXIS_COUNTS) / AXIS_COUNTS;
        float u = id * cosf(a) - iq * sinf(a);
        float v = id * cosf(a - TAU / 3) - iq * sinf(a - TAU / 3);
        run(&s, &c, cmd, (AxisSample){u, v, -u-v, (uint16_t)count, 1, 12}, 1);
        assert(s.encoder.pll_phase >= 0 && s.encoder.pll_phase < AXIS_COUNTS);
        assert(s.encoder.position_counts == i * step);
        if (i > (int)AXIS_HZ / 2) CLOSE(s.rpm, rpm, 0.2f);
    }
    CLOSE(s.vd, -we * p.lq * iq, 1e-3f);
    CLOSE(s.vq, we * (p.ld * id + p.flux), 1e-3f);
    const float friction_a = wm * p.friction / p.kt;
    const float disturbance_a = (iq - friction_a) * p.dob_gain;
    CLOSE(s.loops.ff_a, friction_a, 1e-4f);
    CLOSE(s.loops.dob_a, disturbance_a, 1e-3f);
    CLOSE(s.loops.target_iq, friction_a + disturbance_a, 1e-3f);
    const int64_t old_count = s.encoder.position_counts;
    axis_reconfigure(&s);
    assert(s.encoder.position_counts == old_count && s.aligned && !s.active);
    assert(s.loops.ff_a == 0 && s.loops.dob_a == 0 && s.loops.load_nm == 0);
}

static void phase_and_gaps(void)
{
    AxisParams p;
    axis_defaults(&p, AXIS_D2208);
    p.encoder.calibrated = 1;
    p.speed_tau_ms = 0;
    AxisConfig c = prepare(p);
    AxisState s = {.aligned = 1};
    AxisCommand cmd = {.enabled = 1, .mode = AXIS_MANUAL, .vq = 6};
    AxisSample in = still;
    /* 7 与 16384 互质，因此遍历过程覆盖所有归约后的相位。 */
    for (unsigned i = 0; i < AXIS_COUNTS; ++i) {
        in.count = (uint16_t)i;
        run(&s, &c, cmd, in, 1);
        float angle = ((i * AXIS_POLE_PAIRS) % AXIS_COUNTS) * (TAU / AXIS_COUNTS);
        AxisVoltage ref = axis_modulate(angle, 0, 6);
        CLOSE(s.volts.u, ref.u, 0.00001f);
        CLOSE(s.volts.v, ref.v, 0.00001f);
        CLOSE(s.volts.w, ref.w, 0.00001f);
    }
    axis_tick(&s, &c, cmd, (AxisSample){0});
    for (unsigned i = 1; i <= c.speed_div; ++i) {
        in.count = (uint16_t)i;
        run(&s, &c, cmd, in, 1);
    }
    CLOSE(s.rpm, 60.0f * AXIS_HZ / AXIS_COUNTS, 0.001f);
    assert(s.encoder.position_counts == AXIS_COUNTS + c.speed_div);
}

static void noise_response(void)
{
    AxisParams p;
    axis_defaults(&p, AXIS_D2208);
    p.encoder.calibrated = 1;
    p.current_lp_hz = 1000;
    p.bus_notch_hz = 2000;
    AxisConfig c = prepare(p);
    AxisHistory lp = {0}, notch = {0}, bus = {0};
    float lp_peak = 0, notch_peak = 0, bus_peak = 0;
    for (int i = 0; i < 4000; ++i) {
        float ripple = sinf(TAU * (i % 10) / 10.0f);
        float y = sense_filter(&c.filters.current_lp, &lp, 1 + ((i & 1) ? 0.1f : -0.1f));
        float v = sense_filter(&c.filters.bus_notch, &notch, 12 + ripple);
        float u = sense_filter(&c.filters.bus_lp, &bus, 12 + ripple);
        if (i > 2000) {
            lp_peak = fmaxf(lp_peak, fabsf(y - 1));
            notch_peak = fmaxf(notch_peak, fabsf(v - 12));
            bus_peak = fmaxf(bus_peak, fabsf(u - 12));
        }
    }
    assert(lp_peak < 0.0001f && notch_peak < 0.001f && bus_peak < 0.012f);
    assert(axis_set(&p, 510, 10) == AXIS_RANGE);
    assert(axis_set(&p, 512, 10000) == AXIS_RANGE);
    assert(axis_set(&p, 514, 0) == AXIS_RANGE);
    assert(axis_set(&p, 503, 0) == AXIS_RANGE);
    AxisState s = {.aligned = 1};
    AxisCommand cmd = {.enabled = 1, .mode = AXIS_TORQUE};
    for (int i = 0; i < 500; ++i)
        run(&s, &c, cmd, (AxisSample){(i & 1) ? 0.4f : -0.4f, -0.2f, 0.2f, 0, 1, 12}, 1);
    CLOSE(s.ia, 0, 0.0001f);
    CLOSE(s.ib, -0.2f, 0.0001f);
    CLOSE(s.ic, 0.2f, 0.0001f);
}

static void live_bus(void)
{
    AxisConfig c;
    AxisParams p;
    axis_defaults(&p,AXIS_D2208);
    p.q.kp=100;
    assert(axis_prepare(&c,&p,AXIS_D2208)==AXIS_OK);
    AxisState s={0};
    AxisCommand cmd={.enabled=1,.mode=AXIS_TORQUE,.torque_nm=.005f};
    for (unsigned i=0;i<3;i++) {
        float bus=9+3*i;
        float limit=fminf(c.v_limit,bus/sqrtf(3));
        axis_drive(&s,&c,cmd,(AxisSample){.bus_v=bus});
        CLOSE(s.vq,limit,1e-5f);
        assert(axis_compare(0,4250/bus,4250)==2125);
        uint32_t count=axis_compare(2,4250/bus,4250);
        CLOSE(((float)count/4250-.5f)*bus,2,.004f);
    }
    /* 速度环在降额下抵消主站偏置，第二拍不应反向。 */
    cmd=(AxisCommand){.enabled=1,.mode=AXIS_SPEED,.rpm=-100,.supervised=1,
                      .current_cap=.08f,.iq_cap=.08f,.bias_nm=.002f};
    for (unsigned i=0;i<c.speed_div+3u;++i) {
        axis_drive(&s,&c,cmd,still);
        if (i>=c.speed_div-1u) CLOSE(s.applied_iq,-.08f,1e-6f);
        CLOSE(s.loops.q.previous_error, s.applied_iq-s.iq, 1e-6f);
    }
    /* 降额和转矩限幅必须直接改变 q 轴 PI 及其输出，不能只更新监控量。 */
    p.q.kp=2;
    p.q.ki=0;
    assert(axis_prepare(&c,&p,AXIS_D2208)==AXIS_OK);
    s=(AxisState){0};
    cmd=(AxisCommand){.enabled=1,.mode=AXIS_TORQUE,.torque_nm=.004f,.supervised=1,
                      .current_cap=.08f,.iq_cap=.08f};
    axis_drive(&s,&c,cmd,still);
    CLOSE(s.vq,.16f,1e-6f);
    cmd.torque_cap_nm=.0003f;
    axis_drive(&s,&c,cmd,still);
    CLOSE(s.vq,.06f,1e-6f);
    cmd.iq_cap=0;
    axis_drive(&s,&c,cmd,still);
    CLOSE(s.vq,0,1e-6f);
    cmd.mode=AXIS_MANUAL;
    cmd.vq=-9;
    axis_drive(&s,&c,cmd,(AxisSample){.bus_v=9});
    CLOSE(s.vq,-9/sqrtf(3),1e-5f);
    const float invalid[]={0,NAN,INFINITY,8,16,-1};
    for (unsigned i=0;i<sizeof(invalid)/sizeof(*invalid);++i) {
        AxisState bad={0};
        axis_drive(&bad,&c,cmd,(AxisSample){.bus_v=invalid[i]});
        assert(bad.fault && !bad.active && !bad.vq && !bad.volts.u && bad.encoder.trip==ENC_BUS);
    }
}

int main(void)
{
    live_bus();
    noise_response();
    parameters();
    alignment_and_faults();
    schedule_and_modes();
    pid_and_limits();
    tracking_and_compensation(1);
    tracking_and_compensation(-1);
    phase_and_gaps();
    puts("axis_control + axis_params: PASS");
    return 0;
}
