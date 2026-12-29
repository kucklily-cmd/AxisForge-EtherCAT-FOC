/* 链接板级、参数和控制模块，用 tests/mock 替代 STM32 板级驱动。实际存储格式另由 test_store.c 验证。 */
#include "axis_board.h"
#include "axis_supervisor.h"
#include "axis_store.h"
#include "bsp.h"
#include <assert.h>
#include <math.h>
#include <stddef.h>
#include "axis_calibration.h"
#include <stdio.h>
#include <string.h>

MockBoard board;
uint32_t board_tick;
uint16_t test_ntc[2]={2048,2048};
int test_dma=1;
static AxisParams flash;

static void start_monitor(void)
{
    board.BDTR=TIM_BDTR_MOE;
    board.CCER=TIM_CCER_CC4E;
    axis_supervisor_begin();
    for (int i=0;i<3;++i) {
        board_tick+=10;
        axis_service();
        axis_adc_frame((uint16_t[]){2000,2010,2020,1000});
        axis_supervisor_ms();
    }
    assert(axis_guard.ready);
}
static int present, fail_save, saves;

static void check_io(uint32_t size, uint32_t profile)
{
    assert(size == sizeof(flash));
    assert(profile == ((AXIS_SCHEMA << 24) | 0x00010104u));
    assert(!board.ipsr && !board.mask);
}

int axis_store_load(void *data, uint32_t size, uint32_t profile)
{
    if (profile == 0x02010104u) {
        assert(size == offsetof(AxisParams, encoder));
        if (present != 2) return 0;
    } else if (profile == 0x03010104u) {
        assert(size == offsetof(AxisParams, cycle_us));
        if (present != 3) return 0;
    } else if (profile == 0x04010104u) {
        assert(size == offsetof(AxisParams, ntc));
        if (present != 4) return 0;
    } else {
        check_io(size, profile);
        if (present > 1) return 0;
    }
    if (!present) return 0;
    memcpy(data, &flash, size);
    return 1;
}

int axis_store_save(const void *data, uint32_t size, uint32_t profile)
{
    check_io(size, profile);
    ++saves;
    /* 模拟擦写 Flash 期间中断请求开启 PWM，此时必须拒绝使能。 */
    board.ipsr = 1;
    assert(!axis_pwm_allowed());
    assert(axis_parameter(AXIS_APPLY, 0, NULL) == AXIS_CONTEXT);
    axis_board_sample();
    assert(!axis_pwm_allowed());
    board.ipsr = 0;
    if (fail_save) return 0;
    memcpy(&flash, data, size);
    present = 1;
    return 1;
}

static void post(uint32_t op, uint16_t id, float value, AxisResult expected)
{
    axis_mailbox.id = id;
    axis_mailbox.value = value;
    axis_mailbox.request = op;
    axis_service();
    assert(axis_mailbox.request == AXIS_IDLE);
    assert(axis_mailbox.result == (uint32_t)expected);
    assert(board.mask == 0);
}

static void check_kp(float applied, float draft)
{
    post(AXIS_READ, 100, 0, AXIS_OK);
    assert(axis_mailbox.value == applied);
    post(AXIS_READ_DRAFT, 100, 0, AXIS_OK);
    assert(axis_mailbox.value == draft);
}

static void expect_busy(void)
{
    post(AXIS_APPLY, 0, 0, AXIS_BUSY);
    post(AXIS_SAVE, 0, 0, AXIS_BUSY);
    assert(axis_monitor.revision == 2 && saves == 0);
    assert(!axis_pwm_allowed());
}

int main(void)
{
    board.CCER = TIM_CCER_CC4E;
    axis_board_init();
    assert(!axis_monitor.loaded_at_boot && axis_monitor.revision == 1);
    assert(!axis_pwm_allowed());
    post(AXIS_ZERO, 0, 0, AXIS_OK);
    assert(axis_sense.busy && !axis_pwm_allowed());
    for (int i = 0; i < 256; ++i)
        axis_adc_frame((uint16_t[]){2048, 2050, 2040, 1000});
    axis_service();
    assert(axis_sense.result == AXIS_OK && !axis_pwm_allowed());
    assert(axis_sense.zero[1] == 2050 && axis_sense.zero[2] == 2040);
    assert(axis_monitor.revision == 2);
    float base;
    assert(axis_parameter(AXIS_READ, 100, &base) == AXIS_OK);
    assert(base != 0.25f);
    post(AXIS_WRITE, 100, 0.25f, AXIS_OK);
    post(AXIS_WRITE, 100, -1, AXIS_RANGE);
    post(AXIS_RELOAD, 0, 0, AXIS_STORAGE);
    post(AXIS_WRITE, 65535, 1, AXIS_UNKNOWN_ID);
    post(UINT32_MAX, 0, 0, AXIS_BAD_OP);
    check_kp(base, 0.25f);

    board.ipsr = 1;
    assert(axis_parameter(AXIS_WRITE, 100, &base) == AXIS_CONTEXT);
    assert(axis_parameter(AXIS_SAVE, 0, NULL) == AXIS_CONTEXT);
    board.ipsr = 0;
    board.CCER |= AXIS_PHASES; board.pwm = 1;
    expect_busy();
    board.CCER &= ~AXIS_PHASES; board.pwm = 0;
    board.CCER |= TIM_CCER_CC3NE;
    expect_busy();
    board.CCER = TIM_CCER_CC4E;
    check_kp(base, 0.25f);
    axis_remote = 1;
    post(AXIS_SAVE, 0, 0, AXIS_BUSY);
    axis_remote = 0;

    /* 单项参数合格后，发布前还需通过环路频率的联合校验。 */
    post(AXIS_WRITE, 200, 333, AXIS_OK);
    post(AXIS_APPLY, 0, 0, AXIS_RATE);
    assert(axis_monitor.revision == 2);
    check_kp(base, 0.25f);
    post(AXIS_WRITE, 200, 100, AXIS_OK);
    post(AXIS_APPLY, 0, 0, AXIS_OK);
    axis_service();
    assert(axis_monitor.revision == 3);
    check_kp(0.25f, 0.25f);

    post(AXIS_DEFAULTS, 0, 0, AXIS_OK);
    check_kp(0.25f, base);
    fail_save = 1;
    post(AXIS_SAVE, 0, 0, AXIS_STORAGE);
    assert(!axis_pwm_allowed() && !present);
    fail_save = 0;
    post(AXIS_SAVE, 0, 0, AXIS_OK);
    assert(!axis_pwm_allowed() && saves == 2 && flash.d.kp == 0.25f);
    assert(axis_monitor.samples == 2);
    post(AXIS_APPLY, 0, 0, AXIS_OK);
    post(AXIS_RELOAD, 0, 0, AXIS_OK);
    check_kp(base, 0.25f);
    post(AXIS_DISCARD, 0, 0, AXIS_OK);
    check_kp(base, base);

    /* 先模拟从有效记录启动，再模拟记录可读但参数组合不合格的情况。 */
    axis_monitor = (AxisMonitor){0};
    axis_board_init();
    assert(axis_monitor.loaded_at_boot);
    check_kp(0.25f, 0.25f);
    flash.speed_hz = 333;
    axis_monitor = (AxisMonitor){0};
    axis_board_init();
    assert(!axis_monitor.loaded_at_boot);
    check_kp(base, base);
    board.CYCCNT = 9000;
    axis_irq_timing(100);
    assert(axis_monitor.overruns == 1 && axis_monitor.peak_cycles == 8900);
    board.CYCCNT = 18000;
    axis_irq_timing(16000);
    assert(axis_monitor.peak_jitter == 7400);
    assert(axis_monitor.late_intervals == 1 && axis_monitor.cycles == 2000);
    board.CCER |= AXIS_PHASES; board.pwm = 1;
    post(AXIS_ZERO, 0, 0, AXIS_BUSY);
    board.CCER &= ~AXIS_PHASES; board.pwm = 0;
    post(AXIS_ZERO, 0, 0, AXIS_OK);
    for (unsigned i = 0; i < 256; ++i)
        axis_adc_frame((uint16_t[]){2000, 2010, 2020, SENSE_INVALID});
    axis_service();
    assert(axis_sense.zero_valid && !axis_sense.bus_valid);
    assert(isnan(axis_sense.bus_raw_v) && isnan(axis_sense.bus_v));
    for (unsigned ch = 0; ch < 4; ++ch) {
        post(AXIS_GAIN, 500 + ch, ch == 3 ? 13.2f : (ch == 1 ? -0.33f : 0.33f), AXIS_OK);
        assert(!axis_pwm_allowed());
        for (unsigned i = 0; i < 256; ++i)
            axis_adc_frame((uint16_t[]){1900, 2110, 1920, 1000});
        axis_service();
        assert(axis_sense.result == AXIS_OK);
        post(AXIS_READ_DRAFT, 500 + ch, 0, AXIS_OK);
        assert(fabsf(axis_mailbox.value - 1.1f) < 0.00001f);
        post(AXIS_READ, 500 + ch, 0, AXIS_OK);
        assert(axis_mailbox.value == 1);
    }
    post(AXIS_APPLY, 0, 0, AXIS_OK);
    axis_adc_frame((uint16_t[]){1900, 2110, 1920, 1000});
    assert(fabsf(axis_sense.amps[0] - 0.33f) < 1e-5f);
    assert(fabsf(axis_sense.amps[1] + 0.33f) < 1e-5f);
    assert(fabsf(axis_sense.amps[2] - 0.33f) < 1e-5f);
    assert(fabsf(axis_sense.bus_v - 13.2f) < 0.001f);
    post(AXIS_GAIN, 500, -0.33f, AXIS_OK);
    for (unsigned i = 0; i < 256; ++i)
        axis_adc_frame((uint16_t[]){1900, 2110, 1920, 1000});
    axis_service();
    assert(axis_sense.result == AXIS_REFERENCE);
    post(AXIS_ZERO, 0, 0, AXIS_OK);
    for (unsigned i = 0; i < 256; ++i)
        axis_adc_frame((uint16_t[]){2000, 2010, (i & 1) ? 2050 : 2000, 1000});
    axis_service();
    assert(axis_sense.result == AXIS_UNSTABLE && axis_sense.zero[2] == 2020);
    post(AXIS_ZERO, 0, 0, AXIS_OK);
    board_tick += 101;
    axis_service();
    assert(axis_sense.result == AXIS_TIMEOUT && !axis_sense.busy);
    assert(!axis_sense.zero_valid && !axis_pwm_allowed());
    post(AXIS_ZERO, 0, 0, AXIS_OK);
    for (unsigned i=0; i<256; ++i)
        axis_adc_frame((uint16_t[]){2000,2010,2020,1000});
    axis_service();
    assert(axis_sense.zero_valid);
    board.CYCCNT = 0;
    board.count = 1200;
    axis_adc_frame((uint16_t[]){2000, 2010, 2020, 1000});
    for (unsigned i = 0; i < 64; ++i) axis_board_sample();
    assert(!axis_pwm_allowed());
    post(AXIS_WRITE, 609, 1, AXIS_RANGE);
    post(AXIS_CAL_START, 6701, 0, AXIS_REFERENCE);
    post(AXIS_WRITE, 625, 0.1f, AXIS_OK);
    post(AXIS_APPLY, 0, 0, AXIS_OK);
    start_monitor();
    post(AXIS_CAL_START, 0, 0, AXIS_REFERENCE);
    post(AXIS_CAL_START, 6701, 0, AXIS_OK);
    assert(board.pwm && axis_monitor.calibrating);
    post(AXIS_SAVE, 0, 0, AXIS_BUSY);
    post(AXIS_CAL_ABORT, 0, 0, AXIS_OK);
    axis_board_sample();
    assert(!board.pwm && axis_monitor.fault);
    post(AXIS_ACK, 6701, 0, AXIS_OK);
    axis_board_sample();
    post(AXIS_CAL_START, 6701, 0, AXIS_OK);
    for (unsigned i = 0; i < 73000; ++i) {
        int j = i < 5000 ? 0 : (int)(i - 5000) / 2000;
        if (j > 16) j = 33 - j;
        board.count = 1200 + (uint16_t)lroundf(j * (1024.0f / 7));
        axis_board_sample();
    }
    assert(!board.pwm && !axis_monitor.fault);
    axis_service();
    post(AXIS_READ_DRAFT, 609, 0, AXIS_OK);
    assert(axis_mailbox.value == 1 && !axis_pwm_allowed());
    post(AXIS_APPLY, 0, 0, AXIS_OK);
    for (unsigned i = 0; i < 64; ++i) axis_board_sample();
    assert(axis_pwm_allowed());
    post(AXIS_MOTOR_ZERO, 6701, 0, AXIS_OK);
    post(AXIS_APPLY, 0, 0, AXIS_OK);
    post(AXIS_JOINT_ZERO, 6701, 0, AXIS_OK);
    post(AXIS_APPLY, 0, 0, AXIS_OK);
    for (unsigned i = 0; i < 64; ++i) axis_board_sample();
    post(AXIS_HOME, 6701, 0, AXIS_OK);
    assert(axis_monitor.homed && fabsf(axis_monitor.mechanical_rad) < 1e-6f);
    post(AXIS_SAVE, 0, 0, AXIS_OK);
    assert(flash.encoder.calibrated && flash.encoder.index_valid);
    board.CCER |= AXIS_PHASES; board.pwm = 1;
    axis_board_sample();
    axis_trace.request = 1;
    for (unsigned i = 0; i < AXIS_TRACE_N; ++i) {
        axis_adc_frame((uint16_t[]){1900, 2110, 2020, 1000});
        axis_irq_start += 8500;
        board.CYCCNT = axis_irq_start;
        axis_board_sample();
    }
    assert(axis_trace.status == 2 && axis_trace.count == AXIS_TRACE_N);
    assert(fabsf(axis_records[12].ia - 0.33f) < 1e-5f);
    axis_trace.request=4;
    axis_trace.stride=1;
    for (unsigned i=0;i<AXIS_TRACE_N;++i) {
        axis_irq_start+=8500;
        board.CYCCNT=axis_irq_start;
        axis_board_sample();
    }
    assert(axis_trace.status==2 && axis_trace.count==AXIS_TRACE_N);
    assert(axis_records[1].cycles-axis_records[0].cycles==8500);
    assert(axis_records[1023].ib==axis_monitor.iq);
    board.CCER &= ~AXIS_PHASES; board.pwm = 0;
    axis_trace.request = 2;
    axis_board_sample();
    assert(axis_trace.status == 4 && !axis_trace.count);
    board.CCER |= AXIS_PHASES; board.pwm = 1;
    axis_board_sample();
    assert(axis_trace.status == 1 && axis_trace.count == 1);
    board.CCER &= ~AXIS_PHASES; board.pwm = 0;
    axis_board_sample();
    assert(axis_trace.status == 3);
    axis_trace.stride = 1;
    axis_trace.request = 3;
    for (unsigned i = 0; i < AXIS_TRACE_N; ++i) {
        axis_irq_start += 8500;
        board.CYCCNT = axis_irq_start;
        axis_board_sample();
    }
    assert(axis_trace.status == 2 && axis_records[998].phase_count == board.count);
    board.CCER |= AXIS_PHASES; board.pwm = 1;
    axis_watchdog_1ms();
    axis_watchdog_1ms();
    assert(axis_monitor.trip == ENC_DEADLINE && !board.pwm && !axis_monitor.homed);
    axis_board_init();
    assert(axis_monitor.loaded_at_boot == 1 && !axis_monitor.homed);
    post(AXIS_READ, 609, 0, AXIS_OK);
    assert(axis_mailbox.value == 1);
    post(AXIS_WRITE, 700, 1, AXIS_OK);
    post(AXIS_READ_DRAFT, 609, 0, AXIS_OK);
    assert(!axis_mailbox.value);
    post(AXIS_DISCARD, 0, 0, AXIS_OK);
    post(AXIS_ZERO, 0, 0, AXIS_OK);
    for (int i = 0; i < 256; ++i)
        axis_adc_frame((uint16_t[]){2000, 2010, 2020, 1000});
    axis_service();
    for (int i = 0; i < 65; ++i) axis_board_sample();
    start_monitor();
    axis_command.mode = AXIS_POSITION;
    bsp_pwm_switch_on();
    assert(!board.pwm && axis_monitor.aligned && !axis_monitor.homed);
    post(AXIS_HOME, 6701, 0, AXIS_OK);
    bsp_pwm_switch_on();
    assert(board.pwm);
    board.bad = 1;
    axis_board_sample();
    assert(board.pwm && !axis_monitor.fault && !axis_monitor.volts.u);
    axis_board_sample();
    axis_board_sample();
    assert(!board.pwm && axis_monitor.trip == ENC_CRC && !axis_monitor.homed);
    post(AXIS_ACK, 6701, 0, AXIS_REFERENCE);
    board.bad = 0;
    for (int i = 0; i < 65; ++i) axis_board_sample();
    assert(axis_monitor.fault && !axis_pwm_allowed());
    post(AXIS_ACK, 6701, 0, AXIS_OK);
    assert(!axis_monitor.fault && !board.pwm);
    post(AXIS_CAL_CLEAR, 6701, 0, AXIS_OK);
    post(AXIS_APPLY, 0, 0, AXIS_OK);
    axis_board_sample();
    assert(!axis_monitor.aligned && !axis_pwm_allowed());
    post(AXIS_RELOAD, 0, 0, AXIS_OK);
    post(AXIS_APPLY, 0, 0, AXIS_OK);
    for (int i = 0; i < 65; ++i) axis_board_sample();
    assert(axis_monitor.aligned && !axis_monitor.homed);
    /* 通过网络邮箱驱动板级控制拍，覆盖新会话残留使能字和运动中退出 OP 的情况。 */
    axis_bus.al_state=4;
    bsp_pwm_switch_on();
    assert(!board.pwm);
    axis_bus.al_state=8;
    axis_net_enter(1);
    AxisRx frame={.mode=LINK_CSV};
    const unsigned words[]={15,6,7,15};
    for (unsigned i=0;i<4;++i) {
        frame.control=(uint16_t)words[i];
        axis_net_receive(frame,i*170000,0);
        axis_net_sync(i*170000);
        axis_net_cycle();
        axis_board_sample();
        assert(board.pwm==(i==3));
    }
    axis_net_leave(BUS_TIMEOUT);
    assert(!board.pwm && !axis_command.enabled);
    axis_net_enter(1);
    axis_net_receive(frame,900000,0);
    axis_net_cycle();
    axis_board_sample();
    assert(!board.pwm && axis_net_feedback().error==BUS_TIMEOUT);
    axis_net_leave(0);
    axis_net_init();
    bsp_pwm_switch_on();
    assert(board.pwm);
    board.CYCCNT = axis_irq_start + 4250;
    axis_board_sample();
    assert(axis_monitor.trip == ENC_DEADLINE && !board.pwm);
    present = 4;
    axis_board_init();
    assert(axis_monitor.loaded_at_boot == 4 && axis_config()->p.protect.sample_ms==10);
    present = 3;
    axis_board_init();
    assert(axis_monitor.loaded_at_boot == 3);
    post(AXIS_READ, 609, 0, AXIS_OK);
    assert(axis_mailbox.value == 1);
    post(AXIS_READ, 800, 0, AXIS_OK);
    assert(axis_mailbox.value == 1000);
    post(AXIS_WRITE, 800, 2000, AXIS_OK);
    post(AXIS_READ_DRAFT, 609, 0, AXIS_OK);
    assert(axis_mailbox.value==1);
    present = 2;
    axis_board_init();
    assert(axis_monitor.loaded_at_boot == 2);
    post(AXIS_READ, 609, 0, AXIS_OK);
    assert(!axis_mailbox.value);
    post(AXIS_READ, 500, 0, AXIS_OK);
    assert(fabsf(axis_mailbox.value - 1.1f) < 1e-5f);
    puts("axis_board: PASS");
    extern void test_protocol(void);
    test_protocol();
    board=(MockBoard){0};
    present=4;
    axis_board_init();
    assert(axis_monitor.loaded_at_boot==4);
    start_monitor();
    test_ntc[0]=520;
    for (int i=0;i<9;++i) {
        board_tick+=10;
        axis_service();
        axis_adc_frame((uint16_t[]){2000,2010,2020,1000});
        axis_supervisor_ms();
    }
    assert(axis_guard.physical & PF_BIT(PF_MOTOR));
    axis_net_sample();
    extern void test_temperature_emcy(void);
    test_temperature_emcy();
    assert(!axis_supervisor_ack(0));
    test_ntc[0]=2048;
    for (int i=0;i<1500;++i) {
        ++board_tick;
        axis_service();
        axis_adc_frame((uint16_t[]){2000,2010,2020,1000});
        axis_supervisor_ms();
    }
    assert(!axis_guard.slow && (axis_guard.physical & PF_BIT(PF_MOTOR)));
    assert(!bsp_pwm_is_enable() && !axis_supervisor_permit());
    assert(axis_supervisor_ack(0));
    assert(!axis_guard.physical && !bsp_pwm_is_enable());
    puts("Cooling / manual acknowledgement / no restart: PASS");
    test_dma=0;
    for (int i=0;i<65;++i) {
        ++board_tick;
        axis_adc_frame((uint16_t[]){2000,2010,2020,1000});
        axis_service();
        axis_supervisor_ms();
    }
    uint32_t sensors=PF_BIT(PF_MOTOR_NTC)|PF_BIT(PF_BOARD_NTC);
    assert((axis_guard.faults.latched&sensors)==sensors && !axis_supervisor_permit());
    test_dma=-1;
    board_tick+=10;
    axis_service();
    assert(axis_guard.dma_errors);
    puts("V4 migration / temperature timeout / DMA failure: PASS");
    return 0;
}
