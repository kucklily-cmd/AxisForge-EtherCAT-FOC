#ifndef TEST_BSP_H
#define TEST_BSP_H

#include <stdint.h>
#include <stdlib.h>

#define AXIS_SENSE_ONLY 0
#define AXIS_PROTECTION_CONFIRMED 1
#define TIM_BDTR_MOE (1u<<15)
#define AXIS_USE_HW_TRIP 0
#define AXIS_USE_IWDG 0
#define I_SCALE 0.003f
#define U_SCALE 0.012f
extern uint32_t board_tick;
static inline uint32_t HAL_GetTick(void) { return board_tick; }
#define PWM_FREQUENCY 20000u
#define MT6701_COUNTER_MAX 16384u
#define M_POLE_PAIRS 7u
#define TIMER1_CLK_MHz 170u
#define USER_MOTOR 1u
#define USER_HW_VERSION_MAIN 1u
#define USER_HW_VERSION_SUB1 4u

#define TIM_CCER_CC1E  (1u << 0)
#define TIM_CCER_CC1NE (1u << 2)
#define TIM_CCER_CC2E  (1u << 4)
#define TIM_CCER_CC2NE (1u << 6)
#define TIM_CCER_CC3E  (1u << 8)
#define TIM_CCER_CC3NE (1u << 10)
#define TIM_CCER_CC4E  (1u << 12)
#define CoreDebug_DEMCR_TRCENA_Msk (1u << 24)
#define DWT_CTRL_CYCCNTENA_Msk 1u
typedef struct {
    uint32_t compare[3], BDTR, CCER, DEMCR, CTRL, CYCCNT, ipsr, mask, pwm;
    uint16_t count;
    int bad;
} MockBoard;
extern MockBoard board;
#define TIM1 (&board)
#define CoreDebug (&board)
#define DWT (&board)


extern uint16_t test_ntc[2];
extern int test_dma;
static inline int bsp_adc_temperature_poll(uint16_t raw[2],uint32_t *stamp,int request)
{
    raw[0]=test_ntc[0]; raw[1]=test_ntc[1]; *stamp=board_tick;
    return request ? test_dma : 0;
}

static inline uint32_t __get_IPSR(void) { return board.ipsr; }
static inline uint32_t __get_PRIMASK(void) { return board.mask; }
static inline void __disable_irq(void) { board.mask = 1; }
static inline void __set_PRIMASK(uint32_t mask) { board.mask = mask; }
static inline void __DMB(void) {}
static inline void Error_Handler(void) { abort(); }
static inline int bsp_pwm_is_enable(void) { return board.pwm; }
static inline EncoderStatus bsp_encoder_read(uint16_t *count)
{
    *count = board.count;
    return board.bad ? ENC_CRC : ENC_OK;
}
static inline void bsp_pwm_switch_on(void) { if (axis_pwm_allowed()) { board.pwm = 1; board.CCER |= AXIS_PHASES; } }
static inline void bsp_pwm_switch_off(void) { board.pwm = 0; board.CCER &= ~AXIS_PHASES; }
static inline void bsp_pwm_write(AxisVoltage phase, float bus)
{
    float scale = bus>0 ? 4250/bus : 0;
    board.compare[0]=axis_compare(phase.u,scale,4250);
    board.compare[1]=axis_compare(phase.v,scale,4250);
    board.compare[2]=axis_compare(phase.w,scale,4250);
}
#endif
