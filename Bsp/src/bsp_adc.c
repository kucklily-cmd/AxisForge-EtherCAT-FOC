/**
 * @file   bsp_adc.c
 * @brief  ADC2 温度采样与母线电压读取
 */
#include "bsp_adc.h"
#include <math.h>

#include "axis_board.h"
#include "axis_supervisor.h"

static volatile uint16_t pair[2];
static volatile uint8_t ready, failed, busy;
static volatile uint32_t completed;

/**
 * @brief  发布一组已完成的双路温度采样。
 * @param[in] dma   HAL 回调句柄
 * @note   记录毫秒时间戳，置就绪标志并释放忙标志。
 */
static void complete(DMA_HandleTypeDef *dma)
{
    (void)dma;
    completed = HAL_GetTick();
    __DMB();
    ready = 1;
    busy = 0;
}

/**
 * @brief  锁存温度采样的 DMA 错误。
 * @param[in] dma   HAL 回调句柄
 * @note   置失败标志，后续轮询报告异常。
 */
static void dma_fault(DMA_HandleTypeDef *dma)
{
    (void)dma;
    failed = 1;
}

/**
 * @brief  为 ADC2 规则组配置双通道 DMA 接收。
 * @note   注册回调并启动 DMA，启动失败时置错误标志。
 * @note   校准后、开启注入组前配置一次。规则组不启用 ADC2 EOC/OVR 中断，
 *       独立 DMA TC 每次仅交付一个双通道帧，绝不从此处清除 JEOS。
 */
void bsp_adc_temperature_init(void)
{
    DMA_HandleTypeDef *d = hadc2.DMA_Handle;
    d->XferCpltCallback = complete;
    d->XferHalfCpltCallback = NULL;
    d->XferErrorCallback = dma_fault;
    if (HAL_DMA_Start_IT(d, (uint32_t)&ADC2->DR, (uint32_t)pair, 2) != HAL_OK)
    {
        failed = 1;
        return;
    }
    ADC2->CFGR |= ADC_CFGR_DMAEN | ADC_CFGR_DMACFG;
}

/**
 * @brief  取走上一组温度样本，按需启动下一组转换。
 * @param[out] raw 电机及板温 ADC 采样码
 * @param[out] stamp  采样时间戳（ms）
 * @param[in] request  非零时请求采样
 * @return 有新数据时写 raw 和 stamp（ms）并返回 1，无新数据返回 0，异常返回 -1。
 * @note   只有前台会触发下一次扫描。上一帧未取走时 DMA 不会复写。
 */
int bsp_adc_temperature_poll(uint16_t raw[2], uint32_t *stamp, int request)
{
    if (failed || (ADC2->ISR & ADC_ISR_OVR) || hadc2.DMA_Handle->ErrorCode)
    {
        return -1;
    }
    int fresh = ready;
    if (fresh)
    {
        __DMB();
        raw[0] = pair[0];
        raw[1] = pair[1];
        *stamp = completed;
        ready = 0;
    }
    if (request && !busy && !ready && !(ADC2->CR & ADC_CR_ADSTART))
    {
        busy = 1;
        ADC2->CR |= ADC_CR_ADSTART;
    }
    return fresh;
}

/**
 * @brief  读取最近一次校准和滤波后的母线电压。
 * @return 返回电压（V），样本无效时返回 NAN。
 */
float bsp_adc_bus_voltage(void)
{
    return axis_sense.bus_valid ? axis_sense.bus_v : NAN;
}

/**
 * @brief  读取驱动板温度。
 * @return 返回温度（℃），无效或过期时返回 NAN。
 */
float bsp_adc_drv_temperature(void)
{
    return axis_temperature_read(1);
}

/**
 * @brief  读取电机温度。
 * @return 返回温度（℃），无效或过期时返回 NAN。
 */
float bsp_adc_motor_temperature(void)
{
    return axis_temperature_read(0);
}
