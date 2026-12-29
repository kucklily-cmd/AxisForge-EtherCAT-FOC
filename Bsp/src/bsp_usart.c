/**
 * @file   bsp_usart.c
 * @brief  串口调试输出
 */
#include "bsp.h"
#include "usart.h"

volatile struct Frame vofaFrame = {.tail = {0x00, 0x00, 0x80, 0x7f}};

/**
 * @brief  格式化调试文本并等待串口 DMA 发送完毕。
 * @param[in] fmt  格式串
 * @note   通过 USART3 输出，等待期间不可用于控制中断。
 */
void debug_print(const char *const fmt, ...)
{
    char str[256];
    uint16_t len;
    va_list args;

    memset((char *)str, 0, sizeof(char) * 256);
    va_start(args, fmt);
    vsnprintf((char *)str, 255, (char const *)fmt, args);
    va_end(args);

    len = strlen((char *)str);
    HAL_UART_Transmit_DMA(&huart3, (uint8_t *)str, len);
    while (huart3.gState != HAL_UART_STATE_READY)
    {
    } // 等待UART发送完成，状态变成空闲
}

/**
 * @brief  组装三相电流与三相参考电压的波形帧。
 * @note   提交串口 DMA 发送，不等待完成。
 */
void vofa_print(void)
{
    vofaFrame.fdata[0] = axis_monitor.ia;
    vofaFrame.fdata[1] = axis_monitor.ib;
    vofaFrame.fdata[2] = axis_monitor.ic;
    vofaFrame.fdata[3] = axis_monitor.volts.u;
    vofaFrame.fdata[4] = axis_monitor.volts.v;
    vofaFrame.fdata[5] = axis_monitor.volts.w;
    HAL_UART_Transmit_DMA(&huart3, (uint8_t *)(&vofaFrame), sizeof(vofaFrame));
}
