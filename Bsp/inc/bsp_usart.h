/**
 * @file   bsp_usart.h
 * @brief  串口调试输出
 */
#ifndef _BSP_USART_H_
#define _BSP_USART_H_

#define CH_COUNT 6

/* 波形帧依次存放三相电流（A）、三相参考电压（V）和四字节帧尾。 */
struct Frame
{
    float fdata[CH_COUNT];
    unsigned char tail[4];
};
extern volatile struct Frame vofaFrame;

/* 文本打印会等待 DMA 完成，波形帧只提交发送。两者共用 USART3。 */
void debug_print(const char *const fmt, ...);
void vofa_print(void);

#endif
