/**
 * @file   bsp_led.c
 * @brief  状态指示灯控制
 */
#include "bsp_led.h"

/**
 * @brief  点亮指定指示灯。
 * @param[in] _no  灯号（1～3）
 * @note   将对应引脚置高。
 */
void bsp_LedOn(uint8_t _no)
{
    if (_no == 1)
    {
        HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_SET);
    }
    else if (_no == 2)
    {
        HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET);
    }
    else if (_no == 3)
    {
        HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, GPIO_PIN_SET);
    }
}

/**
 * @brief  熄灭指定指示灯。
 * @param[in] _no  灯号（1～3）
 * @note   将对应引脚置低。
 */
void bsp_LedOff(uint8_t _no)
{
    if (_no == 1)
    {
        HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_RESET);
    }
    else if (_no == 2)
    {
        HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_RESET);
    }
    else if (_no == 3)
    {
        HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, GPIO_PIN_RESET);
    }
}

/**
 * @brief  翻转指定指示灯。
 * @param[in] _no  灯号（1～3）
 * @note   翻转对应引脚的输出电平。
 */
void bsp_LedToggle(uint8_t _no)
{
    if (_no == 1)
    {
        HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
    }
    else if (_no == 2)
    {
        HAL_GPIO_TogglePin(LED2_GPIO_Port, LED2_Pin);
    }
    else if (_no == 3)
    {
        HAL_GPIO_TogglePin(LED3_GPIO_Port, LED3_Pin);
    }
}

/**
 * @brief  读取指示灯引脚电平。
 * @param[in] _no  灯号（1～3）
 * @return 高电平返回 1，低电平或无效灯号返回 0。
 */
uint8_t bsp_IsLedOn(uint8_t _no)
{
    if (_no == 1)
    {
        if (HAL_GPIO_ReadPin(LED1_GPIO_Port, LED1_Pin))
        {
            return 1;
        }
        else
        {
            return 0;
        }
    }
    else if (_no == 2)
    {
        if (HAL_GPIO_ReadPin(LED2_GPIO_Port, LED2_Pin))
        {
            return 1;
        }
        else
        {
            return 0;
        }
    }
    else if (_no == 3)
    {
        if (HAL_GPIO_ReadPin(LED3_GPIO_Port, LED3_Pin))
        {
            return 1;
        }
        else
        {
            return 0;
        }
    }
    else
    {
        return 0;
    }
}
