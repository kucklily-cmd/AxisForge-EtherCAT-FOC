/*************************************************************************************************
*   File Name            : bsp_spi_mt6701.c
*   File Descriptions    : board support package for mt6701 motor encoder
*   Kernel Architecture  : Cortex-M4
*   MCU Series           : STM32G474
*
*   (c) Copyright 2026-2036 iRobotTribe Technology Co.,Ltd.
*   All Rights Reserved.
*
*   iRobotTribe Confidential. This software is owned or controlled by iRobotTribe and may only be
*   used strictly in accordance with the applicable license terms. By expressly
*   accepting such terms or by downloading, installing, activating and/or otherwise
*   using the software, you are agreeing that you have read, and that you agree to
*   comply with and are bound by, such license terms. If you do not agree to be
*   bound by the applicable license terms, then you may not retain, install,
*   activate or otherwise use the software.
*
*   Revision History:
*
*   Version     Date          Author           Descriptions
*   ---------   ----------    ------------     ---------------
*   0.0.1       2026-3-17     iRobotTribe       First version;

*************************************************************************************************/
#include "bsp_spi_mt6701.h"
#include "spi.h"

#define MT6701_CS_LOW()					GPIOD->BSRR = ((uint32_t)GPIO_PIN_2 << 16U) 
#define MT6701_CS_HIGH()				GPIOD->BSRR = GPIO_PIN_2

volatile SpiSensor_Typedef mt6701_sensor = {0};
/*
*********************************************************************************************************
 * 函 数 名: calculate_crc
 * 功能说明: 校验读取的原始数据是否正确。
 * 形    参: data: 原始数据。
 * 返 回 值: crc计算结果。
 * 说    明: 单次输入6bit数据。
*********************************************************************************************************
*/
uint8_t calculate_crc(uint32_t data)
{
  uint8_t crc = 0;
  uint32_t polynomial = 0x43; // (X^6 + X + 1)多项式

  // (D[13:0] 和 Mg[3:0])
  for (int i = 17; i >= 0; i--)
  {
    uint8_t bit = (data >> i) & 1;
    crc <<= 1;
    if ((crc >> 6) ^ bit)
    {
      crc ^= polynomial;
    }
    crc &= 0x3F;//6bit crc
  }
  return crc;
}
/*
*********************************************************************************************************
 * 函 数 名: bsp_spi_mt6701_get
 * 功能说明: 通过SPI从MT6701获取角度数据。
 * 形    参: none。
 * 返 回 值: 0: 成功，1: 失败。
 * 说    明: 读取数据并进行CRC校验，最多尝试3次。校验失败返回错误。
*********************************************************************************************************
*/
static uint8_t bsp_spi_mt6701_get(void)
{
	uint8_t data_r[3]={0};
    
	// 尝试最多3次读取数据，直到CRC校验通过
	for (uint8_t i = 0; i < 3; i++)
	{
		MT6701_CS_LOW();  // 使能片选
        if(HAL_SPI_Receive(&hspi1,data_r,3,10) != HAL_OK)
        {
            return 1;  // 失败
        }
		MT6701_CS_HIGH();  // 禁能片选

		// 合并接收到的数据
		mt6701_sensor.data_raw.value = (uint32_t)(data_r[0]<<16 | data_r[1]<<8 | data_r[2]);
		/* 没有检测到磁信号 */
		if (mt6701_sensor.data_raw.value == 0x0000)
		{
			return 1;  // 失败
		}
		// CRC校验
		if (calculate_crc(mt6701_sensor.data_raw.value>>6) == mt6701_sensor.data_raw.bitfield.crc_result)
		{
			break;  // 校验通过，退出循环
		}
	}
    return 0;  // 成功
}


void bsp_spi_mt6701_update(uint32_t ts_us)
{
    int32_t  cnt_diff = 0;
    uint16_t cnt_now = 0U;
    
    if(0 == bsp_spi_mt6701_get())
    {
        mt6701_sensor.error_raw = 0;//no error
        cnt_now = mt6701_sensor.data_raw.bitfield.angle_data;
        cnt_diff = cnt_now - mt6701_sensor.data_last.bitfield.angle_data;
        if(cnt_diff > (int32_t)MT6701_COUNTER_HALF)
        {
            cnt_diff -= MT6701_COUNTER_MAX;
        }
        else if(cnt_diff < -(int32_t)MT6701_COUNTER_HALF)
        {
            cnt_diff += MT6701_COUNTER_MAX;
        }
        mt6701_sensor.data_last = mt6701_sensor.data_raw;
        
        mt6701_sensor.pulse_sum += cnt_diff;
        mt6701_sensor.period_sum += ts_us; //function called in 50us
        mt6701_sensor.elec_angle = ((cnt_now*M_POLE_PAIRS)%MT6701_COUNTER_MAX)*0.0219726F;//*360.0F/16384.0F;
		mt6701_sensor.mech_angle = cnt_now*0.0219726F;	
    }
    else
    {
        mt6701_sensor.error_raw = 1;//error
    };
    
    //encoder error check
    if(mt6701_sensor.error_raw != mt6701_sensor.error_valid)
    {
        if(mt6701_sensor.error_filter_cnt > 0)
        {
            mt6701_sensor.error_filter_cnt--;
        }
        else
        {
            mt6701_sensor.error_valid = mt6701_sensor.error_raw;
        }
    }
    else
    {
        mt6701_sensor.error_filter_cnt = 5;
    }
}
uint32_t bsp_spi_mt6701_raw_cnt(void)
{
    return (uint32_t)mt6701_sensor.data_raw.bitfield.angle_data;
}

float bsp_spi_mt6701_elec_angle(void)
{
    return mt6701_sensor.elec_angle;
}

float bsp_spi_mt6701_mech_angle(void)
{
    return mt6701_sensor.mech_angle;
}

void bsp_spi_mt6701_get_sum(int32_t *pulse, int32_t *period)
{
    *pulse = mt6701_sensor.pulse_sum;
    *period = mt6701_sensor.period_sum;
}
void bsp_spi_mt6701_clear_sum(void)
{
	mt6701_sensor.pulse_sum = 0U;//set to zero after calc speed
	mt6701_sensor.period_sum = 1U;//set to 1 for divide 0
}

/************************************ iRobotTribe (END OF FILE) ************************************/
