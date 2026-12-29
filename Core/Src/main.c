/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : 单轴伺服启动与后台调度
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

#include "bsp.h"
#include "axis_supervisor.h"
extern void ecat_Init(void);
extern void ecat_main(void);
static void keyTask(void);
static void MotorStatus_Indication(void);

/**
 * @brief  校准采样零偏后启动从站，主循环处理通信、标定及按键。
 * @return 正常运行时不返回。
 */
int main(void)
{

    /* USER CODE BEGIN 1 */
    /* USER CODE END 1 */

    /* MCU Configuration--------------------------------------------------------*/

    /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
    HAL_Init();

    /* USER CODE BEGIN Init */
    /* USER CODE END Init */

    /* 配置系统时钟，TIM6 提供毫秒时基。 */
    SystemClock_Config();

    /* USER CODE BEGIN SysInit */

    MX_GPIO_Init(); /* 按键与指示灯 */

    MX_DMA_Init();         /* 配置串口发送和温度采样所需的 DMA 中断 */
    MX_USART3_UART_Init(); /* 调试串口发送 */

    MX_TIM1_Init(); /* 三相互补输出与采样触发 */
    MX_ADC1_Init(); /* 三相电流采样 */
    MX_ADC2_Init(); /* 母线同步采样与温度监测 */
    MX_SPI1_Init(); /* 电机端磁编码器 */

    PrintfLogo();

    bsp_InitKey();

    axis_board_init();
    /* 先提交零偏标定请求，再启动 TIM1 的 CH4 触发采样，此时三相输出关闭。 */
    if (axis_parameter(AXIS_ZERO, 0, NULL) != AXIS_OK)
    {
        Error_Handler();
    }
    bsp_pwm_init();
    /* ADC 中断累计 256 帧，主循环检查稳定性和超时。busy 清零后仍需检查 zero_valid。 */
    while (axis_sense.busy)
    {
        axis_service();
    }
    if (!axis_sense.zero_valid)
    {
        Error_Handler();
    }
#if AXIS_SENSE_ONLY
    debug_print("ADC commissioning only, phase outputs inhibited.\r\n");
    axis_supervisor_begin();
    while (1)
    {
        axis_service();
    }
#endif
    /* 通信初始化不等于电机使能，仍需有效请求并通过保护检查。 */
    MX_SPI3_Init(); /* 连接 LAN9252 */
    ecat_Init();    /* 初始化 EtherCAT 从站协议栈 */
    axis_supervisor_begin();

    debug_print("AxisForge LAN9252 init fault=%u\r\n", axis_esc_fault);
    debug_print("PWM inhibited until qualified enable.\r\n");

    uint32_t scan = HAL_GetTick(), display = scan;
    while (1)
    {
        /* 主循环处理协议栈和参数等后台任务，电流环由 ADC 中断独立推进。 */
        ecat_main();
        axis_service();
        uint32_t now = HAL_GetTick();
        if (now - scan >= 10u)
        {
            scan = now;
            bsp_KeyScan10ms();
        }
        if (now - display >= 50u)
        {
            display = now;
            keyTask();
            MotorStatus_Indication();
        }
    }
}

/**
  * @brief 配置系统时钟
  * @retval None
  */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    /** Configure the main internal regulator output voltage
  */
    HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

    /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48 | RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE; //8MHz
    RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV2;          //8/2=4MHz
    RCC_OscInitStruct.PLL.PLLN = 85;                     //4*85=340MHz
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;          //340/2=170MHz
    RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;          //340/2=170MHz
    RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;          //340/2=170MHz
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    /** Initializes the CPU, AHB and APB buses clocks
  */
    RCC_ClkInitStruct.ClockType =
        RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK; /* 选择 170 MHz 的 PLL 时钟 */
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1; //APB1=170MHz,TIM2-7,USART2-5
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1; //APB2=170MHz,TIM1/8/20,TIM15/16/17,USART1,

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
    {
        Error_Handler();
    }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
 * @brief  TIM6 每毫秒更新 HAL 时基并检查控制任务进度。
 * @param[in] htim 触发中断的定时器句柄
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    /* USER CODE BEGIN Callback 0 */

    /* USER CODE END Callback 0 */

    /* USER CODE BEGIN Callback 1 */
    if (htim->Instance == TIM6) /* 每毫秒更新时基并检查控制进度 */
    {
        HAL_IncTick();
        axis_watchdog_1ms();
    }
    /* USER CODE END Callback 1 */
}

/**
 * @brief  读取一个按键事件并按当前控制权处理。
 * @note   停机键始终有效，切换本地模式前先撤销输出。
 */
static void keyTask(void)
{
    uint8_t key = bsp_GetKey();
    if (!key)
    {
        return;
    }
    if (key == KEY_DOWN_K2)
    {
        axis_net_cancel();
        if (!axis_remote)
        {
            axis_command = (AxisCommand){.mode = axis_command.mode};
        }
        return;
    }
    if (axis_remote || axis_bus.al_state || axis_monitor.calibrating)
    {
        return;
    }
    if (key == SYS_DOWN_K1K2)
    {
        bsp_pwm_switch_off();
        axis_command = (AxisCommand){.mode = (axis_command.mode + 1u) & 3u};
    }
    else if (key == KEY_DOWN_K1)
    {
        if (axis_command.mode == AXIS_POSITION)
        {
            axis_command.degrees = axis_monitor.position;
        }
        bsp_pwm_switch_on();
    }
    else if ((key == KEY_DOWN_K3 || key == KEY_DOWN_K4) && bsp_pwm_is_enable())
    {
        float sign = key == KEY_DOWN_K3 ? 1.0f : -1.0f;
        switch (axis_command.mode)
        {
            case AXIS_MANUAL:
                if (sign * axis_command.vq <= 6)
                {
                    axis_command.vq += sign * 0.5f;
                }
                break;
            case AXIS_SPEED:
                if (sign * axis_command.rpm <= 1700)
                {
                    axis_command.rpm += sign * 100;
                }
                break;
            case AXIS_POSITION:
                if (sign * axis_command.degrees <= 360)
                {
                    axis_command.degrees += sign * 10;
                }
                break;
            default:
                break;
        }
    }
}

/**
 * @brief  在模式变化时更新指示灯。
 * @note   按当前模式编号依次点亮相应数量的指示灯。
 */
static void MotorStatus_Indication(void)
{
    static uint8_t previous = 0xff;
    uint8_t mode = axis_command.mode;
    if (previous == mode)
    {
        return;
    }
    for (uint8_t led = 1; led <= 3; ++led)
    {
        if (led <= mode)
        {
            bsp_LedOn(led);
        }
        else
        {
            bsp_LedOff(led);
        }
    }
    previous = mode;
}

/**
 * @brief  在 ADC1 注入序列完成后汇总本拍采样。
 * @param[in] hadc  触发回调的 ADC 句柄
 * @note   提交三相电流与母线数据，零偏有效且非纯采样模式时推进伺服控制。
 */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance != ADC1)
    {
        return;
    }
    /* 只有 ADC2 报告本次注入序列结束才取母线值，否则保留缺样标记，避免复用旧电压。 */
    uint16_t bus = SENSE_INVALID;
    if (ADC2->ISR & ADC_ISR_JEOS)
    {
        bus = (uint16_t)ADC2->JDR1;
        ADC2->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC; //写1清零，清除状态位
    }
    const uint16_t raw[4] = {(uint16_t)ADC1->JDR1, (uint16_t)ADC1->JDR2, (uint16_t)ADC1->JDR3, bus};
    axis_adc_frame(raw); //将 ADC 原始采样数据处理成控制算法可以使用的物理量。
    if (axis_sense.zero_valid && !AXIS_SENSE_ONLY)
    {
        axis_board_sample();
    }
}

/**
 * @brief  通过调试串口打印固件和板卡信息。
 * @note   启动日志包含硬件版本、电机型号、控制频率与参数版本。
 */
void PrintfLogo(void)
{
    debug_print("AxisForge servo, %u Hz, parameter schema %u\r\n", AXIS_HZ, AXIS_SCHEMA);
    debug_print("-------------------------------------------------------------\r\n");

    debug_print("HW-Version:   V%d.%d.%d\r\n", USER_HW_VERSION_MAIN, USER_HW_VERSION_SUB1,
                USER_HW_VERSION_SUB2);
    debug_print("SW-Version:   V%d.%d.%d\r\n", USER_SW_VERSION_MAIN, USER_SW_VERSION_SUB1,
                USER_SW_VERSION_SUB2);
    debug_print("Motor Select: %s\r\n", MOTOR_NAME);
    debug_print("Current Project is <<AxisForge-EtherCAT-FOC>>\r\n");
    debug_print("--------------Copyright:   (C) 2026 iRobotTribe--------------\r\n\r\n");
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
    /* USER CODE BEGIN Error_Handler_Debug */
    /* User can add his own implementation to report the HAL error return state */
    __disable_irq();
    if (__HAL_RCC_TIM1_IS_CLK_ENABLED())
    {
        TIM1->BDTR &= ~TIM_BDTR_MOE;
    }
    while (1)
    {
    }
    /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
    /* USER CODE BEGIN 6 */
    /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
    /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
