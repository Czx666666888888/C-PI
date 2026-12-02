/* ===== 实际可调参数区：修改下面的值即可生效；保持现有初值 ===== */
#define BOOT_STRAIGHT_SPEED_MPS 0.2f /* 车体前进测试速度，m/s；负值反向 */
#define BOOT_STRAIGHT_DURATION_MS 3000U /* 直行持续时间，ms；到时停车 */
/* 以下BOOT_HOLD_X/Y为位置保持备用值，本轮定时直行不使用。 */
#define BOOT_HOLD_X_M 0.0f /* KEY保持目标X，m，世界+X向左 */
#define BOOT_HOLD_Y_M 1.0f /* KEY保持目标Y，m，世界+Y前进 */
#define BOOT_KEY_DEBOUNCE_MS 20 /* 启动按键消抖，ms */
#define BOOT_SETTLE_MS 300 /* 启动等待，ms */
#define CHASSIS_LOOP_DT_S      0.002f /* 底盘更新dt，s；与底盘任务周期同步 */
#define CHASSIS_FORWARD_SPEED  0.25f /* 历史蓝色动作速度，m/s */
/* ===== 参数区结束；以下为接口依赖和实现 ===== */

/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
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
#include "ops_navigation.h"
#include "robot_control_config.h"
#include "cmsis_os.h"
#include "adc.h"
#include "can.h"
#include "dma.h"
#include "i2c.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "chassis_can.h"
#include "chassis.h"
#include "X_V2.h"
#include "bsp_can.h"
#include "6020_pid.h"
#include "OLED.h"
#include "bsp_adc.h"
#include "ist8310driver.h"
#include "BMI088driver.h"
#include "SG90.h"
#include "usb_cpi.h"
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
void MX_FREERTOS_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
fp32  ist8310_mag[3];              /* IST8310 磁力计三轴数据 (μT), DefaultTask 中更新 */
volatile uint8_t ist8310_data_ready = 0;  /* DRDY 中断标志, ISR 置位 / 任务清0 */
uint8_t ist8310_init_status;        /* ist8310_init() 返回值, 0=正常 */
uint8_t bmi088_init_status;         /* BMI088_init() 返回值, 0=正常 */

/**
  * @brief  GPIO 外部中断回调 (IST8310 DRDY / KEY)
  * @param  GPIO_Pin: 触发中断的引脚号
  * @retval 无
  */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    /* KEY 按键：无操作，按键仅在 main() 启动门控中使用 */
    if (GPIO_Pin == IST8310_DRDY_Pin)
    {
        ist8310_data_ready = 1;  /* 仅置标志，I2C 读取在任务上下文中完成 */
    }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
/* 直接底盘测试：main登记一次，StartTask04在底盘ready后周期调用下面函数。
 * 只用chassis.c的chassis_forward：车体前进0.2m/s，持续3000ms后发0停车。
 * 使用车体/轮速闭环及OPS回传的HWT101航向保持；不调用OPS运动导航，不做XY位置保持。
 * 不在main中阻塞等待3秒：CAN及chassis_update要等FreeRTOS任务启动后运行。
 */
#if CPI_CHASSIS_STRAIGHT_TEST
volatile uint32_t g_chassis_straight_test_state; /* 0等底盘/OPS、1运行、2结束、3中止 */
static uint32_t chassis_straight_started_at;

static void chassis_straight_test_init(void)
{
  g_chassis_straight_test_state = 0U;
  chassis_straight_started_at = 0U;
}

/* 仅StartTask04调用，避免多个任务同时改底盘目标。 */
void chassis_straight_test_poll(uint32_t now, uint8_t ready)
{
  if (!ready)
  {
    chassis_forward(0.0f);
    if (g_chassis_straight_test_state == 1U) g_chassis_straight_test_state = 3U;
    return;
  }
  if (g_chassis_straight_test_state == 0U)
  {
    chassis_straight_started_at = now;
    g_chassis_straight_test_state = 1U;
  }
  if (g_chassis_straight_test_state == 1U &&
      (uint32_t)(now - chassis_straight_started_at) >= BOOT_STRAIGHT_DURATION_MS)
    g_chassis_straight_test_state = 2U;

  chassis_forward(g_chassis_straight_test_state == 1U ? BOOT_STRAIGHT_SPEED_MPS : 0.0f);
}
#endif

int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_ADC3_Init();
  MX_TIM1_Init();
  MX_TIM4_Init();
  MX_TIM8_Init();
  MX_USART1_UART_Init();
  MX_USART3_UART_Init();
  MX_USART6_UART_Init();
  MX_I2C2_Init();
  MX_I2C3_Init();
  MX_SPI1_Init();
  MX_CAN1_Init();
  MX_CAN2_Init();
  /* USER CODE BEGIN 2 */
  USB_CPI_Init(); /* 先枚举，仍保留原KEY门控；未启动任务前不会执行颜色动作。 */
  /* ═══════════════════════════════════════════════════════════════════
   * 按键启动门控（对齐 6.key_exit）
   * 上电后在此等待 PA0 按下 → PB14 拉高 → 延时 300ms → 启动全部流程
   * ═══════════════════════════════════════════════════════════════════ */
  {
    GPIO_InitTypeDef key_gpio = {0};

    /* PB14 初始化为推挽输出低电平 */
    key_gpio.Pin   = GPIO_PIN_14;
    key_gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    key_gpio.Pull  = GPIO_NOPULL;
    key_gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &key_gpio);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);

    /* LED3(PH10) 闪烁表示等待按键 */
    HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, GPIO_PIN_SET);

    /* 等待按键按下（PA0 上拉，按下为低电平）*/
    while (HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin) != GPIO_PIN_RESET);
    HAL_Delay(BOOT_KEY_DEBOUNCE_MS);   /* 消抖 */
    while (HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin) != GPIO_PIN_RESET);

    HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, GPIO_PIN_RESET);

    /* 拉高 PB14，延时 300ms 后启动全部流程 */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_SET);
    HAL_Delay(BOOT_SETTLE_MS);
  }

  /* --- CAN filters: bank 0 (GM6020) + bank 1 (chassis/lift) --- */
  can_filter_init();                                        /* GM6020 yaw motor: filter bank 0 → FIFO0 */
  chassis_can_filter_init();                                /* Chassis/lift motors: filter bank 1 → FIFO1 */
  /* CAN Start / ActivateNotification 已移至 Chassis_Task 开头（FreeRTOS 启动后执行）*/
  gimbal_PID_init();                                        /* GM6020 云台 PID 初始化 */
  SG90_Init();                                              /* SG90 夹爪舵机初始化 (TIM1_CH1, PE9, 50Hz) */
  OLED_Init();                                              /* 2.42吋 OLED 初始化 (PF1/PF0 软件 I2C) */
  init_vrefint_reciprocal();                                /* ADC 内部基准电压校准 */
  ist8310_init_status = ist8310_init();                     /* IST8310 磁力计初始化 (I2C3, DRDY PG3), 保存返回值 */
#if !CPI_CHASSIS_STRAIGHT_TEST
  bmi088_init_status = BMI088_init();                       /* BMI088 陀螺仪+加速度计初始化 (SPI1, CS=PA4/PB0), 保存返回值 */
#endif
  /* USER CODE END 2 */

#if CPI_CHASSIS_STRAIGHT_TEST
  chassis_straight_test_init();
#endif

  /* Call init function for freertos objects (in cmsis_os2.c) */
  MX_FREERTOS_Init();

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 6;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7; /* 336MHz/7=48MHz USB，CPU仍为168MHz。 */
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM2 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM2)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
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
