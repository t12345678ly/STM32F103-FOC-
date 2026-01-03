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
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "../../iqmath/include/IQmathLib.h"
#include "foc.h"
#include "stdio.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

//电机调参

// --- 电机参数
_iq ALIGN_U_D = _IQ(1.0f);          // 对齐阶段D轴电??
_iq ALIGN_U_Q = _IQ(0.0f);          // 对齐阶段Q轴电??
_iq START_U_Q = _IQ(5.0f);          // 对齐完成后施加初始转??

uint16_t PWM_ARR = 99;               // PWM周期，ARR参数
_iq speed = _IQ(0.1);              // 每周期角度增量，越大电机转的越快
_iq TWO_PI_IQ = _IQ(6.283185307f);   // 2*PI
float UDC_VOLTAGE = 12.0f;           // 母线电压
_iq Udc_IQ;
uint32_t ALIGN_TIME_MS = 500;       // 电机对齐时间（ms)

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */


_iq da, db, dc;                       // PWM占空?? Q24
uint8_t align_flag = 1;               // 对齐标志位：1=对齐中，0=完成
uint32_t align_start = 0;             // 对齐??始时间戳

// ?? Q24 格式占空比转换为 PWM CCR ??
uint16_t duty_to_ccr_fast(_iq duty)
{
  int64_t temp = (int64_t)duty * (int64_t)PWM_ARR; // Q24乘ARR
  temp >>= 24;                                      // 转换为整??
  uint16_t ccr = (uint16_t)temp;

  // 限幅，保?? CCR 在有效范??
  if (ccr > PWM_ARR) ccr = PWM_ARR;
  if (ccr < 1) ccr = 1;

  return ccr;
}

//角度限幅
_iq wrap_iq(_iq x, _iq max)
{
  if (x >= max)
    x -= max;
  else if (x < _IQ(0.0f))
    x += max;

  return x;
}

//spwm
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if(align_flag)
  {
    u_d = ALIGN_U_D;  // 使用全局参数
    u_q = ALIGN_U_Q;

    if(align_start == 0)
      align_start = HAL_GetTick();
    else if((HAL_GetTick() - align_start) > ALIGN_TIME_MS)
    {
      align_flag = 0;      // 对齐完成
      u_d = _IQ(0.0f);     // 释放D轴电??
      u_q = START_U_Q;     // 使用全局初始转矩
    }
    return;
  }

    // --- ??环旋?? ---
  theta = wrap_iq(theta + speed, TWO_PI_IQ);

  ipark();          // 逆Park变换
  iclarke();        // Clarke变换

  // 计算占空?? Q24
  da = _IQ(0.5f) + _IQdiv(u_a, _IQ(24.0f));
  db = _IQ(0.5f) + _IQdiv(u_b, _IQ(24.0f));
  dc = _IQ(0.5f) + _IQdiv(u_c, _IQ(24.0f));

  // 更新PWM寄存??
  TIM2->CCR1 = duty_to_ccr_fast(da);
  TIM2->CCR2 = duty_to_ccr_fast(db);
  TIM2->CCR3 = duty_to_ccr_fast(dc);
}

// //svpwm
// void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
// {
//   if(align_flag)
//   {
//     u_d = ALIGN_U_D;  // 使用全局参数
//     u_q = ALIGN_U_Q;
//
//     if(align_start == 0)
//       align_start = HAL_GetTick();
//     else if((HAL_GetTick() - align_start) > ALIGN_TIME_MS)
//     {
//       align_flag = 0;      // 对齐完成
//       u_d = _IQ(0.0f);     // 释放D轴电??
//       u_q = START_U_Q;     // 使用全局初始转矩
//     }
//     return;
//   }
//
//   // ????
//   theta = wrap_iq(theta + speed, TWO_PI_IQ);
//
//   ipark();          // 逆Park变换
//   svpwm();
//
//   // 更新PWM寄存??
//   TIM2->CCR1 = duty_to_ccr_fast(t_a);
//   TIM2->CCR2 = duty_to_ccr_fast(t_b);
//   TIM2->CCR3 = duty_to_ccr_fast(t_c);
// }


int _write(int file, char *ptr, int len) {
  (void)file;
  HAL_UART_Transmit(&huart1, (uint8_t *)ptr, len, 0xffff);
  return len;
}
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

/**
  * @brief  The application entry point.
  * @retval int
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

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */

  /* 启动定时器和PWM输出 */
  HAL_TIM_Base_Start_IT(&htim1);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
  HAL_GPIO_WritePin(ENABLE_GPIO_Port, ENABLE_Pin, GPIO_PIN_SET);

  align_flag = 1;
  align_start = 0;
  Udc_IQ = _IQ(UDC_VOLTAGE);
  /* USER CODE END 2 */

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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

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

#ifdef  USE_FULL_ASSERT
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
