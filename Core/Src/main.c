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
#include "can.h"
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "drv_can.h"
#include "dvc_DJI_M3508.h"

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
Struct_RM_Motor_M3508 LF_M3508;
Struct_RM_Motor_M3508 LB_M3508;
Struct_RM_Motor_M3508 RB_M3508;
Struct_RM_Motor_M3508 RF_M3508;

volatile float LF_Torque = 0.0f;
volatile float LB_Torque = 0.0f;
volatile float RB_Torque = 0.0f;
volatile float RF_Torque = 0.0f;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void DJI_RM_CAN_Callback(Struct_CAN_Rx_Buffer *Rx_Buffer);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void DJI_RM_CAN_Callback(Struct_CAN_Rx_Buffer *Rx_Buffer)
{
  switch (Rx_Buffer->Header.StdId)
  {
    case (0x201):
      {
        DJI_M3508_CAN_RxCpltCallback(&LF_M3508, Rx_Buffer->Data);
        LF_Torque = DJI_M3508_Get_Now_Torque(&LF_M3508);
      }
    break;
    case (0x202):
      {
        DJI_M3508_CAN_RxCpltCallback(&LB_M3508, Rx_Buffer->Data);
        LB_Torque = DJI_M3508_Get_Now_Torque(&LB_M3508);
      }
    break;
    case (0x203):
      {
        DJI_M3508_CAN_RxCpltCallback(&RB_M3508, Rx_Buffer->Data);
        RB_Torque = DJI_M3508_Get_Now_Torque(&RB_M3508);
      }
    break;
    case (0x204):
      {
        DJI_M3508_CAN_RxCpltCallback(&RF_M3508, Rx_Buffer->Data);
        RF_Torque = DJI_M3508_Get_Now_Torque(&RF_M3508);
      }
    break;
    default:
    break;
  }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM8)
  {
    // 掉线检测按 50 ms 周期执行，避免与 1 kHz 电调反馈时钟微差导致误判掉线
    static uint16_t alive_cnt = 0;
    if (++alive_cnt >= 50)
    {
      alive_cnt = 0;
      DJI_M3508_TIM_Alive_PeriodElapsedCallback(&LF_M3508);
      DJI_M3508_TIM_Alive_PeriodElapsedCallback(&LB_M3508);
      DJI_M3508_TIM_Alive_PeriodElapsedCallback(&RB_M3508);
      DJI_M3508_TIM_Alive_PeriodElapsedCallback(&RF_M3508);
    }

    DJI_M3508_TIM_PID_PeriodElapsedCallback(&LF_M3508);
    DJI_M3508_TIM_PID_PeriodElapsedCallback(&LB_M3508);
    DJI_M3508_TIM_PID_PeriodElapsedCallback(&RB_M3508);
    DJI_M3508_TIM_PID_PeriodElapsedCallback(&RF_M3508);

    TIM_CAN_PeriodElapsedCallback();
  }
}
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
  MX_CAN1_Init();
  MX_TIM8_Init();
  /* USER CODE BEGIN 2 */
  // 1. 先初始化电机对象与 PID 参数，避免中断提前触发访问未初始化状态
  DJI_M3508_Init(&hcan1, &LF_M3508, RM_Motor_ID_0x201, Control_Method_OMEGA, 3591.0f/187.0f, 2.5f);
  DJI_M3508_Init(&hcan1, &LB_M3508, RM_Motor_ID_0x202, Control_Method_OMEGA, 3591.0f/187.0f, 2.5f);
  DJI_M3508_Init(&hcan1, &RB_M3508, RM_Motor_ID_0x203, Control_Method_OMEGA, 3591.0f/187.0f, 2.5f);
  DJI_M3508_Init(&hcan1, &RF_M3508, RM_Motor_ID_0x204, Control_Method_OMEGA, 3591.0f/187.0f, 2.5f);

  // 速度环 PID (四轮参数统一，积分限幅预留 4000.0f，可按实车负载进一步整定)
  PID_Init(&LF_M3508.PID_Omega, 500.0f, 0.0f, 0.0f, 0.0f, 4000.0f, 16384.0f,
           0.001f, 0.0f, PID_Dead_Zone_Continuous_Disable, 0.0f, 0.0f, 0.0f, PID_D_First_Enable);
  PID_Init(&LB_M3508.PID_Omega, 500.0f, 0.0f, 0.0f, 0.0f, 4000.0f, 16384.0f,
           0.001f, 0.0f, PID_Dead_Zone_Continuous_Disable, 0.0f, 0.0f, 0.0f, PID_D_First_Enable);
  PID_Init(&RB_M3508.PID_Omega, 500.0f, 0.0f, 0.0f, 0.0f, 4000.0f, 16384.0f,
           0.001f, 0.0f, PID_Dead_Zone_Continuous_Disable, 0.0f, 0.0f, 0.0f, PID_D_First_Enable);
  PID_Init(&RF_M3508.PID_Omega, 500.0f, 0.0f, 0.0f, 0.0f, 4000.0f, 16384.0f,
           0.001f, 0.0f, PID_Dead_Zone_Continuous_Disable, 0.0f, 0.0f, 0.0f, PID_D_First_Enable);

  // 角度环 PID (供切换到 Control_Method_ANGLE 时使用，输出限幅为目标角速度 30 rad/s)
  PID_Init(&LF_M3508.PID_Angle, 10.0f, 0.0f, 0.0f, 0.0f, 0.0f, 30.0f,
           0.001f, 0.0f, PID_Dead_Zone_Continuous_Disable, 0.0f, 0.0f, 0.0f, PID_D_First_Enable);
  PID_Init(&LB_M3508.PID_Angle, 10.0f, 0.0f, 0.0f, 0.0f, 0.0f, 30.0f,
           0.001f, 0.0f, PID_Dead_Zone_Continuous_Disable, 0.0f, 0.0f, 0.0f, PID_D_First_Enable);
  PID_Init(&RB_M3508.PID_Angle, 10.0f, 0.0f, 0.0f, 0.0f, 0.0f, 30.0f,
           0.001f, 0.0f, PID_Dead_Zone_Continuous_Disable, 0.0f, 0.0f, 0.0f, PID_D_First_Enable);
  PID_Init(&RF_M3508.PID_Angle, 10.0f, 0.0f, 0.0f, 0.0f, 0.0f, 30.0f,
           0.001f, 0.0f, PID_Dead_Zone_Continuous_Disable, 0.0f, 0.0f, 0.0f, PID_D_First_Enable);

  // 2. 配置滤波器并启动 CAN
  if (CAN_Init(&hcan1, DJI_RM_CAN_Callback) != HAL_OK)
  {
    Error_Handler();
  }

  // 3. 最后开启 1 kHz 控制定时器中断
  if (HAL_TIM_Base_Start_IT(&htim8) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    DJI_M3508_Set_Target_Omega(&LF_M3508, 10.0f);
    DJI_M3508_Set_Target_Omega(&LB_M3508, 10.0f);
    DJI_M3508_Set_Target_Omega(&RB_M3508, 10.0f);
    DJI_M3508_Set_Target_Omega(&RF_M3508, 10.0f);
    HAL_Delay(5000);

    DJI_M3508_Set_Target_Omega(&LF_M3508, 30.0f);
    DJI_M3508_Set_Target_Omega(&LB_M3508, 30.0f);
    DJI_M3508_Set_Target_Omega(&RB_M3508, 30.0f);
    DJI_M3508_Set_Target_Omega(&RF_M3508, 30.0f);
    HAL_Delay(5000);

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
  RCC_OscInitStruct.PLL.PLLQ = 7;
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
