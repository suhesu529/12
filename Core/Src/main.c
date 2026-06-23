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
#include "adc.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include "OLED.h"
#include <math.h>
#include "foc.h"
#include "encoder.h"
#include "current.h"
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
uint32_t oled_tick = 0;    // OLED 刷新计时器 (ms)

// ---- FOC 全局变量 ----
volatile float angle = 0.0f;                 // 当前电角度 θ (rad)
volatile float Vq = 1.5f;                    // q 轴电压 (油门) (V)

// ---- 启动状态机 (在 TIM3 中断中运行) ----
volatile uint8_t foc_mode = 0;               // 0=虚拟扫频, 1=对齐, 2=编码器锁定
volatile uint16_t foc_step = 0;              // 步计数器

// ---- 电流环 PI (低增益, 容忍角度误差) ----
volatile float iq_target = 0.3f;
static float integral_d = 0, integral_q = 0;
static uint8_t pi_ready = 0;
#define PI_KP  0.3f   // 比原来更低, 不容易震荡
#define PI_KI  0.1f   // 慢慢积分, 不饱和
#define PI_LIM 6.0f   // 限幅一半, 不过热
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/*
 * 简易 FOC 学习代码 — 第四阶段: 电流采样
 *
 * 流程:
 *   1) 系统初始化 (CubeMX 生成)
 *   2) 启动 M2 三相 PWM
 *   3) 使能 M2 驱动 (PE15)
 *   4) 初始化编码器 (TIM4)
 *   5) 初始化电流采样 (ADC1 + DMA)
 *   6) 启动 TIM3 中断 (1kHz)
 *      中断内: 虚拟扫频→对齐→编码器 + 电流读取
 *   7) 主循环: OLED 显示
 *
 * 学习重点:
 *   - 虚拟角度扫频起步, 平滑无顿挫
 *   - 扫完自动对齐, 不需独立对齐步骤
 *   - 对齐后切到编码器电子换相
 *
 * 硬件:
 *   MCU:  STM32F407VET6 @168MHz
 *   M2:   TIM8_CH1/2/3 (PC6/7/8), 使能 PE15
 *   V_BUS = 12V
 */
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
  MX_I2C2_Init();
  MX_I2C3_Init();
  MX_TIM1_Init();
  MX_TIM8_Init();
  MX_USART1_UART_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */

  // ---- 1. 启动 M2 三相 PWM (TIM8 CH1/2/3) ----
  FOC_PWM_Start();

  // ---- 2. 使能 M2 驱动芯片 (PE15 拉高) ----
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_15, GPIO_PIN_SET);

  // ---- 4. 初始化 OLED 显示 ----
  OLED_Init();
  OLED_Clear();
  OLED_ShowString(0, 0, "FOC PHASE 6", OLED_8X16);
  OLED_DrawLine(0, 16, 127, 16);
  OLED_Update();

  // ---- 5. 初始化编码器 (TIM4) ----
  Encoder_Init();

  // ---- 6. 初始化电流采样 ----
  Current_Init();
  HAL_Delay(10);
  Current_Calibrate();

  // ---- 7. 启动 TIM3 定时器中断 (1kHz) ----
  //   启动状态机在中断里运行: 虚拟扫频 → 对齐 → 编码器
  HAL_TIM_Base_Start_IT(&htim3);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    // ========== 主循环：非实时任务 ==========
    //    FOC 算法已移至 TIM3 中断 (1kHz 精确执行)
    //    主循环只做 OLED 显示、串口通信等慢速任务

    // ---- OLED 显示刷新 (每 100ms 一次) ----
    if (HAL_GetTick() - oled_tick >= 100)
    {
        oled_tick = HAL_GetTick();

        // 清数据区域 (y=18~63)，保留标题行和分隔线
        OLED_ClearArea(0, 18, 128, 46);

        // ---- 读取编码器数据 ----
        float enc_angle_rad = Encoder_GetMechanicalAngle();
        float enc_deg = enc_angle_rad * 57.29578f;     // rad → °

        // ---- 状态: SPIN / ALGN / LOCK ----
        const char *mode = "?";
        if (foc_mode == 0) mode = "SPIN";
        else if (foc_mode == 1) mode = "BACK";
        else if (foc_mode == 2) mode = "AL1";
        else if (foc_mode == 3) mode = "SPN2";
        else if (foc_mode == 4) mode = "AL2";
        else mode = "LOCK";
        OLED_Printf(96, 0, OLED_8X16, "%s", mode);

        // ---- 第1行: 编码器角度 + 目标电流 ----
        if (foc_mode == 3)
            OLED_Printf(0, 18, OLED_8X16, "A:%03.0f  T:%.2fA", enc_deg, iq_target);
        else
            OLED_Printf(0, 18, OLED_8X16, "A:%03.0f  Vq:%.1fV", enc_deg, Vq);

        // ---- 第2行: Id/Iq (Clark+Park) ----
        PhaseCurrent cur = Current_GetLast();
        AlphaBeta iab = Clark(cur.a, cur.b);
        DQ idq = Park(iab, angle);
        OLED_Printf(0, 34, OLED_8X16, "Id:%.2f Iq:%.2f", idq.d, idq.q);

        // ---- 第3行: 编码器角度进度条 ----
        int bar = (int)(enc_deg / 360.0f * 126.0f);
        if (bar > 126) bar = 126;
        OLED_DrawRectangle(1, 50, bar, 14, OLED_FILLED);

        OLED_Update();
    }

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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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
/* 将 printf 重定向到 USART1 */
int __io_putchar(int ch)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
    return ch;
}
/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM14 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM14)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */
  /*
   * ============================================================
   *  TIM3 中断 — FOC 核心算法 (1kHz = 每 1ms 执行一次)
   * ============================================================
   *
   *  启动状态机:
   *
   *  模式 0: 正转扫频 1000ms
   *  模式 1: 反转扫频 1000ms (消回差)
   *  模式 2: 对齐 1200ms (700ms 稳定 + 500ms 采样平均)
   *  模式 3: 编码器锁定
   */
  if (htim->Instance == TIM3)
  {
      /* ---- 状态机 (两次对齐取平均) ---- */
      static float offset_1 = 0, offset_2 = 0;
      if (foc_mode == 0)
      {
          if (foc_step == 0) angle = 4.71239f;
          angle += 0.00628318f;
          foc_step++;
          if (foc_step >= 1000) { foc_mode = 1; foc_step = 0; }
      }
      else if (foc_mode == 1)
      {
          angle -= 0.00628318f;
          foc_step++;
          if (foc_step >= 1000) { foc_mode = 2; foc_step = 0; }
      }
      else if (foc_mode == 2)
      {
          /* 第1次对齐: 700ms稳定 + 500ms采样平均 */
          foc_step++;
          if (foc_step >= 700 && foc_step < 1200)
          {
              static double sum = 0;
              static uint16_t cnt = 0;
              if (foc_step == 700) { sum = 0; cnt = 0; }
              sum += Encoder_GetMechanicalAngle();
              cnt++;
              if (foc_step == 1199) { offset_1 = sum / cnt; foc_mode = 3; foc_step = 0; }
          }
      }
      else if (foc_mode == 3)
      {
          /* 转一圈, 换个位置对齐 (消除齿槽影响) */
          if (foc_step == 0) angle = 4.71239f;
          angle += 0.00628318f;
          foc_step++;
          if (foc_step >= 1000) { foc_mode = 4; foc_step = 0; }
      }
      else if (foc_mode == 4)
      {
          /* 第2次对齐 */
          foc_step++;
          if (foc_step >= 700 && foc_step < 1200)
          {
              static double sum = 0;
              static uint16_t cnt = 0;
              if (foc_step == 700) { sum = 0; cnt = 0; }
              sum += Encoder_GetMechanicalAngle();
              cnt++;
              if (foc_step == 1199)
              {
                  offset_2 = sum / cnt;
                  float final = (offset_1 + offset_2) * 0.5f;
                  Encoder_SetOffset(final);
                  foc_mode = 5;
              }
          }
      }
      else
      {
          angle = Encoder_GetElectricalAngle();
      }

      /* ---- 电流环 PI (锁定=foc_mode=5) ---- */
      DQ v_dq;
      if (foc_mode == 5)
      {
          /* 初始化积分器 (平滑切入) */
          if (!pi_ready)
          {
              integral_d = 0;
              integral_q = 1.5f / PI_KI;
              pi_ready = 1;
          }

          /* 读 Id/Iq */
          PhaseCurrent cur = Current_GetLast();
          AlphaBeta iab = Clark(cur.a, cur.b);
          DQ idq = Park(iab, angle);

          /* Id 环 */
          float err_d = 0.0f - idq.d;
          integral_d += err_d * 0.001f;
          float vd = err_d * PI_KP + integral_d * PI_KI;
          if (vd > PI_LIM)  { vd = PI_LIM;  integral_d -= err_d * 0.001f; }
          if (vd < -PI_LIM) { vd = -PI_LIM; integral_d -= err_d * 0.001f; }

          /* Iq 环 */
          float err_q = iq_target - idq.q;
          integral_q += err_q * 0.001f;
          float vq = err_q * PI_KP + integral_q * PI_KI;
          if (vq > PI_LIM)  { vq = PI_LIM;  integral_q -= err_q * 0.001f; }
          if (vq < -PI_LIM) { vq = -PI_LIM; integral_q -= err_q * 0.001f; }

          v_dq.d = vd;
          v_dq.q = vq;
      }
      else
      {
          /* 启动阶段: 开环 Vq, 对齐时 3V */
          float vq = (foc_mode == 2) ? 3.0f : Vq;
          v_dq.d = 0.0f;
          v_dq.q = vq;
      }
      AlphaBeta ab = InvPark(v_dq, angle);
      SVPWM(ab);

      /* ---- 每 1 秒 (1000 次中断) 输出一次 Id/Iq 平均 ---- */
      static uint16_t pc = 0;
      static double isum = 0, qsum = 0;
      if (pc < 1000) {
          AlphaBeta iab = Clark(Current_GetLast().a, Current_GetLast().b);
          DQ idq = Park(iab, angle);
          isum += idq.d; qsum += idq.q; pc++;
      } else {
          printf("%.2f,%.2f,%u\n", isum/1000, qsum/1000, (unsigned int)Encoder_GetCount());
          isum = 0; qsum = 0; pc = 0;
      }

      /* ---- 编码器测速 ---- */
      Encoder_SpeedUpdate();
  }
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
