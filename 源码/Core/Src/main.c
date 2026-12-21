/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdio.h"
#include "OLED.h"
#include "Servo.h"
#include "RobotControl.h"
#include "Move.h"
#include <time.h>
#include <stdlib.h>
volatile uint16_t OLED_Slow_Down = 0;
char display_buf[32];
char buf[32];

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
// 记录当前 5 个舵机的角度，用于平滑过渡 (索引0不用，1~5对应舵机)
float current_angle[6] = {135.0f, 135.0f, 135.0f, 135.0f, 135.0f, 135.0f};

// 核心平滑驱动函数
void Smooth_Move(float t1, float t2, float t3, float t4, int steps, int delay_ms) {
    float step_val[5];
    step_val[1] = (t1 - current_angle[1]) / steps;
    step_val[2] = (t2 - current_angle[2]) / steps;
    step_val[3] = (t3 - current_angle[3]) / steps;
    step_val[4] = (t4 - current_angle[4]) / steps;

    for(int i = 0; i < steps; i++) {
        current_angle[1] += step_val[1];
        current_angle[2] += step_val[2];
        current_angle[3] += step_val[3];
        current_angle[4] += step_val[4];
        
        Servo_SetAngle1(current_angle[1]);
        Servo_SetAngle2(current_angle[2]);
        Servo_SetAngle3(current_angle[3]);
        Servo_SetAngle4(current_angle[4]);
        HAL_Delay(delay_ms);
    }
}

void Action_Stand(void) {
    Smooth_Move(135.0f, 135.0f, 135.0f, 135.0f, 20, 15);
    Servo_SetAngle5(135.0f);
}

void Action_Squat(void) {
    Smooth_Move(180.0f, 180.0f, 90.0f, 90.0f, 30, 15);
}

// 4相位爬行步态：每次一条腿向前(165)，三条腿向后蹬或保持支撑，利用摩擦力差前进
void Action_Backward(void) {
    // 划船步态：1条腿快速向前迈(打滑)，4条腿同时缓慢向后蹬(发力前进)

    // 1. 左前(1)快速向前迈
    Smooth_Move(165.0f, current_angle[2], current_angle[3], current_angle[4], 5, 10);
    // 2. 右后(4)快速向前迈
    Smooth_Move(current_angle[1], current_angle[2], current_angle[3], 165.0f, 5, 10);
    // 3. 右前(2)快速向前迈
    Smooth_Move(current_angle[1], 165.0f, current_angle[3], current_angle[4], 5, 10);
    // 4. 左后(3)快速向前迈
    Smooth_Move(current_angle[1], current_angle[2], 165.0f, current_angle[4], 5, 10);

    // 5. 【核心动力步】：4条腿同时、缓慢地向后蹬地，推动身体前进！
    Smooth_Move(105.0f, 105.0f, 105.0f, 105.0f, 25, 20);
}

void Action_Forward(void) {
    // 后退的划船步态：原理完全相反

    // 1. 左前(1)快速向后收
    Smooth_Move(105.0f, current_angle[2], current_angle[3], current_angle[4], 5, 10);
    // 2. 右后(4)快速向后收
    Smooth_Move(current_angle[1], current_angle[2], current_angle[3], 105.0f, 5, 10);
    // 3. 右前(2)快速向后收
    Smooth_Move(current_angle[1], 105.0f, current_angle[3], current_angle[4], 5, 10);
    // 4. 左后(3)快速向后收
    Smooth_Move(current_angle[1], current_angle[2], 105.0f, current_angle[4], 5, 10);

    // 5. 【核心动力步】：4条腿同时、缓慢地向前推，推动身体后退！
    Smooth_Move(165.0f, 165.0f, 165.0f, 165.0f, 25, 20);
}

void Action_Turn(void) {
    // 原地转圈：左侧同向，右侧同向，平滑摇摆
    Smooth_Move(165.0f, 105.0f, 165.0f, 105.0f, 20, 10);
    Smooth_Move(105.0f, 165.0f, 105.0f, 165.0f, 20, 10);
}

/* OLED face renderer: show face image according to Face_Mode (default smiley). */
uint8_t last_face_mode = 0xFF;

void OLED_ShowFace(uint8_t mode) {
    const uint8_t *img = Face_happy;
    switch (mode) {
        case 0: img = Face_sleep;      break;
        case 1: img = Face_stare;      break;
        case 2: img = Face_happy;      break;   /* smiley */
        case 3: img = Face_mania;      break;
        case 4: img = Face_very_happy; break;
        case 5: img = Face_eyes;       break;
        case 6: img = Face_hello;      break;
        default: img = Face_happy;     break;
    }
    OLED_Clear();
    OLED_ShowImage(0, 0, 128, 64, img);
    OLED_Update();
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
  MX_DMA_Init();
  MX_TIM4_Init();
  MX_USART1_UART_Init();
  MX_USART3_UART_Init();
  MX_TIM3_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  
	HAL_Delay(500);//等待屏幕供电稳定
		
	OLED_Init();  // OLED屏幕初始化
	
	OLED_Clear();
	OLED_ShowImage(0, 0, 64, 64, PDX);
	OLED_ShowImage(64, 0, 64, 64, Liu);
	OLED_Update();
	
	HAL_Delay(3000);

	Face_Mode = 2;            // default smiley face
	OLED_ShowFace(Face_Mode);
	last_face_mode = Face_Mode;

	
	Servo_Init();// 初始化舵机
	Move_Init();
    // Move_Start_Continuous(MOVE_SLEEP, 1);

	RobotControl_Init();
	
	HAL_TIM_Base_Start_IT(&htim4);  // 开启定时器4定时中断
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  /* 非阻塞式处理各个任务 */
	  RobotControl_Process();
	  Move_Process();
	  if (last_face_mode != Face_Mode) {
	      last_face_mode = Face_Mode;
	      OLED_ShowFace(Face_Mode);
	  }

	// 蹲下-站起 1 次
#if 0
	Action_Squat();
	HAL_Delay(1000);
	Action_Stand();
	HAL_Delay(1000);

	// 前进 20 次
	for (int i = 0; i < 20; i++)
	{
		Action_Forward();
	}
	Action_Stand();
	HAL_Delay(1000);

	// 后退 20 次
	for (int i = 0; i < 20; i++)
	{
		Action_Backward();
	}
	Action_Stand();
	HAL_Delay(1000);

	// 原地转圈 20 次
	for (int i = 0; i < 20; i++)
	{
		Action_Turn();
	}
	Action_Stand();
	HAL_Delay(2000);
#endif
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
