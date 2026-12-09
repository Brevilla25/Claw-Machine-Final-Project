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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stepper.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */


/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define LCD_RS_PIN  GPIO_PIN_2
#define LCD_E_PIN GPIO_PIN_3

//Motor + Joystick

#define TEST_STEPS   ((int32_t)STEPS_PER_REV)  /* one full turn of the output shaft (4096 half-steps) */
#define PAUSE_MS     1000

/* Time per step = (STEP_PERIOD + 1) x 0.1 ms.
 * 19 = 2 ms, 39 = 4 ms, 59 = 6 ms, 99 = 10 ms, 199 = 20 ms.
 * If the motors only vibrate, make this number bigger. */
#define STEP_PERIOD  20


//Servo + Button
#define BUTTON_PORT      GPIOF
#define BUTTON_PIN       GPIO_PIN_12
#define BUTTON_PRESSED   GPIO_PIN_RESET   // pull-up: pressed = low



#define ANGLE_UP         0
#define ANGLE_DOWN       180
#define STEP_DELAY_MS    15
#define HOLD_TIME_MS     2000



/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim4;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */
//write here so order doesn't matter
static void lcd_write(uint8_t rs, uint8_t byte);
static void lcd_cmd(uint8_t cmd);
static void lcd_data(uint8_t ch);
static void lcd_init(void);
static void lcd_print(const char *str);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

//LCD functions
static void lcd_write(uint8_t rs, uint8_t byte)
{
	if (rs) {
		HAL_GPIO_WritePin(GPIOE, LCD_RS_PIN, GPIO_PIN_SET);
	} else {
		HAL_GPIO_WritePin(GPIOE, LCD_RS_PIN, GPIO_PIN_RESET);
	}

	for (int i = 0; i < 8; i++) {
		GPIO_PinState bit = (GPIO_PinState)((byte >> i) & 1);
		HAL_GPIO_WritePin(GPIOE, GPIO_PIN_8 << i, bit);
	}

	HAL_GPIO_WritePin(GPIOE, LCD_E_PIN, GPIO_PIN_SET);
	HAL_Delay(1);
	HAL_GPIO_WritePin(GPIOE, LCD_E_PIN, GPIO_PIN_RESET);
	HAL_Delay(1);
}

//the display treates the byte as an instruction
static void lcd_cmd(uint8_t cmd) {
	// RS low: the display treats the byte as an instruction.
	lcd_write(0, cmd);
}

static void lcd_data(uint8_t ch) {
	lcd_write(1, ch);

}

static void lcd_print(const char *str) {
	//C stores a zero byte at the end of the string, the while loop will return false for zero, so the loop stops
	while (*str) {
		lcd_data((uint8_t) *str);
		str++;


	}

}

static void lcd_init(void) {


	HAL_Delay(50);
	lcd_cmd(0x38);  HAL_Delay(5);
	lcd_cmd(0x38);  HAL_Delay(1);
	lcd_cmd(0x38);  HAL_Delay(1);
	lcd_cmd(0x0C);  HAL_Delay(1);
	lcd_cmd(0x01);  HAL_Delay(2);
	lcd_cmd(0x06);  HAL_Delay(1);



}


//Servo + Button functions
static void servo_write_us(uint16_t us)
{
	__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, us);
}

static void servo_write_angle(uint8_t deg)
{
	// Conservative range for the first test
	uint16_t us = 600 + (uint32_t)deg * (2300 - 600) / 180;
	servo_write_us(us);
}

static void servo_move(int from, int to)
{
	int step = (to > from) ? 1 : -1;
	for (int a = from; a != to; a += step) {
		servo_write_angle(a);
		HAL_Delay(STEP_DELAY_MS);
	}
	servo_write_angle(to);
}

static uint8_t button_pressed(void)
{
	if (HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN) == BUTTON_PRESSED) {
		HAL_Delay(20);  // debounce
		return (HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN) == BUTTON_PRESSED);
	}
	return 0;
}


//Motor code - used for the stepper motor

static void wait_until_stopped(Axis axis)
{
	while (Stepper_IsBusy(axis)) {
		/* nothing: TIM2 does the stepping in the background */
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
	MX_TIM4_Init();
	MX_TIM2_Init();
	/* USER CODE BEGIN 2 */

	HAL_Delay(1000);
	lcd_init();
	lcd_print(" Are you ready?");


	HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);
	servo_write_angle(ANGLE_UP);   // start retracted
	HAL_Delay(1000);


	Stepper_Init();
	__HAL_TIM_SET_AUTORELOAD(&htim2, STEP_PERIOD);   /* step speed */
	HAL_TIM_Base_Start_IT(&htim2);                   /* starts the step tick */

	HAL_Delay(PAUSE_MS);

	/* 1. X only: one full turn and back */
	Stepper_MoveSteps(AXIS_X, -TEST_STEPS);
	wait_until_stopped(AXIS_X);
	HAL_Delay(PAUSE_MS);
	Stepper_MoveSteps(AXIS_X, TEST_STEPS);
	wait_until_stopped(AXIS_X);
	HAL_Delay(PAUSE_MS);

	/* 2. Y only: one full turn and back */
	Stepper_MoveSteps(AXIS_Y, TEST_STEPS);
	wait_until_stopped(AXIS_Y);
	HAL_Delay(PAUSE_MS);
	Stepper_MoveSteps(AXIS_Y, -TEST_STEPS);
	wait_until_stopped(AXIS_Y);
	HAL_Delay(PAUSE_MS);

	/* 3. Both at the same time */
	Stepper_MoveSteps(AXIS_X, TEST_STEPS);
	Stepper_MoveSteps(AXIS_Y, TEST_STEPS);
	wait_until_stopped(AXIS_X);
	wait_until_stopped(AXIS_Y);
	HAL_Delay(PAUSE_MS);
	Stepper_MoveSteps(AXIS_X, -TEST_STEPS);
	Stepper_MoveSteps(AXIS_Y, -TEST_STEPS);
	wait_until_stopped(AXIS_X);
	wait_until_stopped(AXIS_Y);


	// 10 characters, row 2

	/* USER CODE END 2 */

	/* Infinite loop */
	/* USER CODE BEGIN WHILE */
	while (1)
	{
		/* USER CODE END WHILE */

		/* USER CODE BEGIN 3 */
		if (button_pressed()) {
			servo_move(ANGLE_UP, ANGLE_DOWN);
			HAL_Delay(HOLD_TIME_MS);
			servo_move(ANGLE_DOWN, ANGLE_UP);

			while (HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN) == BUTTON_PRESSED) {
				HAL_Delay(10);
			}
		}


	}


}
/* USER CODE END 3 */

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
	if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
	{
		Error_Handler();
	}

	/** Initializes the RCC Oscillators according to the specified parameters
	 * in the RCC_OscInitTypeDef structure.
	 */
	RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_MSI;
	RCC_OscInitStruct.MSIState = RCC_MSI_ON;
	RCC_OscInitStruct.MSICalibrationValue = 0;
	RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
	RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
	if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
	{
		Error_Handler();
	}

	/** Initializes the CPU, AHB and APB buses clocks
	 */
	RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
			|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
	RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_MSI;
	RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
	RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
	RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

	if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
	{
		Error_Handler();
	}
}

/**
 * @brief TIM2 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM2_Init(void)
{

	/* USER CODE BEGIN TIM2_Init 0 */

	/* USER CODE END TIM2_Init 0 */

	TIM_ClockConfigTypeDef sClockSourceConfig = {0};
	TIM_MasterConfigTypeDef sMasterConfig = {0};

	/* USER CODE BEGIN TIM2_Init 1 */

	/* USER CODE END TIM2_Init 1 */
	htim2.Instance = TIM2;
	htim2.Init.Prescaler = 399;
	htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim2.Init.Period = 4294967295;
	htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
	if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
	{
		Error_Handler();
	}
	sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
	if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
	{
		Error_Handler();
	}
	sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
	sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
	if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
	{
		Error_Handler();
	}
	/* USER CODE BEGIN TIM2_Init 2 */

	/* USER CODE END TIM2_Init 2 */

}

/**
 * @brief TIM4 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM4_Init(void)
{

	/* USER CODE BEGIN TIM4_Init 0 */

	/* USER CODE END TIM4_Init 0 */

	TIM_MasterConfigTypeDef sMasterConfig = {0};
	TIM_OC_InitTypeDef sConfigOC = {0};

	/* USER CODE BEGIN TIM4_Init 1 */

	/* USER CODE END TIM4_Init 1 */
	htim4.Instance = TIM4;
	htim4.Init.Prescaler = 3;
	htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim4.Init.Period = 19999;
	htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
	if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
	{
		Error_Handler();
	}
	sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
	sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
	if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
	{
		Error_Handler();
	}
	sConfigOC.OCMode = TIM_OCMODE_PWM1;
	sConfigOC.Pulse = 1500;
	sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
	sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
	if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
	{
		Error_Handler();
	}
	/* USER CODE BEGIN TIM4_Init 2 */

	/* USER CODE END TIM4_Init 2 */
	HAL_TIM_MspPostInit(&htim4);

}

/**
 * @brief GPIO Initialization Function
 * @param None
 * @retval None
 */
static void MX_GPIO_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStruct = {0};
	/* USER CODE BEGIN MX_GPIO_Init_1 */

	/* USER CODE END MX_GPIO_Init_1 */

	/* GPIO Ports Clock Enable */
	__HAL_RCC_GPIOE_CLK_ENABLE();
	__HAL_RCC_GPIOC_CLK_ENABLE();
	__HAL_RCC_GPIOA_CLK_ENABLE();
	__HAL_RCC_GPIOF_CLK_ENABLE();
	__HAL_RCC_GPIOD_CLK_ENABLE();
	__HAL_RCC_GPIOB_CLK_ENABLE();

	/*Configure GPIO pin Output Level */
	HAL_GPIO_WritePin(GPIOE, GPIO_PIN_2|GPIO_PIN_3|GPIO_PIN_8|GPIO_PIN_9
			|GPIO_PIN_10|GPIO_PIN_11|GPIO_PIN_12|GPIO_PIN_13
			|GPIO_PIN_14|GPIO_PIN_15, GPIO_PIN_RESET);

	/*Configure GPIO pin Output Level */
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1|GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5, GPIO_PIN_RESET);

	/*Configure GPIO pin Output Level */
	HAL_GPIO_WritePin(GPIOD, Y_IN1_Pin|Y_IN2_Pin|Y_IN3_Pin|Y_IN4_Pin, GPIO_PIN_RESET);

	/*Configure GPIO pins : PE2 PE3 PE8 PE9
                           PE10 PE11 PE12 PE13
                           PE14 PE15 */
	GPIO_InitStruct.Pin = GPIO_PIN_2|GPIO_PIN_3|GPIO_PIN_8|GPIO_PIN_9
			|GPIO_PIN_10|GPIO_PIN_11|GPIO_PIN_12|GPIO_PIN_13
			|GPIO_PIN_14|GPIO_PIN_15;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

	/*Configure GPIO pin : PC13 */
	GPIO_InitStruct.Pin = GPIO_PIN_13;
	GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

	/*Configure GPIO pins : PC1 PC3 PC4 PC5 */
	GPIO_InitStruct.Pin = GPIO_PIN_1|GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

	/*Configure GPIO pins : PA0 PA1 */
	GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
	GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

	/*Configure GPIO pin : PF12 */
	GPIO_InitStruct.Pin = GPIO_PIN_12;
	GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
	GPIO_InitStruct.Pull = GPIO_PULLUP;
	HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

	/*Configure GPIO pins : Y_IN1_Pin Y_IN2_Pin Y_IN3_Pin Y_IN4_Pin */
	GPIO_InitStruct.Pin = Y_IN1_Pin|Y_IN2_Pin|Y_IN3_Pin|Y_IN4_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

	/*Configure GPIO pin : PB5 */
	GPIO_InitStruct.Pin = GPIO_PIN_5;
	GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

	/* USER CODE BEGIN MX_GPIO_Init_2 */

	/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2) {
        Stepper_Tick();
    }
}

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
