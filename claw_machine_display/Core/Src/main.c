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
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

typedef enum {START, PLAY_GAME, PRIZE_CARRY, GAME_OVER } game_state_t;



/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define LCD_RS_PIN  GPIO_PIN_2
#define LCD_E_PIN GPIO_PIN_3

//Motor + Joystick
#define JOY_DEADZONE  500    // counts around center treated as "at rest"
#define JOY_CHUNK     64     // steps queued per push (about 1.25 mm)
#define JOY_X_SIGN    1      // set to -1 if X moves the wrong way
#define JOY_Y_SIGN    1

/* Time per step = (STEP_PERIOD + 1) x 0.1 ms.
 * 19 = 2 ms, 39 = 4 ms, 59 = 6 ms, 99 = 10 ms, 199 = 20 ms.
 * If the motors only vibrate, make this number bigger. */
#define STEP_PERIOD  4



//Button
#define COUNTDOWN_SECONDS  80      // use 10 while testing
#define RESULT_SHOW_MS     4000
#define BUTTON_PORT      GPIOF
#define BUTTON_PIN       GPIO_PIN_12
#define BUTTON_PRESSED   GPIO_PIN_RESET   // pull-up: pressed = low


//servo
#define ANGLE_UP         0
#define ANGLE_DOWN       180
#define STEP_DELAY_MS    15
#define HOLD_TIME_MS     2000

//sensor
#define PRIZE_ADC_CHANNEL  ADC_CHANNEL_8
#define PRIZE_THRESHOLD    300
//the sensor fully cover
#define PRIZE_HITS         3        // readings in a row that must be dark
#define PRIZE_WINDOW_MS    5000     // how long to watch after the drop



/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim4;

/* USER CODE BEGIN PV */
//joystick
static uint16_t joy_cx = 2048, joy_cy = 2048;   // centers, measured at startup

//servo + button
//static game_state_t game_state = PLAY_GAME;
static int32_t  seconds_left = COUNTDOWN_SECONDS;
static uint32_t last_tick = 0, over_tick = 0;

static game_state_t game_state = START;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM2_Init(void);
static void MX_ADC1_Init(void);
/* USER CODE BEGIN PFP */
//write here so order doesn't matter
static void lcd_write(uint8_t rs, uint8_t byte);
static void lcd_send(uint8_t cmd);
static void lcd_show(uint8_t ch);
static void lcd_init(void);
static void lcd_print(const char *str);


//joystick  + motor
static uint8_t joystick_read(uint16_t *x, uint16_t *y);
static void joystick_calibrate(void);
static void joystick_update(void);

//servo + button
static void lcd_clear(void);
static void lcd_set_cursor(uint8_t row, uint8_t col);
static void show_time(int32_t s);
static void start_round(void);
static void end_round(const char *line1, const char *line2);
static void show_start_screen(void);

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

//sends an instruction: clear the screen, move the cursor, etc.
static void lcd_send(uint8_t cmd) {
	//RS low: the display treats the byte as an instruction.
	lcd_write(0, cmd);
}

//sends a character
static void lcd_show(uint8_t ch) {
	lcd_write(1, ch);

}
//outputting stuff on the screen
static void lcd_print(const char *str) {
	//C stores a zero byte at the end of the string, the while loop will return false for zero, so the loop stops
	while (*str) {
		lcd_show((uint8_t) *str);
		str++;


	}

}

static void lcd_init(void) {


	HAL_Delay(50);
	lcd_send(0x38);  HAL_Delay(5);
	lcd_send(0x38);  HAL_Delay(1);
	lcd_send(0x38);  HAL_Delay(1);
	lcd_send(0x0C);  HAL_Delay(1);
	lcd_send(0x01);  HAL_Delay(2);
	lcd_send(0x06);  HAL_Delay(1);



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
		HAL_Delay(10);  // debounce
		return (HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN) == BUTTON_PRESSED);
	}
	return 0;
}




//Motor + Joystick code - used for the stepper motor

//chooses an ADC pin to measure the voltage of and gives back a number from 0 to 4095
//It returns 1 if the reading worked and 0 if it failed (both the joystick and the prize sensor use it)
static uint8_t adc_read_channel(uint32_t channel, uint16_t *out)
{
	ADC_ChannelConfTypeDef cfg = {0};
	cfg.Channel      = channel;
	cfg.Rank         = ADC_REGULAR_RANK_1;
	cfg.SamplingTime = ADC_SAMPLETIME_12CYCLES_5;   // a bit longer, easier on a pot
	cfg.SingleDiff   = ADC_SINGLE_ENDED;
	cfg.OffsetNumber = ADC_OFFSET_NONE;
	cfg.Offset       = 0;
	if (HAL_ADC_ConfigChannel(&hadc1, &cfg) != HAL_OK) return 0;

	HAL_ADC_Start(&hadc1);
	uint8_t ok = (HAL_ADC_PollForConversion(&hadc1, 10) == HAL_OK);
	if (ok) *out = HAL_ADC_GetValue(&hadc1);
	HAL_ADC_Stop(&hadc1);
	return ok;
}

//Uses adc_read_channel twice, once for X (PA0) and once for Y (PA1) fills in both numbers if both readings work
static uint8_t joystick_read(uint16_t *x, uint16_t *y)
{
	uint16_t a, b;
	if (!adc_read_channel(ADC_CHANNEL_5, &a)) return 0;   // PA0
	if (!adc_read_channel(ADC_CHANNEL_6, &b)) return 0;   // PA1
	*x = a;
	*y = b;
	return 1;
}


//runs once at run, it reads the stick 16 times while you're not touching it and averages the results
//the average is the center
static void joystick_calibrate(void)     // call once, with the stick untouched
{
	uint32_t sx = 0, sy = 0;
	uint16_t x, y;
	int n = 0;
	for (int i = 0; i < 16; i++) {
		if (joystick_read(&x, &y)) { sx += x; sy += y; n++; }
		HAL_Delay(5);
	}
	if (n) { joy_cx = sx / n; joy_cy = sy / n; }
}
//(run it every pass of the loop) reads the stick and compares it to the center
//If the stick is pushed past the "dead zone" and the motor is idle it queues a small move of 64 steps in that direction.
static void joystick_update(void)
{
	uint16_t x, y;
	if (!joystick_read(&x, &y)) return;

	int dx = (int)x - (int)joy_cx;
	int dy = (int)y - (int)joy_cy;

	if (!Stepper_IsBusy(AXIS_X) && (dx > JOY_DEADZONE || dx < -JOY_DEADZONE))
		Stepper_MoveSteps(AXIS_X, (dx > 0 ? JOY_CHUNK : -JOY_CHUNK) * JOY_X_SIGN);

	if (!Stepper_IsBusy(AXIS_Y) && (dy > JOY_DEADZONE || dy < -JOY_DEADZONE))
		Stepper_MoveSteps(AXIS_Y, (dy > 0 ? JOY_CHUNK : -JOY_CHUNK) * JOY_Y_SIGN);
}


//servo + button
static void lcd_clear(void) { lcd_send(0x01); HAL_Delay(2); }


/* Where the pointer inside the LCD is pointing to
 * lcd_set_cursor(1, 0)	start of the bottom line (0xC0)
 * lcd_set_cursor(0, 0)	 is top-left corner
 * lcd_set_cursor(0, 11)	top line, column 11, where the countdown number goes
 * lcd_set_cursor(1, 14)	the last two columns of the bottom line
 */
static void lcd_set_cursor(uint8_t row, uint8_t col)
{
	lcd_send(0x80 | (row * 0x40 + col));
}

static void show_time(int32_t s)
{
	char buf[8];
	snprintf(buf, sizeof buf, "%2ld", (long)s);   // %2 pads: " 9" overwrites the old "10"
	lcd_set_cursor(0, 11);
	lcd_print(buf);
	lcd_print("s");
}

static void start_round(void)
{
	seconds_left = COUNTDOWN_SECONDS;
	lcd_clear();
	lcd_set_cursor(0, 0);
	lcd_print("Time left:");
	lcd_set_cursor(1, 0);
	lcd_print("Button = drop!");
	show_time(seconds_left);
	last_tick = HAL_GetTick();
	game_state = PLAY_GAME;
}

static void end_round(const char *line1, const char *line2)
{
	lcd_clear();
	lcd_set_cursor(0, 0);
	lcd_print(line1);
	lcd_set_cursor(1, 0);
	lcd_print(line2);
	over_tick = HAL_GetTick();
	game_state = GAME_OVER;
}

static uint8_t prize_detected(uint32_t window_ms)
{
	uint32_t t0 = HAL_GetTick();
	uint8_t hits = 0;
	while (HAL_GetTick() - t0 < window_ms) {
		uint16_t light;
		if (adc_read_channel(PRIZE_ADC_CHANNEL, &light) && light < PRIZE_THRESHOLD) {
			if (++hits >= PRIZE_HITS) return 1;
		} else {
			hits = 0;
		}
		HAL_Delay(10);
	}
	return 0;
}
static void show_start_screen(void) {
	lcd_clear();
	lcd_set_cursor(0,0);
	lcd_print("Press button");
	lcd_set_cursor(1,0);
	lcd_print("to start");
	game_state = START;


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
	MX_ADC1_Init();
	/* USER CODE BEGIN 2 */



	HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);
	servo_write_angle(ANGLE_UP);   // start retracted
	HAL_Delay(1000);


	Stepper_Init();
	__HAL_TIM_SET_AUTORELOAD(&htim2, STEP_PERIOD);
	HAL_TIM_Base_Start_IT(&htim2);          // keep these three outside the #if





	//joystick_calibrate();

	show_start_screen();


	/* USER CODE END 2 */

	/* Infinite loop */
	/* USER CODE BEGIN WHILE */
	while (1)
	{
		/* USER CODE END WHILE */

		/* USER CODE BEGIN 3 */

		switch (game_state) {
		case START:
			if (button_pressed()) {
				//wait for the button to be let go
				while (HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN) == BUTTON_PRESSED) {
									HAL_Delay(10);
								}
				lcd_init();
				lcd_print(" Are you ready?");
				HAL_Delay(3000);
				lcd_send(0x01); HAL_Delay(2);
				lcd_print("Get Set...");
				HAL_Delay(3000);
				lcd_send(0x01); HAL_Delay(2);
				lcd_print("     GO!");
				HAL_Delay(2);
				start_round();

			}
			break;

		case PLAY_GAME:
			joystick_update();

			if (HAL_GetTick() - last_tick >= 1000) {
				last_tick += 1000;
				seconds_left--;
				if (seconds_left <= 0) {
					end_round("Time's up!", "next time!");
					break;
				}
				show_time(seconds_left);
			}

			if (button_pressed()) {
				lcd_clear();
				lcd_set_cursor(0, 0);
				lcd_print("Grabbing...");

				//OG DIANAS drop sequence, unchanged ----
				servo_move(ANGLE_UP, ANGLE_DOWN);
				HAL_Delay(HOLD_TIME_MS);
				servo_move(ANGLE_DOWN, ANGLE_UP);

				while (HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN) == BUTTON_PRESSED) {
					HAL_Delay(10);
				}
				//end of OG

				lcd_clear();
				lcd_set_cursor(0, 0);
				lcd_print("To the chute!");
				lcd_set_cursor(1, 0);
				lcd_print("Press=release");
				game_state = PRIZE_CARRY;
			}
			break;

		case PRIZE_CARRY:
			joystick_update();

			if (button_pressed()) {
				//OG DIANAS drop sequence, unchanged
				servo_move(ANGLE_UP, ANGLE_DOWN);
				HAL_Delay(HOLD_TIME_MS);
				servo_move(ANGLE_DOWN, ANGLE_UP);

				while (HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN) == BUTTON_PRESSED) {
					HAL_Delay(10);
				}
				/* RELEASE goes here (magnet off, etc.). I don't know how yours works. */

				lcd_clear();
				lcd_set_cursor(0, 0);
				lcd_print("Checking...");

				if (prize_detected(PRIZE_WINDOW_MS))
					end_round("Congratulations!", "You got it!");
				else
					end_round("No prize...", "Try again!");
			}
			break;

		case GAME_OVER:
			if (HAL_GetTick() - over_tick >= RESULT_SHOW_MS) {
				show_start_screen();
			}
			break;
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
 * @brief ADC1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_ADC1_Init(void)
{

	/* USER CODE BEGIN ADC1_Init 0 */

	/* USER CODE END ADC1_Init 0 */

	ADC_ChannelConfTypeDef sConfig = {0};

	/* USER CODE BEGIN ADC1_Init 1 */

	/* USER CODE END ADC1_Init 1 */

	/** Common config
	 */
	hadc1.Instance = ADC1;
	hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
	hadc1.Init.Resolution = ADC_RESOLUTION_12B;
	hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
	hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
	hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
	hadc1.Init.LowPowerAutoWait = DISABLE;
	hadc1.Init.ContinuousConvMode = DISABLE;
	hadc1.Init.NbrOfConversion = 1;
	hadc1.Init.DiscontinuousConvMode = DISABLE;
	hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
	hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
	hadc1.Init.DMAContinuousRequests = DISABLE;
	hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
	hadc1.Init.OversamplingMode = DISABLE;
	if (HAL_ADC_Init(&hadc1) != HAL_OK)
	{
		Error_Handler();
	}

	/** Configure Regular Channel
	 */
	sConfig.Channel = ADC_CHANNEL_5;
	sConfig.Rank = ADC_REGULAR_RANK_1;
	sConfig.SamplingTime = ADC_SAMPLETIME_2CYCLES_5;
	sConfig.SingleDiff = ADC_SINGLE_ENDED;
	sConfig.OffsetNumber = ADC_OFFSET_NONE;
	sConfig.Offset = 0;
	if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
	{
		Error_Handler();
	}
	/* USER CODE BEGIN ADC1_Init 2 */

	/* USER CODE END ADC1_Init 2 */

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
	htim2.Init.Period = 19;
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
	HAL_GPIO_WritePin(GPIOC, X_IN2_Pin|X_IN1_Pin|X_IN3_Pin|X_IN4_Pin, GPIO_PIN_RESET);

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

	/*Configure GPIO pins : X_IN2_Pin X_IN1_Pin X_IN3_Pin X_IN4_Pin */
	GPIO_InitStruct.Pin = X_IN2_Pin|X_IN1_Pin|X_IN3_Pin|X_IN4_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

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
	GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
	GPIO_InitStruct.Pull = GPIO_PULLUP;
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
