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
#include "dac.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include <stdbool.h>
#include <stdio.h>
#include <math.h>

#include "ssd1306.h"
#include "as5600.h"
#include "pid_controller.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define ENC_I2C_HANDLE_ADDR &hi2c3  // AS5600 absolute encoder
#define ENC_RESOLUTION 4096.0f

#define OLED_DISPLAY_REFRESH_RATE 200 // ms
// https://sekigon-gonnoc.github.io/web-serial-plotter/
#define SERIAL_PLOTTER_REFRESH_RATE 20 // ms

#define MICROS_PER_SLAVE_TICK 1  // quadrature (incremental) encoder
#define TICKS_PER_REVOLUTION 5  // quadrature (incremental) encoder

// LPF for incremental encoder
#define SAMPLING_TIME 0.01
#define TIME_CONSTANT 0.5
#define BETA_COEFF ( SAMPLING_TIME / TIME_CONSTANT )

// Unipolar modulation
#define PWM_ARR 1000
#define PWM_MID_CCR 500
#define PWM_INCRENEMT 100

// PID controller
#define PID_KP 1.5f  // educated guess and check method
#define PID_KI 50.0f  // educated guess and check method
#define PID_KD 0.0f  // here a PI speed controller is tested
#define PID_TAU 0.06f  // does not affect the controller if kD = 0 (PID_KD)
#define CONTROL_SIGNAL_MAX 500.0f
#define CONTROL_SIGNAL_MIN -500.0f
#define REF_SPEED_MAX 201.0f // rpm
#define REF_SPEED_MIN -201.0f // rpm
#define REF_SPEED_INCRENEMT 50.0f

#ifdef __GNUC__
#define PUTCHAR_PROTOTYPE int __io_putchar(int ch)
#else
#define PUTCHAR_PROTOTYPE int fputc(int ch, FILE *f)
#endif /* __GNUC__ */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

uint32_t softTimerUART;
uint32_t softTimerOLED;
char lcd_line[32];

uint16_t enc_period;
float speed_quadrature_enc;
float speed_filtered;

volatile uint16_t pwm_ccr = PWM_MID_CCR;
volatile uint8_t up_down_dir = 0;
volatile uint32_t softTimerDebounce;

// for AS5600 absolute encoder communication debugging
as5600_error_t enc_init_result = 0xFF;
as5600_error_t enc_get_config_result = 0xFF;
as5600_error_t enc_set_config_result = 0xFF;
volatile as5600_error_t enc_get_status_result = 0xFF;

as5600_status_t enc_status;
as5600_configuration_t enc_config;  // read config for debugging
uint16_t enc_angle_raw;
uint16_t enc_angle_raw_previous;

static as5600_configuration_t const m_valid_configuration =
{ .power_mode = AS5600_POWER_MODE_NOM, .hysteresis = AS5600_HYSTERESIS_1LSB,
		.output_stage = AS5600_OUTPUT_STAGE_ANALOG_FR, .pwm_frequency =
				AS5600_PWM_FREQUENCY_920HZ,
		.slow_filter = AS5600_SLOW_FILTER_4X, .ff_threshold =
				AS5600_FF_THRESHOLD_SLOW_FILTER_ONLY, .watchdog = true };

float velocity_signed;
float speed_unsigned;
float ref_speed;
volatile float ref_speed_raw = 0;

PID_t pid;
int16_t control_signal;

float systick_time;  // for serial plotter
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
uint32_t const my_i2c_xfer(uint8_t const slave_address,
		uint8_t const *const p_tx_buffer, size_t const tx_buffer_size,
		uint8_t *const p_rx_buffer, size_t const rx_buffer_size);

int8_t TIM_ReadEncDir(TIM_TypeDef *TIMx);
float LowPassFilter(float in_lpf);

PUTCHAR_PROTOTYPE
{
	HAL_UART_Transmit(&huart2, (uint8_t*) &ch, 1, HAL_MAX_DELAY);
	return ch;
}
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
	MX_USART2_UART_Init();
	MX_I2C1_Init();
	MX_TIM1_Init();
	MX_TIM15_Init();
	MX_TIM2_Init();
	MX_TIM6_Init();
	MX_DAC1_Init();
	MX_I2C3_Init();
	/* USER CODE BEGIN 2 */

	enc_init_result = as5600_init(my_i2c_xfer);
	enc_set_config_result = as5600_set_configuration(&m_valid_configuration);
	enc_get_config_result = as5600_get_configuration(&enc_config);
	as5600_get_raw_angle(&enc_angle_raw_previous);

	HAL_TIM_Encoder_Start_IT(&htim1, TIM_CHANNEL_ALL);

	HAL_TIM_IC_Start_IT(&htim15, TIM_CHANNEL_1);  // pulse timing for encoder

	HAL_TIM_OC_Start_IT(&htim15, TIM_CHANNEL_2);  // zero speed detection

	HAL_TIM_Base_Start_IT(&htim6);  // controller and digital filter pacing

	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, PWM_MID_CCR);
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2); // PWM_L
	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, PWM_ARR - PWM_MID_CCR);
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4); // PWM_R

	ssd1306_Init();
	ssd1306_Fill(Black);
	ssd1306_SetCursor(20, 2);
	ssd1306_WriteString("ufnalski.edu.pl", Font_6x8, White);
	ssd1306_SetCursor(18, 15);
	ssd1306_WriteString("ams-OSRAM AS5600", Font_6x8, White);
	ssd1306_SetCursor(18, 28);
	ssd1306_WriteString("absolute encoder", Font_6x8, White);
	ssd1306_SetCursor(26, 41);
	ssd1306_WriteString("speed feedback", Font_6x8, White);
	ssd1306_SetCursor(4, 54);
	ssd1306_WriteString("control system demo", Font_6x8, White);
	ssd1306_UpdateScreen();

	HAL_Delay(4000);

	softTimerOLED = HAL_GetTick();
	softTimerUART = HAL_GetTick();

	PID_Init_Bartek_s_Lab(&pid, PID_KP, PID_KI, PID_KD, PID_TAU,
	CONTROL_SIGNAL_MIN, CONTROL_SIGNAL_MAX);
	/* USER CODE END 2 */

	/* Infinite loop */
	/* USER CODE BEGIN WHILE */
	while (1)
	{

		if ((HAL_GetTick() - softTimerUART) > SERIAL_PLOTTER_REFRESH_RATE)
		{
			softTimerUART = HAL_GetTick();

			// Web Serial Plotter (sekigon-gonnoc)
			// https://github.com/sekigon-gonnoc/web-serial-plotter
			systick_time = ((float) HAL_GetTick()) / 1000.0f;
			printf("Systick_time:%.3f,Ref_speed:%.2f,Angular_speed:%.2f\r\n",
					systick_time, ref_speed, velocity_signed);
//			printf(
//					"Min:%d,Zero:%d,Max:%d,Ref_speed:%.2f,Angular_speed:%.2f\r\n",
//					-200, 0, 200, ref_speed, velocity_signed);
		}

		if ((HAL_GetTick() - softTimerOLED) > OLED_DISPLAY_REFRESH_RATE)
		{
			softTimerOLED = HAL_GetTick();

			HAL_GPIO_TogglePin(LD3_GPIO_Port, LD3_Pin);

			ssd1306_Fill(Black);
			ssd1306_SetCursor(16, 0);
			ssd1306_WriteString("Stabilus POWERISE", Font_6x8, White);

			ssd1306_SetCursor(13, 12);
			sprintf(lcd_line, "actuator (Audi A7)");
			ssd1306_WriteString(lcd_line, Font_6x8, White);

			ssd1306_SetCursor(5, 25);
			sprintf(lcd_line, "AS5600 MAGNET: %s  ",
					enc_status == AS5600_STATUS_MD ? "OK" : "ERROR");
			ssd1306_WriteString(lcd_line, Font_6x8, White);

			ssd1306_SetCursor(5, 35);
			sprintf(lcd_line, "AS5600 RAW = %d", enc_angle_raw);
			ssd1306_WriteString(lcd_line, Font_6x8, White);

			ssd1306_SetCursor(5, 47);
			sprintf(lcd_line, "W = %.0f [rpm]/%d", speed_quadrature_enc,
					pwm_ccr);
			ssd1306_WriteString(lcd_line, Font_6x8, White);

			ssd1306_SetCursor(5, 56);
			sprintf(lcd_line, "W = %.1f [rpm x1000]", speed_filtered / 1000);
			ssd1306_WriteString(lcd_line, Font_6x8, White);

			ssd1306_UpdateScreen();

		}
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
	RCC_OscInitTypeDef RCC_OscInitStruct =
	{ 0 };
	RCC_ClkInitTypeDef RCC_ClkInitStruct =
	{ 0 };

	/** Configure the main internal regulator output voltage
	 */
	if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
	{
		Error_Handler();
	}

	/** Configure LSE Drive Capability
	 */
	HAL_PWR_EnableBkUpAccess();
	__HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

	/** Initializes the RCC Oscillators according to the specified parameters
	 * in the RCC_OscInitTypeDef structure.
	 */
	RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSE
			| RCC_OSCILLATORTYPE_MSI;
	RCC_OscInitStruct.LSEState = RCC_LSE_ON;
	RCC_OscInitStruct.MSIState = RCC_MSI_ON;
	RCC_OscInitStruct.MSICalibrationValue = 0;
	RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
	RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
	RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
	RCC_OscInitStruct.PLL.PLLM = 1;
	RCC_OscInitStruct.PLL.PLLN = 40;
	RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
	RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
	RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
	if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
	{
		Error_Handler();
	}

	/** Initializes the CPU, AHB and APB buses clocks
	 */
	RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
			| RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
	RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
	RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
	RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
	RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

	if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
	{
		Error_Handler();
	}

	/** Enable MSI Auto calibration
	 */
	HAL_RCCEx_EnableMSIPLLMode();
}

/* USER CODE BEGIN 4 */

// https://github.com/raulgotor/ams_as5600
uint32_t const my_i2c_xfer(uint8_t const slave_address,
		uint8_t const *const p_tx_buffer, size_t const tx_buffer_size,
		uint8_t *const p_rx_buffer, size_t const rx_buffer_size)
{

	uint32_t const timeout = 100;
	HAL_StatusTypeDef result = HAL_OK;
	bool is_rx_operation = true;

	if ((NULL == p_tx_buffer) || (0 == tx_buffer_size))
	{
		result = HAL_ERROR;

	}
	else if ((NULL == p_rx_buffer) || (0 == rx_buffer_size))
	{
		is_rx_operation = false;
	}

	if (HAL_OK == result)
	{
		// TX operation
		result = HAL_I2C_Master_Transmit(ENC_I2C_HANDLE_ADDR, slave_address,
				(uint8_t*) p_tx_buffer, (uint16_t) tx_buffer_size, timeout);
	}

	if ((HAL_OK == result) && (is_rx_operation))
	{
		// RX operation
		result = HAL_I2C_Master_Receive(ENC_I2C_HANDLE_ADDR, slave_address,
				p_rx_buffer, rx_buffer_size, timeout);
	}

	return result;
}

// Press the white button to change the reference speed
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{

	if ((GPIO_Pin == WHITE_BUTTON_Pin)
			&& (HAL_GetTick() - softTimerDebounce > 200))
	{

		softTimerDebounce = HAL_GetTick();
		if (up_down_dir == 0)
		{
			if (ref_speed_raw >= REF_SPEED_MIN + REF_SPEED_INCRENEMT)
			{
				ref_speed_raw -= REF_SPEED_INCRENEMT;
			}
			else
			{
				up_down_dir = 1;
			}
		}
		else
		{
			if (REF_SPEED_MAX - ref_speed_raw >= REF_SPEED_INCRENEMT)
			{
				ref_speed_raw += REF_SPEED_INCRENEMT;
			}
			else
			{
				up_down_dir = 0;
			}
		}

	}

}

int8_t TIM_ReadEncDir(TIM_TypeDef *TIMx)
{

	if (((TIMx->CR1) & (0x00000001 << 4)) == 0)  // DIR bit
	{
		return 1;
	}
	else
	{
		return -1;
	}

}

// Speed calculation using pulse timing
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
	if (htim->Instance == TIM15)
	{
		enc_period = TIM15->CCR1;
		speed_quadrature_enc = ((float) TIM_ReadEncDir(TIM1)) * 1000000.0f
				/ TICKS_PER_REVOLUTION / MICROS_PER_SLAVE_TICK / enc_period
				* 60.0f;
	}
}

// Detection of (near) zero speed
void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef *htim)
{
	if (htim->Instance == TIM15)
	{
		speed_quadrature_enc = 0;
	}
}

float LowPassFilter(float in_lpf)
{

	static float out_lpf = 0;
	if ((in_lpf == INFINITY) || (in_lpf == -INFINITY))
	{
		in_lpf = 0;
	}
	out_lpf = in_lpf * BETA_COEFF + out_lpf * (1 - BETA_COEFF);
	return out_lpf;

}

// Control loop pacing
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{

	if (htim->Instance == TIM6)  // every 10 ms (100 Hz)
	{
		as5600_get_raw_angle(&enc_angle_raw);

		speed_filtered = LowPassFilter(speed_quadrature_enc);

		if (HAL_GPIO_ReadPin(SPEED_SELECT_GPIO_Port, SPEED_SELECT_Pin)
				== GPIO_PIN_SET)
		{
			ref_speed = ref_speed_raw;
		}
		else
		{
			ref_speed = -ref_speed_raw;
		}

		if ((float) enc_angle_raw - (float) enc_angle_raw_previous
				< -ENC_RESOLUTION / 2)
		{
			velocity_signed = ((float) enc_angle_raw
					- (float) enc_angle_raw_previous + ENC_RESOLUTION)
					* 60.0f/ENC_RESOLUTION/SAMPLING_TIME;
		}
		else if ((float) enc_angle_raw - (float) enc_angle_raw_previous
				> ENC_RESOLUTION / 2)
		{
			velocity_signed = ((float) enc_angle_raw
					- (float) enc_angle_raw_previous - ENC_RESOLUTION)
					* 60.0f/ENC_RESOLUTION/SAMPLING_TIME;
		}
		else
		{
			velocity_signed = ((float) enc_angle_raw
					- (float) enc_angle_raw_previous)
					* 60.0f/ENC_RESOLUTION/SAMPLING_TIME;
		}

		enc_angle_raw_previous = enc_angle_raw;

		control_signal = (int16_t) PID_Controller_Bartek_s_Lab(&pid, ref_speed,
				velocity_signed, SAMPLING_TIME);

		pwm_ccr = control_signal + PWM_MID_CCR;

		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, pwm_ccr);
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, PWM_ARR - pwm_ccr);

		enc_get_status_result = as5600_get_status(&enc_status);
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
