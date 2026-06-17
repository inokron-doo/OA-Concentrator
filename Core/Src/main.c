/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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

  LoRA sensor network concentrator part of code
  ******************************************************************************
  */


/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <stdint.h>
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
CRC_HandleTypeDef hcrc;

IWDG_HandleTypeDef hiwdg;

TIM_HandleTypeDef htim14;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_CRC_Init(void);
static void MX_IWDG_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM14_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
uint8_t rx_buffer[10];               // RX buffer for Rasberry Pi
uint8_t LoRA_rx_buffer[10]; 		// LoRA module RX
#define RX_BUF_SIZE 256

uint8_t rx_circ_buf[RX_BUF_SIZE];
volatile uint16_t rx_head = 0;
volatile uint16_t rx_tail = 0;
volatile uint32_t communication_alerting_cnt=300; //set error by default

// helper functions for debugging
void vprint(const char *fmt, va_list argp)
{
    char string[200];
    if(0 < vsprintf(string,fmt,argp)) // build string
    {
        HAL_UART_Transmit(&huart2, (uint8_t*)string, strlen(string), 0xffffff); // send message via UART
    }
}

void my_printf(const char *fmt, ...) // custom printf() function
{
    va_list argp;
    va_start(argp, fmt);
    vprint( fmt, argp);
    va_end(argp);
}
uint32_t MCU_Unique_ID()
{
	// Fold the 96-bit factory unique ID down to one 32-bit word for logging
	uint32_t uid0 = *(uint32_t *)0x1FFFF7AC;
	uint32_t uid1 = *(uint32_t *)0x1FFFF7B0;
	uint32_t uid2 = *(uint32_t *)0x1FFFF7B4;

	return uid0 ^ uid1 ^ uid2;
}

// ---------- UART byte-received callback (USART1 = LoRa module, USART2 = Raspberry Pi) ----------
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
    	// Byte received from the Raspberry Pi link. Nothing consumes it yet;
    	// re-arm reception so the UART stays live.
        HAL_UART_Receive_IT(&huart2, rx_buffer, 1);
    }
    if (huart->Instance == USART1)
    {	// LoRA module received byte
    	HAL_GPIO_WritePin(G_COMM_GPIO_Port,  G_COMM_Pin,  GPIO_PIN_SET);
    	uint16_t next_head = (rx_head + 1) % RX_BUF_SIZE;

		// Drop the byte if the buffer is full rather than overwriting unread data
		if (next_head != rx_tail)
		{
			rx_circ_buf[rx_head] = LoRA_rx_buffer[0];
			rx_head = next_head;
		}
		HAL_GPIO_WritePin(G_COMM_GPIO_Port,  G_COMM_Pin,  GPIO_PIN_RESET);
    	HAL_UART_Receive_IT(&huart1, LoRA_rx_buffer, 1);

    }
}

// On a UART error (overrun, framing, noise) the HAL aborts the active
// interrupt-driven receive and does not call RxCpltCallback, which would
// otherwise leave that UART permanently un-armed. Re-arm it here so reception
// keeps running.
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
        HAL_UART_Receive_IT(&huart1, LoRA_rx_buffer, 1);
    else if (huart->Instance == USART2)
        HAL_UART_Receive_IT(&huart2, rx_buffer, 1);
}

uint16_t UART_Available(void)
{
    if (rx_head >= rx_tail)
        return rx_head - rx_tail;
    else
        return RX_BUF_SIZE - rx_tail + rx_head;
}

void UART_ResetBuffer(void)
{
    __disable_irq();     // guard against the RX ISR touching the buffer mid-reset
    memset(rx_circ_buf, 0, RX_BUF_SIZE);
    rx_head = 0;
    rx_tail = 0;
    __enable_irq();
}

uint8_t UART_ReadByte(void)
{
    uint8_t byte = rx_circ_buf[rx_tail];
    rx_tail = (rx_tail + 1) % RX_BUF_SIZE;
    return byte;
}

volatile uint32_t global_100ms_counter=0;
//timer period elapsed callback function
//Period elapsed callback in non blocking mode
// Callback for  timer14, every 10 ms
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	static uint16_t divider_counter = 0;

    if(htim == &htim14)
	{ //every 10 ms

    	divider_counter++;
		if(divider_counter%10==0)
		{  //every 100 ms
			divider_counter=0;
			global_100ms_counter++;
			communication_alerting_cnt++;

			HAL_GPIO_WritePin(GPIO_IO1_GPIO_Port,  GPIO_IO1_Pin,  GPIO_PIN_SET);  //Signal trace
			HAL_GPIO_WritePin(GPIO_IO1_GPIO_Port,  GPIO_IO1_Pin,  GPIO_PIN_RESET);
		}
	}
}

void setup_HW()
{
	// LED indicator set to OFF
	HAL_GPIO_WritePin(R_ERROR_GPIO_Port, R_ERROR_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(G_WRK_GPIO_Port,   G_WRK_Pin,   GPIO_PIN_RESET);
	HAL_GPIO_WritePin(G_COMM_GPIO_Port,  G_COMM_Pin,  GPIO_PIN_RESET);

	// LoRA module setup
	HAL_GPIO_WritePin(MODULE_M0_GPIO_Port,  MODULE_M0_Pin,  GPIO_PIN_RESET);
	HAL_GPIO_WritePin(MODULE_M1_GPIO_Port,  MODULE_M1_Pin,  GPIO_PIN_RESET);

	// signal TRACE pin
	HAL_GPIO_WritePin(GPIO_IO1_GPIO_Port,  GPIO_IO1_Pin,  GPIO_PIN_RESET);
}

void toggle_LED_WRK_indicator()
{
	HAL_GPIO_TogglePin(G_WRK_GPIO_Port, G_WRK_Pin);
}


void set_error_LED(uint8_t val)
{
	if(val==1)
		HAL_GPIO_WritePin(R_ERROR_GPIO_Port, R_ERROR_Pin, GPIO_PIN_SET);
	else
		HAL_GPIO_WritePin(R_ERROR_GPIO_Port, R_ERROR_Pin, GPIO_PIN_RESET);
}

// set LED error indicator in case of missing communication packets
void communication_alert_check()
{
	if(communication_alerting_cnt>300)  //30 sec
	{
		HAL_GPIO_WritePin(R_ERROR_GPIO_Port, R_ERROR_Pin, GPIO_PIN_SET);
		HAL_GPIO_WritePin(G_COMM_GPIO_Port,  G_COMM_Pin,  GPIO_PIN_RESET);
		if((communication_alerting_cnt%100)==0)
		{
			my_printf("Waiting for communication %d\n\r",communication_alerting_cnt);
			communication_alerting_cnt++;
		}
		if (communication_alerting_cnt>900)
		{
			my_printf("REBOOT...\n\r");
			// Call the system reset function to reboot
			  NVIC_SystemReset();
		}
	}
	else
	{
		HAL_GPIO_WritePin(R_ERROR_GPIO_Port, R_ERROR_Pin, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(G_COMM_GPIO_Port,  G_COMM_Pin,  GPIO_PIN_SET);
	}

}
void LED_indicator_init()
{
	  HAL_GPIO_WritePin(G_WRK_GPIO_Port, G_WRK_Pin, GPIO_PIN_SET);
	  HAL_GPIO_WritePin(R_ERROR_GPIO_Port, R_ERROR_Pin, GPIO_PIN_SET);
	  HAL_GPIO_WritePin(G_COMM_GPIO_Port,  G_COMM_Pin,  GPIO_PIN_SET);
	  HAL_Delay(200);	//ms delay
	  HAL_GPIO_WritePin(G_WRK_GPIO_Port, G_WRK_Pin, GPIO_PIN_RESET);
	  HAL_GPIO_WritePin(R_ERROR_GPIO_Port, R_ERROR_Pin, GPIO_PIN_RESET);
	  HAL_GPIO_WritePin(G_COMM_GPIO_Port,  G_COMM_Pin,  GPIO_PIN_RESET);
	  HAL_Delay(200);	//ms delay

}
/*
 * 24-bit sensor message layout (3 payload bytes):
 *
 *	Bits	Field		Size	Description
 *	23–19	Device ID	5 bits	0–31 (up to 32 devices)
 *	18–17	Sensor Type	2 bits	00 = Temp, 01 = Humidity, 10 = Distance, 11 = Reserved
 *	16–3	Sensor Value	14 bits	Raw sensor reading (0–16383)
 *	2–0	CRC3		3 bits	CRC (polynomial x³ + x + 1, 0x03)
 *
 *	|23 22 21 20 19|18 17|16 ........ 3|2 1 0|
 *	|  Device ID   |Type |  Value(14)  |CRC3 |
 */

uint8_t crc3(uint32_t data) {
    uint8_t crc = 0x07;
    for (int i = 0; i < 21; i++) { // 21 bits before CRC
        uint8_t bit = ((data >> (23 - i)) & 1) ^ ((crc >> 2) & 1);
        crc <<= 1;
        if (bit) crc ^= 0x03;
        crc &= 0x07;
    }
    return crc;
}

//DECODING message
typedef struct {
    uint8_t dev_id;
    uint8_t type;
    uint16_t value;
    uint8_t crc_ok;
} SensorMessage;

SensorMessage decode_message(uint32_t msg) {
    SensorMessage m;
    //my_printf("DEBUG:%X\n\r",msg);
    m.dev_id = (msg >> 19) & 0x1F;
    m.type   = (msg >> 17) & 0x03;
    m.value  = (msg >> 3)  & 0x3FFF;
    uint8_t crc = msg & 0x07;
    uint8_t expected_crc = crc3(msg & 0xFFFFF8);
    m.crc_ok = (crc == expected_crc);
    return m;
}

void Process_UART_LoRA_module_Data(void)
{
	communication_alert_check();
    while (UART_Available() >= 6)
    {
        // read 6-byte message
        uint8_t msg[6];
        //my_printf("Msg: ");   //debug only
        for (int i = 0; i < 6; i++)
        {
            msg[i] = UART_ReadByte();		//
           // my_printf(" %02X ",msg[i]); //debug only
        }
        //my_printf("\n\r");  //debug only
        // ---- Decode your message here ----
        communication_alerting_cnt=0;  // reset the communication alerter
        uint32_t to_be_decoded=0;
        to_be_decoded = (msg[3]<<16)+(msg[4]<<8)+msg[5];
        SensorMessage m_decoded = decode_message(to_be_decoded);

        if(m_decoded.crc_ok!=1)
        {
        	my_printf("CRC error !  ID:%d Type:%d Val:%d CRC:%d\n\r",m_decoded.dev_id,m_decoded.type,m_decoded.value,m_decoded.crc_ok);
        	UART_ResetBuffer();
        	set_error_LED(1);
        }
        else
        {
			switch (m_decoded.type) {
				case 0: my_printf("SensorID: %d DISTANCE=%d [mm]\n\r",m_decoded.dev_id,m_decoded.value);	break;
				case 1:
					if((m_decoded.value&0x80)>0)
						my_printf("SensorID: %d TEMPERATURE=-%d [C]\n\r",m_decoded.dev_id,m_decoded.value&0x7F);
					else
						my_printf("SensorID: %d TEMPERATURE=%d [C]\n\r",m_decoded.dev_id,m_decoded.value&0x7F);
					break;
				case 2: my_printf("SensorID: %d HUMIDITY=%d [%%]\n\r",m_decoded.dev_id,m_decoded.value);	break;
				default:
					break;
			}
        }
    }
    //my_printf("DEBUG:In BUFF bytes:%d\n\r",UART_Available());
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
	uint16_t periodic_timer=0;
	uint32_t tick_counter;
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
  MX_CRC_Init();
  MX_IWDG_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_TIM14_Init();
  /* USER CODE BEGIN 2 */
	my_printf("INOKRON LoRA concentrator,  SystemCoreClock=%d [Hz] MCU ID:%X\n\r",SystemCoreClock,MCU_Unique_ID());
	setup_HW();
	LED_indicator_init();
	HAL_TIM_Base_Start_IT(&htim14);

	// Start first UART reception (non-blocking)
	// --- Flush UART2 buffer before enabling interrupts ---

	volatile uint32_t tmp;
	tmp = huart2.Instance->RDR;  // clear any junk
	(void)tmp;
	__HAL_UART_CLEAR_OREFLAG(&huart2);
	HAL_UART_Receive_IT(&huart2, rx_buffer, 1);
	HAL_UART_Receive_IT(&huart1, LoRA_rx_buffer, 1);
	tick_counter = HAL_GetTick();  // increased every 1ms

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  HAL_IWDG_Refresh(&hiwdg);  //reset WDT
	  Process_UART_LoRA_module_Data();
	  periodic_timer++;
	 //if((global_100ms_counter%10)==0)
		 if((HAL_GetTick() - tick_counter) > 1000)
		 {
			 tick_counter = HAL_GetTick();
	      	 toggle_LED_WRK_indicator();
		 }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	 // my_printf("Global 100ms cnt=%u , Tick cnt=%u\n\r",global_100ms_counter,tick_counter);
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL12;
  RCC_OscInitStruct.PLL.PREDIV = RCC_PREDIV_DIV1;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART1;
  PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK1;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief CRC Initialization Function
  * @param None
  * @retval None
  */
static void MX_CRC_Init(void)
{

  /* USER CODE BEGIN CRC_Init 0 */

  /* USER CODE END CRC_Init 0 */

  /* USER CODE BEGIN CRC_Init 1 */

  /* USER CODE END CRC_Init 1 */
  hcrc.Instance = CRC;
  hcrc.Init.DefaultInitValueUse = DEFAULT_INIT_VALUE_ENABLE;
  hcrc.Init.InputDataInversionMode = CRC_INPUTDATA_INVERSION_NONE;
  hcrc.Init.OutputDataInversionMode = CRC_OUTPUTDATA_INVERSION_DISABLE;
  hcrc.InputDataFormat = CRC_INPUTDATA_FORMAT_BYTES;
  if (HAL_CRC_Init(&hcrc) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CRC_Init 2 */

  /* USER CODE END CRC_Init 2 */

}

/**
  * @brief IWDG Initialization Function
  * @param None
  * @retval None
  */
static void MX_IWDG_Init(void)
{

  /* USER CODE BEGIN IWDG_Init 0 */

  /* USER CODE END IWDG_Init 0 */

  /* USER CODE BEGIN IWDG_Init 1 */

  /* USER CODE END IWDG_Init 1 */
  hiwdg.Instance = IWDG;
  hiwdg.Init.Prescaler = IWDG_PRESCALER_32;
  hiwdg.Init.Window = 4095;
  hiwdg.Init.Reload = 4095;
  if (HAL_IWDG_Init(&hiwdg) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN IWDG_Init 2 */

  /* USER CODE END IWDG_Init 2 */

}

/**
  * @brief TIM14 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM14_Init(void)
{

  /* USER CODE BEGIN TIM14_Init 0 */

  /* USER CODE END TIM14_Init 0 */

  /* USER CODE BEGIN TIM14_Init 1 */

  /* USER CODE END TIM14_Init 1 */
  htim14.Instance = TIM14;
  htim14.Init.Prescaler = 47;
  htim14.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim14.Init.Period = 10000;
  htim14.Init.ClockDivision = TIM_CLOCKDIVISION_DIV2;
  htim14.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim14) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM14_Init 2 */

  /* USER CODE END TIM14_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 9600;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 9600;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIO_IO1_GPIO_Port, GPIO_IO1_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, MODULE_M0_Pin|MODULE_M1_Pin|G_COMM_Pin|R_ERROR_Pin
                          |G_WRK_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : GPIO_IO1_Pin */
  GPIO_InitStruct.Pin = GPIO_IO1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIO_IO1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : MODULE_M0_Pin MODULE_M1_Pin G_COMM_Pin R_ERROR_Pin
                           G_WRK_Pin */
  GPIO_InitStruct.Pin = MODULE_M0_Pin|MODULE_M1_Pin|G_COMM_Pin|R_ERROR_Pin
                          |G_WRK_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : MODULE_AUX_Pin */
  GPIO_InitStruct.Pin = MODULE_AUX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(MODULE_AUX_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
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
