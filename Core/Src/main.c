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
#include "string.h"
#include <stdlib.h>
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

int status = -1;
int32_t pos_value = -1;
uint32_t gstat = -1;
uint8_t WData[5] = {0};
int32_t v=-1;
int32_t velo;
int num = 0;

//char msg[] = "OK\r\n";

char msg[64];


/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

SPI_HandleTypeDef hspi3;

UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */

uint8_t rx_buffer[16];
uint8_t rx_data;
int rx_index = 0;
char d;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI3_Init(void);
static void MX_USART3_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

void tmc5160_write_all(uint8_t* data)
{
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET); // CS1 Low
	HAL_SPI_Transmit(&hspi3, data, 5, HAL_MAX_DELAY);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);   // CS1 High

	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET); // CS2 Low
	HAL_SPI_Transmit(&hspi3, data, 5, HAL_MAX_DELAY);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);   // CS2 High

	HAL_GPIO_WritePin(GPIOE, GPIO_PIN_8, GPIO_PIN_RESET); // CS3 Low
	HAL_SPI_Transmit(&hspi3, data, 5, HAL_MAX_DELAY);
	HAL_GPIO_WritePin(GPIOE, GPIO_PIN_8, GPIO_PIN_SET);   // CS3 High
}

void tmc5160_write(uint8_t* data, char motor)
{
	if (motor == 'X'){
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET); // CS1 Low
		HAL_SPI_Transmit(&hspi3, data, 5, HAL_MAX_DELAY);
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);   // CS1 High
		//	HAL_Delay(100);
	}

	if (motor == 'Y'){
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET); // CS2 Low
		HAL_SPI_Transmit(&hspi3, data, 5, HAL_MAX_DELAY);
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);   // CS2 High
		//	HAL_Delay(100);
	}
//
	if (motor == 'Z'){
		HAL_GPIO_WritePin(GPIOE, GPIO_PIN_8, GPIO_PIN_RESET); // CS3 Low
		HAL_SPI_Transmit(&hspi3, data, 5, HAL_MAX_DELAY);
		HAL_GPIO_WritePin(GPIOE, GPIO_PIN_8, GPIO_PIN_SET);   // CS3 High
		//	HAL_Delay(100);
	}

}

void tmc5160_velocity(uint32_t vel, char motor)
{
	vel *= 1.3981013; //1.3981.. is the time ratio according to "Microstep velocity time reference t for velocities: TSTEP = fCLK / fSTEP" see ref on p. 81 of datasheet
	uint32_t v1;
	uint8_t WData[5] = {0};

	v1 = vel >> 1; // >> 1 (to divide by 2)

	//Acceleration threshold velocity V1
	WData[0] = 0xA5; //V1 speed register
	WData[1] = (v1 & 0xFF000000) >> 24;
	WData[2] = (v1 & 0x00FF0000) >> 16;
	WData[3] = (v1 & 0x0000FF00) >> 8;
	WData[4] = (v1 & 0x000000FF);
	tmc5160_write(WData, motor);

	//VMAX
	WData[0] = 0xA7; //VMAX speed register
	WData[1] = (vel & 0xFF000000) >> 24;
	WData[2] = (vel & 0x00FF0000) >> 16;
	WData[3] = (vel & 0x0000FF00) >> 8;
	WData[4] = (vel & 0x000000FF);
	tmc5160_write(WData, motor);

}

void tmc5160_position(int32_t position, char motor)
{
	uint8_t WData[5] = {0};

	WData[0] = 0xA0; WData[1] = 0x00; WData[2] = 0x00; WData[3] = 0x00; WData[4] = 0x00; //SPI send: 0xA000000000; // RAMPMODE = 1 (position move)
	  tmc5160_write(WData, motor);

	WData[0] = 0xAD; //moving register
	WData[1] = (position & 0xFF000000) >> 24; //position in steps
	WData[2] = (position & 0x00FF0000) >> 16;
	WData[3] = (position & 0x0000FF00) >> 8;
	WData[4] = (position & 0x000000FF);
	tmc5160_write(WData, motor);
}

void tmc5160_set_microstepping(uint16_t usteps, char motor) {
    uint8_t mres_val;

    // Map the actual step count to the MRES register value
    switch(usteps) {
        case 256: mres_val = 0; break;
        case 128: mres_val = 1; break;
        case 64:  mres_val = 2; break;
        case 32:  mres_val = 3; break;
        case 16:  mres_val = 4; break;
        case 8:   mres_val = 5; break;
        case 4:   mres_val = 6; break;
        case 2:   mres_val = 7; break;
        case 1:   mres_val = 8; break;
        default:  mres_val = 0; break; // Default to 256 if invalid
    }

    uint8_t WData[5] = {0};
    WData[0] = 0xEC; // CHOPCONF Write Address

    /* Byte 1 (WData[1]) contains:
       Bit 28: intpol (set to 1 to interpolate to 256 internally)
       Bit 27-24: MRES
    */
//    WData[1] = (mres_val & 0x0F);
    WData[1] = (0x10) | (mres_val & 0x0F); // 0x10 enables interpolation for smoothness
    WData[2] = 0x00;
    WData[3] = 0x00;
    WData[4] = 0xC3; // Keeping your working TOFF=3, HSTRT=4, HEND=1, TBL=2

    tmc5160_write(WData,motor);
}

void tmc5160_init()
{

	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET); //CS HIGH

	HAL_Delay(100);

	uint8_t WData[5] = {0};

	// CHOPCONF: TOFF=3, HSTRT=4, HEND=1, TBL=2, CHM=0 (SpreadCycle)
	WData[0] = 0xEC; WData[1] = 0x00; WData[2] = 0x00; WData[3] = 0x00; WData[4] = 0xC3;
	tmc5160_write_all(WData);

	//  IHOLDDELAY=10,  IRUN=10/31,  IHOLD=02/31
	WData[0] = 0x90; WData[1] = 0x00; WData[2] = 0x00; WData[3] = 0x04; WData[4] = 0x04;
	tmc5160_write_all(WData);

	// TPOWERDOWN=10: Delay before power down in stand still
	WData[0] = 0x91; WData[1] = 0x00; WData[2] = 0x00; WData[3] = 0x00; WData[4] = 0x0A;
	tmc5160_write_all(WData);

	// EN_PWM_MODE=1 enables StealthChop (with default PWMCONF)
	WData[0] = 0x80; WData[1] = 0x00; WData[2] = 0x00; WData[3] = 0x00; WData[4] = 0x04;
	tmc5160_write_all(WData);

//	tmc5160_velocity(1000000); //initial vel config

	// TPWM_THRS=200 yields a switching velocity about 35000 = ca. 30RPM
	WData[0] = 0x93; WData[1] = 0x00; WData[2] = 0x00; WData[3] = 0x00; WData[4] = 0xC8;
	tmc5160_write_all(WData);

	// RAMPMODE = 0 (Target position move)
//	WData[0] = 0xA0; WData[1] = 0x00; WData[2] = 0x00; WData[3] = 0x00; WData[4] = 0x00;
	WData[0] = 0xA0; WData[1] = 0x00; WData[2] = 0x00; WData[3] = 0x00; WData[4] = 0x02;
	tmc5160_write_all(WData);

	// Start acceleration = 10 (Near start)
	WData[0] = 0xA3; WData[1] = 0x00; WData[2] = 0x00; WData[3] = 0x00; WData[4] = 0x0A;
	tmc5160_write_all(WData);

	// A1 = 10 000 First acceleration
	WData[0] = 0xA4; WData[1] = 0x00; WData[2] = 0x00; WData[3] = 0x6e; WData[4] = 0x20;
	tmc5160_write_all(WData);

	// AMAX = 5 000 Acceleration above V1
	WData[0] = 0xA6; WData[1] = 0x00; WData[2] = 0x00; WData[3] = 0x23; WData[4] = 0x88;
	tmc5160_write_all(WData);

	// DMAX = 5 000 Deceleration above V1
	WData[0] = 0xA8; WData[1] = 0x00; WData[2] = 0x00; WData[3] = 0x23; WData[4] = 0x88;
	tmc5160_write_all(WData);

	// D1 = 10 000 Deceleration below V1
	WData[0] = 0xAA; WData[1] = 0x00; WData[2] = 0x00; WData[3] = 0x6e; WData[4] = 0x20;
	tmc5160_write_all(WData);

	// VSTOP = 10 Stop velocity (Near to zero)
	WData[0] = 0xAB; WData[1] = 0x00; WData[2] = 0x00; WData[3] = 0x00; WData[4] = 0x0A;
	tmc5160_write_all(WData);

	HAL_Delay(10);
}

void tmc5160_direction(char dir, char motor){
	// dir == 0 :clockwise
	// dir == 1 :anti-clockwise
//	tmc5160_velocity(0, motor);
//
//	HAL_Delay(100);
	if (dir == 'F' ){
		WData[0] = 0xA0; WData[1] = 0x00; WData[2] = 0x00; WData[3] = 0x00; WData[4] = 0x01;
		tmc5160_write(WData, motor);
	}
	else if (dir == 'B'){
		WData[0] = 0xA0; WData[1] = 0x00; WData[2] = 0x00; WData[3] = 0x00; WData[4] = 0x02;
		tmc5160_write(WData, motor);

	} else{
		WData[0] = 0xA0; WData[1] = 0x00; WData[2] = 0x00; WData[3] = 0x00; WData[4] = 0x01;
		tmc5160_write(WData, motor);
	}

}

void tmc5160_get_position(void) {
    uint8_t txData[5] = {0x21, 0, 0, 0, 0}; // 0x21 is XACTUAL
    uint8_t rxData[5] = {0};

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET); // CS Low
    // We use TransmitReceive because we must send the address to get data back
    HAL_SPI_TransmitReceive(&hspi3, txData, rxData, 5, HAL_MAX_DELAY);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);   // CS High

    // The first byte rxData[0] is the SPI Status.
    // Data is in bytes 1, 2, 3, and 4.
    int32_t position = ((int32_t)rxData[1] << 24) |
                       ((int32_t)rxData[2] << 16) |
                       ((int32_t)rxData[3] << 8)  |
                       ((int32_t)rxData[4]);
    pos_value = position;
}

void tmc5160_acceleration(uint32_t acc, char motor)
{
	uint8_t WData[5] = {0};
	uint8_t Tk = 65; //time constant. Acceleration equals steps/Tk see ref on p. 81 of datasheet
	acc = acc / Tk;

	WData[0] = 0xA3; WData[1] = 0x00; WData[2] = 0x00; WData[3] = 0x00; WData[4] = 0x0A; // Start acceleration = 10 (Near start)
	tmc5160_write(WData, motor);

	// A1 First acceleration
	WData[0] = 0xA4;
	WData[3] = (acc & 0x0000FF00) >> 8;
	WData[4] = (acc & 0x000000FF);
	tmc5160_write(WData, motor);

	// AMAX Acceleration above V1
	WData[0] = 0xA6;
	WData[3] = (acc & 0x0000FF00) >> 8;
	WData[4] = (acc & 0x000000FF);
	tmc5160_write(WData, motor);

	// DMAX Deceleration above V1
	WData[0] = 0xA8;
	WData[3] = (acc & 0x0000FF00) >> 8;
	WData[4] = (acc & 0x000000FF);
	tmc5160_write(WData, motor);

	// D1 Deceleration below V1
	WData[0] = 0xAA;
	WData[3] = (acc & 0x0000FF00) >> 8;
	WData[4] = (acc & 0x000000FF);
	tmc5160_write(WData, motor);

	WData[0] = 0xAB; WData[1] = 0x00; WData[2] = 0x00; WData[3] = 0x00; WData[4] = 0x0A; // VSTOP = 10 Stop velocity (Near to zero)
	tmc5160_write(WData, motor);
}

void process_command(char* cmd) {
	d = cmd[1];
	HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_14);
    if (cmd[1] == 'V') {
        v = atoi(&cmd[2]);
        velo = cmd[2];
		tmc5160_velocity(v, cmd[0]);
    } else if (cmd[1] == 'A'){
    	int16_t a = atoi(&cmd[2]);
    	tmc5160_acceleration(a, cmd[0]);
    }
    else if (cmd[1] == 'P') {
        int32_t p = atoi(&cmd[2]);
        tmc5160_position(p, cmd[0]);
    } else if (cmd[1] == 'S') {
        tmc5160_velocity(0, cmd[0]);
    } else if (cmd[1] == 'D'){
    	d = cmd[2];
    	tmc5160_direction(d, cmd[0]);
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
  MX_SPI3_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */

  HAL_Delay(100);
//
  tmc5160_init();
//
  tmc5160_set_microstepping(256, 'X');
  tmc5160_set_microstepping(256, 'Y');
  tmc5160_set_microstepping(256, 'Z');
//
  HAL_Delay(1000);

//  HAL_NVIC_SetPriority(USART3_IRQn, 0, 0);
//  HAL_NVIC_EnableIRQ(USART3_IRQn);

  HAL_UART_Receive_IT(&huart3, (uint8_t*)&rx_data, 1);
  /* USER CODE END 2 */

  /* Initialize leds */
  BSP_LED_Init(LED_RED);

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  tmc5160_velocity(0, 'X');
  tmc5160_velocity(0, 'Y');
  tmc5160_velocity(0, 'Z');
//  HAL_Delay(2000);

 while (1)
 {
//	 sprintf(msg, "OK:%d\r\n", num);
//	 num++;
//	 HAL_UART_Transmit(&huart3, (uint8_t*)msg, strlen(msg), 100);
//	 HAL_Delay(2000);
//	 tmc5160_get_position();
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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 9;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 1;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOMEDIUM;
  RCC_OscInitStruct.PLL.PLLFRACN = 3072;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV1;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief SPI3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI3_Init(void)
{

  /* USER CODE BEGIN SPI3_Init 0 */

  /* USER CODE END SPI3_Init 0 */

  /* USER CODE BEGIN SPI3_Init 1 */

  /* USER CODE END SPI3_Init 1 */
  /* SPI3 parameter configuration*/
  hspi3.Instance = SPI3;
  hspi3.Init.Mode = SPI_MODE_MASTER;
  hspi3.Init.Direction = SPI_DIRECTION_2LINES;
  hspi3.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi3.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi3.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi3.Init.NSS = SPI_NSS_SOFT;
  hspi3.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
  hspi3.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi3.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi3.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi3.Init.CRCPolynomial = 0x0;
  hspi3.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  hspi3.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
  hspi3.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  hspi3.Init.TxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi3.Init.RxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi3.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
  hspi3.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  hspi3.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  hspi3.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_DISABLE;
  hspi3.Init.IOSwap = SPI_IO_SWAP_DISABLE;
  if (HAL_SPI_Init(&hspi3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI3_Init 2 */

  /* USER CODE END SPI3_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart3, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart3, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_8, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, CSN1_Pin|CSN2_Pin|CSN3_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PE8 */
  GPIO_InitStruct.Pin = GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : CSN1_Pin CSN2_Pin CSN3_Pin */
  GPIO_InitStruct.Pin = CSN1_Pin|CSN2_Pin|CSN3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART3) {
        // Toggle LED every byte to prove the interrupt is alive
        HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_14);

        if (rx_data == '\n' || rx_data == '\r') {
            if (rx_index > 0) {
                rx_buffer[rx_index] = '\0';
                process_command((char*)rx_buffer);
                rx_index = 0;
            }
        } else {
            if (rx_index < sizeof(rx_buffer) - 1) {
                rx_buffer[rx_index++] = rx_data;
            } else {
                rx_index = 0; // Prevent overflow
            }
        }

        // RE-ENABLE: Ensure this is the last thing you do
        if (HAL_UART_Receive_IT(huart, (uint8_t*)&rx_data, 1) != HAL_OK) {
            // If it fails, clear errors and force it
//            __HAL_UART_CLEAR_OREF(huart);
            HAL_UART_Receive_IT(huart, (uint8_t*)&rx_data, 1);
        }
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART3) {
        // Clear the error flags
        __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_FEF);

        // Restart the interrupt listening
        HAL_UART_Receive_IT(huart, (uint8_t*)&rx_data, 1);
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
