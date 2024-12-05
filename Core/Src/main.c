/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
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
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
/*** Globals *********/
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include "reyax_driver.h"

// This is a test comment

char MotorMessage[] = {0};

/*********************antenna defines*******************/
#define BUFFER_SIZE 50

/*  The network will be the same for these two devices
	The Network ID in LoRa communication, such as the one set by LoRa_SetNetworkID(15)
	is a parameter used to define a group of devices that can communicate with each
	other within a LoRa network.
*/

#define LoRa_NetworkID 13

#define alphaAddress 1
#define betaAddress 2

// Alpha and Beta are buffers for the two Reyax
char alphaRX_Buffer[BUFFER_SIZE]= {0};
char alphaTX_Buffer[BUFFER_SIZE]= {0};
char betaTX_Buffer[BUFFER_SIZE] = {0};
char betaRX_Buffer[BUFFER_SIZE] = {0};

// TTYRX_Buffer comes from the terminal console
char TTYRX_Buffer[BUFFER_SIZE] = {0};

UART_HandleTypeDef *alphaUART,*betaUART;

uint8_t alphaRX_Index = 0;  // Index for the buffer
uint8_t betaRX_Index = 0;  // Index for the buffer
uint8_t alphabyteReceived = 0; // Store the last received byte
uint8_t betabyteReceived = 0; // Store the last received byte

uint8_t recvd_data; // byte in from USART
volatile uint8_t betaDataReadyFlag = 0; // Global flag to signal data received
MessageElement alpha_element,beta_element;
/*********************antenna defines*******************/





/*******************************LED Globals***************************************/
#define LED_MAX 144
#define USE_BRIGHTNESS 1
#define PI 3.14159265
#define PUTCHAR_PROTOTYPE int __io_putchar(int ch)
uint8_t LED_Data[LED_MAX][4]; // number of LEDs on the strip
uint8_t LED_Mod[LED_MAX][4]; // for brightness
uint16_t pwmData[24 * 144 + 50];
uint16_t effStep = 0;
int datasentflag = 0;
bool hit = 0;
int ir_counter = 0;
/*******************************LED Globals***************************************/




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
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;

DMA_HandleTypeDef hdma_tim1_ch1;


UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for AlphaRXTask */
osThreadId_t AlphaRXTaskHandle;
const osThreadAttr_t AlphaRXTask_attributes = {
  .name = "AlphaRXTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for BetaRXTask */
osThreadId_t BetaRXTaskHandle;
const osThreadAttr_t BetaRXTask_attributes = {
  .name = "BetaRXTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for toggleLED */
osThreadId_t toggleLEDHandle;
const osThreadAttr_t toggleLED_attributes = {
  .name = "toggleLED",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};
/* Definitions for toggleLED2task */
osThreadId_t toggleLED2taskHandle;
const osThreadAttr_t toggleLED2task_attributes = {
  .name = "toggleLED2task",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};
/* Definitions for EnableHitTask */
osThreadId_t EnableHitTaskHandle;
const osThreadAttr_t EnableHitTask_attributes = {
  .name = "EnableHitTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};

/* Definitions for ShowHitTask */
osThreadId_t ShowHitTaskHandle;
const osThreadAttr_t ShowHitTask_attributes = {
  .name = "ShowHitTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow7,
};
/* Definitions for getJoyStick */
osThreadId_t getJoyStickHandle;
const osThreadAttr_t getJoyStick_attributes = {
  .name = "getJoyStick",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal7,
};
/* Definitions for setServo */
osThreadId_t setServoHandle;
const osThreadAttr_t setServo_attributes = {
  .name = "setServo",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal7,
};
/* Definitions for got_alpha_message */
osSemaphoreId_t got_alpha_messageHandle;
const osSemaphoreAttr_t got_alpha_message_attributes = {
  .name = "got_alpha_message"
};
/* Definitions for got_beta_message */
osSemaphoreId_t got_beta_messageHandle;
const osSemaphoreAttr_t got_beta_message_attributes = {
  .name = "got_beta_message"
};
/* Definitions for toggleLEDSem */
osSemaphoreId_t toggleLEDSemHandle;
const osSemaphoreAttr_t toggleLEDSem_attributes = {
  .name = "toggleLEDSem"
};
/* Definitions for toggleLED2sem */
osSemaphoreId_t toggleLED2semHandle;
const osSemaphoreAttr_t toggleLED2sem_attributes = {
  .name = "toggleLED2sem"
};

/* Definitions for got_hit */
osSemaphoreId_t got_hitHandle;
const osSemaphoreAttr_t got_hit_attributes = {
  .name = "got_hit"
};
/* Definitions for JoyStick */
osSemaphoreId_t JoyStickHandle;
const osSemaphoreAttr_t JoyStick_attributes = {
  .name = "JoyStick"
};
/* Definitions for ServoMotor */
osSemaphoreId_t ServoMotorHandle;
const osSemaphoreAttr_t ServoMotor_attributes = {
  .name = "ServoMotor"

};
/* USER CODE BEGIN PV */
uint32_t value_adc [2];
const int adcChannelCount = sizeof (value_adc) / sizeof (value_adc[0]);
volatile int adcConversionComplete = 0;



/**************************Motor control variables****************************/
uint16_t x = 250;
uint16_t y = 250;

char xInt[] = "";
char yInt[] = "";
/**************************Motor control variables****************************/




/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM1_Init(void);
static void MX_ADC1_Init(void);

static void MX_TIM3_Init(void);

void StartDefaultTask(void *argument);
void GetAlphaRXTask(void *argument);
void GetBetaRXTask(void *argument);
void ToggleLED(void *argument);
void toggleLED2(void *argument);

void Enable_Hit_Task(void *argument);
void Show_Hit_Task(void *argument);
void StartGetJoystick(void *argument);
void StartSetServo(void *argument);


/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */





/***********************************Light changing controls**************************************/
void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
{
	HAL_TIM_PWM_Stop_DMA(&htim1, TIM_CHANNEL_1);
	datasentflag = 1;
}

void WS2812_Send (void)
  {
    uint32_t indx = 0;
    uint32_t color; // 32 variable for the 24 bit color data

    for (int i = 0; i<144; i++) // each LED is done individually
    {
      color = ((LED_Mod [i][1]) << 16) | (LED_Mod[i][2]<<8) | (LED_Mod[i][3]); // shift green 16 , red 8 and blue 0

      for (int i = 23; i >= 0; i --) // MSB is sent first
      {
        if (color&(1 << i)) // to send a 1 the signal is high 68 percent of the time and low 32 percent
                          // to send a 0 the signal is low 68 percent of the time and high 32 percent
        {
          pwmData[indx] = 60; // 2/3 of  90 (to send a 1)

        } else pwmData[indx] = 30; // 1/3 of 90 (to send a 0)

        indx ++;

      }
    }

    for (int i = 0; i < 50; i ++) // keep line low for more than 50 to go the second LED, third then ...
    {
      pwmData[indx] = 0;
      indx ++;
    }

    HAL_TIM_PWM_Start_DMA(&htim1, TIM_CHANNEL_1, (uint32_t *)pwmData, indx); // sent the data to the DMA
    while (!datasentflag){}; // DMA is stopped and ready to send another set of data
    datasentflag = 0;
  }
/***********************************Light changing controls**************************************/




/***********************************Light changing options**************************************/
void Set_LED(int LEDnum, int Red, int Green, int Blue)
{
	LED_Data[LEDnum][0] = LEDnum; // first in list is the LED number
	LED_Data[LEDnum][1] = Green; // second in list is the green color code
	LED_Data[LEDnum][2] = Red; // third in list is the red color code
	LED_Data[LEDnum][3] = Blue; // fourth in list is the blue color code
}

void Set_Brightness (int brightness) // brightness for LEDS from 0- 45 (255 is 100% and 53 is 25% bright scaled to 45 to be some what linear)
{
# if USE_BRIGHTNESS

	if (brightness > 45) brightness = 45;

	for (int i =0; i< 144; i++)
	{
		LED_Mod[i][0] = LED_Data[i][0]; // don't change the first value in the column since its the LED number
		for (int j =1; j<4; j++)
		{
			float angle = 90-brightness; // in degrees
			angle = angle*PI / 180; //in radians
			LED_Mod[i][j] = (LED_Data[i][j])/(tan(angle)); // for the rest columns divide LED data by tangent value and store it in LED Mod
		}

	}
#endif
}

uint8_t rainbow_effect_right(void)
  {
      // Strip ID: 0 - Effect: Rainbow - LEDS: 144
      // Steps: 138 - Delay: 20
      // Colors: 3 (255.0.0, 0.255.0, 0.0.255)
      // Options: rainbowlen=166, toLeft=true,
    float factor1, factor2;
    uint16_t ind;
    for(uint16_t j=0;j<144;j++) {
      ind = (uint16_t) (effStep + j * 0.8313253012048193);
      switch((int)((ind % 138) / 46)) {
        case 0: factor1 = 1.0 - ((float)(ind % 138 - 0 * 46) / 46);
                factor2 = (float)((int)(ind - 0) % 138) / 46;
                Set_LED(j, 255 * factor1 + 0 * factor2, 0 * factor1 + 255 * factor2, 0 * factor1 + 0 * factor2);
                WS2812_Send();
                break;
        case 1: factor1 = 1.0 - ((float)(ind % 138 - 1 * 46) / 46);
                factor2 = (float)((int)(ind - 46) % 138) / 46;
                Set_LED(j, 0 * factor1 + 0 * factor2, 255 * factor1 + 0 * factor2, 0 * factor1 + 255 * factor2);
                WS2812_Send();
                break;
        case 2: factor1 = 1.0 - ((float)(ind % 138 - 2 * 46) / 46);
                factor2 = (float)((int)(ind - 92) % 138) / 46;
                Set_LED(j, 0 * factor1 + 255 * factor2, 0 * factor1 + 0 * factor2, 255 * factor1 + 0 * factor2);
                WS2812_Send();
                break;
      }
    }
    if(effStep >= 138) {effStep = 0; return 0x03; }
    else effStep++;
    return 0x01;
  }

int8_t red()
  { // turn all LEDs red
      for (int i = 0; i < 144; i++) {
          Set_LED(i, 255, 0, 0);
          WS2812_Send();
      } return 0;
  }


int8_t purple()
  { // turn all LEDs purple
      for (int i = 0; i < 144; i++) {
          Set_LED(i, 102, 0, 204);
          WS2812_Send();
      }return 0;
  }


int8_t off()
  {
      for (int i = 0; i < 144; i++) {
          Set_LED(i, 0, 0, 0);
      }
      WS2812_Send();
      return 0;
  }
/***********************************Light changing options**************************************/






void Read_and_Transmit_Task()
	{
	uint8_t receive_byte;
	uint8_t bytes_in =0;
	uint8_t xmitmsg[] = "\n\rInput Line to Send from Alpha ->";
	uint8_t sndmsg[] = "\n\rSending -> ";
	uint8_t *xmitmsg_ptr = xmitmsg;
	uint8_t *sndmsg_ptr = sndmsg;

		bytes_in = 0;
		receive_byte = 0;
		// Send out the
		HAL_UART_Transmit(&huart2, xmitmsg_ptr, 23, HAL_MAX_DELAY);

		/* This task reads a line from the Serial/USB port and
		 * transmits out to the REYAX using the drivers
		 * Note that this is polling!  One byte at a time.  Very inefficient
		 */
		while (receive_byte != '\r')
		{
			while (HAL_UART_Receive(&huart2, &receive_byte, 1,10) != HAL_OK) HAL_Delay(1);
			/* Now we have a byte, if it's a carriage return, send the string
			 * If not, put it on the buffer
			 */
			TTYRX_Buffer[bytes_in] = receive_byte;
			HAL_UART_Transmit(&huart2, (uint8_t*) &TTYRX_Buffer[bytes_in++] , 1, HAL_MAX_DELAY);  //echo each one as it's typed
		}

		TTYRX_Buffer[bytes_in++] = '\n'; // Add a line_feed
		// Tell the User what we got and what we're sending
		HAL_UART_Transmit(&huart2, sndmsg_ptr, 13, HAL_MAX_DELAY);
		//HAL_UART_Transmit(&huart2, receive_buffer_ptr, bytes_in, HAL_MAX_DELAY);
		HAL_UART_Transmit(&huart2, (uint8_t*) &TTYRX_Buffer, bytes_in, HAL_MAX_DELAY);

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



  /*****************************adc for controller***************************/
  HAL_ADC_Start_DMA(&hadc1,(uint32_t*) value_adc, adcChannelCount);
  /*****************************adc for controller***************************/





  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART2_UART_Init();
  MX_USART1_UART_Init();
  MX_USART3_UART_Init();
  MX_TIM2_Init();
  MX_TIM1_Init();
  MX_ADC1_Init();

  /* USER CODE BEGIN 2 */

  alphaUART = &huart1;
  betaUART = &huart3;
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);




  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* Create the semaphores(s) */
  /* creation of got_alpha_message */
  got_alpha_messageHandle = osSemaphoreNew(1, 1, &got_alpha_message_attributes);

  /* creation of got_beta_message */
  got_beta_messageHandle = osSemaphoreNew(1, 1, &got_beta_message_attributes);

  /* creation of toggleLEDSem */
  toggleLEDSemHandle = osSemaphoreNew(1, 0, &toggleLEDSem_attributes);

  /* creation of toggleLED2sem */
  toggleLED2semHandle = osSemaphoreNew(1, 0, &toggleLED2sem_attributes);


  /* creation of got_hit */
  got_hitHandle = osSemaphoreNew(1, 0, &got_hit_attributes);

  /* creation of JoyStick */
  JoyStickHandle = osSemaphoreNew(1, 1, &JoyStick_attributes);

  /* creation of ServoMotor */
  ServoMotorHandle = osSemaphoreNew(1, 1, &ServoMotor_attributes);


  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* For a normal example, wouldn't need both alpha and beta queues.  Each side is going to
   * have it's own processor and a single receive queue
   */

  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of AlphaRXTask */
  AlphaRXTaskHandle = osThreadNew(GetAlphaRXTask, NULL, &AlphaRXTask_attributes);

  /* creation of BetaRXTask */
  BetaRXTaskHandle = osThreadNew(GetBetaRXTask, NULL, &BetaRXTask_attributes);

  /* creation of toggleLED */
  toggleLEDHandle = osThreadNew(ToggleLED, NULL, &toggleLED_attributes);

  /* creation of toggleLED2task */
  toggleLED2taskHandle = osThreadNew(toggleLED2, NULL, &toggleLED2task_attributes);


  /* creation of EnableHitTask */
  EnableHitTaskHandle = osThreadNew(Enable_Hit_Task, NULL, &EnableHitTask_attributes);

  /* creation of ShowHitTask */
  ShowHitTaskHandle = osThreadNew(Show_Hit_Task, NULL, &ShowHitTask_attributes);

  /* creation of getJoyStick */
  getJoyStickHandle = osThreadNew(StartGetJoystick, NULL, &getJoyStick_attributes);

  /* creation of setServo */
  setServoHandle = osThreadNew(StartSetServo, NULL, &setServo_attributes);


  /* USER CODE BEGIN RTOS_THREADS */
  /* creation of AlphaRXTask */
  AlphaRXTaskHandle = osThreadNew(GetAlphaRXTask, NULL, &AlphaRXTask_attributes);
  /* creation of BetaRXTask */
  BetaRXTaskHandle = osThreadNew(GetBetaRXTask, NULL, &BetaRXTask_attributes);
	/* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */



/****************Lights(hit counter)*******************/

/*I'm going to suject something different such as a swithc case in the while loop:
or throw all of this in the interupt call back and make this interupt a high priority than the others.
so that if you are hit, the controls don't work until the time out sequence has finished.
  */
//
//	  if (hit) { // Check if the interrupt has set the `hit` variable
//	  	          ir_counter++; // Increment the counter
//	  	          hit = 0; // Reset the hit flag
//
//	  	          if (ir_counter >= 3) {
//	  	              // If IR light detected 3 times, show red_and_white effect
//	  	        	  purple();
//	  	              Set_Brightness(45); // Adjust brightness
//	  	              WS2812_Send();
//	  	              osDelay(5000); // Pause for effect
//	  	              ir_counter = 0; // Reset counter
//
//	  	          } else {
//	  	              // If fewer than 3 detections, just turn red
//	  	        	  rainbow_effect_right();
//	  	              Set_Brightness(45); // Adjust brightness
//	  	              WS2812_Send();
//	  	              osDelay(5000);
//	  	          }
//
//	  	          // Turn off LEDs after effect
//	  	          off();
//	  	          Set_Brightness(45); // Adjust brightness
//	  	          WS2812_Send(); // Send updated LED data to the strip
//	  	      }
/****************Lights(hit counter)*******************/



/*****************Motor Controls***********************/
//	  if(value_adc[0]>((1551/2)+5) || value_adc[0]<((1551/2)-5)) //check for movement in X-joystick with center error
//		MoveXSend(value_adc[0]);								//send message from alpha to beta to move motor
//	  if(value_adc[1]>(1551/2)+5 || value_adc[1]<(1551/2)-5)	//check for movement in Y-joystick with center error
//	  	MoveYSend(value_adc[1]);								//send message from alpha to beta to move motor



//positioning of x values to motor angle 250 = 180 1250=0

	  if (value_adc[0]>=3700)  // towards xplus
	  		  {
	  			  if (x<=1200)
	  			  {
	  				  char xData[] = "MOVEX";
	  				  x = x + 50;
	  				  SendMotorCommand(x, xInt, xData);
	  			  }
	  		  }
	  		  if (value_adc[0]<=300)  // towards xplus
	  		  {
	  			  if (x>=300)
	  			  {
	  				  char xData[] = "MOVEX";
	  				  x = x - 50;
	  				  SendMotorCommand(x, xInt, xData);
	  			  }
	  		  }
	  		if ((value_adc[1]>=3900))   // towards yplus
	  				  {
	  					  if (y<=1200)
	  					  {
	  						  char yData[] = "MOVEY";
	  						  y = y + 50;
	  						  SendMotorCommand(y, yInt, yData);
	  					  }
	  				  }

	  				  if ((value_adc[1]<=200))  // ymin
	  				  {
	  					  if (y>=300)
	  					  {
	  						  char yData[] = "MOVEY";
	  						  y = y - 50;
	  						  SendMotorCommand(y, yInt, yData);
	  					  }
	  				  }
/****************Motor Controls************************/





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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 10;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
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

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 2;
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

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_9;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_247CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_12;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 90-1;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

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
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 160-1;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 10000-1;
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
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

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
  huart1.Init.BaudRate = 115200;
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
  huart2.Init.BaudRate = 115200;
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
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
  /* DMA1_Channel2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel2_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, LED2_Pin|LED1_Pin, GPIO_PIN_RESET);


  /*Configure GPIO pin : SENSOR_Pin */
  GPIO_InitStruct.Pin = SENSOR_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(SENSOR_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;

  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : LED2_Pin LED1_Pin */
  GPIO_InitStruct.Pin = LED2_Pin|LED1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : ToggleButton_Pin */
  GPIO_InitStruct.Pin = ToggleButton_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(ToggleButton_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI0_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI0_IRQn);

  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */


/***************************************Motor Input converter************************************/
//void MoveXSend(int xPot)//Convert and send data to lora for motor-X control
//{
//	char message[]="";
//	int angle = xPot*179/1551;
//	//if joystick is moved under half way move slow
//	//if joystick is moved over half way move fast
//	if(angle>90)
//	{
//		strcpy(message, "X,Left");//format message to send  "motor selection , Direction and speed"
//		if(angle>235)
//		{
//			strcpy(message,"X,Left_Fast");//format message to send  "motor selection , Direction and speed"
//		}
//	}
//	if(angle<90)
//		{
//		strcpy(message, "X,Right");//format message to send  "motor selection , Direction and speed"
//			if(angle<45)
//			{
//				strcpy(message, "X,Right_Fast");//format message to send  "motor selection , Direction and speed"
//			}
//		}
//	MessageElement sample_from_alpha;
//	sample_from_alpha.theType = RCV_MSG;//tell beta to look for a message
//	strncpy(sample_from_alpha.theBuffer, message, MAX_MESSAGE_LENGTH - 1);
//	HAL_UART_Receive_IT(betaUART, &betabyteReceived, 1); //start receiving messages before a command
//	LoRa_SendMessage(alpha, betaAddress, message);
//	return;
//}
//void MoveYSend(int yPot)//Convert and send data to lora for motor-Y control
//{
//	char message []="";
//	int angle = yPot*179/1551;
//	//if joystick is moved under half way move slow
//	//if joystick is moved over half way move fast
//	if(angle>90)
//	{
//		strcpy(message,"Y,Left");//format message to send  "motor selection , Direction and speed"
//		if(angle>235)
//		{
//			strcpy(message, "Y,Left_Fast");//format message to send  "motor selection , Direction and speed"
//		}
//	}
//	if(angle<90)
//		{
//		strcpy(message, "Y,Right");//format message to send  "motor selection , Direction and speed"
//			if(angle<45)
//			{
//				strcpy(message, "Y,Right_Fast");//format message to send  "motor selection , Direction and speed"
//			}
//		}
//	MessageElement sample_from_alpha;
//	sample_from_alpha.theType = RCV_MSG; //tell beta to look for a message
//	strncpy(sample_from_alpha.theBuffer, message, MAX_MESSAGE_LENGTH - 1);
//	HAL_UART_Receive_IT(betaUART, &betabyteReceived, 1); //start receiving messages before a command
//	LoRa_SendMessage(alpha, betaAddress, message);
//	return;
//}
//void MoveXReceive(int Xgo)//Recieve data from Lora and send to Motor-X
//{
//	for (;;)
//	{
//		 osSemaphoreAcquire(MotorXSemHandle, osWaitForever);
//	}
//}
//void MoveYReceive(int Ygo)//Recieve data from Lora and send to Motor-Y
//{
//	for (;;)
//	{
//		 osSemaphoreAcquire(MotorYSemHandle, osWaitForever);
//	}
//}
/***************************************Motor Input converter************************************/


/***************************************Motor control signal sender*******************************/
void SendMotorCommand(uint16_t axisVariable, char Int, char messageData[])
{
	itoa(axisVariable, Int, 10);
	strncat(messageData, Int, strlen(Int));
	osDelay(500);
	MessageElement sample_from_alpha;
	sample_from_alpha.theType = OK_MSG;
	strncpy(sample_from_alpha.theBuffer, messageData, MAX_MESSAGE_LENGTH - 1);
	HAL_UART_Receive_IT(betaUART, &betabyteReceived, 1); //start receiving messages before a command
	LoRa_SendMessage(alpha, betaAddress, messageData);
}
/***************************************Motor control signal sender*******************************/




void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
	if (GPIO_Pin == ToggleButton_Pin){
		printf("Toggle button pushed");
		char from_alpha_message[] = "TOGGLE LED";
		MessageElement sample_from_alpha;
		sample_from_alpha.theType = OK_MSG;
		strncpy(sample_from_alpha.theBuffer, "TOGGLE LED", MAX_MESSAGE_LENGTH - 1);
		HAL_UART_Receive_IT(betaUART, &betabyteReceived, 1); //start receiving messages before a command
		LoRa_SendMessage(alpha, betaAddress, from_alpha_message);
	}



/*****************************laser sensor interupt for hit detection*******************************/
	if (GPIO_Pin == SENSOR_Pin) {  // Check if the sensor detects the laser
	    	// HAL_GPIO_WritePin(blue_LED_GPIO_Port, blue_LED_Pin, 1);// Sensor detected the laser, turn on the LED
			hit = 1;
//			printf("Sensor Pin activited");
			//red();
			//Set_Brightness(45);
			// WS2812_Send();
	        __HAL_GPIO_EXTI_CLEAR_IT(SENSOR_Pin);	//maybe

	        // Disable the interrupt
	        HAL_NVIC_DisableIRQ(EXTI0_IRQn);
	        osSemaphoreRelease(got_hitHandle);


	   }
//	else {
//	      // Sensor did not detect the laser, turn off the blue LED and Laser
//		   hit = 0;
//
//	    }

/*****************************laser sensor interupt for hit detection*******************************/



}
/**
  * @brief  Retargets the C library printf function to the USART.
  * @param  None
  * @retval None
  */
PUTCHAR_PROTOTYPE
{
  /* Place your implementation of fputc here */
  /* e.g. write a character to the USART1 and Loop until the end of transmission */
  HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, 0xFFFF);

  return ch;
}
/*          Interrupt service routine for UART RX
 *
 */

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
	{
#define TERMINATION_CHAR '\n'
    if (huart == alphaUART)
    	{
        // Store the received byte in the buffer
    	if  (alphabyteReceived == TERMINATION_CHAR)
			{ // Don't store it, just put it all on the queue
            alpha_element = processReceivedData(alphaRX_Buffer);
			alphaRX_Index = 0;
			}
    	else
			{
			//HAL_UART_Transmit(&huart2, &alphabyteReceived, 1, HAL_MAX_DELAY);
			alphaRX_Buffer[alphaRX_Index++] = alphabyteReceived;	// this will add alpha bytes received onto the buffer, increasing the index number every time
			HAL_UART_Receive_IT(alphaUART, &alphabyteReceived, 1);
			alphaRX_Buffer[alphaRX_Index] = 0;
			}
        }
    if (huart == betaUART)
    	{
    	if  (betabyteReceived == TERMINATION_CHAR)
			{
            beta_element = processReceivedData(betaRX_Buffer);
			betaRX_Index = 0;
			betaDataReadyFlag = 1;
			}
    	else
			{
    		//HAL_UART_Transmit(&huart2, &betabyteReceived, 1, HAL_MAX_DELAY); /* do not use this. it messes up the transmission*/


			betaRX_Buffer[betaRX_Index++] = betabyteReceived;
			HAL_UART_Receive_IT(betaUART, &betabyteReceived, 1);
			betaRX_Buffer[betaRX_Index] = 0;
			//betaRX_Index = 0;
			}
        }

	}







/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN 5 */
  /* Infinite loop */
	printf("\033\143"); //Clear the terminal

	char from_alpha_message[] = "TOGGLE LED";
	char from_beta_message[] = " Greetings from beta";

	MessageElement sample_from_alpha,sample_from_beta;

	sample_from_alpha.theType = OK_MSG;
	sample_from_beta.theType = OK_MSG;
	strncpy(sample_from_alpha.theBuffer, "TOGGLE LED", MAX_MESSAGE_LENGTH - 1);
	strncpy(sample_from_beta.theBuffer, "Greetings from beta", MAX_MESSAGE_LENGTH - 1);

    printf("Welcome to the REYAX Demo\n\r");

	sample_from_alpha.theType = ADDRESS_MSG;
	sample_from_beta.theType = ADDRESS_MSG;


// HAL_UART_Receive_IT(&huart1, &alphabyteReceived, 1); //start receiving messages before a command
// LoRa_SendCommand(alphaUART,"AT");



/************************************antenna setup and send*****************************************/
// setup the network and the address for both:
// Alpha
	LoRa_SetNetworkID(alpha, NETWORK_ID);
	LoRa_SetAddress(alpha, ALPHA_ADDRESS);
	LoRa_SetNetworkID(beta, NETWORK_ID);
	LoRa_SetAddress(beta, BETA_ADDRESS);

	HAL_UART_Receive_IT(betaUART, &betabyteReceived, 1); //start receiving messages before a command
	LoRa_SendMessage(alpha, betaAddress, from_alpha_message);
	HAL_UART_Receive_IT(alphaUART, &alphabyteReceived, 1); //start receiving messages before a command
	osDelay(1500);	// added a delay in between the two send commands
	LoRa_SendMessage(beta, alphaAddress, from_beta_message);
//	while(1);	// commented out
/************************************antenna setup and send*****************************************/



// HAL_UART_Receive_IT(&huart3, &betabyteReceived, 1); //start receiving messages before a command
// LoRa_SendCommand(betaUART,"AT");

  for(;;)
  {
	  osDelay(1);
  }

  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_GetAlphaRXTask */
/**
* @brief Function implementing the AlphaRXTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_GetAlphaRXTask */
void GetAlphaRXTask(void *argument)
{
  /* USER CODE BEGIN GetAlphaRXTask */


  /* Infinite loop */
  for(;;)
	  {

	if (osSemaphoreAcquire(got_alpha_messageHandle, osWaitForever) != osOK) { printf("Couldnt get semaphore: %s\n", pcTaskGetName(NULL));}
			  // Process a message from the STM
			/*
			  printf("\n\rMessage from alpha \n   Received Message Type: %d, Content: %s\n",
			 alpha_element.theType, alpha_element.theBuffer);
			 */

		 osSemaphoreRelease(got_alpha_messageHandle);
		while (osSemaphoreGetCount(got_alpha_messageHandle) == 0) {osDelay(10);}
//		osDelay(1);
	  }
  /* USER CODE END GetAlphaRXTask */
}

/* USER CODE BEGIN Header_GetBetaRXTask */
/**
* @brief Function implementing the BetaRXTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_GetBetaRXTask */
void GetBetaRXTask(void *argument)
{
  /* USER CODE BEGIN GetBetaRXTask */
  /* Infinite loop */
  for(;;)
	  {
	  // Wait for a message to be available
	osSemaphoreAcquire(got_beta_messageHandle,osWaitForever);  // Wait till theres a message
	  // Process a message from the STM
	/* printf("Message from beta \n   Received Message Type: %d, Content: %s\n",
		 beta_element.theType, beta_element.theBuffer);
		 */
	osSemaphoreRelease(got_beta_messageHandle);
		     // Semaphore is taken
	while (osSemaphoreGetCount(got_beta_messageHandle) == 0) {osDelay(10);}
	osDelay(1);
	  }
  /* USER CODE END GetBetaRXTask */
}

/* USER CODE BEGIN Header_ToggleLED */
/**
* @brief Function implementing the toggleLED thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_ToggleLED */
void ToggleLED(void *argument)
{
  /* USER CODE BEGIN ToggleLED */


    for (;;)
    {
         	osSemaphoreAcquire(toggleLEDSemHandle, osWaitForever);
			HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin); // Toggle LED
    }
  /* USER CODE END ToggleLED */
}

/* USER CODE BEGIN Header_toggleLED2 */
/**
* @brief Function implementing the toggleLED2task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_toggleLED2 */
void toggleLED2(void *argument)
{
  /* USER CODE BEGIN toggleLED2 */
  /* Infinite loop */
  for(;;)
  {
	  osSemaphoreAcquire(toggleLED2semHandle, osWaitForever);
	  HAL_GPIO_TogglePin(LED2_GPIO_Port, LED2_Pin); // Toggle LED
  }
  /* USER CODE END toggleLED2 */
}


/* USER CODE BEGIN Header_Enable_Hit_Task */
/**
* @brief Function implementing the EnableHitTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Enable_Hit_Task */
void Enable_Hit_Task(void *argument)
{
  /* USER CODE BEGIN Enable_Hit_Task */
  /* Infinite loop */
  for(;;)
  {
	osSemaphoreAcquire(got_hitHandle, osWaitForever);
	HAL_NVIC_EnableIRQ(EXTI0_IRQn);
    while (SENSOR_Pin == 0)
    {
    	// wait for the pin voltage to go high
    }
  }
  /* USER CODE END Enable_Hit_Task */
}

/* USER CODE BEGIN Header_Show_Hit_Task */
/**
* @brief Function implementing the ShowHitTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Show_Hit_Task */
void Show_Hit_Task(void *argument)
{
  /* USER CODE BEGIN Show_Hit_Task */
  /* Infinite loop */
  for(;;)
  {
	  osSemaphoreAcquire(got_hitHandle, osWaitForever);
	  ir_counter++; // Increment the counter
	  hit = 0; // Reset the hit flag

	  if (ir_counter >= 3) {
		  // If IR light detected 3 times, show red_and_white effect
		  purple();
		  Set_Brightness(45); // Adjust brightness
		  WS2812_Send();
		  osDelay(5000); // Pause for effect
		  ir_counter = 0; // Reset counter

	  } else {
		  // If fewer than 3 detections, just turn red
		  rainbow_effect_right();
		  Set_Brightness(45); // Adjust brightness
		  WS2812_Send();
		  osDelay(5000);
	  }

	  // Turn off LEDs after effect
	  off();
	  Set_Brightness(45); // Adjust brightness
	  WS2812_Send(); // Send updated LED data to the strip
	  osSemaphoreRelease(got_hitHandle);
	  osDelay(100);
  }

  /* USER CODE END Show_Hit_Task */
}

/* USER CODE BEGIN Header_StartGetJoystick */
/**
* @brief Function implementing the getJoyStick thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartGetJoystick */
void StartGetJoystick(void *argument)
{
  /* USER CODE BEGIN StartGetJoystick */
  /* Infinite loop */
  for(;;)
  {
	  osSemaphoreAcquire(JoyStickHandle, osWaitForever);
	  HAL_ADC_Start_DMA(&hadc1,(uint32_t*) value_adc, adcChannelCount);

	  if (value_adc[0]>=3700)  // towards xplus
	  {
		  if (x<=1200)
  		  {
  			  x = x + 50;
          char xData[] = "MOVEX";
			    SendMotorCommand(x, xInt, xData);
  		  }
  		  osDelay(25);
  	  }
  	  if (value_adc[0]<=300)  // towards xplus
  	  {
  		  if (x>=300)
  		  {
  			  x = x - 50;
          char xData[] = "MOVEX";
			    SendMotorCommand(x, xInt, xData);
  		  }
  		  osDelay(25);
  	  }
  	  if ((value_adc[1]>=3900))   // towards yplus
  	  {
  		  if (y<=1200)
  		  {
  			  y = y + 50;
          char yData[] = "MOVEY";
			    SendMotorCommand(y, yInt, yData);
  		  }
  		  osDelay(25);
	  	  }

  	  if ((value_adc[1]<=200))  // ymin
  	  {
  		  if (y>=300)
  		  {
  			  y = y - 50;
          char yData[] = "MOVEY";
			    SendMotorCommand(y, yInt, yData);
  		  }
  		  osDelay(25);
  	  }
  	  osSemaphoreRelease(JoyStickHandle);

    osDelay(50);
  }
  /* USER CODE END StartGetJoystick */
}

/* USER CODE BEGIN Header_StartSetServo */
/**
* @brief Function implementing the setServo thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartSetServo */
void StartSetServo(void *argument)
{
  /* USER CODE BEGIN StartSetServo */
  /* Infinite loop */
  for(;;)
  {

	 char movement[10];
	osSemaphoreAcquire(ServoMotorHandle, osWaitForever);
	if(MotorMessage[0]=="X")
	{
		memcpy(MotorMessage,&movement[0],sizeof(movement[0]));
		memcpy(movement,&MotorMessage,sizeof(movement[0]));
		__HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_2, movement); // write to motor x
		osSemaphoreRelease(ServoMotorHandle);
		osDelay(50);
	}else if(MotorMessage[0]=="Y")
	{
		memcpy(MotorMessage,&movement[0],sizeof(movement[0]));
		memcpy(movement,&MotorMessage,sizeof(movement[0]));
		__HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_1, movement); // write to motor x
		osSemaphoreRelease(ServoMotorHandle);
		osDelay(50);
	}
  }
  /* USER CODE END StartSetServo */

  /* USER CODE END StartSetServo */

}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM8 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM8) {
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
