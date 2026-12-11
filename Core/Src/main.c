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
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define WIFI_SSID        "takdewifi_2.4Ghz"
#define WIFI_PASS        "12345678"
#define MQTT_CLIENT_ID   "stm32_petrol_main"
#define MQTT_BROKER_IP   "broker.hivemq.com"
#define MQTT_BROKER_PORT "1883"
#define MQTT_TOPIC       "petrol/tank/litres"
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Tanktask */
osThreadId_t TanktaskHandle;
const osThreadAttr_t Tanktask_attributes = {
  .name = "Tanktask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for MqttTask */
osThreadId_t MqttTaskHandle;
const osThreadAttr_t MqttTask_attributes = {
  .name = "MqttTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* USER CODE BEGIN PV */
/* ONLY ONE variable represents petrol in the tank (50,000 L initial) */
volatile int32_t tank_litres = 50000;
volatile char esp_last_resp[128] = {0};
volatile uint8_t esp_wifi_ok = 0U;
/* Live Expressions watch variables for verification */
volatile uint32_t rx_p1_pulses = 0U;
volatile uint32_t rx_p2_pulses = 0U;
volatile uint32_t rx_p3_pulses = 0U;
volatile uint32_t rx_p4_pulses = 0U;
volatile uint8_t  esp_mqtt_ready = 0U;

static osMessageQueueId_t pump_queueHandle = NULL;
static osMutexId_t tank_mutexHandle = NULL;

typedef struct {
  uint8_t pump_id;
} pump_pulse_msg_t;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART1_UART_Init(void);
void StartDefaultTask(void *argument);
void StartTankTask(void *argument);
void StartMqttTask(void *argument);

/* USER CODE BEGIN PFP */
static void MainBoard_InitIPC(void);
static uint8_t ESP_SendCmd(const char *cmd, uint32_t wait_ms);
static uint8_t ESP_InitMqtt(void);
static uint8_t ESP_PublishLitres(int32_t litres);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void MainBoard_InitIPC(void)
{
  if (tank_mutexHandle == NULL) {
    const osMutexAttr_t mutex_attr = { .name = "TankMutex" };
    tank_mutexHandle = osMutexNew(&mutex_attr);
  }

  if (pump_queueHandle == NULL) {
    const osMessageQueueAttr_t queue_attr = { .name = "PumpPulseQueue" };
    pump_queueHandle = osMessageQueueNew(64U, sizeof(pump_pulse_msg_t), &queue_attr);
  }
}

static uint8_t ESP_SendCmd(const char *cmd, uint32_t wait_ms)
{
	char rx_buf[128] = {0};
	  uint16_t idx = 0U;
	  uint32_t start = HAL_GetTick();
	  uint8_t ch = 0U;

	  HAL_UART_Transmit(&huart1, (uint8_t *)cmd, (uint16_t)strlen(cmd), 1000U);

	  while ((HAL_GetTick() - start) < wait_ms && idx < (sizeof(rx_buf) - 1U)) {
	    if (HAL_UART_Receive(&huart1, &ch, 1U, 20U) == HAL_OK) {
	      rx_buf[idx++] = (char)ch;
	      rx_buf[idx] = '\0';
	      if (strstr(rx_buf, "OK") != NULL || strstr(rx_buf, "ERROR") != NULL) {
	        break;
	      }
	    }
	  }

	  memset((void *)esp_last_resp, 0, sizeof(esp_last_resp));
	  memcpy((void *)esp_last_resp, rx_buf, idx);
	  esp_last_resp[idx] = '\0';

	  return (strstr(rx_buf, "OK") != NULL) ? 1U : 0U;
}

static uint8_t ESP_InitMqtt(void)
{
  char cmd[256];

  if (!ESP_SendCmd("AT\r\n", 500U)) return 0U;
  if (!ESP_SendCmd("AT+CWMODE=1\r\n", 1000U)) return 0U;

  snprintf(cmd, sizeof(cmd), "AT+CWJAP=\"%s\",\"%s\"\r\n", WIFI_SSID, WIFI_PASS);
  if (!ESP_SendCmd(cmd, 8000U)) return 0U;

  snprintf(cmd, sizeof(cmd), "AT+MQTTUSERCFG=0,1,\"%s\",\"\",\"\",0,0,\"\"\r\n", MQTT_CLIENT_ID);
  if (!ESP_SendCmd(cmd, 2000U)) return 0U;

  snprintf(cmd, sizeof(cmd), "AT+MQTTCONN=0,\"%s\",%s,0\r\n", MQTT_BROKER_IP, MQTT_BROKER_PORT);
  if (!ESP_SendCmd(cmd, 5000U)) return 0U;

  return 1U;
}

static uint8_t ESP_PublishLitres(int32_t litres)
{
  char payload[32];
  char cmd[256];

  snprintf(payload, sizeof(payload), "%ld", (long)litres);
  snprintf(cmd, sizeof(cmd), "AT+MQTTPUB=0,\"%s\",\"%s\",0,0\r\n", MQTT_TOPIC, payload);
  return ESP_SendCmd(cmd, 2000U);
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  pump_pulse_msg_t msg = {0};

  if (GPIO_Pin == P1_PULSE_IN_Pin) {
    msg.pump_id = 1U;
  } else if (GPIO_Pin == P2_PULSE_IN_Pin) {
    msg.pump_id = 2U;
  } else if (GPIO_Pin == P3_PULSE_IN_Pin) {
    msg.pump_id = 3U;
  } else if (GPIO_Pin == P4_PULSE_IN_Pin) {
    msg.pump_id = 4U;
  }

  if (msg.pump_id != 0U && pump_queueHandle != NULL) {
    osMessageQueuePut(pump_queueHandle, &msg, 0U, 0U);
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
  MX_USART2_UART_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  MainBoard_InitIPC();
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of Tanktask */
  TanktaskHandle = osThreadNew(StartTankTask, NULL, &Tanktask_attributes);

  /* creation of MqttTask */
  MqttTaskHandle = osThreadNew(StartMqttTask, NULL, &MqttTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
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
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : P1_PULSE_IN_Pin P2_PULSE_IN_Pin P3_PULSE_IN_Pin P4_PULSE_IN_Pin */
  GPIO_InitStruct.Pin = P1_PULSE_IN_Pin|P2_PULSE_IN_Pin|P3_PULSE_IN_Pin|P4_PULSE_IN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI0_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI0_IRQn);

  HAL_NVIC_SetPriority(EXTI1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI1_IRQn);

  HAL_NVIC_SetPriority(EXTI2_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI2_IRQn);

  HAL_NVIC_SetPriority(EXTI3_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI3_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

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
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartTankTask */
/**
* @brief Function implementing the Tanktask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTankTask */
void StartTankTask(void *argument)
{
  /* USER CODE BEGIN StartTankTask */
  /* Infinite loop */
	(void)argument;
	  pump_pulse_msg_t msg;

	  for (;;)
	  {
	    if (osMessageQueueGet(pump_queueHandle, &msg, NULL, osWaitForever) == osOK) {
	      if (msg.pump_id == 1U) rx_p1_pulses++;
	      else if (msg.pump_id == 2U) rx_p2_pulses++;
	      else if (msg.pump_id == 3U) rx_p3_pulses++;
	      else if (msg.pump_id == 4U) rx_p4_pulses++;

	      if (osMutexAcquire(tank_mutexHandle, osWaitForever) == osOK) {
	        if (tank_litres > 0) {
	          tank_litres--;
	        }
	        osMutexRelease(tank_mutexHandle);
	      }
	    }
	  }
  /* USER CODE END StartTankTask */
}

/* USER CODE BEGIN Header_StartMqttTask */
/**
* @brief Function implementing the MqttTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartMqttTask */
void StartMqttTask(void *argument)
{
  /* USER CODE BEGIN StartMqttTask */
	(void)argument;
	  int32_t current_litres = 0;

	  for (;;)
	  {
	    if (!esp_wifi_ok) {
	      if (ESP_SendCmd("AT\r\n", 500U) &&
	          ESP_SendCmd("AT+CWMODE=1\r\n", 1000U)) {
	        char cwjap_cmd[160];
	        snprintf(cwjap_cmd, sizeof(cwjap_cmd),
	                 "AT+CWJAP=\"%s\",\"%s\"\r\n", WIFI_SSID, WIFI_PASS);
	        esp_wifi_ok = ESP_SendCmd(cwjap_cmd, 10000U);
	      }

	      if (!esp_wifi_ok) {
	        osDelay(8000U);
	        continue;
	      }
	    }

	    if (!esp_mqtt_ready) {
	      char mqtt_cmd[256];
	      snprintf(mqtt_cmd, sizeof(mqtt_cmd),
	               "AT+MQTTUSERCFG=0,1,\"%s\",\"\",\"\",0,0,\"\"\r\n", MQTT_CLIENT_ID);
	      if (ESP_SendCmd(mqtt_cmd, 2000U)) {
	        snprintf(mqtt_cmd, sizeof(mqtt_cmd),
	                 "AT+MQTTCONN=0,\"%s\",%s,0\r\n", MQTT_BROKER_IP, MQTT_BROKER_PORT);
	        esp_mqtt_ready = ESP_SendCmd(mqtt_cmd, 5000U);
	      }

	      if (!esp_mqtt_ready) {
	        osDelay(3000U);
	        continue;
	      }
	    }

	    if (osMutexAcquire(tank_mutexHandle, osWaitForever) == osOK) {
	      current_litres = tank_litres;
	      osMutexRelease(tank_mutexHandle);
	    }

	    if (!ESP_PublishLitres(current_litres)) {
	      esp_mqtt_ready = 0U;
	    }

	    osDelay(1000U);
	  }
  /* USER CODE END StartMqttTask */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
  {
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
