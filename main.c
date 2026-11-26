/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Horse Feeder G2 Node (10kg HX711 + Servo + E-Stop + JSON UART)
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
/* USER CODE END Includes */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define HX711_DT_PORT   GPIOB
#define HX711_DT_PIN    GPIO_PIN_12
#define HX711_SCK_PORT  GPIOB
#define HX711_SCK_PIN   GPIO_PIN_13

#define TARGET_WEIGHT_G 200.0f  // Target portion in grams
/* USER CODE END PD */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
volatile uint8_t emergency_stop = 0;
volatile uint8_t estop_just_triggered = 0;
uint8_t gate_is_open = 0;
int32_t tare_offset = 0;
float calibration_factor = 210.0f; // 10kg load cell calibration factor
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int __io_putchar(int ch)
{
  HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
  return ch;
}

void DWT_Init(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void delay_us(uint32_t us)
{
  uint32_t start = DWT->CYCCNT;
  uint32_t ticks = us * (HAL_RCC_GetHCLKFreq() / 1000000U);
  while ((DWT->CYCCNT - start) < ticks);
}

void HX711_Init(void)
{
  __HAL_RCC_GPIOB_CLK_ENABLE();
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  GPIO_InitStruct.Pin = HX711_DT_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(HX711_DT_PORT, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = HX711_SCK_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(HX711_SCK_PORT, &GPIO_InitStruct);

  HAL_GPIO_WritePin(HX711_SCK_PORT, HX711_SCK_PIN, GPIO_PIN_RESET);
}

uint8_t HX711_ReadRaw(int32_t *raw_out)
{
  uint32_t timeout = 0;
  while (HAL_GPIO_ReadPin(HX711_DT_PORT, HX711_DT_PIN) == GPIO_PIN_SET)
  {
    delay_us(100);
    if (++timeout > 5000)
    {
      return 0;
    }
  }

  uint32_t count = 0;
  __disable_irq();
  for (uint8_t i = 0; i < 24; i++)
  {
    HAL_GPIO_WritePin(HX711_SCK_PORT, HX711_SCK_PIN, GPIO_PIN_SET);
    delay_us(2);
    count = count << 1;
    HAL_GPIO_WritePin(HX711_SCK_PORT, HX711_SCK_PIN, GPIO_PIN_RESET);
    delay_us(2);
    if (HAL_GPIO_ReadPin(HX711_DT_PORT, HX711_DT_PIN) == GPIO_PIN_SET)
    {
      count++;
    }
  }

  HAL_GPIO_WritePin(HX711_SCK_PORT, HX711_SCK_PIN, GPIO_PIN_SET);
  delay_us(2);
  HAL_GPIO_WritePin(HX711_SCK_PORT, HX711_SCK_PIN, GPIO_PIN_RESET);
  delay_us(2);
  __enable_irq();

  if (count & 0x800000)
  {
    count |= 0xFF000000;
  }

  *raw_out = (int32_t)count;
  return 1;
}

int32_t HX711_ReadAverage(uint8_t samples)
{
  int64_t sum = 0;
  int32_t val = 0;
  uint8_t valid = 0;

  for (uint8_t i = 0; i < samples; i++)
  {
    if (HX711_ReadRaw(&val))
    {
      sum += val;
      valid++;
    }
  }
  return (valid > 0) ? (int32_t)(sum / valid) : 0;
}

void Gate_Close(void)
{
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 1000);
  gate_is_open = 0;
}

void Gate_Open(void)
{
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 1500);
  gate_is_open = 1;
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == GPIO_PIN_0)
  {
    emergency_stop = 1;
    estop_just_triggered = 1;
    Gate_Close();
  }
}

void Send_Telemetry_JSON(float weight_g, const char *trigger)
{
  int32_t tenths = (int32_t)(weight_g * 10.0f);
  const char *sign = (tenths < 0) ? "-" : "";
  int32_t abs_tenths = (tenths < 0) ? -tenths : tenths;
  int32_t whole = abs_tenths / 10;
  int32_t frac = abs_tenths % 10;

  printf("{\"device_id\":\"feeder_01\",\"uptime_ms\":%lu,\"weight_g\":%s%ld.%ld,\"target_g\":%d,\"gate\":\"%s\",\"estop\":%d,\"trigger\":\"%s\"}\r\n",
         (unsigned long)HAL_GetTick(),
         sign, (long)whole, (long)frac,
         (int)TARGET_WEIGHT_G,
         gate_is_open ? "OPEN" : "CLOSED",
         (int)emergency_stop,
         trigger);
}

uint8_t Poll_UART_Command(uint8_t *portion_complete, const char **event_trigger)
{
  uint8_t got_cmd = 0;

  // Read DR directly whenever RXNE is set (reads the byte AND clears error flags)
  while (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_RXNE) != RESET)
  {
    uint8_t cmd = (uint8_t)(huart1.Instance->DR & 0xFFU);

    if (cmd == '\r' || cmd == '\n')
    {
      continue;
    }

    got_cmd = 1;
    if (cmd == 'F' || cmd == 'f')
    {
      if (!emergency_stop)
      {
        *portion_complete = 0;
        *event_trigger = "CMD_FEED";
      }
    }
    else if (cmd == 'S' || cmd == 's')
    {
      Gate_Close();
      *portion_complete = 1;
      *event_trigger = "CMD_STOP";
    }
    else if (cmd == 'T' || cmd == 't')
    {
      tare_offset = HX711_ReadAverage(10);
      *event_trigger = "CMD_TARE";
    }
    else if (cmd == 'R' || cmd == 'r')
    {
      emergency_stop = 0;
      Gate_Close();
      *portion_complete = 1;
      *event_trigger = "CMD_RESET_ESTOP";
    }
    else
    {
      *event_trigger = "CMD_UNKNOWN";
    }
  }

  // If an overrun occurred without RXNE, clear SR/DR safely
  if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_ORE) != RESET)
  {
    __IO uint32_t tmp = huart1.Instance->SR;
    tmp = huart1.Instance->DR;
    (void)tmp;
  }

  return got_cmd;
}
/* USER CODE END 0 */

int main(void)
{
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();

  /* USER CODE BEGIN 2 */
  // Enable internal pull-up on PA10 (USART1_RX)
  /* USER CODE BEGIN 2 */
    // Disconnect PA10 and remap USART1_RX to PB7 (B7)
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_10);
    __HAL_RCC_GPIOB_CLK_ENABLE();

    GPIO_InitTypeDef rx_pb7 = {0};
    rx_pb7.Pin = GPIO_PIN_7;
    rx_pb7.Mode = GPIO_MODE_AF_PP;
    rx_pb7.Pull = GPIO_PULLUP;
    rx_pb7.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    rx_pb7.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOB, &rx_pb7);

  setvbuf(stdout, NULL, _IONBF, 0);
  DWT_Init();
  HX711_Init();

  __HAL_TIM_SET_PRESCALER(&htim3, 83);
  HAL_TIM_GenerateEvent(&htim3, TIM_EVENTSOURCE_UPDATE);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  Gate_Close();

  HAL_Delay(500);
  tare_offset = HX711_ReadAverage(15);
  /* USER CODE END 2 */

  uint8_t portion_complete = 0;
  const char *pending_trigger = "PERIODIC";

  while (1)
  {
    const char *event_trigger = pending_trigger;
    pending_trigger = "PERIODIC";

    Poll_UART_Command(&portion_complete, &event_trigger);

    // 1. Handle Hardware E-Stop State
    if (emergency_stop)
    {
      Gate_Close();
      HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
      if (estop_just_triggered)
      {
        estop_just_triggered = 0;
        event_trigger = "ESTOP_PRESSED";
      }
      Send_Telemetry_JSON(0.0f, event_trigger);
      for (uint16_t ms = 0; ms < 250; ms++)
      {
        HAL_Delay(1);
        if (Poll_UART_Command(&portion_complete, &pending_trigger))
        {
          break;
        }
      }
      continue;
    }

    // 2. Read 10kg Load Cell
    int32_t raw = 0;
    if (!HX711_ReadRaw(&raw))
    {
      Gate_Close();
      Send_Telemetry_JSON(0.0f, "SENSOR_ERROR");
      HAL_Delay(500);
      continue;
    }

    float weight_g = (float)(raw - tare_offset) / calibration_factor;

    // 3. Control Feeder Gate Based on Weight
    if (!portion_complete)
    {
      if (weight_g >= TARGET_WEIGHT_G)
      {
        Gate_Close();
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
        portion_complete = 1;
        event_trigger = "TARGET_REACHED";
      }
      else
      {
        Gate_Open();
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
      }
    }
    else
    {
      Gate_Close();
      HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
    }

    // 4. Transmit Structured JSON Telemetry
    Send_Telemetry_JSON(weight_g, event_trigger);

    // 5. Wait 250 ms while checking PA10 every 1 ms
    for (uint16_t ms = 0; ms < 250; ms++)
    {
      HAL_Delay(1);
      if (Poll_UART_Command(&portion_complete, &pending_trigger))
      {
        break;
      }
    }
  }
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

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

void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}
