/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : BẢN CODE FIX LỖI "ĐIẾC" PWM TRÊN PROTEUS VÀ MẠCH THẬT
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include <stdbool.h>
#include <stdlib.h>
#include "string.h"
#include "stdio.h"

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
// ================= ĐỊNH NGHĨA CHÂN =================
// Motor L298N
#define IN1_PORT  GPIOB
#define IN1_PIN   GPIO_PIN_5

#define IN2_PORT  GPIOB
#define IN2_PIN   GPIO_PIN_4

#define IN3_PORT  GPIOB
#define IN3_PIN   GPIO_PIN_10

#define IN4_PORT  GPIOA
#define IN4_PIN   GPIO_PIN_8

#define PWM_TIM         htim4
// Map kênh xung PWM: ENA (PB8) - Bánh Phải | ENB (PB9) - Bánh Trái
#define PWM_CH_RIGHT    TIM_CHANNEL_3
#define PWM_CH_LEFT     TIM_CHANNEL_4

// Mắt cảm biến
#define S1_PORT GPIOA
#define S1_PIN  GPIO_PIN_0  // L2
#define S2_PORT GPIOA
#define S2_PIN  GPIO_PIN_1  // L1
#define S3_PORT GPIOA
#define S3_PIN  GPIO_PIN_4  // C
#define S4_PORT GPIOB
#define S4_PIN  GPIO_PIN_0  // R1
#define S5_PORT GPIOC
#define S5_PIN  GPIO_PIN_1  // R2

// Cấu hình tốc độ xe
#define SPEED_MAX   990
#define SPEED_MID   450
#define SPEED_BRAKE 150

#define LIMIT_TOP   999
#define LIMIT_BOT  -850

// Hệ số PID
#define KI 0.0001f
#define KP 65.0f
#define KD 32.0f

#define FRAME_HEADER 0xAA
#define FRAME_FOOTER 0xBB
/* USER CODE END PTD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
struct CarControl {
    float P, I, D;
    float PID_value;
    int errorNow;
    int errorPrev;
    bool lastDirection;
} car = {0};

volatile bool user_stop_flag = false;
uint8_t rx_data;
uint8_t raw_state = 0;
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim4;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart6;

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM4_Init(void);
static void MX_USART6_UART_Init(void);
void HC06_Send_Action(uint8_t action);


/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void init_pwm() {
	HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);
}

int constrain(int x, int min, int max) {
    if (x < min) return min;
    if (x > max) return max;
    return x;
}

void go_custom(int speedL, int speedR) {
    // BÁNH PHẢI (RIGHT)
    if (speedR >= 0) {
        HAL_GPIO_WritePin(IN1_PORT, IN1_PIN, 1);
        HAL_GPIO_WritePin(IN2_PORT, IN2_PIN, 0);
        __HAL_TIM_SET_COMPARE(&PWM_TIM, PWM_CH_RIGHT, speedR);
    } else {
        HAL_GPIO_WritePin(IN1_PORT, IN1_PIN, 0);
        HAL_GPIO_WritePin(IN2_PORT, IN2_PIN, 1);
        __HAL_TIM_SET_COMPARE(&PWM_TIM, PWM_CH_RIGHT, -speedR);
    }

    // BÁNH TRÁI (LEFT)
    if (speedL >= 0) {
        HAL_GPIO_WritePin(IN3_PORT, IN3_PIN, 1);
        HAL_GPIO_WritePin(IN4_PORT, IN4_PIN, 0);
        __HAL_TIM_SET_COMPARE(&PWM_TIM, PWM_CH_LEFT, speedL);
    } else {
        HAL_GPIO_WritePin(IN3_PORT, IN3_PIN, 0);
        HAL_GPIO_WritePin(IN4_PORT, IN4_PIN, 1);
        __HAL_TIM_SET_COMPARE(&PWM_TIM, PWM_CH_LEFT, -speedL);
    }
}

void HC06_Send_Action(uint8_t action)
{
    char *msg;

    if(action == 0)
        msg = "STRAIGHT\r\n";
    else if(action == 1)
        msg = "LEFT\r\n";
    else if(action == 2)
        msg = "RIGHT\r\n";
    else
        msg = "UNKNOWN\r\n";

    HAL_UART_Transmit(&huart6,
                     (uint8_t*)msg,
                     strlen(msg),
                     50);
}

void motor_control(void) {
    if (user_stop_flag == true) {
        go_custom(0, 0);
        return;
    }

    // ===== ĐỌC SENSOR (Mức 0 là vạch đen) =====
    raw_state = 0;
    raw_state |= (!HAL_GPIO_ReadPin(S1_PORT, S1_PIN)) << 4;
    raw_state |= (!HAL_GPIO_ReadPin(S2_PORT, S2_PIN)) << 3;
    raw_state |= (!HAL_GPIO_ReadPin(S3_PORT, S3_PIN)) << 2;
    raw_state |= (!HAL_GPIO_ReadPin(S4_PORT, S4_PIN)) << 1;
    raw_state |= (!HAL_GPIO_ReadPin(S5_PORT, S5_PIN)) << 0;

    // Search Mode (Mất vạch)
    if (raw_state == 0) {
        int boost = 900;
        int back  = -850;
        car.I = 0;
        if (car.lastDirection == 1) go_custom(back, boost);
        else go_custom(boost, back);
        return;
    }

    switch (raw_state) {
        case 16: car.errorNow = -8; car.lastDirection = 1; break;
        case 24: car.errorNow = -5; car.lastDirection = 1; break;
        case 8:  car.errorNow = -3; car.lastDirection = 1; break;
        case 12: car.errorNow = -1; car.lastDirection = 1; break;

        case 4:
        case 14: car.errorNow = 0; car.I = 0; break;

        case 6:  car.errorNow = 1;  car.lastDirection = 0; break;
        case 2:  car.errorNow = 3;  car.lastDirection = 0; break;
        case 3:  car.errorNow = 5;  car.lastDirection = 0; break;
        case 1:  car.errorNow = 8;  car.lastDirection = 0; break;

        case 7:
        case 15:
            car.errorNow = 8; car.lastDirection = 0; break;

        case 28:
        case 30:
            car.errorNow = -8; car.lastDirection = 1; break;

        // Các case vạch cắt ngang hoặc nhiều mắt cùng nhận
        case 31:
        case 17:
        case 21:
            car.errorNow = 0; // Chạy thẳng qua vạch cắt ngang
            break;

        default:
            car.errorNow = car.errorPrev;
            break;
    }

    car.P = car.errorNow;
    if (abs(car.errorNow) < 3) car.I += car.P;
    else car.I = 0;

    car.I = constrain(car.I, -200, 200);
    car.D = car.P - car.errorPrev;
    car.errorPrev = car.errorNow;
    car.PID_value = KP*car.P + KI*car.I + KD*car.D;

    int base = SPEED_MAX - abs(car.errorNow) * 35;
    base = constrain(base, 550, SPEED_MAX);

    // Xử lý tốc độ
    int sL = base - (int)car.PID_value;
    int sR = base + (int)car.PID_value;

    go_custom(constrain(sL, LIMIT_BOT, LIMIT_TOP),
              constrain(sR, LIMIT_BOT, LIMIT_TOP));
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART6)
    {
        if (rx_data == 'x' || rx_data == 'X')
        {
            user_stop_flag=true;

            go_custom(0,0);

            char msg[]="STOP\r\n";

            HAL_UART_Transmit(&huart6,(uint8_t*)msg,strlen(msg),50);
        }

        else if (rx_data == 's' || rx_data == 'S')
        {
            user_stop_flag=false;
            char msg[]="START\r\n";
            HAL_UART_Transmit(&huart6,(uint8_t*)msg,strlen(msg),50);
        }

        HAL_UART_Receive_IT(&huart6, &rx_data,1);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART6) {
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        HAL_UART_Receive_IT(&huart6, &rx_data, 1);
    }
}
/* USER CODE END 4 */
/* USER CODE END 0 */

int main(void)
{
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_USART2_UART_Init();
  MX_TIM4_Init();
  MX_USART6_UART_Init();

  HAL_NVIC_SetPriority(USART6_IRQn, 3, 0);
  init_pwm();
  HAL_UART_Receive_IT(&huart6, &rx_data, 1);

  uint32_t last_time = 0;
  int current_action = 0;
  int last_action = -1;

  while (1)
  {
      if (HAL_GetTick() - last_time >= 1)
      {
          last_time = HAL_GetTick();
          motor_control();
      }

      if (raw_state == 28 || raw_state == 30) current_action = 1;
      else if (raw_state == 7 || raw_state == 15) current_action = 2;
      else current_action = 0;

      if (current_action != last_action)
      {
          HC06_Send_Action((uint8_t)current_action);

          last_action = current_action;
      }
      HAL_Delay(30);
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
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) Error_Handler();
}

static void MX_TIM4_Init(void)
{
  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 15;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 999;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK) Error_Handler();

  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK) Error_Handler();

  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK) Error_Handler();

  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_3) != HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_4) != HAL_OK) Error_Handler();

  HAL_TIM_MspPostInit(&htim4);
}

static void MX_USART2_UART_Init(void)
{
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK) Error_Handler();
}

static void MX_USART6_UART_Init(void)
{
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 9600;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK) Error_Handler();
}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  GPIO_InitStruct.Pin = GPIO_PIN_8 | GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF2_TIM4; // Kích hoạt chức năng Timer 4
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  // Set trạng thái ban đầu an toàn
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_10, GPIO_PIN_RESET);

  // Input Cảm biến
  GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_0;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_1;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  // Output IN1, IN2, IN3, IN4
  GPIO_InitStruct.Pin = GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_10;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

void Error_Handler(void)
{
  __disable_irq();
  while (1) {}
}
