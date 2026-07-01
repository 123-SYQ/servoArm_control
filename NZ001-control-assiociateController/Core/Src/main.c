/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  */
/* USER CODE END Header */
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "i2c.h"
#include "usart.h"
#include "gpio.h"

/* USER CODE BEGIN Includes */
#include "motor_bus_ctrl.h"
#include "mcu_proto.h"
#include "mcu_link.h"
#include "proto_motor_slave.h"

/* USER CODE END Includes */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static void slave_proto_on_rx(const Nz001Frame *frame, void *user)
{
  (void)user;

  if (frame->type == NZ001_MSG_HELLO) {
    ProtoMotor_SlaveOnHello(frame->src);
    (void)McuProto_SendHello(frame->src);
    return;
  }

  if (frame->type == NZ001_MSG_CLEAR_FAULT) {
    ProtoMotor_SlaveClearFault();
    return;
  }

  if (ProtoMotor_SlaveHandleFrame(frame) != 0u) {
    return;
  }

  if (frame->type == NZ001_MSG_HEARTBEAT) {
    return;
  }

  if (frame->type == NZ001_MSG_ACK || frame->type == NZ001_MSG_ERROR) {
    return;
  }

  (void)McuProto_SendError(frame->src,
                            frame->type,
                            frame->seq,
                            NZ001_ERR_UNSUPPORTED,
                            0u);
}

/* USER CODE END 0 */

int main(void)
{
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_I2C1_Init();
  MX_ADC1_Init();

  /* USER CODE BEGIN 2 */
  McuProto_Init(NZ001_NODE_MOTOR,
                &huart2,
                (uint32_t)(NZ001_CAP_MOTOR | NZ001_CAP_ESTOP));
  McuProto_SetRxHandler(slave_proto_on_rx, NULL);
  ProtoMotor_SlaveInit();
  MotorBusCtrl_Init();
  MotorBusCtrl_SetGlobalMode(0u);
  /* USER CODE END 2 */

  while (1) {
    McuProto_Service();
    uint32_t now = HAL_GetTick();
    ProtoMotor_SlaveService(now);
    MotorBusCtrl_Process(now);
  }
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2) {
    McuLink_RxCpltCallback(huart);
  }
}
/* USER CODE END 4 */

void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

#ifdef  USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  (void)file;
  (void)line;
}
#endif
