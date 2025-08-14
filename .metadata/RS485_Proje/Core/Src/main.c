/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program for STM32F4 RS485 Modbus RTU
  *                   Fixed version with proper error handling and configuration
  ******************************************************************************
  */
/* USER CODE END Header */

#include "main.h"
#include "RS485.h"

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart2;

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void InitializeModbusRegisters(void);
static void HandleSystemError(const char* error_msg);

/* USER CODE BEGIN 0 */
#define DEVICE_ADDRESS 1
#define LED_PIN GPIO_PIN_5
#define LED_PORT GPIOA

typedef enum {
    APP_STATUS_INIT = 0,
    APP_STATUS_RUNNING,
    APP_STATUS_ERROR
} AppStatus_t;

static volatile AppStatus_t app_status = APP_STATUS_INIT;
static volatile uint32_t error_count = 0;
static volatile uint32_t message_count = 0;
/* USER CODE END 0 */

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_USART2_UART_Init();

    InitializeModbusRegisters();

    if (RS485_SetDeviceAddress(DEVICE_ADDRESS) != RS485_OK) {
        HandleSystemError("Invalid device address");
    }

    if (RS485_Init() != RS485_OK) {
        HandleSystemError("RS485 initialization failed");
    }

    if (RS485_SelfTest() != RS485_OK) {
        HandleSystemError("RS485 self test failed");
    }

    // Start in POLLING (works with this file as-is).
    // If you later enable USART2 IRQ in CubeMX (NVIC) you can switch to INTERRUPT.
    if (RS485_SetMode(RS485_MODE_POLLING) != RS485_OK) {
        HandleSystemError("Failed to set communication mode");
    }

    app_status = APP_STATUS_RUNNING;
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);

    while (1)
    {
        Modbus_Poll();

        // System info registers
        ModbusRegisters[0] = (uint16_t)app_status;
        ModbusRegisters[1] = (uint16_t)(message_count & 0xFFFF);
        ModbusRegisters[2] = (uint16_t)((message_count >> 16) & 0xFFFF);
        ModbusRegisters[3] = (uint16_t)(error_count & 0xFFFF);
        ModbusRegisters[4] = (uint16_t)((error_count >> 16) & 0xFFFF);
        ModbusRegisters[5] = HAL_GetTick() / 1000;
        ModbusRegisters[6] = RS485_GetDeviceAddress();

        // Heartbeat
        static uint32_t last_blink = 0;
        if (HAL_GetTick() - last_blink > 1000) {
            HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
            last_blink = HAL_GetTick();
        }

        HAL_Delay(1);

        // Periodic UART error cleanup (optional but robust)
        static uint32_t last_error_check = 0;
        if (HAL_GetTick() - last_error_check > 5000) {
            if (HAL_UART_GetState(&RS485_UART) == HAL_UART_STATE_ERROR) {
                RS485_ClearErrors();
                error_count++;
            }
            last_error_check = HAL_GetTick();
        }
    }
}

/* ---------------- System Configuration ---------------- */

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
    RCC_OscInitStruct.PLL.PLLM = 8;
    RCC_OscInitStruct.PLL.PLLN = 84;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ = 4;

    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) {
        Error_Handler();
    }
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

    if (HAL_UART_Init(&huart2) != HAL_OK) {
        Error_Handler();
    }

    // If you later switch to RS485_MODE_INTERRUPT, make sure USART2 IRQ is enabled in NVIC.
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();

    HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);

    GPIO_InitStruct.Pin = LED_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LED_PORT, &GPIO_InitStruct);
}

/* ---------------- Application Functions ---------------- */

static void InitializeModbusRegisters(void)
{
    for (uint16_t i = 0; i < MODBUS_MAX_REGISTERS; i++) {
        ModbusRegisters[i] = 0;
    }

    ModbusRegisters[0] = 0;                  // status
    ModbusRegisters[1] = 0;
    ModbusRegisters[2] = 0;
    ModbusRegisters[3] = 0;
    ModbusRegisters[4] = 0;
    ModbusRegisters[5] = 0;                  // uptime
    ModbusRegisters[6] = DEVICE_ADDRESS;     // device address
    ModbusRegisters[7] = 0x0100;             // fw
    ModbusRegisters[8] = 0x0485;             // protocol tag
    ModbusRegisters[9] = MODBUS_MAX_REGISTERS;

    ModbusRegisters[10] = 1234;
    ModbusRegisters[11] = 5678;
    ModbusRegisters[12] = 9999;
}

static void HandleSystemError(const char* error_msg)
{
    (void)error_msg; // could log via SWO/UART/etc.
    while (1) {
        HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
        HAL_Delay(100);
    }
}

/* ---------------- Error Handler ---------------- */

void Error_Handler(void)
{
    __disable_irq();
    while (1) {
        HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);
        for (volatile uint32_t i = 0; i < 100000; i++);
        HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);
        for (volatile uint32_t i = 0; i < 100000; i++);
    }
}

/* ---------------- HAL Callbacks ---------------- */

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart2) {
        RS485_ClearErrors();
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file; (void)line;
    Error_Handler();
}
#endif
