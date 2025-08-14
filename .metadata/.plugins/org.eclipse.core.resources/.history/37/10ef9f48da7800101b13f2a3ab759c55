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

// Application status indicators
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
    /* Reset all peripherals, initialize the HAL library */
    HAL_Init();

    /* Configure the system clock */
    SystemClock_Config();

    /* Initialize all configured peripherals */
    MX_GPIO_Init();
    MX_USART2_UART_Init();

    /* ------------------- Application Initialization ------------------- */

    // Initialize Modbus registers with default values
    InitializeModbusRegisters();

    // Set device address
    if (RS485_SetDeviceAddress(DEVICE_ADDRESS) != RS485_OK) {
        HandleSystemError("Invalid device address");
    }

    // Initialize RS485 communication
    if (RS485_Init() != RS485_OK) {
        HandleSystemError("RS485 initialization failed");
    }

    // Perform self test
    if (RS485_SelfTest() != RS485_OK) {
        HandleSystemError("RS485 self test failed");
    }

    // Set communication mode (can be changed to RS485_MODE_INTERRUPT if needed)
    if (RS485_SetMode(RS485_MODE_POLLING) != RS485_OK) {
        HandleSystemError("Failed to set communication mode");
    }

    // Indicate successful initialization
    app_status = APP_STATUS_RUNNING;
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET); // Turn on LED

    /* ------------------- Main Application Loop ------------------- */
    while (1)
    {
        // Main Modbus polling
        Modbus_Poll();

        // Update system status registers (registers 0-9 reserved for system info)
        ModbusRegisters[0] = (uint16_t)app_status;
        ModbusRegisters[1] = (uint16_t)(message_count & 0xFFFF);
        ModbusRegisters[2] = (uint16_t)((message_count >> 16) & 0xFFFF);
        ModbusRegisters[3] = (uint16_t)(error_count & 0xFFFF);
        ModbusRegisters[4] = (uint16_t)((error_count >> 16) & 0xFFFF);
        ModbusRegisters[5] = HAL_GetTick() / 1000; // Uptime in seconds
        ModbusRegisters[6] = RS485_GetDeviceAddress();

        // Heartbeat LED blink
        static uint32_t last_blink = 0;
        if (HAL_GetTick() - last_blink > 1000) {
            HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
            last_blink = HAL_GetTick();
        }

        // Small delay to prevent tight loop
        HAL_Delay(1);

        // Periodic error checking and recovery
        static uint32_t last_error_check = 0;
        if (HAL_GetTick() - last_error_check > 5000) { // Every 5 seconds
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

    /* Configure the main internal regulator output voltage */
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    /* Initialize the RCC Oscillators */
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

    /* Initialize the CPU, AHB and APB buses clocks */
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
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* GPIO Ports Clock Enable */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();

    /* Configure GPIO pin Output Level */
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);

    /* Configure GPIO pin : LED_PIN */
    GPIO_InitStruct.Pin = LED_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LED_PORT, &GPIO_InitStruct);
}

/* ---------------- Application Functions ---------------- */

static void InitializeModbusRegisters(void)
{
    // Clear all registers
    for (uint16_t i = 0; i < MODBUS_MAX_REGISTERS; i++) {
        ModbusRegisters[i] = 0;
    }

    // Set some default values for system registers (0-9)
    ModbusRegisters[0] = APP_STATUS_INIT;   // Application status
    ModbusRegisters[1] = 0;                 // Message count low
    ModbusRegisters[2] = 0;                 // Message count high
    ModbusRegisters[3] = 0;                 // Error count low
    ModbusRegisters[4] = 0;                 // Error count high
    ModbusRegisters[5] = 0;                 // Uptime seconds
    ModbusRegisters[6] = DEVICE_ADDRESS;    // Device address
    ModbusRegisters[7] = 0x0100;            // Firmware version (1.0)
    ModbusRegisters[8] = 0x0485;            // Protocol identifier (RS485)
    ModbusRegisters[9] = MODBUS_MAX_REGISTERS; // Max registers available

    // Initialize user registers (10-63) with some test values
    ModbusRegisters[10] = 1234;   // Test value 1
    ModbusRegisters[11] = 5678;   // Test value 2
    ModbusRegisters[12] = 9999;   // Test value 3
}

static void HandleSystemError(const char* error_msg)
{
    // Set error status
    app_status = APP_STATUS_ERROR;
    error_count++;

    // Turn off LED to indicate error
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);

    // In a real application, you might want to:
    // - Log the error message
    // - Send error notification
    // - Try to recover
    // - Reset the system if critical

    // For now, just call the error handler
    Error_Handler();
}

/* ---------------- Error Handler ---------------- */

void Error_Handler(void)
{
    /* Disable interrupts */
    __disable_irq();

    /* Set error LED pattern (fast blink) */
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
        error_count++;
        RS485_ClearErrors();
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    /* Report assertion failure */
    error_count++;
    Error_Handler();
}
#endif
