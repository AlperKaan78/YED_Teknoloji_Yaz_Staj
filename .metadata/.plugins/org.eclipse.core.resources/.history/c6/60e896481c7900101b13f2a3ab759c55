/*
 * RS485.h
 *
 *  Created on: Aug 6, 2025
 *      Author: AlperKaan
 *  Fixed Version with all issues resolved
 */

#ifndef INC_RS485_H_
#define INC_RS485_H_

#include "stm32f4xx_hal.h"
#include "stdbool.h"
#include "stdint.h"

// External UART handle from main.c
extern UART_HandleTypeDef huart2;
#define RS485_UART huart2

// Modbus function codes
#define MODBUS_READ_HOLDING_REGISTERS    0x03
#define MODBUS_WRITE_SINGLE_REGISTER     0x06
#define MODBUS_WRITE_MULTIPLE_REGISTERS  0x10
#define MODBUS_READ_INPUT_REGISTERS      0x04

// Modbus exception codes
#define MODBUS_EXCEPTION_ILLEGAL_FUNCTION    0x01
#define MODBUS_EXCEPTION_ILLEGAL_ADDRESS     0x02
#define MODBUS_EXCEPTION_ILLEGAL_DATA        0x03
#define MODBUS_EXCEPTION_SERVER_FAILURE      0x04

// Limits and configuration
#define MODBUS_MAX_FRAME        256
#define MODBUS_MAX_REGISTERS    64
#define RS485_MAX_BUFFER        256
#define RS485_FRAME_TIMEOUT_MS  100
#define RS485_INTER_CHAR_TIMEOUT_MS 10  // kept for compatibility; actual end-of-frame uses computed T3.5


#define RS485_DE_GPIO_PORT   GPIOD
#define RS485_DE_PIN         GPIO_PIN_4
#define RS485_TX_ENABLE()    HAL_GPIO_WritePin(RS485_DE_GPIO_PORT, RS485_DE_PIN, GPIO_PIN_SET)
#define RS485_RX_ENABLE()    HAL_GPIO_WritePin(RS485_DE_GPIO_PORT, RS485_DE_PIN, GPIO_PIN_RESET)


// Modbus registers table
extern uint16_t ModbusRegisters[MODBUS_MAX_REGISTERS];

// RS485 status enumeration
typedef enum {
    RS485_OK = 0,
    RS485_ERROR,
    RS485_TIMEOUT,
    RS485_BUSY,
    RS485_INVALID_PARAM,
    RS485_BUFFER_OVERFLOW,
    RS485_CRC_ERROR
} RS485_Status_t;

// RS485 configuration struct
typedef struct {
    uint32_t baud_rate;
    uint32_t timeout_ms;
    uint16_t buffer_size;
    uint8_t device_address;
} RS485_Config_t;

// Communication mode
typedef enum {
    RS485_MODE_POLLING = 0,
    RS485_MODE_INTERRUPT
} RS485_Mode_t;

// RS485 core functions
RS485_Status_t RS485_Init(void);
RS485_Status_t RS485_SetMode(RS485_Mode_t mode);
RS485_Status_t RS485_SelfTest(void);
RS485_Status_t RS485_Transmit(const uint8_t *data, uint16_t size, uint32_t timeout);
RS485_Status_t RS485_TransmitWithAddress(uint8_t target_address, const uint8_t *data, uint16_t size, uint32_t timeout);
RS485_Status_t RS485_TransmitWithChecksum(const uint8_t *data, uint16_t size, uint32_t timeout);
RS485_Status_t RS485_TransmitWithRetry(const uint8_t *data, uint16_t size, uint8_t max_retries, uint32_t timeout);
RS485_Status_t RS485_Receive(uint8_t *buffer, uint16_t buffer_size, uint16_t *received_size, uint32_t timeout);
RS485_Status_t RS485_ReceiveWithAddressCheck(uint8_t *buffer, uint16_t buffer_size, uint16_t *received_size, uint32_t timeout);
RS485_Status_t RS485_TransmitReceive(const uint8_t *tx_data, uint16_t tx_size,
                                     uint8_t *rx_buffer, uint16_t rx_buffer_size,
                                     uint16_t *rx_received_size, uint32_t timeout);
RS485_Status_t RS485_TransmitReceiveWithChecksum(const uint8_t *tx_data, uint16_t tx_size,
                                                 uint8_t *rx_buffer, uint16_t rx_buffer_size,
                                                 uint16_t *rx_received_size, uint32_t timeout);
RS485_Status_t RS485_SendToDevice(uint8_t device_id, const uint8_t *data, uint16_t size, uint32_t timeout);
RS485_Status_t RS485_ClearErrors(void);
RS485_Status_t RS485_SetDeviceAddress(uint8_t address);
uint8_t RS485_GetDeviceAddress(void);

// Checksum functions
uint8_t RS485_CalculateChecksum(const uint8_t *data, uint16_t length);
bool RS485_VerifyChecksum(const uint8_t *data, uint16_t length);

// Modbus RTU functions
void Modbus_Poll(void);
RS485_Status_t Modbus_ProcessRequest(const uint8_t *frame, uint16_t length);
uint16_t Modbus_CRC16(const uint8_t *data, uint16_t length);
bool Modbus_VerifyCRC(const uint8_t *frame, uint16_t length);
void Modbus_SendException(uint8_t function, uint8_t exceptionCode);
uint16_t Modbus_GetFrameLength(const uint8_t *frame, uint16_t max_length);

// Utility functions
void RS485_ResetBuffers(void);
bool RS485_IsFrameComplete(const uint8_t *buffer, uint16_t length);

#endif /* INC_RS485_H_ */
