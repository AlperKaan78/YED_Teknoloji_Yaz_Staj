/*
 * RS485.h
 *
 * Created on: Aug 6, 2025
 * Author: AlperKaan
 */

#ifndef INC_RS485_H_
#define INC_RS485_H_

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

#define RS485_UART                    huart2
#define RS485_BROADCAST_ADDRESS       0
#define RS485_RX_BUFFER_SIZE          256
#define RS485_RTS_Pin                 GPIO_PIN_4
#define RS485_RTS_GPIO_Port           GPIOD

extern UART_HandleTypeDef huart2;
extern volatile uint16_t RS485_ReceivedLength; // extern keyword added

void MODBUS_RTU_ReceiveFrame_IT_Handler();

typedef enum {
    RS485_OK = 0,
    RS485_ERROR,
    RS485_TIMEOUT,
    RS485_BUSY
} RS485_Status_t;

typedef struct {
    uint32_t baud_rate;
    uint32_t timeout_ms;
    uint16_t buffer_size;
} RS485_Config_t;

// Function prototypes
RS485_Status_t RS485_Init(void);
RS485_Status_t RS485_SelfTest(void);
RS485_Status_t RS485_Transmit(uint8_t *data, uint16_t size, uint32_t timeout);
RS485_Status_t RS485_TransmitWithAddress(uint8_t target_address, uint8_t *data, uint16_t size, uint32_t timeout);
RS485_Status_t RS485_TransmitWithChecksum(uint8_t *data, uint16_t size, uint32_t timeout);
RS485_Status_t RS485_Receive(uint8_t *buffer, uint16_t size, uint32_t timeout);
RS485_Status_t RS485_Receive_IT(uint8_t *buffer, uint16_t size);
RS485_Status_t RS485_ReceiveWithAddressCheck(uint8_t *buffer, uint16_t size, uint32_t timeout);
uint8_t RS485_CalculateChecksum(uint8_t *data, uint16_t length);
bool RS485_VerifyChecksum(uint8_t *data, uint16_t length);
RS485_Status_t RS485_TransmitReceive(uint8_t *tx_data, uint16_t tx_size,
                                   uint8_t *rx_buffer, uint16_t rx_size,
                                   uint32_t timeout);
RS485_Status_t RS485_TransmitReceiveWithChecksum(uint8_t *tx_data, uint16_t tx_size,
                                               uint8_t *rx_buffer, uint16_t rx_size,
                                               uint32_t timeout);
RS485_Status_t RS485_SendToDevice(uint8_t device_id, uint8_t *data,
                                uint16_t size, uint32_t timeout);
RS485_Status_t RS485_ClearErrors(void);
RS485_Status_t RS485_SetDeviceAddress(uint8_t address);
uint16_t RS485_GetReceivedLength(void);

#endif /* INC_RS485_H_ */
