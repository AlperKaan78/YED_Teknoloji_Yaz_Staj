/*
 * MODBUS.h
 *
 * Created on: Aug 13, 2025
 * Author: AlperKaan
 */

#ifndef INC_MODBUS_H_
#define INC_MODBUS_H_

#include <stdint.h>
#include <string.h>
#include "RS485.h"
#include "MODBUS_Functions.h"
// Forward declaration to avoid circular include
struct RS485_Status_t;

typedef enum {
    MODBUS_OK = 0,
    MODBUS_ERROR,
    MODBUS_TIMEOUT,
    MODBUS_BUSY,
    MODBUS_FRAME_ERROR,
    MODBUS_CRC_ERROR
} MODBUS_Status_t;

// Function prototypes
uint16_t MODBUS_RTU_CalculateCRC16(const uint8_t *data, int length);
void MODBUS_RTU_SendFrame(uint8_t address, uint8_t functionCode, uint8_t *data, uint16_t length);
MODBUS_Status_t MODBUS_RTU_ReceiveFrame(uint32_t timeout);
void MODBUS_RTU_ReceiveFrame_IT_Handler(void);
void MODBUS_HandleFrame(ModbusFrame_t *modbusFrame);

#endif /* INC_MODBUS_H_ */
