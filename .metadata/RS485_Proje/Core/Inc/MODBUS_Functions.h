/*
 * MODBUS_Functions.h
 *
 * Created on: Aug 14, 2025
 * Author: AlperKaan
 */

#ifndef INC_MODBUS_FUNCTIONS_H_
#define INC_MODBUS_FUNCTIONS_H_

#include <stdint.h>

#define HOLDING_REGISTERS_SIZE    256
#define INPUT_REGISTERS_SIZE      32
#define COIL_SIZE                 64
#define MODBUS_RTU_TIMEOUT_VALUE                200
#define MODBUS_RTU_DATAFRAME_LENGTH             256


#define MODBUS_FC_READ_COILS                    0x01
#define MODBUS_FC_READ_DISCRETE_INPUTS          0x02
#define MODBUS_FC_READ_HOLDING_REGISTERS        0x03
#define MODBUS_FC_READ_INPUT_REGISTERS          0x04
#define MODBUS_FC_WRITE_SINGLE_COIL             0x05
#define MODBUS_FC_WRITE_SINGLE_REGISTER         0x06
#define MODBUS_FC_DIAGNOSTICS                   0x08
#define MODBUS_FC_GET_COMM_EVENT_COUNTER        0x0B
#define MODBUS_FC_WRITE_MULTIPLE_COILS          0x0F
#define MODBUS_FC_WRITE_MULTIPLE_REGISTERS      0x10
#define MODBUS_FC_REPORT_SERVER_ID              0x11
#define MODBUS_FC_MASK_WRITE_REGISTER           0x16
#define MODBUS_FC_READ_WRITE_MULTIPLE_REGISTERS 0x17
#define MODBUS_FC_READ_DEVICE_IDENTIFICATION    0x2B
#define MODBUS_MEI_READ_DEVICE_ID               0x0E

typedef enum {
    MODBUS_EX_ILLEGAL_FUNCTION      = 0x01,
    MODBUS_EX_ILLEGAL_DATA_ADDRESS  = 0x02,
    MODBUS_EX_ILLEGAL_DATA_VALUE    = 0x03,
    MODBUS_EX_SLAVE_DEVICE_FAILURE  = 0x04
} MODBUS_ExceptionCode_t;

typedef struct {
    uint8_t address;
    uint8_t functionCode;
    uint8_t data[MODBUS_RTU_DATAFRAME_LENGTH];
    uint16_t data_length;
} ModbusFrame_t;

// Function prototypes
void MODBUS_ReadCoils(ModbusFrame_t *frame);
void MODBUS_ReadDiscreteInputs(ModbusFrame_t *frame);
void MODBUS_ReadHoldingRegisters(ModbusFrame_t *frame);
void MODBUS_ReadInputRegisters(ModbusFrame_t *frame);
void MODBUS_WriteSingleCoil(ModbusFrame_t *frame);
void MODBUS_WriteSingleRegister(ModbusFrame_t *frame);
void MODBUS_WriteMultipleCoils(ModbusFrame_t *frame);
void MODBUS_WriteMultipleRegisters(ModbusFrame_t *frame);
void MODBUS_Exception(ModbusFrame_t *frame, uint8_t exceptionCode);
void MODBUS_RTU_SendFrame(uint8_t address, uint8_t functionCode, uint8_t *data, uint16_t length);

#endif /* INC_MODBUS_FUNCTIONS_H_ */
