/*
 * MODBUS.c
 *
 *  Created on: Aug 13, 2025
 *      Author: AlperKaan
 */


#include "MODBUS.h"

extern uint8_t rx_buffer[256];

ModbusFrame_t modbusFrame;

uint16_t MODBUS_RTU_CalculateCRC16(const uint8_t *data, int length)
{
	uint16_t crc = 0xFFFF;

	for(int pos = 0; pos < length; pos++)
	{
		crc ^= (uint16_t)data[pos];

		for(int i = 8; i > 0; i--)
		{
			crc >>= 1;
			if((crc & 0x0001) != 0)
				crc ^= 0xA001;
		}
	}
	return crc;
}

void MODBUS_RTU_SendFrame(uint8_t address, uint8_t functionCode, uint8_t *data,  uint16_t length)
{
	uint16_t crc;
	uint8_t dataFrame[MODBUS_RTU_DATAFRAME_LENGTH];

	crc = MODBUS_RTU_CalculateCRC16(data, length);

	dataFrame[0] = address;
	dataFrame[1] = functionCode;
	memcpy(&dataFrame[2], data, length);
	dataFrame[length + 2] = crc & 0xFF;
	dataFrame[length + 3] = (crc>>8) & 0xFF;
	RS485_Transmit(dataFrame, length, MODBUS_RTU_TIMEOUT_VALUE);
}

MODBUS_Status_t MODBUS_RTU_ReceiveFrame(uint32_t timeout)
{
	uint16_t len;

	RS485_Status_t status = RS485_Receive(rx_buffer, RS485_RX_BUFFER_SIZE, timeout);

    switch (status)
    {
        case RS485_OK:
            len = RS485_GetReceivedLength();
            break;
        case RS485_TIMEOUT:
            return MODBUS_TIMEOUT;
        default:
            return MODBUS_ERROR; // Hata
    }

    if(len < 4)
    	return MODBUS_FRAME_ERROR;

    uint16_t calculatedCRC = MODBUS_RTU_CalculateCRC16(rx_buffer, len - 2);
    uint16_t receivedCRC   = rx_buffer[len - 2] | (rx_buffer[len - 1] << 8);

    if (calculatedCRC != receivedCRC)
    	return MODBUS_CRC_ERROR;

    modbusFrame.address = rx_buffer[0];
    modbusFrame.functionCode = rx_buffer[1];
    modbusFrame.data_length = len - 4; // 1 byte address, 1 byte functionCode, 1 byte CRC low , 1 byte CRC high
    memcpy(modbusFrame.data, &rx_buffer[2], modbusFrame.data_length);

    return MODBUS_OK;
}

void MODBUS_RTU_ReceiveFrame_IT_Handler(void)
{
    uint16_t len = RS485_GetReceivedLength();
    if (len < 4) return;

    uint16_t crc_calc = MODBUS_RTU_CalculateCRC16(rx_buffer, len - 2);
    uint16_t crc_recv = rx_buffer[len - 2] | (rx_buffer[len - 1] << 8);
    if (crc_calc != crc_recv) return;

    modbusFrame.address = rx_buffer[0];
    modbusFrame.functionCode = rx_buffer[1];
    modbusFrame.data_length = len - 4;
    memcpy(modbusFrame.data, &rx_buffer[2], modbusFrame.data_length);

    MODBUS_HandleFrame(&modbusFrame);

    RS485_Receive_IT(rx_buffer, RS485_RX_BUFFER_SIZE);
}

void MODBUS_HandleFrame(ModbusFrame_t *frame)
{
    switch(frame->functionCode)
    {
        case MODBUS_FC_READ_COILS:
            // frame->data içindeki start address ve quantity bilgilerini al
            // coil değerlerini oku
            // yanıt frame’i hazırla ve gönder
            MODBUS_ReadCoils(frame);
            break;

        case MODBUS_FC_READ_DISCRETE_INPUTS:
            MODBUS_ReadDiscreteInputs(frame);
            break;

        case MODBUS_FC_READ_HOLDING_REGISTERS:
            MODBUS_ReadHoldingRegisters(frame);
            break;

        case MODBUS_FC_READ_INPUT_REGISTERS:
            MODBUS_ReadInputRegisters(frame);
            break;

        case MODBUS_FC_WRITE_SINGLE_COIL:
            MODBUS_WriteSingleCoil(frame);
            break;

        case MODBUS_FC_WRITE_SINGLE_REGISTER:
            MODBUS_WriteSingleRegister(frame);
            break;

        case MODBUS_FC_WRITE_MULTIPLE_COILS:
            MODBUS_WriteMultipleCoils(frame);
            break;

        case MODBUS_FC_WRITE_MULTIPLE_REGISTERS:
            MODBUS_WriteMultipleRegisters(frame);
            break;

        default:
            MODBUS_Exception(frame, 0x01);
            break;
    }
}


