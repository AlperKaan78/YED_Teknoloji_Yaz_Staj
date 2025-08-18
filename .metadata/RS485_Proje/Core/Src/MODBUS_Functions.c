/*
 * MODBUS_Functions.c
 *
 *  Created on: Aug 14, 2025
 *      Author: AlperKaan
 */
#include "MODBUS_Functions.h"

uint16_t holdingRegisters[HOLDING_REGISTERS_SIZE];
uint16_t inputRegisters[INPUT_REGISTERS_SIZE];
uint8_t  coils[COIL_SIZE/8]; // 64 coil → 64 bit gerekiyor. 1 byte = 8 bit olduğuna göre -> 64 bit / 8 bit = 8 byte yeterli.

void MODBUS_ReadCoils(ModbusFrame_t *frame)
{
    uint16_t startAddr = (frame->data[0] << 8) | frame->data[1];
    uint16_t quantity  = (frame->data[2] << 8) | frame->data[3];

    if (quantity == 0 || quantity > 2000) {
        MODBUS_Exception(frame, MODBUS_EX_ILLEGAL_DATA_VALUE);
        return;
    }

    if ((startAddr + quantity) > COIL_SIZE) {
        MODBUS_Exception(frame, MODBUS_EX_ILLEGAL_DATA_ADDRESS);
        return;
    }

    uint8_t byteCount = (quantity + 7) / 8; // aslında burda ceil() yani üste yuvarlama işlemi yapılıyor ki fazladan bit varsa onları da alabilelim. / operatoru tam kısmı veriyor çünkü.
    uint8_t responseData[256];
    responseData[0] = byteCount;

    for (uint16_t i = 0; i < quantity; i++) {              // Burda okumak istediği biti en sona alıyor. Sonrasında & operasyonuyla okuyor.
        uint8_t coilValue = (coils[(startAddr + i) / 8] >> ((startAddr + i) % 8)) & 0x01;
        /* Burda ise bit maskeleme işlemleri yapılıyor. Coil valuenun değerine göre responsedatada istenen byteın istenen bitine 0 veya  1 değerleri maskeleme yardımıyla yerleştiriliyor.*/
        if (coilValue) {
            responseData[1 + (i / 8)] |= (1 << (i % 8));
        } else {
            responseData[1 + (i / 8)] &= ~(1 << (i % 8));
        }
    }

    MODBUS_RTU_SendFrame(frame->address, MODBUS_FC_READ_COILS, responseData, byteCount + 1);
}

void MODBUS_ReadDiscreteInputs(ModbusFrame_t *frame)
{

}
void MODBUS_ReadHoldingRegisters(ModbusFrame_t *frame)
{
    uint16_t startAddress = (frame->data[0] << 8) | frame->data[1];
    uint16_t quantity = (frame->data[2] << 8) | frame->data[3];
    uint8_t responseData[256];
    uint8_t byteCount;

    if (quantity == 0 || quantity > 125) {
        MODBUS_Exception(frame, MODBUS_EX_ILLEGAL_DATA_VALUE);
        return;
    }

    if (startAddress + quantity > HOLDING_REGISTERS_SIZE) {
        MODBUS_Exception(frame, MODBUS_EX_ILLEGAL_DATA_ADDRESS);
        return;
    }

    byteCount = quantity * 2;
    responseData[0] = byteCount;

    for (uint16_t i = 0; i < quantity; i++) {
        uint16_t regValue = holdingRegisters[startAddress + i];
        responseData[1 + i * 2] = (regValue >> 8) & 0xFF;
        responseData[2 + i * 2] = regValue & 0xFF;
    }

    MODBUS_RTU_SendFrame(frame->address, MODBUS_FC_READ_HOLDING_REGISTERS, responseData, byteCount + 1);
}

void MODBUS_ReadInputRegisters(ModbusFrame_t *frame)
{
    uint16_t startAddress = (frame->data[0] << 8) | frame->data[1];
    uint16_t quantity = (frame->data[2] << 8) | frame->data[3];
    uint8_t responseData[256];
    uint8_t byteCount;

    if (quantity == 0 || quantity > 125) {
        MODBUS_Exception(frame, MODBUS_EX_ILLEGAL_DATA_VALUE);
        return;
    }

    if (startAddress + quantity > INPUT_REGISTERS_SIZE) {
        MODBUS_Exception(frame, MODBUS_EX_ILLEGAL_DATA_ADDRESS);
        return;
    }

    byteCount = quantity * 2;
    responseData[0] = byteCount;

    for (uint16_t i = 0; i < quantity; i++) {
        uint16_t regValue = inputRegisters[startAddress + i];
        responseData[1 + i * 2] = (regValue >> 8) & 0xFF;
        responseData[2 + i * 2] = regValue & 0xFF;
    }

    MODBUS_RTU_SendFrame(frame->address, MODBUS_FC_READ_INPUT_REGISTERS, responseData, byteCount + 1);
}
void MODBUS_WriteSingleCoil(ModbusFrame_t *frame)
{
	uint16_t coilAddress = (frame->data[0] << 8) | frame->data[1];
	uint16_t value = (frame->data[2] << 8) | frame->data[3];

	if(coilAddress > COIL_SIZE)
	{
		MODBUS_Exception(frame, MODBUS_EX_ILLEGAL_DATA_ADDRESS);
		return;
	}

	if(value == 0xFF00)
	{
		coils[coilAddress/8] |=  (1 << (coilAddress % 8));
	}
	else if(value == 0x0000)
	{
		coils[coilAddress/8] &= ~(1 << (coilAddress % 8));
	}
	else
	{
		MODBUS_Exception(frame, MODBUS_EX_ILLEGAL_DATA_VALUE);
		return;
	}

	MODBUS_RTU_SendFrame(frame->address, MODBUS_FC_WRITE_SINGLE_COIL, frame->data, 4); // burdaki 4 toplam data uzunluğudur.

}
void MODBUS_WriteSingleRegister(ModbusFrame_t *frame)
{
	uint16_t registerAddress = (frame->data[0] << 8) | frame->data[1];
	uint16_t value = (frame->data[2] << 8) | frame->data[3];

	if(registerAddress > HOLDING_REGISTERS_SIZE)
	{
		MODBUS_Exception(frame, MODBUS_EX_ILLEGAL_DATA_ADDRESS);
		return;
	}

	holdingRegisters[registerAddress] = value;

	MODBUS_RTU_SendFrame(frame->address, MODBUS_FC_WRITE_SINGLE_REGISTER, frame->data, 4);
}

void MODBUS_WriteMultipleCoils(ModbusFrame_t *frame) {
    ModbusFrame_t responseFrame;
	uint16_t startAddress;
    uint16_t quantity;
    uint16_t i, coilIndex;
    uint8_t coilValue;

    startAddress = (frame->data[0] << 8) | frame->data[1];
    quantity = (frame->data[2] << 8) | frame->data[3];

    if (startAddress + quantity > COIL_SIZE) {
        MODBUS_Exception(frame, MODBUS_EX_ILLEGAL_DATA_ADDRESS);
        return;
    }

    for (i = 0; i < quantity; i++) {
        coilIndex = startAddress + i;
        uint16_t bytePos = 5 + (i / 8); // ilk 5 değer adres, functioncode vs. ile dolu olduğundan 5 + ile başlıyoruz.
        uint8_t bitPos = i % 8;

        coilValue = (frame->data[bytePos] >> bitPos) & 0x01;
        coils[coilIndex] = coilValue;
    }

    responseFrame.address = frame->address;
    responseFrame.functionCode = frame->functionCode;
    responseFrame.data[0] = (startAddress >> 8) & 0xFF;
    responseFrame.data[1] = startAddress & 0xFF;
    responseFrame.data[2] = (quantity >> 8) & 0xFF;
    responseFrame.data[3] = quantity & 0xFF;

    MODBUS_RTU_SendFrame(responseFrame.address, responseFrame.functionCode, responseFrame.data, 4);
}

void MODBUS_WriteMultipleRegisters(ModbusFrame_t *frame) {

	ModbusFrame_t responseFrame;
	uint16_t startAddress;
    uint16_t quantity;
    uint16_t i;

    startAddress = (frame->data[0] << 8) | frame->data[1];
    quantity = (frame->data[2] << 8) | frame->data[3];

    if (startAddress + quantity > HOLDING_REGISTERS_SIZE) {
        MODBUS_Exception(frame, MODBUS_EX_ILLEGAL_DATA_ADDRESS);
        return;
    }

    for (i = 0; i < quantity; i++) {
        holdingRegisters[startAddress + i] = (frame->data[5 + i*2] << 8) | frame->data[6 + i*2];
    }

    responseFrame.address = frame->address;
    responseFrame.functionCode = frame->functionCode;

    responseFrame.data[0] = (startAddress >> 8) & 0xFF;
    responseFrame.data[1] = startAddress & 0xFF;
    responseFrame.data[2] = (quantity >> 8) & 0xFF;
    responseFrame.data[3] = quantity & 0xFF;


    MODBUS_RTU_SendFrame(responseFrame.address, responseFrame.functionCode, responseFrame.data, 4);
}

void MODBUS_Exception(ModbusFrame_t *frame, uint8_t exceptionCode)
{
    uint8_t responseData[1];
    responseData[0] = exceptionCode;

    // Function Code'un MSB'sini 1 yap (0x80 ekle)
    uint8_t errorFunction = frame->functionCode | 0x80;

    MODBUS_RTU_SendFrame(frame->address, errorFunction, responseData, 1);
}
