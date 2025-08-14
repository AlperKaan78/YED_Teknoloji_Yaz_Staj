/*
 * RS485.c
 *
 *  Created on: Aug 6, 2025
 *      Author: AlperKaan
 *  Fixed Version with all issues resolved
 */

#include "RS485.h"
#include <string.h>

// Static buffers with fixed sizes to avoid VLA issues
static uint8_t rx_buffer[RS485_MAX_BUFFER];
static uint8_t tx_temp_buffer[RS485_MAX_BUFFER];
static volatile uint16_t rx_index = 0;
static volatile bool frame_received = false;
static volatile uint32_t last_byte_time = 0;

static uint8_t myDeviceAddress = 1;   // default device address
static RS485_Mode_t current_mode = RS485_MODE_POLLING;

uint16_t ModbusRegisters[MODBUS_MAX_REGISTERS] = {0};

// Private function prototypes
static RS485_Status_t RS485_ValidateParams(const uint8_t *data, uint16_t size);
static void RS485_StartInterruptReception(void);
static bool RS485_IsTimeout(uint32_t start_time, uint32_t timeout_ms);

// -------------------- RS485 Core Functions --------------------

RS485_Status_t RS485_Init(void)
{
    if (HAL_UART_GetState(&RS485_UART) != HAL_UART_STATE_READY)
        return RS485_ERROR;

    // Reset internal state
    RS485_ResetBuffers();
    frame_received = false;
    rx_index = 0;

    // Clear any existing errors
    RS485_ClearErrors();

    // Start in polling mode by default
    return RS485_SetMode(RS485_MODE_POLLING);
}

RS485_Status_t RS485_SetMode(RS485_Mode_t mode)
{
    // Stop any ongoing reception
    HAL_UART_Abort(&RS485_UART);

    current_mode = mode;

    if (mode == RS485_MODE_INTERRUPT) {
        RS485_StartInterruptReception();
    }

    return RS485_OK;
}

RS485_Status_t RS485_SelfTest(void)
{
    const uint8_t test_msg[] = {0x55, 0xAA};

    if (HAL_UART_Transmit(&RS485_UART, (uint8_t*)test_msg, sizeof(test_msg), 100) != HAL_OK)
        return RS485_ERROR;

    return RS485_OK;
}

RS485_Status_t RS485_Transmit(const uint8_t *data, uint16_t size, uint32_t timeout)
{
    RS485_Status_t status = RS485_ValidateParams(data, size);
    if (status != RS485_OK) return status;

    if (HAL_UART_GetState(&RS485_UART) != HAL_UART_STATE_READY)
        return RS485_BUSY;

    HAL_StatusTypeDef hal_status = HAL_UART_Transmit(&RS485_UART, (uint8_t*)data, size, timeout);

    switch (hal_status) {
        case HAL_OK:      return RS485_OK;
        case HAL_TIMEOUT: return RS485_TIMEOUT;
        case HAL_BUSY:    return RS485_BUSY;
        default:          return RS485_ERROR;
    }
}

RS485_Status_t RS485_TransmitWithChecksum(const uint8_t *data, uint16_t size, uint32_t timeout)
{
    RS485_Status_t status = RS485_ValidateParams(data, size);
    if (status != RS485_OK) return status;

    // Check if we have enough space in temp buffer
    if (size + 1 > RS485_MAX_BUFFER)
        return RS485_BUFFER_OVERFLOW;

    // Use static buffer instead of VLA
    memcpy(tx_temp_buffer, data, size);
    tx_temp_buffer[size] = RS485_CalculateChecksum(data, size);

    return RS485_Transmit(tx_temp_buffer, size + 1, timeout);
}

RS485_Status_t RS485_TransmitWithRetry(const uint8_t *data, uint16_t size,
                                       uint8_t max_retries, uint32_t timeout)
{
    RS485_Status_t status = RS485_ValidateParams(data, size);
    if (status != RS485_OK) return status;

    if (max_retries == 0) return RS485_INVALID_PARAM;

    RS485_Status_t last_status = RS485_ERROR;

    for (uint8_t i = 0; i <= max_retries; i++) {
        last_status = RS485_Transmit(data, size, timeout);
        if (last_status == RS485_OK)
            return RS485_OK;

        if (i < max_retries) {  // Don't clear errors on last attempt
            RS485_ClearErrors();
            HAL_Delay(10);
        }
    }

    return last_status;
}

RS485_Status_t RS485_TransmitWithAddress(uint8_t target_address, const uint8_t *data, uint16_t size, uint32_t timeout)
{
    RS485_Status_t status = RS485_ValidateParams(data, size);
    if (status != RS485_OK) return status;

    if (target_address == 0 || target_address > 247)
        return RS485_INVALID_PARAM;

    // Check buffer space
    if (size + 1 > RS485_MAX_BUFFER)
        return RS485_BUFFER_OVERFLOW;

    tx_temp_buffer[0] = target_address;
    memcpy(&tx_temp_buffer[1], data, size);

    return RS485_Transmit(tx_temp_buffer, size + 1, timeout);
}

RS485_Status_t RS485_Receive(uint8_t *buffer, uint16_t buffer_size, uint16_t *received_size, uint32_t timeout)
{
    if (!buffer || !received_size || buffer_size == 0)
        return RS485_INVALID_PARAM;

    *received_size = 0;

    if (HAL_UART_GetState(&RS485_UART) != HAL_UART_STATE_READY)
        return RS485_BUSY;

    uint32_t start_time = HAL_GetTick();
    uint16_t bytes_received = 0;

    while (bytes_received < buffer_size && !RS485_IsTimeout(start_time, timeout)) {
        uint8_t byte;
        HAL_StatusTypeDef hal_status = HAL_UART_Receive(&RS485_UART, &byte, 1, RS485_INTER_CHAR_TIMEOUT_MS);

        if (hal_status == HAL_OK) {
            buffer[bytes_received++] = byte;

            // Check if frame is complete (simple timeout-based detection)
            uint32_t byte_time = HAL_GetTick();
            HAL_Delay(5); // Small delay to detect end of frame

            // If no more data available, frame might be complete
            if (HAL_UART_Receive(&RS485_UART, &byte, 1, 5) == HAL_TIMEOUT) {
                break; // End of frame detected
            } else {
                buffer[bytes_received++] = byte;
            }
        } else if (hal_status == HAL_TIMEOUT && bytes_received > 0) {
            break; // End of frame due to timeout
        }
    }

    *received_size = bytes_received;

    if (bytes_received == 0)
        return RS485_TIMEOUT;
    else if (bytes_received >= buffer_size)
        return RS485_BUFFER_OVERFLOW;

    return RS485_OK;
}

RS485_Status_t RS485_ReceiveWithAddressCheck(uint8_t *buffer, uint16_t buffer_size, uint16_t *received_size, uint32_t timeout)
{
    RS485_Status_t status = RS485_Receive(buffer, buffer_size, received_size, timeout);
    if (status != RS485_OK) return status;

    if (*received_size == 0) return RS485_ERROR;

    // Accept only our device address or broadcast (0)
    if (buffer[0] == myDeviceAddress || buffer[0] == 0)
        return RS485_OK;

    return RS485_ERROR;
}

RS485_Status_t RS485_TransmitReceive(const uint8_t *tx_data, uint16_t tx_size,
                                     uint8_t *rx_buffer, uint16_t rx_buffer_size,
                                     uint16_t *rx_received_size, uint32_t timeout)
{
    RS485_Status_t tx_status = RS485_Transmit(tx_data, tx_size, timeout);
    if (tx_status != RS485_OK) return tx_status;

    // Wait a bit for the response
    HAL_Delay(10);

    return RS485_Receive(rx_buffer, rx_buffer_size, rx_received_size, timeout);
}

RS485_Status_t RS485_TransmitReceiveWithChecksum(const uint8_t *tx_data, uint16_t tx_size,
                                                 uint8_t *rx_buffer, uint16_t rx_buffer_size,
                                                 uint16_t *rx_received_size, uint32_t timeout)
{
    RS485_Status_t tx_status = RS485_TransmitWithChecksum(tx_data, tx_size, timeout);
    if (tx_status != RS485_OK) return tx_status;

    HAL_Delay(10);

    RS485_Status_t rx_status = RS485_Receive(rx_buffer, rx_buffer_size, rx_received_size, timeout);
    if (rx_status != RS485_OK) return rx_status;

    if (!RS485_VerifyChecksum(rx_buffer, *rx_received_size))
        return RS485_CRC_ERROR;

    return RS485_OK;
}

RS485_Status_t RS485_SendToDevice(uint8_t device_id, const uint8_t *data, uint16_t size, uint32_t timeout)
{
    if (device_id == 0 || device_id > 247)
        return RS485_INVALID_PARAM;

    return RS485_TransmitWithAddress(device_id, data, size, timeout);
}

RS485_Status_t RS485_ClearErrors(void)
{
    // Disable interrupts during error clearing
    __disable_irq();

    __HAL_UART_FLUSH_DRREGISTER(&RS485_UART);
    __HAL_UART_CLEAR_OREFLAG(&RS485_UART);
    __HAL_UART_CLEAR_NEFLAG(&RS485_UART);
    __HAL_UART_CLEAR_FEFLAG(&RS485_UART);
    __HAL_UART_CLEAR_PEFLAG(&RS485_UART);

    if (HAL_UART_GetState(&RS485_UART) != HAL_UART_STATE_READY) {
        HAL_UART_Abort(&RS485_UART);
    }

    // Re-enable interrupts
    __enable_irq();

    return RS485_OK;
}

RS485_Status_t RS485_SetDeviceAddress(uint8_t address)
{
    if (address == 0 || address > 247)
        return RS485_INVALID_PARAM;

    myDeviceAddress = address;
    return RS485_OK;
}

uint8_t RS485_GetDeviceAddress(void)
{
    return myDeviceAddress;
}

// -------------------- Private Functions --------------------

static RS485_Status_t RS485_ValidateParams(const uint8_t *data, uint16_t size)
{
    if (!data) return RS485_INVALID_PARAM;
    if (size == 0) return RS485_INVALID_PARAM;
    if (size > RS485_MAX_BUFFER) return RS485_BUFFER_OVERFLOW;
    return RS485_OK;
}

static void RS485_StartInterruptReception(void)
{
    rx_index = 0;
    frame_received = false;
    HAL_UART_Receive_IT(&RS485_UART, &rx_buffer[0], 1);
}

static bool RS485_IsTimeout(uint32_t start_time, uint32_t timeout_ms)
{
    return (HAL_GetTick() - start_time) >= timeout_ms;
}

// -------------------- Checksum Functions --------------------

uint8_t RS485_CalculateChecksum(const uint8_t *data, uint16_t length)
{
    if (!data) return 0;

    uint8_t checksum = 0;
    for (uint16_t i = 0; i < length; i++)
        checksum ^= data[i];
    return checksum;
}

bool RS485_VerifyChecksum(const uint8_t *data, uint16_t length)
{
    if (!data || length == 0) return false;

    uint8_t calc = RS485_CalculateChecksum(data, length - 1);
    return (calc == data[length - 1]);
}

// -------------------- Modbus RTU Functions --------------------

uint16_t Modbus_CRC16(const uint8_t *data, uint16_t length)
{
    if (!data) return 0xFFFF;

    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < length; i++) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x0001)
                crc = (crc >> 1) ^ 0xA001;
            else
                crc >>= 1;
        }
    }
    return crc;
}

bool Modbus_VerifyCRC(const uint8_t *frame, uint16_t length)
{
    if (!frame || length < 4) return false;

    uint16_t received_crc = frame[length - 2] | (frame[length - 1] << 8);
    uint16_t calculated_crc = Modbus_CRC16(frame, length - 2);

    return (received_crc == calculated_crc);
}

uint16_t Modbus_GetFrameLength(const uint8_t *frame, uint16_t max_length)
{
    if (!frame || max_length < 4) return 0;

    uint8_t function = frame[1];

    switch (function) {
        case MODBUS_READ_HOLDING_REGISTERS:
        case MODBUS_READ_INPUT_REGISTERS:
        case MODBUS_WRITE_SINGLE_REGISTER:
            return 8; // Fixed length functions

        case MODBUS_WRITE_MULTIPLE_REGISTERS:
            if (max_length >= 7) {
                uint8_t byte_count = frame[6];
                return 9 + byte_count; // 7 bytes header + byte_count + 2 CRC
            }
            return 0;

        default:
            // For responses or unknown functions, try to detect based on available data
            if (function & 0x80) {
                return 5; // Exception response
            }
            return 8; // Default assumption
    }
}

void Modbus_SendException(uint8_t function, uint8_t exceptionCode)
{
    uint8_t frame[5];
    frame[0] = myDeviceAddress;
    frame[1] = function | 0x80;  // Set exception bit
    frame[2] = exceptionCode;

    uint16_t crc = Modbus_CRC16(frame, 3);
    frame[3] = crc & 0xFF;
    frame[4] = (crc >> 8) & 0xFF;

    RS485_Transmit(frame, 5, 100);
}

RS485_Status_t Modbus_ProcessRequest(const uint8_t *frame, uint16_t length)
{
    if (!frame || length < 8) return RS485_INVALID_PARAM;

    // Validate address
    if (frame[0] != myDeviceAddress && frame[0] != 0)
        return RS485_ERROR;

    // Validate CRC
    if (!Modbus_VerifyCRC(frame, length)) {
        return RS485_CRC_ERROR;
    }

    uint8_t function = frame[1];
    uint8_t response[MODBUS_MAX_FRAME];
    uint16_t response_length = 0;

    switch (function) {
        case MODBUS_READ_HOLDING_REGISTERS: {
            uint16_t start_addr = (frame[2] << 8) | frame[3];
            uint16_t reg_count = (frame[4] << 8) | frame[5];

            if (start_addr + reg_count > MODBUS_MAX_REGISTERS || reg_count == 0 || reg_count > 125) {
                Modbus_SendException(function, MODBUS_EXCEPTION_ILLEGAL_ADDRESS);
                return RS485_ERROR;
            }

            response[0] = myDeviceAddress;
            response[1] = function;
            response[2] = reg_count * 2;

            for (uint16_t i = 0; i < reg_count; i++) {
                uint16_t reg_value = ModbusRegisters[start_addr + i];
                response[3 + i*2] = (reg_value >> 8) & 0xFF;
                response[4 + i*2] = reg_value & 0xFF;
            }

            response_length = 3 + reg_count * 2;
            uint16_t crc = Modbus_CRC16(response, response_length);
            response[response_length] = crc & 0xFF;
            response[response_length + 1] = (crc >> 8) & 0xFF;
            response_length += 2;

            RS485_Transmit(response, response_length, 100);
            break;
        }

        case MODBUS_WRITE_SINGLE_REGISTER: {
            uint16_t addr = (frame[2] << 8) | frame[3];
            uint16_t value = (frame[4] << 8) | frame[5];

            if (addr >= MODBUS_MAX_REGISTERS) {
                Modbus_SendException(function, MODBUS_EXCEPTION_ILLEGAL_ADDRESS);
                return RS485_ERROR;
            }

            ModbusRegisters[addr] = value;

            // Echo back the same frame as response
            RS485_Transmit(frame, length, 100);
            break;
        }

        case MODBUS_WRITE_MULTIPLE_REGISTERS: {
            uint16_t start_addr = (frame[2] << 8) | frame[3];
            uint16_t reg_count = (frame[4] << 8) | frame[5];
            uint8_t byte_count = frame[6];

            if (start_addr + reg_count > MODBUS_MAX_REGISTERS ||
                reg_count == 0 || reg_count > 123 ||
                byte_count != reg_count * 2) {
                Modbus_SendException(function, MODBUS_EXCEPTION_ILLEGAL_ADDRESS);
                return RS485_ERROR;
            }

            // Write the registers
            for (uint16_t i = 0; i < reg_count; i++) {
                uint16_t value = (frame[7 + i*2] << 8) | frame[8 + i*2];
                ModbusRegisters[start_addr + i] = value;
            }

            // Send response
            response[0] = myDeviceAddress;
            response[1] = function;
            response[2] = (start_addr >> 8) & 0xFF;
            response[3] = start_addr & 0xFF;
            response[4] = (reg_count >> 8) & 0xFF;
            response[5] = reg_count & 0xFF;

            uint16_t crc = Modbus_CRC16(response, 6);
            response[6] = crc & 0xFF;
            response[7] = (crc >> 8) & 0xFF;

            RS485_Transmit(response, 8, 100);
            break;
        }

        default:
            Modbus_SendException(function, MODBUS_EXCEPTION_ILLEGAL_FUNCTION);
            return RS485_ERROR;
    }

    return RS485_OK;
}

void Modbus_Poll(void)
{
    if (current_mode == RS485_MODE_INTERRUPT) {
        // In interrupt mode, check if frame was received
        if (frame_received) {
            uint16_t frame_length = Modbus_GetFrameLength(rx_buffer, rx_index);
            if (frame_length > 0 && rx_index >= frame_length) {
                Modbus_ProcessRequest(rx_buffer, frame_length);
                frame_received = false;
                RS485_StartInterruptReception(); // Restart reception
            }
        }
    } else {
        // Polling mode
        uint16_t received_size;
        RS485_Status_t status = RS485_ReceiveWithAddressCheck(rx_buffer, RS485_MAX_BUFFER, &received_size, RS485_FRAME_TIMEOUT_MS);

        if (status == RS485_OK && received_size > 0) {
            uint16_t frame_length = Modbus_GetFrameLength(rx_buffer, received_size);
            if (frame_length > 0 && received_size >= frame_length) {
                Modbus_ProcessRequest(rx_buffer, frame_length);
            }
        }
    }
}

// -------------------- Utility Functions --------------------

void RS485_ResetBuffers(void)
{
    memset(rx_buffer, 0, sizeof(rx_buffer));
    memset(tx_temp_buffer, 0, sizeof(tx_temp_buffer));
    rx_index = 0;
    frame_received = false;
}

bool RS485_IsFrameComplete(const uint8_t *buffer, uint16_t length)
{
    if (!buffer || length < 4) return false;

    uint16_t expected_length = Modbus_GetFrameLength(buffer, length);
    return (length >= expected_length && expected_length > 0);
}

// -------------------- UART Interrupt Callbacks --------------------

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &RS485_UART && current_mode == RS485_MODE_INTERRUPT) {
        last_byte_time = HAL_GetTick();
        rx_index++;

        // Check if we have enough data to determine frame length
        if (rx_index >= 2) {
            uint16_t expected_length = Modbus_GetFrameLength(rx_buffer, rx_index);
            if (expected_length > 0 && rx_index >= expected_length) {
                frame_received = true;
                return; // Frame complete
            }
        }

        // Continue receiving if buffer not full
        if (rx_index < RS485_MAX_BUFFER) {
            HAL_UART_Receive_IT(&RS485_UART, &rx_buffer[rx_index], 1);
        } else {
            // Buffer overflow - restart
            RS485_StartInterruptReception();
        }
    }
}



