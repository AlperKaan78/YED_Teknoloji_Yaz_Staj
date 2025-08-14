/*
 * RS485.c
 *
 *  Created on: Aug 6, 2025
 *      Author: AlperKaan
 *  RS485 with DE/RE control and Modbus T3.5 delay
 */

#include "RS485.h"
#include <string.h>

/* ======================= Module state ======================= */

static uint8_t rx_buffer[RS485_MAX_BUFFER];
static uint8_t tx_temp_buffer[RS485_MAX_BUFFER];

static volatile uint16_t rx_index = 0;
static volatile bool frame_received = false;
static volatile uint32_t last_byte_time = 0;

static uint8_t myDeviceAddress = 1;
static RS485_Mode_t current_mode = RS485_MODE_POLLING;

uint16_t ModbusRegisters[MODBUS_MAX_REGISTERS] = {0};

/* ======================= Private prototypes ======================= */

static RS485_Status_t RS485_ValidateParams(const uint8_t *data, uint16_t size);
static void RS485_StartInterruptReception(void);
static bool RS485_IsTimeout(uint32_t start_time, uint32_t timeout_ms);
static uint32_t RS485_T35_TimeoutMs(void);
static RS485_Status_t RS485_TransmitLowLevel(const uint8_t *data, uint16_t size, uint32_t timeout);

/* ======================= Public functions ======================= */

RS485_Status_t RS485_Init(void)
{
    if (HAL_UART_GetState(&RS485_UART) != HAL_UART_STATE_READY)
        return RS485_ERROR;

    RS485_ResetBuffers();
    frame_received = false;
    rx_index = 0;

    RS485_ClearErrors();

    return RS485_SetMode(RS485_MODE_POLLING);
}

RS485_Status_t RS485_SetMode(RS485_Mode_t mode)
{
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
    return RS485_TransmitLowLevel(test_msg, sizeof(test_msg), 100);
}

RS485_Status_t RS485_Transmit(const uint8_t *data, uint16_t size, uint32_t timeout)
{
    RS485_Status_t s = RS485_ValidateParams(data, size);
    if (s != RS485_OK) return s;

    if (HAL_UART_GetState(&RS485_UART) != HAL_UART_STATE_READY)
        return RS485_BUSY;

    return RS485_TransmitLowLevel(data, size, timeout);
}

RS485_Status_t RS485_TransmitWithChecksum(const uint8_t *data, uint16_t size, uint32_t timeout)
{
    RS485_Status_t s = RS485_ValidateParams(data, size);
    if (s != RS485_OK) return s;

    if (size + 1 > RS485_MAX_BUFFER)
        return RS485_BUFFER_OVERFLOW;

    memcpy(tx_temp_buffer, data, size);
    tx_temp_buffer[size] = RS485_CalculateChecksum(data, size);

    return RS485_TransmitLowLevel(tx_temp_buffer, size + 1, timeout);
}

RS485_Status_t RS485_TransmitWithRetry(const uint8_t *data, uint16_t size,
                                       uint8_t max_retries, uint32_t timeout)
{
    RS485_Status_t status = RS485_ValidateParams(data, size);
    if (status != RS485_OK) return status;
    if (max_retries == 0) return RS485_INVALID_PARAM;

    RS485_Status_t last_status = RS485_ERROR;
    for (uint8_t i = 0; i <= max_retries; ++i) {
        last_status = RS485_Transmit(data, size, timeout);
        if (last_status == RS485_OK) return RS485_OK;
        if (i < max_retries) {
            RS485_ClearErrors();
            HAL_Delay(10);
        }
    }
    return last_status;
}

RS485_Status_t RS485_TransmitWithAddress(uint8_t target_address, const uint8_t *data, uint16_t size, uint32_t timeout)
{
    RS485_Status_t s = RS485_ValidateParams(data, size);
    if (s != RS485_OK) return s;

    if (target_address == 0 || target_address > 247)
        return RS485_INVALID_PARAM;

    if (size + 1 > RS485_MAX_BUFFER)
        return RS485_BUFFER_OVERFLOW;

    tx_temp_buffer[0] = target_address;
    memcpy(&tx_temp_buffer[1], data, size);

    return RS485_TransmitLowLevel(tx_temp_buffer, size + 1, timeout);
}

/*
 * Polling receive with inter-char timeouts + T3.5 end-of-frame detection.
 * Returns RS485_OK with received_size if bytes were received.
 */
RS485_Status_t RS485_Receive(uint8_t *buffer, uint16_t buffer_size, uint16_t *received_size, uint32_t timeout)
{
    if (!buffer || !received_size || buffer_size == 0)
        return RS485_INVALID_PARAM;

    *received_size = 0;
    if (HAL_UART_GetState(&RS485_UART) != HAL_UART_STATE_READY)
        return RS485_BUSY;

    RS485_RX_ENABLE(); // Ensure in receive mode while waiting
    const uint32_t t35 = RS485_T35_TimeoutMs();
    const uint32_t start_ms = HAL_GetTick();
    uint32_t last_rx_ms = start_ms;
    uint16_t bytes_received = 0;

    while (!RS485_IsTimeout(start_ms, timeout)) {
        uint8_t byte;
        HAL_StatusTypeDef hs = HAL_UART_Receive(&RS485_UART, &byte, 1, RS485_INTER_CHAR_TIMEOUT_MS);

        if (hs == HAL_OK) {
            if (bytes_received >= buffer_size) {
                *received_size = bytes_received;
                return RS485_BUFFER_OVERFLOW;
            }
            buffer[bytes_received++] = byte;
            last_rx_ms = HAL_GetTick();
            continue;
        } else if (hs == HAL_TIMEOUT) {
            if (bytes_received > 0) {
                if ((HAL_GetTick() - last_rx_ms) >= t35) {
                    break; // end of frame
                }
            }
            // no data yet; continue until overall timeout
        } else {
            return RS485_ERROR;
        }
    }

    *received_size = bytes_received;
    if (bytes_received == 0) return RS485_TIMEOUT;
    return RS485_OK;
}

RS485_Status_t RS485_ReceiveWithAddressCheck(uint8_t *buffer, uint16_t buffer_size, uint16_t *received_size, uint32_t timeout)
{
    RS485_Status_t st = RS485_Receive(buffer, buffer_size, received_size, timeout);
    if (st != RS485_OK) return st;
    if (*received_size == 0) return RS485_ERROR;

    // Accept broadcast (0) or our address
    if (buffer[0] == myDeviceAddress || buffer[0] == 0) return RS485_OK;
    return RS485_ERROR;
}

RS485_Status_t RS485_TransmitReceive(const uint8_t *tx_data, uint16_t tx_size,
                                     uint8_t *rx_buffer, uint16_t rx_buffer_size,
                                     uint16_t *rx_received_size, uint32_t timeout)
{
    RS485_Status_t tx_status = RS485_Transmit(tx_data, tx_size, timeout);
    if (tx_status != RS485_OK) return tx_status;

    HAL_Delay(10); // small turnaround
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
    if (device_id == 0 || device_id > 247) return RS485_INVALID_PARAM;
    return RS485_TransmitWithAddress(device_id, data, size, timeout);
}

RS485_Status_t RS485_ClearErrors(void)
{
    __disable_irq();

    __HAL_UART_FLUSH_DRREGISTER(&RS485_UART);
    __HAL_UART_CLEAR_OREFLAG(&RS485_UART);
    __HAL_UART_CLEAR_NEFLAG(&RS485_UART);
    __HAL_UART_CLEAR_FEFLAG(&RS485_UART);
    __HAL_UART_CLEAR_PEFLAG(&RS485_UART);

    if (HAL_UART_GetState(&RS485_UART) != HAL_UART_STATE_READY) {
        HAL_UART_Abort(&RS485_UART);
    }

    __enable_irq();
    return RS485_OK;
}

RS485_Status_t RS485_SetDeviceAddress(uint8_t address)
{
    if (address == 0 || address > 247) return RS485_INVALID_PARAM;
    myDeviceAddress = address;
    return RS485_OK;
}

uint8_t RS485_GetDeviceAddress(void) { return myDeviceAddress; }

/* ======================= Private helpers ======================= */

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
    last_byte_time = HAL_GetTick();
    RS485_RX_ENABLE();
    HAL_UART_Receive_IT(&RS485_UART, &rx_buffer[0], 1);
}

static bool RS485_IsTimeout(uint32_t start_time, uint32_t timeout_ms)
{
    return (HAL_GetTick() - start_time) >= timeout_ms;
}

/*
 * Compute Modbus RTU T3.5 in milliseconds (rounded up).
 * Tchar = bits_per_char / baud (seconds)
 * T3.5 = 3.5 * Tchar
 * We return at least 1 ms (HAL tick granularity) but use min 2ms for safety.
 */
static uint32_t RS485_T35_TimeoutMs(void)
{
    uint32_t baud = RS485_UART.Init.BaudRate ? RS485_UART.Init.BaudRate : 9600;
    uint32_t data_bits = (RS485_UART.Init.WordLength == UART_WORDLENGTH_9B) ? 9u : 8u;
    uint32_t parity_bits = (RS485_UART.Init.Parity == UART_PARITY_NONE) ? 0u : 1u;
    uint32_t stop_bits = (RS485_UART.Init.StopBits == UART_STOPBITS_2) ? 2u : 1u;

    // bits per character = 1 start + data_bits + parity + stop_bits
    uint32_t bits_per_char = 1u + data_bits + parity_bits + stop_bits;

    // T3.5 (ms) = ceil(3500 * bits_per_char / baud)
    uint32_t t35_ms = (3500u * bits_per_char + baud - 1u) / baud;
    if (t35_ms < 2u) t35_ms = 2u; // minimum safety due to tick granularity
    return t35_ms;
}

/*
 * Low-level transmit: enable DE, transmit blocking, wait T3.5, return to RX.
 * Also restarts interrupt reception when in interrupt mode.
 */
static RS485_Status_t RS485_TransmitLowLevel(const uint8_t *data, uint16_t size, uint32_t timeout)
{
    RS485_Status_t st = RS485_ValidateParams(data, size);
    if (st != RS485_OK) return st;

    RS485_TX_ENABLE();

    HAL_StatusTypeDef hs = HAL_UART_Transmit(&RS485_UART, (uint8_t*)data, size, timeout);

    // Regardless of HAL result, we must wait T3.5 so last bits leave the line
    uint32_t t35 = RS485_T35_TimeoutMs();
    HAL_Delay(t35);

    RS485_RX_ENABLE();

    // If we're in interrupt mode, re-arm reception
    if (current_mode == RS485_MODE_INTERRUPT) {
        RS485_StartInterruptReception();
    }

    switch (hs) {
        case HAL_OK: return RS485_OK;
        case HAL_TIMEOUT: return RS485_TIMEOUT;
        case HAL_BUSY: return RS485_BUSY;
        default: return RS485_ERROR;
    }
}

/* ======================= Checksum / Modbus ======================= */

uint8_t RS485_CalculateChecksum(const uint8_t *data, uint16_t length)
{
    if (!data) return 0;
    uint8_t checksum = 0;
    for (uint16_t i = 0; i < length; ++i) checksum ^= data[i];
    return checksum;
}

bool RS485_VerifyChecksum(const uint8_t *data, uint16_t length)
{
    if (!data || length == 0) return false;
    uint8_t calc = RS485_CalculateChecksum(data, length - 1);
    return (calc == data[length - 1]);
}

uint16_t Modbus_CRC16(const uint8_t *data, uint16_t length)
{
    if (!data) return 0xFFFF;
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < length; ++i) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; ++j) {
            if (crc & 0x0001) crc = (crc >> 1) ^ 0xA001;
            else crc >>= 1;
        }
    }
    return crc;
}

bool Modbus_VerifyCRC(const uint8_t *frame, uint16_t length)
{
    if (!frame || length < 4) return false;
    uint16_t received_crc = (uint16_t)frame[length - 2] | ((uint16_t)frame[length - 1] << 8);
    uint16_t calc = Modbus_CRC16(frame, length - 2);
    return (received_crc == calc);
}

uint16_t Modbus_GetFrameLength(const uint8_t *frame, uint16_t max_length)
{
    if (!frame || max_length < 4) return 0;
    uint8_t function = frame[1];
    switch (function) {
        case MODBUS_READ_HOLDING_REGISTERS:
        case MODBUS_READ_INPUT_REGISTERS:
        case MODBUS_WRITE_SINGLE_REGISTER:
            return 8;
        case MODBUS_WRITE_MULTIPLE_REGISTERS:
            if (max_length >= 7) {
                uint8_t byte_count = frame[6];
                return (uint16_t)(9 + byte_count);
            }
            return 0;
        default:
            if (function & 0x80) return 5;
            return 8;
    }
}

void Modbus_SendException(uint8_t function, uint8_t exceptionCode)
{
    uint8_t frame[5];
    frame[0] = myDeviceAddress;
    frame[1] = function | 0x80;
    frame[2] = exceptionCode;
    uint16_t crc = Modbus_CRC16(frame, 3);
    frame[3] = (uint8_t)(crc & 0xFF);
    frame[4] = (uint8_t)((crc >> 8) & 0xFF);

    (void)RS485_TransmitLowLevel(frame, 5, 100);
}

RS485_Status_t Modbus_ProcessRequest(const uint8_t *frame, uint16_t length)
{
    if (!frame || length < 8) return RS485_INVALID_PARAM;

    if (frame[0] != myDeviceAddress && frame[0] != 0) return RS485_ERROR;
    if (!Modbus_VerifyCRC(frame, length)) return RS485_CRC_ERROR;

    uint8_t function = frame[1];
    uint8_t response[MODBUS_MAX_FRAME];
    uint16_t response_length = 0;

    switch (function) {
        case MODBUS_READ_HOLDING_REGISTERS: {
            uint16_t start_addr = ((uint16_t)frame[2] << 8) | frame[3];
            uint16_t reg_count = ((uint16_t)frame[4] << 8) | frame[5];

            if (reg_count == 0 || reg_count > 125 || (start_addr + reg_count) > MODBUS_MAX_REGISTERS) {
                Modbus_SendException(function, MODBUS_EXCEPTION_ILLEGAL_ADDRESS);
                return RS485_ERROR;
            }

            response[0] = myDeviceAddress;
            response[1] = function;
            response[2] = (uint8_t)(reg_count * 2);

            for (uint16_t i = 0; i < reg_count; ++i) {
                uint16_t v = ModbusRegisters[start_addr + i];
                response[3 + i*2] = (uint8_t)((v >> 8) & 0xFF);
                response[4 + i*2] = (uint8_t)(v & 0xFF);
            }

            response_length = (uint16_t)(3 + reg_count * 2);
            uint16_t crc = Modbus_CRC16(response, response_length);
            response[response_length] = (uint8_t)(crc & 0xFF);
            response[response_length + 1] = (uint8_t)((crc >> 8) & 0xFF);
            response_length += 2;

            (void)RS485_TransmitLowLevel(response, response_length, 100);
            break;
        }

        case MODBUS_WRITE_SINGLE_REGISTER: {
            uint16_t addr = ((uint16_t)frame[2] << 8) | frame[3];
            uint16_t value = ((uint16_t)frame[4] << 8) | frame[5];

            if (addr >= MODBUS_MAX_REGISTERS) {
                Modbus_SendException(function, MODBUS_EXCEPTION_ILLEGAL_ADDRESS);
                return RS485_ERROR;
            }

            ModbusRegisters[addr] = value;
            (void)RS485_TransmitLowLevel(frame, length, 100);
            break;
        }

        case MODBUS_WRITE_MULTIPLE_REGISTERS: {
            uint16_t start_addr = ((uint16_t)frame[2] << 8) | frame[3];
            uint16_t reg_count  = ((uint16_t)frame[4] << 8) | frame[5];
            uint8_t  byte_count = frame[6];

            if (reg_count == 0 || reg_count > 123 || (start_addr + reg_count) > MODBUS_MAX_REGISTERS || byte_count != reg_count * 2) {
                Modbus_SendException(function, MODBUS_EXCEPTION_ILLEGAL_ADDRESS);
                return RS485_ERROR;
            }

            for (uint16_t i = 0; i < reg_count; ++i) {
                uint16_t value = ((uint16_t)frame[7 + i*2] << 8) | frame[8 + i*2];
                ModbusRegisters[start_addr + i] = value;
            }

            response[0] = myDeviceAddress;
            response[1] = function;
            response[2] = (uint8_t)((start_addr >> 8) & 0xFF);
            response[3] = (uint8_t)(start_addr & 0xFF);
            response[4] = (uint8_t)((reg_count >> 8) & 0xFF);
            response[5] = (uint8_t)(reg_count & 0xFF);

            uint16_t crc = Modbus_CRC16(response, 6);
            response[6] = (uint8_t)(crc & 0xFF);
            response[7] = (uint8_t)((crc >> 8) & 0xFF);

            (void)RS485_TransmitLowLevel(response, 8, 100);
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
        const uint32_t t35 = RS485_T35_TimeoutMs();

        // If we have bytes but no frame_received set, check for silent gap
        if (!frame_received && rx_index > 0) {
            if ((HAL_GetTick() - last_byte_time) >= t35) {
                frame_received = true;
            }
        }

        if (frame_received) {
            uint16_t frame_length = Modbus_GetFrameLength(rx_buffer, rx_index);
            if (frame_length > 0 && rx_index >= frame_length) {
                (void)Modbus_ProcessRequest(rx_buffer, frame_length);
            }
            // prepare for next frame
            RS485_StartInterruptReception();
        }

    } else {
        uint16_t received_size = 0;
        RS485_Status_t status = RS485_ReceiveWithAddressCheck(rx_buffer, RS485_MAX_BUFFER, &received_size, RS485_FRAME_TIMEOUT_MS);
        if (status == RS485_OK && received_size > 0) {
            uint16_t frame_length = Modbus_GetFrameLength(rx_buffer, received_size);
            if (frame_length > 0 && received_size >= frame_length) {
                (void)Modbus_ProcessRequest(rx_buffer, frame_length);
            }
        }
    }
}

/* ======================= Utilities ======================= */

void RS485_ResetBuffers(void)
{
    memset(rx_buffer, 0, sizeof(rx_buffer));
    memset(tx_temp_buffer, 0, sizeof(tx_temp_buffer));
    rx_index = 0;
    frame_received = false;
    last_byte_time = 0;
}

bool RS485_IsFrameComplete(const uint8_t *buffer, uint16_t length)
{
    if (!buffer || length < 4) return false;
    uint16_t expected = Modbus_GetFrameLength(buffer, length);
    return (expected > 0 && length >= expected);
}

/* ======================= HAL callbacks ======================= */

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &RS485_UART && current_mode == RS485_MODE_INTERRUPT) {
        last_byte_time = HAL_GetTick();

        // rx_index indicates where next byte will be stored
        // HAL was set to receive into rx_buffer[rx_index]
        // After this interrupt completes, the received byte is present at rx_buffer[rx_index]
        // Increment index to point at next free slot
        rx_index++;

        // If we've got 2 bytes, we can try to calculate expected frame length
        if (rx_index >= 2) {
            uint16_t expected = Modbus_GetFrameLength(rx_buffer, rx_index);
            if (expected > 0 && rx_index >= expected) {
                frame_received = true;
                return;
            }
        }

        // Continue reception if space available
        if (rx_index < RS485_MAX_BUFFER) {
            HAL_UART_Receive_IT(&RS485_UART, &rx_buffer[rx_index], 1);
        } else {
            // buffer full -> mark received and restart later
            frame_received = true;
        }
    }
}
