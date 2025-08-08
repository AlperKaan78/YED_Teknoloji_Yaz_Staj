/*
 * CAN_Control.h
 *
 *  Created on: Aug 5, 2025
 *      Author: AlperKaan
 */

#ifndef CAN_CONTROL_H
#define CAN_CONTROL_H

#include "main.h"
#include <stdbool.h>

// CAN durum enum'u
typedef enum {
    CAN_OK = 0,
    CAN_ERROR,
    CAN_BUSY,
    CAN_TIMEOUT
} CAN_Status_t;

typedef struct {
    uint32_t id;
    uint8_t data[8];
    uint8_t length;
    bool is_extended;
} CAN_Message_t;

typedef struct {
    uint8_t Byte0;
    uint8_t Byte1;
    uint8_t Byte2;
    uint8_t Byte3;
    uint8_t Byte4;
    uint8_t Byte5;
    uint8_t Byte6;
    uint8_t Byte7;
} CAN_Param_t;

CAN_Status_t CAN_Transmit(uint32_t id, uint8_t* data);
CAN_Status_t CAN_TransmitExtended(uint32_t id, uint8_t* data, uint8_t length);
CAN_Status_t CAN_TransmitMessage(CAN_Message_t* message);
void CAN_Init_Custom(void);

#endif /* CAN_CONTROL_H */
