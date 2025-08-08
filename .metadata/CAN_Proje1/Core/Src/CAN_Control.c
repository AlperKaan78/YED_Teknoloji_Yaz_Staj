/*
 * CAN_Control.c
 *
 *  Created on: Aug 5, 2025
 *      Author: AlperKaan
 */

#include "CAN_Control.h"

// External CAN handle (main.c'den gelen)
extern CAN_HandleTypeDef hcan1;

// Timeout değeri (ms)
#define CAN_TIMEOUT_MS 100


/*
 * Parametre olarak girilen id değerinin boyutuna göre extended veya standart
 * olduğunu belirliyor ve TxHeader structı içerisindeki StdId ve ExtId
 * değişkenlerini buna göre belirleniyor.
 *
 * */
CAN_Status_t CAN_Transmit(uint32_t id, uint8_t* data)
{
    CAN_TxHeaderTypeDef TxHeader;
    uint32_t TxMailbox;
    HAL_StatusTypeDef hal_status;
    uint32_t start_time;

    // Parametre kontrolü
    if (data == NULL) {
        return CAN_ERROR;
    }

    if (id <= 0x7FF) {
        // Standard ID
        TxHeader.StdId = id;
        TxHeader.ExtId = 0;
        TxHeader.IDE = CAN_ID_STD;
    }
    else {
        // Extended ID
        TxHeader.StdId = 0;
        TxHeader.ExtId = id;
        TxHeader.IDE = CAN_ID_EXT;
    }

    TxHeader.RTR = CAN_RTR_DATA;
    TxHeader.DLC = 8;
    TxHeader.TransmitGlobalTime = DISABLE;

    // Mesajı gönder
    hal_status = HAL_CAN_AddTxMessage(&hcan1, &TxHeader, data, &TxMailbox);

    if (hal_status != HAL_OK){
        return CAN_ERROR;
    }

    // Gönderim tamamlanana kadar bekle (timeout ile)
    start_time = HAL_GetTick();
    while (HAL_CAN_IsTxMessagePending(&hcan1, TxMailbox)) {
        if ((HAL_GetTick() - start_time) > CAN_TIMEOUT_MS) {
            return CAN_TIMEOUT;
        }
    }

    return CAN_OK;
}

/*
 * Bu fonksiyon data uzunluğu olarak 8 bytetan farklı uzunlukta bir data
 * gönderileceği zaman kullanılmaktadır.
 * */
CAN_Status_t CAN_TransmitExtended(uint32_t id, uint8_t* data, uint8_t length)
{
    CAN_TxHeaderTypeDef TxHeader;
    uint32_t TxMailbox;
    HAL_StatusTypeDef hal_status;
    uint32_t start_time;

    // Parametre kontrolü
    if (data == NULL || length > 8) {
        return CAN_ERROR;
    }

    // TX Header yapılandırması
    TxHeader.StdId = 0;
    TxHeader.ExtId = id;
    TxHeader.RTR = CAN_RTR_DATA;
    TxHeader.IDE = CAN_ID_EXT;
    TxHeader.DLC = length;
    TxHeader.TransmitGlobalTime = DISABLE;

    // Mesajı gönder
    hal_status = HAL_CAN_AddTxMessage(&hcan1, &TxHeader, data, &TxMailbox);

    if (hal_status != HAL_OK) {
        return CAN_ERROR;
    }

    // Gönderim tamamlanana kadar bekle
    start_time = HAL_GetTick();
    while (HAL_CAN_IsTxMessagePending(&hcan1, TxMailbox)) {
        if ((HAL_GetTick() - start_time) > CAN_TIMEOUT_MS) {
            return CAN_TIMEOUT;
        }
    }

    return CAN_OK;
}


CAN_Status_t CAN_TransmitMessage(CAN_Message_t* message)
{
    CAN_TxHeaderTypeDef TxHeader;
    uint32_t TxMailbox;
    HAL_StatusTypeDef hal_status;
    uint32_t start_time;

    // Parametre kontrolü
    if (message == NULL || message->length > 8) {
        return CAN_ERROR;
    }

    // TX Header yapılandırması
    if (message->is_extended) {
        TxHeader.StdId = 0;
        TxHeader.ExtId = message->id;
        TxHeader.IDE = CAN_ID_EXT;
    } else {
        TxHeader.StdId = message->id;
        TxHeader.ExtId = 0;
        TxHeader.IDE = CAN_ID_STD;
    }

    TxHeader.RTR = CAN_RTR_DATA;
    TxHeader.DLC = message->length;
    TxHeader.TransmitGlobalTime = DISABLE;

    // Mesajı gönder
    hal_status = HAL_CAN_AddTxMessage(&hcan1, &TxHeader, message->data, &TxMailbox);

    if (hal_status != HAL_OK) {
        return CAN_ERROR;
    }

    // Gönderim tamamlanana kadar bekle
    start_time = HAL_GetTick();
    while (HAL_CAN_IsTxMessagePending(&hcan1, TxMailbox)) {
        if ((HAL_GetTick() - start_time) > CAN_TIMEOUT_MS) {
            return CAN_TIMEOUT;
        }
    }

    return CAN_OK;
}


void CAN_Init_Custom(void)
{
    // CAN filter yapılandırması (tüm mesajları kabul et)
    CAN_FilterTypeDef canfilterconfig;

    canfilterconfig.FilterActivation = CAN_FILTER_ENABLE;
    canfilterconfig.FilterBank = 18;  // STM32F4 için filter bank
    canfilterconfig.FilterFIFOAssignment = CAN_RX_FIFO0;
    canfilterconfig.FilterIdHigh = 0x0000;
    canfilterconfig.FilterIdLow = 0x0000;
    canfilterconfig.FilterMaskIdHigh = 0x0000;
    canfilterconfig.FilterMaskIdLow = 0x0000;
    canfilterconfig.FilterMode = CAN_FILTERMODE_IDMASK;
    canfilterconfig.FilterScale = CAN_FILTERSCALE_32BIT;

    // Filter'ı yapılandır
    if (HAL_CAN_ConfigFilter(&hcan1, &canfilterconfig) != HAL_OK) {
        Error_Handler();
    }

    // CAN'ı başlat
    if (HAL_CAN_Start(&hcan1) != HAL_OK) {
        Error_Handler();
    }

    // RX interrupt'ını aktifleştir (opsiyonel)
    if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) {
        Error_Handler();
    }
}


