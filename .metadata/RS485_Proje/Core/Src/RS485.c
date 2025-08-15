/*
 * RS485.c
 *
 *  Created on: Aug 6, 2025
 *      Author: AlperKaan
 */


#include "RS485.h"

uint8_t rx_buffer[256];
uint8_t myDeviceAddress = 0;
volatile uint16_t RS485_ReceivedLength = 0;

/*
 * @author: Alper Kaan Güler
 *
 * @date: 08.08.2025
 *
 * @description: RTS için ayarlanmış olan GPIO pinini Transmit işlemi için enable eder.
 *
 * @param buffer: void
 *
 * @return: void
 */

static void RS485_EnableTransmit(void)
{
    HAL_GPIO_WritePin(RS485_RTS_GPIO_Port, RS485_RTS_Pin, GPIO_PIN_SET);
}

/*
 * @author: Alper Kaan Güler
 *
 * @date: 08.08.2025
 *
 * @description: RTS için ayarlanmış olan GPIO pinini Receive işlemi için enable eder.
 *
 * @param buffer: void
 *
 * @return: void
 */

static void RS485_EnableReceive(void)
{
    HAL_GPIO_WritePin(RS485_RTS_GPIO_Port, RS485_RTS_Pin, GPIO_PIN_RESET);
}

/*
 * @author: Alper Kaan Güler
 *
 * @date: 06.08.2025
 *
 * @description: HAL_UART_Receive_IT() fonksiyonunun burda kullanılmasının sebebi şudur:
 * 				RS485 initialize edildiğinde receiver açılır ve ilk byteını bekler.
 * 				İlk byte gelir gelmez onu yakalamış olur böylelikle.
 * */
RS485_Status_t RS485_Init(void)
{
    if (HAL_UART_GetState(&RS485_UART) != HAL_UART_STATE_READY)
        return RS485_ERROR;

    RS485_EnableReceive();

    HAL_UART_Receive_IT(&RS485_UART, rx_buffer, 1);

    RS485_ClearErrors();
    return RS485_OK;
}

/*
 * @author: Alper Kaan Güler
 *
 * @date: 06.08.2025
 *
 * @description: 1 bytelık bir veri gönderip RS485'in doğru bir şekilde
 * 			     çalışıp çalışmadığına bakılır.
 * */

RS485_Status_t RS485_SelfTest(void)
{
    uint8_t test_msg[] = {0x55};
    if (HAL_UART_Transmit(&RS485_UART, test_msg, 1, 100) != HAL_OK)
        return RS485_ERROR;
    return RS485_OK;
}

/*
 * @author: Alper Kaan Güler
 *
 * @date: 06.08.2025
 *
 * @description: RS485 üzerinden veri gönderimi gerçekleştirir.
 *               Bu fonksiyon STM32 HAL kütüphanesini kullanarak
 *               UART üzerinden RS485 protokolü ile veri iletimi yapar.
 *               RTS (DE, RE) pin kontrolü HAL tarafından otomatik olarak yapılır.
 *
 * @param data: Gönderilecek veri bufferının pointer'ı
 * @param size: Gönderilecek veri boyutu (byte cinsinden)
 * @param timeout: Maksimum bekleme süresi (milisaniye cinsinden)
 *
 * */

RS485_Status_t RS485_Transmit(uint8_t *data, uint16_t size, uint32_t timeout)
{
    if (data == NULL || size == 0)
        return RS485_ERROR;

    if (HAL_UART_GetState(&RS485_UART) != HAL_UART_STATE_READY)
        return RS485_BUSY;

    RS485_EnableTransmit();

    HAL_StatusTypeDef hal_status = HAL_UART_Transmit(&RS485_UART, data, size, timeout);

    while(!__HAL_UART_GET_FLAG(&RS485_UART, UART_FLAG_TC));

    RS485_EnableReceive();

    switch (hal_status) {
        case HAL_OK:
            return RS485_OK;
        case HAL_TIMEOUT:
            return RS485_TIMEOUT;
        default:
            return RS485_ERROR;
    }
}

/*
 * @author: Alper Kaan Güler
 *
 * @date: 07.08.2025
 *
 * @description: RS485 üzerinden checksum ile birlikte veri gönderimi gerçekleştirir.
 *               Fonksiyon otomatik olarak gönderilecek verinin XOR checksum'ını hesaplayıp
 *               veri paketinin sonuna ekleyerek gönderir. Bu sayede alıcı taraf
 *               veri bütünlüğünü kontrol edebilir.
 *
 * @param data: Gönderilecek veri bufferının pointer'ı (checksum hariç)
 * @param size: Gönderilecek veri boyutu (byte cinsinden, checksum dahil değil)
 * @param timeout: Maksimum bekleme süresi (milisaniye cinsinden)
 *
 * @return: RS485_Status_t - İşlem durumu (RS485_OK, RS485_ERROR, RS485_TIMEOUT, RS485_BUSY)
 */

RS485_Status_t RS485_TransmitWithChecksum(uint8_t *data, uint16_t size, uint32_t timeout)
{
    if (data == NULL || size == 0)
        return RS485_ERROR;

    uint8_t data_with_checksum[size + 1];

    uint8_t checksum = RS485_CalculateChecksum(data, size);

    for (int i = 0; i < size; i++) {
    	data_with_checksum[i] = data[i];
	}

    data_with_checksum[size] = checksum;

    return RS485_Transmit(data_with_checksum, size + 1, timeout);
}

/*
 * @author: Alper Kaan Güler
 * @date: 07.08.2025
 * @description: RS485 üzerinden veri gönderimi gerçekleştirir ve başarısız olursa
 *               belirtilen maksimum deneme sayısı kadar yeniden gönderir.
 *               Bu fonksiyon gürültülü ortamlarda iletişim güvenilirliğini artırmak için kullanılır.
 *
 * @param data: Gönderilecek veri bufferının pointerı
 * @param size: Gönderilecek veri boyutu (byte)
 * @param max_retries: Maksimum yeniden deneme sayısı (0'dan büyük olmalı)
 * @param timeout: Her deneme için maksimum bekleme süresi (milisaniye)
 * @return: RS485_Status_t - İşlem durumu
 */

RS485_Status_t RS485_TransmitWithRetry(uint8_t *data, uint16_t size,
                                       uint8_t max_retries, uint32_t timeout)
{
    if (data == NULL || size == 0)
        return RS485_ERROR;

    RS485_Status_t status;

    uint8_t retry_count = 0;

    while(retry_count <= max_retries)
    {
    	status = RS485_Transmit(data, size, timeout);

    	if(status == RS485_OK)
    		return status;
    	retry_count++;

    	if(retry_count > max_retries)
    		return status;

    	HAL_Delay(10);

    	RS485_ClearErrors();
    }
    return RS485_ERROR;
}

/*
 * @author: Alper Kaan Güler
 *
 * @date: 07.08.2025
 *
 * @description: Verilen veri dizisinin XOR checksum değerini hesaplar.
 *               XOR checksum, veri bütünlüğü kontrolü için kullanılan basit
 *               ancak etkili bir yöntemdir. Tüm bytelar birbiri ile XOR işlemine tabi tutulur.
 *
 * @param data: Checksum hesaplanacak veri bufferının pointerı
 * @param length: Veri boyutu (byte)
 *
 * @return: uint8_t - Hesaplanan checksum değeri
 */

uint8_t RS485_CalculateChecksum(uint8_t *data, uint16_t length)
{
    uint8_t checksum = 0;

    for (uint16_t i = 0; i < length; i++)
        checksum ^= data[i];

    return checksum;
}

/*
 * @author: Alper Kaan Güler
 *
 * @date: 07.08.2025
 *
 * @description: Gelen veri paketinin checksum doğruluğunu kontrol eder.
 *               Fonksiyon, paketin son byteını checksum olarak kabul eder ve
 *               önceki byteların checksumını hesaplayarak karşılaştırır.
 *               Veri bütünlüğü kontrolü için kullanılır.
 *
 * @param data: Kontrol edilecek veri paketi (checksum dahil)
 * @param length: Toplam paket boyutu (checksum dahil, byte cinsinden)
 *
 * @return: bool - true: Checksum doğru, false: Checksum hatalı veya geçersiz parametre
 */

bool RS485_VerifyChecksum(uint8_t *data, uint16_t length)
{
	if(data == NULL || length == 0)
		return false;

	uint8_t checksum = RS485_CalculateChecksum(data, length - 1);


	return checksum == data[length-1];
}

/*
 * @author: Alper Kaan Güler
 *
 * @date: 07.08.2025
 *
 * @description: RS485 üzerinden veri alımı gerçekleştirir.
 *               Bu fonksiyon STM32 HAL kütüphanesini kullanarak
 *               UART üzerinden RS485 protokolü ile veri alımı yapar.
 *               Fonksiyon belirtilen süre boyunca veri gelişini bekler.
 *
 * @param buffer: Alınacak verinin saklanacağı buffer pointerı
 * @param size: Alınacak maksimum veri boyutu (byte cinsinden)
 * @param timeout: Maksimum bekleme süresi (milisaniye cinsinden)
 *
 * @return: RS485_Status_t - İşlem durumu
 */

RS485_Status_t RS485_Receive(uint8_t *buffer, uint16_t size, uint32_t timeout)
{
	if (buffer == NULL || size == 0)
	    return RS485_ERROR;


	if (HAL_UART_GetState(&RS485_UART) != HAL_UART_STATE_READY)
	        return RS485_BUSY;

	RS485_EnableReceive();

    HAL_StatusTypeDef hal_status = HAL_UART_Receive(&RS485_UART, buffer, size, timeout);

    switch (hal_status) {
        case HAL_OK:
        	RS485_ReceivedLength = size;
            return RS485_OK;
        case HAL_TIMEOUT:
        	RS485_ReceivedLength = 0;
            return RS485_TIMEOUT;
        default:
        	RS485_ReceivedLength = 0;
            return RS485_ERROR;
    }
}

uint16_t RS485_GetReceivedLength()
{
	return RS485_ReceivedLength;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == RS485_UART.Instance)
    {
    	MODBUS_RTU_ReceiveFrame_IT_Handler();

        RS485_Receive_IT(rx_buffer, RS485_RX_BUFFER_SIZE);
    }
}

RS485_Status_t RS485_Receive_IT(uint8_t *buffer, uint16_t size)
{
    if (buffer == NULL || size == 0)
        return RS485_ERROR;

    if (HAL_UART_GetState(&RS485_UART) != HAL_UART_STATE_READY)
        return RS485_BUSY;

    RS485_EnableReceive();

    if (HAL_UART_Receive_IT(&RS485_UART, buffer, size) == HAL_OK)
        return RS485_OK;
    else
        return RS485_ERROR;
}


/*
 * @author: Alper Kaan Güler
 *
 * @date: 07.08.2025
 *
 * @description: RS485 üzerinden veri gönderip ardından cevap alır.
 *               Master-Slave protokollerinde yaygın kullanılan bu fonksiyon
 *               önce komut gönderir sonra da otomatik olarak receive moduna geçerek
 *               cevap bekler. İki işlem arasında kısa bir bekleme süresi vardır.
 *
 * @param tx_data: Gönderilecek veri bufferının pointerı
 * @param tx_size: Gönderilecek veri boyutu (byte)
 * @param rx_buffer: Alınacak verinin saklanacağı buffer pointerı
 * @param rx_size: Alınacak maksimum veri boyutu (byte)
 * @param timeout: Her işlem için maksimum bekleme süresi (milisaniye)
 *
 * @return: RS485_Status_t - İşlem durumu (RS485_OK, RS485_ERROR, RS485_TIMEOUT, RS485_BUSY)
 */


RS485_Status_t RS485_TransmitReceive(uint8_t *tx_data, uint16_t tx_size,
                                     uint8_t *rx_buffer, uint16_t rx_size,
                                     uint32_t timeout)
{
	if(tx_data == NULL || rx_buffer == NULL || tx_size == 0 || rx_size == 0)
		return RS485_ERROR;

	RS485_Status_t tx_status = RS485_Transmit(tx_data, tx_size, timeout);
	if (tx_status != RS485_OK)
		return tx_status;

	HAL_Delay(10);

	RS485_Status_t rx_status = RS485_Receive(rx_buffer, rx_size, timeout);

	return rx_status;

}

/*
 * @author: Alper Kaan Güler
 *
 * @date: 07.08.2025
 *
 * @description: RS485 üzerinden checksum ile veri gönderip, alınan cevabın checksum'ını doğrular.
 *               Bu fonksiyon hem gönderilen verinin sonuna checksum ekler
 *               hem de alınan cevabın checksum doğruluğunu kontrol eder.
 *               Yüksek güvenilirlik gerektiren uygulamalar için idealdir.
 *
 * @param tx_data: Gönderilecek veri bufferının pointerı (checksum hariç)
 * @param tx_size: Gönderilecek veri boyutu (byte cinsinden, checksum dahil değil)
 * @param rx_buffer: Alınacak verinin saklanacağı buffer pointerı
 * @param rx_size: Alınacak maksimum veri boyutu (checksum dahil ve byte)
 * @param timeout: Her işlem için maksimum bekleme süresi (milisaniye )
 *
 * @return: RS485_Status_t - İşlem durumu
 */

RS485_Status_t RS485_TransmitReceiveWithChecksum(uint8_t *tx_data, uint16_t tx_size,
                                                 uint8_t *rx_buffer, uint16_t rx_size,
                                                 uint32_t timeout)
{
    if (tx_data == NULL || tx_size == 0 || rx_buffer == NULL || rx_size == 0)
        return RS485_ERROR;

    RS485_Status_t tx_status = RS485_TransmitWithChecksum(tx_data, tx_size, timeout);
    if (tx_status != RS485_OK)
        return tx_status;

    HAL_Delay(10);

    RS485_Status_t rx_status = RS485_Receive(rx_buffer, rx_size, timeout);
    if (rx_status != RS485_OK)
        return rx_status;

    if (!RS485_VerifyChecksum(rx_buffer, rx_size)) {
        return RS485_ERROR;
    }

    return RS485_OK;
}

/*
 * @author: Alper Kaan Güler
 *
 * @date: 07.08.2025
 *
 * @description: RS485/UART haberleşmesinde oluşan hata durumlarını temizler ve sistemi sıfırlar.
 *               Bu fonksiyon özellikle aşağıdaki durumlarda kritik öneme sahiptir:
 *               - Overrun Error (ORE): Gelen veri okunmadan yeni veri geldiğinde
 *               - Noise Error (NE): Hat üzerindeki elektriksel gürültü nedeniyle
 *               - Framing Error (FE): Start/stop bit hatalarında
 *               - Parity Error (PE): Parite bit kontrolü başarısızlığında
 *               Fonksiyon, UART'ı temiz bir duruma getirir ve yeni haberleşmeye hazırlar.
 *               Endüstriyel ortamlarda düzenli kullanılması tavsiye edilir.
 *
 * @return: RS485_Status_t - İşlem durumu
 */

RS485_Status_t RS485_ClearErrors(void)
{
    __HAL_UART_FLUSH_DRREGISTER(&RS485_UART);

    __HAL_UART_CLEAR_OREFLAG(&RS485_UART);
    __HAL_UART_CLEAR_NEFLAG(&RS485_UART);
    __HAL_UART_CLEAR_FEFLAG(&RS485_UART);
    __HAL_UART_CLEAR_PEFLAG(&RS485_UART);

    if(HAL_UART_GetState(&RS485_UART) != HAL_UART_STATE_READY)
        HAL_UART_Abort(&RS485_UART);
    return RS485_OK;
}

/*
 * @author: Alper Kaan Güler
 * @date: 07.08.2025
 * @description: RS485 ağında cihazın benzersiz adresini ayarlar.
 *               Adres genellikle 1-247 arasında olmalıdır (Modbus RTU standardı).
 *               Bu fonksiyon geçersiz adresleri reddeder.
 * @param address: Cihaz adresi (1-247 arası)
 * @return: RS485_Status_t - İşlem durumu
 */

RS485_Status_t RS485_SetDeviceAddress(uint8_t address)
{
    if (address > 247)
    {
        return RS485_ERROR;
    }
    myDeviceAddress = address;
    return RS485_OK;
}

/*
 * @author: Alper Kaan Güler
 * @date: 07.08.2025
 * @description: Bu fonksiyon istenen hedef adresi gönderilecek verinin ilk
 * 				 byteında saklar. Receive fonksiyonu ile alındığında bu
 * 				 adresin okunabilmesini sağlar.
 *
 * @param target_address: Hedef adresi
 * @param tx_data: Gönderilecek veri bufferının pointerı
 * @param tx_size: Gönderilecek veri boyutu (byte)
 * @param timeout: Her işlem için maksimum bekleme süresi (milisaniye)
 *
 * @return: RS485_Status_t - İşlem durumu
 */

RS485_Status_t RS485_TransmitWithAddress(uint8_t target_address, uint8_t *data, uint16_t size, uint32_t timeout)
{
	if(data == NULL || size == 0)
		return RS485_ERROR;
	if(target_address > 247)
		return RS485_ERROR;

	uint8_t txBuffer[size + 1];

	txBuffer[0] = target_address;

	for (int i = 0; i<size; i++) {
		txBuffer[i+1] = data[i];
	}

	return RS485_Transmit(txBuffer, size + 1, timeout);
}

/*
 * @author: Alper Kaan Güler
 *
 * @date: 07.08.2025
 *
 * @description: RS485 üzerinden veri alımı gerçekleştirir ve adres kontrolü yapar.
 *               Gelen veri paketinin ilk baytını kontrol ederek mesajın bu cihaza
 *               yönelik olup olmadığını veya broadcast mesajı olup olmadığını doğrular.
 *
 * @param buffer: Alınacak verinin saklanacağı buffer pointerı
 * @param size: Alınacak maksimum veri boyutu (adres dahil)
 * @param timeout: Maksimum bekleme süresi (milisaniye)
 *
 * @return: RS485_Status_t - İşlem durumu
 */

RS485_Status_t RS485_ReceiveWithAddressCheck(uint8_t *buffer, uint16_t size, uint32_t timeout)
{
    if (buffer == NULL || size <= 0)
    {
        return RS485_ERROR;
    }

    if (HAL_UART_GetState(&RS485_UART) != HAL_UART_STATE_READY)
    {
        return RS485_BUSY;
    }

    HAL_StatusTypeDef hal_status = HAL_UART_Receive(&RS485_UART, buffer, size, timeout);

    if (hal_status == HAL_OK)
    {
        if (buffer[0] == myDeviceAddress || buffer[0] == RS485_BROADCAST_ADDRESS)
        {
            return RS485_OK;
        }
        else
        {
            return RS485_ERROR;
        }
    }
    else if (hal_status == HAL_TIMEOUT)
    {
        return RS485_TIMEOUT;
    }
    else
    {
        return RS485_ERROR;
    }
}










