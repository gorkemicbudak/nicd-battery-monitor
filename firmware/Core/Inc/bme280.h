/*
 * bme280.h
 * Created on: 2 Aralık 2026
 *      Author: Görkem İÇBUDAK
 * Ni-Cd İzleme Sistemi - Bosch BME280 I2C Sürücüsü
 * Sıcaklık (°C), Bağıl Nem (%) ve Atmosfer Basıncı (hPa) ölçer.
 * I2C1 hattını (PB6/PB7, 400 kHz) ADS1115 modülleriyle paylaşır (adres 0x76/0x77).
 */

#ifndef INC_BME280_H_
#define INC_BME280_H_

#include "main.h"    /* HAL_StatusTypeDef ve STM32 HAL tanımları için */
#include <stdint.h>  /* uint8_t, uint16_t, int32_t tipleri için */
#include <stdbool.h> /* bool tipi için */

/* BME280 Ölçüm Durum Kodları (Sabit "NORMAL" yazmak yasak - her durum veriden türetilir) */
typedef enum {
    BME280_STATUS_OK = 0,       /* Sensör sağlıklı, tüm değerler fiziksel aralıkta */
    BME280_STATUS_NOT_FOUND,    /* I2C hattında 0x76 ve 0x77 adreslerinde cevap yok */
    BME280_STATUS_WRONG_CHIP,   /* 0x58 (BMP280 - nem yok!) veya bilinmeyen çip kimliği */
    BME280_STATUS_I2C_ERROR,    /* İletişim koptu / NACK / zaman aşımı */
    BME280_STATUS_BUSY,         /* İlk ölçüm henüz tamamlanmadı (bir sonraki saniye hazır) */
    BME280_STATUS_OUT_OF_RANGE, /* Fiziksel imkânsız değer (ör. T<-40, RH>100, P<300) */
    BME280_STATUS_UNSTABLE      /* 1 saniyede fiziksel olmayan ani sıçrama tespit edildi */
} Bme280Status_t;

/* Tek bir BME280 okumasının tüm sonuçlarını tutan yapı */
typedef struct {
    float          temperatureC; /* Kompanze edilmiş ortam sıcaklığı (°C) */
    float          humidityPct;  /* Kompanze edilmiş bağıl nem (%RH) */
    float          pressureHpa;  /* Kompanze edilmiş atmosfer basıncı (hPa = mbar) */
    uint8_t        chipId;       /* Okunan 0xD0 kimlik baytı (0x60 = BME280, 0x58 = BMP280) */
    uint8_t        i2cAddr7Bit;  /* Bulunan 7-bit I2C adresi (0x76 veya 0x77) */
    Bme280Status_t status;       /* Değerlendirilmiş sensör durum kodu */
} Bme280Reading_t;

/* Standart Modül Fonksiyon Prototipleri */
HAL_StatusTypeDef BME280_Init(void);
HAL_StatusTypeDef BME280_Read(Bme280Reading_t *pReading);
const char*       BME280_StatusToString(Bme280Status_t status);
uint8_t           BME280_GetDetectedAddress(void);
uint8_t           BME280_GetChipId(void);

#endif /* INC_BME280_H_ */
