/*
 * ads1115.h
 * Created on: 2 Aralık 2026
 *      Author: Görkem İÇBUDAK
 * Ni-Cd İzleme Sistemi - TI ADS1115 16-Bit I2C ADC Sürücüsü
 * Tek uçlu (Single-Ended), Single-Shot, PGA ±2.048 V (62.5 uV/LSB), 128 SPS (~7.8 ms).
 * Bloklama (HAL_Delay) yapmaz: Başlat -> OS Biti Hazır mı -> Oku akışıyla çalışır.
 */

#ifndef INC_ADS1115_H_
#define INC_ADS1115_H_

#include "main.h"    /* HAL_StatusTypeDef ve STM32 HAL tanımları için */
#include <stdint.h>  /* uint8_t, int16_t, uint16_t için */
#include <stdbool.h> /* bool tipi için */

/* 3 adet ADS1115 modülünün 7-bit I2C adresleri (ADDR pini bağlantısıyla seçilir) */
#define ADS1115_ADDR_MOD1   0x48U  /* Modül #1 (ADDR -> GND): Tap 1, 2, 3, 4 */
#define ADS1115_ADDR_MOD2   0x49U  /* Modül #2 (ADDR -> VDD): Tap 5, 6, 7, 8 */
#define ADS1115_ADDR_MOD3   0x4BU  /* Modül #3 (ADDR -> SCL): Tap 9, 10 + yedek */
/* Neden SCL (0x4B), SDA (0x4A) değil: TI SBAS444 Bölüm 7.5.1.1 önce GND, VDD ve SCL adreslerini önerir;
 * SDA adresi, SCL düştükten sonra SDA'nın en az 100 ns düşük tutulmasını ister. */

/* PGA ±2.048 V aralığında 1 LSB = 2.048 V / 32768 = 62.5 uV (0.0625 mV) */
#define ADS1115_LSB_2048_V  (2.048f / 32768.0f)

/* ADS1115 Durum Kodları */
typedef enum {
    ADS1115_STATUS_OK = 0,         /* Dönüşüm geçerli ve PGA aralığında */
    ADS1115_STATUS_NOT_FOUND,      /* Modül I2C hattında yanıt vermiyor */
    ADS1115_STATUS_I2C_ERROR,      /* 3 denemede de I2C okuma/yazma başarısız */
    ADS1115_STATUS_BUSY,           /* Dönüşüm (~7.8 ms) hâlâ devam ediyor */
    ADS1115_STATUS_SATURATED,      /* Giriş >= 2.048 V: PGA doyuma ulaştı (bölücü kontrol!) */
    ADS1115_STATUS_TIMEOUT         /* Dönüşüm beklenen sürede (30 ms) tamamlanmadı */
} Ads1115Status_t;

/* Standart Donanım Fonksiyon Prototipleri */
bool              ADS1115_IsDeviceReady(uint8_t addr7);
HAL_StatusTypeDef ADS1115_StartSingleShot(uint8_t addr7, uint8_t channel);
HAL_StatusTypeDef ADS1115_IsConversionReady(uint8_t addr7, bool *pReady);
HAL_StatusTypeDef ADS1115_ReadConversion(uint8_t addr7, int16_t *pRaw, float *pVolts);
const char*       ADS1115_StatusToString(Ads1115Status_t status);

#endif /* INC_ADS1115_H_ */
