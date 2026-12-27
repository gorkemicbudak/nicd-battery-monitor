/*
 * mq2.h
 * Created on: 2 Aralık 2026
 *      Author: Görkem İÇBUDAK
 * Ni-Cd İzleme Sistemi - MQ-2 Duman / Yanıcı Gaz Sürücüsü
 * PA1 (ADC1_IN1, SMOKE_ADC) üzerinden 47k/68k + 100nF bölücü ile okuma yapar.
 * NOT: MQ-2 sertifikalı yangın dedektörü değildir; gösterge/uyarı amaçlıdır.
 */

#ifndef INC_MQ2_H_
#define INC_MQ2_H_

#include "main.h"    /* HAL_StatusTypeDef ve STM32 HAL tanımları için */
#include <stdint.h>  /* uint16_t, uint32_t için */

/* MQ-2 Durum Kodları (Her durum ölçülen gerilim ve zamanlayıcıdan türetilir) */
typedef enum {
    MQ2_STATUS_NO_SENSOR = 0,   /* V_AO < 0.04 V: Kablo kopuk veya MQ-2 enerjisiz (68k pull-down) */
    MQ2_STATUS_WARMING_UP,      /* İlk 120 saniye: ısıtıcı kararlılığa ulaşıyor (alarm üretilmez) */
    MQ2_STATUS_NORMAL,          /* Temiz hava: Rs/R0 normal aralıkta */
    MQ2_STATUS_SMOKE_ALARM,     /* DUMAN / GAZ ALARMI: Rs/R0 < 0.60 eşiği aşıldı! */
    MQ2_STATUS_OUT_OF_RANGE,    /* V_AO ≥ 4.90 V: 5V kısa devre / aralık dışı okuma */
    MQ2_STATUS_UNSTABLE,        /* 32 örnekte aşırı dalgalanma (gevşek kablo / temassızlık) */
    MQ2_STATUS_ADC_ERROR        /* STM32 ADC1 donanım okuma hatası */
} Mq2Status_t;

/* Tek bir MQ-2 okumasının tüm sonuç yapısı */
typedef struct {
    float       pinVoltage;     /* PA1 pinindeki ham gerilim (0.0 .. 2.96 V) */
    float       aoVoltage;      /* Bölücü düzeltmeli gerçek MQ-2 AO çıkışı (0.0 .. 5.0 V) */
    float       rsKohm;         /* Sensörün anlık direnci Rs (kOhm) */
    float       r0Kohm;         /* Temiz hava referans direnci R0 (kOhm) */
    float       ratio;          /* Rs / R0 oranı (temiz hava ~1.0; duman artınca düşer) */
    uint16_t    warmupRemSec;   /* Isınma bitimine kalan süre (saniye; bitince 0) */
    uint16_t    rawAvg;         /* 32 ADC örneğinin ham ortalaması (0..4095) */
    uint16_t    rawSpread;      /* max - min gürültü yayılımı */
    Mq2Status_t status;         /* Değerlendirilmiş MQ-2 durum kodu */
} Mq2Reading_t;

/* Standart Modül Fonksiyon Prototipleri */
void              MQ2_Init(void);
HAL_StatusTypeDef MQ2_Read(Mq2Reading_t *pReading);
void              MQ2_SetR0(float r0Kohm);
const char*       MQ2_StatusToString(Mq2Status_t status);

#endif /* INC_MQ2_H_ */
