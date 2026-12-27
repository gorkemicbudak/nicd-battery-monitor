/*
 * adc_util.h
 * Created on: 2 Aralık 2026
 *      Author: Görkem İÇBUDAK
 * Ni-Cd İzleme Sistemi - Ortak STM32 Dahili ADC1 Yardımcısı
 * PA0 (Pil), PA1 (MQ-2 Duman) ve dahili VREFINT kanallarını tek merkezden,
 * kanal karışması olmadan ve bloklamadan (HAL_Delay'siz) okur.
 */

#ifndef INC_ADC_UTIL_H_
#define INC_ADC_UTIL_H_

#include "main.h"    /* HAL_StatusTypeDef ve STM32F411 HAL tipleri için */
#include <stdint.h>  /* uint16_t, uint32_t için */

/* Çoklu ADC örneklemesinin istatistik sonucu (gürültü/temassızlık tespiti için) */
typedef struct {
    uint16_t rawAvg;     /* Örneklerin ham ortalaması (0 .. 4095) */
    uint16_t rawMin;     /* En düşük ham okuma */
    uint16_t rawMax;     /* En yüksek ham okuma */
    uint16_t rawSpread;  /* rawMax - rawMin: yüksekse gevşek temas / aşırı parazit vardır */
} AdcStats_t;

/* Fonksiyon Prototipleri */
HAL_StatusTypeDef AdcUtil_ReadVDDA(float *pVdda);
HAL_StatusTypeDef AdcUtil_ReadChannel(uint32_t channel, uint16_t sampleCount, AdcStats_t *pStats);
float AdcUtil_RawToVoltage(uint16_t raw, float vdda);

#endif /* INC_ADC_UTIL_H_ */
