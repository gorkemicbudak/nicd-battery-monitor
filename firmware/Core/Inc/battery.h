/*
 * battery.h
 *
 *  Created on: 2 Kasım 2026
 *      Author: Görkem İÇBUDAK
 */

#ifndef INC_BATTERY_H_
#define INC_BATTERY_H_

#include "main.h"

/*Ni-Cd Pil Durum Kodları */
typedef enum {
	BATTERY_STATUS_NO_CELL = 0, /* < 0.30 V : Hücre takılı değil (Açık Devre) */
	BATTERY_STATUS_CRITICAL_LOW, /* 0.30 - 1.00 V : Kritik düşük (Hücre ters dönme riski!) */
	BATTERY_STATUS_LOW, /* 1.00 - 1.15 V : Boş / Düşük şarj */
	BATTERY_STATUS_NORMAL, /* 1.15 - 1.45 V : Normal çalışma gerilimi */
	BATTERY_STATUS_CHARGED, /* 1.45 - 1.70 V : Dolu / Şarj sonu gerilimi */
	BATTERY_STATUS_OVERVOLTAGE, /* > 1.70 V : Aşırı gerilim hatası */
	BATTERY_STATUS_UNSTABLE, /* Ölçüm kararsız (Gevşek kablo/temassızlık) */
	BATTERY_STATUS_ADC_ERROR, /* ADC donanım hatası */
} BatteryStatus_t;

/* Ölçüm Sonuç Yapısı */
typedef struct {
	float vdda; /* VREFINT ile ölçülen gerçek MCU besleme gerilimi (V) */
	float voltage; /* Kalibre edilmiş hücre gerilimi (V) */
	uint8_t socPercent; /* Kaba doluluk tahmini (%0 - %100) */
	uint16_t rawAverage; /* 32 okumanın ham ADC ortalaması (0 - 4095) */
	uint16_t rawMin;  /* En düşük ham okuma */
	uint16_t rawMax; /* En yüksek ham okuma */
	BatteryStatus_t status; /* Değerlendirilmiş durum kodu */
} BatteryReading_t;

/* Fonksiyon Prototipleri */

void Battery_Init(void);
HAL_StatusTypeDef Battery_Read(BatteryReading_t *pReading);
uint8_t Battery_EstimateSOC(float voltage);
const char* Battery_StatusToString(BatteryStatus_t status);
void Battery_UpdateLED(BatteryStatus_t status);


#endif /* INC_BATTERY_H_ */
