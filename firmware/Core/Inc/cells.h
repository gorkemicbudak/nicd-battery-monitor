/*
 * cells.h
 * Created on: 2 Aralık 2026
 *      Author: Görkem İÇBUDAK
 * Ni-Cd İzleme Sistemi - 1S..10S Çok Hücreli Ölçüm ve Kalibrasyon
 * 3x ADS1115 (0x48, 0x49, 0x4B) üzerinde bloklamayan tap taraması yapar;
 * bölücü düzeltmesi + 2 nokta kalibrasyon + tap farkı + dengesizlik (max - min) hesaplar.
 */

#ifndef INC_CELLS_H_
#define INC_CELLS_H_

#include "main.h"    /* HAL tipleri için */
#include <stdint.h>  /* uint8_t, int16_t, int32_t için */
#include <stdbool.h> /* bool tipi için */

#define CELLS_MAX_COUNT          10U   /* Maksimum seri hücre sayısı (10S) */
#define CELLS_ADS_MODULE_COUNT   3U    /* Maksimum ADS1115 modül sayısı (#1, #2, #3) */

/* Her bir hücrenin ayrı ayrı durum kodu */
typedef enum {
    CELL_STATUS_NORMAL = 0,       /* 1.15 - 1.45 V: sağlıklı çalışma aralığı */
    CELL_STATUS_CHARGED,          /* 1.45 - 1.70 V: dolu / şarj sonu ( >1.60 V yüksek uyarısı) */
    CELL_STATUS_LOW,              /* 1.00 - 1.15 V: düşük şarj */
    CELL_STATUS_CRITICAL_LOW,     /* 0.30 - 1.00 V: kritik düşük (ters kutuplanma riski!) */
    CELL_STATUS_OVERVOLTAGE,      /* > 1.70 V: aşırı gerilim / aralık dışı */
    CELL_STATUS_NO_CELL,          /* < 0.30 V: hücre yok veya tap kablosu kopuk */
    CELL_STATUS_TAP_ERROR,        /* ADS1115 PGA doyumu (>2.048 V) veya dönüşüm zaman aşımı */
    CELL_STATUS_I2C_ERROR         /* İlgili ADS1115 modülüne I2C üzerinden ulaşılamıyor */
} CellStatus_t;

/* Tüm paketin (1S..10S) son tarama sonuç yapısı */
typedef struct {
    uint8_t      activeCount;                   /* Yapılandırılmış hücre sayısı (1..10) */
    float        tapVolt[CELLS_MAX_COUNT];      /* Kalibre edilmiş ham tap gerilimleri (V, GND'ye göre) */
    bool         tapValid[CELLS_MAX_COUNT];     /* true = tap ölçümü güvenilir */

    float        cellVolt[CELLS_MAX_COUNT];     /* Hesaplanan hücre gerilimleri: Tap[i] - Tap[i-1] (V) */
    int16_t      cellMv[CELLS_MAX_COUNT];       /* Milivolt cinsinden hücre gerilimi (telemetri için) */
    bool         cellValid[CELLS_MAX_COUNT];    /* true = geçerli gerilim; false = boş sütun basılır */
    CellStatus_t cellStatus[CELLS_MAX_COUNT];   /* Her hücrenin ayrı değerlendirilmiş durumu */

    int32_t      packMv;                        /* Paket toplam gerilimi (mV) */
    bool         packValid;                     /* Tüm aktif hücreler geçerliyse true */

    int16_t      minCellMv;                     /* En düşük hücre (mV) */
    int16_t      maxCellMv;                     /* En yüksek hücre (mV) */
    uint8_t      minCellIdx;                    /* En düşük hücre numarası (1..10) */
    uint8_t      maxCellIdx;                    /* En yüksek hücre numarası (1..10) */
    int16_t      imbalanceMv;                   /* maxCellMv - minCellMv (dengesizlik, mV) */
    bool         imbalanceAlarm;                /* true = dengesizlik > 50 mV */

    bool         moduleOk[CELLS_ADS_MODULE_COUNT]; /* 0x48, 0x49, 0x4B modüllerinin I2C sağlığı */
    bool         anyAdsError;                   /* Gerekli ADS1115 modüllerinden en az biri hatalı mı? */
    bool         anyCellFault;                  /* En az bir hücre yok / arızalı / aşırı mı? */
    bool         anyCellLow;                    /* En az bir hücre < 1.00 V mu? */
    bool         anyCellHigh;                   /* En az bir hücre > 1.60 V mu? */
    bool         scanComplete;                  /* En az bir tam tarama tamamlandı mı? */
} CellsReading_t;

/* Modül Fonksiyon Prototipleri */
void        Cells_Init(uint8_t activeCells);
void        Cells_SetActiveCount(uint8_t activeCells);
uint8_t     Cells_GetActiveCount(void);
bool        Cells_IsPrimaryAdsPresent(void);
void        Cells_StartScan(void);
void        Cells_Task(void);
bool        Cells_IsScanBusy(void);
void        Cells_GetReading(CellsReading_t *pOut);
const char* Cells_StatusToString(CellStatus_t status);

#endif /* INC_CELLS_H_ */
