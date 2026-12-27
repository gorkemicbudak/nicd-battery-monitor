/*
 * cells.c
 * Created on: 2 Aralık 2026
 *      Author: Görkem İÇBUDAK
 * 1S..10S Ni-Cd gerilim bölücü, 2 nokta kalibrasyon ve bloklamayan ADS1115 tarama motoru.
 * 600'lü %1 metal film direnç kiti (R_alt = 20 kOhm) değerleriyle birebir uyumludur.
 */

#include "cells.h"
#include "ads1115.h"  /* ADS1115 donanım sürücüsü */
#include <string.h>   /* memset, memcpy için */

/* Zamanlama ve eşik sabitleri */
#define CELLS_MIN_CONV_WAIT_MS   8U     /* 128 SPS dönüşüm ~7.8 ms sürer -> 8 ms dolmadan I2C yorma */
#define CELLS_CONV_TIMEOUT_MS    35U    /* 35 ms'de OS biti dönmezse zaman aşımı say */
#define CELLS_RAW_SAT_HIGH       32760  /* >= 2.0475 V -> PGA doyuma ulaştı (bölücü kontrol!) */
#define CELLS_RAW_NEG_LIMIT      (-200) /* < -12.5 mV -> ters kutup veya arıza */
#define CELLS_TAP_OPEN_MIN_V     0.25f  /* < 0.25 V -> 20k/100k alt direnç pini 0V'a çekmiş = tap kablosu kopuk! */
#define CELLS_TAP_ORDER_TOL_V    0.08f  /* Üst tap, bir alt geçerli tap'tan anlamlı düşük olamaz (ters kablo koruması) */
#define CELLS_IMBALANCE_LIMIT_MV 50     /* > 50 mV fark -> hücre dengesizliği bayrağı (Bit 8) */

/* Her tap kanalının donanım haritası (hangi ADS1115, hangi AIN kanalı, hangi bölücü oranı) */
typedef struct {
    uint8_t addr7;        /* 7-bit ADS1115 adresi (0x48, 0x49 veya 0x4B) */
    uint8_t channel;      /* ADS1115 kanalı (0=AIN0 .. 3=AIN3) */
    uint8_t moduleIdx;    /* Modül indeksi (0=#1, 1=#2, 2=#3) */
    float   dividerGain;  /* Teorik gerilim bölücü çarpanı: (R_üst + R_alt) / R_alt */
} TapHwMap_t;

/* Kanal başına 2 nokta yazılım kalibrasyonu: V_gercek = (V_olculen * gain) + offset
 * Multimetre kalibrasyonunda sadece bu tabloyu güncelleyeceğiz! */
typedef struct {
    float gain;           /* Eğim düzeltmesi (varsayılan 1.0000f = düzeltmesiz) */
    float offset;         /* Kayma düzeltmesi (V, varsayılan 0.0000f) */
} TapCal_t;

/* Sabit donanım haritası (plaketteki bölücü dirençleriyle birebir aynı) */
static const TapHwMap_t s_tapMap[CELLS_MAX_COUNT] = {
    { ADS1115_ADDR_MOD1, 0U, 0U,  1.0100f }, /* Tap 1:   1k / 100k -> 1.01x */
    { ADS1115_ADDR_MOD1, 1U, 0U,  2.0000f }, /* Tap 2:  20k /  20k -> 2.00x */
    { ADS1115_ADDR_MOD1, 2U, 0U,  3.3500f }, /* Tap 3:  47k /  20k -> 3.35x */
    { ADS1115_ADDR_MOD1, 3U, 0U,  4.4000f }, /* Tap 4:  68k /  20k -> 4.40x */
    { ADS1115_ADDR_MOD2, 0U, 1U,  6.0000f }, /* Tap 5: 100k /  20k -> 6.00x */
    { ADS1115_ADDR_MOD2, 1U, 1U, 12.0000f }, /* Tap 6: 220k /  20k -> 12.00x */
    { ADS1115_ADDR_MOD2, 2U, 1U, 12.0000f }, /* Tap 7: 220k /  20k -> 12.00x */
    { ADS1115_ADDR_MOD2, 3U, 1U, 12.0000f }, /* Tap 8: 220k /  20k -> 12.00x */
    { ADS1115_ADDR_MOD3, 0U, 2U, 12.0000f }, /* Tap 9: 220k /  20k -> 12.00x */
    { ADS1115_ADDR_MOD3, 1U, 2U, 12.0000f }  /* Tap 10: 220k / 20k -> 12.00x */
};

/* Kanal başına 2 nokta kalibrasyon katsayıları (başlangıçta teorik 1.0, 0.0) */
static TapCal_t s_tapCal[CELLS_MAX_COUNT] = {
    { 1.0000f, 0.0000f }, /* Tap 1 */
    { 1.0000f, 0.0000f }, /* Tap 2 */
    { 1.0000f, 0.0000f }, /* Tap 3 */
    { 1.0000f, 0.0000f }, /* Tap 4 */
    { 1.0000f, 0.0000f }, /* Tap 5 */
    { 1.0000f, 0.0000f }, /* Tap 6 */
    { 1.0000f, 0.0000f }, /* Tap 7 */
    { 1.0000f, 0.0000f }, /* Tap 8 */
    { 1.0000f, 0.0000f }, /* Tap 9 */
    { 1.0000f, 0.0000f }  /* Tap 10 */
};

/* Bloklamayan tarama durum makinesi (FSM) durumları */
typedef enum {
    SCAN_STATE_IDLE = 0,     /* Tarama bekleniyor */
    SCAN_STATE_START_CH,     /* Sıradaki tap kanalında ADS1115 ölçümünü başlat */
    SCAN_STATE_WAIT_CONV     /* ~7.8 ms dönüşümün bitmesini bloklamadan bekle */
} ScanState_t;

/* Modül içi çalışma değişkenleri */
static uint8_t        s_activeCount  = 1U;
static ScanState_t    s_scanState    = SCAN_STATE_IDLE;
static uint8_t        s_curTap       = 0U;
static uint32_t       s_convStartMs  = 0U;
static CellsReading_t s_work;         /* Tarama sırasında geçici olarak doldurulan çalışma tamponu */
static CellsReading_t s_latest;       /* Son tamamlanan eksiksiz tarama (dışarıya bu verilir) */

/**
 * @brief  Tarama bitince tüm tap gerilimlerinden hücre gerilimlerini ve alarmları hesaplar.
 */
static void Cells_FinalizeScan(void)
{
    uint8_t n = s_work.activeCount;
    bool    allValid   = true;
    int32_t packSumMv  = 0;
    int16_t minMv      = 32767;
    int16_t maxMv      = -32768;
    uint8_t minIdx     = 0U;
    uint8_t maxIdx     = 0U;
    uint8_t validCount = 0U;

    s_work.anyCellFault   = false;
    s_work.anyCellLow     = false;
    s_work.anyCellHigh    = false;
    s_work.imbalanceAlarm = false;

    /* ÖN DOĞRULAMA: Seri pil paketinde her tap gerilimi >= 0.25 V olmalı ve yukarı doğru artmalıdır.
     * Eğer ara tap kablosu (ör. Tap 4) klemensinden çıkarsa 20k alt direnç pini 0.00 V'a çeker;
     * burada tapValid[i] = false yapılmazsa bir üst hücre (Tap 5 - 0V = 6.25 V) sahte AŞIRI GERİLİM üretir! */
    float lastValidTapV = 0.0f;
    for (uint8_t i = 0U; i < n; i++)
    {
        if (!s_work.tapValid[i]) continue;

        if (s_work.tapVolt[i] < CELLS_TAP_OPEN_MIN_V)
        {
            /* Tap kablosu açık devre (veya 1. hücre takılı değil) -> bu tap sınır olarak kullanılamaz */
            s_work.tapValid[i] = false;
        }
        else if (i > 0U && s_work.tapVolt[i] < (lastValidTapV - CELLS_TAP_ORDER_TOL_V))
        {
            /* Üst sıradaki tap, alt tap'tan daha düşük gerilimde -> klemens sırası karışmış / kısa devre! */
            s_work.tapValid[i] = false;
        }
        else
        {
            lastValidTapV = s_work.tapVolt[i];
        }
    }

    for (uint8_t i = 0U; i < n; i++)
    {
        uint8_t modIdx   = s_tapMap[i].moduleIdx;
        bool    prevOk   = (i == 0U) ? true : s_work.tapValid[i - 1U];
        bool    prevMod  = (i == 0U) ? true : s_work.moduleOk[s_tapMap[i - 1U].moduleIdx];

        /* Bu tap veya bir altındaki tap geçersizse bu hücreyi hesaplayamayız (sahte gerilim basmak yasak!) */
        if (!s_work.tapValid[i] || !prevOk)
        {
            s_work.cellValid[i]  = false;
            s_work.cellVolt[i]   = 0.0f;
            s_work.cellMv[i]     = 0;
            if (!s_work.moduleOk[modIdx] || !prevMod)
            {
                s_work.cellStatus[i] = CELL_STATUS_I2C_ERROR;
            }
            else if (s_work.tapValid[i] == false && s_work.tapVolt[i] < CELLS_TAP_OPEN_MIN_V && prevOk)
            {
                s_work.cellStatus[i] = CELL_STATUS_NO_CELL; /* Kendi üst tap kablosu kopuk / hücre yok */
            }
            else
            {
                s_work.cellStatus[i] = CELL_STATUS_TAP_ERROR; /* Alt tap kopuk veya PGA doyumu */
            }
            s_work.anyCellFault  = true;
            allValid             = false;
            continue;
        }

        /* Hücre gerilimi = Üst tap - Alt tap (1. hücre için alt tap = GND = 0.0 V) */
        float vCell = s_work.tapVolt[i] - ((i == 0U) ? 0.0f : s_work.tapVolt[i - 1U]);
        s_work.cellVolt[i] = vCell;

        /* < 0.30 V ise hücre takılı değil veya tap kablosu açık devre! */
        if (vCell < 0.30f)
        {
            s_work.cellValid[i]  = false;
            s_work.cellMv[i]     = 0;
            s_work.cellStatus[i] = CELL_STATUS_NO_CELL;
            s_work.anyCellFault  = true;
            allValid             = false;
            continue;
        }

        /* Fiziksel olarak geçerli hücre gerilimi -> milivolta yuvarla */
        int16_t mv = (int16_t)(vCell * 1000.0f + 0.5f);
        s_work.cellMv[i]    = mv;
        s_work.cellValid[i] = true;
        packSumMv          += (int32_t)mv;
        validCount++;

        /* En düşük ve en yüksek hücreyi takip et */
        if (mv < minMv) { minMv = mv; minIdx = (uint8_t)(i + 1U); }
        if (mv > maxMv) { maxMv = mv; maxIdx = (uint8_t)(i + 1U); }

        /* Ni-Cd gerilim bantlarına göre hücre durumunu belirle */
        if (vCell < 1.00f)
        {
            s_work.cellStatus[i] = CELL_STATUS_CRITICAL_LOW;
            s_work.anyCellLow    = true;
        }
        else if (vCell < 1.15f)
        {
            s_work.cellStatus[i] = CELL_STATUS_LOW;
        }
        else if (vCell <= 1.45f)
        {
            s_work.cellStatus[i] = CELL_STATUS_NORMAL;
        }
        else if (vCell <= 1.70f)
        {
            s_work.cellStatus[i] = CELL_STATUS_CHARGED;
            if (mv > 1600) s_work.anyCellHigh = true; /* > 1.60 V yüksek uyarısı (Bit 7) */
        }
        else
        {
            s_work.cellStatus[i] = CELL_STATUS_OVERVOLTAGE;
            s_work.anyCellHigh   = true;
            s_work.anyCellFault  = true;
        }
    }

    /* Paket toplamı yalnızca aktif hücrelerin tamamı sağlıklı okunduğunda geçerlidir */
    s_work.packValid = (allValid && validCount == n && n > 0U);
    s_work.packMv    = s_work.packValid ? packSumMv : 0;

    /* En az 2 geçerli hücre varsa dengesizlik (max - min) hesapla */
    if (validCount >= 2U)
    {
        s_work.minCellMv      = minMv;
        s_work.maxCellMv      = maxMv;
        s_work.minCellIdx     = minIdx;
        s_work.maxCellIdx     = maxIdx;
        s_work.imbalanceMv    = (int16_t)(maxMv - minMv);
        s_work.imbalanceAlarm = (s_work.imbalanceMv > CELLS_IMBALANCE_LIMIT_MV);
    }
    else if (validCount == 1U)
    {
        s_work.minCellMv      = minMv;
        s_work.maxCellMv      = maxMv;
        s_work.minCellIdx     = minIdx;
        s_work.maxCellIdx     = maxIdx;
        s_work.imbalanceMv    = 0;
        s_work.imbalanceAlarm = false;
    }

    s_work.scanComplete = true;

    /* Tamamlanan temiz sonucu dışarıdan okunan s_latest yapısına atomik biçimde kopyala */
    memcpy(&s_latest, &s_work, sizeof(CellsReading_t));
}

/**
 * @brief  Çok hücreli ölçüm motorunu belirtilen aktif hücre sayısıyla (1..10) başlatır.
 */
void Cells_Init(uint8_t activeCells)
{
    Cells_SetActiveCount(activeCells);
    memset(&s_work,   0, sizeof(s_work));
    memset(&s_latest, 0, sizeof(s_latest));
    s_latest.activeCount = s_activeCount;
    s_scanState          = SCAN_STATE_IDLE;
    s_curTap             = 0U;
}

void Cells_SetActiveCount(uint8_t activeCells)
{
    if (activeCells < 1U)              activeCells = 1U;
    if (activeCells > CELLS_MAX_COUNT) activeCells = CELLS_MAX_COUNT;
    s_activeCount = activeCells;
}

uint8_t Cells_GetActiveCount(void)
{
    return s_activeCount;
}

/**
 * @brief  Ana ADS1115 modülünün (0x48) I2C hattında bağlı olup olmadığını kontrol eder.
 *         Bağlı değilse main.c otomatik olarak dahili PA0 (1S) ölçümüne düşer.
 */
bool Cells_IsPrimaryAdsPresent(void)
{
    return ADS1115_IsDeviceReady(ADS1115_ADDR_MOD1);
}

/**
 * @brief  1S..10S bloklamayan yeni bir tarama turu başlatır (~90 ms içinde arka planda biter).
 */
void Cells_StartScan(void)
{
    if (s_scanState != SCAN_STATE_IDLE) return; /* Zaten tarama sürüyorsa yeniden başlatma */

    memset(&s_work, 0, sizeof(s_work));
    s_work.activeCount = s_activeCount;
    /* Başlangıçta tüm modülleri sağlıklı varsay; I2C hata veren modül false'a düşer */
    for (uint8_t m = 0U; m < CELLS_ADS_MODULE_COUNT; m++)
    {
        s_work.moduleOk[m] = true;
    }

    s_curTap    = 0U;
    s_scanState = SCAN_STATE_START_CH;
}

bool Cells_IsScanBusy(void)
{
    return (s_scanState != SCAN_STATE_IDLE);
}

/**
 * @brief  main.c içindeki while(1) döngüsünde her tur çağrılır; bekleme yapmadan kanalları tarar.
 */
void Cells_Task(void)
{
    if (s_scanState == SCAN_STATE_IDLE) return;

    /* Tüm aktif tap'lar tarandıysa hesaplamayı bitir ve IDLE durumuna dön */
    if (s_curTap >= s_work.activeCount)
    {
        Cells_FinalizeScan();
        s_scanState = SCAN_STATE_IDLE;
        return;
    }

    const TapHwMap_t *map = &s_tapMap[s_curTap];

    if (s_scanState == SCAN_STATE_START_CH)
    {
        /* Bu kanala ait modül bu turda zaten I2C hatası verdiyse tekrar zaman harcama */
        if (!s_work.moduleOk[map->moduleIdx])
        {
            s_work.tapValid[s_curTap] = false;
            s_curTap++;
            return;
        }

        /* Single-shot dönüşümü başlat (~0.2 ms I2C yazma, sıfır HAL_Delay!) */
        if (ADS1115_StartSingleShot(map->addr7, map->channel) != HAL_OK)
        {
            s_work.moduleOk[map->moduleIdx] = false;
            s_work.anyAdsError              = true;
            s_work.tapValid[s_curTap]       = false;
            s_curTap++;
            return;
        }

        s_convStartMs = HAL_GetTick();
        s_scanState   = SCAN_STATE_WAIT_CONV;
    }
    else if (s_scanState == SCAN_STATE_WAIT_CONV)
    {
        uint32_t elapsed = HAL_GetTick() - s_convStartMs;

        /* 128 SPS dönüşüm en az 7.8 ms sürer -> 8 ms dolmadan I2C hattını gereksiz meşgul etme */
        if (elapsed < CELLS_MIN_CONV_WAIT_MS)
        {
            return;
        }

        bool ready = false;
        if (ADS1115_IsConversionReady(map->addr7, &ready) != HAL_OK)
        {
            s_work.moduleOk[map->moduleIdx] = false;
            s_work.anyAdsError              = true;
            s_work.tapValid[s_curTap]       = false;
            s_curTap++;
            s_scanState = SCAN_STATE_START_CH;
            return;
        }

        if (!ready)
        {
            /* 35 ms geçtiği hâlde dönüşüm bitmediyse zaman aşımı ver ve sonraki kanala geç */
            if (elapsed >= CELLS_CONV_TIMEOUT_MS)
            {
                s_work.tapValid[s_curTap] = false;
                s_curTap++;
                s_scanState = SCAN_STATE_START_CH;
            }
            return;
        }

        /* Dönüşüm hazır! 16-bit sonucu oku */
        int16_t raw  = 0;
        float   pinV = 0.0f;
        if (ADS1115_ReadConversion(map->addr7, &raw, &pinV) != HAL_OK)
        {
            s_work.moduleOk[map->moduleIdx] = false;
            s_work.anyAdsError              = true;
            s_work.tapValid[s_curTap]       = false;
        }
        else if (raw >= CELLS_RAW_SAT_HIGH || raw < CELLS_RAW_NEG_LIMIT)
        {
            /* PGA doyumu (>= 2.048 V) veya ters gerilim -> geçersiz işaretle! */
            s_work.tapVolt[s_curTap]  = 9.99f; /* Açık devreden (<0.25V) ayırt etmek için doyum işareti */
            s_work.tapValid[s_curTap] = false;
        }
        else
        {
            /* Küçük -2..-10 LSB sıfır gürültüsünü 0.0 V'a kırp */
            if (pinV < 0.0f) pinV = 0.0f;

            /* Bölücü katsayısı + kanal başına 2 nokta kalibrasyon (a * V + b) */
            float scaledV = pinV * map->dividerGain;
            s_work.tapVolt[s_curTap]  = (scaledV * s_tapCal[s_curTap].gain) + s_tapCal[s_curTap].offset;
            s_work.tapValid[s_curTap] = true;
        }

        /* Bir sonraki tap kanalına geç */
        s_curTap++;
        s_scanState = SCAN_STATE_START_CH;
    }
}

void Cells_GetReading(CellsReading_t *pOut)
{
    if (pOut == NULL) return;
    memcpy(pOut, &s_latest, sizeof(CellsReading_t));
}

const char* Cells_StatusToString(CellStatus_t status)
{
    switch (status)
    {
        case CELL_STATUS_NORMAL:       return "NORMAL";
        case CELL_STATUS_CHARGED:      return "DOLU";
        case CELL_STATUS_LOW:          return "DUSUK";
        case CELL_STATUS_CRITICAL_LOW: return "KRITIK DUSUK!";
        case CELL_STATUS_OVERVOLTAGE:  return "ASIRI GERILIM!";
        case CELL_STATUS_NO_CELL:      return "HUCRE YOK";
        case CELL_STATUS_TAP_ERROR:    return "TAP / DOYUM HATASI";
        case CELL_STATUS_I2C_ERROR:    return "ADS1115 I2C HATASI";
        default:                       return "BILINMIYOR";
    }
}
