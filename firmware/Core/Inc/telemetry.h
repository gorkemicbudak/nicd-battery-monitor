/*
 * telemetry.h
 * 	Created on: 1 Aralık 2026
 *      Author: Görkem İÇBUDAK
 * Ni-Cd İzleme Sistemi - NICD v1 Telemetri Protokolü
 * Üretilen örnek satır:
 * $NICD,1,1,1,1248,,,,,,,,,,1248,3291,,,,,0014*3D\r\n
 */

#ifndef INC_TELEMETRY_H_   /* Header Guard: Bu dosya birden fazla kez #include edilse bile */
#define INC_TELEMETRY_H_   /* derleyicinin hata vermesini engeller */

#include <stdint.h>   /* uint8_t, uint16_t, int32_t gibi kesin boyutlu tamsayılar için */
#include <stddef.h>   /* Bellek/dizi uzunluğu tipi olan size_t için */
#include <stdbool.h>  /* bool, true, false mantıksal veri tipi için */

#define TELEMETRY_MAX_CELLS     10U   /* Sistem en fazla 10 seri hücre (10S) ölçer; 'U' = unsigned (işaretsiz) */
#define TELEMETRY_MAX_FRAME_LEN 192U  /* Bir satır en fazla ~120 bayt olur; 192 bayt güvenli pay bırakır */

/* Sistem Durum Bayrakları (Bitmask):
 * Her bit ayrı bir alarm/arıza lambasıdır; '|' (VEYA) operatörü ile birleştirilir.
 * Örnek: flags = TLM_FLAG_BME_ERR | TLM_FLAG_MQ2_ERR -> hem BME hem MQ2 yok! */
#define TLM_FLAG_CELL_FAULT      (1U << 0)  /* Bit 0 (0x0001): Hücre yok, temassız veya aralık dışı */
#define TLM_FLAG_ADS_ERR         (1U << 1)  /* Bit 1 (0x0002): ADS1115 I2C iletişim hatası */
#define TLM_FLAG_BME_ERR         (1U << 2)  /* Bit 2 (0x0004): BME280 sensörü yok veya hatalı */
#define TLM_FLAG_MQ2_WARMUP      (1U << 3)  /* Bit 3 (0x0008): MQ-2 duman sensörü ısınıyor (ilk 120 s) */
#define TLM_FLAG_MQ2_ERR         (1U << 4)  /* Bit 4 (0x0010): MQ-2 sensörü takılı değil/hatalı */
#define TLM_FLAG_SMOKE_ALARM     (1U << 5)  /* Bit 5 (0x0020): DUMAN / GAZ ALARMI aktif! */
#define TLM_FLAG_CELL_LOW        (1U << 6)  /* Bit 6 (0x0040): En az bir hücre düşük (< 1.00 V) */
#define TLM_FLAG_CELL_HIGH       (1U << 7)  /* Bit 7 (0x0080): En az bir hücre yüksek (> 1.60 V) */
#define TLM_FLAG_CELL_IMBALANCE  (1U << 8)  /* Bit 8 (0x0100): En yüksek - en düşük hücre > 50 mV */
#define TLM_FLAG_ADC_ERR         (1U << 9)  /* Bit 9 (0x0200): STM32 dahili ADC donanım hatası */

/* SystemData_t: O saniyede ölçülen TÜM sensör verilerini bir arada tutan paket yapısı (struct) */
typedef struct {
    uint16_t seq;                            /* Paket sıra no (0..65535): PC arada kayıp paket varsa yakalar */
    uint32_t uptimeSec;                      /* İşlemci açılışından beri geçen süre (saniye) */
    uint8_t  cellCount;                      /* Kaç hücre ölçülüyor (1S'te 1, 10S'te 10) */

    int16_t  cellMv[TELEMETRY_MAX_CELLS];    /* 10 hücrenin milivolt dizisi (ör. 1248 mV = 1.248 V) */
    bool     cellValid[TELEMETRY_MAX_CELLS]; /* true = ölçüm geçerli; false = hücre yok/hatalı (boş basılır) */
    int32_t  packMv;                         /* Paket toplam gerilimi (mV) - 10S'te ~16500 mV olabilir */
    bool     packValid;                      /* Paket toplamı hesaplanabildi mi? */

    uint16_t vddaMv;                         /* VREFINT ile kalibre edilen gerçek MCU beslemesi (mV) */

    float    tempC;                          /* BME280 ortam sıcaklığı (°C) */
    float    humidityPct;                    /* BME280 bağıl nem (%) */
    float    pressureHpa;                    /* BME280 atmosfer basıncı (hPa) */
    bool     bmeValid;                       /* true = BME280 sağlıklı okundu; false = boş basılır */

    float    smokeRatio;                     /* MQ-2 Rs/R0 direnç oranı (duman artınca oran düşer) */
    bool     smokeValid;                     /* true = MQ-2 ısındı ve geçerli; false = boş basılır */

    uint16_t flags;                          /* Yukarıdaki TLM_FLAG_* bayraklarının toplamı */
} SystemData_t;

/* Dışarıdan (main.c vb.) çağrılabilecek fonksiyonların bildirimi (prototipleri) */
void Telemetry_ResetData(SystemData_t *pData);
uint8_t Telemetry_CalcChecksum(const char *str, size_t len);
int Telemetry_BuildFrame(const SystemData_t *pData, char *outBuf, size_t outSize);

#endif /* INC_TELEMETRY_H_ */
