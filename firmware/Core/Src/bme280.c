/*
 * bme280.c
 * Created on: 2 Aralık 2026
 *      Author: Görkem İÇBUDAK
 * Bosch BME280 veri sayfasıyla uyumlu bloklamayan I2C sürücüsü.
 * Forced Mode, 8-bayt burst okuma, 32/64-bit Bosch kompanzasyonu ve oto-kurtarma içerir.
 */

#include "bme280.h"
#include "i2c.h"      /* CubeMX'in ürettiği hi2c1 ve MX_I2C1_Init() erişimi için */

/* 7-bit I2C adresleri (STM32 HAL fonksiyonları 1 bit sola kaydırılmış 8-bit adres ister) */
#define BME280_ADDR_PRIMARY     0x76U   /* SDO -> GND (bizim standart bağlantımız) */
#define BME280_ADDR_SECONDARY   0x77U   /* SDO -> 3.3V (yedek otomatik algılama) */

/* Bosch BME280 Register (Kayıtçı) Adresleri */
#define BME280_REG_CALIB_1      0x88U   /* 0x88..0xA1: T1..T3, P1..P9 ve H1 kalibrasyon bloğu (26 bayt) */
#define BME280_REG_CHIP_ID      0xD0U   /* Çip kimlik kaydı */
#define BME280_REG_CALIB_2      0xE1U   /* 0xE1..0xE7: H2..H6 kalibrasyon bloğu (7 bayt) */
#define BME280_REG_CTRL_HUM     0xF2U   /* Nem örnekleme ayarı (ctrl_meas'ten ÖNCE yazılmalı!) */
#define BME280_REG_STATUS       0xF3U   /* Bit 3: measuring, Bit 0: im_update (NVM kopyalama) */
#define BME280_REG_CTRL_MEAS    0xF4U   /* Sıcaklık/Basınç örnekleme + Çalışma modu (Forced) */
#define BME280_REG_CONFIG       0xF5U   /* Standby süresi ve IIR filtre ayarı */
#define BME280_REG_DATA         0xF7U   /* 0xF7..0xFE: Basınç(3) + Sıcaklık(3) + Nem(2) = 8 bayt */

/* Kimlik ve kontrol sabitleri */
#define BME280_CHIP_ID_VALID    0x60U   /* Gerçek BME280 kimliği (T + RH + P) */
#define BMP280_CHIP_ID_WRONG    0x58U   /* BMP280 kimliği (nem sensörü yoktur!) */
#define BME280_BUSY_LIMIT       3U      /* Art arda bu kadar okumada ölçüm bitmezse sensör takılmış sayılır */
#define BME280_I2C_TIMEOUT_MS   20U     /* Tek I2C işlemi en fazla 20 ms bekler (kilitlenme koruması) */

/* Fiziksel aralık ve ani sıçrama limitleri (fiziksel olarak imkânsız değer ve kararsızlık tespiti için) */
#define BME280_TEMP_MIN_C       (-40.0f)
#define BME280_TEMP_MAX_C       (85.0f)
#define BME280_HUM_MIN_PCT      (0.0f)
#define BME280_HUM_MAX_PCT      (100.0f)
#define BME280_PRESS_MIN_HPA    (300.0f)
#define BME280_PRESS_MAX_HPA    (1100.0f)
#define BME280_MAX_JUMP_TEMP_C  (15.0f) /* 1 sn içinde >15 °C değişim fiziksel değil -> kararsız */
#define BME280_MAX_JUMP_HPA     (50.0f) /* 1 sn içinde >50 hPa değişim fiziksel değil -> kararsız */

/* Fabrika çıkışı çip içinde saklanan 18 adet kalibrasyon katsayısı */
typedef struct {
    uint16_t dig_T1;
    int16_t  dig_T2;
    int16_t  dig_T3;

    uint16_t dig_P1;
    int16_t  dig_P2;
    int16_t  dig_P3;
    int16_t  dig_P4;
    int16_t  dig_P5;
    int16_t  dig_P6;
    int16_t  dig_P7;
    int16_t  dig_P8;
    int16_t  dig_P9;

    uint8_t  dig_H1;
    int16_t  dig_H2;
    uint8_t  dig_H3;
    int16_t  dig_H4;
    int16_t  dig_H5;
    int8_t   dig_H6;
} Bme280Calib_t;

/* Modül içi (static) durum değişkenleri - dışarıdan doğrudan değiştirilemez */
static Bme280Calib_t s_calib;                 /* Çipten bir kez okunan fabrika katsayıları */
static uint8_t       s_addr7Bit    = 0U;      /* Algılanan 7-bit I2C adresi (0x76 veya 0x77) */
static uint8_t       s_chipId      = 0U;      /* Son okunan çip kimliği */
static bool          s_initialized = false;   /* true ise kalibrasyon okundu ve sensör hazır */
static bool          s_measPending = false;   /* true ise Forced Mode ölçümü tetiklendi */
static uint8_t       s_busyCount   = 0U;      /* Art arda bitmeyen ölçüm sayısı (geçerli okumada sıfırlanır) */
static bool          s_hasPrev     = false;   /* Sıçrama kontrolü için önceki ölçüm var mı? */
static float         s_prevTempC   = 0.0f;
static float         s_prevHpa     = 0.0f;

/* math.h bağımlılığı olmadan basit mutlak değer yardımcısı */
static float bme_absf(float x)
{
    return (x < 0.0f) ? -x : x;
}

/**
 * @brief  STM32F4 I2C1 hattı kablo çekme/parazit yüzünden BUSY kilidine girerse donanımı sıfırlar.
 */
static void BME280_RecoverI2CIfStuck(void)
{
    if (HAL_I2C_GetState(&hi2c1) != HAL_I2C_STATE_READY ||
        __HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY))
    {
        HAL_I2C_DeInit(&hi2c1); /* I2C1 çevresel birimini kapat */
        MX_I2C1_Init();         /* CubeMX ayarlarıyla (400 kHz) yeniden temiz başlat */
    }
}

/* Belirtilen 7-bit adresteki register'dan len bayt oku */
static HAL_StatusTypeDef BME280_ReadRegs(uint8_t addr7, uint8_t reg, uint8_t *buf, uint16_t len)
{
    HAL_StatusTypeDef st = HAL_I2C_Mem_Read(&hi2c1,
                                            (uint16_t)(addr7 << 1), /* HAL 8-bit adres ister */
                                            reg,
                                            I2C_MEMADD_SIZE_8BIT,
                                            buf,
                                            len,
                                            BME280_I2C_TIMEOUT_MS);
    if (st == HAL_BUSY)
    {
        BME280_RecoverI2CIfStuck(); /* Hat kilitlendiyse sıfırla */
    }
    return st;
}

/* Belirtilen 7-bit adresteki tek bir register'a 1 bayt yaz */
static HAL_StatusTypeDef BME280_WriteReg(uint8_t addr7, uint8_t reg, uint8_t val)
{
    HAL_StatusTypeDef st = HAL_I2C_Mem_Write(&hi2c1,
                                             (uint16_t)(addr7 << 1),
                                             reg,
                                             I2C_MEMADD_SIZE_8BIT,
                                             &val,
                                             1U,
                                             BME280_I2C_TIMEOUT_MS);
    if (st == HAL_BUSY)
    {
        BME280_RecoverI2CIfStuck();
    }
    return st;
}

/**
 * @brief  Bosch datasheet Table 16'ya göre çipteki 18 kalibrasyon katsayısını okur ve çözümler.
 */
static HAL_StatusTypeDef BME280_ReadCalibration(uint8_t addr7)
{
    uint8_t b1[26]; /* 0x88 .. 0xA1 arası 26 bayt */
    uint8_t b2[7];  /* 0xE1 .. 0xE7 arası 7 bayt */

    if (BME280_ReadRegs(addr7, BME280_REG_CALIB_1, b1, (uint16_t)sizeof(b1)) != HAL_OK)
    {
        return HAL_ERROR;
    }
    if (BME280_ReadRegs(addr7, BME280_REG_CALIB_2, b2, (uint16_t)sizeof(b2)) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* Little-endian (düşük bayt önce) 16-bit birleştirme */
    s_calib.dig_T1 = (uint16_t)((uint16_t)b1[0]  | ((uint16_t)b1[1]  << 8));
    s_calib.dig_T2 = (int16_t) ((uint16_t)b1[2]  | ((uint16_t)b1[3]  << 8));
    s_calib.dig_T3 = (int16_t) ((uint16_t)b1[4]  | ((uint16_t)b1[5]  << 8));

    s_calib.dig_P1 = (uint16_t)((uint16_t)b1[6]  | ((uint16_t)b1[7]  << 8));
    s_calib.dig_P2 = (int16_t) ((uint16_t)b1[8]  | ((uint16_t)b1[9]  << 8));
    s_calib.dig_P3 = (int16_t) ((uint16_t)b1[10] | ((uint16_t)b1[11] << 8));
    s_calib.dig_P4 = (int16_t) ((uint16_t)b1[12] | ((uint16_t)b1[13] << 8));
    s_calib.dig_P5 = (int16_t) ((uint16_t)b1[14] | ((uint16_t)b1[15] << 8));
    s_calib.dig_P6 = (int16_t) ((uint16_t)b1[16] | ((uint16_t)b1[17] << 8));
    s_calib.dig_P7 = (int16_t) ((uint16_t)b1[18] | ((uint16_t)b1[19] << 8));
    s_calib.dig_P8 = (int16_t) ((uint16_t)b1[20] | ((uint16_t)b1[21] << 8));
    s_calib.dig_P9 = (int16_t) ((uint16_t)b1[22] | ((uint16_t)b1[23] << 8));

    /* b1[24] (0xA0) ayrılmış bayttır, atlanır; b1[25] (0xA1) = dig_H1 */
    s_calib.dig_H1 = b1[25];
    s_calib.dig_H2 = (int16_t)((uint16_t)b2[0] | ((uint16_t)b2[1] << 8));
    s_calib.dig_H3 = b2[2];

    /* dig_H4 ve dig_H5 12-bit işaretli (signed) değerlerdir ve 0xE5 baytını paylaşırlar:
     * Negatif sayılarda C dilinde tanımsız davranış (UB) olmaması için işaretsiz kaydırıp
     * 11. bit (0x0800) 1 ise üst 4 biti 1'leyerek (0xF000) 16-bit negatife uzatıyoruz. */
    uint16_t h4u = (uint16_t)(((uint16_t)b2[3] << 4) | ((uint16_t)b2[4] & 0x0FU));
    if (h4u & 0x0800U) h4u |= 0xF000U;
    s_calib.dig_H4 = (int16_t)h4u;

    uint16_t h5u = (uint16_t)(((uint16_t)b2[5] << 4) | ((uint16_t)b2[4] >> 4));
    if (h5u & 0x0800U) h5u |= 0xF000U;
    s_calib.dig_H5 = (int16_t)h5u;

    s_calib.dig_H6 = (int8_t)b2[6];
    return HAL_OK;
}

/**
 * @brief  Tek seferlik Forced Mode ölçümünü başlatır (~9.3 ms içinde sensör ölçüp uykuya geçer).
 * @note   Datasheet kuralı: ctrl_hum (0xF2) mutlaka ctrl_meas (0xF4)'ten ÖNCE yazılmalıdır!
 */
static HAL_StatusTypeDef BME280_TriggerForced(void)
{
    /* Nem örnekleme = x1 (0x01) */
    if (BME280_WriteReg(s_addr7Bit, BME280_REG_CTRL_HUM, 0x01U) != HAL_OK)
    {
        return HAL_ERROR;
    }
    /* IIR filtre kapalı (0x00) - Forced Mode için en hızlı tepki */
    if (BME280_WriteReg(s_addr7Bit, BME280_REG_CONFIG, 0x00U) != HAL_OK)
    {
        return HAL_ERROR;
    }
    /* Sıcaklık x1 (001<<5) | Basınç x1 (001<<2) | Forced Mode (01) = 0x25 */
    if (BME280_WriteReg(s_addr7Bit, BME280_REG_CTRL_MEAS, 0x25U) != HAL_OK)
    {
        return HAL_ERROR;
    }
    s_measPending = true;
    return HAL_OK;
}

/* Resmi Bosch 32-bit sıcaklık kompanzasyonu -> 0.01 °C cinsinden döner ve t_fine'ı doldurur */
static int32_t BME280_CompensateTemp(int32_t adcT, int32_t *pTFine)
{
    int32_t var1 = ((((adcT >> 3) - ((int32_t)s_calib.dig_T1 << 1))) * ((int32_t)s_calib.dig_T2)) >> 11;
    int32_t var2 = (((((adcT >> 4) - ((int32_t)s_calib.dig_T1)) *
                      ((adcT >> 4) - ((int32_t)s_calib.dig_T1))) >> 12) *
                    ((int32_t)s_calib.dig_T3)) >> 14;
    *pTFine = var1 + var2;                 /* Basınç ve nem formülleri bu t_fine değerini kullanır */
    return (*pTFine * 5 + 128) >> 8;       /* Örn. 2465 -> 24.65 °C */
}

/* Resmi Bosch 64-bit basınç kompanzasyonu -> Q24.8 Pascal cinsinden döner (/ 25600.0f = hPa) */
static uint32_t BME280_CompensatePress(int32_t adcP, int32_t tFine)
{
    int64_t var1 = ((int64_t)tFine) - 128000;
    int64_t var2 = var1 * var1 * (int64_t)s_calib.dig_P6;
    var2 = var2 + ((var1 * (int64_t)s_calib.dig_P5) << 17);
    var2 = var2 + (((int64_t)s_calib.dig_P4) << 35);
    var1 = ((var1 * var1 * (int64_t)s_calib.dig_P3) >> 8) + ((var1 * (int64_t)s_calib.dig_P2) << 12);
    var1 = (((((int64_t)1) << 47) + var1)) * ((int64_t)s_calib.dig_P1) >> 33;

    if (var1 == 0) return 0U; /* Sıfıra bölme hatasına karşı mutlak koruma */

    int64_t p = 1048576 - adcP;
    p = (((p << 31) - var2) * 3125) / var1;
    var1 = (((int64_t)s_calib.dig_P9) * (p >> 13) * (p >> 13)) >> 25;
    var2 = (((int64_t)s_calib.dig_P8) * p) >> 19;
    p = ((p + var1 + var2) >> 8) + (((int64_t)s_calib.dig_P7) << 4);
    return (uint32_t)p;
}

/* Resmi Bosch 32-bit nem kompanzasyonu -> Q22.10 %RH cinsinden döner (/ 1024.0f = %RH) */
static uint32_t BME280_CompensateHum(int32_t adcH, int32_t tFine)
{
    int32_t v = (tFine - ((int32_t)76800));
    v = (((((adcH << 14) - (((int32_t)s_calib.dig_H4) << 20) - (((int32_t)s_calib.dig_H5) * v)) +
           ((int32_t)16384)) >> 15) *
         (((((((v * ((int32_t)s_calib.dig_H6)) >> 10) *
              (((v * ((int32_t)s_calib.dig_H3)) >> 11) + ((int32_t)32768))) >> 10) +
            ((int32_t)2097152)) * ((int32_t)s_calib.dig_H2) + 8192) >> 14));
    v = (v - (((((v >> 15) * (v >> 15)) >> 7) * ((int32_t)s_calib.dig_H1)) >> 4));
    v = (v < 0 ? 0 : v);                   /* %0 altına kırp */
    v = (v > 419430400 ? 419430400 : v);   /* %100 üstüne kırp (419430400 >> 12 = 102400) */
    return (uint32_t)(v >> 12);
}

/**
 * @brief  I2C1 üzerinde BME280'i (0x76 veya 0x77) arar, Chip ID = 0x60 doğrular,
 *         kalibrasyon katsayılarını okur ve ilk ölçümü bloklamadan tetikler.
 */
HAL_StatusTypeDef BME280_Init(void)
{
    static const uint8_t candidates[2] = { BME280_ADDR_PRIMARY, BME280_ADDR_SECONDARY };

    s_initialized = false;
    s_measPending = false;
    s_hasPrev     = false;
    s_addr7Bit    = 0U;
    s_chipId      = 0U;

    /* Önce 0x76, cevap yoksa 0x77 adresinden Chip ID (0xD0) oku */
    for (uint8_t i = 0U; i < 2U; i++)
    {
        uint8_t id = 0U;
        if (BME280_ReadRegs(candidates[i], BME280_REG_CHIP_ID, &id, 1U) == HAL_OK)
        {
            s_addr7Bit = candidates[i];
            s_chipId   = id;
            break;
        }
    }

    /* Hiçbir adresten cevap gelmedi -> sensör bağlı değil */
    if (s_addr7Bit == 0U)
    {
        return HAL_ERROR;
    }

    /* 0x58 (BMP280) veya başka çip geldi -> nem sensörü olmadığı için başlatma! */
    if (s_chipId != BME280_CHIP_ID_VALID)
    {
        return HAL_ERROR;
    }

    /* Çip şu an NVM kalibrasyon verisini kopyalıyorsa (im_update biti = 1) beklemeden çık */
    uint8_t statusReg = 0U;
    if (BME280_ReadRegs(s_addr7Bit, BME280_REG_STATUS, &statusReg, 1U) != HAL_OK ||
        (statusReg & 0x01U) != 0U)
    {
        return HAL_ERROR;
    }

    /* 18 adet fabrika kalibrasyon katsayısını oku */
    if (BME280_ReadCalibration(s_addr7Bit) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* İlk Forced Mode ölçümünü hemen tetikle (10 ms sonra hazır olur, HAL_Delay yok!) */
    if (BME280_TriggerForced() != HAL_OK)
    {
        return HAL_ERROR;
    }

    s_initialized = true;
    return HAL_OK;
}

/**
 * @brief  Hazır BME280 ölçümünü bloklamadan okur, kompanze eder ve sıradaki ölçümü tetikler.
 *         Sensör daha önce söküldüyse her çağrıda otomatik yeniden tanımayı dener (hot-plug).
 */
HAL_StatusTypeDef BME280_Read(Bme280Reading_t *pReading)
{
    if (pReading == NULL) return HAL_ERROR;

    /* Başlangıçta tüm alanları temizle (hata durumunda eski/çöp değer kalmasın) */
    pReading->temperatureC = 0.0f;
    pReading->humidityPct  = 0.0f;
    pReading->pressureHpa  = 0.0f;
    pReading->chipId       = s_chipId;
    pReading->i2cAddr7Bit  = s_addr7Bit;

    /* 1. ADIM: Sensör henüz başlatılmadıysa veya kablo çıkıp geri takıldıysa oto-kurtar */
    if (!s_initialized)
    {
        if (BME280_Init() != HAL_OK)
        {
            pReading->chipId      = s_chipId;
            pReading->i2cAddr7Bit = s_addr7Bit;
            if (s_addr7Bit != 0U && s_chipId != BME280_CHIP_ID_VALID)
            {
                pReading->status = BME280_STATUS_WRONG_CHIP; /* Örn. BMP280 (0x58) */
            }
            else
            {
                pReading->status = BME280_STATUS_NOT_FOUND;  /* I2C'de hiç cevap yok */
            }
            return HAL_ERROR;
        }
        /* Sensör az önce yeni takıldı ve ilk ölçüm yeni tetiklendi -> 1 sn sonra okunacak */
        pReading->chipId      = s_chipId;
        pReading->i2cAddr7Bit = s_addr7Bit;
        if (s_busyCount >= BME280_BUSY_LIMIT)
        {
            /* Takılma sonrası yeniden başlatıldı ama henüz geçerli ölçüm yok -> hata bayrağı yanık kalsın */
            pReading->status  = BME280_STATUS_I2C_ERROR;
            return HAL_ERROR;
        }
        pReading->status      = BME280_STATUS_BUSY;
        return HAL_OK;
    }

    /* 2. ADIM: Ölçüm hâlâ devam ediyor mu (status bit 3 = measuring) kontrol et */
    uint8_t statusReg = 0U;
    if (BME280_ReadRegs(s_addr7Bit, BME280_REG_STATUS, &statusReg, 1U) != HAL_OK)
    {
        s_initialized    = false; /* Kablo çekildi -> bir sonraki saniyede yeniden init dene */
        pReading->status = BME280_STATUS_I2C_ERROR;
        return HAL_ERROR;
    }

    if (!s_measPending || (statusReg & 0x08U) != 0U)
    {
        /* Ölçüm ~10 ms sürer; saniyeler sonra hâlâ bitmediyse sensör takılmıştır -> hata ver, yeniden başlat */
        if (s_busyCount < BME280_BUSY_LIMIT) s_busyCount++;
        if (s_busyCount >= BME280_BUSY_LIMIT)
        {
            s_initialized    = false;
            pReading->status = BME280_STATUS_I2C_ERROR;
            return HAL_ERROR;
        }
        if (!s_measPending) (void)BME280_TriggerForced();
        pReading->status = BME280_STATUS_BUSY;
        return HAL_OK;
    }

    /* 3. ADIM: 0xF7..0xFE arasındaki 8 baytı TEK seferde (burst) oku (datasheet zorunluluğu) */
    uint8_t raw[8];
    if (BME280_ReadRegs(s_addr7Bit, BME280_REG_DATA, raw, (uint16_t)sizeof(raw)) != HAL_OK)
    {
        s_initialized    = false;
        pReading->status = BME280_STATUS_I2C_ERROR;
        return HAL_ERROR;
    }

    s_busyCount = 0U; /* Ölçüm tamamlandı ve okundu */

    /* 4. ADIM: Sıradaki 1 Hz ölçümü şimdiden tetikle (HAL_Delay olmadan 1 sn sonraki okuma hazır!) */
    if (BME280_TriggerForced() != HAL_OK)
    {
        s_initialized    = false;
        pReading->status = BME280_STATUS_I2C_ERROR;
        return HAL_ERROR;
    }

    /* Ham 20-bit basınç/sıcaklık ve 16-bit nem değerlerini birleştir */
    int32_t adcP = (int32_t)(((uint32_t)raw[0] << 12) | ((uint32_t)raw[1] << 4) | ((uint32_t)raw[2] >> 4));
    int32_t adcT = (int32_t)(((uint32_t)raw[3] << 12) | ((uint32_t)raw[4] << 4) | ((uint32_t)raw[5] >> 4));
    int32_t adcH = (int32_t)(((uint32_t)raw[6] << 8)  |  (uint32_t)raw[7]);

    /* Datasheet uyarı değeri: ölçüm atlandıysa/sensör kilitlendiyse 0x80000 / 0x8000 döner */
    if (adcT == 0x80000 || adcP == 0x80000 || adcH == 0x8000)
    {
        pReading->status = BME280_STATUS_OUT_OF_RANGE;
        return HAL_OK;
    }

    /* 5. ADIM: Bosch kompanzasyon formüllerini sırayla çalıştır (önce T -> tFine üretir!) */
    int32_t  tFine  = 0;
    int32_t  temp01 = BME280_CompensateTemp(adcT, &tFine);
    uint32_t pressQ = BME280_CompensatePress(adcP, tFine);
    uint32_t humQ   = BME280_CompensateHum(adcH, tFine);

    pReading->temperatureC = (float)temp01 / 100.0f;    /* 0.01 °C -> °C */
    pReading->pressureHpa  = (float)pressQ / 25600.0f;  /* Q24.8 Pa -> hPa */
    pReading->humidityPct  = (float)humQ   / 1024.0f;   /* Q22.10 % -> %RH */

    /* 6. ADIM: Fiziksel aralık kontrolü (imkânsız değeri asla "OK" sayma!) */
    if (pReading->temperatureC < BME280_TEMP_MIN_C  || pReading->temperatureC > BME280_TEMP_MAX_C ||
        pReading->humidityPct  < BME280_HUM_MIN_PCT || pReading->humidityPct  > BME280_HUM_MAX_PCT ||
        pReading->pressureHpa  < BME280_PRESS_MIN_HPA || pReading->pressureHpa > BME280_PRESS_MAX_HPA)
    {
        pReading->status = BME280_STATUS_OUT_OF_RANGE;
        return HAL_OK;
    }

    /* 7. ADIM: Ardışık okuma sıçrama kontrolü (hat gürültüsü / gevşek temas yakalama) */
    if (s_hasPrev)
    {
        if (bme_absf(pReading->temperatureC - s_prevTempC) > BME280_MAX_JUMP_TEMP_C ||
            bme_absf(pReading->pressureHpa  - s_prevHpa)   > BME280_MAX_JUMP_HPA)
        {
            s_prevTempC      = pReading->temperatureC;
            s_prevHpa        = pReading->pressureHpa;
            pReading->status = BME280_STATUS_UNSTABLE;
            return HAL_OK;
        }
    }

    s_prevTempC      = pReading->temperatureC;
    s_prevHpa        = pReading->pressureHpa;
    s_hasPrev        = true;
    pReading->status = BME280_STATUS_OK;
    return HAL_OK;
}

/**
 * @brief  BME280 durum kodunu okunabilir Türkçe metne çevirir.
 */
const char* BME280_StatusToString(Bme280Status_t status)
{
    switch (status)
    {
        case BME280_STATUS_OK:           return "NORMAL";
        case BME280_STATUS_NOT_FOUND:    return "SENSOR YOK (0x76/0x77)";
        case BME280_STATUS_WRONG_CHIP:   return "YANLIS SENSOR (BMP280 - Nem Yok!)";
        case BME280_STATUS_I2C_ERROR:    return "I2C ILETISIM HATASI";
        case BME280_STATUS_BUSY:         return "HAZIRLANIYOR";
        case BME280_STATUS_OUT_OF_RANGE: return "ARALIK DISI";
        case BME280_STATUS_UNSTABLE:     return "KARARSIZ / SICRAMA";
        default:                         return "BILINMIYOR";
    }
}

uint8_t BME280_GetDetectedAddress(void) { return s_addr7Bit; }
uint8_t BME280_GetChipId(void)          { return s_chipId; }
