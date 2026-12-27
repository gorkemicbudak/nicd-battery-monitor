/*
 * ads1115.c
 * Created on: 2 Aralık 2026
 *      Author: Görkem İÇBUDAK
 * TI ADS1115 (SBAS444D) uyumlu, 3 denemeli ve I2C kilit kurtarmalı bloklamayan sürücü.
 */

#include "ads1115.h"
#include "i2c.h"      /* hi2c1 ve MX_I2C1_Init() erişimi için */

/* ADS1115 dahili Register (Kayıtçı) adresleri */
#define ADS1115_REG_CONVERSION  0x00U  /* 16-bit işaretli (int16_t) son ADC dönüşüm sonucu */
#define ADS1115_REG_CONFIG      0x01U  /* 16-bit yapılandırma ve OS (hazır) durum kaydı */

/* Config Register bit maskeleri (Datasheet Table 8) */
#define ADS1115_CFG_OS_SINGLE   0x8000U /* Yazarken: tek ölçüm başlat | Okurken: 1 = hazır */
#define ADS1115_CFG_PGA_2048V   0x0400U /* Bit 11:9 = 010 -> ±2.048 V tam ölçek (62.5 uV/LSB) */
#define ADS1115_CFG_MODE_SINGLE 0x0100U /* Bit 8 = 1 -> Single-shot (ölç ve uyku moduna dön) */
#define ADS1115_CFG_DR_128SPS   0x0080U /* Bit 7:5 = 100 -> 128 örnek/sn (~7.8 ms/kanal) */
#define ADS1115_CFG_COMP_OFF    0x0003U /* Bit 1:0 = 11 -> ALERT/RDY karşılaştırıcısı kapalı */

/* I2C sağlamlık ayarları (3 deneme + hat kilit kurtarma) */
#define ADS1115_I2C_TIMEOUT_MS  15U     /* Tek I2C transfer zaman aşımı (ms) */
#define ADS1115_I2C_RETRIES     3U      /* Geçici parazite karşı en fazla 3 deneme */

/**
 * @brief  I2C1 hattı parazit/kablo çıkması nedeniyle BUSY kilidine girerse sıfırlar.
 */
static void ADS1115_RecoverI2CIfStuck(void)
{
    if (HAL_I2C_GetState(&hi2c1) != HAL_I2C_STATE_READY ||
        __HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY))
    {
        HAL_I2C_DeInit(&hi2c1); /* Kilitlenen I2C donanımını kapat */
        MX_I2C1_Init();         /* 400 kHz ayarlarıyla temiz yeniden başlat */
    }
}

/**
 * @brief  ADS1115'in 16-bit (big-endian: önce yüksek bayt) kaydına 3 denemeli yazma yapar.
 */
static HAL_StatusTypeDef ADS1115_WriteReg16(uint8_t addr7, uint8_t reg, uint16_t value)
{
    uint8_t buf[2];
    buf[0] = (uint8_t)(value >> 8);     /* Yüksek bayt (MSB) önce gider (ADS1115 kuralı) */
    buf[1] = (uint8_t)(value & 0xFFU);  /* Düşük bayt (LSB) sonra gider */

    for (uint8_t attempt = 0U; attempt < ADS1115_I2C_RETRIES; attempt++)
    {
        HAL_StatusTypeDef st = HAL_I2C_Mem_Write(&hi2c1,
                                                 (uint16_t)(addr7 << 1), /* HAL 8-bit adres ister */
                                                 reg,
                                                 I2C_MEMADD_SIZE_8BIT,
                                                 buf,
                                                 2U,
                                                 ADS1115_I2C_TIMEOUT_MS);
        if (st == HAL_OK)
        {
            return HAL_OK; /* Yazma başarılı -> hemen dön */
        }
        if (st == HAL_BUSY)
        {
            ADS1115_RecoverI2CIfStuck(); /* Hat kilitlendiyse sıfırlayıp tekrar dene */
        }
    }

    return HAL_ERROR; /* 3 denemede de yanıt alınamadı -> hatayı yukarı ilet */
}

/**
 * @brief  ADS1115'in 16-bit (big-endian) kaydından 3 denemeli okuma yapar.
 */
static HAL_StatusTypeDef ADS1115_ReadReg16(uint8_t addr7, uint8_t reg, uint16_t *pValue)
{
    if (pValue == NULL) return HAL_ERROR;

    uint8_t buf[2] = {0U, 0U};

    for (uint8_t attempt = 0U; attempt < ADS1115_I2C_RETRIES; attempt++)
    {
        HAL_StatusTypeDef st = HAL_I2C_Mem_Read(&hi2c1,
                                                (uint16_t)(addr7 << 1),
                                                reg,
                                                I2C_MEMADD_SIZE_8BIT,
                                                buf,
                                                2U,
                                                ADS1115_I2C_TIMEOUT_MS);
        if (st == HAL_OK)
        {
            /* Big-endian baytları 16-bit tam sayıya birleştir */
            *pValue = (uint16_t)(((uint16_t)buf[0] << 8) | (uint16_t)buf[1]);
            return HAL_OK;
        }
        if (st == HAL_BUSY)
        {
            ADS1115_RecoverI2CIfStuck();
        }
    }

    return HAL_ERROR;
}

/**
 * @brief  Belirtilen 7-bit adresteki ADS1115 modülünün I2C hattında mevcut olup olmadığını yoklar.
 */
bool ADS1115_IsDeviceReady(uint8_t addr7)
{
    HAL_StatusTypeDef st = HAL_I2C_IsDeviceReady(&hi2c1,
                                                 (uint16_t)(addr7 << 1),
                                                 2U,
                                                 ADS1115_I2C_TIMEOUT_MS);
    if (st == HAL_BUSY)
    {
        ADS1115_RecoverI2CIfStuck();
    }
    return (st == HAL_OK);
}

/**
 * @brief  Belirtilen kanalda (AIN0..AIN3, GND'ye göre) tek seferlik (Single-Shot) ölçüm başlatır.
 * @param  addr7    7-bit ADS1115 adresi (0x48, 0x49 veya 0x4B)
 * @param  channel  Analog giriş kanalı (0 = AIN0, 1 = AIN1, 2 = AIN2, 3 = AIN3)
 * @note   Bu fonksiyon beklemeden döner; ~7.8 ms sonra ADS1115_IsConversionReady() true verir.
 */
HAL_StatusTypeDef ADS1115_StartSingleShot(uint8_t addr7, uint8_t channel)
{
    if (channel > 3U) return HAL_ERROR; /* ADS1115'te yalnızca 4 kanal vardır (0..3) */

    /* MUX bitleri (14:12): 100=AIN0, 101=AIN1, 110=AIN2, 111=AIN3 -> (4 + channel) << 12 */
    uint16_t muxBits = (uint16_t)((4U + channel) << 12);

    /* Tüm ayarları tek 16-bit Config kelimesinde birleştir (AIN0 için = 0xC583) */
    uint16_t cfg = (uint16_t)(ADS1115_CFG_OS_SINGLE   |
                              muxBits                 |
                              ADS1115_CFG_PGA_2048V   |
                              ADS1115_CFG_MODE_SINGLE |
                              ADS1115_CFG_DR_128SPS   |
                              ADS1115_CFG_COMP_OFF);

    return ADS1115_WriteReg16(addr7, ADS1115_REG_CONFIG, cfg);
}

/**
 * @brief  Başlatılmış Single-Shot ölçümün bitip bitmediğini (Config bit 15 = OS) sorgular.
 * @param  pReady  true = ölçüm bitti, hemen okunabilir; false = dönüşüm sürüyor
 */
HAL_StatusTypeDef ADS1115_IsConversionReady(uint8_t addr7, bool *pReady)
{
    if (pReady == NULL) return HAL_ERROR;

    uint16_t cfg = 0U;
    if (ADS1115_ReadReg16(addr7, ADS1115_REG_CONFIG, &cfg) != HAL_OK)
    {
        *pReady = false;
        return HAL_ERROR;
    }

    /* Bit 15 (0x8000) 1 olduysa ADC dönüşümü tamamlayıp uyku moduna dönmüştür */
    *pReady = ((cfg & ADS1115_CFG_OS_SINGLE) != 0U);
    return HAL_OK;
}

/**
 * @brief  Tamamlanmış ADC dönüşüm sonucunu okur ve ±2.048 V ölçeğinde Volta çevirir.
 * @param  pRaw    Ham 16-bit işaretli değer (-32768 .. +32767); NULL verilebilir
 * @param  pVolts  Hesaplanan pin gerilimi (V); NULL verilebilir
 */
HAL_StatusTypeDef ADS1115_ReadConversion(uint8_t addr7, int16_t *pRaw, float *pVolts)
{
    uint16_t rawU = 0U;
    if (ADS1115_ReadReg16(addr7, ADS1115_REG_CONVERSION, &rawU) != HAL_OK)
    {
        return HAL_ERROR;
    }

    int16_t rawSigned = (int16_t)rawU; /* ADS1115 sonucu ikiye tümleyen (signed) 16-bit üretir */

    if (pRaw   != NULL) *pRaw   = rawSigned;
    if (pVolts != NULL) *pVolts = (float)rawSigned * ADS1115_LSB_2048_V;
    return HAL_OK;
}

/**
 * @brief  ADS1115 durum kodunu okunabilir Türkçe metne çevirir.
 */
const char* ADS1115_StatusToString(Ads1115Status_t status)
{
    switch (status)
    {
        case ADS1115_STATUS_OK:         return "NORMAL";
        case ADS1115_STATUS_NOT_FOUND:  return "MODUL YOK";
        case ADS1115_STATUS_I2C_ERROR:  return "I2C HATASI";
        case ADS1115_STATUS_BUSY:       return "OLCULUYOR";
        case ADS1115_STATUS_SATURATED:  return "DOYUM (>2.048V!)";
        case ADS1115_STATUS_TIMEOUT:    return "ZAMAN ASIMI";
        default:                        return "BILINMIYOR";
    }
}
