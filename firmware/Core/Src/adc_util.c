/*
 * adc_util.c
 * Created on: 2 Aralık 2026
 *      Author: Görkem İÇBUDAK
 * STM32F411 ADC1 (24 MHz) için ortak kanal seçimi, VREFINT VDDA kalibrasyonu
 * ve çoklu ortalama/yayılım okuma sürücüsü.
 */

#include "adc_util.h"
#include "adc.h"      /* CubeMX'in ürettiği hadc1 yapısına erişmek için */

#define ADC_UTIL_VREF_SAMPLES   16U     /* VDDA kalibrasyonu için 16 örnek ortalaması */
#define ADC_UTIL_POLL_TIMEOUT   5U      /* Tek dönüşüm zaman aşımı (ms) - kilitlenme koruması */

/* STM32F411 fabrika VREFINT kalibrasyon adresi (3.30 V, 30 °C).
 * HAL başlığı bunu zaten tanımlayabildiği için #ifndef koruması zorunludur. */
#ifndef VREFINT_CAL_ADDR
#define VREFINT_CAL_ADDR        ((uint16_t *)0x1FFF7A2AU)
#endif

/**
 * @brief  ADC1'in aktif okuma kanalını değiştirir.
 * @note   480 cycle @ 24 MHz ADC saati = 20 us örnekleme süresi (VREFINT için >= 10 us şartını sağlar).
 */
static HAL_StatusTypeDef AdcUtil_SelectChannel(uint32_t channel)
{
    ADC_ChannelConfTypeDef sConfig = {0};
    sConfig.Channel      = channel;
    sConfig.Rank         = 1U;
    sConfig.SamplingTime = ADC_SAMPLETIME_480CYCLES;
    return HAL_ADC_ConfigChannel(&hadc1, &sConfig);
}

/**
 * @brief  Seçili kanalda tek bir 12-bit dönüşüm yapıp ham değeri (0..4095) okur.
 *         HAL hatası oluşursa ADC'yi durdurup hatayı yukarı iletir (sessizce 0 dönmez!).
 */
static HAL_StatusTypeDef AdcUtil_ReadSingleRaw(uint16_t *pRaw)
{
    if (HAL_ADC_Start(&hadc1) != HAL_OK)
    {
        return HAL_ERROR;
    }

    if (HAL_ADC_PollForConversion(&hadc1, ADC_UTIL_POLL_TIMEOUT) != HAL_OK)
    {
        HAL_ADC_Stop(&hadc1); /* Hata olsa bile ADC donanımını temiz durdur */
        return HAL_ERROR;
    }

    *pRaw = (uint16_t)HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);
    return HAL_OK;
}

/**
 * @brief  Dahili VREFINT (~1.21 V) referansını okuyarak MCU'nun gerçek VDDA beslemesini hesaplar.
 *         USB kablo kaybı yüzünden 3.3 V hattı 3.24 V'a düşse bile tüm ADC ölçümleri doğru kalır.
 */
HAL_StatusTypeDef AdcUtil_ReadVDDA(float *pVdda)
{
    if (pVdda == NULL) return HAL_ERROR;

    AdcStats_t vrefStats = {0};
    if (AdcUtil_ReadChannel(ADC_CHANNEL_VREFINT, ADC_UTIL_VREF_SAMPLES, &vrefStats) != HAL_OK)
    {
        return HAL_ERROR;
    }

    uint16_t vrefCal = *VREFINT_CAL_ADDR; /* Çip fabrikada 3.30 V'ta ölçülen referans kodu */

    /* Fiziksel mantık kontrolü: VREFINT kodu 3.3 V'ta ~1500'dür, VDDA düştükçe büyür.
     * 1250..2800 bandı yaklaşık 4.0..1.8 V demektir. Bant dışında sahte 3.30 V dönmek yerine hata verilir. */
    if (vrefStats.rawAvg < 1250U || vrefStats.rawAvg > 2800U ||
        vrefCal < 1000U          || vrefCal > 2000U)
    {
        return HAL_ERROR;
    }

    *pVdda = 3.30f * ((float)vrefCal / (float)vrefStats.rawAvg);
    return HAL_OK;
}

/**
 * @brief  İstenen ADC1 kanalından art arda 'sampleCount' örnek alır; ortalama, min, max ve yayılım hesaplar.
 * @param  channel      Örn. ADC_CHANNEL_0 (PA0), ADC_CHANNEL_1 (PA1), ADC_CHANNEL_VREFINT
 * @param  sampleCount  Örnek sayısı (ör. 16 veya 32)
 * @param  pStats       Sonuçların yazılacağı yapı
 */
HAL_StatusTypeDef AdcUtil_ReadChannel(uint32_t channel, uint16_t sampleCount, AdcStats_t *pStats)
{
    if (pStats == NULL || sampleCount == 0U) return HAL_ERROR;

    if (AdcUtil_SelectChannel(channel) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* Kanal değişiminden hemen sonra 1 adet "boşa okuma" yap:
     * Önceki kanalın (ör. MQ-2'nin 2.5 V'u) iç örnekleme kondansatöründe bıraktığı yükü temizler! */
    uint16_t dummy = 0U;
    if (AdcUtil_ReadSingleRaw(&dummy) != HAL_OK)
    {
        return HAL_ERROR;
    }

    uint32_t sum    = 0U;
    uint16_t minVal = 4095U;
    uint16_t maxVal = 0U;

    for (uint16_t i = 0U; i < sampleCount; i++)
    {
        uint16_t sample = 0U;
        if (AdcUtil_ReadSingleRaw(&sample) != HAL_OK)
        {
            return HAL_ERROR; /* Donanım hatasını gizlemeden hemen yukarı bildir */
        }

        sum += sample;
        if (sample < minVal) minVal = sample;
        if (sample > maxVal) maxVal = sample;
    }

    pStats->rawAvg    = (uint16_t)(sum / sampleCount);
    pStats->rawMin    = minVal;
    pStats->rawMax    = maxVal;
    pStats->rawSpread = (uint16_t)(maxVal - minVal);
    return HAL_OK;
}

/**
 * @brief  12-bit ham ADC değerini (0..4095) gerçek VDDA referansıyla Volta çevirir.
 */
float AdcUtil_RawToVoltage(uint16_t raw, float vdda)
{
    return ((float)raw * vdda) / 4095.0f;
}
