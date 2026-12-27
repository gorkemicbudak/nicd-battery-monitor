/*
 * mq2.c
 * Created on: 2 Aralık 2026
 *      Author: Görkem İÇBUDAK
 * MQ-2 analog duman/gaz sensörü sürücüsü (PA1 = ADC1_IN1).
 * Ortak adc_util.h kullanır; HAL_Delay içermez; histerezisli alarm ve oto R0 kalibrasyonu sunar.
 */

#include "mq2.h"
#include "adc_util.h"   /* Ortak VREFINT ve ADC1 kanal okuma yardımcısı */

/* Donanım sabitleri (plaketteki bölücü dirençleri ve MQ-2 modülünün değerleri; RL ölçülerek teyit edilir) */
#define MQ2_ADC_SAMPLES         32U             /* 32 örnek ortalaması ile gürültü azaltma */
#define MQ2_R_TOP_KOHM          47.0f           /* Bölücü üst direnci: AO -> PA1 (47 kOhm %1) */
#define MQ2_R_BOT_KOHM          68.0f           /* Bölücü alt direnci: PA1 -> GND (68 kOhm %1) */
#define MQ2_DIVIDER_GAIN        ((MQ2_R_TOP_KOHM + MQ2_R_BOT_KOHM) / MQ2_R_BOT_KOHM) /* 115/68 = 1.6912 */

#define MQ2_VCC_VOLT            5.00f           /* MQ-2 modül besleme gerilimi (5 V) */
#define MQ2_RL_KOHM             1.00f           /* Modül üzerindeki yük direnci (multimetreyle teyit edilir) */

/* Sabit temiz hava R0 kalibrasyonu (kOhm):
 * 0.0f bırakılırsa ısınmanın son 10 saniyesinde (110..120 s) temiz havada otomatik ölçülür.
 * 24 saat burn-in sonrası sabit R0 ölçerseniz buraya yazabilirsiniz (ör. 9.8f). */
#define MQ2_R0_FIXED_KOHM       0.0f

/* Zamanlama ve güvenlik eşikleri */
#define MQ2_WARMUP_SEC          120U            /* Isıtıcı kararlılığı için ilk 120 sn bekleme */
#define MQ2_AUTO_CAL_START_SEC  110U            /* 110..120 sn arası otomatik temiz hava R0 ortalaması */
/* V_AO < 0.04 V -> 68k pull-down pini ~0 V'a çekmiş -> sensör bağlı değil.
 * (Önceki sürümde 0.10 V idi; RL = 1 kOhm'luk modülde temiz havada Rs ~50 kOhm olursa V_AO ~0.10 V'a
 *  inebildiği için sağlam sensör yanlışlıkla "SENSOR YOK" sayılabiliyordu. 0.04 V = Rs ~124 kOhm sınırı.) */
#define MQ2_NO_SENSOR_VOLT      0.04f
#define MQ2_OVER_VOLT           4.90f           /* V_AO ≥ 4.90 V -> 5V kısa devre / aralık dışı */
#define MQ2_NOISE_SPREAD_MAX    250U            /* 32 örnekte >250 LSB (~200 mV) sıçrama = temassızlık */

/* Histerezisli duman alarmı eşikleri (Rs / R0) */
#define MQ2_ALARM_ON_RATIO      0.60f           /* Oran 0.60 altına düşerse DUMAN ALARMI aç */
#define MQ2_ALARM_OFF_RATIO     0.75f           /* Oran 0.75 üstüne çıkınca alarmı söndür (titreme önleme) */

/* Temiz hava taban çizgisi takibi (yalnızca otomatik R0 modunda, MQ2_R0_FIXED_KOHM = 0):
 * Kart dumanlı/gazlı ortamda açılırsa R0 yanlış (düşük) kilitlenir ve alarm hiç çalmayabilir.
 * Ayrıca yeni sensör ilk saatlerde ısındıkça temiz hava Rs değeri yavaşça yükselir.
 * Çözüm: Oran 1.05'in ÜSTÜNDEYKEN (hava referanstan daha temiz) R0 yavaşça Rs'ye doğru çekilir.
 * R0 asla AŞAĞI çekilmez -> gerçek duman taban çizgisine "yutulamaz", alarm körleşmez. */
#define MQ2_BASELINE_UP_RATIO   1.05f           /* Bu oranın üstünde temiz hava kabul edilir */
#define MQ2_BASELINE_TRACK_DIV  120.0f          /* Her 1 sn'de farkın 1/120'si kadar yaklaş (~2 dk zaman sabiti) */

/* Modül içi (static) kalıcı durum değişkenleri */
static uint8_t  s_sensorPresent  = 0U;          /* 1 = sensör bağlı ve ısınma sayacı çalışıyor */
static uint32_t s_presentStartMs = 0U;          /* Sensörün ilk algılandığı HAL_GetTick() anı */
static float    s_r0Kohm         = MQ2_R0_FIXED_KOHM; /* Temiz hava referans direnci R0 */
static float    s_calRsSum       = 0.0f;        /* Oto-kalibrasyon sırasında biriken Rs toplamı */
static uint16_t s_calSamples     = 0U;          /* Oto-kalibrasyona katılan geçerli örnek sayısı */
static uint8_t  s_alarmLatched   = 0U;          /* Histerezis için son alarm durumu (0 veya 1) */

/**
 * @brief  MQ-2 modülünün dahili zamanlayıcı ve kalibrasyon durumunu sıfırlar.
 */
void MQ2_Init(void)
{
    s_sensorPresent  = 0U;
    s_presentStartMs = 0U;
    s_r0Kohm         = MQ2_R0_FIXED_KOHM;
    s_calRsSum       = 0.0f;
    s_calSamples     = 0U;
    s_alarmLatched   = 0U;
}

/**
 * @brief  İstenirse dışarıdan (ör. kalibrasyon sonrası) temiz hava R0 değerini ayarlar.
 */
void MQ2_SetR0(float r0Kohm)
{
    if (r0Kohm > 0.1f) /* Mantıksız sıfır/negatif R0 girişini reddet */
    {
        s_r0Kohm = r0Kohm;
    }
}

/**
 * @brief  PA1 (SMOKE_ADC) kanalından MQ-2'yi okur, Rs/R0 hesaplar ve histerezisli alarm üretir.
 * @param  pReading  Sonuçların doldurulacağı yapı
 * @return HAL_OK = ADC okundu (durum pReading->status içinde); HAL_ERROR = ADC donanım hatası
 */
HAL_StatusTypeDef MQ2_Read(Mq2Reading_t *pReading)
{
    if (pReading == NULL) return HAL_ERROR; /* Boş adres koruması */

    /* Önce yapıyı temizle ki hata anında eski değer ekranda asılı kalmasın */
    pReading->pinVoltage   = 0.0f;
    pReading->aoVoltage    = 0.0f;
    pReading->rsKohm       = 0.0f;
    pReading->r0Kohm       = s_r0Kohm;
    pReading->ratio        = 0.0f;
    pReading->warmupRemSec = 0U;
    pReading->rawAvg       = 0U;
    pReading->rawSpread    = 0U;

    /* 1. ADIM: Ortak adc_util ile güncel VDDA gerilimini ölç */
    float vdda = 3.30f;
    if (AdcUtil_ReadVDDA(&vdda) != HAL_OK)
    {
        pReading->status = MQ2_STATUS_ADC_ERROR;
        return HAL_ERROR;
    }

    /* 2. ADIM: PA1 (ADC_CHANNEL_1) kanalından 32 örnek + yayılım oku */
    AdcStats_t stats = {0};
    if (AdcUtil_ReadChannel(ADC_CHANNEL_1, MQ2_ADC_SAMPLES, &stats) != HAL_OK)
    {
        pReading->status = MQ2_STATUS_ADC_ERROR;
        return HAL_ERROR;
    }

    pReading->rawAvg    = stats.rawAvg;
    pReading->rawSpread = stats.rawSpread;

    /* Pin gerilimini (0..2.96 V) ve bölücü düzeltmeli gerçek AO çıkışını (0..5.0 V) hesapla */
    pReading->pinVoltage = AdcUtil_RawToVoltage(stats.rawAvg, vdda);
    pReading->aoVoltage  = pReading->pinVoltage * MQ2_DIVIDER_GAIN;

    /* 3. ADIM: Gevşek kablo / aşırı parazit kontrolü */
    if (stats.rawSpread > MQ2_NOISE_SPREAD_MAX)
    {
        pReading->status = MQ2_STATUS_UNSTABLE;
        return HAL_OK;
    }

    /* 4. ADIM: Sensör takılı mı? (68k pull-down boş pini ~0 V'a çeker -> V_AO < MQ2_NO_SENSOR_VOLT (0.04 V; PA1'de ~0.024 V) = SENSOR YOK) */
    if (pReading->aoVoltage < MQ2_NO_SENSOR_VOLT)
    {
        /* Kablo söküldüyse ısınma ve oto-kalibrasyon durumunu sıfırla;
         * sensör sonra geri takılırsa soğuk ısıtıcıyla yanlış alarm çalmasın! */
        s_sensorPresent = 0U;
        s_calRsSum      = 0.0f;
        s_calSamples    = 0U;
        s_alarmLatched  = 0U;
        if (MQ2_R0_FIXED_KOHM <= 0.0f) s_r0Kohm = 0.0f;

        pReading->status = MQ2_STATUS_NO_SENSOR;
        return HAL_OK;
    }

    /* 5. ADIM: Üst sınır / 5V kısa devre kontrolü */
    if (pReading->aoVoltage >= MQ2_OVER_VOLT)
    {
        pReading->status = MQ2_STATUS_OUT_OF_RANGE;
        return HAL_OK;
    }

    /* 6. ADIM: Sensör direnci Rs hesabı: Rs = RL * (Vcc - V_AO) / V_AO */
    pReading->rsKohm = MQ2_RL_KOHM * ((MQ2_VCC_VOLT - pReading->aoVoltage) / pReading->aoVoltage);

    /* Sensör yeni algılandıysa ısınma zamanlayıcısını tam şu anda başlat */
    uint32_t nowMs = HAL_GetTick();
    if (s_sensorPresent == 0U)
    {
        s_sensorPresent  = 1U;
        s_presentStartMs = nowMs;
        s_calRsSum       = 0.0f;
        s_calSamples     = 0U;
        s_alarmLatched   = 0U;
    }

    /* 7. ADIM: 120 saniyelik ısınma süresi takibi (HAL_Delay yok!) */
    uint32_t elapsedSec = (nowMs - s_presentStartMs) / 1000U;
    if (elapsedSec < MQ2_WARMUP_SEC)
    {
        pReading->warmupRemSec = (uint16_t)(MQ2_WARMUP_SEC - elapsedSec);

        /* Isınmanın son 10 saniyesinde (110..120 s) temiz hava Rs örneklerini topla */
        if (MQ2_R0_FIXED_KOHM <= 0.0f && elapsedSec >= MQ2_AUTO_CAL_START_SEC)
        {
            s_calRsSum += pReading->rsKohm;
            s_calSamples++;
        }

        pReading->status = MQ2_STATUS_WARMING_UP;
        return HAL_OK;
    }

    /* Isınma yeni bittiyse ve sabit R0 girilmediyse toplanan temiz hava ortalamasını R0 olarak kilitle */
    if (s_r0Kohm <= 0.0f)
    {
        s_r0Kohm = (s_calSamples > 0U) ? (s_calRsSum / (float)s_calSamples) : pReading->rsKohm;
    }

    pReading->r0Kohm = s_r0Kohm;
    if (s_r0Kohm <= 0.01f) /* Sıfıra bölme emniyeti */
    {
        pReading->status = MQ2_STATUS_OUT_OF_RANGE;
        return HAL_OK;
    }

    /* 8. ADIM: Rs / R0 oranı ve histerezisli duman alarmı kararı */
    pReading->ratio = pReading->rsKohm / s_r0Kohm;

    if (s_alarmLatched == 0U)
    {
        /* Normal durumdayken oran 0.60 altına inerse alarmı kilitle */
        if (pReading->ratio < MQ2_ALARM_ON_RATIO)
        {
            s_alarmLatched = 1U;
        }
    }
    else
    {
        /* Alarmdayken sadece oran 0.75 üstüne çıkarsa normal duruma dön (histerezis bandı) */
        if (pReading->ratio > MQ2_ALARM_OFF_RATIO)
        {
            s_alarmLatched = 0U;
        }
    }

    /* 9. ADIM: Temiz hava taban çizgisini yalnızca YUKARI doğru yavaşça takip et (oto-R0 modunda) */
    if (MQ2_R0_FIXED_KOHM <= 0.0f && s_alarmLatched == 0U && pReading->ratio > MQ2_BASELINE_UP_RATIO)
    {
        s_r0Kohm += (pReading->rsKohm - s_r0Kohm) / MQ2_BASELINE_TRACK_DIV;
        pReading->r0Kohm = s_r0Kohm;
    }

    pReading->status = (s_alarmLatched != 0U) ? MQ2_STATUS_SMOKE_ALARM : MQ2_STATUS_NORMAL;
    return HAL_OK;
}

/**
 * @brief  MQ-2 durum kodunu okunabilir Türkçe metne çevirir.
 */
const char* MQ2_StatusToString(Mq2Status_t status)
{
    switch (status)
    {
        case MQ2_STATUS_NO_SENSOR:    return "SENSOR YOK (Acik Devre)";
        case MQ2_STATUS_WARMING_UP:   return "ISINIYOR (120 s)";
        case MQ2_STATUS_NORMAL:       return "TEMIZ HAVA";
        case MQ2_STATUS_SMOKE_ALARM:  return "DUMAN / GAZ ALARMI!";
        case MQ2_STATUS_OUT_OF_RANGE: return "ARALIK DISI";
        case MQ2_STATUS_UNSTABLE:     return "KARARSIZ / TEMASSIZLIK";
        case MQ2_STATUS_ADC_ERROR:    return "ADC HATASI";
        default:                      return "BILINMIYOR";
    }
}
