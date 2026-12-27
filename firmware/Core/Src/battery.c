/*
 * battery.c
 *
 *  Created on: 2 Kasım 2026
 *      Author: Görkem İÇBUDAK
 *	Ni-Cd İzleme Sistemi - 1S Dahili ADC Pil Ölçüm Modülü (PA0)
 * 	Ortak adc_util.h sürücüsünü kullanarak VREFINT (VDDA) + PA0 pil ölçümü yapar.
 */


#include "battery.h"    /* BatteryReading_t, BatteryStatus_t ve fonksiyon prototipleri için */
#include "adc_util.h"   /* Ortak VREFINT ve ADC1 kanal okuma fonksiyonları için */

#define BATTERY_ADC_SAMPLES     32U     /* 32 örnek ortalaması alarak ADC gürültüsünü bastır */
#define DIVIDER_COMPENSATION    1.01f   /* 1k seri + 100k pull-down kaybını geri ekle: (100k+1k)/100k = 1.01 */
#define NOISE_SPREAD_THRESHOLD  200U    /* 32 örnekte >200 LSB (~160 mV) sıçrama varsa gevşek kablo say */

/**
 * @brief  Pil modülü başlangıç fonksiyonu (modül standardı gereği bulunur).
 */
void Battery_Init(void)
{
    /* ADC1 donanımı zaten main.c içinde MX_ADC1_Init() ile başlatılıyor */
}

/**
 * @brief  Ni-Cd dinlenme geriliminden kaba doluluk yüzdesi (SOC %) hesaplar.
 *         Tablodaki iki nokta arasında doğrusal oran (interpolasyon) kurar.
 * @note   Ni-Cd gerilim eğrisi çok düz olduğu için bu tahmin ±%20-30 yaklaşıktır.
 */
uint8_t Battery_EstimateSOC(float voltage)
{
    /* Her satır: {gerilim (V), o gerilime karşılık gelen yaklaşık doluluk (%)} */
    typedef struct {
        float v;
        uint8_t soc;
    } SocPoint_t;

    /* static const: tablo RAM yerine doğrudan Flash bellekte saklanır (RAM tasarrufu) */
    static const SocPoint_t table[] = {
        {1.00f,   0},   /* 1.00 V ve altı -> %0 (boş) */
        {1.10f,  10},   /* 1.10 V         -> %10 */
        {1.18f,  25},   /* 1.18 V         -> %25 */
        {1.22f,  50},   /* 1.22 V         -> %50 (nominal orta nokta) */
        {1.26f,  75},   /* 1.26 V         -> %75 */
        {1.32f,  90},   /* 1.32 V         -> %90 */
        {1.38f, 100}    /* 1.38 V ve üstü -> %100 (dolu dinlenme) */
    };

    /* Tablonun toplam bayt boyutunu tek elemanın boyutuna bölerek eleman sayısını (7) bul */
    const int count = (int)(sizeof(table) / sizeof(table[0]));

    if (voltage <= table[0].v)         return 0U;   /* Alt sınırdan küçükse direkt %0 dön */
    if (voltage >= table[count - 1].v) return 100U; /* Üst sınırdan büyükse direkt %100 dön */

    /* Gerilimin tablodaki hangi iki nokta arasına düştüğünü bul */
    for (int i = 0; i < count - 1; i++)
    {
        if (voltage >= table[i].v && voltage <= table[i + 1].v)
        {
            /* İki nokta arasında yüzde kaç ilerlediğimizi hesapla (0.0 .. 1.0 arası) */
            float ratio = (voltage - table[i].v) / (table[i + 1].v - table[i].v);
            /* Alt noktanın SOC'sine bu oran kadar artış ekle */
            float soc   = (float)table[i].soc + ratio * (float)(table[i + 1].soc - table[i].soc);
            /* +0.5f: C dilinde tamsayıya çevirirken aşağı kırpmak yerine en yakın tam sayıya yuvarlar */
            return (uint8_t)(soc + 0.5f);
        }
    }
    return 0U; /* Güvenlik çıkışı (normalde buraya hiç düşülmez) */
}

/**
 * @brief  Önce VDDA'yı (VREFINT) ölçer, sonra PA0'dan 32 örnek alarak 1S pil durumunu hesaplar.
 * @param  pReading  Ölçüm sonuçlarının doldurulacağı yapının adresi
 * @return HAL_OK = ölçüm tamamlandı; HAL_ERROR = ADC donanım hatası oluştu
 */
HAL_StatusTypeDef Battery_Read(BatteryReading_t *pReading)
{
    if (pReading == NULL) return HAL_ERROR; /* Geçersiz/boş işaretçi gelirse çökmeyi önle */

    /* 1. ADIM: Ortak adc_util ile gerçek MCU besleme gerilimini (VDDA) kalibre et */
    if (AdcUtil_ReadVDDA(&pReading->vdda) != HAL_OK)
    {
        pReading->status = BATTERY_STATUS_ADC_ERROR; /* Hatayı gizleme, durum koduna işle */
        return HAL_ERROR;                            /* Çağıran fonksiyona da hatayı bildir */
    }

    /* 2. ADIM: PA0 (ADC_CHANNEL_0) kanalından 32 örnek al + min/max/yayılım ölç */
    AdcStats_t stats = {0};
    if (AdcUtil_ReadChannel(ADC_CHANNEL_0, BATTERY_ADC_SAMPLES, &stats) != HAL_OK)
    {
        pReading->status = BATTERY_STATUS_ADC_ERROR;
        return HAL_ERROR;
    }

    /* Teşhis ve kararsızlık takibi için ham istatistikleri sonuç yapısına kaydet */
    pReading->rawAverage = stats.rawAvg;
    pReading->rawMin     = stats.rawMin;
    pReading->rawMax     = stats.rawMax;

    /* Ham ADC ortalamasını gerçek VDDA ile Volta çevir, sonra 1k/100k bölücü kaybını düzelt */
    float pinVoltage  = AdcUtil_RawToVoltage(stats.rawAvg, pReading->vdda);
    pReading->voltage = pinVoltage * DIVIDER_COMPENSATION;

    /* 3. ADIM: Gevşek kablo / Temassızlık kontrolü (32 örnek arası çok dalgalıysa güvenme!) */
    if (stats.rawSpread > NOISE_SPREAD_THRESHOLD)
    {
        pReading->status     = BATTERY_STATUS_UNSTABLE; /* Ölçüm kararsız uyarısı */
        pReading->socPercent = 0U;                      /* Kararsız gerilimden sahte SOC üretme */
        return HAL_OK;                                  /* ADC çalıştı ama temas bozuk */
    }

    /* 4. ADIM: Fiziksel aralık ve Ni-Cd gerilim eşiklerine göre durum kodu belirle */
    if (pReading->voltage < 0.30f)
    {
        /* 100k pull-down direnci boş pini 0 V'a çeker -> <0.30 V ise pil takılı değildir */
        pReading->status     = BATTERY_STATUS_NO_CELL;
        pReading->voltage    = 0.0f; /* Ekranda 0.01 V gibi gürültü artığı görünmesin */
        pReading->socPercent = 0U;
    }
    else
    {
        /* Gerçek bir pil bağlı -> kaba doluluk tahmini ve voltaj bandı belirle */
        pReading->socPercent = Battery_EstimateSOC(pReading->voltage);

        if (pReading->voltage < 1.00f)
        {
            pReading->status = BATTERY_STATUS_CRITICAL_LOW; /* < 1.00 V: derin deşarj / ters kutuplanma riski */
        }
        else if (pReading->voltage < 1.15f)
        {
            pReading->status = BATTERY_STATUS_LOW;          /* 1.00 - 1.15 V: boş / düşük şarj */
        }
        else if (pReading->voltage <= 1.45f)
        {
            pReading->status = BATTERY_STATUS_NORMAL;       /* 1.15 - 1.45 V: sağlıklı çalışma bandı */
        }
        else if (pReading->voltage <= 1.70f)
        {
            pReading->status = BATTERY_STATUS_CHARGED;      /* 1.45 - 1.70 V: tam dolu / şarj sonu */
        }
        else
        {
            pReading->status = BATTERY_STATUS_OVERVOLTAGE;  /* > 1.70 V: tek Ni-Cd hücre için aşırı gerilim! */
        }
    }

    return HAL_OK;
}

/**
 * @brief  Sayısal durum kodunu (enum) ekranda/terminalde okunabilir Türkçe metne çevirir.
 *         Sabit "NORMAL" yazmak yasak olduğundan her durum buradan üretilir.
 */
const char* Battery_StatusToString(BatteryStatus_t status)
{
    switch (status)
    {
        case BATTERY_STATUS_NO_CELL:        return "HUCRE YOK (Acik Devre)";
        case BATTERY_STATUS_CRITICAL_LOW:   return "KRITIK DUSUK (Risk!)";
        case BATTERY_STATUS_LOW:            return "DUSUK (Sarj Gerekli)";
        case BATTERY_STATUS_NORMAL:         return "NORMAL";
        case BATTERY_STATUS_CHARGED:        return "TAM DOLU";
        case BATTERY_STATUS_OVERVOLTAGE:    return "ASIRI GERILIM!";
        case BATTERY_STATUS_UNSTABLE:       return "TEMASSIZLIK / KARARSIZ";
        case BATTERY_STATUS_ADC_ERROR:      return "DONANIM HATASI";
        default:                            return "BILINMIYOR";
    }
}

/**
 * @brief  BlackPill üzerindeki PC13 mavi LED'i HAL_Delay kullanmadan (bloklamadan) yönetir.
 * @note   PC13 aktif-düşüktür (active-low): GPIO_PIN_RESET (0 V) LED'i YAKAR, SET (3.3 V) SÖNDÜRÜR!
 */
void Battery_UpdateLED(BatteryStatus_t status)
{
    uint32_t tick = HAL_GetTick(); /* Sistem açılışından beri geçen milisaniye sayacı */
    GPIO_PinState ledState;

    switch (status)
    {
        case BATTERY_STATUS_NORMAL:
        case BATTERY_STATUS_CHARGED:
            /* Kalp atışı (sağlıklı): her 1000 ms'nin ilk 100 ms'si YANIK, 900 ms'si SÖNÜK */
            ledState = ((tick % 1000U) < 100U) ? GPIO_PIN_RESET : GPIO_PIN_SET;
            break;

        case BATTERY_STATUS_LOW:
        case BATTERY_STATUS_CRITICAL_LOW:
            /* Hızlı uyarı (düşük pil): her 250 ms'de 125 ms YANIK, 125 ms SÖNÜK (4 Hz) */
            ledState = ((tick % 250U) < 125U) ? GPIO_PIN_RESET : GPIO_PIN_SET;
            break;

        case BATTERY_STATUS_NO_CELL:
        case BATTERY_STATUS_OVERVOLTAGE:
        case BATTERY_STATUS_UNSTABLE:
        case BATTERY_STATUS_ADC_ERROR:
        default:
            /* Pil yok veya kritik donanım/temas hatası: LED SÜREKLİ YANIK kalır */
            ledState = GPIO_PIN_RESET;
            break;
    }

    /* Hesaplanan yeni durumu PC13 pinine uygula */
    HAL_GPIO_WritePin(STATUS_LED_GPIO_Port, STATUS_LED_Pin, ledState);
}
