/*
 * telemetry.c
 * Created on: 1 Aralık 2026
 *      Author: Görkem İÇBUDAK
 * SystemData_t içindeki sayısal ölçümleri "$NICD,...*CS\r\n" metin çerçevesine çevirir.
 */

#include "telemetry.h"
#include <stdio.h>   /* snprintf (tampon içine güvenli metin yazma) fonksiyonu için */
#include <string.h>  /* memset (bellek alanını sıfırlama) fonksiyonu için */

/**
 * @brief  Her saniye yeni ölçümler doldurulmadan önce tüm yapıyı sıfırlar.
 *         Böylece okunmayan sensörün eski değeri veya rastgele RAM çöpü asla gönderilmez.
 */
void Telemetry_ResetData(SystemData_t *pData)
{
    if (pData == NULL) return;                 /* Geçersiz/boş adres geldiyse çökmeyi önle */
    memset(pData, 0, sizeof(SystemData_t));    /* Yapının tüm baytlarını 0 (ve tüm bool'ları false) yap */
}

/**
 * @brief  Verilen metindeki tüm karakterleri sırayla XOR işlemine sokup 1 baytlık doğrulama kodu üretir.
 *         Haberleşme hattında tek 1 bit bile bozulursa bu kod değişir ve PC hatayı anında fark eder.
 */
uint8_t Telemetry_CalcChecksum(const char *str, size_t len)
{
    uint8_t cs = 0U;            /* XOR toplamı her zaman 0'dan başlar (0 ^ x = x) */
    if (str == NULL) return 0U; /* Boş metin koruması */

    for (size_t i = 0; i < len; i++)
    {
        cs ^= (uint8_t)str[i];  /* '^=': Mevcut cs değerini sıradaki karakterin ASCII koduyla XOR'la */
    }
    return cs;                  /* 0x00 .. 0xFF arası 2 haneli hex doğrulama kodu döner */
}

/**
 * @brief  SystemData_t yapısından standart NICD v1 satırını oluşturup outBuf içine yazar.
 * @param  pData   Okunan tüm sensör verileri (const: bu fonksiyon veriyi sadece okur, değiştirmez)
 * @param  outBuf  Üretilen metnin yazılacağı karakter dizisi (tampon)
 * @param  outSize Tamponun toplam boyutu (bayt) - bellek taşmasını önlemek için şarttır
 * @return Yazılan karakter sayısı (> 0); tampon yetersiz veya hata varsa -1 döner.
 */
int Telemetry_BuildFrame(const SystemData_t *pData, char *outBuf, size_t outSize)
{
    /* Boş işaretçi geldiyse veya tampon en küçük çerçeveyi bile almayacak kadar küçükse çık */
    if (pData == NULL || outBuf == NULL || outSize < 64U) return -1;

    size_t pos = 0U; /* Tamponun şu an kaçıncı karakterinde olduğumuzu tutan imleç */
    int n;           /* Her snprintf çağrısının kaç karakter yazdığını tutar */

    /* 1. BAŞLIK: "$NICD,sıraNo,süreSaniye,hücreSayısı" yaz */
    n = snprintf(outBuf + pos, outSize - pos, "$NICD,%u,%lu,%u",
                 (unsigned)pData->seq,
                 (unsigned long)pData->uptimeSec,
                 (unsigned)pData->cellCount);
    /* snprintf hata verdiyse (n < 0) veya kalan alana sığmayıp kesildiyse (n >= kalan) iptal et */
    if (n < 0 || (size_t)n >= (outSize - pos)) return -1;
    pos += (size_t)n; /* İmleci yazılan karakter sayısı kadar ileri kaydır */

    /* 2. HÜCRELER (c1..c10): Her zaman 10 sütun yazılır ki PC tarafının sütun sırası hiç kaymasın */
    for (uint8_t i = 0U; i < TELEMETRY_MAX_CELLS; i++)
    {
        if (i < pData->cellCount && pData->cellValid[i])
        {
            /* Hücre mevcut ve geçerliyse milivolt değerini yaz (ör. ",1248") */
            n = snprintf(outBuf + pos, outSize - pos, ",%d", (int)pData->cellMv[i]);
        }
        else
        {
            /* Hücre takılı değil veya arızalıysa sadece virgül koy (boş sütun - asla sahte 0 basma!) */
            n = snprintf(outBuf + pos, outSize - pos, ",");
        }
        if (n < 0 || (size_t)n >= (outSize - pos)) return -1;
        pos += (size_t)n;
    }

    /* 3. PAKET TOPLAMI (mV) ve VDDA (mV) */
    if (pData->packValid)
    {
        n = snprintf(outBuf + pos, outSize - pos, ",%ld,%u",
                     (long)pData->packMv, (unsigned)pData->vddaMv);
    }
    else
    {
        /* Geçerli hücre yoksa paket sütunu boş bırakılır (",,"), yine de VDDA yazılır */
        n = snprintf(outBuf + pos, outSize - pos, ",,%u", (unsigned)pData->vddaMv);
    }
    if (n < 0 || (size_t)n >= (outSize - pos)) return -1;
    pos += (size_t)n;

    /* 4. BME280 ORTAM SENSÖRÜ: Sıcaklık (%.1f), Nem (%.1f), Basınç (%.1f) */
    if (pData->bmeValid)
    {
        n = snprintf(outBuf + pos, outSize - pos, ",%.1f,%.1f,%.1f",
                     pData->tempC, pData->humidityPct, pData->pressureHpa);
    }
    else
    {
        /* BME280 henüz bağlı değil veya koptuysa 3 boş sütun (", , ,") bırak */
        n = snprintf(outBuf + pos, outSize - pos, ",,,");
    }
    if (n < 0 || (size_t)n >= (outSize - pos)) return -1;
    pos += (size_t)n;

    /* 5. MQ-2 DUMAN ORANI (Rs/R0) ve 4 HANELİ HEX DURUM BAYRAKLARI (%04X) */
    if (pData->smokeValid)
    {
        n = snprintf(outBuf + pos, outSize - pos, ",%.2f,%04X",
                     pData->smokeRatio, (unsigned)pData->flags);
    }
    else
    {
        /* MQ-2 ısınıyorsa veya yoksa duman sütunu boş bırakılır, bayraklar yine de yazılır */
        n = snprintf(outBuf + pos, outSize - pos, ",,%04X", (unsigned)pData->flags);
    }
    if (n < 0 || (size_t)n >= (outSize - pos)) return -1;
    pos += (size_t)n;

    /* 6. CHECKSUM HESABI:
     * outBuf[0] '$' karakteridir; NMEA kuralına göre '$' hariç tutulduğu için
     * 'outBuf + 1U' (ikinci karakterden) başlanır ve 'pos - 1U' karakter hesaplanır. */
    uint8_t cs = Telemetry_CalcChecksum(outBuf + 1U, pos - 1U);

    /* 7. ÇERÇEVE SONU: '*' + 2 haneli büyük harf hex checksum + satır sonu (\r\n) ekle */
    n = snprintf(outBuf + pos, outSize - pos, "*%02X\r\n", (unsigned)cs);
    if (n < 0 || (size_t)n >= (outSize - pos)) return -1;
    pos += (size_t)n;

    return (int)pos; /* Gönderilecek toplam bayt sayısını çağırana bildir */
}
