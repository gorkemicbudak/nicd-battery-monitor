/*
 * rs485.c
 * Created on: 2 Aralık 2026
 *      Author: Görkem İÇBUDAK
 * USART1 kesmeli (HAL_UART_Transmit_IT) RS485 gönderim modülü (XY-485 uyumlu).
 * HAL_Delay kullanmaz; HAL_UART_TxCpltCallback ile bitişi kesme içinde yakalar.
 */

#include "rs485.h"
#include "usart.h"    /* CubeMX'in ürettiği huart1 yapısına erişmek için */
#include <string.h>   /* memcpy ve strlen fonksiyonları için */

#define RS485_TX_TIMEOUT_MS  100U  /* 256 B @ 115200 baud ~22 ms sürer; 100 ms üstü takılma sayılır */

/* Gönderim sürerken veriyi RAM'de sabit tutan özel tampon (çağıranın tamponu bozulsa bile etkilenmez) */
static uint8_t s_txBuf[RS485_TX_BUF_SIZE];

/* volatile ZORUNLUDUR: Bu değişkenler ana döngüde okunur, USART1 kesmesi (ISR) içinde değiştirilir!
 * volatile yazılmazsa derleyici optimizasyonu değişikliği göremeyebilir. */
static volatile uint8_t       s_txBusy    = 0U;                 /* 1 = gönderim devam ediyor */
static volatile uint32_t      s_txStartMs = 0U;                 /* Gönderimin başladığı ms zamanı */
static volatile uint32_t      s_txOkCount = 0U;                 /* Başarıyla biten paket sayacı */
static volatile uint32_t      s_txErrCount = 0U;                /* Hata/zaman aşımı sayacı */
static volatile Rs485Status_t s_status    = RS485_STATUS_IDLE;  /* Son durum kodu */

/**
 * @brief  RS485 yazılım durumlarını sıfırlar (USART1 donanımı MX_USART1_UART_Init ile açılır).
 */
void RS485_Init(void)
{
    s_txBusy     = 0U;
    s_txStartMs  = 0U;
    s_txOkCount  = 0U;
    s_txErrCount = 0U;
    s_status     = RS485_STATUS_IDLE;
}

/**
 * @brief  Verilen bayt dizisini USART1 kesmesiyle bloklamadan XY-485'e gönderir.
 * @param  pData  Gönderilecek verinin başlangıç adresi
 * @param  len    Bayt sayısı (1 .. RS485_TX_BUF_SIZE)
 * @return HAL_OK = gönderim başlatıldı; HAL_BUSY = hat meşgul; HAL_ERROR = parametre/UART hatası
 */
HAL_StatusTypeDef RS485_Send(const uint8_t *pData, uint16_t len)
{
    /* Geçersiz adres, sıfır uzunluk veya tampon aşımı kontrolü */
    if (pData == NULL || len == 0U || len > RS485_TX_BUF_SIZE)
    {
        return HAL_ERROR;
    }

    /* Önceki gönderim hâlâ sürüyor görünüyorsa zaman aşımı (100 ms) kontrolü yap */
    if (s_txBusy != 0U)
    {
        if ((HAL_GetTick() - s_txStartMs) > RS485_TX_TIMEOUT_MS)
        {
            /* Beklenmedik UART takılması -> mevcut transferi iptal edip hattı kurtar */
            (void)HAL_UART_AbortTransmit_IT(&huart1);
            s_txBusy = 0U;
            s_txErrCount++;
            s_status = RS485_STATUS_TIMEOUT;
        }
        else
        {
            /* Normal gönderim sürüyor -> işlemciyi kilitlemeden HAL_BUSY dön */
            s_status = RS485_STATUS_BUSY;
            return HAL_BUSY;
        }
    }

    /* Veriyi kendi static tamponumuza kopyala (arka planda güvenli gönderim için şart) */
    memcpy(s_txBuf, pData, len);

    /* Gönderim başlatılmadan ÖNCE meşgul bayrağını kaldır (yarış koşulunu / race condition önler) */
    s_txBusy    = 1U;
    s_txStartMs = HAL_GetTick();
    s_status    = RS485_STATUS_BUSY;

    /* Kesmeli gönderimi başlat: fonksiyon mikrosaniyeler içinde döner, baytlar kesmeyle gider */
    HAL_StatusTypeDef st = HAL_UART_Transmit_IT(&huart1, s_txBuf, len);
    if (st != HAL_OK)
    {
        /* Başlatma başarısız olduysa bayrağı hemen geri indir ve hatayı yukarı ilet */
        s_txBusy = 0U;
        s_txErrCount++;
        s_status = RS485_STATUS_UART_ERROR;
        return st;
    }

    return HAL_OK;
}

/**
 * @brief  Sonu '\0' ile biten C metnini (ör. "$NICD,...*CS\r\n") RS485'ten gönderir.
 */
HAL_StatusTypeDef RS485_SendString(const char *str)
{
    if (str == NULL) return HAL_ERROR;

    size_t len = strlen(str);
    if (len == 0U || len > RS485_TX_BUF_SIZE)
    {
        return HAL_ERROR;
    }

    return RS485_Send((const uint8_t *)str, (uint16_t)len);
}

bool RS485_IsBusy(void)
{
    return (s_txBusy != 0U);
}

Rs485Status_t RS485_GetStatus(void)
{
    return s_status;
}

const char* RS485_StatusToString(Rs485Status_t status)
{
    switch (status)
    {
        case RS485_STATUS_IDLE:       return "HAZIR";
        case RS485_STATUS_BUSY:       return "GONDERILIYOR";
        case RS485_STATUS_TX_OK:      return "GONDERILDI";
        case RS485_STATUS_UART_ERROR: return "UART HATASI";
        case RS485_STATUS_TIMEOUT:    return "ZAMAN ASIMI";
        default:                      return "BILINMIYOR";
    }
}

void RS485_GetStats(uint32_t *pTxOk, uint32_t *pTxErr)
{
    if (pTxOk  != NULL) *pTxOk  = s_txOkCount;
    if (pTxErr != NULL) *pTxErr = s_txErrCount;
}

/* ============================================================================
 * STM32 HAL UART KESME GERİ ÇAĞIRIMLARI (Callbacks)
 * HAL kütüphanesindeki __weak (zayıf) fonksiyonların yerine otomatik geçerler.
 * ============================================================================ */

/**
 * @brief  Son baytın son biti USART1'den fiziksel olarak çıktığında HAL tarafından otomatik çağrılır.
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) /* Sadece RS485'e bağlı USART1 için tepki ver */
    {
        s_txBusy = 0U;             /* Hat artık serbest, bir sonraki pakete hazır */
        s_txOkCount++;
        s_status = RS485_STATUS_TX_OK;
    }
}

/**
 * @brief  USART1'de gürültü/framing/overrun hatası oluşursa HAL tarafından çağrılır.
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        s_txBusy = 0U;             /* Kilitlenmeyi önlemek için meşgul bayrağını temizle */
        s_txErrCount++;
        s_status = RS485_STATUS_UART_ERROR;
    }
}
