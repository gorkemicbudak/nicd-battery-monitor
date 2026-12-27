/*
 * rs485.h
 * Created on: 2 Aralık 2026
 *      Author: Görkem İÇBUDAK
 * Ni-Cd İzleme Sistemi - RS485 (USART1 + XY-485) Kesmeli Sürücü
 * PA9 (RS485_TX) / PA10 (RS485_RX) @ 115200 8N1, NVIC Priority 2.
 * XY-485 modülü yön kontrolünü donanımsal otomatik yaptığı için DE pini kullanılmaz.
 */

#ifndef INC_RS485_H_
#define INC_RS485_H_

#include "main.h"    /* HAL_StatusTypeDef ve STM32F411 HAL tipleri için */
#include <stdint.h>  /* uint8_t, uint16_t, uint32_t için */
#include <stdbool.h> /* bool tipi için */

#define RS485_TX_BUF_SIZE   256U  /* Bir NICD v1 satırı en fazla ~120 B; 256 B güvenli tampon */

/* RS485 Gönderim Durum Kodları */
typedef enum {
    RS485_STATUS_IDLE = 0,        /* Hat boşta, yeni paket göndermeye hazır */
    RS485_STATUS_BUSY,            /* Önceki paket arka planda (kesmeyle) hâlâ gönderiliyor */
    RS485_STATUS_TX_OK,           /* Son gönderim hatasız tamamlandı */
    RS485_STATUS_UART_ERROR,      /* USART1 donanım/kesme hatası oluştu */
    RS485_STATUS_TIMEOUT          /* Gönderim 100 ms içinde bitmedi -> hat sıfırlandı */
} Rs485Status_t;

/* Modül Fonksiyon Prototipleri */
void              RS485_Init(void);
HAL_StatusTypeDef RS485_Send(const uint8_t *pData, uint16_t len);
HAL_StatusTypeDef RS485_SendString(const char *str);
bool              RS485_IsBusy(void);
Rs485Status_t     RS485_GetStatus(void);
const char*       RS485_StatusToString(Rs485Status_t status);
void              RS485_GetStats(uint32_t *pTxOk, uint32_t *pTxErr);

#endif /* INC_RS485_H_ */
