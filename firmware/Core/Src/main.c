/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "i2c.h"
#include "iwdg.h"
#include "usart.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include <stdio.h>        /* printf fonksiyonu için */
#include <string.h>       /* memcpy (tampon kopyalama) için */
#include <stdbool.h>      /* bool, true, false tipleri için */
#include "usbd_cdc_if.h"  /* USB Sanal COM Port gönderim fonksiyonu için */
#include "adc_util.h"     /* Ortak VREFINT (VDDA) ve ADC1 kanal okuyucu */
#include "battery.h"      /* 1S dahili ADC (PA0) pil ölçüm modülü */
#include "bme280.h"       /* I2C1 ortam sıcaklık / nem / basınç sürücüsü */
#include "mq2.h"          /* PA1 duman / yanıcı gaz sürücüsü */
#include "rs485.h"        /* USART1 + XY-485 kesmeli RS485 gönderici */
#include "ads1115.h"      /* TI ADS1115 16-bit I2C ADC donanım sürücüsü */
#include "cells.h"        /* 1S..10S çok hücreli tarama ve kalibrasyon motoru */
#include "telemetry.h"    /* NICD v1 çerçeve üretici ve XOR checksum */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* Aktif seri hücre sayısı:
 * 1S testinde 1U bırak (ADS1115 yoksa PA0, varsa ADS1115 #1 kullanılır).
 * 2S -> 2U, 4S -> 4U, 10S -> 10U yapıp derlemen yeterli! */
#define APP_CELL_COUNT    1U

/* Kalibrasyon modu (yalnız 10S kalibrasyonunda 1U yap, APP_CELL_COUNT = 10U ile birlikte):
 * her saniye ham Tap gerilimlerini USB'ye "[KAL] T1=1.2487 ..." biçiminde yazar.
 * Katsayılar cells.c'ye işlendikten sonra yeniden 0U yapılır. */
#define APP_CAL_MODE      0U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/


/* USER CODE BEGIN PV */
extern USBD_HandleTypeDef hUsbDeviceFS; /* USB bağlantı ve meşguliyet durumuna erişmek için */
/* USER CODE END PV */


/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

static void System_ScanI2CBus(void);         /* Açılışta bağlı I2C sensörlerini listeler */
static void System_UpdateLED(uint16_t flags); /* Tüm sistem bayraklarına göre PC13 LED'i yönetir */
int _write(int file, char *ptr, int len);    /* USB CDC zaman aşımlı yazıcı (USER CODE 4) */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_USART1_UART_Init();
  MX_USB_DEVICE_Init();
  MX_IWDG_Init();
  /* USER CODE BEGIN 2 */

  /* Son sıfırlanma nedenini oku (24 saat testinde IWDG resetini yakalamak için) ve temizle */
  const char *resetCause = "GUC/USB";
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) != 0U)      resetCause = "WATCHDOG (IWDG) !";
  else if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST) != 0U)  resetCause = "YAZILIM";
  /* İlk enerjide (POR) BOR bayrağı da kalkar; POR, BOR'dan önce sorulmazsa her açılış "GUC DUSUMU" görünür */
  else if (__HAL_RCC_GET_FLAG(RCC_FLAG_PORRST) != 0U)  resetCause = "GUC/USB";
  else if (__HAL_RCC_GET_FLAG(RCC_FLAG_BORRST) != 0U)  resetCause = "GUC DUSUMU (BOR)";
  else if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST) != 0U)  resetCause = "NRST TUSU";
  __HAL_RCC_CLEAR_RESET_FLAGS();

  setvbuf(stdout, NULL, _IONBF, 0); /* printf tamponunu kapat: yazılar anında gönderilsin */
  HAL_IWDG_Refresh(&hiwdg);         /* Watchdog (~2 s) beslemesi: aşağıdaki 1 s bekleme öncesi */
  HAL_Delay(1000);                  /* Windows USB COM port ve sensör enerji oturma beklemesi */
  HAL_IWDG_Refresh(&hiwdg);

  printf("\r\n[NICD] Ni-Cd Monitor F411 v1.1.5 | SYSCLK=%lu MHz | Hedef=%uS | Reset=%s\r\n",
         HAL_RCC_GetSysClockFreq() / 1000000UL,
         (unsigned)APP_CELL_COUNT,
         resetCause);

  /* Tüm sensör ve haberleşme modüllerini başlat */
  Battery_Init();

  /* Besleme kontrolü: 3.3 V regülatörü arızalıysa (hat düşükse) açılışta uyar */
  float bootVdda = 0.0f;
  if (AdcUtil_ReadVDDA(&bootVdda) != HAL_OK) {
    printf("[NICD] UYARI: VDDA olculemedi\r\n");
  } else {
    printf("[NICD] VDDA=%u mV%s\r\n", (unsigned)(bootVdda * 1000.0f + 0.5f),
           (bootVdda < 3.10f || bootVdda > 3.50f) ? "  UYARI: 3.3 V hattini olc!" : "");
  }

  MQ2_Init();
  RS485_Init();
  Cells_Init(APP_CELL_COUNT);

  /* Açılışta I2C1 hattını tara (hangi ADS1115 ve BME280 adresleri bağlı göster) */
  System_ScanI2CBus();
  HAL_IWDG_Refresh(&hiwdg);

  /* BME280 varsa kalibrasyonunu oku ve ilk Forced Mode ölçümünü tetikle */
  if (BME280_Init() == HAL_OK) {
    printf("[NICD] BME280 hazir (Adres=0x%02X, ID=0x%02X)\r\n",
           (unsigned)BME280_GetDetectedAddress(), (unsigned)BME280_GetChipId());
  } else if (BME280_GetChipId() == 0x58U) { /* BMP280: nem sensörü yok, yanlış parça */
    printf("[NICD] YANLIS SENSOR: BMP280 (ID=0x58), nem olcmez!\r\n");
  } else if (BME280_GetChipId() != 0U) {    /* Cevap var ama başlatma tamamlanamadı */
    printf("[NICD] BME280 hazir degil (ID=0x%02X), tekrar denenecek\r\n", (unsigned)BME280_GetChipId());
  } else {
    printf("[NICD] BME280 bulunamadi (takilinca otomatik taninacak)\r\n");
  }

  /* 1S modunda ADS1115 #1 (0x48) yoksa PA0 dahili ADC; varsa veya >1S ise ADS1115 kullan */
  bool useAds = (APP_CELL_COUNT > 1U) || Cells_IsPrimaryAdsPresent();
  printf("[NICD] Hucre kaynagi: %s\r\n", useAds ? "ADS1115 (I2C)" : "Dahili ADC (PA0 - 1S)");

  if (useAds) {
    Cells_StartScan(); /* İlk saniyede taze veri olması için açılış taramasını başlat */
  }

  uint32_t lastTick      = HAL_GetTick(); /* 1 saniyelik sabit periyot zamanlayıcısı */
  uint32_t seconds       = 0U;            /* Açılıştan beri geçen süre (saniye) */
  uint16_t seq           = 0U;            /* Paket sıra numarası (1..65535 -> 0 döner) */
  uint16_t lastFlags     = 0U;            /* LED desenine yön veren son sistem bayrakları */
  bool     scanTriggered = false;         /* 800. ms'de sıradaki ADS taraması başladı mı? */
  bool     rs485Fault    = false;         /* RS485 gönderim hatası bildirildi mi? (aynı hata her saniye yazılmasın) */
  uint8_t  adsFailCount  = 0U;            /* 1S modunda ADS1115 #1 ardışık hata sayacı (PA0'a geri dönüş) */

  BatteryReading_t battery = {0};
  Bme280Reading_t  bme     = {0};
  Mq2Reading_t     mq2     = {0};
  CellsReading_t   cells   = {0};
  SystemData_t     sysData;
  /* static: 192 B metin tamponunu Stack yerine ana RAM'de tutar (Stack taşmasını önler) */
  static char frameBuf[TELEMETRY_MAX_FRAME_LEN];

  /* USER CODE END 2 */


  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    /* 0. Watchdog'u besle: döngü 1.36 s'den (LSI en hızlı) uzun takılırsa MCU kendini sıfırlar */
    HAL_IWDG_Refresh(&hiwdg);

    /* 1. Bloklamayan ADS1115 tarama motorunu her döngüde 1 adım ilerlet (HAL_Delay yok!) */
    if (useAds) {
      Cells_Task();
    }

    uint32_t elapsedMs = HAL_GetTick() - lastTick;

    /* 2. 800. milisaniyede yeni ADS1115 taramasını başlat (~90 ms sürer -> 1000. ms'de taze!) */
    if (useAds && !scanTriggered && elapsedMs >= 800U) {
      Cells_StartScan();
      scanTriggered = true;
    }

    /* 3. Her 1000 ms'de (1 Hz) tüm sensörleri topla, çerçeveyi oluştur ve USB + RS485'e gönder */
    if (elapsedMs >= 1000U) {
      lastTick     += 1000U;      /* Kaymasız sabit 1 Hz periyot */
      scanTriggered = false;
      seconds++;
      seq++;

      /* Paketi sıfırla: okunmayan sensörün eski değeri veya RAM çöpü asla gönderilmez */
      Telemetry_ResetData(&sysData);
      sysData.seq       = seq;
      sysData.uptimeSec = seconds;

      /* 1S modundayken ADS1115 #1 sonradan takıldıysa otomatik ADS1115'e geç */
      if (!useAds && (APP_CELL_COUNT == 1U) && Cells_IsPrimaryAdsPresent()) {
        useAds = true;
        Cells_StartScan();
      }

      /* --- A) HÜCRE GERİLİMLERİ VE MCU VDDA ÖLÇÜMÜ --- */
      if (useAds) {
        Cells_GetReading(&cells);

        /* 1S modunda ADS1115 #1 sonradan sökülürse 3 ardışık hatalı taramadan sonra
         * otomatik olarak dahili PA0 ölçümüne geri dön (takılınca yukarıdaki kontrol yeniden geçer). */
        if (APP_CELL_COUNT == 1U && cells.scanComplete) {
          adsFailCount = cells.moduleOk[0] ? 0U : (uint8_t)(adsFailCount + 1U);
          if (adsFailCount >= 3U) {
            adsFailCount = 0U;
            useAds       = false;
            Cells_Init(APP_CELL_COUNT);        /* Yarım kalan taramayı ve eski sonucu temizle */
            memset(&cells, 0, sizeof(cells));
            printf("[NICD] ADS1115 #1 yanit vermiyor -> Dahili ADC (PA0 - 1S) moduna donuldu\r\n");
          }
        }
      }

      if (useAds && (cells.scanComplete || APP_CELL_COUNT > 1U)) {
        /* ADS1115 modunda da teşhis için gerçek VDDA gerilimini ölç */
        float vdda = 0.0f;
        if (AdcUtil_ReadVDDA(&vdda) == HAL_OK) {
          sysData.vddaMv = (uint16_t)(vdda * 1000.0f + 0.5f);
        } else {
          sysData.flags |= TLM_FLAG_ADC_ERR;
        }

        /* Tarama bu saniyeye yetişmediyse (ör. I2C hattı kilitli) eldeki sonuç eskidir:
         * eski gerilimi yeniymiş gibi gönderme, sütunları boş bırak ve ADS hatası bildir */
        bool scanLate = Cells_IsScanBusy();

        /* Arka planda tamamlanmış son 1S..10S taramasını telemetri paketine aktar */
        sysData.cellCount = cells.activeCount;
        for (uint8_t i = 0U; i < cells.activeCount && i < TELEMETRY_MAX_CELLS; i++) {
          sysData.cellMv[i]    = cells.cellMv[i];
          sysData.cellValid[i] = cells.cellValid[i] && !scanLate;
        }
        sysData.packMv    = cells.packMv;
        sysData.packValid = cells.packValid && !scanLate;

        if (cells.anyAdsError || scanLate) sysData.flags |= TLM_FLAG_ADS_ERR;
        if (cells.anyCellFault)   sysData.flags |= TLM_FLAG_CELL_FAULT;
        if (cells.anyCellLow)     sysData.flags |= TLM_FLAG_CELL_LOW;
        if (cells.anyCellHigh)    sysData.flags |= TLM_FLAG_CELL_HIGH;
        if (cells.imbalanceAlarm) sysData.flags |= TLM_FLAG_CELL_IMBALANCE;
      } else {
        /* 1S Dahili ADC (PA0) modu: ADS1115 henüz bağlı değilken devrededir */
        sysData.cellCount = 1U;
        if (Battery_Read(&battery) == HAL_OK) {
          sysData.vddaMv = (uint16_t)(battery.vdda * 1000.0f + 0.5f);
          switch (battery.status) {
            case BATTERY_STATUS_NO_CELL:
            case BATTERY_STATUS_UNSTABLE:
              sysData.flags |= TLM_FLAG_CELL_FAULT;
              break;
            case BATTERY_STATUS_ADC_ERROR:
              sysData.flags |= (uint16_t)(TLM_FLAG_ADC_ERR | TLM_FLAG_CELL_FAULT);
              break;
            case BATTERY_STATUS_CRITICAL_LOW:
            case BATTERY_STATUS_LOW:
            case BATTERY_STATUS_NORMAL:
            case BATTERY_STATUS_CHARGED:
            case BATTERY_STATUS_OVERVOLTAGE:
            {
              int16_t cellMv = (int16_t)(battery.voltage * 1000.0f + 0.5f);
              sysData.cellMv[0]    = cellMv;
              sysData.cellValid[0] = true;
              sysData.packMv       = (int32_t)cellMv;
              sysData.packValid    = true;

              if (battery.status == BATTERY_STATUS_CRITICAL_LOW) {
                sysData.flags |= TLM_FLAG_CELL_LOW;
              } else if (battery.status == BATTERY_STATUS_OVERVOLTAGE) {
                sysData.flags |= (uint16_t)(TLM_FLAG_CELL_HIGH | TLM_FLAG_CELL_FAULT);
              } else if (cellMv > 1600) {
                sysData.flags |= TLM_FLAG_CELL_HIGH;
              }
              break;
            }
            default:
              sysData.flags |= TLM_FLAG_CELL_FAULT;
              break;
          }
        } else {
          sysData.flags |= (uint16_t)(TLM_FLAG_ADC_ERR | TLM_FLAG_CELL_FAULT);
        }
      }

      /* --- B) BME280 ORTAM SENSÖRÜ (Sıcaklık / Nem / Basınç) --- */
      if (BME280_Read(&bme) == HAL_OK && bme.status == BME280_STATUS_OK) {
        sysData.tempC       = bme.temperatureC;
        sysData.humidityPct = bme.humidityPct;
        sysData.pressureHpa = bme.pressureHpa;
        sysData.bmeValid    = true;
      } else if (bme.status != BME280_STATUS_BUSY) {
        /* İlk hazırlık anı (BUSY) dışındaki tüm hata/yok durumlarında BME_ERR bayrağını yak */
        sysData.flags |= TLM_FLAG_BME_ERR;
      }

      /* --- C) MQ-2 DUMAN / YANICI GAZ SENSÖRÜ (PA1) --- */
      if (MQ2_Read(&mq2) == HAL_OK) {
        switch (mq2.status) {
          case MQ2_STATUS_NORMAL:
            sysData.smokeRatio = mq2.ratio;
            sysData.smokeValid = true;
            break;
          case MQ2_STATUS_SMOKE_ALARM:
            sysData.smokeRatio = mq2.ratio;
            sysData.smokeValid = true;
            sysData.flags     |= TLM_FLAG_SMOKE_ALARM; /* Kritik duman alarmı! */
            break;
          case MQ2_STATUS_WARMING_UP:
            sysData.flags |= TLM_FLAG_MQ2_WARMUP;      /* İlk 120 s ısınma süreci */
            break;
          case MQ2_STATUS_ADC_ERROR:
            sysData.flags |= (uint16_t)(TLM_FLAG_ADC_ERR | TLM_FLAG_MQ2_ERR);
            break;
          case MQ2_STATUS_NO_SENSOR:
          case MQ2_STATUS_OUT_OF_RANGE:
          case MQ2_STATUS_UNSTABLE:
          default:
            sysData.flags |= TLM_FLAG_MQ2_ERR;
            break;
        }
      } else {
        sysData.flags |= (uint16_t)(TLM_FLAG_ADC_ERR | TLM_FLAG_MQ2_ERR);
      }

      /* --- D) NICD v1 ÇERÇEVESİNİ ÜRET VE RS485 + USB CDC'YE PARALEL GÖNDER --- */
      lastFlags = sysData.flags;
      int frameLen = Telemetry_BuildFrame(&sysData, frameBuf, sizeof(frameBuf));
      if (frameLen > 0) {
        /* XY-485 üzerinden kesmeli (~10 us) gönderim; hata yalnız başladığında ve bittiğinde USB'ye yazılır */
        bool rs485Failed = (RS485_SendString(frameBuf) != HAL_OK);
        if (rs485Failed != rs485Fault) {
          rs485Fault = rs485Failed;
          printf("[NICD] RS485 gonderimi: %s\r\n", rs485Failed ? "HATA" : "duzeldi");
        }
        (void)_write(1, frameBuf, frameLen); /* USB CDC: tek parça, en fazla 20 ms (USB yoksa 0 ms) */
      }

#if (APP_CAL_MODE == 1U)
      /* Ham Tap gerilimleri: s_tapCal katsayıları 1.0 / 0.0 iken Excel'deki V_raw sütununa yazılır */
      if (useAds && cells.scanComplete) {
        static char calBuf[192];
        size_t calPos = (size_t)snprintf(calBuf, sizeof(calBuf), "[KAL]");
        for (uint8_t i = 0U; i < cells.activeCount && calPos < (sizeof(calBuf) - 16U); i++) {
          calPos += (size_t)snprintf(calBuf + calPos, sizeof(calBuf) - calPos, " T%u=%.4f",
                                     (unsigned)(i + 1U), (double)cells.tapVolt[i]);
        }
        calPos += (size_t)snprintf(calBuf + calPos, sizeof(calBuf) - calPos, "\r\n");
        (void)_write(1, calBuf, (int)calPos);
      }
#endif
    }

    /* 4. PC13 mavi LED'i tüm sistemin en kritik durumuna göre bloklamadan güncelle */
    System_UpdateLED(lastFlags);
  }
  /* USER CODE END 3 */
  }


/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 192;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/**
 * @brief  printf çıktısını USB Sanal COM Port üzerinden zaman aşımlı gönderir.
 *         USB bağlı değilse veya terminal kapalıysa işlemciyi kilitlemez.
 */
int _write(int file, char *ptr, int len)
{
    static uint8_t usbTxBuf[256];  /* USB gönderimi sürerken veriyi RAM'de sabit tutan tampon */
    static uint8_t usbStalled = 0; /* 1 ise PC tarafında seri port kapalı/okunmuyor demektir */
    (void)file;                    /* Kullanılmayan parametre uyarısını sustur */

    if (len <= 0) return 0; /* Gönderilecek veri yoksa çık */

    /* USB PC'ye bağlı değilse (ör. adaptörle besleniyorsa) yazıyı at, kilitlenme */
    if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) return len;

    /* USB CDC meşguliyet (TxState) bilgisine eriş */
    USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if (hcdc == NULL) return len; /* USB sınıfı henüz hazır değilse çık */

    int sent = 0;
    while (sent < len)
    {
        /* Daha önce zaman aşımı olduysa ve hat hâlâ meşgulse beklemeden çık (0 ms) */
        if (usbStalled && hcdc->TxState != 0U) return len;
        usbStalled = 0; /* Port açılınca normal gönderime dön */

        uint32_t t0 = HAL_GetTick(); /* Zaman aşımı sayacını başlat */
        while (hcdc->TxState != 0U)  /* Önceki USB paketi bitene kadar bekle */
        {
            if ((HAL_GetTick() - t0) > 20U) /* 20 ms içinde gitmediyse terminal kapalıdır */
            {
                usbStalled = 1;
                return len;
            }
        }

        /* 256 baytlık güvenli parçalara bölüp statik tampona kopyala ve gönder */
        uint16_t chunk = (uint16_t)(((len - sent) > (int)sizeof(usbTxBuf)) ? sizeof(usbTxBuf) : (len - sent));
        memcpy(usbTxBuf, ptr + sent, chunk);
        if (CDC_Transmit_FS(usbTxBuf, chunk) != USBD_OK) return len;
        sent += chunk;
    }
    return len;
}
/**
 * @brief  Açılışta I2C1 hattındaki tüm 7-bit adresleri (0x08..0x77) tarar
 *         ve bulunan sensörleri USB debug ekranına listeler.
 */
static void System_ScanI2CBus(void)
{
    uint8_t found = 0U;
    printf("[NICD] I2C1 tarama basliyor...\r\n");

    for (uint8_t addr = 0x08U; addr <= 0x77U; addr++)
    {
        HAL_StatusTypeDef st = HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(addr << 1), 1U, 5U);
        if (st == HAL_BUSY)
        {
            /* Hat fiziksel olarak kilitliyse (ör. SDA/SCL kısa devre) 112 adreste bekleyip 2.8 sn kaybetme */
            printf("[NICD]   -> I2C1 hatti mesgul (BUSY), donanim sifirlandi\r\n");
            HAL_I2C_DeInit(&hi2c1);
            MX_I2C1_Init();
            return;
        }
        if (st == HAL_OK)
        {
            const char *name = "Bilinmeyen";
            if (addr == ADS1115_ADDR_MOD1) name = "ADS1115 #1 (Tap 1-4)";
            else if (addr == ADS1115_ADDR_MOD2) name = "ADS1115 #2 (Tap 5-8)";
            else if (addr == ADS1115_ADDR_MOD3) name = "ADS1115 #3 (Tap 9-10)";
            else if (addr == 0x76U || addr == 0x77U) name = "BME280/BMP280";

            printf("[NICD]   -> I2C bulundu: 0x%02X (%s)\r\n", (unsigned)addr, name);
            found++;
        }
    }

    if (found == 0U)
    {
        printf("[NICD]   -> I2C1 hattinda cihaz yok (sensorler henuz bagli degil)\r\n");
    }
}

/**
 * @brief  PC13 mavi LED'i (aktif-düşük) tüm sistem bayraklarına göre yönetir.
 *         Öncelik sırası: Duman Alarmı > Donanım/Hücre Arızası > Uyarı > Isınma > Normal.
 */
static void System_UpdateLED(uint16_t flags)
{
    uint32_t tick = HAL_GetTick();
    GPIO_PinState ledState;

    if ((flags & TLM_FLAG_SMOKE_ALARM) != 0U)
    {
        /* ACİL DUMAN ALARMI: Çok hızlı flaş (100 ms periyot = 10 Hz) */
        ledState = ((tick % 100U) < 50U) ? GPIO_PIN_RESET : GPIO_PIN_SET;
    }
    else if ((flags & (TLM_FLAG_CELL_FAULT | TLM_FLAG_ADS_ERR | TLM_FLAG_ADC_ERR)) != 0U)
    {
        /* KRİTİK ARIZA (Pil yok / ADS kopuk / ADC hatası): Sürekli YANIK */
        ledState = GPIO_PIN_RESET;
    }
    else if ((flags & (TLM_FLAG_CELL_LOW | TLM_FLAG_CELL_HIGH |
                       TLM_FLAG_CELL_IMBALANCE | TLM_FLAG_BME_ERR | TLM_FLAG_MQ2_ERR)) != 0U)
    {
        /* UYARI (Düşük/yüksek hücre, dengesizlik veya BME/MQ2 yok): Hızlı yanıp sönme (4 Hz) */
        ledState = ((tick % 250U) < 125U) ? GPIO_PIN_RESET : GPIO_PIN_SET;
    }
    else if ((flags & TLM_FLAG_MQ2_WARMUP) != 0U)
    {
        /* MQ-2 ISINIYOR (başka hata yok): Orta tempo (2 Hz) */
        ledState = ((tick % 500U) < 250U) ? GPIO_PIN_RESET : GPIO_PIN_SET;
    }
    else
    {
        /* SİSTEM %100 SAĞLIKLI (flags == 0): Sakin kalp atışı (1 sn'de 100 ms yanık) */
        ledState = ((tick % 1000U) < 100U) ? GPIO_PIN_RESET : GPIO_PIN_SET;
    }

    HAL_GPIO_WritePin(STATUS_LED_GPIO_Port, STATUS_LED_Pin, ledState);
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  /* Watchdog henüz başlamamış olabilir: sonsuza dek kilitlenmek yerine kısa bekleyip yeniden başla.
   * Sonraki açılışta Reset=YAZILIM görünür. */
  for (volatile uint32_t n = 0U; n < 3000000U; n++) { }
  NVIC_SystemReset();
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
