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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "bme280.h"
#include "thermistor.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* Phase 6: tiered power state machine. Two tiers for this first pass -- an
   ACTIVE tier that does the full burst capture + sensor read + print, and a
   LOW-POWER tier that drops the MCU into STOP2 until LPTIM wakes it. */
typedef enum {
  ST_SAMPLE,   /* active tier: burst-capture both temp paths, then print */
  ST_SLEEP     /* low-power tier: STOP2 until the LPTIM periodic wake fires */
} app_state_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* Phase 5: number of ADC samples captured per DMA burst. Each of these is
   ALREADY a 256x hardware-oversampled value (see MX_ADC1_Init), so a 64-sample
   burst is 64 x 256 = 16384 underlying conversions. Half Word buffer (uint16_t)
   matches the CubeMX DMA data width; the shift-4 oversampled result maxes at
   ~65520, which fits 16 bits. */
#define ADC_BURST_N  64U

/* Phase 6: LPTIM1 periodic wake interval, in LSE ticks. LPTIM1 is clocked
   from LSE (32768 Hz, prescaler DIV1) which keeps running in STOP2, so this
   is the source that pulls the MCU back out of deep sleep. The counter wraps
   after (LPTIM_WAKE_PERIOD + 1) ticks:
     65535 -> 65536 / 32768 = ~2.0 s.
   The ARR register is 16-bit, so DIV1 caps the period at ~2 s. For a longer
   sleep, raise the LPTIM prescaler in CubeMX (e.g. DIV128 -> up to ~256 s). */
#define LPTIM_WAKE_PERIOD  65535U

/* Phase 7 IDD helper. When 1, the state machine NEVER enters STOP2 -- it loops
   the active tier (burst + dual-sensor read + print) continuously so a slow
   handheld DMM can settle on I_active. The DDM640 has no uA range (lowest DC
   range 200 mA, ~100 uA resolution), so the ~150 ms active window is too brief
   to catch directly; pinning the board active makes I_active a steady number.
   Set back to 0 for normal tiered operation and the Stop 2 / duty-cycle reads. */
#define IDD_ACTIVE_MEASURE  0

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

I2C_HandleTypeDef hi2c1;

LPTIM_HandleTypeDef hlptim1;

UART_HandleTypeDef hlpuart1;
UART_HandleTypeDef huart3;

OPAMP_HandleTypeDef hopamp1;

PCD_HandleTypeDef hpcd_USB_OTG_FS;

/* USER CODE BEGIN PV */
BME280 bme;
BME280_Reading reading;

/* Phase 5: DMA burst buffer + completion flag. adc_dma_done is set from the
   ADC conversion-complete callback (fired by the DMA transfer-complete IRQ) and
   cleared in the loop before each burst. Must be volatile: written in ISR
   context, read in the main loop. */
uint16_t adc_burst[ADC_BURST_N];
volatile uint8_t adc_dma_done = 0;

/* Phase 6: set to 1 in the LPTIM autoreload-match ISR (the wake source).
   volatile: written in ISR context, read in the main loop. */
volatile uint8_t lptim_woke = 0;

/* Phase 6: current tier of the power state machine. Start in ST_SAMPLE so the
   board takes one reading immediately on boot before its first sleep. */
app_state_t app_state = ST_SAMPLE;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_LPUART1_UART_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_USB_OTG_FS_PCD_Init(void);
static void MX_I2C1_Init(void);
static void MX_ADC1_Init(void);
static void MX_OPAMP1_Init(void);
static void MX_LPTIM1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* NOTE: on the NUCLEO-L4R5ZI the ST-Link virtual COM port is wired to
   LPUART1 (PG7/PG8), NOT USART3. printf must go out LPUART1. */
int _write(int file, char *ptr, int len)
{
  HAL_UART_Transmit(&hlpuart1, (uint8_t *)ptr, len, HAL_MAX_DELAY);
  return len;
}

/* Blink LD3 n times as a progress marker. Used to bisect where a hang occurs. */
static void BlinkMarker(int n)
{
  for (int i = 0; i < n * 2; i++)
  {
    HAL_GPIO_TogglePin(LD3_GPIO_Port, LD3_Pin);
    HAL_Delay(100);
  }
  HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_RESET);
  HAL_Delay(500);
}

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
  MX_DMA_Init();
  MX_LPUART1_UART_Init();
  MX_USART3_UART_Init();
  MX_USB_OTG_FS_PCD_Init();
  MX_I2C1_Init();
  MX_ADC1_Init();
  MX_OPAMP1_Init();
  MX_LPTIM1_Init();
  /* USER CODE BEGIN 2 */

  /* CubeMX generated LPUART1 at 209700 baud / 7-bit, which is not what the
     terminal expects. Re-init it at 115200 8N1. This lives inside a USER CODE
     block so it survives the next CubeMX regeneration. */
  hlpuart1.Init.BaudRate = 115200;
  hlpuart1.Init.WordLength = UART_WORDLENGTH_8B;
  if (HAL_UART_Init(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }

  /* MARKER 1: all MX_*_Init() calls survived. */
  BlinkMarker(5);

  setvbuf(stdout, NULL, _IONBF, 0);
  HAL_Delay(100);

  printf("\r\n--- BME280 init ---\r\n");

  /* MARKER 2: the first printf returned, so UART TX works. */
  BlinkMarker(2);

  if (BME280_Init(&bme, &hi2c1, BME280_I2C_ADDR) != HAL_OK)
  {
    printf("BME280 init FAILED\r\n");
    Error_Handler();
  }
  printf("BME280 init OK (chip id 0x60 confirmed, calibration loaded)\r\n");

  /* MARKER 3: sensor init completed without stalling. */
  BlinkMarker(3);

  /* Phase 4: bring up OPAMP1 (follower, buffering the NTC divider on PA0)
     and calibrate ADC1 before first use. Calibration must run before any
     conversion, or the oversampled result carries the ADC's offset error. */
  /* OPAMP1 bypassed: NTC divider is now wired direct to PA4/ADC_IN9, so the
     follower on PA0/PA3 is no longer in the signal chain. Leaving it stopped
     avoids any contention on shared analog resources. */
  // HAL_OPAMP_Start(&hopamp1);
  HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);

  printf("OPAMP1 + ADC1 started, calibration done\r\n");

  /* MARKER 4: analog bring-up complete. */
  BlinkMarker(4);

  /* Phase 6: start LPTIM1 free-running in interrupt mode. It generates an
     autoreload-match interrupt every ~2 s; that interrupt is what wakes the
     MCU out of STOP2 (see the ST_SLEEP state in the main loop). Started once
     here and runs continuously across every sleep/wake cycle. */
  if (HAL_LPTIM_Counter_Start_IT(&hlptim1, LPTIM_WAKE_PERIOD) != HAL_OK)
  {
    Error_Handler();
  }
  printf("LPTIM1 periodic wake armed (~2s)\r\n");

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    switch (app_state)
    {
    /* ==================== ACTIVE TIER ====================
       Full-speed wake window: burst-capture both temperature paths, run the
       stats + NTC conversion, read the BME280, print one line, then hand off
       to the low-power tier. This is the power-hungry state -- we want to
       spend as little wall-clock time here as possible. */
    case ST_SAMPLE:
    {
    /* Phase 7: stamp the active-window entry so we can print its real
       duration -- feeds the measured t_active into the I_avg duty-cycle math
       instead of the ~150 ms estimate. */
    uint32_t t_active_start = HAL_GetTick();

    /* Phase 5: capture a burst of ADC_BURST_N samples via DMA instead of a
       single polled read. The ADC free-runs (ContinuousConvMode) and each
       conversion triggers a DMA transfer; Normal-mode DMA stops after N and
       fires HAL_ADC_ConvCpltCallback, which sets adc_dma_done. */
    adc_dma_done = 0;
    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_burst, ADC_BURST_N) != HAL_OK)
    {
      printf("ADC DMA start error\r\n");
      Error_Handler();
    }

    /* Bounded wait on the completion flag so a stalled DMA can't hang the
       loop forever (same defensive spirit as the blink markers).
       Timeout must exceed the real burst duration, not just "feel generous":
       each buffer slot is a 256x-oversampled result (ADC_OVERSAMPLING_RATIO_256),
       each of those 256 sub-conversions costs (247.5 sample + 12.5 convert) =
       260 ADC clock cycles, and the ADC clock here is HCLK/4 = 120MHz/4 = 30MHz.
       -> 256 * 260 / 30e6 ~= 2.22 ms per output sample
       -> ADC_BURST_N(64) * 2.22 ms ~= 142 ms for the whole burst.
       300 ms gives >2x margin over that calculated worst case. */
    uint32_t t0 = HAL_GetTick();
    while (!adc_dma_done && (HAL_GetTick() - t0) < 300U)
    {
      /* spin */
    }

    /* Stop the ADC + DMA before the still free-running ADC can overrun the
       now-stopped Normal-mode DMA. */
    HAL_ADC_Stop_DMA(&hadc1);

    if (!adc_dma_done)
    {
      /* Diagnostic dump: read hardware state directly instead of guessing.
         CNDTR = DMA items still remaining to transfer (counts DOWN from
         ADC_BURST_N to 0; if it's stuck at ADC_BURST_N, the DMA never even
         started moving data -- request never reached it. If it's 0, the
         transfer actually finished and our IRQ/callback chain is the gap.
         Anything in between = it started but stalled partway.
         DMA1_ISR bits (masked to channel1's nibble, bits[3:0]):
           bit0 GIF1, bit1 TCIF1 (transfer complete), bit2 HTIF1, bit3 TEIF1 (error)
         ADC1 ISR bits (masked to low byte):
           bit0 ADRDY, bit2 EOC, bit3 EOS, bit4 OVR (overrun) */
      uint32_t cndtr = hdma_adc1.Instance->CNDTR;
      uint32_t dma_isr_ch1 = DMA1->ISR & 0xF;
      uint32_t adc_isr = hadc1.Instance->ISR & 0xFF;
      printf("ADC DMA timeout  CNDTR=%lu/%u DMA_ISR=0x%lX ADC_ISR=0x%lX  ",
             (unsigned long)cndtr, (unsigned)ADC_BURST_N,
             (unsigned long)dma_isr_ch1, (unsigned long)adc_isr);
    }
    else
    {
      /* Burst statistics. sum fits uint32_t: 64 * 65520 = 4193280 << 2^32.
         pp (peak-to-peak) is the residual spread AFTER 256x oversampling —
         a direct noise-floor figure to reuse in Phase 7 characterization. */
      uint32_t sum = 0;
      uint16_t vmin = 0xFFFF;
      uint16_t vmax = 0;
      for (uint32_t i = 0; i < ADC_BURST_N; i++)
      {
        uint16_t v = adc_burst[i];
        sum += v;
        if (v < vmin) { vmin = v; }
        if (v > vmax) { vmax = v; }
      }
      uint32_t mean = sum / ADC_BURST_N;
      printf("Traw_mean=%lu min=%u max=%u pp=%u  ",
             (unsigned long)mean, (unsigned)vmin, (unsigned)vmax,
             (unsigned)(vmax - vmin));

      /* Phase 4/5 integration: convert the burst-mean raw code through the
         NTC beta-equation driver. Single-point calibrated (R0/T0 anchored at
         22.8 C room temp, BME280 cross-check) with datasheet-nominal beta --
         see thermistor.h. Accurate near room temp; indicative further out. */
      float tntc = Thermistor_ConvertCode(mean);
      if (tntc <= THERM_INVALID_C)
      {
        printf("Tntc=INVALID(open/sat)  ");
      }
      else
      {
        printf("Tntc=%.2f C  ", tntc);
      }
    }

    if (BME280_ReadAll(&bme, &reading) == HAL_OK)
    {
      printf("T=%.2f C  RH=%.1f %%  P=%.1f hPa\r\n",
             reading.temperature_c, reading.humidity_rh, reading.pressure_hpa);
    }
    else
    {
      printf("BME280 read error\r\n");
    }
    HAL_GPIO_TogglePin(LD3_GPIO_Port, LD3_Pin);
    printf("t_active=%lu ms\r\n", (unsigned long)(HAL_GetTick() - t_active_start));
#if IDD_ACTIVE_MEASURE
      /* Pinned active for the DMM read -- never sleep. Flip flag back to 0
         for normal tiered operation once I_active is captured. */
      app_state = ST_SAMPLE;
#else
      app_state = ST_SLEEP;
#endif
      break;
    }

    /* ==================== LOW-POWER TIER (STOP2) ====================
       Deep sleep. LPTIM1 (LSE-clocked, still alive in STOP2) fires an
       autoreload-match interrupt ~every 2 s; that interrupt is what brings
       the core back. On exit from STOP2 the PLL is OFF and SYSCLK has fallen
       back to MSI, so SystemClock_Config() MUST run again to restore 120 MHz
       before any timed work (printf timing, HAL_GetTick, the ADC clock). */
    case ST_SLEEP:
    {
      printf("-> STOP2 (deep sleep, LPTIM wake in ~2s)\r\n");

      lptim_woke = 0;
      HAL_SuspendTick();                           /* stop SysTick so it can't wake us */
      HAL_PWREx_EnterSTOP2Mode(PWR_STOPENTRY_WFI); /* <-- core halts here until wake */
      SystemClock_Config();                        /* PLL was off in STOP2: restore clocks */
      HAL_ResumeTick();

      printf("<- wake (lptim_woke=%u)\r\n", (unsigned)lptim_woke);
      app_state = ST_SAMPLE;
      break;
    }
    }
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
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure LSE Drive Capability
  */
  HAL_PWR_EnableBkUpAccess();
  __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48|RCC_OSCILLATORTYPE_HSI
                              |RCC_OSCILLATORTYPE_LSE;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 2;
  RCC_OscInitStruct.PLL.PLLN = 30;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */
  /* NOTE: ClockPrescaler below is manually set to ADC_CLOCK_SYNC_PCLK_DIV4.
     The async modes (ADC_CLOCK_ASYNC_*) require PLLSAI1, which
     SystemClock_Config() does NOT enable -> HAL_ADC_Init() hangs.
     Synchronous mode runs the ADC off HCLK (already up). If a CubeMX
     regen resets the line below to an ASYNC value, change it back. */
  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = ENABLE;
  hadc1.Init.Oversampling.Ratio = ADC_OVERSAMPLING_RATIO_256;
  hadc1.Init.Oversampling.RightBitShift = ADC_RIGHTBITSHIFT_4;
  hadc1.Init.Oversampling.TriggeredMode = ADC_TRIGGEREDMODE_SINGLE_TRIGGER;
  hadc1.Init.Oversampling.OversamplingStopReset = ADC_REGOVERSAMPLING_CONTINUED_MODE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  /* FIX (Session 8): the NTC divider tap wire is physically in the Arduino
     header hole labeled "A4". On the Nucleo-144 (L4R5ZI), Arduino A4 does
     NOT route to PA4 -- it routes to PC1 = ADC1_IN2. (PA4/PA3 are only on
     the Morpho headers.) Earlier CHANNEL_8/CHANNEL_9 sampled unconnected
     PA3/PA4, so every burst read a floating pin -> flat ~6650. Point the ADC
     at the pin the wire is actually on: PC1 = ADC1_IN2 = ADC_CHANNEL_2. */
  sConfig.Channel = ADC_CHANNEL_2;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_247CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x00B01E60;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief LPTIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_LPTIM1_Init(void)
{

  /* USER CODE BEGIN LPTIM1_Init 0 */

  /* USER CODE END LPTIM1_Init 0 */

  /* USER CODE BEGIN LPTIM1_Init 1 */

  /* USER CODE END LPTIM1_Init 1 */
  hlptim1.Instance = LPTIM1;
  hlptim1.Init.Clock.Source = LPTIM_CLOCKSOURCE_APBCLOCK_LPOSC;
  hlptim1.Init.Clock.Prescaler = LPTIM_PRESCALER_DIV1;
  hlptim1.Init.Trigger.Source = LPTIM_TRIGSOURCE_SOFTWARE;
  hlptim1.Init.OutputPolarity = LPTIM_OUTPUTPOLARITY_HIGH;
  hlptim1.Init.UpdateMode = LPTIM_UPDATE_IMMEDIATE;
  hlptim1.Init.CounterSource = LPTIM_COUNTERSOURCE_INTERNAL;
  hlptim1.Init.Input1Source = LPTIM_INPUT1SOURCE_GPIO;
  hlptim1.Init.Input2Source = LPTIM_INPUT2SOURCE_GPIO;
  if (HAL_LPTIM_Init(&hlptim1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN LPTIM1_Init 2 */

  /* USER CODE END LPTIM1_Init 2 */

}

/**
  * @brief LPUART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_LPUART1_UART_Init(void)
{

  /* USER CODE BEGIN LPUART1_Init 0 */

  /* USER CODE END LPUART1_Init 0 */

  /* USER CODE BEGIN LPUART1_Init 1 */

  /* USER CODE END LPUART1_Init 1 */
  hlpuart1.Instance = LPUART1;
  hlpuart1.Init.BaudRate = 209700;
  hlpuart1.Init.WordLength = UART_WORDLENGTH_7B;
  hlpuart1.Init.StopBits = UART_STOPBITS_1;
  hlpuart1.Init.Parity = UART_PARITY_NONE;
  hlpuart1.Init.Mode = UART_MODE_TX_RX;
  hlpuart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  hlpuart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  hlpuart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  hlpuart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  hlpuart1.FifoMode = UART_FIFOMODE_DISABLE;
  if (HAL_UART_Init(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&hlpuart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&hlpuart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN LPUART1_Init 2 */

  /* USER CODE END LPUART1_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart3, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart3, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * @brief OPAMP1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_OPAMP1_Init(void)
{

  /* USER CODE BEGIN OPAMP1_Init 0 */

  /* USER CODE END OPAMP1_Init 0 */

  /* USER CODE BEGIN OPAMP1_Init 1 */

  /* USER CODE END OPAMP1_Init 1 */
  hopamp1.Instance = OPAMP1;
  hopamp1.Init.PowerSupplyRange = OPAMP_POWERSUPPLY_LOW;
  hopamp1.Init.Mode = OPAMP_FOLLOWER_MODE;
  hopamp1.Init.NonInvertingInput = OPAMP_NONINVERTINGINPUT_IO0;
  hopamp1.Init.PowerMode = OPAMP_POWERMODE_NORMALPOWER;
  hopamp1.Init.UserTrimming = OPAMP_TRIMMING_FACTORY;
  if (HAL_OPAMP_Init(&hopamp1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN OPAMP1_Init 2 */

  /* USER CODE END OPAMP1_Init 2 */

}

/**
  * @brief USB_OTG_FS Initialization Function
  * @param None
  * @retval None
  */
static void MX_USB_OTG_FS_PCD_Init(void)
{

  /* USER CODE BEGIN USB_OTG_FS_Init 0 */

  /* USER CODE END USB_OTG_FS_Init 0 */

  /* USER CODE BEGIN USB_OTG_FS_Init 1 */

  /* USER CODE END USB_OTG_FS_Init 1 */
  hpcd_USB_OTG_FS.Instance = USB_OTG_FS;
  hpcd_USB_OTG_FS.Init.dev_endpoints = 6;
  hpcd_USB_OTG_FS.Init.speed = PCD_SPEED_FULL;
  hpcd_USB_OTG_FS.Init.phy_itface = PCD_PHY_EMBEDDED;
  hpcd_USB_OTG_FS.Init.Sof_enable = ENABLE;
  hpcd_USB_OTG_FS.Init.low_power_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.lpm_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.battery_charging_enable = ENABLE;
  hpcd_USB_OTG_FS.Init.use_dedicated_ep1 = DISABLE;
  hpcd_USB_OTG_FS.Init.vbus_sensing_enable = ENABLE;
  if (HAL_PCD_Init(&hpcd_USB_OTG_FS) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USB_OTG_FS_Init 2 */

  /* USER CODE END USB_OTG_FS_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMAMUX1_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  HAL_PWREx_EnableVddIO2();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(USB_PowerSwitchOn_GPIO_Port, USB_PowerSwitchOn_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD3_Pin */
  GPIO_InitStruct.Pin = LD3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD3_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : USB_OverCurrent_Pin */
  GPIO_InitStruct.Pin = USB_OverCurrent_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USB_OverCurrent_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : USB_PowerSwitchOn_Pin */
  GPIO_InitStruct.Pin = USB_PowerSwitchOn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(USB_PowerSwitchOn_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* Configure PC1 as ANALOG for the NTC divider tap (ADC1_IN2).
     The NTC divider wire lands in the Arduino header hole labeled "A4",
     which on the Nucleo-144 (L4R5ZI) routes to PC1 = ADC1_IN2.
     Without this, PC1 stays a default digital input and loads the weak
     100k-source divider down to ~0.1V (measured), so the ADC reads a
     floating-looking flat value. GPIO_MODE_ANALOG makes the pin a true
     high-impedance analog input so the divider isn't dragged down.
     GPIOC clock is already enabled above. In USER CODE so it survives
     CubeMX regen; move this into the .ioc as a proper ADC channel/pin
     assignment when convenient. */
  GPIO_InitStruct.Pin = GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* Phase 7 GPIO hygiene: neutralize USB_OverCurrent to ANALOG.
     CubeMX generates it above as GPIO_MODE_INPUT/NOPULL -- a plain digital
     input with the Schmitt trigger live. In the battery-powered low-power
     role USB is never connected, so this pin floats and its input buffer can
     sit in its linear region and draw shoot-through current, inflating the
     Stop 2 figure. Analog mode disables the input buffer entirely (lowest-
     leakage state). The firmware never reads this pin, so there is zero
     functional loss. Re-asserted here in USER CODE so it overrides the
     generated INPUT config above and survives CubeMX regen. */
  GPIO_InitStruct.Pin = USB_OverCurrent_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USB_OverCurrent_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* Phase 5: ADC conversion-complete callback. Fired from the DMA1_Channel1 IRQ
   when the Normal-mode DMA has transferred all ADC_BURST_N samples. Runs in
   ISR context, so keep it trivial: just flag the main loop. */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance == ADC1)
  {
    adc_dma_done = 1;
  }
}

/* Phase 6: LPTIM1 autoreload-match callback. Fired from LPTIM1_IRQHandler each
   time the free-running counter wraps (~every 2 s). This is the interrupt that
   brings the core back out of STOP2. Keep it trivial -- just flag the loop. */
void HAL_LPTIM_AutoReloadMatchCallback(LPTIM_HandleTypeDef *hlptim)
{
  if (hlptim->Instance == LPTIM1)
  {
    lptim_woke = 1;
  }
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
  while (1)
  {
  }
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