/**
 * @file  murmur_loco.c
 * @brief Murmur ranging core (firmware/murmur_uwb) on the Crazyflie Loco
 *        deck (DWM1000): deck driver, Decawave driver port (SPI, sleep,
 *        mutex), DW1000 IRQ, and the radio-time alarm of mu_platform.h on
 *        TIM12. Replaces Bitcraze's locodeck driver (CONFIG_DECK_LOCO off).
 *
 * Mirrors firmware/sitl/murmur_node/murmur_node_sitl.c: one task waits for
 * two notifications, the radio IRQ (EXTI on the deck IRQ pin) and the alarm
 * (TIM12 compare), and calls mu_on_irq() / mu_on_alarm(). Every DW1000
 * access happens in that task (the app hooks run there too), so the
 * Decawave mutex is a no-op.
 *
 * Alarm: mu_plat_alarm_at(dw_time) reads the radio clock (one SPI read),
 * converts the remaining radio ticks to microseconds and sets a TIM12
 * compare (1 MHz, 16 bit; long waits are chained in 50 ms chunks). The core
 * only needs ~10 us (it wakes tx_prep_lead_us = 800 us before a delayed TX);
 * the two clocks differ by tens of ppm, i.e. < 1 us over a 50 ms wait.
 */
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "deck.h"
#include "stm32fxxx.h"
#include "nvicconf.h"
#include "console.h"
#include "configblock.h"
#include "param.h"
#include "log.h"

#include "deca_types.h"
#include "deca_device_api.h"
#include "deca_regs.h"

#include "mu_platform.h"
#include "mu_protocol.h"
#include "murmur_loco.h"

/* ------------------------------------------------------------ pins (as Bitcraze locodeck.c) */
#define CS_PIN DECK_GPIO_IO1
#ifdef CONFIG_DECK_LOCODECK_USE_ALT_PINS
  #define GPIO_PIN_IRQ    DECK_GPIO_IO2
  #ifndef CONFIG_LOCODECK_ALT_PIN_RESET
    #define GPIO_PIN_RESET  DECK_GPIO_IO3
  #else
    #define GPIO_PIN_RESET  DECK_GPIO_IO4
  #endif
  #define EXTI_PortSource EXTI_PortSourceGPIOB
  #define EXTI_PinSource  EXTI_PinSource5
  #define EXTI_LineN      EXTI_Line5
#else
  #define GPIO_PIN_IRQ    DECK_GPIO_RX1
  #define GPIO_PIN_RESET  DECK_GPIO_TX1
  #define EXTI_PortSource EXTI_PortSourceGPIOC
  #define EXTI_PinSource  EXTI_PinSource11
  #define EXTI_LineN      EXTI_Line11
#endif

#define NOTIFY_IRQ    0x01u
#define NOTIFY_ALARM  0x02u

#define MU_TASK_PRI        4
#define MU_TASK_STACK      (6 * configMINIMAL_STACK_SIZE)

#define DW_TICKS_PER_US    63897.6         /* 499.2 MHz x 128 */
#define ALARM_MIN_US       15u             /* closer than this: fire now */
#define ALARM_CHUNK_US     50000u

static TaskHandle_t muTask;
static bool isInit;
static mu_config_t cfg;
static uint8_t logLevel;                   /* param murmur.logLvl: 0 events, 1 all */
static uint32_t irqCount, alarmCount, alarmLate;

/* channel 2, PRF 64 MHz, preamble 512, PAC 16, code 9, 6.8 Mb/s (= SITL) */
static dwt_config_t radioConfig = {
  2, DWT_PRF_64M, DWT_PLEN_512, DWT_PAC16, 9, 9, 1, DWT_BR_6M8, DWT_PHRMODE_STD,
  (512 + 1 + 8 - 16)
};

/* ------------------------------------------------------------ Decawave driver port */
static uint8_t spiTx[300];
static uint8_t spiRx[300];
static uint16_t spiSpeed = SPI_BAUDRATE_2MHZ;   /* <= 3 MHz until the PLL locks */

int writetospi(uint16 headerLength, const uint8 *headerBuffer, uint32 bodylength, const uint8 *bodyBuffer)
{
  if ((uint32_t)headerLength + bodylength > sizeof(spiTx)) {
    return -1;
  }
  spiBeginTransaction(spiSpeed);
  digitalWrite(CS_PIN, LOW);
  memcpy(spiTx, headerBuffer, headerLength);
  memcpy(spiTx + headerLength, bodyBuffer, bodylength);
  spiExchange(headerLength + bodylength, spiTx, spiRx);
  digitalWrite(CS_PIN, HIGH);
  spiEndTransaction();
  return 0;
}

int readfromspi(uint16 headerLength, const uint8 *headerBuffer, uint32 readlength, uint8 *readBuffer)
{
  if ((uint32_t)headerLength + readlength > sizeof(spiTx)) {
    return -1;
  }
  spiBeginTransaction(spiSpeed);
  digitalWrite(CS_PIN, LOW);
  memcpy(spiTx, headerBuffer, headerLength);
  memset(spiTx + headerLength, 0, readlength);
  spiExchange(headerLength + readlength, spiTx, spiRx);
  memcpy(readBuffer, spiRx + headerLength, readlength);
  digitalWrite(CS_PIN, HIGH);
  spiEndTransaction();
  return 0;
}

decaIrqStatus_t decamutexon(void) { return 0; }
void decamutexoff(decaIrqStatus_t s) { (void)s; }
void deca_sleep(unsigned int time_ms) { vTaskDelay(M2T(time_ms)); }

/* ------------------------------------------------------------ radio IRQ */
#ifdef CONFIG_DECK_LOCODECK_USE_ALT_PINS
void __attribute__((used)) EXTI5_Callback(void)
#else
void __attribute__((used)) EXTI11_Callback(void)
#endif
{
  BaseType_t woken = pdFALSE;
  if (muTask != NULL) {
    xTaskNotifyFromISR(muTask, NOTIFY_IRQ, eSetBits, &woken);
  }
  portYIELD_FROM_ISR(woken);
}

/* ------------------------------------------------------------ alarm on TIM12 */
static volatile uint32_t alarmRemainingUs;

static void alarmTimerInit(void)
{
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM12, ENABLE);
  TIM_TimeBaseInitTypeDef tb;
  TIM_TimeBaseStructInit(&tb);
  /* APB1 timers run at SystemCoreClock / 2 (84 MHz): 1 MHz count */
  tb.TIM_Prescaler = (uint16_t)(SystemCoreClock / 2u / 1000000u - 1u);
  tb.TIM_Period = 0xFFFF;
  tb.TIM_CounterMode = TIM_CounterMode_Up;
  TIM_TimeBaseInit(TIM12, &tb);

  TIM_OCInitTypeDef oc;
  TIM_OCStructInit(&oc);
  oc.TIM_OCMode = TIM_OCMode_Timing;
  TIM_OC1Init(TIM12, &oc);
  TIM_ITConfig(TIM12, TIM_IT_CC1, DISABLE);

  NVIC_InitTypeDef nv;
  nv.NVIC_IRQChannel = TIM8_BRK_TIM12_IRQn;
  nv.NVIC_IRQChannelPreemptionPriority = NVIC_HIGH_PRI;   /* calls FreeRTOS from ISR */
  nv.NVIC_IRQChannelSubPriority = 0;
  nv.NVIC_IRQChannelCmd = ENABLE;
  NVIC_Init(&nv);
  DBGMCU_APB1PeriphConfig(DBGMCU_TIM12_STOP, ENABLE);
  TIM_Cmd(TIM12, ENABLE);
}

/* call with interrupts masked */
static void alarmArmChunk(void)
{
  uint32_t d = alarmRemainingUs > ALARM_CHUNK_US + 100u ? ALARM_CHUNK_US : alarmRemainingUs;
  alarmRemainingUs -= d;
  TIM_SetCompare1(TIM12, (uint16_t)(TIM12->CNT + d));
  TIM_ClearITPendingBit(TIM12, TIM_IT_CC1);
  TIM_ITConfig(TIM12, TIM_IT_CC1, ENABLE);
}

void __attribute__((used)) TIM8_BRK_TIM12_IRQHandler(void)
{
  if (TIM_GetITStatus(TIM12, TIM_IT_CC1) == RESET) {
    return;
  }
  TIM_ClearITPendingBit(TIM12, TIM_IT_CC1);
  if (alarmRemainingUs > 0u) {
    alarmArmChunk();
    return;
  }
  TIM_ITConfig(TIM12, TIM_IT_CC1, DISABLE);
  BaseType_t woken = pdFALSE;
  xTaskNotifyFromISR(muTask, NOTIFY_ALARM, eSetBits, &woken);
  portYIELD_FROM_ISR(woken);
}

void mu_plat_alarm_at(uint64_t dw_time)
{
  /* 40-bit radio clock; SYS_TIME high 32 bits = bits 8..39 */
  const uint64_t now = ((uint64_t)dwt_readsystimestamphi32()) << 8;
  int64_t dt = (int64_t)((dw_time - now) & 0xFFFFFFFFFFull);
  if (dt & (1ll << 39)) {
    dt -= (1ll << 40);
  }
  const double us = (double)dt / DW_TICKS_PER_US;
  taskENTER_CRITICAL();
  TIM_ITConfig(TIM12, TIM_IT_CC1, DISABLE);
  alarmRemainingUs = 0;
  if (us < (double)ALARM_MIN_US) {
    taskEXIT_CRITICAL();
    if (us < 0.0) {
      alarmLate++;
    }
    xTaskNotify(muTask, NOTIFY_ALARM, eSetBits);
    return;
  }
  alarmRemainingUs = (uint32_t)us;
  alarmArmChunk();
  taskEXIT_CRITICAL();
}

void mu_plat_alarm_cancel(void)
{
  taskENTER_CRITICAL();
  TIM_ITConfig(TIM12, TIM_IT_CC1, DISABLE);
  alarmRemainingUs = 0;
  taskEXIT_CRITICAL();
}

/* ------------------------------------------------------------ log */
void mu_plat_log(const char *fmt, ...)
{
  /* The console goes over the radio link: by default only start-up and
   * event lines (MU INIT, MS INIT, MS EVT); murmur.logLvl = 1 for all. */
  if (logLevel == 0 && !(strncmp(fmt, "MU INIT", 7) == 0 || strncmp(fmt, "MS INIT", 7) == 0
                         || strncmp(fmt, "MS EVT", 6) == 0)) {
    return;
  }
  va_list ap;
  va_start(ap, fmt);
  evprintf(consolePutchar, fmt, ap);
  va_end(ap);
  consolePutchar('\n');
}

/* ------------------------------------------------------------ task */
static void muTaskFn(void *arg)
{
  (void)arg;
  /* reset the DW1000 */
  digitalWrite(GPIO_PIN_RESET, 0);
  vTaskDelay(M2T(10));
  digitalWrite(GPIO_PIN_RESET, 1);
  vTaskDelay(M2T(10));

  spiSpeed = SPI_BAUDRATE_2MHZ;
  if (dwt_initialise(DWT_LOADUCODE) != DWT_SUCCESS) {
    consolePrintf("MURMUR: DW1000 init failed (device id 0x%08lx)\n", (unsigned long)dwt_readdevid());
    vTaskDelete(NULL);
    return;
  }
  spiSpeed = SPI_BAUDRATE_21MHZ;
  dwt_configure(&radioConfig);
  dwt_setpanid(MU_PAN_ID);
  dwt_setaddress16(cfg.my_addr);
  dwt_setrxantennadelay(cfg.tx_ant_dly);
  dwt_settxantennadelay(cfg.tx_ant_dly);
  dwt_enableframefilter(DWT_FF_DATA_EN);

  alarmTimerInit();
  if (mu_init(&cfg) != 0) {
    consolePrintf("MURMUR: mu_init failed, not ranging\n");
    vTaskDelete(NULL);
    return;
  }
  mu_start();
  for (;;) {
    uint32_t bits = 0;
    /* timeout: recover a missed IRQ edge (the DW1000 line stays high) */
    xTaskNotifyWait(0, 0xFFFFFFFFu, &bits, M2T(50));
    if ((bits & NOTIFY_IRQ) || digitalRead(GPIO_PIN_IRQ)) {
      int guard = 8;
      do {
        irqCount++;
        mu_on_irq();
      } while (digitalRead(GPIO_PIN_IRQ) && --guard > 0);
    }
    if (bits & NOTIFY_ALARM) {
      alarmCount++;
      mu_on_alarm();
    }
  }
}

bool murmurLocoStart(const mu_config_t *config)
{
  if (!isInit) {
    consolePrintf("MURMUR: Loco deck not initialised\n");
    return false;
  }
  cfg = *config;
  xTaskCreate(muTaskFn, "MURMUR", MU_TASK_STACK, NULL, MU_TASK_PRI, &muTask);
  return true;
}

/* ------------------------------------------------------------ deck driver */
static void murmurLocoInit(DeckInfo *info)
{
  (void)info;
  spiBegin();
  SYSCFG_EXTILineConfig(EXTI_PortSource, EXTI_PinSource);
  EXTI_InitTypeDef exti;
  exti.EXTI_Line = EXTI_LineN;
  exti.EXTI_Mode = EXTI_Mode_Interrupt;
  exti.EXTI_Trigger = EXTI_Trigger_Rising;
  exti.EXTI_LineCmd = ENABLE;
  EXTI_Init(&exti);
  pinMode(CS_PIN, OUTPUT);
  digitalWrite(CS_PIN, HIGH);
  pinMode(GPIO_PIN_RESET, OUTPUT);
  pinMode(GPIO_PIN_IRQ, INPUT);
  isInit = true;
}

static bool murmurLocoTest(void)
{
  return isInit;
}

static const DeckDriver murmurLocoDeck = {
  .vid = 0xBC,
  .pid = 0x06,
  .name = "murmurLoco",
#ifdef CONFIG_DECK_LOCODECK_USE_ALT_PINS
  #ifndef CONFIG_LOCODECK_ALT_PIN_RESET
  .usedGpio = DECK_USING_IO_1 | DECK_USING_IO_2 | DECK_USING_IO_3,
  #else
  .usedGpio = DECK_USING_IO_1 | DECK_USING_IO_2 | DECK_USING_IO_4,
  #endif
#else
  .usedGpio = DECK_USING_IO_1 | DECK_USING_PC10 | DECK_USING_PC11,
#endif
  .usedPeriph = DECK_USING_SPI,
  .requiredEstimator = StateEstimatorTypeKalman,
  .requiredLowInterferenceRadioMode = true,
  .init = murmurLocoInit,
  .test = murmurLocoTest,
};

DECK_DRIVER(murmurLocoDeck);

PARAM_GROUP_START(murmur)
/** console verbosity: 0 = start-up and events, 1 = every protocol/app line */
PARAM_ADD(PARAM_UINT8, logLvl, &logLevel)
PARAM_GROUP_STOP(murmur)

LOG_GROUP_START(murmurRadio)
LOG_ADD(LOG_UINT32, irq, &irqCount)
LOG_ADD(LOG_UINT32, alarm, &alarmCount)
LOG_ADD(LOG_UINT32, alarmLate, &alarmLate)
LOG_GROUP_STOP(murmurRadio)
