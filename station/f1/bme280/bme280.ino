// Station "bme280": Blue Pill (STM32F103C8) + BME280 (or BMP280) + BH1750 + nRF24L01+, solar powered, low power.
//
// Each wake: one BME280 reading (forced mode), one BH1750 light reading (one-shot mode, runs
// while the BME280 and the ADC work), supply / battery / panel voltages, one radio
// report to the Pi, then Stop mode until the RTC alarm. The RTC runs from the internal LSI
// (~40 kHz, no crystal); its prescaler is re-measured against the 8 MHz crystal now and then.
//
// Flash layout: dapboot DFU bootloader at 0x08000000 (8 KB), this app at 0x08002000, settings
// (node id, channel, interval) in the last 1 KB page at 0x0800FC00 (a DFU upload keeps them).
// Upload: station/f1/build.sh bme280 upload (board already in DFU, see the README).
//
// Wiring: BME280 and BH1750 share I2C2: SCL PB10 / SDA PB11 (BH1750 ADDR to GND -> 0x23,
//         or to 3.3 V -> 0x5C; both are found automatically). nRF24 SPI1 (PA5/PA6/PA7), CSN PA4, CE PB0.
//         Battery sense PA1 (1M/1M divider), panel sense PA0 (2M/1M divider): fitted
//         (swapped from the original plan to match the board as wired, 2026-12-12).
//
// Radio: station protocol v3 (docs/protocol.md): 250 kbps, CRC16, dynamic payloads, ACK payloads,
// TX address "2Node" (the Pi's pipe 2), shared by every v3 station. Every message fits in 24
// bytes, one RF24Network frame, so the same payloads can later travel over a mesh.
//   'R' report: node id, layout id, runs, flags, link stats, then the values only
//   'I' info:   channel, home channel, interval, build, chip UID     (at start, every hour, on request)
//   'L' layout: which quantity each value is and its size            (sent with 'I')
// The node id comes from the chip UID (or from the bridge); the bridge names nodes in its config.
// Commands come back on the bridge's ACK payloads ('C': channel, interval, node id, send info);
// they are stored in flash. A station that gets no ACK for FALLBACK_S returns to HOME_CHANNEL,
// where the bridge looks for strays.
//
// Sleep: Stop mode (~20 uA chip; RAM, registers and GPIO kept). The RTC alarm (EXTI line 17)
// wakes the CPU, which simply continues after WFI on the 8 MHz HSI; the 72 MHz clock is restored
// only for the real wake. The watchdog (IWDG, ~6.5 s, can't be stopped) keeps running in Stop,
// so sleepFor() wakes every WDT_STEP_S seconds just to reload it (a few microseconds each).
// No resets are involved: setup() runs only after power-on, the reset button, an upload, or a
// watchdog reset (reported with flag F_WDT).
//
// USB serial: if a terminal is open (DTR set), the station stays awake and reports every
// interval, printing each report. At startup it waits up to USB_WAIT_MS for a terminal.
// Once it has slept, USB is not usable until the reset button (Stop mode halts the USB clock).
#include <Wire.h>
#include <SPI.h>
#include <RF24.h>

#ifndef FW_BUILD
#define FW_BUILD 0                      // set by build.sh: Unix time of the build
#endif
#define HAVE_BAT_SENSE 1                // cell divider on PA1 fitted 2026-12-12
#define HAVE_SOL_SENSE 1                // panel divider on PA0 fitted 2026-12-12
#define BAT_PIN PA1                     // cell divider (as wired)
#define SOL_PIN PA0                     // panel divider (as wired)
#define BAT_RATIO 2.0f                  // 1M / 1M
#define SOL_RATIO 3.0f                  // e.g. 2M / 1M (panel up to ~7 V open circuit)

static const uint8_t HOME_CHANNEL = 82;   // 2400 + 82 MHz: chosen by the 2026-12-24 band survey
static const uint16_t DEFAULT_INTERVAL_S = 60;
#ifndef FALLBACK_S
#define FALLBACK_S 1800UL               // no ACK for this long: back to HOME_CHANNEL (-D for bench tests)
#endif
static const uint32_t USB_WAIT_MS = 10000;
static const uint8_t SEND_TRIES = 3;
static const uint32_t INFO_EVERY = 60;  // 'I' + 'L' every this many wakes (and LSI re-measure)
static const uint32_t WDT_STEP_S = 3;   // Stop-mode slice: must stay below the ~6.5 s watchdog

// ---- backup registers (16 bit each; DR1 belongs to dapboot: 0x4F42 = enter DFU) ----------
#define BK(n) (*(volatile uint32_t *)(BKP_BASE + 4 * (n)))     // DR1 = BK(1) ... DR10 = BK(10)
static const uint16_t BK_MAGIC = 0xB280;
enum { R_MAGIC = 2, R_RUNS_LO = 3, R_RUNS_HI = 4, R_LOST = 6, R_PHASE = 8 };  // runs survive resets
#define PHASE(p) (BK(R_PHASE) = (p))    // last step reached: printed at the next start (diagnostics)

// ---- protocol v3 (keep in step with rust/src/proto.rs and docs/protocol.md) ----------------
enum { F_COLD = 1, F_WDT = 2, F_USB = 4, F_FALLBACK = 8 };
enum { SZ_U8 = 0, SZ_U16 = 1, SZ_I16 = 2, SZ_I32 = 3 };          // descriptor bits 6-7
enum { Q_TEMP = 1, Q_HUM = 2, Q_PRES = 3, Q_LUX = 4, Q_VDD = 5, Q_BAT = 6, Q_SOL = 7, Q_AWAKE = 8 };
enum { OP_CHANNEL = 1, OP_INTERVAL = 2, OP_NODE = 3, OP_INFO = 4 };
static const uint16_t NONE16 = 0xFFFF;  // "no value" for u16 fields
static const int16_t NONE_I16 = INT16_MIN;
static const uint8_t MAX_PAYLOAD = 24;
struct Meas {   // one wake's readings; NONE* = missing
  int16_t temp = NONE_I16;
  uint16_t hum = NONE16, pres = NONE16, lux = NONE16, vdd = 0, bat = 0, sol = 0, awake = 0;
};
static const uint8_t REPORT_HEADER = 8;

static const uint8_t LAYOUT[] = {       // the order of the values in every 'R'
  Q_TEMP | SZ_I16 << 6, Q_HUM | SZ_U16 << 6, Q_PRES | SZ_U16 << 6, Q_LUX | SZ_U16 << 6, Q_VDD | SZ_U16 << 6,
#if HAVE_BAT_SENSE
  Q_BAT | SZ_U16 << 6,
#endif
#if HAVE_SOL_SENSE
  Q_SOL | SZ_U16 << 6,
#endif
  Q_AWAKE | SZ_U16 << 6,
};
static_assert(REPORT_HEADER + 2 * sizeof LAYOUT <= MAX_PAYLOAD, "report must fit in 24 bytes");

static uint8_t crc8(const uint8_t *d, uint8_t n) {     // CRC-8, poly 0x07, init 0
  uint8_t c = 0;
  while (n--) { c ^= *d++; for (uint8_t i = 0; i < 8; i++) c = c & 0x80 ? (c << 1) ^ 0x07 : c << 1; }
  return c;
}
static uint32_t fnv1a(const uint8_t *d, uint8_t n) {
  uint32_t h = 2166136261UL;
  while (n--) { h ^= *d++; h *= 16777619UL; }
  return h;
}
static const uint8_t *uid() { return (const uint8_t *)UID_BASE; }   // 96-bit unique ID

// ---- settings in flash ---------------------------------------------------------------------
struct __attribute__((packed)) Settings {
  uint16_t magic;      // 0x5E73
  uint8_t node;        // 1..254
  uint8_t channel;     // 0..83
  uint16_t interval;   // s, 10..3600
  uint16_t crc;        // crc8 of the bytes before, in the low byte
};
static const uint32_t SETTINGS_ADDR = 0x0800FC00;     // last 1 KB page of the 64 KB flash
static const uint16_t SETTINGS_MAGIC = 0x5E73;
static Settings cfg;

static void watchdogFeed();
static uint8_t defaultNode() { return crc8(uid(), 12) % 254 + 1; }
static void settingsLoad() {
  const Settings *s = (const Settings *)SETTINGS_ADDR;
  if (s->magic == SETTINGS_MAGIC && s->crc == crc8((const uint8_t *)s, 6) && s->node >= 1 && s->node <= 254 &&
      s->channel <= 83 && s->interval >= 10 && s->interval <= 3600) {
    cfg = *s;
    return;
  }
  cfg.magic = SETTINGS_MAGIC; cfg.node = defaultNode(); cfg.channel = HOME_CHANNEL; cfg.interval = DEFAULT_INTERVAL_S;
}
static bool settingsSave() {
  cfg.magic = SETTINGS_MAGIC; cfg.crc = crc8((const uint8_t *)&cfg, 6);
  if (memcmp((const void *)SETTINGS_ADDR, &cfg, sizeof cfg) == 0) return true;
  watchdogFeed();                                   // the page erase takes ~20 ms
  HAL_FLASH_Unlock();
  FLASH_EraseInitTypeDef e = {};
  e.TypeErase = FLASH_TYPEERASE_PAGES; e.PageAddress = SETTINGS_ADDR; e.NbPages = 1;
  uint32_t err = 0;
  bool ok = HAL_FLASHEx_Erase(&e, &err) == HAL_OK;
  const uint16_t *src = (const uint16_t *)&cfg;
  for (uint8_t i = 0; ok && i < sizeof cfg / 2; i++)
    ok = HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, SETTINGS_ADDR + 2 * i, src[i]) == HAL_OK;
  HAL_FLASH_Lock();
  return ok && memcmp((const void *)SETTINGS_ADDR, &cfg, sizeof cfg) == 0;
}

static uint8_t lastArc = 0;
RF24 radio(PB0, PA4);
static const uint8_t TX_ADDRESS[6] = "2Node";
static bool radioOk = false, usbMode = false, coldStart = false, wdtReset = false;
static bool fellBack = false, needInfo = true;
static int16_t pendingChannel = -1;     // applied after this wake's messages
static uint32_t runs = 0;


// ---- BME280 ------------------------------------------------------------------------------
static uint8_t bmeAddr = 0;
static bool isBmp = false;             // BMP280 (id 0x58): temperature + pressure, no humidity
static uint16_t T1, P1; static int16_t T2, T3, P2, P3, P4, P5, P6, P7, P8, P9;
static uint8_t H1, H3; static int16_t H2, H4, H5; static int8_t H6;
static int32_t t_fine;

static bool bmeRd(uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(bmeAddr); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(bmeAddr, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}
static bool bmeWr(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(bmeAddr); Wire.write(reg); Wire.write(v);
  return Wire.endTransmission() == 0;
}
static bool bmeFind() {
  for (uint8_t a : {0x76, 0x77}) {
    bmeAddr = a; uint8_t id = 0, c[26], h[7] = {};
    if (!bmeRd(0xD0, &id, 1) || (id != 0x60 && id != 0x58)) continue;
    isBmp = id == 0x58;
    if (!bmeRd(0x88, c, 26) || (!isBmp && !bmeRd(0xE1, h, 7))) continue;
    T1 = c[0] | c[1] << 8; T2 = c[2] | c[3] << 8; T3 = c[4] | c[5] << 8;
    P1 = c[6] | c[7] << 8; P2 = c[8] | c[9] << 8; P3 = c[10] | c[11] << 8;
    P4 = c[12] | c[13] << 8; P5 = c[14] | c[15] << 8; P6 = c[16] | c[17] << 8;
    P7 = c[18] | c[19] << 8; P8 = c[20] | c[21] << 8; P9 = c[22] | c[23] << 8;
    H1 = c[25]; H2 = h[0] | h[1] << 8; H3 = h[2];
    H4 = (int16_t)((int8_t)h[3] * 16 | (h[4] & 0x0F));
    H5 = (int16_t)((int8_t)h[5] * 16 | (h[4] >> 4));
    H6 = (int8_t)h[6];
    return true;
  }
  bmeAddr = 0;
  return false;
}
// Bosch reference integer compensation (BME280 datasheet 4.2.3)
static int32_t compT(int32_t adc) {         // 0.01 C
  int32_t v1 = ((((adc >> 3) - ((int32_t)T1 << 1))) * T2) >> 11;
  int32_t v2 = (((((adc >> 4) - (int32_t)T1) * ((adc >> 4) - (int32_t)T1)) >> 12) * T3) >> 14;
  t_fine = v1 + v2;
  return (t_fine * 5 + 128) >> 8;
}
static uint32_t compP(int32_t adc) {        // Pa * 256
  int64_t v1 = (int64_t)t_fine - 128000, v2 = v1 * v1 * P6;
  v2 += (v1 * P5) << 17; v2 += (int64_t)P4 << 35;
  v1 = ((v1 * v1 * P3) >> 8) + ((v1 * P2) << 12);
  v1 = ((((int64_t)1) << 47) + v1) * P1 >> 33;
  if (v1 == 0) return 0;
  int64_t p = 1048576 - adc;
  p = (((p << 31) - v2) * 3125) / v1;
  v1 = ((int64_t)P9 * (p >> 13) * (p >> 13)) >> 25;
  v2 = ((int64_t)P8 * p) >> 19;
  return (uint32_t)(((p + v1 + v2) >> 8) + ((int64_t)P7 << 4));
}
static uint32_t compH(int32_t adc) {        // %RH * 1024
  int32_t v = t_fine - 76800;
  v = (((((adc << 14) - ((int32_t)H4 << 20) - ((int32_t)H5 * v)) + 16384) >> 15) *
       (((((((v * H6) >> 10) * (((v * H3) >> 11) + 32768)) >> 10) + 2097152) * H2 + 8192) >> 14));
  v -= (((((v >> 15) * (v >> 15)) >> 7) * H1) >> 4);
  v = v < 0 ? 0 : v; v = v > 419430400 ? 419430400 : v;
  return (uint32_t)(v >> 12);
}
static bool bmeMeasure(Meas &m) {
  if (!bmeAddr && !bmeFind()) return false;
  // forced mode, x1 oversampling T/P/H, filter off (Bosch "weather monitoring"): <= 9.3 ms
  if ((!isBmp && !bmeWr(0xF2, 0x01)) || !bmeWr(0xF4, 0x25)) { bmeAddr = 0; return false; }
  delay(10);
  uint8_t st = 0x09, d[8];
  for (uint8_t i = 0; i < 20 && (st & 0x09); i++) { if (!bmeRd(0xF3, &st, 1)) break; if (st & 0x09) delay(1); }
  if (!bmeRd(0xF7, d, 8)) { bmeAddr = 0; return false; }
  int32_t aP = (int32_t)d[0] << 12 | d[1] << 4 | d[2] >> 4;
  int32_t aT = (int32_t)d[3] << 12 | d[4] << 4 | d[5] >> 4;
  int32_t aH = d[6] << 8 | d[7];
  int32_t t = compT(aT);
  m.temp = t <= NONE_I16 ? NONE_I16 + 1 : (int16_t)t;
  uint32_t p = (compP(aP) / 256 + 1) / 2;
  m.pres = p >= NONE16 ? NONE16 - 1 : (uint16_t)p;
  m.hum = isBmp ? NONE16 : (uint16_t)((compH(aH) * 100 + 512) / 1024);   // BMP280: no humidity
  return true;
}

// ---- BH1750 -------------------------------------------------------------------------------
// One-shot low-resolution mode: the chip measures once (4 lx steps, 16-24 ms, overlapped with
// the BME280 and the ADC, so it adds almost nothing to the wake) and powers itself down (~1 uA).
// High resolution (120-180 ms) was tried at night and dropped: it stretched each dark wake from
// ~38 to ~194 ms. MTreg 31 instead of 69 when it was bright enough to saturate (direct sun),
// which extends the range from ~54600 lx to ~121000 lx.
static uint8_t bhAddr = 0;
static uint32_t prevLux = 100000;      // unknown at first: start in the bright range
static uint8_t bhMt = 69, bhMode = 0;  // MTreg and one-shot command of the measurement running
static uint32_t bhStartMs = 0;

static bool bhCmd(uint8_t c) {
  Wire.beginTransmission(bhAddr); Wire.write(c);
  return Wire.endTransmission() == 0;
}
static bool bhFind() {
  for (uint8_t a : {0x23, 0x5C}) {
    bhAddr = a;
    if (bhCmd(0x01)) return true;      // power on
  }
  bhAddr = 0;
  return false;
}
static bool bhStart(uint8_t mode, uint8_t mt) {
  if (!bhAddr && !bhFind()) return false;
  bhMode = mode; bhMt = mt;
  if (!bhCmd(0x40 | mt >> 5) || !bhCmd(0x60 | (mt & 0x1F)) || !bhCmd(mode)) { bhAddr = 0; return false; }
  bhStartMs = millis();
  return true;
}
static uint32_t bhWaitMs() {          // datasheet maximum, scaled with MTreg
  return ((bhMode == 0x20 ? 180UL : 24UL) * bhMt + 68) / 69 + 2;
}
// Light sleep (CPU clock stopped, SysTick wakes it every ms) until the conversion is done.
static bool bhRead(uint32_t &lux) {
  while (millis() - bhStartMs < bhWaitMs()) __WFI();
  if (Wire.requestFrom(bhAddr, (uint8_t)2) != 2) { bhAddr = 0; return false; }
  uint32_t raw = (uint32_t)Wire.read() << 8;
  raw |= Wire.read();
  if (raw == 0xFFFF) { lux = 0xFFFFFFFF; return true; }          // saturated: caller re-measures
  lux = (raw * 10 * 69 / bhMt + 6) / 12;                          // count / 1.2 at MTreg 69
  return true;
}
static uint16_t luxEncode(uint32_t lux) {
  if (lux < 0x8000) return (uint16_t)lux;
  uint32_t q = (lux + 2) / 4;
  return 0x8000 | (q > 0x7FFF ? 0x7FFF : q);
}
// Range chosen from the previous reading (light changes slowly over a minute).
static bool luxStart() {
  return bhStart(0x23, prevLux > 45000 ? 31 : 69);                // 4 lx steps, fast
}
static bool luxFinish(uint32_t &lux) {
  if (!bhAddr || !bhRead(lux)) return false;
  if (lux == 0xFFFFFFFF) {                                        // too bright for this MTreg
    if (!bhStart(0x23, 31) || !bhRead(lux)) return false;
    if (lux == 0xFFFFFFFF) lux = 121000;                          // beyond the chip's range
  }
  prevLux = lux;
  return true;
}

// ---- RTC on LSI --------------------------------------------------------------------------
static void rtcWait() { while (!(RTC->CRL & RTC_CRL_RTOFF)) {} }
static void rtcConfigStart() { rtcWait(); RTC->CRL |= RTC_CRL_CNF; }
static void rtcConfigEnd() { RTC->CRL &= ~RTC_CRL_CNF; rtcWait(); }
static uint32_t rtcCounter() {
  uint32_t a, b;
  do { a = (uint32_t)RTC->CNTH << 16 | RTC->CNTL; b = (uint32_t)RTC->CNTH << 16 | RTC->CNTL; } while (a != b);
  return a;
}
static uint32_t rtcDivider() {
  uint32_t a, b;
  do { a = (RTC->DIVH & 0xF) << 16 | RTC->DIVL; b = (RTC->DIVH & 0xF) << 16 | RTC->DIVL; } while (a != b);
  return a;
}
static uint32_t rtcPrescaler() { return (RTC->PRLH & 0xF) << 16 | RTC->PRLL; }
static void rtcSetPrescaler(uint32_t prl) {
  rtcConfigStart(); RTC->PRLH = prl >> 16; RTC->PRLL = prl & 0xFFFF; rtcConfigEnd();
}

// Measure the LSI against the crystal-based micros() over 50 ms: RTC_DIV counts down at the LSI rate.
static uint32_t calibrateLsi() {
  uint32_t prl = rtcPrescaler(), span = prl + 1;
  uint32_t d0 = rtcDivider(), t0 = micros();
  while (micros() - t0 < 50000) {}
  uint32_t d1 = rtcDivider(), t1 = micros();
  uint32_t ticks = (d0 + span - d1) % span;
  uint32_t hz = (uint32_t)((uint64_t)ticks * 1000000 / (t1 - t0));
  if (hz < 25000 || hz > 70000) return 0;          // nonsense: keep the old prescaler
  rtcSetPrescaler(hz - 1);
  return hz;
}

static void rtcInit() {
  RCC->CSR |= RCC_CSR_LSION;                         // cleared by every reset, also wake from standby
  while (!(RCC->CSR & RCC_CSR_LSIRDY)) {}
  if ((RCC->BDCR & (RCC_BDCR_RTCEN | RCC_BDCR_RTCSEL)) != (RCC_BDCR_RTCEN | RCC_BDCR_RTCSEL_LSI)) {
    RCC->BDCR |= RCC_BDCR_BDRST; RCC->BDCR &= ~RCC_BDCR_BDRST;   // fresh backup domain
    RCC->BDCR = RCC_BDCR_RTCSEL_LSI | RCC_BDCR_RTCEN;
    rtcSetPrescaler(39999);
    rtcConfigStart(); RTC->CNTH = 0; RTC->CNTL = 0; rtcConfigEnd();
  }
  RTC->CRL &= ~RTC_CRL_RSF;
  while (!(RTC->CRL & RTC_CRL_RSF)) {}               // registers synchronised after reset
}

static void rtcAlarmIn(uint32_t s) {
  uint32_t alr = rtcCounter() + s;
  rtcConfigStart();
  RTC->ALRH = alr >> 16; RTC->ALRL = alr & 0xFFFF;
  rtcConfigEnd();
  RTC->CRL &= ~RTC_CRL_ALRF;
}

// ---- power -------------------------------------------------------------------------------
static void watchdogStart() {                        // ~6.5 s (LSI 40 kHz / 64 / 4096)
  IWDG->KR = 0x5555; IWDG->PR = 4; IWDG->RLR = 4095; IWDG->KR = 0xCCCC; IWDG->KR = 0xAAAA;
}
static void watchdogFeed() { IWDG->KR = 0xAAAA; }

extern "C" void RTC_Alarm_IRQHandler(void) {         // wake-up only: clear the flags
  RTC->CRL &= ~RTC_CRL_ALRF;
  EXTI->PR = EXTI_PR_PR17;
}

static void stopModeInit() {
  EXTI->IMR |= EXTI_IMR_MR17;                        // RTC alarm -> EXTI 17 -> RTC_Alarm IRQ
  EXTI->RTSR |= EXTI_RTSR_TR17;
  rtcWait(); RTC->CRH |= RTC_CRH_ALRIE; rtcWait();
  NVIC_SetPriority(RTC_Alarm_IRQn, 0);
  NVIC_EnableIRQ(RTC_Alarm_IRQn);
}

static void radioPowerDown();
static void radioPowerUp();

// Sleep s seconds in Stop mode, waking every WDT_STEP_S to reload the watchdog.
static void sleepFor(uint32_t s) {
  radioPowerDown();
  Serial.flush();
  uint32_t target = rtcCounter() + s;
  for (;;) {
    watchdogFeed();
    uint32_t now = rtcCounter();
    if ((int32_t)(target - now) <= 0) break;
    uint32_t step = target - now < WDT_STEP_S ? target - now : WDT_STEP_S;
    uint32_t alr = now + step;
    rtcConfigStart(); RTC->ALRH = alr >> 16; RTC->ALRL = alr & 0xFFFF; rtcConfigEnd();
    RTC->CRL &= ~RTC_CRL_ALRF;
    EXTI->PR = EXTI_PR_PR17;
    PWR->CR = (PWR->CR & ~PWR_CR_PDDS) | PWR_CR_LPDS | PWR_CR_CWUF;   // Stop, regulator in low-power
    SCB->SCR |= SCB_SCR_SLEEPDEEP_Msk;
    __DSB();
    __WFI();                                         // other interrupts may end it early: loop checks
    SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;
    RTC->CRL &= ~RTC_CRL_RSF;                        // RTC registers resynchronise after Stop
    while (!(RTC->CRL & RTC_CRL_RSF)) {}
  }
  SystemClock_Config();                              // back from HSI 8 MHz to the 72 MHz PLL
  radioPowerUp();
}

// ---- voltages ----------------------------------------------------------------------------
static uint16_t vddMv() {
  uint32_t raw = 0;
  for (int i = 0; i < 8; i++) raw += analogRead(AVREF);
  return raw ? (uint16_t)(1200UL * 4095 * 8 / raw) : 0;   // VREFINT nominal 1.20 V (F1: no factory cal)
}
static uint16_t senseMv(uint32_t pin, float ratio, uint16_t vdd) {
  uint32_t raw = 0;
  for (int i = 0; i < 8; i++) raw += analogRead(pin);
  return (uint16_t)(raw / 8.0f * vdd / 4095 * ratio + 0.5f);
}

// ---- radio -------------------------------------------------------------------------------
static void radioInit() {
  radioOk = radio.begin();
  if (!radioOk) return;
  radio.setAutoAck(true);
  radio.enableDynamicPayloads();
  radio.enableAckPayload();
  radio.openWritingPipe(TX_ADDRESS);
  radio.stopListening();
  radio.setChannel(cfg.channel);
  radio.setDataRate(RF24_250KBPS);
  radio.setPALevel(RF24_PA_MAX, true);               // full power, LNA bit on
  radio.setRetries(5, 15);                           // 1500 us apart: room for an ACK payload at 250k
  radio.flush_rx(); radio.flush_tx();
}

static void radioPowerDown() { if (radioOk) radio.powerDown(); }
static void radioPowerUp() { if (radioOk) radio.powerUp(); }   // RF24 waits the 5 ms start-up

// 'C' node op arg_lo arg_hi [uid hash, 4 bytes, OP_NODE only]
static void handleCommand(const uint8_t *c, uint8_t n) {
  if (n < 5 || c[0] != 'C' || c[1] != cfg.node) return;
  uint16_t arg = c[3] | c[4] << 8;
  switch (c[2]) {
    case OP_CHANNEL:
      if (arg > 83) return;                          // outside the 2.4 GHz ISM band: refused
      if (arg != cfg.channel) { cfg.channel = arg; settingsSave(); pendingChannel = arg; }
      fellBack = false;
      break;
    case OP_INTERVAL:
      if (arg < 10 || arg > 3600) return;
      if (arg != cfg.interval) { cfg.interval = arg; settingsSave(); }
      break;
    case OP_NODE: {                                  // only for the chip with this UID (ids can collide)
      if (n < 9 || arg < 1 || arg > 254) return;
      uint32_t h = c[5] | c[6] << 8 | (uint32_t)c[7] << 16 | (uint32_t)c[8] << 24;
      if (h != fnv1a(uid(), 12)) return;
      if (arg != cfg.node) { cfg.node = arg; settingsSave(); }
      break;
    }
    case OP_INFO:
      break;
    default:
      return;
  }
  needInfo = true;                                   // the reply: 'I' + 'L' with the new settings
}

// Returns the attempt that got through (1..SEND_TRIES), 0 if none did. Commands riding on the
// ACK payloads are handled right away.
static uint8_t sendPacket(uint8_t *buf, uint8_t len, bool report) {
  if (!radioOk) return 0;
  for (uint8_t t = 1; t <= SEND_TRIES; t++) {
    if (report) buf[6] = (buf[6] & 0x0F) | t << 4;
    if (radio.write(buf, len)) {
      if (report) lastArc = radio.getARC();          // retransmits this delivery needed: in the next report
      while (radio.available()) {
        uint8_t n = radio.getDynamicPayloadSize(), a[32];
        if (n == 0 || n > 32) { radio.flush_rx(); break; }
        radio.read(a, n);
        handleCommand(a, n);
      }
      return t;
    }
    watchdogFeed();
    delay(20 + (micros() & 63));
  }
  return 0;
}

static void sendInfo() {
  uint8_t p[MAX_PAYLOAD], n = 0;
  p[n++] = 'I'; p[n++] = cfg.node; p[n++] = cfg.channel; p[n++] = HOME_CHANNEL;
  p[n++] = cfg.interval; p[n++] = cfg.interval >> 8;
  uint32_t b = FW_BUILD;
  for (uint8_t i = 0; i < 4; i++) p[n++] = b >> 8 * i;
  memcpy(p + n, uid(), 12); n += 12;
  p[n++] = 3;                                        // protocol version
  sendPacket(p, n, false);
  n = 0;
  p[n++] = 'L'; p[n++] = cfg.node; p[n++] = crc8(LAYOUT, sizeof LAYOUT); p[n++] = sizeof LAYOUT;
  memcpy(p + n, LAYOUT, sizeof LAYOUT); n += sizeof LAYOUT;
  sendPacket(p, n, false);
}

static char line[280];
static void printReport(const Meas &m, uint8_t attempt) {
  uint32_t lux = m.lux == NONE16 ? 0 : m.lux & 0x8000 ? (m.lux & 0x7FFFUL) * 4 : m.lux;
  snprintf(line, sizeof line,
           "node %u ch %u #%lu T %d.%02d C  H %u.%02u %%  P %lu.%02lu hPa  L %lu lx  Vdd %u  bat %u  sol %u mV  %s (try %u)%s%s  lost %lu  prev awake %u ms",
           cfg.node, cfg.channel, (unsigned long)runs, m.temp / 100, abs(m.temp % 100), m.hum / 100, m.hum % 100,
           (unsigned long)(m.pres * 2UL / 100), (unsigned long)(m.pres * 2UL % 100), (unsigned long)lux,
           m.vdd, m.bat, m.sol, attempt ? "sent" : "NOT ACKED", attempt,
           m.temp == NONE_I16 ? "  SENSOR MISSING" : "", m.lux == NONE16 ? "  LIGHT SENSOR MISSING" : "",
           (unsigned long)BK(R_LOST), m.awake);
  Serial.println(line);
}

static void checkCommand() {             // 'B' on USB serial: reboot into the DFU bootloader
  while (Serial.available()) {
    if (Serial.read() != 'B') continue;
    Serial.println("rebooting into DFU bootloader"); Serial.flush(); delay(100);
    BK(1) = 0x4F42;
    NVIC_SystemReset();
  }
}

// ---- main --------------------------------------------------------------------------------
static uint32_t awakeStart, bootCsr, calHz;
static uint16_t bootPrevPhase;

static void printBoot() {
  snprintf(line, sizeof line, "boot: reset cause %s%s%s%s%s| previous run's last step %04X | runs %lu | "
           "RTC PRL %lu (LSI %lu Hz measured) | build %lu | node %u, ch %u (home %u), every %u s",
           bootCsr & RCC_CSR_PINRSTF ? "pin " : "", bootCsr & RCC_CSR_PORRSTF ? "power-on " : "",
           bootCsr & RCC_CSR_SFTRSTF ? "software " : "", bootCsr & RCC_CSR_IWDGRSTF ? "WATCHDOG " : "",
           bootCsr & RCC_CSR_LPWRRSTF ? "low-power " : "", bootPrevPhase, (unsigned long)runs,
           (unsigned long)rtcPrescaler(), (unsigned long)calHz, (unsigned long)FW_BUILD,
           cfg.node, cfg.channel, HOME_CHANNEL, cfg.interval);
  Serial.println(line);
}

static void countRun() {
  runs = ((uint32_t)BK(R_RUNS_HI) << 16 | BK(R_RUNS_LO)) + 1;
  BK(R_RUNS_LO) = runs & 0xFFFF; BK(R_RUNS_HI) = runs >> 16;
}

void setup() {
  awakeStart = millis();
  RCC->APB1ENR |= RCC_APB1ENR_PWREN | RCC_APB1ENR_BKPEN;
  PWR->CR |= PWR_CR_DBP;
  bootCsr = RCC->CSR;
  RCC->CSR |= RCC_CSR_RMVF;
  bootPrevPhase = BK(R_PHASE);
  PHASE(0x0100);
  wdtReset = bootCsr & RCC_CSR_IWDGRSTF;
  coldStart = !wdtReset;
  settingsLoad();

  Serial.begin(115200);
  if (coldStart) {                                   // give a terminal USB_WAIT_MS to open
    uint32_t t0 = millis();
    while (millis() - t0 < USB_WAIT_MS && !Serial) { checkCommand(); delay(10); }
    if (Serial) { usbMode = true; delay(200); }
  }
  rtcInit();
  PHASE(0x0200);
  if (BK(R_MAGIC) != BK_MAGIC) {
    BK(R_MAGIC) = BK_MAGIC; BK(R_RUNS_LO) = 0; BK(R_RUNS_HI) = 0; BK(R_LOST) = 0;
  }
  countRun();
  watchdogStart();
  stopModeInit();
  analogReadResolution(12);
  Wire.setSCL(PB10); Wire.setSDA(PB11);
  Wire.begin();
  Wire.setClock(400000);
  radioInit();
  PHASE(0x0300);
  calHz = calibrateLsi();
  if (usbMode) printBoot();
  PHASE(0x0400);
}

static uint16_t lastAwakeMs = 0;
static void put16(uint8_t *p, uint8_t &n, uint16_t v) { p[n++] = v; p[n++] = v >> 8; }

void loop() {
  uint32_t lost = BK(R_LOST);
  if (lost * cfg.interval >= FALLBACK_S && cfg.channel != HOME_CHANNEL) {
    cfg.channel = HOME_CHANNEL;                      // lost the bridge: wait for it where it looks for strays
    settingsSave();
    if (radioOk) radio.setChannel(HOME_CHANNEL);
    fellBack = needInfo = true;
  }
  Meas m;
  m.awake = lastAwakeMs;
  bool luxRunning = luxStart();                      // converts while the rest is measured
  bmeMeasure(m);
  m.vdd = vddMv();
  if (HAVE_BAT_SENSE) m.bat = senseMv(BAT_PIN, BAT_RATIO, m.vdd);
  if (HAVE_SOL_SENSE) m.sol = senseMv(SOL_PIN, SOL_RATIO, m.vdd);
  uint32_t lux;
  if (luxRunning && luxFinish(lux)) m.lux = luxEncode(lux);
  if (Serial) usbMode = true;
  uint8_t flags = (coldStart ? F_COLD : 0) | (wdtReset ? F_WDT : 0) | (usbMode ? F_USB : 0) | (fellBack ? F_FALLBACK : 0);

  uint8_t p[MAX_PAYLOAD], n = 0;
  p[n++] = 'R'; p[n++] = cfg.node; p[n++] = crc8(LAYOUT, sizeof LAYOUT);
  p[n++] = runs; p[n++] = runs >> 8; p[n++] = runs >> 16;
  p[n++] = flags;                                    // the attempt goes into bits 4-5
  p[n++] = lastArc << 4 | (lost > 15 ? 15 : lost);
  put16(p, n, (uint16_t)m.temp); put16(p, n, m.hum); put16(p, n, m.pres); put16(p, n, m.lux); put16(p, n, m.vdd);
  if (HAVE_BAT_SENSE) put16(p, n, m.bat);
  if (HAVE_SOL_SENSE) put16(p, n, m.sol);
  put16(p, n, m.awake);
  uint8_t attempt = sendPacket(p, n, true);
  PHASE(0x0500);
  BK(R_LOST) = attempt ? 0 : (lost < 65535 ? lost + 1 : 65535);
  for (uint8_t round = 0; attempt && needInfo && round < 2; round++) { needInfo = false; sendInfo(); }
  if (pendingChannel >= 0) { radio.setChannel(pendingChannel); pendingChannel = -1; }   // from the next wake on
  coldStart = wdtReset = false;

  if (usbMode && Serial) {                           // terminal open: stay awake, print, wait
    printReport(m, attempt);
    uint32_t next = millis() + cfg.interval * 1000UL;
    while ((int32_t)(next - millis()) > 0 && Serial) { watchdogFeed(); checkCommand(); delay(10); }
    if (Serial) { countRun(); awakeStart = millis(); return; }
  }
  usbMode = false;
  uint32_t awake = millis() - awakeStart;
  lastAwakeMs = awake > 65535 ? 65535 : awake;
  PHASE(0x0600);
  sleepFor(cfg.interval);
  awakeStart = millis();
  PHASE(0x0700);
  countRun();
  if (runs % INFO_EVERY == 0) { calibrateLsi(); needInfo = true; }
}
