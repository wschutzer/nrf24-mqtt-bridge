/*
  nRF24 sensor station v6 - black STM32F407VET6 board. Low-power sensor between contacts,
  "space probe" while the Pi talks to it.

  Controlled ONLY over the radio; updated ONLY over the radio, unattended.

  Radio link
    * The station always transmits: every `interval` a 32-byte telemetry packet to the Pi
      (address "1Node", pipe 1), auto-ACK, up to `arc` retries.
    * The Pi answers with ACK payloads carrying commands. Handshake: the station gets
      command N, echoes N in its next packet (old config), then acts; config changes start a
      TRIAL that reverts unless a packet is ACKed within max(8 s, 4 x interval).
    * Lost: no ACK for max(30 s, 10 x interval) -> SAFE config (ch 80, 250 kbps, 15 retries,
      1 s); the Pi falls back too. Every boot starts in SAFE. On SAFE the station steps its
      power (HIGH-nolna, LOW-nolna, MIN, MIN-nolna, MAX) until a packet is ACKed, then keeps it.
      "-nolna" clears RF_SETUP bit 0: on this Si24R1-type clone that bit is a 3rd power bit,
      and RF24's MAX/HIGH with it set give an undecodable signal.
    * Independent watchdog 4 s (the bootloader starts it at ~32 s).

  Low-power sensor mode (needs bootloader v4)
    * Every `interval` s (default 60) the RTC wakes the chip from standby: it measures, sends
      one 'TR' report on SAFE (up to 3 tries; the PA steps on to the next level after a wake
      without ACK) and sleeps again. Only the watchdog-free bootloader can enter standby: the
      firmware arms the RTC wake-up timer, sets BKP_SLEEP_REQ and resets (ota_layout.h).
    * If the ACK carries any payload (a command, or op 12 "stay awake" that link.py keeps
      loaded), the station stays awake: the normal link below, until `awake idle` s (default 60)
      pass without a new command. It never sleeps on a test config, during OTA or a burst, with
      an unconfirmed firmware, with the USB console open, or without a running RTC.
    * Counters (crashes, fallback, event, boots) are journaled in the external flash
      (journal.h): the bootloader restores them after a power loss.

  Over-the-air updates (see ota_layout.h for flash layout and life cycle)
    * The Pi sends OTA begin (size, CRC32, build, trial time). The station erases the
      external staging area and requests 28-byte chunks, one per packet, carried on ACK
      payloads; every chunk is verified after it is written. A dropped transfer resumes
      where it stopped when the same image is offered again.
    * Complete: the station re-reads the whole image, checks CRC32 + vectors, writes the
      header and resets. The bootloader checks it again, backs up the old firmware, installs,
      verifies, and starts a TRIAL. The Pi confirms the new build (any link.py session does);
      unconfirmed it resets after `trial` s, and after 3 such boots the bootloader rolls back.
    * Crash loop of a confirmed firmware (3 watchdog resets in a row before 10 min uptime):
      the bootloader restores the backup, then the golden image (external flash).
    * The golden image is saved automatically once a confirmed firmware ran 10 min healthy
      and none exists; `link.py golden` replaces it with the running firmware.
    * The bootloader itself is embedded (boot_image.h) and rewritten by a confirmed firmware
      that has run for a minute, when the one in flash is older.

  Telemetry (little-endian, 32 bytes):
    'T' 'S' ver=5 flags | seq u32 | uptime_ms u32 | cfg_id u16 | echo_id u16 |
    ch rate pa arc | sent u16 | acked u16 | attempts u24 | rf_setup u8 | vdd_mv u16 | temp_c i8 | reset_cause u8
    pa: bits 0-1 level (MIN..MAX), bit 7 = RF_SETUP bit 0 forced OFF
    flags: bit0 config trial, bit1 safe after loss, bit2 last change reverted, bit3 uplink burst,
           bit4 running an unconfirmed new firmware, bit5 the last update was rolled back /
           rejected, bit6 no OTA possible (no bootloader / external flash), bit7 RTC not set
    reset_cause: bit0 watchdog, bit1 power-on/brown-out, bit2 reset pin, bit3 software,
                 bit4 woken from standby
  Command (ACK payload, 12 bytes): 'C' op id u16 | ch rate pa arc | interval_ms u16 | count u16
    op 1 set config, 2 reboot, 3 uplink burst (count NO_ACK packets, then back),
    op 5 info page `ch`: 0 -> 'TI' firmware/update packet, 1 -> 'TH' health packet,
    op 6 confirm the running new firmware, op 7 set RTC (Unix time u32 in bytes 4-7),
    op 8 save the running firmware as the golden image, op 10 TEST: hang (stop feeding the
    watchdog) to exercise the crash-loop fallback, op 11 sleep config (interval_ms field =
    report interval s, 0xFFFF = never sleep; count = awake idle s), op 12 stay awake.
  'TR': 'T' 'R' ver flags | wake u32 | rtc_unix u32 | vdd_mv u16 | vbat_mv u16 | temp_0.1C i16 |
        last_awake_ms u16 | tries<<4 u8 | pa u8 | failed u16 | interval_s u16 | fw_build u32 |
        reset_cause u8 | rf_setup u8
  'TI': 'T' 'I' ver flags | fw_build u32 | boot_ver u16 | flash_kb u16 | max_image u32 |
        stage_magic_ok u8 | stage_bits u8 | 0 0 | stage_size u32 | stage_build u32 | seq u32
        stage_bits: bit0 installed, bit1 confirmed, bit2 rolled back, bits 4-5 attempts used
  'TH': 'T' 'H' ver flags | rtc_unix u32 | vbat_mv u16 | vdd_mv u16 | xflash_id u24 | rtc_state u8 |
        golden_build u32 | backup_ok u8 | fallback u8 | crashes u8 | event u8 | event_build u32 | boots u32
  OTA begin (18 bytes): 'C' op=4 id u16 | size u32 | crc32 u32 | build u32 | gap_ms u8 | trial_10s u8
  'TO' request: 'T' 'O' ver state | session u16 | want u16 | have u16 | total u16 | build u32 |
                seq u32 | uptime_ms u32 | sent u32 | acked u32
    state: 1 receiving, 2 committed, 3 CRC failed, 4 aborted, 5 bad vectors, 6 refused (want =
    reason: 1 bootloader too old, 2 no external flash, 3 bad size, 4 erase failed, 6 a new
    firmware is still unconfirmed), 7 flash write error
  Chunk (ACK payload): 'D' session_lo idx u16 | 28 bytes. The ACK payload answers the
    PREVIOUS packet, so `want` is one step ahead.

  USB serial (bench only): ? status, h hardware survey, v per-packet printing.
  LEDs: D2 (PA6) flashes on ACK, D3 (PA7) on failure.
*/
#include <SPI.h>
#include <RF24.h>
#include <IWatchdog.h>
#include <Wire.h>
#include "stm32yyxx_ll_adc.h"
#include "ota_layout.h"
#include "xflash.h"
#include "rtc.h"
#include "boot_image.h"         // generated by build.sh from boot/boot.c
#if __has_include("fw_build.h")
#include "fw_build.h"           // written by build.sh: #define FW_BUILD <unix time of the build>
#endif
#ifndef FW_BUILD
#define FW_BUILD 0
#endif
#define LOG(...) do { if (Serial) { __VA_ARGS__; } } while (0)

// link.py finds the build id in the .bin by this marker
__attribute__((used)) const struct { char marker[8]; uint32_t build; } fwId = {{'F','W','B','U','I','L','D','!'}, FW_BUILD};
// read through a volatile pointer so the linker keeps fwId (a macro: a function up here would
// make Arduino put its generated prototypes above the struct definitions)
#define fwBuild() (*(const volatile uint32_t *)&fwId.build)

const uint32_t PIN_CE = PB6, PIN_CSN = PB7;   // on-board nRF24 socket
const uint32_t FLASH_CS = PB0;                // on-board W25Q16, shares SPI1 (PB3-5)
const uint32_t LED_OK = PA6, LED_FAIL = PA7;  // active low

class Radio : public RF24 {      // exposes the register read-back RF24 keeps protected
 public:
  using RF24::RF24;
  uint8_t reg(uint8_t r) { return read_register(r); }
};
Radio radio(PIN_CE, PIN_CSN);
XFlash xflash(FLASH_CS);
#define JR_READ(a, b, n)  xflash.read(a, b, n)
#define JR_PROG(a, b, n)  xflash.program(a, b, n)
#define JR_ERASE(a)       xflash.erase(a, 0x1000)
#include "journal.h"
uint32_t journaled[JR_VALUES];             // what the journal holds (RAM copy)
bool journalOk = false;
const uint8_t PA_NOLNA = 0x80;    // in Config.pa: clear RF_SETUP bit 0
const uint8_t address[6] = "1Node";

struct Config { uint16_t id; uint8_t ch, rate, pa, arc; uint16_t intervalMs; };
const Config SAFE = {0, 80, 0, 2 | PA_NOLNA, 15, 1000};   // ch 80 = 2480 MHz, inside the ISM band

struct __attribute__((packed)) Telemetry {
  char magic[2];
  uint8_t version, flags;
  uint32_t seq, uptime_ms;
  uint16_t cfg_id, echo_id;
  uint8_t ch, rate, pa, arc;
  uint16_t sent, acked;
  uint8_t attempts[3];
  uint8_t rf_setup;
  uint16_t vdd_mv;
  int8_t temp_c;
  uint8_t reset_cause;
};
static_assert(sizeof(Telemetry) == 32, "telemetry must be 32 bytes");

struct __attribute__((packed)) Command {
  char magic;
  uint8_t op;
  uint16_t id;
  uint8_t ch, rate, pa, arc;
  uint16_t intervalMs;
  uint16_t count;
};
static_assert(sizeof(Command) == 12, "command must be 12 bytes");

struct __attribute__((packed)) OtaBegin {
  char magic;
  uint8_t op;
  uint16_t id;
  uint32_t size, crc, build;
  uint8_t gapMs, trial10s;
};
static_assert(sizeof(OtaBegin) == 18, "OTA begin must be 18 bytes");

struct __attribute__((packed)) OtaPacket {
  char magic[2];
  uint8_t version, state;
  uint16_t session, want, have, total;
  uint32_t build, seq, uptime_ms, sent, acked;
};
static_assert(sizeof(OtaPacket) == 32, "OTA packet must be 32 bytes");

struct __attribute__((packed)) InfoPacket {
  char magic[2];
  uint8_t version, flags;
  uint32_t fwBuild;
  uint16_t bootVer, flashKb;
  uint32_t maxImage;
  uint8_t stageMagicOk, stageBits, pad[2];
  uint32_t stageSize, stageBuild, seq;
};
static_assert(sizeof(InfoPacket) == 32, "info packet must be 32 bytes");

struct __attribute__((packed)) HealthPacket {
  char magic[2];
  uint8_t version, flags;
  uint32_t rtcUnix;
  uint16_t vbatMv, vddMv;
  uint8_t xflashId[3], rtcState;
  uint32_t goldenBuild;
  uint8_t backupOk, fallback, crashes, event;
  uint32_t eventBuild, boots;
};
static_assert(sizeof(HealthPacket) == 32, "health packet must be 32 bytes");

struct __attribute__((packed)) Report {   // sensor report, one per wake from standby
  char magic[2];
  uint8_t version, flags;
  uint32_t wake, rtcUnix;
  uint16_t vddMv, vbatMv;
  int16_t temp10;                         // MCU temperature, 0.1 C
  uint16_t lastAwakeMs;                   // how long the previous wake took
  uint8_t tries, pa;                      // tries << 4 | retries of the last one; PA used
  uint16_t failed;                        // reports not ACKed in a row before this one
  uint16_t intervalS;
  uint32_t fwBuild;
  uint8_t resetCause, rfSetup;
};
static_assert(sizeof(Report) == 32, "report must be 32 bytes");

struct V1Header {                // bootloader v1 staging header (internal S6), for the hand-over
  uint32_t magic, size, crc, build, installed, attempt[3], confirmed, rolledback;
};
const uint32_t V1_MAGIC = 0x3141544FUL;

const rf24_datarate_e RATES[] = {RF24_250KBPS, RF24_1MBPS, RF24_2MBPS};
const char *RATE_NAMES[] = {"250k", "1M", "2M"};
const char *PA_NAMES[] = {"MIN", "LOW", "HIGH", "MAX"};
enum { F_TRIAL = 1, F_SAFE = 2, F_REVERTED = 4, F_BURST = 8,
       F_FW_TRIAL = 16, F_FW_ROLLEDBACK = 32, F_NO_OTA = 64, F_RTC_UNSET = 128 };
const uint8_t TEL_VERSION = 6;

// ---- low-power sensor mode -------------------------------------------------------------
const uint16_t SLEEP_DEFAULT_S = 60, AWAKE_IDLE_DEFAULT_S = 60, SLEEP_NEVER = 0xFFFF;
uint16_t sleepIntervalS = SLEEP_DEFAULT_S;  // SLEEP_NEVER = stay awake (probe mode)
uint8_t awakeIdleS = AWAKE_IDLE_DEFAULT_S;  // awake without commands this long -> sleep
uint8_t reportPaStep = 0;
// reports: only the levels that carry at range (MIN is too weak, MAX garbled on this clone)
const uint8_t REPORT_PA_STEPS[] = {2 | PA_NOLNA, 1 | PA_NOLNA};
uint32_t lastCmdAt = 0;

Config cur = SAFE, prev = SAFE;
uint8_t flags = F_SAFE, resetCause = 0;
uint16_t echoId = 0;
bool havePending = false;
uint32_t seq = 0, sent = 0, acked = 0, attempts = 0;
uint32_t switchedAt = 0, lastAckAt = 0, lastSend = 0, ledOff = 0, lastChipCheck = 0;
bool verbose = false;
bool safeLocked = false;                   // SAFE: power level found that gets ACKs
// HIGH-nolna is the best level from the bench to 20 m: every other step
const uint8_t SAFE_PA_STEPS[] = {2 | PA_NOLNA, 1 | PA_NOLNA, 2 | PA_NOLNA, 0, 2 | PA_NOLNA, 3};
const uint8_t SAFE_STEPS = sizeof SAFE_PA_STEPS;
uint8_t safeStep = 0;
uint8_t safeFails = 0;                     // SAFE: un-ACKed packets in a row while locked
uint16_t burstLeft = 0;                    // >0: uplink burst in progress
uint8_t burstSavedFlags = 0; bool burstSavedLock = false;
uint8_t rfSetup = 0;
uint8_t fwFlags = 0;                       // F_FW_* / F_NO_OTA, independent of `flags`
uint32_t trialMsFw = OTA_TRIAL_S_DEFAULT * 1000UL;
int8_t infoPage = -1;                      // op 5: send this info page next
uint8_t pendingRaw[32]; uint8_t pendingLen = 0;   // command received, executed after its echo
uint32_t pendingRxMs = 0;                  // when it arrived (op 7 compensates the wait)
bool healthyMarked = false;
uint8_t bootUpdateTries = 0, goldenTries = 0;
uint32_t goldenBuild = 0;                  // build of a valid golden image, 0 = none
bool backupOk = false;

// ---- OTA state ------------------------------------------------------------------------
enum { OTA_IDLE = 0, OTA_RECEIVING = 1, OTA_COMMITTED = 2, OTA_FAILED = 3, OTA_ABORTED = 4,
       OTA_BAD_VECTORS = 5, OTA_REFUSED = 6, OTA_WRITE_ERROR = 7 };
enum { REFUSE_BOOT_OLD = 1, REFUSE_NO_XFLASH = 2, REFUSE_SIZE = 3, REFUSE_ERASE = 4,
       REFUSE_TRIAL = 6, REFUSE_BOOT_XF = 8 };
const uint8_t OTA_CHUNK = 28;
const uint16_t OTA_MAX_CHUNKS = (OTA_MAX_IMAGE + OTA_CHUNK - 1) / OTA_CHUNK;
struct {
  uint8_t state, reason;
  bool resumable;                          // staging holds part of this image (aborted)
  uint16_t session, total, have, lastWant, writeErrors;
  uint32_t size, crc, build, trialS, gapMs, sent, acked, lastAck, lastSend, endAt;
  uint8_t bitmap[(OTA_MAX_CHUNKS + 7) / 8];
} ota;

// =====================================================================================
static uint32_t bootVersion() {
  if (memcmp((const void *)OTA_BOOTINFO_ADDR, OTA_BOOT_ID, 8)) return 0;
  return ((const BootInfo *)OTA_BOOTINFO_ADDR)->version;
}
static uint32_t crcMem(uint32_t addr, uint32_t n);
// The bootloader (v3+) reports at every boot whether it could read the external flash. If it
// could not while we can, staging there is pointless: it would never be installed.
static bool bootCannotSeeXflash() {
  uint32_t s = BKP_BOOTSEEN;
  return bootVersion() >= 3 && s >> 24 == BKP_BOOTSEEN_TAG && ((s >> 8) & 0xFF) == bootVersion() &&
         !(s & 1) && xflash.ok();
}
// The bootloader in sector 0 differs from the one embedded here (and is not newer): rewrite it.
// Comparing bytes, not only versions, also replaces a faulty bootloader of the same version.
static bool bootloaderStale() {
  uint32_t v = bootVersion();
  return v >= 1 && v <= BOOT_IMAGE_VERSION && crcMem(0x08000000UL, BOOT_IMAGE_LEN) != BOOT_IMAGE_CRC;
}
static const V1Header *v1Hdr() { return (const V1Header *)OTA_V1_STAGE_ADDR; }

static uint32_t trialMs(const Config &c) { return max<uint32_t>(8000, 4UL * c.intervalMs); }
static uint32_t lostMs(const Config &c)  { return max<uint32_t>(30000, 10UL * c.intervalMs); }

static int32_t readVddMv() {
  return __LL_ADC_CALC_VREFANALOG_VOLTAGE(analogRead(AVREF), LL_ADC_RESOLUTION_12B);
}
static int32_t readTempC(int32_t vdd) {
  return __LL_ADC_CALC_TEMPERATURE(vdd, analogRead(ATEMP), LL_ADC_RESOLUTION_12B);
}
static int32_t readTemp10(int32_t vdd) {    // 0.1 C, 16 samples, factory calibration
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) sum += analogRead(ATEMP);
  int32_t raw = (int32_t)(sum / 16) * vdd / TEMPSENSOR_CAL_VREFANALOG;
  int32_t c1 = *TEMPSENSOR_CAL1_ADDR, c2 = *TEMPSENSOR_CAL2_ADDR;
  return TEMPSENSOR_CAL1_TEMP * 10 + (raw - c1) * (TEMPSENSOR_CAL2_TEMP - TEMPSENSOR_CAL1_TEMP) * 10 / (c2 - c1);
}
static int32_t readVbatMv(int32_t vdd) { return analogRead(AVBAT) * vdd * 2 / 4096; }  // /2 divider on F40x

// ---- internal flash -------------------------------------------------------------------
#define RAMFUNC __attribute__((section(".RamFunc"), noinline, long_call))

// Erasing stalls every flash access (up to seconds): run from RAM, interrupts off (their
// handlers live in flash), keep the watchdog fed, then drop stale cache lines.
RAMFUNC static void flashEraseSector(uint32_t sector) {
  __disable_irq();
  while (FLASH->SR & FLASH_SR_BSY) IWDG->KR = 0xAAAA;
  FLASH->CR = FLASH_CR_PSIZE_1 | FLASH_CR_SER | (sector << FLASH_CR_SNB_Pos);
  FLASH->CR |= FLASH_CR_STRT;
  while (FLASH->SR & FLASH_SR_BSY) IWDG->KR = 0xAAAA;
  FLASH->CR = 0;
  uint32_t acr = FLASH->ACR;
  FLASH->ACR = acr & ~(FLASH_ACR_DCEN | FLASH_ACR_ICEN);
  FLASH->ACR = (acr & ~(FLASH_ACR_DCEN | FLASH_ACR_ICEN)) | FLASH_ACR_DCRST | FLASH_ACR_ICRST;
  FLASH->ACR = acr;
  __enable_irq();
}

static void flashUnlock() {
  if (FLASH->CR & FLASH_CR_LOCK) { FLASH->KEYR = 0x45670123; FLASH->KEYR = 0xCDEF89AB; }
  FLASH->SR = FLASH_SR_EOP | FLASH_SR_SOP | FLASH_SR_WRPERR | FLASH_SR_PGAERR |
              FLASH_SR_PGPERR | FLASH_SR_PGSERR;
}
static void flashLock() { FLASH->CR |= FLASH_CR_LOCK; }

static bool flashWord(uint32_t addr, uint32_t v) {     // only ever onto erased (FF) words
  if (*(volatile uint32_t *)addr == v) return true;
  while (FLASH->SR & FLASH_SR_BSY) {}
  FLASH->CR = FLASH_CR_PSIZE_1 | FLASH_CR_PG;
  *(volatile uint32_t *)addr = v;
  __DSB();
  while (FLASH->SR & FLASH_SR_BSY) {}
  FLASH->CR = 0;
  return *(volatile uint32_t *)addr == v;
}

static uint32_t crcMem(uint32_t addr, uint32_t n) {
  uint32_t c = 0;
  while (n) {
    uint32_t k = n > 4096 ? 4096 : n;
    c = ota_crc32_update(c, (const uint8_t *)addr, k);
    addr += k; n -= k;
    IWatchdog.reload();
  }
  return c;
}

// Mirror the backup-register counters into the external flash journal when they changed:
// the bootloader (v4+) restores them from there after a power loss.
void journalSync() {
  if (!xflash.ok()) return;
  uint32_t v[JR_VALUES] = {BKP_CRASHES, BKP_FALLBACK, BKP_EVENT, BKP_EVENT_BUILD, BKP_BOOTS};
  if (journalOk && !memcmp(v, journaled, sizeof v)) return;
  journalOk = jr_append(v);
  if (journalOk) memcpy(journaled, v, sizeof v);
  else LOG(Serial.println("journal: write FAILED"));
}

void intentionalReset() {                  // not a crash: keep the crash counter clean
  BKP_CRASHES = 0;
  journalSync();
  LOG(Serial.flush());
  delay(20);
  NVIC_SystemReset();
}

// ---- update state ------------------------------------------------------------------------
#define XF_HDR(field) (XF_STAGE + offsetof(OtaHeader, field))

void readBootState() {
  fwFlags = 0;
  trialMsFw = OTA_TRIAL_S_DEFAULT * 1000UL;
  uint32_t bv = bootVersion();
  if (bv == 0) { fwFlags |= F_NO_OTA; return; }
  if (bv == 1) {                           // hand-over from the v1 bootloader (internal staging)
    const V1Header *h = v1Hdr();
    if (h->magic != V1_MAGIC) return;
    if (h->rolledback == 0) fwFlags |= F_FW_ROLLEDBACK;
    else if (h->installed == 0 && h->confirmed == 0xFFFFFFFFUL) fwFlags |= F_FW_TRIAL;
    return;
  }
  if (!xflash.ok()) { fwFlags |= F_NO_OTA; return; }
  OtaHeader h;
  xflash.read(XF_STAGE, &h, sizeof h);
  if (h.magic != OTA_MAGIC) return;
  if (h.rolledback == 0) fwFlags |= F_FW_ROLLEDBACK;
  else if (h.installed == 0 && h.confirmed == 0xFFFFFFFFUL) {
    fwFlags |= F_FW_TRIAL;
    if (h.trial_s >= 10 && h.trial_s <= 3600) trialMsFw = h.trial_s * 1000UL;
  }
}

// At start-up a staged image still "waiting" was not handled by the bootloader at this boot
// (it could not read the external flash, or it is older, or we were started straight from
// DFU). Left there it would be installed at some later boot, long after it was meant to be:
// discard it. The uploader notices that the new build is not running and sends it again.
void discardStaleStaging() {
  if (bootVersion() < 2 || !xflash.ok()) return;
  OtaHeader h;
  xflash.read(XF_STAGE, &h, sizeof h);
  if (h.magic != OTA_MAGIC || h.installed != 0xFFFFFFFFUL) return;
  bool ok = xflash.erase(XF_STAGE, 0x1000);
  BKP_EVENT = (uint32_t)EV_REJECTED << 24 | (BKP_BOOTS & 0xFFFFFF);
  BKP_EVENT_BUILD = h.build;
  LOG(Serial.print("staged build ")); LOG(Serial.print(h.build));
  LOG(Serial.println(ok ? " was not installed by the bootloader: discarded" : ": discard FAILED"));
}

void confirmFirmware() {
  if (!(fwFlags & F_FW_TRIAL)) return;
  bool ok;
  if (bootVersion() == 1) {
    flashUnlock();
    ok = flashWord((uint32_t)&v1Hdr()->confirmed, 0);
    flashLock();
  } else {
    ok = xflash.writeWord(XF_HDR(confirmed), 0);
  }
  if (ok) fwFlags &= ~F_FW_TRIAL;
  LOG(Serial.println(ok ? "firmware CONFIRMED" : "confirm FAILED"));
}

bool goldenCheck() {                       // sets goldenBuild
  goldenBuild = 0;
  if (!xflash.ok()) return false;
  GoldenHeader g;
  xflash.read(XF_GOLDEN, &g, sizeof g);
  uint32_t v[2];
  xflash.read(XF_GOLDEN_IMAGE, v, sizeof v);
  if (g.magic != OTA_GOLDEN_MAGIC || g.size < 64 || g.size > OTA_MAX_IMAGE || !ota_vectors_ok(v)) return false;
  if (xflash.crc(XF_GOLDEN_IMAGE, g.size) != g.crc) return false;
  goldenBuild = g.build ? g.build : 1;
  return true;
}

void backupCheck() {
  const OtaBackupHeader *b = (const OtaBackupHeader *)OTA_BACKUP_ADDR;
  backupOk = b->magic == OTA_BACKUP_MAGIC && b->size == OTA_MAX_IMAGE &&
             ota_vector_ok(OTA_BACKUP_IMAGE) && crcMem(OTA_BACKUP_IMAGE, b->size) == b->crc;
}

// Save the running firmware (the whole app slot) as the golden image in external flash.
bool saveGolden() {
  if (!xflash.ok() || (fwFlags & F_FW_TRIAL)) return false;
  LOG(Serial.println("golden: saving the running firmware..."));
  uint32_t crc = crcMem(OTA_APP_ADDR, OTA_MAX_IMAGE);
  if (!xflash.erase(XF_GOLDEN, 0x1000 + OTA_MAX_IMAGE)) return false;
  for (uint32_t off = 0; off < OTA_MAX_IMAGE; off += 256) {
    uint32_t k = min<uint32_t>(256, OTA_MAX_IMAGE - off);
    if (!xflash.program(XF_GOLDEN_IMAGE + off, (const void *)(OTA_APP_ADDR + off), k)) return false;
    IWatchdog.reload();
  }
  GoldenHeader g = {0xFFFFFFFFUL, OTA_MAX_IMAGE, crc, fwBuild()};
  if (!xflash.program(XF_GOLDEN + 4, &g.size, 12)) return false;
  if (!xflash.writeWord(XF_GOLDEN, OTA_GOLDEN_MAGIC)) return false;   // last: complete
  bool ok = goldenCheck();
  LOG(Serial.println(ok ? "golden: saved" : "golden: verify FAILED"));
  return ok;
}

// Rewrite flash sector 0 with the embedded bootloader. Only from a confirmed firmware.
bool updateBootloader() {
  if (BOOT_IMAGE_LEN < 64 || BOOT_IMAGE_LEN > 0x4000 ||
      ota_crc32(BOOT_IMAGE, BOOT_IMAGE_LEN) != BOOT_IMAGE_CRC ||
      memcmp(BOOT_IMAGE + 0x100, OTA_BOOT_ID, 8)) return false;
  LOG(Serial.print("bootloader: v")); LOG(Serial.print(bootVersion())); LOG(Serial.print(" -> v"));
  LOG(Serial.println(BOOT_IMAGE_VERSION));
  for (int t = 0; t < 3; t++) {
    flashUnlock();
    flashEraseSector(0);
    bool ok = true;
    for (uint32_t i = 0; i < BOOT_IMAGE_LEN && ok; i += 4) {
      uint32_t v = 0xFFFFFFFFUL;
      memcpy(&v, BOOT_IMAGE + i, min<uint32_t>(4, BOOT_IMAGE_LEN - i));
      ok = flashWord(0x08000000UL + i, v);
    }
    flashLock();
    IWatchdog.reload();
    if (ok && crcMem(0x08000000UL, BOOT_IMAGE_LEN) == BOOT_IMAGE_CRC) {
      BKP_EVENT = (uint32_t)EV_BOOT_UPDATED << 24 | (BKP_BOOTS & 0xFFFFFF);
      BKP_EVENT_BUILD = BOOT_IMAGE_VERSION;
      LOG(Serial.println("bootloader: updated and verified"));
      return true;
    }
  }
  LOG(Serial.println("bootloader: update FAILED - will retry"));
  return false;
}

// ---- OTA receive -------------------------------------------------------------------------
static bool otaHave(uint16_t i) { return ota.bitmap[i >> 3] & (1 << (i & 7)); }

void otaRefuse(uint16_t session, uint8_t reason) {
  ota.state = OTA_REFUSED; ota.reason = reason; ota.session = session;
  ota.endAt = millis() + 2000;
  LOG(Serial.print("OTA refused, reason ")); LOG(Serial.println(reason));
}

void otaBegin(const OtaBegin &b) {
  if (bootVersion() < 2) { otaRefuse(b.id, REFUSE_BOOT_OLD); return; }
  if (!xflash.ok()) { otaRefuse(b.id, REFUSE_NO_XFLASH); return; }
  if (bootCannotSeeXflash()) { otaRefuse(b.id, REFUSE_BOOT_XF); return; }
  if (b.size < 64 || b.size > OTA_MAX_IMAGE || b.id == 0) { otaRefuse(b.id, REFUSE_SIZE); return; }
  if (fwFlags & F_FW_TRIAL) { otaRefuse(b.id, REFUSE_TRIAL); return; }
  bool resume = ota.resumable && ota.size == b.size && ota.crc == b.crc && ota.build == b.build;
  if (!resume) {
    LOG(Serial.print("OTA: erasing staging for ")); LOG(Serial.print(b.size)); LOG(Serial.println(" bytes"));
    memset(&ota, 0, sizeof ota);
    if (!xflash.erase(XF_STAGE, 0x1000 + b.size)) { otaRefuse(b.id, REFUSE_ERASE); return; }
    ota.size = b.size; ota.crc = b.crc; ota.build = b.build;
    ota.total = (b.size + OTA_CHUNK - 1) / OTA_CHUNK;
    ota.lastWant = ota.total - 1;            // so the first request is chunk 0
    readBootState();                         // the staging header is gone now
  } else {
    LOG(Serial.print("OTA: resuming at ")); LOG(Serial.print(ota.have)); LOG(Serial.print("/"));
    LOG(Serial.println(ota.total));
  }
  ota.session = b.id;
  ota.trialS = b.trial10s ? b.trial10s * 10UL : OTA_TRIAL_S_DEFAULT;
  ota.gapMs = b.gapMs ? b.gapMs : 3;
  ota.resumable = true;
  ota.state = OTA_RECEIVING;
  ota.lastAck = millis();
  radio.flush_tx(); radio.flush_rx();
}

static uint16_t otaNextWant() {              // next missing chunk after the one in flight
  for (uint16_t k = 1; k <= ota.total; k++) {
    uint16_t i = (ota.lastWant + k) % ota.total;
    if (!otaHave(i)) return i;
  }
  return ota.lastWant;
}

void otaStore(const uint8_t *buf) {          // 'D' session_lo idx u16 data[28]
  uint16_t idx = buf[2] | (buf[3] << 8);
  if (buf[1] != (ota.session & 0xFF) || idx >= ota.total || otaHave(idx)) return;
  uint32_t n = min<uint32_t>(OTA_CHUNK, ota.size - (uint32_t)idx * OTA_CHUNK);
  if (!xflash.program(XF_STAGE_IMAGE + (uint32_t)idx * OTA_CHUNK, buf + 4, n)) {
    // a failed program leaves 0-bits behind: this image can only be completed after an erase
    if (++ota.writeErrors >= 3) { ota.state = OTA_WRITE_ERROR; ota.resumable = false; ota.endAt = millis() + 3000; }
    return;
  }
  ota.bitmap[idx >> 3] |= 1 << (idx & 7);
  ota.have++;
}

void otaFinish() {
  uint32_t crc = xflash.crc(XF_STAGE_IMAGE, ota.size);   // re-read everything from the chip
  uint32_t v[2];
  xflash.read(XF_STAGE_IMAGE, v, sizeof v);
  ota.resumable = false;
  ota.endAt = millis() + 3000;
  if (crc != ota.crc) { ota.state = OTA_FAILED; LOG(Serial.println("OTA: CRC check FAILED")); return; }
  if (!ota_vectors_ok(v)) { ota.state = OTA_BAD_VECTORS; LOG(Serial.println("OTA: vector check FAILED")); return; }
  uint32_t fields[4] = {ota.size, ota.crc, ota.build, ota.trialS};
  bool ok = xflash.program(XF_HDR(size), fields, sizeof fields) &&
            xflash.writeWord(XF_HDR(magic), OTA_MAGIC);   // last: the image is complete
  ota.state = ok ? OTA_COMMITTED : OTA_WRITE_ERROR;
  ota.endAt = millis() + (ok ? 1500 : 3000);   // keep reporting for a moment, then act
  LOG(Serial.println(ok ? "OTA: image verified, rebooting into the bootloader" : "OTA: header write FAILED"));
}

void otaStep() {                             // one OTA request packet; called from loop()
  uint32_t now = millis();
  if (ota.state != OTA_RECEIVING && (int32_t)(now - ota.endAt) >= 0) {
    if (ota.state == OTA_COMMITTED) intentionalReset();
    ota.state = OTA_IDLE;                    // failed / refused / aborted: carry on from SAFE
    lastCmdAt = millis();                    // give the uploader its awake window to retry
    prev = SAFE;
    switchTo(SAFE, F_SAFE);
    return;
  }
  if (ota.state == OTA_RECEIVING && now - ota.lastAck > 20000) {
    LOG(Serial.println("OTA: no contact for 20 s - aborted (resumable)"));
    ota.state = OTA_ABORTED;
    ota.endAt = now;
    return;
  }
  if (now - ota.lastSend < ota.gapMs) return;
  ota.lastSend = now;

  uint16_t want = ota.state == OTA_RECEIVING ? otaNextWant() : ota.state == OTA_REFUSED ? ota.reason : 0;
  OtaPacket p = {};
  p.magic[0] = 'T'; p.magic[1] = 'O';
  p.version = TEL_VERSION;
  p.state = ota.state;
  p.session = ota.session; p.want = want; p.have = ota.have; p.total = ota.total;
  p.build = ota.build; p.seq = seq++; p.uptime_ms = now; p.sent = ota.sent; p.acked = ota.acked;
  bool ok = radio.write(&p, sizeof p);
  ota.sent++;
  if (ota.state == OTA_RECEIVING) ota.lastWant = want;
  if (!ok) { digitalWrite(LED_FAIL, LOW); ledOff = millis() + 5; return; }
  ota.acked++;
  ota.lastAck = millis();
  digitalWrite(LED_OK, LOW); ledOff = millis() + 5;
  while (radio.available()) {
    uint8_t len = radio.getDynamicPayloadSize();
    uint8_t buf[32];
    if (len < 1 || len > 32) { radio.flush_rx(); break; }
    radio.read(buf, len);
    if (len == 32 && buf[0] == 'D' && ota.state == OTA_RECEIVING) otaStore(buf);
  }
  if (ota.state == OTA_RECEIVING && ota.have == ota.total) otaFinish();
}

// ---- info packets -------------------------------------------------------------------------
void sendInfo() {
  InfoPacket p = {};
  p.magic[0] = 'T'; p.magic[1] = 'I';
  p.version = TEL_VERSION;
  p.flags = flags | fwFlags;
  p.fwBuild = fwBuild();
  p.bootVer = bootVersion();
  p.flashKb = *(const uint16_t *)0x1FFF7A22;
  p.maxImage = OTA_MAX_IMAGE;
  uint32_t magic, size, build, installed, attempt[OTA_ATTEMPTS], confirmed, rolledback;
  if (p.bootVer >= 2 && xflash.ok()) {
    OtaHeader h; xflash.read(XF_STAGE, &h, sizeof h);
    magic = h.magic == OTA_MAGIC; size = h.size; build = h.build; installed = h.installed;
    memcpy(attempt, h.attempt, sizeof attempt); confirmed = h.confirmed; rolledback = h.rolledback;
  } else {
    const V1Header *h = v1Hdr();
    magic = h->magic == V1_MAGIC; size = h->size; build = h->build; installed = h->installed;
    memcpy(attempt, h->attempt, sizeof attempt); confirmed = h->confirmed; rolledback = h->rolledback;
  }
  p.stageMagicOk = magic;
  if (magic) {
    int used = 0;
    for (int i = 0; i < OTA_ATTEMPTS; i++) used += attempt[i] == 0;
    p.stageBits = (installed == 0) | (confirmed == 0) << 1 | (rolledback == 0) << 2 | used << 4;
    p.stageSize = size; p.stageBuild = build;
  }
  p.seq = seq++;
  radio.write(&p, sizeof p);                 // plain ACKed packet; a lost one is simply asked again
}

void sendHealth() {
  HealthPacket p = {};
  p.magic[0] = 'T'; p.magic[1] = 'H';
  p.version = TEL_VERSION;
  p.flags = flags | fwFlags;
  p.rtcUnix = rtc::now();
  int32_t vdd = readVddMv();
  p.vddMv = vdd;
  p.vbatMv = readVbatMv(vdd);
  uint32_t id = xflash.jedec();
  p.xflashId[0] = id >> 16; p.xflashId[1] = id >> 8; p.xflashId[2] = id;
  p.rtcState = rtc::running() | rtc::isSet() << 1;
  p.goldenBuild = goldenBuild;
  p.backupOk = backupOk;
  p.fallback = BKP_FALLBACK;
  p.crashes = BKP_CRASHES;
  p.event = BKP_EVENT >> 24;
  p.eventBuild = BKP_EVENT_BUILD;
  p.boots = BKP_BOOTS;
  radio.write(&p, sizeof p);
}

// ---- radio ---------------------------------------------------------------------------------
void printCfg(const char *what, const Config &c) {
  LOG(Serial.print(what); Serial.print(" cfg "); Serial.print(c.id);
      Serial.print(": ch "); Serial.print(c.ch); Serial.print(" "); Serial.print(RATE_NAMES[c.rate]);
      Serial.print(" PA "); Serial.print(PA_NAMES[c.pa & 3]); if (c.pa & PA_NOLNA) Serial.print("-nolna");
      Serial.print(" arc "); Serial.print(c.arc);
      Serial.print(" interval "); Serial.print(c.intervalMs); Serial.println(" ms"));
}

void applyPA() {
  radio.setPALevel(cur.pa & 3, !(cur.pa & PA_NOLNA));
  rfSetup = radio.reg(nRF24L01::RF_SETUP);
}

void applyRadio() {
  radio.setChannel(cur.ch);
  radio.setDataRate(RATES[cur.rate]);
  applyPA();
  radio.setRetries(5, cur.arc);    // 1500 us between retries: enough for a 32-byte ACK payload at 250k
  radio.flush_rx();
  radio.flush_tx();
}

bool radioInit() {
  if (!radio.begin(&SPI)) return false;
  radio.setAutoAck(true);
  radio.enableDynamicPayloads();
  radio.enableAckPayload();
  radio.enableDynamicAck();          // allows per-packet NO_ACK writes (uplink bursts)
  radio.openWritingPipe(address);
  radio.stopListening();
  applyRadio();
  return true;
}

void switchTo(const Config &c, uint8_t newFlags) {
  cur = c;
  flags = newFlags;
  safeLocked = false;
  sent = acked = attempts = 0;
  switchedAt = lastAckAt = millis();
  applyRadio();
}

void execute(const uint8_t *raw, uint8_t len) {
  if (len == sizeof(OtaBegin) && raw[1] == 4) {
    OtaBegin b; memcpy(&b, raw, sizeof b);
    otaBegin(b);
    return;
  }
  if (len != sizeof(Command)) return;
  Command cmd; memcpy(&cmd, raw, sizeof cmd);
  switch (cmd.op) {
    case 5: infoPage = cmd.ch; return;
    case 6: confirmFirmware(); return;
    case 7: {
      uint32_t t; memcpy(&t, raw + 4, 4);
      t += (millis() - pendingRxMs + 500) / 1000;     // it waited for its echo packet
      bool ok = rtc::set(t);
      LOG(Serial.print("RTC set "); Serial.print(t); Serial.println(ok ? " ok" : " FAILED"));
      return;
    }
    case 8: goldenTries = 0; saveGolden(); return;
    case 11:                                  // sleep config: interval s (0xFFFF never), awake idle s
      sleepIntervalS = cmd.intervalMs ? cmd.intervalMs : SLEEP_DEFAULT_S;
      awakeIdleS = constrain(cmd.count, 10, 255);
      saveSleepCfg();
      LOG(Serial.print("sleep every "); Serial.print(sleepIntervalS); Serial.print(" s, awake idle ");
          Serial.println(awakeIdleS));
      return;
    case 12: return;                          // stay awake: every command restarts the idle time
    case 10:                                  // TEST: a real lock-up - nothing feeds the watchdog
      LOG(Serial.println("TEST: hanging - the watchdog will reset")); LOG(Serial.flush());
      delay(50);
      __disable_irq();
      for (;;) {}
    case 2: LOG(Serial.println("reboot by command")); intentionalReset(); return;
  }
  if (cmd.op == 3) {
    if (cmd.ch > 125 || cmd.rate > 2 || (cmd.pa & 0x7C) || cmd.intervalMs < 2 || cmd.intervalMs > 60000 ||
        cmd.count < 1 || cmd.id == 0) {
      LOG(Serial.println("rejected invalid burst"));
      return;
    }
    prev = cur;
    burstSavedFlags = flags & ~(F_TRIAL | F_REVERTED);
    burstSavedLock = safeLocked;
    switchTo(Config{cmd.id, cmd.ch, cmd.rate, cmd.pa, 0, cmd.intervalMs}, F_BURST);
    burstLeft = cmd.count;
    lastSend = millis() - cmd.intervalMs;     // start right away
    printCfg("uplink burst", cur);
    return;
  }
  if (cmd.op != 1) return;
  if (cmd.ch > 125 || cmd.rate > 2 || (cmd.pa & 0x7C) || cmd.arc > 15 ||
      cmd.intervalMs < 2 || cmd.intervalMs > 60000 || cmd.id == 0) {
    LOG(Serial.println("rejected invalid command"));
    return;
  }
  prev = cur;
  switchTo(Config{cmd.id, cmd.ch, cmd.rate, cmd.pa, cmd.arc, cmd.intervalMs}, F_TRIAL);
  printCfg("trial", cur);
}

static void setAttempts(Telemetry &p, uint32_t a) {
  if (a > 0xFFFFFF) a = 0xFFFFFF;
  p.attempts[0] = a; p.attempts[1] = a >> 8; p.attempts[2] = a >> 16;
}

uint8_t allFlags() { return flags | fwFlags | (rtc::isSet() ? 0 : F_RTC_UNSET); }

void sendBurstOne() {
  Telemetry p = {};
  p.magic[0] = 'T'; p.magic[1] = 'S';
  p.version = TEL_VERSION;
  p.flags = allFlags();
  p.seq = seq++;
  p.uptime_ms = millis();
  p.cfg_id = cur.id;
  p.echo_id = echoId;
  p.ch = cur.ch; p.rate = cur.rate; p.pa = cur.pa; p.arc = 0;
  p.sent = sent; p.acked = 0; setAttempts(p, sent); p.rf_setup = rfSetup;
  p.reset_cause = resetCause;
  radio.write(&p, sizeof p, true);          // NO_ACK: sent once, nobody answers
  sent++;
  digitalWrite(LED_OK, LOW);
  ledOff = millis() + 5;
  if (--burstLeft == 0) {
    switchTo(prev, burstSavedFlags);
    safeLocked = burstSavedLock;
    printCfg("burst done, back to", cur);
  }
}

void sendOne() {
  if (burstLeft) { sendBurstOne(); return; }
  if (infoPage >= 0) {
    int8_t page = infoPage; infoPage = -1;
    if (page == 1) sendHealth(); else sendInfo();
    return;
  }
  if (cur.id == 0 && !safeLocked) {
    cur.pa = SAFE_PA_STEPS[safeStep++ % SAFE_STEPS];
    applyPA();
  }
  int32_t vdd = readVddMv();
  Telemetry p = {};
  p.magic[0] = 'T'; p.magic[1] = 'S';
  p.version = TEL_VERSION;
  p.flags = allFlags();
  p.seq = seq++;
  p.uptime_ms = millis();
  p.cfg_id = cur.id;
  p.echo_id = echoId;
  p.ch = cur.ch; p.rate = cur.rate; p.pa = cur.pa; p.arc = cur.arc;
  p.sent = sent; p.acked = acked; setAttempts(p, attempts); p.rf_setup = rfSetup;
  p.vdd_mv = vdd;
  p.temp_c = readTempC(vdd);
  p.reset_cause = resetCause;

  bool carriesEcho = havePending;
  bool ok = radio.write(&p, sizeof p);
  uint8_t arc = radio.getARC();
  sent++;
  attempts += ok ? arc + 1 : cur.arc + 1;
  digitalWrite(ok ? LED_OK : LED_FAIL, LOW);
  ledOff = millis() + 20;

  uint8_t cmdRaw[32], cmdLen = 0; uint16_t cmdId = 0;
  if (!ok && cur.id == 0 && safeLocked && ++safeFails >= 3) {
    safeLocked = false;                     // a lucky ACK locked a level that does not carry: step on
    LOG(Serial.println("SAFE: 3 packets without ACK - stepping PA again"));
  }
  if (ok) {
    acked++;
    safeFails = 0;
    lastAckAt = millis();
    if (cur.id == 0 && !safeLocked) {
      safeLocked = true;
      LOG(Serial.print("SAFE: ACK at PA "); Serial.print(PA_NAMES[cur.pa & 3]);
          Serial.println(cur.pa & PA_NOLNA ? "-nolna" : ""));
    }
    if (flags & F_TRIAL) { flags &= ~F_TRIAL; printCfg("confirmed", cur); }
    while (radio.available()) {
      uint8_t len = radio.getDynamicPayloadSize();
      uint8_t buf[32];
      if (len < 1 || len > 32) { radio.flush_rx(); break; }
      radio.read(buf, len);
      if ((len == sizeof(Command) || len == sizeof(OtaBegin)) && buf[0] == 'C') {
        memcpy(cmdRaw, buf, len); cmdLen = len; cmdId = buf[2] | (buf[3] << 8);
      }
    }
  }
  if (verbose) LOG(Serial.print("seq "); Serial.print(p.seq); Serial.print(ok ? " ACK retries " : " FAIL");
                   if (ok) Serial.print(arc); Serial.print("  cfg "); Serial.println(cur.id));

  // the echo has gone out (ACKed or not): act now; the trial catches a missed switch
  if (carriesEcho) { havePending = false; execute(pendingRaw, pendingLen); }
  if (cmdLen && cmdId != echoId) {
    lastCmdAt = millis();
    echoId = cmdId;
    memcpy(pendingRaw, cmdRaw, cmdLen); pendingLen = cmdLen;
    pendingRxMs = millis();
    havePending = true;
    LOG(Serial.print("command "); Serial.print(cmdId); Serial.print(" op "); Serial.println(cmdRaw[1]));
  }
}

// ---- background housekeeping (only while no OTA runs) ------------------------------------
void housekeeping(uint32_t now) {
  static uint32_t journalAt = 0;
  if (now - journalAt >= 10000) { journalAt = now; journalSync(); }
  if (!healthyMarked && now >= BKP_HEALTHY_MS) {       // ran 10 min: not crash-looping
    healthyMarked = true;
    BKP_CRASHES = 0;
    BKP_FALLBACK = 0;
  }
  if ((fwFlags & F_FW_TRIAL) && now > trialMsFw) {
    LOG(Serial.println("new firmware not confirmed in time - reset (attempt used up)"));
    BKP_CRASHES = 0;
    journalSync();
    LOG(Serial.flush());
    delay(20);
    NVIC_SystemReset();                     // not intentionalReset: same thing, explicit here
  }
  static uint32_t bootCheckedAt = 0;        // the CRC check reloads the watchdog: not every pass
  if (!(fwFlags & F_FW_TRIAL) && now > 60000 && bootUpdateTries < 3 && now - bootCheckedAt > 60000 &&
      (bootCheckedAt = now, bootloaderStale()) && readVddMv() >= 3000) {
    bootUpdateTries++;
    if (updateBootloader()) readBootState();
  }
  if (!(fwFlags & F_FW_TRIAL) && !goldenBuild && xflash.ok() && bootVersion() >= 2 && healthyMarked &&
      goldenTries < 2) {
    goldenTries++;
    saveGolden();
  }
}

// ---- hardware survey (USB serial 'h') ------------------------------------------------
static void i2cScan(const char *name, uint32_t sda, uint32_t scl) {
  pinMode(sda, INPUT); pinMode(scl, INPUT);
  delay(2);
  int ls = digitalRead(sda), lc = digitalRead(scl);
  LOG(Serial.print("  I2C "); Serial.print(name); Serial.print(": idle SDA="); Serial.print(ls);
      Serial.print(" SCL="); Serial.print(lc));
  if (!ls || !lc) { LOG(Serial.println("  (no pull-ups: nothing attached)")); return; }
  TwoWire w(sda, scl);
  w.begin();
  w.setClock(100000);
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    IWatchdog.reload();
    w.beginTransmission(a);
    if (w.endTransmission() == 0) { LOG(Serial.print("  device 0x"); Serial.print(a, HEX)); found++; }
  }
  w.end();
  LOG(Serial.println(found ? "" : "  no devices"));
}

void hwSurvey() {
  LOG(Serial.println("--- hardware survey ---"));
  const uint32_t *uid = (const uint32_t *)0x1FFF7A10;
  LOG(Serial.print("  MCU: IDCODE 0x"); Serial.print(DBGMCU->IDCODE, HEX);
      Serial.print("  flash "); Serial.print(*(const uint16_t *)0x1FFF7A22); Serial.print(" KB  UID ");
      Serial.print(uid[0], HEX); Serial.print("-"); Serial.print(uid[1], HEX); Serial.print("-"); Serial.println(uid[2], HEX));
  LOG(Serial.print("  ext flash JEDEC 0x"); Serial.print(xflash.jedec(), HEX);
      Serial.println(xflash.ok() ? " (W25Q16, 2 MB)" : " (NOT the expected W25Q16)"));
  LOG(Serial.print("  RTC: running "); Serial.print(rtc::running()); Serial.print(" set "); Serial.print(rtc::isSet());
      Serial.print(" unix "); Serial.println(rtc::now()));
  int32_t vdd = readVddMv();
  LOG(Serial.print("  Vdd "); Serial.print(vdd); Serial.print(" mV  VBAT "); Serial.print(readVbatMv(vdd));
      Serial.print(" mV  MCU temp "); Serial.print(readTempC(vdd)); Serial.println(" C"));
  LOG(Serial.print("  boot v"); Serial.print(bootVersion()); Serial.print(" (embedded v"); Serial.print(BOOT_IMAGE_VERSION);
      Serial.print(")  backup "); Serial.print(backupOk ? "ok" : "none"); Serial.print("  golden build "); Serial.println(goldenBuild));
  LOG(Serial.print("  BKP: boots "); Serial.print(BKP_BOOTS); Serial.print(" crashes "); Serial.print(BKP_CRASHES);
      Serial.print(" fallback "); Serial.print(BKP_FALLBACK); Serial.print(" event "); Serial.print(BKP_EVENT >> 24);
      Serial.print(" build "); Serial.println(BKP_EVENT_BUILD));
  pinMode(PE4, INPUT_PULLUP); pinMode(PE3, INPUT_PULLUP); pinMode(PA0, INPUT_PULLDOWN);
  delay(2);
  LOG(Serial.print("  buttons K0(PE4) "); Serial.print(digitalRead(PE4) ? "up" : "PRESSED"); Serial.print("  K1(PE3) ");
      Serial.print(digitalRead(PE3) ? "up" : "PRESSED"); Serial.print("  WK_UP(PA0) "); Serial.println(digitalRead(PA0) ? "PRESSED" : "up"));
  i2cScan("PB9/PB8 (I2C1)", PB9, PB8);
  i2cScan("PB11/PB10 (I2C2)", PB11, PB10);
  i2cScan("PC9/PA8 (I2C3)", PC9, PA8);
  LOG(Serial.println("--- end of survey ---"));
}

void status() {
  printCfg("current", cur);
  LOG(Serial.print("flags "); Serial.print(allFlags()); Serial.print("  seq "); Serial.print(seq);
      Serial.print("  sent "); Serial.print(sent); Serial.print(" acked "); Serial.print(acked);
      Serial.print(" attempts "); Serial.print(attempts);
      Serial.print("  RF_SETUP 0x"); Serial.print(radio.reg(nRF24L01::RF_SETUP), HEX);
      Serial.print("  chip "); Serial.print(radio.isChipConnected() ? "ok" : "NOT RESPONDING");
      Serial.print("  reset cause "); Serial.print(resetCause);
      Serial.print("  fw build "); Serial.print(fwBuild()); Serial.print("  boot v"); Serial.println(bootVersion()));
}

// ---- low-power sensor mode ---------------------------------------------------------------
void loadSleepCfg() {
  uint32_t c = BKP_SLEEP_CFG;
  if (!(c >> 31)) return;                     // never set (or lost with the power): defaults
  sleepIntervalS = c & 0xFFFF;
  awakeIdleS = max<uint8_t>(10, (c >> 16) & 0xFF);
  reportPaStep = ((c >> 24) & 0x7F) % sizeof REPORT_PA_STEPS;
}
void saveSleepCfg() {
  BKP_SLEEP_CFG = 1UL << 31 | (uint32_t)(reportPaStep & 0x7F) << 24 | (uint32_t)awakeIdleS << 16 | sleepIntervalS;
}

// Sleep until the RTC wake-up: arm it, ask the bootloader (it alone can sleep: the watchdog
// cannot be stopped, a reset can) and reset. Returns only if sleeping is impossible.
void goSleep(bool fromAwake) {
  if (!rtc::running() || !rtc::armWakeup(sleepIntervalS)) return;
  if (fromAwake) {
    LOG(Serial.print("sleeping "); Serial.print(sleepIntervalS); Serial.println(" s between reports"));
    BKP_CRASHES = 0;                          // got this far without a crash: healthy
    journalSync();
    LOG(Serial.flush());
  }
  radio.powerDown();                          // ~1 uA
  xflash.powerDown();                         // ~1 uA (only if it was woken this time)
  digitalWrite(LED_OK, HIGH); digitalWrite(LED_FAIL, HIGH);
  BKP_SLEEP_STAT = (BKP_SLEEP_STAT & 0xFFFF0000UL) | min<uint32_t>(millis(), 0xFFFF);
  BKP_SLEEP_REQ = SLEEP_REQ_MAGIC;
  NVIC_SystemReset();
}

bool sleepAllowed(uint32_t now) {
  return sleepIntervalS != SLEEP_NEVER && cur.id == 0 && bootVersion() >= 4 && rtc::running() &&
         !(fwFlags & F_FW_TRIAL) && ota.state == OTA_IDLE && !burstLeft && !havePending &&
         !Serial &&                           // a USB console is open: stay up for it
         now - lastCmdAt >= awakeIdleS * 1000UL;
}

// Woken by the RTC: one report, then back to sleep - unless the Pi answers with anything
// in its ACK payload (a command, a wake request): then stay awake like after a normal boot.
// Returns true to go awake.
bool sensorWake() {
  IWatchdog.begin(4000000);
  pinMode(FLASH_CS, OUTPUT); digitalWrite(FLASH_CS, HIGH);
  pinMode(PIN_CSN, OUTPUT); digitalWrite(PIN_CSN, HIGH);
  pinMode(LED_OK, OUTPUT); pinMode(LED_FAIL, OUTPUT);
  digitalWrite(LED_OK, HIGH); digitalWrite(LED_FAIL, HIGH);
  analogReadResolution(12);
  rtc::begin(100);                            // the LSE ran on through standby
  loadSleepCfg();
  SPI.setMOSI(PB5); SPI.setMISO(PB4); SPI.setSCLK(PB3);
  SPI.begin();
  if (!radioInit()) return true;              // radio trouble: the awake loop retries it
  cur = SAFE;
  cur.pa = REPORT_PA_STEPS[reportPaStep];
  applyRadio();

  int32_t vdd = readVddMv();
  uint32_t stat = BKP_SLEEP_STAT;
  Report r = {};
  r.magic[0] = 'T'; r.magic[1] = 'R';
  r.version = TEL_VERSION;
  r.flags = rtc::isSet() ? 0 : F_RTC_UNSET;
  r.wake = ++BKP_WAKES;
  r.rtcUnix = rtc::now();
  r.vddMv = vdd;
  r.vbatMv = readVbatMv(vdd);
  r.temp10 = readTemp10(vdd);
  r.lastAwakeMs = stat & 0xFFFF;
  r.pa = cur.pa;
  r.failed = stat >> 16;
  r.intervalS = sleepIntervalS;
  r.fwBuild = fwBuild();
  r.resetCause = resetCause;
  r.rfSetup = rfSetup;

  bool ok = false;
  uint8_t tries = 0;
  while (!ok && tries < 3) {
    r.tries = (uint8_t)((tries + 1) << 4);
    ok = radio.write(&r, sizeof r);
    tries++;
  }
  bool wanted = false;
  if (ok) {
    while (radio.available()) {
      uint8_t len = radio.getDynamicPayloadSize(), buf[32];
      if (len < 1 || len > 32) { radio.flush_rx(); break; }
      radio.read(buf, len);
      if (buf[0] == 'C' || buf[0] == 'D') wanted = true;
    }
  }
  uint16_t failed = ok ? 0 : min<uint32_t>((stat >> 16) + 1, 0xFFFF);
  // 3 lost in a row: try the other level (a Pi that is simply off must not push us around)
  if (!ok && failed % 3 == 0) reportPaStep = (reportPaStep + 1) % sizeof REPORT_PA_STEPS;
  saveSleepCfg();
  BKP_SLEEP_STAT = (uint32_t)failed << 16 | (stat & 0xFFFF);
  if (wanted) {
    lastCmdAt = millis();
    return true;
  }
  goSleep(false);
  return true;                                // could not sleep: run awake
}

void setup() {
  __HAL_RCC_PWR_CLK_ENABLE();
  bool standbyWake = PWR->CSR & PWR_CSR_SBF;
  if (standbyWake) PWR->CR |= PWR_CR_CSBF;
  uint32_t csr = RCC->CSR;
  resetCause = standbyWake ? 16 :           // (the flags are left over from the sleep reset)
               ((csr & RCC_CSR_IWDGRSTF) ? 1 : 0) | ((csr & (RCC_CSR_PORRSTF | RCC_CSR_BORRSTF)) ? 2 : 0) |
               ((csr & RCC_CSR_PINRSTF) ? 4 : 0) | ((csr & RCC_CSR_SFTRSTF) ? 8 : 0) | (standbyWake ? 16 : 0);
  RCC->CSR |= RCC_CSR_RMVF;
  if (standbyWake) sensorWake();              // returns only to stay awake

  IWatchdog.begin(4000000);   // not reloaded while the radio is missing -> reboot and retry
  pinMode(FLASH_CS, OUTPUT); digitalWrite(FLASH_CS, HIGH);
  pinMode(PIN_CSN, OUTPUT); digitalWrite(PIN_CSN, HIGH);
  pinMode(LED_OK, OUTPUT); pinMode(LED_FAIL, OUTPUT);
  digitalWrite(LED_OK, HIGH); digitalWrite(LED_FAIL, HIGH);
  analogReadResolution(12);
  Serial.begin(115200);

  rtc::begin(1500);                          // also opens the backup domain (BKP registers)
  if (BKP_MAGIC != BKP_MAGIC_VALUE) {        // bootloader v1 does not set them up
    BKP_CRASHES = 0; BKP_FALLBACK = 0; BKP_EVENT = 0; BKP_EVENT_BUILD = 0; BKP_BOOTS = 0;
    BKP_MAGIC = BKP_MAGIC_VALUE;
  }
  SPI.setMOSI(PB5); SPI.setMISO(PB4); SPI.setSCLK(PB3);
  SPI.begin();
  xflash.begin();
  discardStaleStaging();
  journalOk = xflash.ok() && jr_latest(journaled);
  journalSync();
  readBootState();
  loadSleepCfg();
  backupCheck();
  goldenCheck();
  IWatchdog.reload();
  while (!radioInit()) { digitalWrite(LED_FAIL, !digitalRead(LED_FAIL)); delay(500); }
  switchTo(SAFE, F_SAFE);
  LOG(Serial.println("\nnRF24 station v5 (radio-controlled, OTA v2) ready"));
  status();
}

void loop() {
  IWatchdog.reload();
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '?') status();
    if (c == 'h') hwSurvey();
    if (c == 'v') { verbose = !verbose; LOG(Serial.println(verbose ? "verbose on" : "verbose off")); }
  }
  uint32_t now = millis();
  if ((int32_t)(now - ledOff) >= 0) { digitalWrite(LED_OK, HIGH); digitalWrite(LED_FAIL, HIGH); }

  if (now - lastChipCheck >= 5000) {
    lastChipCheck = now;
    if (!radio.isChipConnected()) {          // radio glitched: re-initialise it on the same config
      LOG(Serial.println("radio not responding - re-init"));
      if (radioInit()) applyRadio();
    }
  }

  if (ota.state != OTA_IDLE) {
    otaStep();                               // OTA owns the radio until it ends
    return;
  }
  housekeeping(now);

  if (burstLeft) {
    // uplink burst: no ACKs expected, it ends by itself after `count` packets
  } else if ((flags & F_TRIAL) && now - switchedAt >= trialMs(cur)) {
    printCfg("trial FAILED, back to", prev);
    switchTo(prev, F_REVERTED | (prev.id == 0 ? F_SAFE : 0));
    havePending = false;
  } else if (!(flags & F_TRIAL) && now - lastAckAt >= lostMs(cur)) {
    if (cur.id != 0 || !(flags & F_SAFE)) printCfg("LOST contact, going to", SAFE);
    prev = SAFE;
    switchTo(SAFE, F_SAFE);
    havePending = false;
  }

  if (sleepAllowed(now)) goSleep(true);

  if (now - lastSend >= cur.intervalMs) {
    lastSend = now;
    sendOne();
  }
}
