/*
  Station bootloader v2 - flash sector 0 (16 KB), runs before the firmware.
  No radio, no clock setup (16 MHz HSI), no interrupts. Layout and life cycle: ../ota_layout.h.

  Every boot, in this order:
    1. count the boot; a watchdog reset counts as a crash (RTC backup registers);
    2. staging (external flash) holds a complete, not yet installed image:
         re-check its CRC + vectors, back up the app slot (internal S7), copy, verify
         (3 tries), start a TRIAL - or reject it and keep / restore the old firmware;
    3. the running image is an unconfirmed TRIAL: use up an attempt; none left -> rollback;
    4. a confirmed firmware crash-loops (BKP_CRASH_LIMIT watchdog resets in a row before it
       ran 10 min): restore the backup, next time the golden image, then give up;
    5. no valid firmware in the app slot at all: restore the backup or the golden image;
    6. jump to the firmware.
  Every step survives a power cut: it is simply redone on the next boot. The independent
  watchdog runs from the first instruction (~32 s here), so even a hang ends in a reset.
  If nothing valid is left, LED D3 (PA7) blinks fast: reflash over USB DFU.
*/
#include "stm32f4xx.h"
#include "../ota_layout.h"

#define BOOT_VERSION 4   /* 3: chip-select fix; 4: counters journaled in the ext flash, standby */

__attribute__((section(".bootinfo"), used))
const BootInfo bootinfo = {OTA_BOOT_ID, BOOT_VERSION};

#define RAMFUNC __attribute__((section(".ramfunc"), noinline, long_call))

/* ---- internal flash ---- */
RAMFUNC static void flash_wait(void) {
  while (FLASH->SR & FLASH_SR_BSY) IWDG->KR = 0xAAAA;   /* harmless if the IWDG is off */
}

RAMFUNC static void flash_erase(uint32_t sector) {     /* start + wait both from RAM */
  while (FLASH->SR & FLASH_SR_BSY) IWDG->KR = 0xAAAA;
  FLASH->CR = FLASH_CR_PSIZE_1 | FLASH_CR_SER | (sector << FLASH_CR_SNB_Pos);
  FLASH->CR |= FLASH_CR_STRT;
  while (FLASH->SR & FLASH_SR_BSY) IWDG->KR = 0xAAAA;
  FLASH->CR = 0;
}

static void flash_unlock(void) {
  if (FLASH->CR & FLASH_CR_LOCK) {
    FLASH->KEYR = 0x45670123;
    FLASH->KEYR = 0xCDEF89AB;
  }
  FLASH->SR = FLASH_SR_EOP | FLASH_SR_SOP | FLASH_SR_WRPERR | FLASH_SR_PGAERR |
              FLASH_SR_PGPERR | FLASH_SR_PGSERR;
}

static void flash_word(uint32_t addr, uint32_t value) {
  if (*(volatile uint32_t *)addr == value) return;
  flash_wait();
  FLASH->CR = FLASH_CR_PSIZE_1 | FLASH_CR_PG;
  *(volatile uint32_t *)addr = value;
  __DSB();
  flash_wait();
  FLASH->CR = 0;
}

static void flash_copy(uint32_t dst, uint32_t src, uint32_t n) {
  for (uint32_t i = 0; i < n; i += 4) {
    IWDG->KR = 0xAAAA;
    flash_word(dst + i, *(const uint32_t *)(src + i));
  }
}

/* CRC32 of internal flash in 1 KB steps, feeding the watchdog */
static uint32_t crc_mem(uint32_t addr, uint32_t n) {
  uint32_t c = 0;
  while (n) {
    uint32_t k = n > 1024 ? 1024 : n;
    IWDG->KR = 0xAAAA;
    c = ota_crc32_update(c, (const uint8_t *)addr, k);
    addr += k; n -= k;
  }
  return c;
}

/* ---- external flash (W25Q16 on SPI1, polled) ---- */
static int xf_ok;

static uint8_t spi(uint8_t b) {
  while (!(SPI1->SR & SPI_SR_TXE)) {}
  *(volatile uint8_t *)&SPI1->DR = b;
  while (!(SPI1->SR & SPI_SR_RXNE)) {}
  return *(volatile uint8_t *)&SPI1->DR;
}
/* PB0 = flash chip select, active LOW. (v2 had sel/desel swapped: the flash never answered.) */
static void sel(void)   { while (SPI1->SR & SPI_SR_BSY) {} GPIOB->BSRR = 1UL << 16; }
static void desel(void) { while (SPI1->SR & SPI_SR_BSY) {} GPIOB->BSRR = 1UL; }

static void spi_init(void) {
  RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN;
  RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;
  (void)RCC->APB2ENR;
  GPIOB->BSRR = (1UL << 0) | (1UL << 7) | (1UL << (6 + 16));   /* flash CS hi, radio CSN hi, CE lo */
  GPIOB->MODER = (GPIOB->MODER & ~((3UL << 0) | (3UL << 6) | (3UL << 8) | (3UL << 10) | (3UL << 12) | (3UL << 14)))
               | (1UL << 0) | (2UL << 6) | (2UL << 8) | (2UL << 10) | (1UL << 12) | (1UL << 14);
  GPIOB->OSPEEDR |= (3UL << 6) | (3UL << 8) | (3UL << 10);
  GPIOB->AFR[0] = (GPIOB->AFR[0] & ~((0xFUL << 12) | (0xFUL << 16) | (0xFUL << 20))) |
                  (5UL << 12) | (5UL << 16) | (5UL << 20);       /* AF5 = SPI1 */
  SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI;           /* mode 0, 16 MHz / 2 */
  SPI1->CR1 |= SPI_CR1_SPE;
}

static void spi_deinit(void) {                         /* leave the bus as reset left it */
  while (SPI1->SR & SPI_SR_BSY) {}
  SPI1->CR1 = 0;
  RCC->APB2ENR &= ~RCC_APB2ENR_SPI1EN;
}

static void xf_cmd_addr(uint8_t cmd, uint32_t a) {
  spi(cmd); spi(a >> 16); spi(a >> 8); spi(a);
}

static int xf_wait(void) {                            /* sector erase max 400 ms; give up after ~2 s */
  sel(); spi(0x05);
  uint32_t n = 0;
  while ((spi(0) & 1) && n++ < 1000000) IWDG->KR = 0xAAAA;
  desel();
  return n < 1000000;
}

static void xf_read(uint32_t a, void *buf, uint32_t n) {
  uint8_t *p = buf;
  sel(); xf_cmd_addr(0x03, a);
  while (n--) *p++ = spi(0);
  desel();
}

static void xf_write_word(uint32_t a, uint32_t v) {    /* within one page; only 1 -> 0 */
  sel(); spi(0x06); desel();
  sel(); xf_cmd_addr(0x02, a);
  spi(v); spi(v >> 8); spi(v >> 16); spi(v >> 24);
  desel();
  xf_wait();
}

static int xf_program(uint32_t a, const void *buf, uint32_t n) {   /* within one page */
  const uint8_t *p = buf;
  sel(); spi(0x06); desel();
  sel(); xf_cmd_addr(0x02, a);
  while (n--) spi(*p++);
  desel();
  return xf_wait();
}

static int xf_erase_4k(uint32_t a) {
  sel(); spi(0x06); desel();
  sel(); xf_cmd_addr(0x20, a); desel();
  return xf_wait();
}

/* no C library here: what journal.h (and gcc's struct copies) need */
int memcmp(const void *a, const void *b, unsigned n) {
  const uint8_t *p = a, *q = b;
  for (; n; n--, p++, q++) if (*p != *q) return *p - *q;
  return 0;
}
void *memcpy(void *d, const void *src, unsigned n) {
  uint8_t *p = d; const uint8_t *q = src;
  while (n--) *p++ = *q++;
  return d;
}
void *memset(void *d, int c, unsigned n) {
  uint8_t *p = d;
  while (n--) *p++ = (uint8_t)c;
  return d;
}

#define JR_READ  xf_read
#define JR_PROG  xf_program
#define JR_ERASE xf_erase_4k
#include "../journal.h"

static uint32_t xf_jedec(void) {
  sel(); spi(0xAB); desel();                          /* release from deep power-down */
  for (volatile int i = 0; i < 200; i++) {}
  sel(); spi(0x9F);
  uint32_t id = (uint32_t)spi(0) << 16; id |= (uint32_t)spi(0) << 8; id |= spi(0);
  desel();
  return id;
}

static uint32_t crc_xf(uint32_t a, uint32_t n) {
  uint8_t buf[256];
  uint32_t c = 0;
  while (n) {
    uint32_t k = n > sizeof buf ? sizeof buf : n;
    IWDG->KR = 0xAAAA;
    xf_read(a, buf, k);
    c = ota_crc32_update(c, buf, k);
    a += k; n -= k;
  }
  return c;
}

static void copy_xf_to_flash(uint32_t dst, uint32_t src, uint32_t n) {
  uint32_t buf[64];
  n = (n + 3) & ~3UL;
  while (n) {
    uint32_t k = n > sizeof buf ? sizeof buf : n;
    IWDG->KR = 0xAAAA;
    xf_read(src, buf, k);
    for (uint32_t i = 0; i < k / 4; i++) flash_word(dst + 4 * i, buf[i]);
    dst += k; src += k; n -= k;
  }
}

/* ---- LED D3 (PA7, active low) ---- */
static void led(int on) { GPIOA->BSRR = on ? 1UL << (7 + 16) : 1UL << 7; }
static void led_init(void) {
  GPIOA->BSRR = 1UL << 7;
  GPIOA->MODER = (GPIOA->MODER & ~(3UL << 14)) | (1UL << 14);
}

/* ---- RTC backup registers ---- */
static void bkp_init(void) {                          /* after xf_ok is known */
  RCC->APB1ENR |= RCC_APB1ENR_PWREN;
  (void)RCC->APB1ENR;
  PWR->CR |= PWR_CR_DBP;
  if (BKP_MAGIC != BKP_MAGIC_VALUE) {                 /* wiped: power was lost (no VBAT on this board) */
    uint32_t v[JR_VALUES] = {0, 0, 0, 0, 0};
    if (xf_ok) jr_latest(v);                          /* restore the counters from the journal */
    BKP_CRASHES = v[0]; BKP_FALLBACK = v[1]; BKP_EVENT = v[2]; BKP_EVENT_BUILD = v[3]; BKP_BOOTS = v[4];
    BKP_MAGIC = BKP_MAGIC_VALUE;
  }
}

static void journal_sync(void) {
  if (!xf_ok) return;
  uint32_t v[JR_VALUES] = {BKP_CRASHES, BKP_FALLBACK, BKP_EVENT, BKP_EVENT_BUILD, BKP_BOOTS};
  jr_append(v);
}
static void event(uint32_t code, uint32_t build) {
  BKP_EVENT = code << 24 | (BKP_BOOTS & 0xFFFFFF);
  BKP_EVENT_BUILD = build;
}

/* ---- images ---- */
static void erase_app(void) {
  static const uint8_t sectors[] = OTA_APP_SECTORS;
  for (unsigned i = 0; i < sizeof sectors; i++) flash_erase(sectors[i]);
}

static uint32_t app_crc(void) { return crc_mem(OTA_APP_ADDR, OTA_MAX_IMAGE); }

static int backup_valid(void) {
  const OtaBackupHeader *b = (const OtaBackupHeader *)OTA_BACKUP_ADDR;
  return b->magic == OTA_BACKUP_MAGIC && b->size == OTA_MAX_IMAGE &&
         ota_vector_ok(OTA_BACKUP_IMAGE) && crc_mem(OTA_BACKUP_IMAGE, b->size) == b->crc;
}

static int make_backup(uint32_t for_crc) {
  const OtaBackupHeader *b = (const OtaBackupHeader *)OTA_BACKUP_ADDR;
  if (b->magic == OTA_BACKUP_MAGIC && b->for_crc == for_crc && backup_valid())
    return 1;                                         /* done on an earlier, interrupted boot */
  if (!ota_vector_ok(OTA_APP_ADDR)) return backup_valid();   /* nothing new worth saving */
  for (int t = 0; t < 2; t++) {
    flash_erase(OTA_BACKUP_SECTOR);
    flash_copy(OTA_BACKUP_IMAGE, OTA_APP_ADDR, OTA_MAX_IMAGE);
    uint32_t crc = crc_mem(OTA_BACKUP_IMAGE, OTA_MAX_IMAGE);
    if (crc != app_crc()) continue;
    flash_word((uint32_t)&b->size, OTA_MAX_IMAGE);
    flash_word((uint32_t)&b->crc, crc);
    flash_word((uint32_t)&b->for_crc, for_crc);
    flash_word((uint32_t)&b->magic, OTA_BACKUP_MAGIC);   /* last: backup complete */
    return 1;
  }
  return 0;
}

static int restore_backup(void) {
  if (!backup_valid()) return 0;
  uint32_t want = ((const OtaBackupHeader *)OTA_BACKUP_ADDR)->crc;
  for (int t = 0; t < 3; t++) {
    erase_app();
    flash_copy(OTA_APP_ADDR, OTA_BACKUP_IMAGE, OTA_MAX_IMAGE);
    if (app_crc() == want) return 1;
  }
  return 0;
}

static int golden_valid(GoldenHeader *g) {
  if (!xf_ok) return 0;
  xf_read(XF_GOLDEN, g, sizeof *g);
  uint32_t v[2];
  xf_read(XF_GOLDEN_IMAGE, v, sizeof v);
  return g->magic == OTA_GOLDEN_MAGIC && g->size >= 64 && g->size <= OTA_MAX_IMAGE &&
         ota_vectors_ok(v) && crc_xf(XF_GOLDEN_IMAGE, g->size) == g->crc;
}

static int restore_golden(void) {
  GoldenHeader g;
  if (!golden_valid(&g)) return 0;
  for (int t = 0; t < 3; t++) {
    erase_app();
    copy_xf_to_flash(OTA_APP_ADDR, XF_GOLDEN_IMAGE, g.size);
    if (crc_mem(OTA_APP_ADDR, g.size) == g.crc) return 1;
  }
  return 0;
}

static int install(const OtaHeader *h) {                /* staging -> app slot */
  for (int t = 0; t < 3; t++) {
    erase_app();
    copy_xf_to_flash(OTA_APP_ADDR, XF_STAGE_IMAGE, h->size);
    if (crc_mem(OTA_APP_ADDR, h->size) == h->crc) return 1;
  }
  return 0;
}

#define XF_HDR_WORD(field) (XF_STAGE + __builtin_offsetof(OtaHeader, field))

static void update(void) {
  OtaHeader h;
  xf_read(XF_STAGE, &h, sizeof h);
  if (h.magic != OTA_MAGIC || h.size < 64 || h.size > OTA_MAX_IMAGE) return;

  if (h.installed == 0xFFFFFFFFUL) {                  /* new image waiting */
    led(1);
    uint32_t v[2];
    xf_read(XF_STAGE_IMAGE, v, sizeof v);
    if (crc_xf(XF_STAGE_IMAGE, h.size) != h.crc || !ota_vectors_ok(v) || !make_backup(h.crc)) {
      xf_write_word(XF_HDR_WORD(installed), 0);       /* reject: keep the old firmware */
      xf_write_word(XF_HDR_WORD(rolledback), 0);
      event(EV_REJECTED, h.build);
      led(0);
      return;
    }
    if (!install(&h)) {                               /* app slot broken now: put the old one back */
      restore_backup();
      xf_write_word(XF_HDR_WORD(installed), 0);
      xf_write_word(XF_HDR_WORD(rolledback), 0);
      event(EV_REJECTED, h.build);
      led(0);
      return;
    }
    xf_write_word(XF_HDR_WORD(installed), 0);
    xf_write_word(XF_HDR_WORD(attempt[0]), 0);        /* this boot is trial attempt 1 */
    BKP_CRASHES = 0; BKP_FALLBACK = 0;
    event(EV_INSTALLED, h.build);
    led(0);
    return;
  }

  if (h.confirmed != 0xFFFFFFFFUL || h.rolledback != 0xFFFFFFFFUL) return;  /* settled */
  BKP_CRASHES = 0;                                    /* a trial is judged by its attempts */
  for (int i = 0; i < OTA_ATTEMPTS; i++) {
    if (h.attempt[i] == 0xFFFFFFFFUL) { xf_write_word(XF_HDR_WORD(attempt[i]), 0); return; }
  }
  led(1);                                             /* trial used up: roll back */
  if (restore_backup() || restore_golden()) {
    xf_write_word(XF_HDR_WORD(rolledback), 0);
    event(EV_ROLLED_BACK, h.build);
  }
  led(0);
}

static void crash_check(void) {
  if (BKP_CRASHES < BKP_CRASH_LIMIT) return;
  BKP_CRASHES = 0;
  led(1);
  uint32_t cur = app_crc();
  if (BKP_FALLBACK == 0 && backup_valid() &&
      ((const OtaBackupHeader *)OTA_BACKUP_ADDR)->crc != cur && restore_backup()) {
    BKP_FALLBACK = 1;
    event(EV_CRASH_BACKUP, 0);
  } else if (BKP_FALLBACK <= 1 && restore_golden()) {
    BKP_FALLBACK = 2;
    event(EV_CRASH_GOLDEN, 0);
  } else if (BKP_FALLBACK != 3) {
    BKP_FALLBACK = 3;                                 /* nothing else to try: keep booting it */
    event(EV_GAVE_UP, 0);
  }
  led(0);
}

static void jump(uint32_t base) {
  const uint32_t *v = (const uint32_t *)base;
  RCC->AHB1ENR &= ~(RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN);
  SCB->VTOR = base;
  __set_MSP(v[0]);
  __DSB(); __ISB();
  ((void (*)(void))v[1])();
  for (;;) {}
}

static void watchdog_start(void) {                    /* ~32 s safety net; the firmware sets 4 s */
  IWDG->KR = 0xCCCC;
  IWDG->KR = 0x5555;
  IWDG->PR = 6;                                       /* LSI / 256 */
  IWDG->RLR = 0xFFF;
  for (uint32_t n = 0; IWDG->SR && n < 1000000; n++) {}
  IWDG->KR = 0xAAAA;
}

/* ---- low-power sensor mode ---- */
static int rtc_wakeup_armed(void) {                   /* never enter standby without a way out */
  return (RCC->BDCR & (RCC_BDCR_LSERDY | RCC_BDCR_RTCEN)) == (RCC_BDCR_LSERDY | RCC_BDCR_RTCEN) &&
         ((RCC->BDCR >> 8) & 3) == 1 &&                /* RTC clocked by the LSE */
         (RTC->CR & (RTC_CR_WUTE | RTC_CR_WUTIE)) == (RTC_CR_WUTE | RTC_CR_WUTIE);
}

static void standby(void) {
  RTC->ISR &= ~RTC_ISR_WUTF;                          /* ISR[13:8] are not write-protected */
  PWR->CR |= PWR_CR_CWUF | PWR_CR_PDDS;
  SCB->SCR |= SCB_SCR_SLEEPDEEP_Msk;
  __DSB();
  for (;;) __WFI();
}

void boot_main(void) {
  RCC->APB1ENR |= RCC_APB1ENR_PWREN;
  (void)RCC->APB1ENR;
  PWR->CR |= PWR_CR_DBP;
  if (BKP_MAGIC == BKP_MAGIC_VALUE && BKP_SLEEP_REQ == SLEEP_REQ_MAGIC) {
    BKP_SLEEP_REQ = 0;                                /* one request = one sleep */
    if (rtc_wakeup_armed() && ota_vector_ok(OTA_APP_ADDR)) standby();
  }
  if ((PWR->CSR & PWR_CSR_SBF) && BKP_MAGIC == BKP_MAGIC_VALUE && ota_vector_ok(OTA_APP_ADDR)) {
    watchdog_start();                                 /* woken by the RTC: straight to the report */
    jump(OTA_APP_ADDR);                               /* (the firmware reads and clears SBF) */
  }
  watchdog_start();
  spi_init();
  led_init();
  flash_unlock();
  xf_ok = xf_jedec() == XF_JEDEC;
  bkp_init();
  BKP_BOOTS++;
  if (RCC->CSR & (RCC_CSR_IWDGRSTF | RCC_CSR_WWDGRSTF)) BKP_CRASHES++;   /* the firmware clears CSR */

  BKP_BOOTSEEN = BKP_BOOTSEEN_TAG << 24 | BOOT_VERSION << 8 | (xf_ok ? 1 : 0);   /* the firmware checks it */
  if (xf_ok) update();
  crash_check();
  if (!ota_vector_ok(OTA_APP_ADDR) && (restore_backup() || restore_golden()))
    event(EV_RECOVERED, 0);
  journal_sync();                                     /* survives a power loss from here on */

  FLASH->CR |= FLASH_CR_LOCK;
  spi_deinit();
  if (ota_vector_ok(OTA_APP_ADDR)) jump(OTA_APP_ADDR);
  for (;;) {                                          /* no firmware: DFU needed */
    led(1); for (volatile uint32_t i = 0; i < 200000; i++) {}
    led(0); for (volatile uint32_t i = 0; i < 200000; i++) {}
    IWDG->KR = 0xAAAA;
  }
}

/* ---- startup ---- */
extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _estack;

void Reset_Handler(void) {
  for (uint32_t *s = &_sidata, *d = &_sdata; d < &_edata;) *d++ = *s++;
  for (uint32_t *d = &_sbss; d < &_ebss;) *d++ = 0;
  boot_main();
}

void Default_Handler(void) { for (;;) {} }

__attribute__((section(".isr_vector"), used))
const void *const vectors[16] = {
  &_estack, Reset_Handler, Default_Handler, Default_Handler, Default_Handler,
  Default_Handler, Default_Handler, 0, 0, 0, 0, Default_Handler, Default_Handler, 0,
  Default_Handler, Default_Handler,
};
