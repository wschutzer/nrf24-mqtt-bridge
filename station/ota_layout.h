/*
  Over-the-air update layout, v2 - shared by the bootloader (boot/boot.c) and the station
  firmware (station.ino). Goal: an update can only ever end in a firmware that runs.

  Internal flash (STM32F407VE, 512 KB):
    0x08000000  S0      16 KB  bootloader
    0x08004000  S1-S3   48 KB  unused
    0x08010000  S4+S5  192 KB  application slot (images up to OTA_MAX_IMAGE)
    0x08040000  S6     128 KB  v1 staging (bootloader v1 only; ignored from v2 on)
    0x08060000  S7     128 KB  backup: the firmware that ran before the last install

  External flash W25Q16 (2 MB, SPI1 PB3-5, CS PB0; the nRF24 shares the bus, CSN PB7):
    0x000000  staging: header (4 KB sector) + image from 0x001000, up to 0x040000
    0x040000  golden:  header (4 KB sector) + image from 0x041000 - a known-good firmware,
              the last resort when both the app slot and the backup fail

  Update life cycle (status words are written once, 0xFFFFFFFF -> 0, and only erased when
  the next upload erases the staging area):
    1. the firmware receives the image into external staging, checks size, CRC32 and vectors,
       writes size/crc/build/trial and finally `magic`, and resets;
    2. the bootloader re-checks the staging CRC, copies the app slot to the backup (once per
       image), copies staging into the app slot, verifies it, clears `installed` -> TRIAL;
    3. every TRIAL boot uses up one `attempt`; with none left the backup is restored;
    4. the firmware clears `confirmed` when the Pi confirms it over the radio; unconfirmed it
       resets itself after `trial_s` seconds.
  Crash loops of a CONFIRMED firmware (watchdog resets before it ran BKP_HEALTHY_MS) are
  counted in RTC backup registers: after BKP_CRASH_LIMIT the bootloader restores the backup,
  and if that crashes too, the golden image. Intentional resets clear the counter first.
*/
#pragma once
#include <stdint.h>

/* ---- internal flash ---- */
#define OTA_APP_ADDR      0x08010000UL
#define OTA_APP_SECTORS   {4, 5}
#define OTA_V1_STAGE_ADDR 0x08040000UL
#define OTA_BACKUP_ADDR   0x08060000UL
#define OTA_BACKUP_SECTOR 7
#define OTA_HDR_SIZE      0x200UL
#define OTA_MAX_IMAGE     (0x20000UL - OTA_HDR_SIZE)      /* 130560 bytes: fits the backup sector */
#define OTA_BACKUP_IMAGE  (OTA_BACKUP_ADDR + OTA_HDR_SIZE)

/* ---- external flash ---- */
#define XF_STAGE          0x000000UL
#define XF_STAGE_IMAGE    0x001000UL
#define XF_GOLDEN         0x040000UL
#define XF_GOLDEN_IMAGE   0x041000UL
#define XF_REGION_SIZE    0x040000UL
#define XF_JEDEC          0xEF4015UL      /* Winbond W25Q16 */

#define OTA_MAGIC         0x3241544FUL    /* "OTA2" staging header */
#define OTA_BACKUP_MAGIC  0x3142544FUL    /* "OTB1" backup header (unchanged from v1) */
#define OTA_GOLDEN_MAGIC  0x31444C47UL    /* "GLD1" golden header */
#define OTA_ATTEMPTS      3
#define OTA_TRIAL_S_DEFAULT 300

#define OTA_BOOTINFO_ADDR 0x08000100UL
#define OTA_BOOT_ID       "OTABOOT1"

/* ---- RTC backup registers (kept over resets; over power loss too with the coin cell) ---- */
#define BKP_MAGIC_VALUE   0x57A71002UL
#define BKP_MAGIC         (RTC->BKP0R)    /* the registers below are valid */
#define BKP_CRASHES       (RTC->BKP1R)    /* watchdog resets before BKP_HEALTHY_MS, in a row */
#define BKP_FALLBACK      (RTC->BKP2R)    /* 0 none, 1 backup restored, 2 golden restored, 3 out of options */
#define BKP_EVENT         (RTC->BKP3R)    /* last update event: code << 24 | boot count & 0xFFFFFF */
#define BKP_EVENT_BUILD   (RTC->BKP4R)    /* build of the image the event concerns */
#define BKP_BOOTS         (RTC->BKP5R)    /* boots counted by the bootloader */
#define BKP_BOOTSEEN      (RTC->BKP6R)    /* bootloader v3+, every boot: 0xB0 << 24 | version << 8 | xflash ok */
#define BKP_BOOTSEEN_TAG  0xB0UL
/* low-power sensor mode (bootloader v4+): the firmware cannot sleep itself, as the watchdog
   cannot be stopped and runs on in standby. It arms the RTC wake-up timer, writes
   BKP_SLEEP_REQ and resets: a reset stops the watchdog, and the bootloader enters standby
   before starting it again. The RTC wakes the chip (a reset with PWR_CSR_SBF set): the
   bootloader skips all checks and starts the firmware, which sends its report. */
#define BKP_SLEEP_REQ     (RTC->BKP7R)
#define SLEEP_REQ_MAGIC   0x51EE7001UL
#define BKP_SLEEP_CFG     (RTC->BKP8R)    /* firmware: interval_s u16 | awake_idle_s u8 << 16 | pa step << 24 */
#define BKP_WAKES         (RTC->BKP9R)    /* firmware: wakes from standby (report sequence) */
#define BKP_SLEEP_STAT    (RTC->BKP10R)   /* firmware: last awake ms u16 | failed reports in a row u16 << 16 */
#define BKP_HEALTHY_MS    600000UL        /* 10 min without a watchdog reset = healthy */
#define BKP_CRASH_LIMIT   3

enum {                                    /* BKP_EVENT codes */
  EV_NONE = 0, EV_INSTALLED = 1, EV_REJECTED = 2, EV_ROLLED_BACK = 3, EV_CRASH_BACKUP = 4,
  EV_CRASH_GOLDEN = 5, EV_GAVE_UP = 6, EV_BOOT_UPDATED = 7, EV_RECOVERED = 8,
};

typedef struct {                          /* external staging header, at XF_STAGE */
  uint32_t magic;                         /* written last by the firmware: image complete */
  uint32_t size, crc, build, trial_s;
  uint32_t installed;                     /* bootloader: 0 = copied into the app slot */
  uint32_t attempt[OTA_ATTEMPTS];         /* bootloader: one cleared per trial boot */
  uint32_t confirmed;                     /* firmware: 0 = confirmed by the Pi */
  uint32_t rolledback;                    /* bootloader: 0 = backup restored (or image rejected) */
} OtaHeader;

typedef struct {                          /* internal backup header, at OTA_BACKUP_ADDR */
  uint32_t magic, size, crc;
  uint32_t for_crc;                       /* CRC of the staging image this backup was made for */
} OtaBackupHeader;

typedef struct {                          /* external golden header, at XF_GOLDEN */
  uint32_t magic, size, crc, build;
} GoldenHeader;

typedef struct {
  char id[8];                             /* OTA_BOOT_ID */
  uint32_t version;
} BootInfo;

static inline uint32_t ota_crc32_update(uint32_t c, const uint8_t *p, uint32_t n) {
  c = ~c;                                 /* zlib-compatible, chainable */
  while (n--) {
    c ^= *p++;
    for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320UL & (0UL - (c & 1)));
  }
  return ~c;
}

static inline uint32_t ota_crc32(const uint8_t *p, uint32_t n) { return ota_crc32_update(0, p, n); }

/* Plausible SP + reset vector for an image whose first 8 bytes are `v`? Every image is
   linked to run from OTA_APP_ADDR, wherever it is stored. */
static inline int ota_vectors_ok(const uint32_t *v) {
  return v[0] >= 0x20000000UL && v[0] <= 0x20020000UL && (v[0] & 3) == 0 &&
         v[1] > OTA_APP_ADDR && v[1] < OTA_APP_ADDR + OTA_MAX_IMAGE && (v[1] & 1);
}
static inline int ota_vector_ok(uint32_t at) { return ota_vectors_ok((const uint32_t *)at); }
