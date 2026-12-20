/*
  Counter journal in the external flash: keeps the RTC backup-register counters (crashes,
  fallback, last event + build, boots) over power losses. The backup domain is lost on this
  board when the power goes (the cell does not reach VBAT), so the bootloader restores the
  registers from here when it finds them wiped.

  Two 4 KB sectors, 128 records of 32 bytes each. A record is appended (never rewritten); the
  newest valid one (highest seq, CRC good) wins. A torn write leaves a record with a bad CRC,
  which is skipped, and the slot counts as used. When the sector holding the newest record is
  full, the other sector is erased and writing continues there: each sector is erased once per
  128 writes (W25Q16: 100 000 erase cycles).

  Shared by the bootloader (C) and the firmware (C++). Before including, define:
    JR_READ(addr, buf, n)      read n bytes
    JR_PROG(addr, buf, n)      program n bytes within one page; returns nonzero if ok
    JR_ERASE(addr)             erase the 4 KB sector at addr; returns nonzero if ok
*/
#ifndef JOURNAL_H
#define JOURNAL_H

#include <stdint.h>
#include <string.h>

#define JR_BASE      0x0F0000UL          /* sectors JR_BASE and JR_BASE + 0x1000 */
#define JR_SECTOR    0x1000UL
#define JR_SLOTS     (JR_SECTOR / sizeof(JournalRec))
#define JR_MAGIC     0x314C524AUL        /* "JRL1" */
#define JR_VALUES    5

typedef struct {
  uint32_t magic, seq;
  uint32_t v[JR_VALUES];                 /* crashes, fallback, event, event build, boots */
  uint32_t crc;                          /* of the 28 bytes before it */
} JournalRec;

typedef struct {
  int found;                             /* a valid record exists */
  JournalRec last;
  uint32_t next;                         /* address for the next record; 0 = erase needed first */
  uint32_t erase;                        /* sector to erase before writing at `next` (0 = none) */
} JournalScan;

static inline int jr_valid(const JournalRec *r) {
  return r->magic == JR_MAGIC && ota_crc32((const uint8_t *)r, 28) == r->crc;
}

static inline int jr_blank(const JournalRec *r) {
  const uint32_t *w = (const uint32_t *)r;
  for (unsigned i = 0; i < sizeof *r / 4; i++) if (w[i] != 0xFFFFFFFFUL) return 0;
  return 1;
}

static inline void jr_scan(JournalScan *s) {
  JournalRec r;
  uint32_t best_addr = 0;
  s->found = 0; s->next = 0; s->erase = 0;
  for (uint32_t sec = 0; sec < 2; sec++)
    for (uint32_t i = 0; i < JR_SLOTS; i++) {
      uint32_t a = JR_BASE + sec * JR_SECTOR + i * sizeof r;
      JR_READ(a, &r, sizeof r);
      if (jr_valid(&r) && (!s->found || (int32_t)(r.seq - s->last.seq) > 0)) {
        s->found = 1; s->last = r; best_addr = a;
      }
    }
  /* records are appended in order: the next slot is the first blank one after the newest */
  uint32_t sec_base = s->found ? best_addr & ~(JR_SECTOR - 1) : JR_BASE;
  uint32_t a = s->found ? best_addr + sizeof r : JR_BASE;
  for (; a < sec_base + JR_SECTOR; a += sizeof r) {
    JR_READ(a, &r, sizeof r);
    if (jr_blank(&r)) { s->next = a; return; }
  }
  /* sector full (or holds garbage): start over in the other one */
  s->next = s->found ? (sec_base == JR_BASE ? JR_BASE + JR_SECTOR : JR_BASE) : JR_BASE;
  s->erase = s->next;
}

/* Append a record with these values; returns nonzero if it reads back valid. */
static inline int jr_append(const uint32_t v[JR_VALUES]) {
  JournalScan s;
  jr_scan(&s);
  if (s.found && !memcmp(s.last.v, v, sizeof s.last.v)) return 1;     /* nothing new */
  JournalRec r;
  r.magic = JR_MAGIC;
  r.seq = s.found ? s.last.seq + 1 : 1;
  memcpy(r.v, v, sizeof r.v);
  r.crc = ota_crc32((const uint8_t *)&r, 28);
  if (s.erase && !JR_ERASE(s.erase)) return 0;
  if (!JR_PROG(s.next, &r, sizeof r)) return 0;
  JournalRec back;
  JR_READ(s.next, &back, sizeof back);
  return !memcmp(&back, &r, sizeof r);
}

/* Newest values; returns 0 if the journal is empty. */
static inline int jr_latest(uint32_t v[JR_VALUES]) {
  JournalScan s;
  jr_scan(&s);
  if (s.found) memcpy(v, s.last.v, sizeof s.last.v);
  return s.found;
}

#endif
