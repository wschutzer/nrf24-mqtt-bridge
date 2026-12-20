// On-chip RTC on the 32.768 kHz crystal (LSE), kept running by the CR1220 cell on VBAT.
// Register level: start, read and set as Unix time (UTC). The Pi sets it over the radio.
#pragma once
#ifndef RTC_HOST_TEST
#include <Arduino.h>
#endif
#include <stdint.h>

namespace rtc {

inline uint8_t bcd(uint32_t v) { return (v / 10) << 4 | (v % 10); }
inline uint32_t unbcd(uint32_t b) { return (b >> 4) * 10 + (b & 15); }

#ifndef RTC_HOST_TEST
inline void backupAccess() {
  RCC->APB1ENR |= RCC_APB1ENR_PWREN;
  (void)RCC->APB1ENR;
  PWR->CR |= PWR_CR_DBP;
}

// Make sure the RTC runs on the LSE. Returns false if the crystal does not start.
inline bool begin(uint32_t waitMs = 2000) {
  backupAccess();
  if (!(RCC->BDCR & RCC_BDCR_LSERDY)) {
    RCC->BDCR |= RCC_BDCR_LSEON;
    uint32_t t0 = millis();
    while (!(RCC->BDCR & RCC_BDCR_LSERDY)) {
      if (millis() - t0 > waitMs) return false;
      IWDG->KR = 0xAAAA;
    }
  }
  if (((RCC->BDCR >> 8) & 3) == 0) RCC->BDCR |= RCC_BDCR_RTCSEL_0;   // LSE; settable once
  if (((RCC->BDCR >> 8) & 3) != 1) return false;                    // stuck on another clock
  RCC->BDCR |= RCC_BDCR_RTCEN;
  RTC->WPR = 0xCA; RTC->WPR = 0x53;                // resync the shadow registers after reset
  RTC->ISR &= ~RTC_ISR_RSF;
  RTC->WPR = 0xFF;
  uint32_t t0 = millis();
  while (!(RTC->ISR & RTC_ISR_RSF) && millis() - t0 < 100) {}
  return true;
}

// Wake-up timer on the 1 Hz clock (ck_spre): fires every `seconds` (1..65536). Its event
// takes the chip out of standby (the bootloader checks it is armed before sleeping).
inline bool armWakeup(uint32_t seconds) {
  if (!seconds || seconds > 65536) return false;
  backupAccess();
  RTC->WPR = 0xCA; RTC->WPR = 0x53;
  RTC->CR &= ~(RTC_CR_WUTE | RTC_CR_WUTIE);
  uint32_t t0 = millis();
  while (!(RTC->ISR & RTC_ISR_WUTWF))
    if (millis() - t0 > 100) { RTC->WPR = 0xFF; return false; }
  RTC->WUTR = seconds - 1;
  RTC->CR = (RTC->CR & ~RTC_CR_WUCKSEL) | (4 << RTC_CR_WUCKSEL_Pos) | RTC_CR_WUTIE | RTC_CR_WUTE;
  RTC->ISR &= ~RTC_ISR_WUTF;
  RTC->WPR = 0xFF;
  return true;
}

inline bool running() { return (RCC->BDCR & (RCC_BDCR_LSERDY | RCC_BDCR_RTCEN)) == (RCC_BDCR_LSERDY | RCC_BDCR_RTCEN); }
inline bool isSet() { return running() && (RTC->ISR & RTC_ISR_INITS); }   // calendar year != 0
#endif

static const uint16_t DAYS_BEFORE[] = {0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334};

// Pure calendar arithmetic (1970-2099, where every 4th year is a leap year); unit-tested on the Pi.
inline uint32_t calToUnix(uint32_t y, uint32_t m, uint32_t d, uint32_t hh, uint32_t mi, uint32_t ss) {
  uint32_t days = (y - 1970) * 365 + (y - 1969) / 4 + DAYS_BEFORE[m - 1] + d - 1;
  if (m > 2 && y % 4 == 0) days++;
  return days * 86400 + hh * 3600 + mi * 60 + ss;
}

inline void unixToCal(uint32_t t, uint32_t &y, uint32_t &m, uint32_t &d, uint32_t &hh, uint32_t &mi,
                      uint32_t &ss, uint32_t &wday) {
  uint32_t secs = t % 86400, days = t / 86400;     // days since 1970-01-01, a Thursday
  wday = (days + 3) % 7 + 1;                       // 1 = Monday (RTC convention)
  hh = secs / 3600; mi = secs / 60 % 60; ss = secs % 60;
  y = 1970;
  for (;;) {
    uint32_t len = (y % 4 == 0) ? 366 : 365;
    if (days < len) break;
    days -= len; y++;
  }
  bool leap = y % 4 == 0;
  m = 1;
  while (m < 12 && days >= DAYS_BEFORE[m] + (leap && m >= 2 ? 1u : 0u)) m++;
  d = days - DAYS_BEFORE[m - 1] - (leap && m > 2 ? 1 : 0) + 1;
}

#ifndef RTC_HOST_TEST
inline uint32_t now() {                            // Unix seconds, 0 if not running
  if (!running()) return 0;
  uint32_t tr = RTC->TR, dr = RTC->DR;             // TR first: locks DR until it is read
  uint32_t m = unbcd(dr >> 8 & 0x1F), d = unbcd(dr & 0x3F);
  if (m < 1 || m > 12 || d < 1) return 0;
  return calToUnix(2000 + unbcd(dr >> 16 & 0xFF), m, d, unbcd(tr >> 16 & 0x3F), unbcd(tr >> 8 & 0x7F),
                   unbcd(tr & 0x7F));
}

inline bool set(uint32_t t) {                      // t: Unix seconds in 2000..2099
  if (!running() || t < 946684800UL || t >= 4102444800UL) return false;
  uint32_t y, m, d, hh, mi, ss, wday;
  unixToCal(t, y, m, d, hh, mi, ss, wday);
  uint32_t tr = bcd(hh) << 16 | bcd(mi) << 8 | bcd(ss);
  uint32_t dr = bcd(y - 2000) << 16 | wday << 13 | bcd(m) << 8 | bcd(d);
  backupAccess();
  RTC->WPR = 0xCA; RTC->WPR = 0x53;
  RTC->ISR |= RTC_ISR_INIT;
  uint32_t t0 = millis();
  while (!(RTC->ISR & RTC_ISR_INITF)) {
    if (millis() - t0 > 100) { RTC->ISR &= ~RTC_ISR_INIT; RTC->WPR = 0xFF; return false; }
  }
  RTC->PRER = 0xFF;                                // synchronous /256 first, then asynchronous /128
  RTC->PRER |= 0x7FUL << 16;                       // 32768 / 128 / 256 = 1 Hz
  RTC->TR = tr;
  RTC->DR = dr;
  RTC->CR &= ~RTC_CR_FMT;                          // 24 h
  RTC->ISR &= ~(RTC_ISR_INIT | RTC_ISR_RSF);
  RTC->WPR = 0xFF;
  t0 = millis();
  while (!(RTC->ISR & RTC_ISR_RSF) && millis() - t0 < 100) {}
  uint32_t n = now();
  return n == t || n == t + 1;                     // the second may tick meanwhile
}
#endif

}  // namespace rtc
