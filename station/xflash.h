// W25Q16 external SPI flash on SPI1 (PB3-5), CS PB0 - shares the bus with the nRF24 (CSN PB7).
// Every access is one SPI transaction, so it interleaves safely with RF24's own transactions.
// Writes are verified by reading back; long waits keep the independent watchdog fed.
#pragma once
#include <SPI.h>
#include <IWatchdog.h>
#include "ota_layout.h"

class XFlash {
 public:
  explicit XFlash(uint32_t csPin) : cs_(csPin) {}

  bool begin() {
    pinMode(cs_, OUTPUT);
    digitalWrite(cs_, HIGH);
    simple(0xAB);                                  // release from deep power-down
    delayMicroseconds(50);
    ok_ = jedec() == XF_JEDEC;
    return ok_;
  }
  bool ok() const { return ok_; }
  void powerDown() { if (ok_) simple(0xB9); }     // deep power-down (~1 uA); begin() wakes it

  uint32_t jedec() {
    uint8_t b[3];
    sel(); SPI.transfer(0x9F); for (auto &x : b) x = SPI.transfer(0); desel();
    return (uint32_t)b[0] << 16 | (uint32_t)b[1] << 8 | b[2];
  }

  void read(uint32_t a, void *buf, uint32_t n) {
    uint8_t *p = (uint8_t *)buf;
    sel(); addrCmd(0x03, a);
    while (n--) *p++ = SPI.transfer(0xFF);
    desel();
  }

  uint32_t word(uint32_t a) { uint32_t v; read(a, &v, 4); return v; }

  // Program n bytes (split at 256-byte pages), then verify. Bits can only go 1 -> 0.
  bool program(uint32_t a, const void *data, uint32_t n) {
    const uint8_t *p = (const uint8_t *)data;
    uint32_t a0 = a, n0 = n;
    while (n) {
      uint32_t k = 256 - (a & 255);
      if (k > n) k = n;
      writeEnable();
      sel(); addrCmd(0x02, a);
      for (uint32_t i = 0; i < k; i++) SPI.transfer(p[i]);
      desel();
      if (!waitReady(20)) return false;
      a += k; p += k; n -= k;
    }
    return verify(a0, (const uint8_t *)data, n0);
  }

  bool writeWord(uint32_t a, uint32_t v) { return program(a, &v, 4); }

  // Erase [a, a + n) rounded out to 4 KB sectors, 64 KB blocks where aligned; checks blank.
  bool erase(uint32_t a, uint32_t n) {
    uint32_t end = (a + n + 4095) & ~4095UL;
    a &= ~4095UL;
    for (uint32_t x = a; x < end;) {
      bool block = (x & 0xFFFF) == 0 && end - x >= 0x10000;
      writeEnable();
      sel(); addrCmd(block ? 0xD8 : 0x20, x); desel();
      if (!waitReady(block ? 3000 : 600)) return false;
      x += block ? 0x10000 : 0x1000;
    }
    return blank(a, end - a);
  }

  uint32_t crc(uint32_t a, uint32_t n) {
    uint8_t buf[256];
    uint32_t c = 0;
    while (n) {
      uint32_t k = n > sizeof buf ? sizeof buf : n;
      read(a, buf, k);
      c = ota_crc32_update(c, buf, k);
      a += k; n -= k;
      IWatchdog.reload();
    }
    return c;
  }

 private:
  uint32_t cs_;
  bool ok_ = false;
  const SPISettings set_{16000000, MSBFIRST, SPI_MODE0};

  void sel() { SPI.beginTransaction(set_); digitalWrite(cs_, LOW); }
  void desel() { digitalWrite(cs_, HIGH); SPI.endTransaction(); }
  void simple(uint8_t c) { sel(); SPI.transfer(c); desel(); }
  void writeEnable() { simple(0x06); }
  void addrCmd(uint8_t c, uint32_t a) {
    SPI.transfer(c); SPI.transfer(a >> 16); SPI.transfer(a >> 8); SPI.transfer(a);
  }
  bool waitReady(uint32_t ms) {
    uint32_t t0 = millis();
    for (;;) {
      sel(); SPI.transfer(0x05); uint8_t sr = SPI.transfer(0); desel();
      if (!(sr & 1)) return true;
      if (millis() - t0 > ms) return false;
      IWatchdog.reload();
    }
  }
  bool verify(uint32_t a, const uint8_t *p, uint32_t n) {
    uint8_t buf[64];
    while (n) {
      uint32_t k = n > sizeof buf ? sizeof buf : n;
      read(a, buf, k);
      if (memcmp(buf, p, k)) return false;
      a += k; p += k; n -= k;
    }
    return true;
  }
  bool blank(uint32_t a, uint32_t n) {
    uint8_t buf[256];
    while (n) {
      uint32_t k = n > sizeof buf ? sizeof buf : n;
      read(a, buf, k);
      for (uint32_t i = 0; i < k; i++) if (buf[i] != 0xFF) return false;
      a += k; n -= k;
      IWatchdog.reload();
    }
    return true;
  }
};
