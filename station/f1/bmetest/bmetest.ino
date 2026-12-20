// bme280 station (Blue Pill) bring-up test: BME280 on I2C2 (SCL PB10, SDA PB11).
// Prints readings over USB serial every 2 s; LED PC13 toggles on each reading.
// Built for dapboot: app at 0x08002000 (upload_method=dfu2Method), flash with
//   send 'B' on the USB serial port (or BOOT1 = 1 + reset), then
//   dfu-util -d 1209:db42 -D bmetest.ino.bin ; the board restarts into the app by itself.
#include <Wire.h>
#include <SPI.h>
#include <RF24.h>

// nRF24 on SPI1 (SCK PA5, MISO PA6, MOSI PA7), CSN PA4, CE PB0, IRQ PB1 (unused here).
// Same air settings as the Pi bridge's SAFE config: ch 80, 250 kbps, address "1Node", ACK payloads.
// Test packets are 32 bytes starting "BT" with version byte 0x42: the Pi's software ignores them
// (it only accepts versions 3-6), but its radio hardware still ACKs them, which proves the link.
RF24 radio(PB0, PA4);
static const uint8_t ADDRESS[6] = "1Node";
static bool radioOk = false;
static uint32_t txOk = 0, txFail = 0;

static void radioInit() {
  radioOk = radio.begin();
  if (radioOk) {
    radio.setAutoAck(true);
    radio.enableDynamicPayloads();
    radio.enableAckPayload();
    radio.openWritingPipe(ADDRESS);
    radio.stopListening();
    radio.setChannel(80);
    radio.setDataRate(RF24_250KBPS);
    radio.setPALevel(RF24_PA_LOW);
    radio.setRetries(5, 15);
    radio.flush_rx(); radio.flush_tx();
  }
}

static void radioReport() {
  char line[140];
  if (!radioOk || !radio.isChipConnected()) {
    Serial.println("   radio: NOT RESPONDING (check CSN PA4, SCK PA5, MISO PA6, MOSI PA7, power)");
    radioInit();
    return;
  }
  uint8_t pkt[32] = {'B', 'T', 0x42};
  memcpy(pkt + 4, &txOk, 4);
  bool ok = radio.write(pkt, sizeof pkt);
  uint8_t arc = radio.getARC();
  uint8_t ackLen = 0;
  if (ok && radio.available()) { ackLen = radio.getDynamicPayloadSize(); uint8_t junk[32]; radio.read(junk, ackLen); }
  ok ? txOk++ : txFail++;
  snprintf(line, sizeof line, "   radio: %s, retries %u, ACK payload %u bytes | sent ok %lu, failed %lu | PA %u rate %u CH %u%s",
           ok ? "ACKED by Pi" : "NO ACK", arc, ackLen, (unsigned long)txOk, (unsigned long)txFail,
           radio.getPALevel(), (unsigned)radio.getDataRate(), radio.getChannel(), radio.isPVariant() ? " (+ variant)" : "");
  Serial.println(line);
}

static uint8_t addr = 0;
static uint16_t T1, P1; static int16_t T2, T3, P2, P3, P4, P5, P6, P7, P8, P9;
static uint8_t H1, H3; static int16_t H2, H4, H5; static int8_t H6;
static int32_t t_fine;

static bool rd(uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(addr); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}
static bool wr(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(addr); Wire.write(reg); Wire.write(v);
  return Wire.endTransmission() == 0;
}
static uint8_t probe(uint8_t a) {            // returns chip id, 0 if nothing answers
  addr = a; uint8_t id = 0;
  return rd(0xD0, &id, 1) ? id : 0;
}

static bool readCalib() {
  uint8_t c[26], h[7];
  if (!rd(0x88, c, 26) || !rd(0xE1, h, 7)) return false;
  T1 = c[0] | c[1] << 8; T2 = c[2] | c[3] << 8; T3 = c[4] | c[5] << 8;
  P1 = c[6] | c[7] << 8; P2 = c[8] | c[9] << 8; P3 = c[10] | c[11] << 8;
  P4 = c[12] | c[13] << 8; P5 = c[14] | c[15] << 8; P6 = c[16] | c[17] << 8;
  P7 = c[18] | c[19] << 8; P8 = c[20] | c[21] << 8; P9 = c[22] | c[23] << 8;
  H1 = c[25];
  H2 = h[0] | h[1] << 8; H3 = h[2];
  H4 = (int16_t)((int8_t)h[3] * 16 | (h[4] & 0x0F));
  H5 = (int16_t)((int8_t)h[5] * 16 | (h[4] >> 4));
  H6 = (int8_t)h[6];
  return true;
}

// Bosch reference integer compensation (BME280 datasheet, section 4.2.3)
static int32_t compT(int32_t adc) {         // 0.01 degC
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

static uint8_t chipId = 0;
static uint32_t n = 0;

static void findSensor() {
  chipId = probe(0x76);
  if (!chipId) chipId = probe(0x77);
  if (chipId && !readCalib()) chipId = 0;
}

void setup() {
  pinMode(PC13, OUTPUT);
  Serial.begin(115200);
  Wire.setSCL(PB10); Wire.setSDA(PB11);
  Wire.begin();
  Wire.setClock(100000);
  findSensor();
  radioInit();
}

// 'B' over USB serial: restart into the dapboot DFU bootloader (no BOOT1 jumper needed).
static void checkCommand() {
  while (Serial.available()) {
    if (Serial.read() != 'B') continue;
    Serial.println("rebooting into DFU bootloader"); Serial.flush(); delay(100);
    RCC->APB1ENR |= RCC_APB1ENR_PWREN | RCC_APB1ENR_BKPEN;
    PWR->CR |= PWR_CR_DBP;
    BKP->DR1 = 0x4F42;                         // dapboot CMD_BOOT in BKP1
    NVIC_SystemReset();
  }
}

void loop() {
  for (int i = 0; i < 20; i++) { checkCommand(); delay(100); }
  digitalWrite(PC13, !digitalRead(PC13));
  n++;
  radioReport();
  if (!chipId) {
    findSensor();
    Serial.print("#"); Serial.print(n); Serial.println(" no sensor at 0x76/0x77");
    return;
  }
  // forced mode, x1 oversampling for T/P/H, filter off (Bosch "weather monitoring")
  bool ok = wr(0xF2, 0x01) && wr(0xF4, 0x25);
  uint32_t t0 = millis();
  delay(10);                                 // x1/x1/x1 takes at most 9.3 ms
  uint8_t st = 0x08;
  while (ok && (st & 0x09) && millis() - t0 < 60) ok = rd(0xF3, &st, 1);
  uint8_t hum = 0, meas = 0; rd(0xF2, &hum, 1); rd(0xF4, &meas, 1);
  uint32_t ms = millis() - t0;
  uint8_t d[8];
  if (!ok || !rd(0xF7, d, 8)) { Serial.print("#"); Serial.print(n); Serial.println(" read error"); chipId = 0; return; }
  int32_t aP = (int32_t)d[0] << 12 | d[1] << 4 | d[2] >> 4;
  int32_t aT = (int32_t)d[3] << 12 | d[4] << 4 | d[5] >> 4;
  int32_t aH = d[6] << 8 | d[7];
  int32_t t = compT(aT);
  uint32_t p = compP(aP), h = compH(aH);
  char line[120];
  snprintf(line, sizeof line, "#%lu addr 0x%02X id 0x%02X%s  T %ld.%02ld C  H %lu.%02lu %%  P %lu.%02lu hPa  (%lu ms)",
           (unsigned long)n, addr, chipId, chipId == 0x60 ? " (BME280)" : chipId == 0x58 ? " (BMP280!)" : " (?)",
           (long)(t / 100), (long)abs(t % 100),
           (unsigned long)(h / 1024), (unsigned long)((h % 1024) * 100 / 1024),
           (unsigned long)(p / 25600), (unsigned long)((p % 25600) / 256),
           (unsigned long)ms);
  Serial.println(line);
  snprintf(line, sizeof line, "   raw T %ld P %ld H %ld | ctrl_hum 0x%02X ctrl_meas 0x%02X | H1 %u H2 %d H3 %u H4 %d H5 %d H6 %d",
           (long)aT, (long)aP, (long)aH, hum, meas, H1, H2, H3, H4, H5, H6);
  Serial.println(line);
}
