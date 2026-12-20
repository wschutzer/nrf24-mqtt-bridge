//! 'BM' report of the "bme280" station (Blue Pill + BME280 + BH1750,
//! station/f1/bme280/bme280.ino, struct Report). 32 bytes, little endian:
//!
//!   0 "BM"  2 ver  3 flags  4 runs u32  8 temp i16 (C x100)  10 hum u16 (% x100)
//!   v1: 12 pres u32 (Pa)
//!   v2: 12 pres u16 (2 Pa units)  14 lux u16 (< 0x8000: lux, else (v & 0x7FFF) x 4 lux)
//!   16 vdd u16 (mV)  18 bat u16 (mV)  20 sol u16 (mV)  22 tries u8
//!   23 lost u8  24 awake_ms u16  26 interval u16 (s)  28 build u32

pub const SENSOR_OK: u8 = 1;
pub const BAT: u8 = 2;
pub const SOL: u8 = 4;
pub const COLD: u8 = 8;
pub const USB: u8 = 16;
pub const WDT: u8 = 32;
pub const PA_LOW: u8 = 64;
pub const LUX: u8 = 128; // v2: the BH1750 answered and `lux` is valid
/// hum value of a BMP280 (no humidity sensor)
pub const HUM_NONE: u16 = 0xFFFF;

#[derive(Clone, Debug, PartialEq)]
pub struct Bme {
    pub flags: u8,
    pub runs: u32,
    pub temp: i16,
    pub hum: u16,
    /// Pa
    pub pres: u32,
    /// v1: None (no light sensor in the format); v2: None when the BH1750 is missing
    pub lux: Option<u32>,
    pub ver: u8,
    pub vdd: u16,
    pub bat: u16,
    pub sol: u16,
    /// low nibble: attempt of this packet; high nibble: retransmits the previous report needed
    pub tries: u8,
    pub lost: u8,
    pub awake_ms: u16,
    pub interval: u16,
    pub build: u32,
}

impl Bme {
    pub fn parse(d: &[u8]) -> Option<Bme> {
        if d.len() != 32 || &d[..2] != b"BM" || !(d[2] == 1 || d[2] == 2) {
            return None;
        }
        let u16_at = |i: usize| u16::from_le_bytes([d[i], d[i + 1]]);
        let u32_at = |i: usize| u32::from_le_bytes([d[i], d[i + 1], d[i + 2], d[i + 3]]);
        let (pres, lux) = if d[2] == 1 {
            (u32_at(12), None)
        } else {
            let v = u16_at(14) as u32;
            let lux = if v & 0x8000 == 0 { v } else { (v & 0x7FFF) * 4 };
            (u16_at(12) as u32 * 2, (d[3] & LUX != 0).then_some(lux))
        };
        Some(Bme {
            ver: d[2],
            lux,
            flags: d[3],
            runs: u32_at(4),
            temp: u16_at(8) as i16,
            hum: u16_at(10),
            pres,
            vdd: u16_at(16),
            bat: u16_at(18),
            sol: u16_at(20),
            tries: d[22],
            lost: d[23],
            awake_ms: u16_at(24),
            interval: u16_at(26),
            build: u32_at(28),
        })
    }

    /// Same report again (its ACK was lost and the station resent it)?
    pub fn key(&self) -> (u32, u32) {
        (self.runs, self.build)
    }

    /// The MQTT payload, byte for byte what bridge.py published:
    /// {"t":"2026-12-11 13:12:52","temp":27.5,"hum":100,"pres":918,"bat":378,"runs":20091,
    ///  "time":1796994772,"sol":0,"wdt":0,"retx":0,"lost":0}
    /// temp/hum/pres are null when the station reports its sensor missing (never fake zeros);
    /// bat and sol are volts x 100, 0 when their divider is not fitted.
    pub fn json(&self, rx_unix: i64, local_stamp: &str) -> String {
        let sensor = self.flags & SENSOR_OK != 0;
        let opt = |s: String| if sensor { s } else { "null".into() };
        format!(
            concat!(
                r#"{{"t":"{}","temp":{},"hum":{},"pres":{}{},"bat":{},"runs":{},"time":{},"sol":{},"#,
                r#""wdt":{},"retx":{},"lost":{}}}"#
            ),
            local_stamp,
            opt(format!("{:.1}", self.temp as f64 / 100.0)),
            if self.hum == HUM_NONE { "null".into() } else { opt(round_half_even(self.hum as u64, 100).to_string()) },
            opt(round_half_even(self.pres as u64, 100).to_string()),
            match (self.ver, self.lux) {
                (1, _) => String::new(), // v1 stations: exactly the old payload
                (_, Some(l)) => format!(r#","lux":{l}"#),
                (_, None) => r#","lux":null"#.into(), // light sensor missing: never a fake 0
            },
            if self.flags & BAT != 0 { round_half_even(self.bat as u64, 10) } else { 0 },
            self.runs,
            rx_unix,
            if self.flags & SOL != 0 { round_half_even(self.sol as u64, 10) } else { 0 },
            (self.flags & WDT != 0) as u8,
            self.tries >> 4,
            self.lost,
        )
    }

    /// One journal line per report.
    pub fn describe(&self) -> String {
        let mut notes = Vec::new();
        for (bit, n) in [(COLD, "power-on/reset start"), (WDT, "WATCHDOG reset"), (USB, "USB terminal mode")] {
            if self.flags & bit != 0 {
                notes.push(n.to_string());
            }
        }
        if self.flags & SENSOR_OK != 0 && self.hum == HUM_NONE {
            notes.push("BMP280: no humidity".into());
        }
        if self.ver >= 2 && self.lux.is_none() {
            notes.push("LIGHT SENSOR MISSING".into());
        }
        if self.flags & SENSOR_OK == 0 {
            notes.push("SENSOR MISSING".into());
        }
        if self.lost > 0 {
            notes.push(format!("{} reports lost before", self.lost));
        }
        if self.flags & PA_LOW != 0 {
            notes.push("PA LOW (fallback)".into());
        }
        format!(
            "bme280 #{}: {:.2} C, {} %, {:.1} hPa{}, Vdd {} mV, try {} (previous report: {} retransmits), \
             previous wake {} ms, every {} s{}",
            self.runs,
            self.temp as f64 / 100.0,
            if self.hum == HUM_NONE { "-".to_string() } else { format!("{:.0}", self.hum as f64 / 100.0) },
            self.pres as f64 / 100.0,
            self.lux.map(|l| format!(", {l} lx")).unwrap_or_default(),
            self.vdd,
            self.tries & 15,
            self.tries >> 4,
            self.awake_ms,
            self.interval,
            if notes.is_empty() { String::new() } else { format!(" - {}", notes.join(", ")) }
        )
    }
}

/// n / d rounded like Python's round(): ties go to the even neighbour.
pub fn round_half_even(n: u64, d: u64) -> u64 {
    let (q, r) = (n / d, n % d);
    if 2 * r > d || (2 * r == d && q % 2 == 1) { q + 1 } else { q }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn packet() -> [u8; 32] {
        let mut p = [0u8; 32];
        p[..2].copy_from_slice(b"BM");
        p[2] = 1;
        p[3] = SENSOR_OK | BAT | SOL;
        p[4..8].copy_from_slice(&724u32.to_le_bytes());
        p[8..10].copy_from_slice(&2230i16.to_le_bytes());
        p[10..12].copy_from_slice(&10000u16.to_le_bytes());
        p[12..16].copy_from_slice(&91800u32.to_le_bytes());
        p[16..18].copy_from_slice(&3289u16.to_le_bytes());
        p[18..20].copy_from_slice(&3894u16.to_le_bytes());
        p[20..22].copy_from_slice(&5125u16.to_le_bytes());
        p[22] = 0x21;
        p[23] = 3;
        p[24..26].copy_from_slice(&24u16.to_le_bytes());
        p[26..28].copy_from_slice(&60u16.to_le_bytes());
        p[28..32].copy_from_slice(&1797095642u32.to_le_bytes());
        p
    }

    #[test]
    fn parses_and_formats() {
        let b = Bme::parse(&packet()).unwrap();
        assert_eq!(b.runs, 724);
        assert_eq!(b.build, 1797095642);
        assert_eq!(
            b.json(1797537125, "2026-12-17 22:52:05"),
            r#"{"t":"2026-12-17 22:52:05","temp":22.3,"hum":100,"pres":918,"bat":389,"runs":724,"time":1797537125,"sol":512,"wdt":0,"retx":2,"lost":3}"#
        );
    }

    #[test]
    fn missing_sensor_is_null() {
        let mut p = packet();
        p[3] = 0;
        let j = Bme::parse(&p).unwrap().json(1, "x");
        assert!(j.contains(r#""temp":null,"hum":null,"pres":null,"bat":0"#), "{j}");
        assert!(j.contains(r#""sol":0,"#), "{j}");
    }

    #[test]
    fn rejects_other_packets() {
        let mut p = packet();
        p[2] = 3;
        assert!(Bme::parse(&p).is_none());
        assert!(Bme::parse(&packet()[..31]).is_none());
        p[2] = 1;
        p[0] = b'T';
        assert!(Bme::parse(&p).is_none());
    }

    fn packet_v2(lux: u16, flags: u8) -> [u8; 32] {
        let mut p = packet();
        p[2] = 2;
        p[3] = flags;
        p[12..14].copy_from_slice(&45901u16.to_le_bytes()); // 91802 Pa
        p[14..16].copy_from_slice(&lux.to_le_bytes());
        p
    }

    #[test]
    fn v2_with_lux() {
        let b = Bme::parse(&packet_v2(1234, SENSOR_OK | BAT | SOL | LUX)).unwrap();
        assert_eq!((b.pres, b.lux), (91802, Some(1234)));
        assert_eq!(
            b.json(1797537125, "2026-12-17 22:52:05"),
            r#"{"t":"2026-12-17 22:52:05","temp":22.3,"hum":100,"pres":918,"lux":1234,"bat":389,"runs":724,"time":1797537125,"sol":512,"wdt":0,"retx":2,"lost":3}"#
        );
        assert!(b.describe().contains("918.0 hPa, 1234 lx, Vdd"), "{}", b.describe());
        let bright = Bme::parse(&packet_v2(0x8000 | 25000, SENSOR_OK | LUX)).unwrap();
        assert_eq!(bright.lux, Some(100000));
        let mut p = packet_v2(10, SENSOR_OK | LUX);
        p[10..12].copy_from_slice(&HUM_NONE.to_le_bytes());
        let bmp = Bme::parse(&p).unwrap();
        assert!(bmp.json(1, "x").contains(r#""temp":22.3,"hum":null,"pres":918,"lux":10"#));
    }

    #[test]
    fn v2_light_sensor_missing() {
        let b = Bme::parse(&packet_v2(0, SENSOR_OK)).unwrap();
        assert_eq!(b.lux, None);
        assert!(b.json(1, "x").contains(r#""pres":918,"lux":null,"bat":0"#));
        assert!(b.describe().contains("LIGHT SENSOR MISSING"));
    }

    #[test]
    fn rounding_matches_python() {
        assert_eq!(round_half_even(250, 100), 2);
        assert_eq!(round_half_even(350, 100), 4);
        assert_eq!(round_half_even(349, 100), 3);
        assert_eq!(round_half_even(3895, 10), 390);
        assert_eq!(round_half_even(3885, 10), 388);
    }
}
