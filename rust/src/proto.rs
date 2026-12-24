//! Station protocol v3 (docs/protocol.md; station side: station/f1/bme280/bme280.ino).
//!
//! Every message fits in 24 bytes (one RF24Network frame), so the same payloads can later
//! travel over a mesh. All v3 stations send to the bridge's pipe 2 ("2Node"); the first byte says
//! what a message is, the second is the station's node id (1..254). Little endian.
//!
//!   'R' report  0 'R'  1 node  2 layout id  3 runs u24  6 flags (bits 0-3) | attempt << 4
//!               7 previous report's retransmits << 4 | reports lost before (0-15, 15 = 15+)
//!               8.. the values, in the order and sizes of the layout
//!   'I' info    0 'I'  1 node  2 channel  3 home channel  4 interval u16 (s)  6 build u32
//!               10 chip UID (12 bytes)  22 protocol version (3)
//!   'L' layout  0 'L'  1 node  2 layout id (CRC-8 of the descriptors)  3 count  4.. descriptors:
//!               quantity (bits 0-5) | size << 6, size 0 = u8, 1 = u16, 2 = i16, 3 = i32
//!
//! Commands go back on the ACK payloads of pipe 2:
//!   'C' 0 'C'  1 node  2 op  3 arg u16  [5 FNV-1a hash of the UID, u32: OP_NODE only]
//!   ops: 1 channel (0-83), 2 interval (10-3600 s), 3 node id, 4 send 'I' + 'L'
//! A station answers every command with 'I' + 'L' in the same wake.

use crate::station::round_half_even;

pub const MAX_PAYLOAD: usize = 24;

pub const F_COLD: u8 = 1;
pub const F_WDT: u8 = 2;
pub const F_USB: u8 = 4;
pub const F_FALLBACK: u8 = 8;

pub const OP_CHANNEL: u8 = 1;
pub const OP_INTERVAL: u8 = 2;
pub const OP_NODE: u8 = 3;
pub const OP_INFO: u8 = 4;

pub fn crc8(d: &[u8]) -> u8 {
    let mut c = 0u8;
    for &b in d {
        c ^= b;
        for _ in 0..8 {
            c = if c & 0x80 != 0 { (c << 1) ^ 0x07 } else { c << 1 };
        }
    }
    c
}

pub fn fnv1a(d: &[u8]) -> u32 {
    d.iter().fold(2166136261u32, |h, &b| (h ^ b as u32).wrapping_mul(16777619))
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Field(pub u8);

impl Field {
    pub fn quantity(self) -> u8 {
        self.0 & 0x3F
    }
    pub fn len(self) -> usize {
        [1, 2, 2, 4][(self.0 >> 6) as usize]
    }
    /// Raw value, or None for the "missing" marker (all ones / the most negative number).
    pub fn read(self, d: &[u8]) -> Option<i64> {
        match self.0 >> 6 {
            0 => (d[0] != 0xFF).then_some(d[0] as i64),
            1 => {
                let v = u16::from_le_bytes([d[0], d[1]]);
                (v != 0xFFFF).then_some(v as i64)
            }
            2 => {
                let v = i16::from_le_bytes([d[0], d[1]]);
                (v != i16::MIN).then_some(v as i64)
            }
            _ => {
                let v = i32::from_le_bytes([d[0], d[1], d[2], d[3]]);
                (v != i32::MIN).then_some(v as i64)
            }
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Layout {
    pub id: u8,
    pub fields: Vec<Field>,
}

impl Layout {
    pub fn bytes(&self) -> Vec<u8> {
        self.fields.iter().map(|f| f.0).collect()
    }
    pub fn from_bytes(d: &[u8]) -> Layout {
        Layout { id: crc8(d), fields: d.iter().map(|&b| Field(b)).collect() }
    }
    pub fn value_len(&self) -> usize {
        self.fields.iter().map(|f| f.len()).sum()
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Report {
    pub node: u8,
    pub layout: u8,
    pub runs: u32,
    pub flags: u8,
    pub attempt: u8,
    pub prev_retx: u8,
    pub lost: u8,
    pub values: Vec<u8>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Info {
    pub node: u8,
    pub channel: u8,
    pub home: u8,
    pub interval: u16,
    pub build: u32,
    pub uid: [u8; 12],
    pub version: u8,
}

impl Info {
    pub fn uid_hex(&self) -> String {
        self.uid.iter().map(|b| format!("{b:02x}")).collect()
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum Msg {
    Report(Report),
    Info(Info),
    Layout(u8, Layout),
}

pub fn parse(d: &[u8]) -> Option<Msg> {
    if d.len() < 2 || d.len() > MAX_PAYLOAD || d[1] == 0 || d[1] == 255 {
        return None;
    }
    match d[0] {
        b'R' if d.len() >= 8 => Some(Msg::Report(Report {
            node: d[1],
            layout: d[2],
            runs: u32::from_le_bytes([d[3], d[4], d[5], 0]),
            flags: d[6] & 0x0F,
            attempt: d[6] >> 4,
            prev_retx: d[7] >> 4,
            lost: d[7] & 0x0F,
            values: d[8..].to_vec(),
        })),
        b'I' if d.len() >= 23 => Some(Msg::Info(Info {
            node: d[1],
            channel: d[2],
            home: d[3],
            interval: u16::from_le_bytes([d[4], d[5]]),
            build: u32::from_le_bytes([d[6], d[7], d[8], d[9]]),
            uid: d[10..22].try_into().ok()?,
            version: d[22],
        })),
        b'L' if d.len() >= 4 && d.len() == 4 + d[3] as usize => {
            let l = Layout::from_bytes(&d[4..]);
            (l.id == d[2]).then_some(Msg::Layout(d[1], l))
        }
        _ => None,
    }
}

pub enum Cmd {
    Channel(u8),
    Interval(u16),
    Node { id: u8, uid: [u8; 12] },
    Info,
}

impl Cmd {
    pub fn encode(&self, node: u8) -> Vec<u8> {
        let (op, arg) = match self {
            Cmd::Channel(c) => (OP_CHANNEL, *c as u16),
            Cmd::Interval(s) => (OP_INTERVAL, *s),
            Cmd::Node { id, .. } => (OP_NODE, *id as u16),
            Cmd::Info => (OP_INFO, 0),
        };
        let mut v = vec![b'C', node, op, arg as u8, (arg >> 8) as u8];
        if let Cmd::Node { uid, .. } = self {
            v.extend_from_slice(&fnv1a(uid).to_le_bytes());
        }
        v
    }

    pub fn describe(&self) -> String {
        match self {
            Cmd::Channel(c) => format!("move to channel {c}"),
            Cmd::Interval(s) => format!("report every {s} s"),
            Cmd::Node { id, .. } => format!("become node {id}"),
            Cmd::Info => "send info + layout".into(),
        }
    }
}

/// JSON key and formatting of the quantities the bridge knows. Unknown ones are published
/// raw as "q<n>", so a station with a new sensor works before the bridge learns its name.
fn quantity(q: u8, v: i64) -> (String, String) {
    let (k, s) = match q {
        1 => ("temp", format!("{:.1}", v as f64 / 100.0)), // 0.01 C
        2 => ("hum", round_half_even(v as u64, 100).to_string()), // 0.01 %RH -> %
        3 => ("pres", round_half_even(v as u64 * 2, 100).to_string()), // 2 Pa -> hPa
        4 => ("lux", (if v & 0x8000 == 0 { v } else { (v & 0x7FFF) * 4 }).to_string()),
        5 => ("vdd", v.to_string()),                                  // mV
        6 => ("bat", round_half_even(v as u64, 10).to_string()),       // mV -> 10 mV (as bridge.py)
        7 => ("sol", round_half_even(v as u64, 10).to_string()),
        8 => ("awake", v.to_string()), // ms, the previous wake
        _ => return (format!("q{q}"), v.to_string()),
    };
    (k.into(), s)
}

impl Report {
    /// (key, formatted value or None) per field; None when the layout does not fit the report.
    pub fn values(&self, l: &Layout) -> Option<Vec<(String, Option<String>, Option<i64>)>> {
        if l.id != self.layout || l.value_len() != self.values.len() {
            return None;
        }
        let mut at = 0;
        let mut out = Vec::new();
        for f in &l.fields {
            let raw = f.read(&self.values[at..at + f.len()]);
            at += f.len();
            let key = quantity(f.quantity(), 0).0;
            out.push((key, raw.map(|v| quantity(f.quantity(), v).1), raw));
        }
        Some(out)
    }

    pub fn json(&self, l: &Layout, rx_unix: i64, local_stamp: &str) -> Option<String> {
        let mut s = format!(r#"{{"t":"{local_stamp}""#);
        for (k, v, _) in self.values(l)? {
            s += &format!(r#","{k}":{}"#, v.unwrap_or_else(|| "null".into()));
        }
        s += &format!(
            r#","runs":{},"time":{rx_unix},"wdt":{},"retx":{},"lost":{}}}"#,
            self.runs,
            (self.flags & F_WDT != 0) as u8,
            self.prev_retx,
            self.lost
        );
        Some(s)
    }

    pub fn describe(&self, name: &str, l: &Layout, interval: Option<u16>) -> String {
        let mut parts = Vec::new();
        let mut missing = Vec::new();
        for (k, _, raw) in self.values(l).unwrap_or_default() {
            match (k.as_str(), raw) {
                (k, None) => missing.push(k.to_string()),
                ("temp", Some(v)) => parts.push(format!("{:.2} C", v as f64 / 100.0)),
                ("hum", Some(v)) => parts.push(format!("{:.0} %", v as f64 / 100.0)),
                ("pres", Some(v)) => parts.push(format!("{:.1} hPa", v as f64 * 2.0 / 100.0)),
                ("lux", Some(v)) => parts.push(format!("{} lx", if v & 0x8000 == 0 { v } else { (v & 0x7FFF) * 4 })),
                ("vdd", Some(v)) => parts.push(format!("Vdd {v} mV")),
                ("bat", Some(v)) => parts.push(format!("bat {v} mV")),
                ("sol", Some(v)) => parts.push(format!("sol {v} mV")),
                ("awake", Some(_)) => {}
                (k, Some(v)) => parts.push(format!("{k} {v}")),
            }
        }
        let mut notes = Vec::new();
        for (bit, n) in [(F_COLD, "power-on/reset start"), (F_WDT, "WATCHDOG reset"), (F_USB, "USB terminal mode"),
                         (F_FALLBACK, "FELL BACK to its home channel")] {
            if self.flags & bit != 0 {
                notes.push(n.to_string());
            }
        }
        if !missing.is_empty() {
            notes.push(format!("no {}", missing.join("/")));
        }
        if self.lost > 0 {
            notes.push(format!("{}{} reports lost before", self.lost, if self.lost == 15 { "+" } else { "" }));
        }
        let awake = self
            .values(l)
            .and_then(|v| v.into_iter().find(|(k, _, _)| k == "awake").and_then(|x| x.2))
            .map(|a| format!(", previous wake {a} ms"))
            .unwrap_or_default();
        format!(
            "{name} #{}: {}, try {} (previous report: {} retransmits){awake}{}{}",
            self.runs,
            parts.join(", "),
            self.attempt,
            self.prev_retx,
            interval.map(|i| format!(", every {i} s")).unwrap_or_default(),
            if notes.is_empty() { String::new() } else { format!(" - {}", notes.join(", ")) }
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // the bme280 station's layout: temp i16, hum, pres, lux, vdd, bat, sol, awake (u16)
    const DESC: [u8; 8] = [0x81, 0x42, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48];

    fn report() -> Vec<u8> {
        let l = Layout::from_bytes(&DESC);
        let mut p = vec![b'R', 37, l.id, 0x34, 0x12, 0x00, F_COLD | 1 << 4, 2 << 4 | 3];
        for v in [2230u16, 10000, 45900, 0x8000 | 1000, 3289, 3894, 5125, 38] {
            p.extend_from_slice(&v.to_le_bytes());
        }
        p
    }

    #[test]
    fn report_fits_a_mesh_frame() {
        assert_eq!(report().len(), MAX_PAYLOAD);
    }

    #[test]
    fn report_json() {
        let l = Layout::from_bytes(&DESC);
        let Some(Msg::Report(r)) = parse(&report()) else { panic!() };
        assert_eq!((r.node, r.runs, r.attempt, r.prev_retx, r.lost), (37, 0x1234, 1, 2, 3));
        assert_eq!(
            r.json(&l, 1797537125, "2026-12-17 22:52:05").unwrap(),
            r#"{"t":"2026-12-17 22:52:05","temp":22.3,"hum":100,"pres":918,"lux":4000,"vdd":3289,"bat":389,"sol":512,"awake":38,"runs":4660,"time":1797537125,"wdt":0,"retx":2,"lost":3}"#
        );
        assert!(r.describe("bme280", &l, Some(60)).starts_with("bme280 #4660: 22.30 C, 100 %, 918.0 hPa, 4000 lx"));
    }

    #[test]
    fn missing_values_are_null_and_unknown_quantities_raw() {
        let l = Layout::from_bytes(&[0x81, 0x3F]); // temp i16, then quantity 63 (u8), unknown here
        let mut p = vec![b'R', 37, l.id, 1, 0, 0, 1 << 4, 0];
        p.extend_from_slice(&i16::MIN.to_le_bytes()); // temp missing
        p.push(9);
        let Some(Msg::Report(r)) = parse(&p) else { panic!() };
        let j = r.json(&l, 0, "x").unwrap();
        assert!(j.contains(r#""temp":null,"q63":9,"#), "{j}");
        let other = Layout::from_bytes(&DESC);
        assert!(r.json(&other, 0, "x").is_none(), "a report never decodes with another layout");
    }

    #[test]
    fn layout_and_info_parse() {
        let mut p = vec![b'L', 37, crc8(&DESC), DESC.len() as u8];
        p.extend_from_slice(&DESC);
        assert_eq!(parse(&p), Some(Msg::Layout(37, Layout::from_bytes(&DESC))));
        p[2] ^= 1;
        assert_eq!(parse(&p), None, "a layout with a wrong id is refused");

        let mut i = vec![b'I', 37, 82, 82, 60, 0, 1, 2, 3, 4];
        i.extend_from_slice(&[0xAB; 12]);
        i.push(3);
        let Some(Msg::Info(info)) = parse(&i) else { panic!() };
        assert_eq!((info.channel, info.home, info.interval, info.build, info.version), (82, 82, 60, 0x04030201, 3));
    }

    #[test]
    fn commands() {
        assert_eq!(Cmd::Channel(76).encode(37), vec![b'C', 37, OP_CHANNEL, 76, 0]);
        assert_eq!(Cmd::Interval(300).encode(9), vec![b'C', 9, OP_INTERVAL, 44, 1]);
        let n = Cmd::Node { id: 5, uid: [1; 12] }.encode(37);
        assert_eq!(n.len(), 9);
        assert_eq!(&n[5..], &fnv1a(&[1; 12]).to_le_bytes());
    }

    #[test]
    fn crc8_matches_the_station() {
        // CRC-8/SMBUS check value
        assert_eq!(crc8(b"123456789"), 0xF4);
    }
}
