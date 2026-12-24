//! ~/.config/nrf24-bridge/mqtt.ini, the same file the former Python bridge (bridge.py) read:
//!
//!   [mqtt]
//!   host = 192.168.0.1
//!   port = 1883
//!   user = master
//!   password = ...
//!   node = station1          ; status goes to sensor/<node>-bridge/s
//!   bme280_node = bme280     ; reports go to sensor/<bme280_node>/s
//!
//!   [radio]                  ; optional, defaults = link.py's SAFE config
//!   channel = 80
//!   rate = 250k              ; 250k | 1M | 2M
//!   pa = max                 ; min | low | high | max   (the Pi's ACKs)
//!   lna = yes
//!   ce_gpio = 22
//!   irq_gpio = 24            ; "none" to poll instead
//!   spidev = /dev/spidev0.0
//!   home_channel = 82        ; where v3 stations go when they lose the bridge (their firmware's HOME_CHANNEL)
//!
//!   [nodes]                  ; optional: v3 stations by node id (the bridge logs new ones)
//!   37 = bme280              ; -> sensor/bme280/s; unnamed nodes go to sensor/node<id>/s
//!   12 = garden interval=300 ; the bridge sets the station's report interval (10-3600 s)
//!
//! Changing [radio] channel moves every v3 station by radio: the bridge stays where they are,
//! tells each one, and follows when all of them have confirmed.
//!
//! Parsed like Python's configparser: `key = value` or `key: value`, keys case-insensitive,
//! whole-line comments only (a '#' inside a password stays part of it).

use crate::nrf24::RadioConfig;
use std::collections::{BTreeMap, HashMap};
use std::path::Path;

pub type Ini = HashMap<String, HashMap<String, String>>;

pub fn parse_ini(text: &str) -> Ini {
    let mut ini = Ini::new();
    let mut section = String::new();
    for raw in text.lines() {
        let line = raw.trim();
        if line.is_empty() || line.starts_with('#') || line.starts_with(';') {
            continue;
        }
        if line.starts_with('[') && line.ends_with(']') {
            section = line[1..line.len() - 1].trim().to_string();
            ini.entry(section.clone()).or_default();
            continue;
        }
        let split = match (line.find('='), line.find(':')) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        };
        if let Some(i) = split {
            ini.entry(section.clone())
                .or_default()
                .insert(line[..i].trim().to_lowercase(), line[i + 1..].trim().to_string());
        }
    }
    ini
}

#[derive(Clone, Debug)]
pub struct Config {
    pub host: String,
    pub port: u16,
    pub user: Option<String>,
    pub password: Option<String>,
    pub node: String,
    pub bme_node: String,
    pub radio: RadioConfig,
    pub home_channel: u8,
    pub nodes: BTreeMap<u8, NodeCfg>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct NodeCfg {
    pub name: String,
    pub interval: Option<u16>,
}

/// The v3 stations' built-in channel (HOME_CHANNEL in station/f1/bme280/bme280.ino).
pub const HOME_CHANNEL: u8 = 82;

impl Default for Config {
    fn default() -> Self {
        Config {
            host: "192.168.0.1".into(),
            port: 1883,
            user: None,
            password: None,
            node: "station1".into(),
            bme_node: "bme280".into(),
            radio: RadioConfig { channel: HOME_CHANNEL, ..RadioConfig::default() },
            home_channel: HOME_CHANNEL,
            nodes: BTreeMap::new(),
        }
    }
}

impl Config {
    pub fn status_topic(&self) -> String {
        format!("sensor/{}-bridge/s", self.node)
    }

    pub fn bme_topic(&self) -> String {
        format!("sensor/{}/s", self.bme_node)
    }

    pub fn node_name(&self, id: u8) -> String {
        self.nodes.get(&id).map(|n| n.name.clone()).unwrap_or_else(|| format!("node{id}"))
    }

    pub fn load(path: &Path) -> Result<Config, String> {
        let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
        Config::from_ini(&parse_ini(&text))
    }

    pub fn from_ini(ini: &Ini) -> Result<Config, String> {
        let mut c = Config::default();
        let empty = HashMap::new();
        let m = ini.get("mqtt").ok_or("no [mqtt] section")?;
        let get = |s: &HashMap<String, String>, k: &str| s.get(k).filter(|v| !v.is_empty()).cloned();
        if let Some(v) = get(m, "host") {
            c.host = v;
        }
        if let Some(v) = get(m, "port") {
            c.port = v.parse().map_err(|_| format!("[mqtt] port: bad number {v:?}"))?;
        }
        c.user = get(m, "user");
        c.password = get(m, "password");
        if let Some(v) = get(m, "node") {
            c.node = v;
        }
        if let Some(v) = get(m, "bme280_node") {
            c.bme_node = v;
        }

        let r = ini.get("radio").unwrap_or(&empty);
        let num = |k: &str, max: u32| -> Result<Option<u32>, String> {
            match get(r, k) {
                None => Ok(None),
                Some(v) => match v.parse::<u32>() {
                    Ok(n) if n <= max => Ok(Some(n)),
                    _ => Err(format!("[radio] {k}: expected 0..{max}, got {v:?}")),
                },
            }
        };
        if let Some(ch) = num("channel", 83)? {
            c.radio.channel = ch as u8; // 0-83 only: inside the 2.4 GHz ISM band
        }
        if let Some(v) = get(r, "rate") {
            c.radio.rate = match v.to_lowercase().as_str() {
                "250k" => 0,
                "1m" => 1,
                "2m" => 2,
                _ => return Err(format!("[radio] rate: 250k, 1M or 2M, got {v:?}")),
            };
        }
        if let Some(v) = get(r, "pa") {
            c.radio.pa = ["min", "low", "high", "max"]
                .iter()
                .position(|p| *p == v.to_lowercase())
                .ok_or(format!("[radio] pa: min, low, high or max, got {v:?}"))? as u8;
        }
        if let Some(v) = get(r, "lna") {
            c.radio.lna = matches!(v.to_lowercase().as_str(), "1" | "yes" | "true" | "on");
        }
        if let Some(g) = num("ce_gpio", 53)? {
            c.radio.ce_gpio = g;
        }
        if let Some(v) = get(r, "irq_gpio") {
            c.radio.irq_gpio = if v.eq_ignore_ascii_case("none") { None } else { num("irq_gpio", 53)? };
        }
        if let Some(v) = get(r, "spidev") {
            c.radio.spidev = v;
        }
        if let Some(ch) = num("home_channel", 83)? {
            c.home_channel = ch as u8;
        }

        for (k, v) in ini.get("nodes").unwrap_or(&empty) {
            let id = k.parse::<u8>().ok().filter(|i| (1..=254).contains(i)).ok_or(format!("[nodes] {k}: node ids are 1-254"))?;
            let mut words = v.split_whitespace();
            let name = words.next().ok_or(format!("[nodes] {k}: no name"))?.to_string();
            if !name.chars().all(|ch| ch.is_ascii_alphanumeric() || ch == '-' || ch == '_') {
                return Err(format!("[nodes] {k}: name {name:?}: letters, digits, - and _ only"));
            }
            let mut interval = None;
            for w in words {
                match w.strip_prefix("interval=").map(|n| n.parse::<u16>()) {
                    Some(Ok(n)) if (10..=3600).contains(&n) => interval = Some(n),
                    _ => return Err(format!("[nodes] {k}: expected interval=10..3600, got {w:?}")),
                }
            }
            c.nodes.insert(id, NodeCfg { name, interval });
        }
        Ok(c)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_bridge_py_config() {
        let ini = parse_ini(
            "[mqtt]\nhost = 10.0.0.2\nport=1884\nUser = master\npassword = a#b=c:d\nnode = station1\n\n# c\n",
        );
        let c = Config::from_ini(&ini).unwrap();
        assert_eq!((c.host.as_str(), c.port), ("10.0.0.2", 1884));
        assert_eq!(c.user.as_deref(), Some("master"));
        assert_eq!(c.password.as_deref(), Some("a#b=c:d"));
        assert_eq!(c.status_topic(), "sensor/station1-bridge/s");
        assert_eq!(c.bme_topic(), "sensor/bme280/s");
        assert_eq!(c.radio.channel, HOME_CHANNEL);
        assert_eq!(c.node_name(37), "node37");
    }

    #[test]
    fn nodes_section() {
        let c = Config::from_ini(&parse_ini("[mqtt]\n[nodes]\n37 = bme280\n12 = garden interval=300\n")).unwrap();
        assert_eq!(c.node_name(37), "bme280");
        assert_eq!(c.nodes[&12], NodeCfg { name: "garden".into(), interval: Some(300) });
        for bad in ["0 = x", "300 = x", "5 = a/b", "5 = x interval=5", "5 = x every=60"] {
            assert!(Config::from_ini(&parse_ini(&format!("[mqtt]\n[nodes]\n{bad}\n"))).is_err(), "{bad}");
        }
    }

    #[test]
    fn radio_section() {
        let ini = parse_ini("[mqtt]\n[radio]\nchannel=76\nrate=1M\npa=low\nlna=no\nirq_gpio=none\n");
        let c = Config::from_ini(&ini).unwrap();
        assert_eq!((c.radio.channel, c.radio.rate, c.radio.pa, c.radio.lna), (76, 1, 1, false));
        assert_eq!(c.radio.irq_gpio, None);
        assert!(Config::from_ini(&parse_ini("[mqtt]\n[radio]\nchannel=100\n")).is_err());
    }
}
