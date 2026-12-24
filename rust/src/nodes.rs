//! What the bridge knows about the v3 stations, kept across restarts in <dir>/nodes.state:
//!
//!   channel 82                                  where the stations are (the bridge listens there)
//!   node 37 seen=1798000000 info=<hex> layout=<hex>
//!
//! info is the station's last 'I' payload, layout its descriptors (both as received).

use crate::proto::{self, Info, Layout, Msg};
use std::collections::BTreeMap;
use std::path::PathBuf;

#[derive(Clone, Debug, Default)]
pub struct Node {
    pub info: Option<Info>,
    pub layout: Option<Layout>,
    /// unix time of the last message
    pub seen: f64,
    pub last_runs: Option<u32>,
    /// layout id of the last report
    pub report_layout: Option<u8>,
    /// a second chip answers to this node id: the UID to move to a free id
    pub intruder: Option<[u8; 12]>,
}

impl Node {
    pub fn interval(&self) -> u16 {
        self.info.as_ref().map(|i| i.interval).unwrap_or(60)
    }
}

pub struct Nodes {
    pub map: BTreeMap<u8, Node>,
    pub channel: Option<u8>,
    path: PathBuf,
}

fn hex(d: &[u8]) -> String {
    d.iter().map(|b| format!("{b:02x}")).collect()
}

fn unhex(s: &str) -> Option<Vec<u8>> {
    if s.len() % 2 != 0 {
        return None;
    }
    (0..s.len()).step_by(2).map(|i| u8::from_str_radix(s.get(i..i + 2)?, 16).ok()).collect()
}

impl Nodes {
    pub fn load(path: PathBuf) -> Nodes {
        let mut n = Nodes { map: BTreeMap::new(), channel: None, path };
        let text = std::fs::read_to_string(&n.path).unwrap_or_default();
        n.parse(&text);
        n
    }

    fn parse(&mut self, text: &str) {
        for line in text.lines() {
            let mut w = line.split_whitespace();
            match w.next() {
                Some("channel") => self.channel = w.next().and_then(|c| c.parse().ok()).filter(|c| *c <= 83),
                Some("node") => {
                    let Some(id) = w.next().and_then(|i| i.parse::<u8>().ok()) else { continue };
                    let mut node = Node::default();
                    for kv in w {
                        let Some((k, v)) = kv.split_once('=') else { continue };
                        match k {
                            "seen" => node.seen = v.parse().unwrap_or(0.0),
                            "info" => {
                                if let Some(Msg::Info(i)) = unhex(v).and_then(|d| proto::parse(&d)) {
                                    node.info = Some(i);
                                }
                            }
                            "layout" => node.layout = unhex(v).map(|d| Layout::from_bytes(&d)),
                            _ => {}
                        }
                    }
                    self.map.insert(id, node);
                }
                _ => {}
            }
        }
    }

    pub fn render(&self) -> String {
        let mut s = String::new();
        if let Some(c) = self.channel {
            s += &format!("channel {c}\n");
        }
        for (id, n) in &self.map {
            s += &format!("node {id} seen={:.0}", n.seen);
            if let Some(i) = &n.info {
                s += &format!(" info={}", hex(&info_bytes(i)));
            }
            if let Some(l) = &n.layout {
                s += &format!(" layout={}", hex(&l.bytes()));
            }
            s += "\n";
        }
        s
    }

    pub fn save(&self) {
        let tmp = self.path.with_extension("tmp");
        if std::fs::write(&tmp, self.render()).and_then(|_| std::fs::rename(&tmp, &self.path)).is_err() {
            crate::sys::log(format!("warning: could not write {}", self.path.display()));
        }
    }

    pub fn free_id(&self, also_taken: &[u8]) -> Option<u8> {
        (1..=254).find(|i| !self.map.contains_key(i) && !also_taken.contains(i))
    }
}

pub fn info_bytes(i: &Info) -> Vec<u8> {
    let mut d = vec![b'I', i.node, i.channel, i.home];
    d.extend_from_slice(&i.interval.to_le_bytes());
    d.extend_from_slice(&i.build.to_le_bytes());
    d.extend_from_slice(&i.uid);
    d.push(i.version);
    d
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn state_round_trip() {
        let mut n = Nodes { map: BTreeMap::new(), channel: Some(82), path: PathBuf::new() };
        let info = Info { node: 37, channel: 82, home: 82, interval: 60, build: 1798122283, uid: [7; 12], version: 3 };
        n.map.insert(
            37,
            Node { info: Some(info.clone()), layout: Some(Layout::from_bytes(&[0x81, 0x42])), seen: 1798000000.0, ..Node::default() },
        );
        n.map.insert(5, Node { seen: 1.0, ..Node::default() });
        let text = n.render();
        let mut m = Nodes { map: BTreeMap::new(), channel: None, path: PathBuf::new() };
        m.parse(&text);
        assert_eq!(m.channel, Some(82));
        assert_eq!(m.map[&37].info, Some(info));
        assert_eq!(m.map[&37].layout, Some(Layout::from_bytes(&[0x81, 0x42])));
        assert!(m.map[&5].info.is_none());
        assert_eq!(m.render(), text);
        assert_eq!(m.free_id(&[1, 2]), Some(3));
    }
}
