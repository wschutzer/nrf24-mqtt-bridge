//! nrf24-bridge: nRF24L01 sensor stations -> MQTT, native replacement for the former Python bridge.py.
//!
//! Listens at 250 kbps on pipe 1 "1Node" and pipe 2 "2Node". Reports are ACKed by the radio and
//! published retained, QoS 1:
//!   - v3 stations (proto.rs, docs/protocol.md): sensor/<name>/s, name from [nodes] in the config
//!     (sensor/node<id>/s until named). The bridge remembers each station's info and layout in
//!     <dir>/nodes.state and sends it commands on the ACK payloads: report its layout, move to
//!     the configured channel, report at the configured interval, take a free id if two chips
//!     collide. When [radio] channel changes, the bridge moves the stations first, then follows.
//!     Stations that went silent are looked for on the home channel every 30 min.
//!   - the old 'BM' v1/v2 report of the bme280 station: sensor/<bme280_node>/s in bridge.py's format.
//! A report that comes again because its ACK was lost is published once.
//!
//! The radio is shared with link.py: when link.py creates radio.request and wants radio.lock,
//! the bridge powers the radio down, releases SPI/GPIO and the lock, and takes them back when
//! link.py is done.

mod config;
mod mqtt;
mod nodes;
mod nrf24;
mod proto;
mod station;
mod sys;

use config::Config;
use nrf24::Radio;
use nodes::Nodes;
use proto::{Cmd, Msg};
use station::Bme;
use std::collections::HashMap;
use std::fs::{File, OpenOptions};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};
use sys::{log, nap, sd_notify, stopping};

const USAGE: &str = "\
usage: nrf24-bridge [--dry-run] [--config FILE] [--dir DIR] [--take]

  --dry-run      print the MQTT messages instead of publishing them
  --config FILE  default ~/.config/nrf24-bridge/mqtt.ini (keep it chmod 600)
  --dir DIR      where radio.lock / radio.request live (shared with link.py); default: cwd
  --take         take the radio from a running bridge (like link.py does) - for testing
";

struct Args {
    dry_run: bool,
    config: PathBuf,
    dir: PathBuf,
    take: bool,
}

fn args() -> Args {
    let home = std::env::var_os("HOME").map(PathBuf::from).unwrap_or_default();
    let mut a = Args {
        dry_run: false,
        config: home.join(".config/nrf24-bridge/mqtt.ini"),
        dir: std::env::current_dir().unwrap_or_default(),
        take: false,
    };
    let mut it = std::env::args().skip(1);
    while let Some(arg) = it.next() {
        match arg.as_str() {
            "--dry-run" => a.dry_run = true,
            "--take" => a.take = true,
            "--config" => a.config = it.next().map(PathBuf::from).unwrap_or_else(|| usage_exit()),
            "--dir" => a.dir = it.next().map(PathBuf::from).unwrap_or_else(|| usage_exit()),
            "--version" | "-V" => {
                println!("nrf24-bridge {}", env!("CARGO_PKG_VERSION"));
                std::process::exit(0);
            }
            "-h" | "--help" => {
                print!("{USAGE}");
                std::process::exit(0);
            }
            _ => usage_exit(),
        }
    }
    a
}

fn usage_exit() -> ! {
    eprint!("{USAGE}");
    std::process::exit(2);
}

enum Out {
    Dry,
    Mqtt(mqtt::Client),
}

impl Out {
    fn publish(&self, topic: String, payload: String) {
        match self {
            Out::Dry => log(format!("{topic} {payload}")),
            Out::Mqtt(c) => c.publish(mqtt::Message { topic, payload, retain: true }),
        }
    }
}

/// The radio.lock / radio.request handshake with link.py.
struct Share {
    lock: File,
    request: PathBuf,
}

impl Share {
    fn new(dir: &Path) -> std::io::Result<Share> {
        let lock = OpenOptions::new().create(true).truncate(false).write(true).open(dir.join("radio.lock"))?;
        Ok(Share { lock, request: dir.join("radio.request") })
    }

    fn requested(&self) -> bool {
        self.request.exists()
    }

    /// Wait until nobody asks for the radio and the lock is ours. False when stopping.
    fn acquire(&self) -> bool {
        let mut waiting = false;
        while !stopping() {
            if !self.requested() && sys::try_lock(&self.lock).unwrap_or(false) {
                if waiting {
                    log("radio: link.py is done");
                }
                return true;
            }
            waiting = true;
            sd_notify("WATCHDOG=1");
            nap(Duration::from_secs(1));
        }
        false
    }

    /// link.py's take_radio(): ask the holder to step aside, then take the lock.
    fn take(&self) -> bool {
        if File::create(&self.request).is_err() {
            return false;
        }
        let t0 = Instant::now();
        let got = loop {
            if sys::try_lock(&self.lock).unwrap_or(false) {
                break true;
            }
            if t0.elapsed() > Duration::from_secs(10) || stopping() {
                break false;
            }
            std::thread::sleep(Duration::from_millis(100));
        };
        let _ = std::fs::remove_file(&self.request);
        got
    }

    fn release(&self) {
        sys::unlock(&self.lock);
    }
}

struct Bridge {
    cfg: Config,
    out: Out,
    last_bme: Option<(u32, u32)>,
    nodes: Nodes,
    /// where the stations are; the bridge's channel except while it visits the home channel
    listen_ch: u8,
    /// the command waiting in the radio's ACK payload: (node, bytes, description)
    loaded: Option<(u8, Vec<u8>, String)>,
    /// nodes that just got a command: give them a moment to answer before the next one
    cooldown: HashMap<u8, Instant>,
    /// listening on the home channel for stray stations until then
    visit: Option<Instant>,
    next_visit: Instant,
    last_save: Instant,
}

const STRAY_CHECK: Duration = Duration::from_secs(30 * 60);

/// How often to look for strays; NRF24_STRAY_CHECK_S shortens it for bench tests.
fn stray_check() -> Duration {
    std::env::var("NRF24_STRAY_CHECK_S").ok().and_then(|v| v.parse().ok()).map(Duration::from_secs).unwrap_or(STRAY_CHECK)
}
const GONE_S: f64 = 86400.0; // silent this long: no more commands, no more searching

impl Bridge {
    /// Returns the v3 node id of the message, if it was one.
    fn on_packet(&mut self, p: nrf24::Packet, rx: f64) -> Option<u8> {
        if let Some(b) = Bme::parse(&p.data) {
            if self.last_bme == Some(b.key()) {
                // the station resent it because our ACK got lost: publish once, but say so
                log(format!("bme280 #{}: copy {} received again (the station missed our ACK)", b.runs, b.tries & 15));
                return None;
            }
            self.last_bme = Some(b.key());
            let secs = rx as i64;
            self.out.publish(self.cfg.bme_topic(), b.json(secs, &sys::local_stamp(secs)));
            log(b.describe());
            return None;
        }
        if p.pipe == 2 {
            if let Some(m) = proto::parse(&p.data) {
                return Some(self.on_v3(m, rx));
            }
        }
        let magic: String = p.data.iter().take(2).map(|&c| if c.is_ascii_graphic() { c as char } else { '?' }).collect();
        log(format!("ignored a {}-byte '{magic}' packet on pipe {}", p.data.len(), p.pipe));
        None
    }

    fn on_v3(&mut self, m: Msg, rx: f64) -> u8 {
        let id = match &m {
            Msg::Report(r) => r.node,
            Msg::Info(i) => i.node,
            Msg::Layout(n, _) => *n,
        };
        let name = self.cfg.node_name(id);
        let new = !self.nodes.map.contains_key(&id);
        if new {
            log(format!("node {id}: new station, published as sensor/{name}/s (name it with `{id} = <name>` under [nodes])"));
        }
        let node = self.nodes.map.entry(id).or_default();
        node.seen = rx;
        let mut changed = new;
        match m {
            Msg::Report(r) => {
                if node.last_runs == Some(r.runs) {
                    log(format!("{name} #{}: copy {} received again (the station missed our ACK)", r.runs, r.attempt));
                    return id;
                }
                node.last_runs = Some(r.runs);
                node.report_layout = Some(r.layout);
                match node.layout.as_ref().filter(|l| l.id == r.layout) {
                    Some(l) => match r.json(l, rx as i64, &sys::local_stamp(rx as i64)) {
                        Some(j) => {
                            self.out.publish(format!("sensor/{name}/s"), j);
                            log(r.describe(&name, l, node.info.as_ref().map(|i| i.interval)));
                        }
                        None => {
                            log(format!("{name} #{}: the report does not fit its layout - asking for the layout again", r.runs));
                            node.layout = None;
                        }
                    },
                    None => log(format!("{name} #{}: layout {:02x} not known yet - asking the station for it", r.runs, r.layout)),
                }
            }
            Msg::Info(i) => {
                if let Some(old) = node.info.as_ref().filter(|o| o.uid != i.uid) {
                    if node.intruder != Some(i.uid) {
                        log(format!(
                            "node {id}: TWO stations use this id (UID {} and {}) - giving the second one a free id",
                            old.uid_hex(),
                            i.uid_hex()
                        ));
                        node.intruder = Some(i.uid);
                    }
                    return id;
                }
                if node.info.as_ref() != Some(&i) {
                    log(format!(
                        "{name}: channel {} (home {}), every {} s, build {}, UID {}, protocol v{}",
                        i.channel,
                        i.home,
                        i.interval,
                        i.build,
                        i.uid_hex(),
                        i.version
                    ));
                    changed = true;
                }
                for n in self.nodes.map.values_mut() {
                    if n.intruder == Some(i.uid) && n.info.as_ref().is_some_and(|o| o.node != i.node) {
                        n.intruder = None; // it took its new id
                    }
                }
                self.nodes.map.get_mut(&id).unwrap().info = Some(i);
            }
            Msg::Layout(_, l) => {
                if node.layout.as_ref() != Some(&l) {
                    log(format!("{name}: layout {:02x}: {}", l.id, l.fields.iter().map(|f| format!("q{}/{}B", f.quantity(), f.len())).collect::<Vec<_>>().join(" ")));
                    changed = true;
                }
                node.layout = Some(l);
            }
        }
        if changed {
            self.nodes.save();
            self.last_save = Instant::now();
        }
        id
    }

    /// The next command a node needs, if any.
    fn wanted(&self, id: u8, n: &nodes::Node) -> Option<Cmd> {
        if let Some(uid) = n.intruder {
            let named: Vec<u8> = self.cfg.nodes.keys().copied().collect();
            return self.nodes.free_id(&named).map(|nid| Cmd::Node { id: nid, uid });
        }
        let Some(info) = &n.info else { return Some(Cmd::Info) };
        let layout = n.layout.as_ref().map(|l| l.id);
        if layout.is_none() || n.report_layout.is_some_and(|r| Some(r) != layout) {
            return Some(Cmd::Info);
        }
        if info.channel != self.cfg.radio.channel {
            return Some(Cmd::Channel(self.cfg.radio.channel));
        }
        match self.cfg.nodes.get(&id).and_then(|c| c.interval) {
            Some(iv) if iv != info.interval => Some(Cmd::Interval(iv)),
            _ => None,
        }
    }

    /// Keep the right command in the ACK payload: the one for the node expected to report next.
    fn manage_ack(&mut self, radio: &Radio, heard: Option<u8>) -> std::io::Result<()> {
        if let Some((n, _, desc)) = &self.loaded {
            if radio.tx_empty()? {
                if heard == Some(*n) {
                    log(format!("{}: sent command: {desc}", self.cfg.node_name(*n)));
                    self.cooldown.insert(*n, Instant::now());
                }
                self.loaded = None; // delivered, or taken by another station (it ignores it)
            }
        }
        let now = sys::unix_now();
        let mut best: Option<(f64, u8, Cmd)> = None;
        for (&id, n) in &self.nodes.map {
            if now - n.seen > GONE_S || self.cooldown.get(&id).is_some_and(|t| t.elapsed() < Duration::from_secs(3)) {
                continue;
            }
            if let Some(c) = self.wanted(id, n) {
                let due = n.seen + n.interval() as f64;
                if best.as_ref().is_none_or(|b| due < b.0) {
                    best = Some((due, id, c));
                }
            }
        }
        let want = best.map(|(_, id, c)| (id, c.encode(id), c.describe()));
        if self.loaded.as_ref().map(|l| &l.1) == want.as_ref().map(|w| &w.1) {
            return Ok(());
        }
        if self.loaded.take().is_some() {
            radio.flush_tx()?;
        }
        if let Some((id, bytes, desc)) = want {
            radio.load_ack(2, &bytes)?;
            self.loaded = Some((id, bytes, desc));
        }
        Ok(())
    }

    /// Follow the stations to the configured channel, and look for strays on the home channel.
    fn steer(&mut self, radio: &mut Radio) -> std::io::Result<()> {
        if let Some(until) = self.visit {
            if Instant::now() < until {
                return Ok(());
            }
            self.visit = None;
            radio.set_channel(self.listen_ch)?;
            log(format!("radio: back on ch {}", self.listen_ch));
        }
        let now = sys::unix_now();
        let target = self.cfg.radio.channel;
        if self.listen_ch != target {
            let active = self.nodes.map.values().filter(|n| now - n.seen < (3.0 * n.interval() as f64).max(300.0));
            let mut moved = true;
            for n in active {
                moved &= n.info.as_ref().is_some_and(|i| i.channel == target);
            }
            if moved {
                log(format!("radio: every active station is set to ch {target} - moving there from ch {}", self.listen_ch));
                self.listen_ch = target;
                radio.set_channel(target)?;
                self.nodes.channel = Some(target);
                self.nodes.save();
            }
        }
        let home = self.cfg.home_channel;
        if self.listen_ch != home && Instant::now() >= self.next_visit {
            self.next_visit = Instant::now() + stray_check();
            let strays: Vec<u16> = self
                .nodes
                .map
                .values()
                .filter(|n| {
                    let quiet = now - n.seen;
                    quiet > 3.0 * n.interval() as f64 && quiet < GONE_S
                })
                .map(|n| n.interval())
                .collect();
            if let Some(&longest) = strays.iter().max() {
                let secs = longest as u64 + 10;
                log(format!("radio: {} silent station(s) - listening on home ch {home} for {secs} s", strays.len()));
                self.visit = Some(Instant::now() + Duration::from_secs(secs));
                radio.set_channel(home)?;
            }
        }
        if self.last_save.elapsed() > Duration::from_secs(600) {
            self.nodes.save();
            self.last_save = Instant::now();
        }
        Ok(())
    }

    /// Own the radio until link.py asks for it, we are stopped, or the radio fails.
    fn listen(&mut self, share: &Share) -> Result<(), String> {
        let mut radio = Radio::open(&self.cfg.radio).map_err(|e| format!("radio: {e}"))?;
        radio.set_channel(self.listen_ch).map_err(|e| format!("radio: {e}"))?;
        self.loaded = None; // init flushed the ACK payloads
        self.visit = None;
        let r = &self.cfg.radio;
        log(format!(
            "radio: listening on ch {}{} {} (pipes \"{}\", \"{}{}\"), {}",
            self.listen_ch,
            if self.listen_ch != r.channel { format!(" (moving the stations to ch {})", r.channel) } else { String::new() },
            ["250k", "1M", "2M"][r.rate as usize],
            String::from_utf8_lossy(&r.pipe1),
            r.pipe2_lsb as char,
            String::from_utf8_lossy(&r.pipe1[1..]),
            if radio.irq_requested() { "waiting on the IRQ line" } else { "polling" }
        ));
        sd_notify("READY=1\nSTATUS=listening");
        let mut irq_logged = false;
        let mut last_check = Instant::now();
        loop {
            if stopping() {
                return Ok(());
            }
            if share.requested() {
                log("radio: handed to link.py");
                return Ok(());
            }
            let edge = radio.wait(Duration::from_secs(1)).map_err(|e| format!("radio IRQ: {e}"))?;
            let packets = radio.receive(edge).map_err(|e| format!("radio SPI: {e}"))?;
            let rx = sys::unix_now();
            let mut heard = None;
            for p in packets {
                if let Some(id) = self.on_packet(p, rx) {
                    heard = Some(id);
                }
            }
            self.manage_ack(&radio, heard).map_err(|e| format!("radio SPI: {e}"))?;
            self.steer(&mut radio).map_err(|e| format!("radio SPI: {e}"))?;
            if radio.irq_proven() && !irq_logged {
                irq_logged = true;
                log("radio: IRQ line works - sleeping until packets arrive");
            }
            if last_check.elapsed() >= Duration::from_secs(10) {
                last_check = Instant::now();
                sd_notify("WATCHDOG=1");
                if !radio.healthy().map_err(|e| format!("radio SPI: {e}"))? {
                    let status = radio.status().unwrap_or(0xFF);
                    log(format!("radio: registers lost (STATUS {status:#04x}, brown-out?) - reprogramming"));
                    radio.init().map_err(|e| format!("radio re-init: {e}"))?;
                }
            }
        }
    }
}

fn main() {
    let a = args();
    sys::install_signal_handlers();

    let cfg = if a.dry_run && !a.config.exists() {
        Config::default()
    } else {
        if let Ok(md) = std::fs::metadata(&a.config) {
            use std::os::unix::fs::PermissionsExt;
            if md.permissions().mode() & 0o077 != 0 {
                log(format!("warning: {} is readable by others - chmod 600 it", a.config.display()));
            }
        }
        Config::load(&a.config).unwrap_or_else(|e| {
            eprintln!("config: {e} (or use --dry-run)");
            std::process::exit(1);
        })
    };

    let out = if a.dry_run {
        Out::Dry
    } else {
        Out::Mqtt(mqtt::Client::start(mqtt::Settings {
            host: cfg.host.clone(),
            port: cfg.port,
            user: cfg.user.clone(),
            password: cfg.password.clone(),
            client_id: format!("nrf24-bridge-{}", cfg.node),
            keepalive: 60,
            status_topic: cfg.status_topic(),
            online: r#"{"state":"online"}"#.into(),
            offline: r#"{"state":"offline"}"#.into(),
        }))
    };

    let share = Share::new(&a.dir).unwrap_or_else(|e| {
        eprintln!("{}: {e}", a.dir.join("radio.lock").display());
        std::process::exit(1);
    });
    let nodes = Nodes::load(a.dir.join("nodes.state"));
    let listen_ch = nodes.channel.unwrap_or(cfg.radio.channel);
    let mut bridge = Bridge {
        cfg,
        out,
        last_bme: None,
        nodes,
        listen_ch,
        loaded: None,
        cooldown: HashMap::new(),
        visit: None,
        next_visit: Instant::now() + stray_check(),
        last_save: Instant::now(),
    };
    bridge.nodes.channel = Some(listen_ch);
    log(format!("nrf24-bridge {} started{}", env!("CARGO_PKG_VERSION"), if a.dry_run { " (dry run)" } else { "" }));

    let mut first = true;
    while !stopping() {
        let got = if first && a.take { share.take() } else { share.acquire() };
        first = false;
        if !got {
            if !stopping() {
                log("radio: could not take it from the other bridge");
            }
            break;
        }
        let result = bridge.listen(&share);
        share.release();
        if let Err(e) = result {
            log(format!("{e} - retrying in 5 s"));
            sd_notify(&format!("STATUS={e}"));
            nap(Duration::from_secs(5));
        } else if !stopping() {
            nap(Duration::from_secs(1)); // let link.py grab the lock
        }
    }

    sd_notify("STOPPING=1");
    log("stopping");
    bridge.nodes.save();
    if let Out::Mqtt(c) = bridge.out {
        c.shutdown();
    }
}
