//! nrf24-bridge: nRF24L01 sensor stations -> MQTT, native replacement for the former Python bridge.py.
//!
//! Listens on SAFE (ch 80, 250 kbps) on pipe 1 "1Node" and pipe 2 "2Node". Every 'BM' (v1/v2) report of
//! the bme280 station (pipe 2) is ACKed by the radio and published retained, QoS 1, on
//! sensor/<bme280_node>/s in exactly bridge.py's format. A report that comes again because its
//! ACK was lost (same runs + build) is published once.
//!
//! The radio is shared with link.py: when link.py creates radio.request and wants radio.lock,
//! the bridge powers the radio down, releases SPI/GPIO and the lock, and takes them back when
//! link.py is done.

mod config;
mod mqtt;
mod nrf24;
mod station;
mod sys;

use config::Config;
use nrf24::Radio;
use station::Bme;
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
}

impl Bridge {
    fn on_packet(&mut self, p: nrf24::Packet, rx: f64) {
        if let Some(b) = Bme::parse(&p.data) {
            if self.last_bme == Some(b.key()) {
                // the station resent it because our ACK got lost: publish once, but say so
                log(format!("bme280 #{}: copy {} received again (the station missed our ACK)", b.runs, b.tries & 15));
                return;
            }
            self.last_bme = Some(b.key());
            let secs = rx as i64;
            self.out.publish(self.cfg.bme_topic(), b.json(secs, &sys::local_stamp(secs)));
            log(b.describe());
        } else {
            let magic: String = p.data.iter().take(2).map(|&c| if c.is_ascii_graphic() { c as char } else { '?' }).collect();
            log(format!("ignored a {}-byte '{magic}' packet on pipe {}", p.data.len(), p.pipe));
        }
    }

    /// Own the radio until link.py asks for it, we are stopped, or the radio fails.
    fn listen(&mut self, share: &Share) -> Result<(), String> {
        let mut radio = Radio::open(&self.cfg.radio).map_err(|e| format!("radio: {e}"))?;
        let r = &self.cfg.radio;
        log(format!(
            "radio: listening on ch {} {} (pipes \"{}\", \"{}{}\"), {}",
            r.channel,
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
            for p in packets {
                self.on_packet(p, rx);
            }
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
    let mut bridge = Bridge { cfg, out, last_bme: None };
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
    if let Out::Mqtt(c) = bridge.out {
        c.shutdown();
    }
}
