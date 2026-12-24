//! nRF24L01(+) receiver driven straight from Linux: spidev for SPI, the GPIO character device
//! (uAPI v2) for CE and the IRQ line. No RF24 library, no root needed (groups spi + gpio).
//!
//! The registers are set up exactly as pyRF24 did for bridge.py/link.py, so the stations see
//! no difference: 5-byte addresses, CRC16, auto-ACK, dynamic payloads, ACK payloads enabled.

use crate::sys::ioctl;
use std::fs::{File, OpenOptions};
use std::io::{self, Read};
use std::os::fd::{AsRawFd, FromRawFd, OwnedFd};
use std::time::Duration;

// ---- spidev --------------------------------------------------------------------------------

const SPI_IOC_MESSAGE_1: u64 = 0x4020_6B00; // _IOW('k', 0, struct spi_ioc_transfer[1])
const SPI_IOC_WR_MODE: u64 = 0x4001_6B01;
const SPI_IOC_WR_BITS_PER_WORD: u64 = 0x4001_6B03;
const SPI_IOC_WR_MAX_SPEED_HZ: u64 = 0x4004_6B04;

#[repr(C)]
#[derive(Default)]
struct SpiIocTransfer {
    tx_buf: u64,
    rx_buf: u64,
    len: u32,
    speed_hz: u32,
    delay_usecs: u16,
    bits_per_word: u8,
    cs_change: u8,
    tx_nbits: u8,
    rx_nbits: u8,
    word_delay_usecs: u8,
    pad: u8,
}
const _: () = assert!(std::mem::size_of::<SpiIocTransfer>() == 32);

struct Spi {
    dev: File,
    speed: u32,
}

impl Spi {
    fn open(path: &str, speed: u32) -> io::Result<Spi> {
        let dev = OpenOptions::new().read(true).write(true).open(path)?;
        let (mut mode, mut bits, mut hz) = (0u8, 8u8, speed);
        unsafe {
            ioctl(&dev, SPI_IOC_WR_MODE, &mut mode)?;
            ioctl(&dev, SPI_IOC_WR_BITS_PER_WORD, &mut bits)?;
            ioctl(&dev, SPI_IOC_WR_MAX_SPEED_HZ, &mut hz)?;
        }
        Ok(Spi { dev, speed })
    }

    /// Full-duplex transfer in place (CSN low for the whole buffer).
    fn transfer(&self, buf: &mut [u8]) -> io::Result<()> {
        let mut t = SpiIocTransfer {
            tx_buf: buf.as_ptr() as u64,
            rx_buf: buf.as_mut_ptr() as u64,
            len: buf.len() as u32,
            speed_hz: self.speed,
            bits_per_word: 8,
            ..Default::default()
        };
        unsafe { ioctl(&self.dev, SPI_IOC_MESSAGE_1, &mut t) }.map(|_| ())
    }
}

// ---- GPIO character device, uAPI v2 --------------------------------------------------------

const GPIO_GET_CHIPINFO_IOCTL: u64 = 0x8044_B401;
const GPIO_V2_GET_LINE_IOCTL: u64 = 0xC250_B407;
const GPIO_V2_LINE_SET_VALUES_IOCTL: u64 = 0xC010_B40F;
const FLAG_INPUT: u64 = 1 << 2;
const FLAG_OUTPUT: u64 = 1 << 3;
const FLAG_EDGE_FALLING: u64 = 1 << 5;
const FLAG_BIAS_PULL_UP: u64 = 1 << 8;
const ATTR_OUTPUT_VALUES: u32 = 2;

#[repr(C)]
struct ChipInfo {
    name: [u8; 32],
    label: [u8; 32],
    lines: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct LineConfigAttribute {
    id: u32,
    padding: u32,
    value: u64,
    mask: u64,
}

#[repr(C)]
struct LineConfig {
    flags: u64,
    num_attrs: u32,
    padding: [u32; 5],
    attrs: [LineConfigAttribute; 10],
}

#[repr(C)]
struct LineRequest {
    offsets: [u32; 64],
    consumer: [u8; 32],
    config: LineConfig,
    num_lines: u32,
    event_buffer_size: u32,
    padding: [u32; 5],
    fd: i32,
}
const _: () = assert!(std::mem::size_of::<LineRequest>() == 592);

#[repr(C)]
struct LineValues {
    bits: u64,
    mask: u64,
}

/// The SoC's own GPIO controller (pinctrl-bcm2835 on a Pi 3, whatever its chip number).
fn soc_gpio_chip() -> io::Result<File> {
    for n in 0..16 {
        let Ok(chip) = File::open(format!("/dev/gpiochip{n}")) else { continue };
        let mut info: ChipInfo = unsafe { std::mem::zeroed() };
        if unsafe { ioctl(&chip, GPIO_GET_CHIPINFO_IOCTL, &mut info) }.is_ok() {
            let label = String::from_utf8_lossy(&info.label);
            if label.starts_with("pinctrl-bcm") || label.starts_with("pinctrl-rp1") {
                return Ok(chip);
            }
        }
    }
    Err(io::Error::new(io::ErrorKind::NotFound, "no SoC GPIO chip (pinctrl-bcm*) found"))
}

/// One requested GPIO line; released when dropped.
struct Line {
    fd: OwnedFd,
}

impl Line {
    fn request(chip: &File, offset: u32, flags: u64, initial: Option<bool>) -> io::Result<Line> {
        let mut req: LineRequest = unsafe { std::mem::zeroed() };
        req.offsets[0] = offset;
        req.num_lines = 1;
        let consumer = b"nrf24-bridge";
        req.consumer[..consumer.len()].copy_from_slice(consumer);
        req.config.flags = flags;
        if let Some(v) = initial {
            req.config.num_attrs = 1;
            req.config.attrs[0] = LineConfigAttribute { id: ATTR_OUTPUT_VALUES, padding: 0, value: v as u64, mask: 1 };
        }
        unsafe { ioctl(chip, GPIO_V2_GET_LINE_IOCTL, &mut req)? };
        Ok(Line { fd: unsafe { OwnedFd::from_raw_fd(req.fd) } })
    }

    fn set(&self, high: bool) -> io::Result<()> {
        let mut v = LineValues { bits: high as u64, mask: 1 };
        unsafe { ioctl(&self.fd, GPIO_V2_LINE_SET_VALUES_IOCTL, &mut v) }.map(|_| ())
    }

    /// Wait up to `timeout` for an edge event. Returns true if one (or more) arrived.
    fn wait_edge(&self, timeout: Duration) -> io::Result<bool> {
        let mut pfd = libc::pollfd { fd: self.fd.as_raw_fd(), events: libc::POLLIN, revents: 0 };
        let r = unsafe { libc::poll(&mut pfd, 1, timeout.as_millis() as i32) };
        if r < 0 {
            let e = io::Error::last_os_error();
            return if e.kind() == io::ErrorKind::Interrupted { Ok(false) } else { Err(e) };
        }
        if r == 0 {
            return Ok(false);
        }
        let mut events = [0u8; 48 * 16]; // struct gpio_v2_line_event is 48 bytes: drain them all
        let mut f = unsafe { File::from_raw_fd(self.fd.as_raw_fd()) };
        let res = f.read(&mut events);
        std::mem::forget(f); // the fd belongs to self.fd
        res.map(|_| true)
    }
}

// ---- nRF24L01 ------------------------------------------------------------------------------

const R_REGISTER: u8 = 0x00;
const W_REGISTER: u8 = 0x20;
const R_RX_PAYLOAD: u8 = 0x61;
const FLUSH_TX: u8 = 0xE1;
const W_ACK_PAYLOAD: u8 = 0xA8;
const FLUSH_RX: u8 = 0xE2;
const ACTIVATE: u8 = 0x50;
const R_RX_PL_WID: u8 = 0x60;
const NOP: u8 = 0xFF;

const CONFIG: u8 = 0x00;
const EN_AA: u8 = 0x01;
const EN_RXADDR: u8 = 0x02;
const SETUP_AW: u8 = 0x03;
const SETUP_RETR: u8 = 0x04;
const RF_CH: u8 = 0x05;
const RF_SETUP: u8 = 0x06;
const STATUS: u8 = 0x07;
const RX_ADDR_P1: u8 = 0x0B;
const RX_ADDR_P2: u8 = 0x0C;
const RX_PW_P1: u8 = 0x12;
const RX_PW_P2: u8 = 0x13;
const FIFO_STATUS: u8 = 0x17;
const DYNPD: u8 = 0x1C;
const FEATURE: u8 = 0x1D;

// CONFIG: IRQ only for received packets (TX_DS fires on ACK payloads, MAX_RT is TX-only),
// CRC on, 2-byte CRC, powered up, receiver.
const CONFIG_RX: u8 = 0x20 | 0x10 | 0x08 | 0x04 | 0x02 | 0x01;
const CONFIG_OFF: u8 = 0x20 | 0x10 | 0x08 | 0x04;
const RX_DR: u8 = 0x40;
const RX_EMPTY: u8 = 0x01;
const TX_EMPTY: u8 = 0x10;

/// What to listen on. Defaults are link.py's SAFE config.
#[derive(Clone, Debug)]
pub struct RadioConfig {
    pub spidev: String,
    pub spi_hz: u32,
    pub ce_gpio: u32,
    pub irq_gpio: Option<u32>,
    pub channel: u8,
    /// 0 = 250 kbps, 1 = 1 Mbps, 2 = 2 Mbps
    pub rate: u8,
    /// 0 = min .. 3 = max (the Pi's ACKs)
    pub pa: u8,
    pub lna: bool,
    /// Pipe 1 address; pipe 2 shares its upper 4 bytes and has its own first byte.
    pub pipe1: [u8; 5],
    pub pipe2_lsb: u8,
}

impl Default for RadioConfig {
    fn default() -> Self {
        RadioConfig {
            spidev: "/dev/spidev0.0".into(),
            spi_hz: 8_000_000,
            ce_gpio: 22,
            irq_gpio: Some(24),
            channel: 80,
            rate: 0,
            pa: 3,
            lna: true,
            pipe1: *b"1Node",
            pipe2_lsb: b'2',
        }
    }
}

impl RadioConfig {
    fn rf_setup(&self) -> u8 {
        let rate = match self.rate {
            0 => 0x20, // RF_DR_LOW
            1 => 0x00,
            _ => 0x08, // RF_DR_HIGH
        };
        rate | (self.pa.min(3) << 1) | self.lna as u8
    }
}

pub struct Packet {
    pub pipe: u8,
    pub data: Vec<u8>,
}

pub struct Radio {
    cfg: RadioConfig,
    spi: Spi,
    ce: Line,
    irq: Option<Line>,
    /// set once an IRQ edge has been seen together with a packet: then poll slowly
    irq_proven: bool,
}

impl Radio {
    pub fn open(cfg: &RadioConfig) -> io::Result<Radio> {
        let spi = Spi::open(&cfg.spidev, cfg.spi_hz)?;
        let chip = soc_gpio_chip()?;
        let ce = Line::request(&chip, cfg.ce_gpio, FLAG_OUTPUT, Some(false))
            .map_err(|e| io::Error::new(e.kind(), format!("GPIO{} (CE): {e}", cfg.ce_gpio)))?;
        let irq = cfg.irq_gpio.and_then(|g| {
            Line::request(&chip, g, FLAG_INPUT | FLAG_EDGE_FALLING | FLAG_BIAS_PULL_UP, None).ok()
        });
        let mut r = Radio { cfg: cfg.clone(), spi, ce, irq, irq_proven: false };
        r.init()?;
        Ok(r)
    }

    pub fn irq_requested(&self) -> bool {
        self.irq.is_some()
    }

    pub fn irq_proven(&self) -> bool {
        self.irq_proven
    }

    fn command(&self, cmd: u8, data: &[u8], out: &mut [u8]) -> io::Result<u8> {
        let mut buf = [0xFFu8; 33];
        let n = 1 + data.len().max(out.len());
        buf[0] = cmd;
        buf[1..1 + data.len()].copy_from_slice(data);
        self.spi.transfer(&mut buf[..n])?;
        out.copy_from_slice(&buf[1..1 + out.len()]);
        Ok(buf[0])
    }

    fn read_reg(&self, reg: u8) -> io::Result<u8> {
        let mut v = [0u8];
        self.command(R_REGISTER | reg, &[], &mut v)?;
        Ok(v[0])
    }

    fn write_reg(&self, reg: u8, data: &[u8]) -> io::Result<()> {
        self.command(W_REGISTER | reg, data, &mut []).map(|_| ())
    }

    /// Program every register; leaves the radio listening (CE high).
    pub fn init(&mut self) -> io::Result<()> {
        let c = &self.cfg;
        self.ce.set(false)?;
        std::thread::sleep(Duration::from_millis(5));
        self.write_reg(CONFIG, &[CONFIG_OFF])?;
        self.write_reg(SETUP_RETR, &[0x5F])?; // RF24 default (ACKs only here, never used)
        if self.read_reg(SETUP_RETR)? != 0x5F {
            return Err(io::Error::other("radio not answering on SPI (check wiring / power)"));
        }
        self.write_reg(SETUP_AW, &[0x03])?; // 5-byte addresses
        self.write_reg(RF_CH, &[c.channel])?;
        self.write_reg(RF_SETUP, &[c.rf_setup()])?;
        self.write_reg(FEATURE, &[0x06])?; // EN_DPL | EN_ACK_PAY
        if self.read_reg(FEATURE)? != 0x06 {
            // original nRF24L01 (non +): the feature registers have to be unlocked first
            self.command(ACTIVATE, &[0x73], &mut [])?;
            self.write_reg(FEATURE, &[0x06])?;
        }
        self.write_reg(DYNPD, &[0x3F])?;
        self.write_reg(EN_AA, &[0x3F])?;
        self.write_reg(RX_ADDR_P1, &c.pipe1)?;
        self.write_reg(RX_ADDR_P2, &[c.pipe2_lsb])?;
        self.write_reg(RX_PW_P1, &[32])?;
        self.write_reg(RX_PW_P2, &[32])?;
        self.write_reg(EN_RXADDR, &[0x06])?; // pipes 1 and 2; pipe 0 closed
        self.command(FLUSH_RX, &[], &mut [])?;
        self.command(FLUSH_TX, &[], &mut [])?;
        self.write_reg(STATUS, &[0x70])?;
        self.write_reg(CONFIG, &[CONFIG_RX])?;
        std::thread::sleep(Duration::from_millis(5)); // power-up + settle
        self.ce.set(true)?;
        if !self.healthy()? {
            return Err(io::Error::other("radio registers did not take (check wiring / power)"));
        }
        Ok(())
    }

    /// Read back the registers that matter. A module that browned out comes back powered
    /// down with defaults; this catches it so the caller can re-init.
    pub fn healthy(&self) -> io::Result<bool> {
        Ok(self.read_reg(CONFIG)? == CONFIG_RX
            && self.read_reg(RF_CH)? == self.cfg.channel
            && self.read_reg(RF_SETUP)? == self.cfg.rf_setup()
            && self.read_reg(EN_RXADDR)? == 0x06
            && self.read_reg(FEATURE)? == 0x06)
    }

    /// Block until a packet is likely waiting, at most `max`.
    /// With a working IRQ line this sleeps until the radio pulls it low; without one it polls.
    pub fn wait(&mut self, max: Duration) -> io::Result<bool> {
        match &self.irq {
            Some(irq) => {
                let t = if self.irq_proven { max } else { max.min(Duration::from_millis(50)) };
                irq.wait_edge(t)
            }
            None => {
                std::thread::sleep(max.min(Duration::from_millis(50)));
                Ok(false)
            }
        }
    }

    /// Drain the RX FIFO.
    pub fn receive(&mut self, after_edge: bool) -> io::Result<Vec<Packet>> {
        self.write_reg(STATUS, &[RX_DR])?; // clear first: a packet landing during the drain re-raises IRQ
        let mut out = Vec::new();
        while self.read_reg(FIFO_STATUS)? & RX_EMPTY == 0 {
            let mut w = [0u8];
            let status = self.command(R_RX_PL_WID, &[], &mut w)?;
            let (pipe, width) = ((status >> 1) & 7, w[0] as usize);
            if width == 0 || width > 32 || pipe > 5 {
                self.command(FLUSH_RX, &[], &mut [])?; // corrupt length: the datasheet says flush
                break;
            }
            let mut data = vec![0u8; width];
            self.command(R_RX_PAYLOAD, &[], &mut data)?;
            out.push(Packet { pipe, data });
        }
        if after_edge && !out.is_empty() {
            self.irq_proven = true;
        }
        Ok(out)
    }

    /// Queue a payload for the next ACK on `pipe` (commands to the stations). The chip keeps up
    /// to three; the bridge keeps at most one in it.
    pub fn load_ack(&self, pipe: u8, data: &[u8]) -> io::Result<()> {
        self.command(W_ACK_PAYLOAD | (pipe & 7), data, &mut []).map(|_| ())
    }

    /// No ACK payload waiting (the last one went out with an ACK, or none was loaded).
    pub fn tx_empty(&self) -> io::Result<bool> {
        Ok(self.read_reg(FIFO_STATUS)? & TX_EMPTY != 0)
    }

    pub fn flush_tx(&self) -> io::Result<()> {
        self.command(FLUSH_TX, &[], &mut []).map(|_| ())
    }

    /// Retune (0-83 only). The receiver goes to standby for the change.
    pub fn set_channel(&mut self, ch: u8) -> io::Result<()> {
        let ch = ch.min(83);
        self.ce.set(false)?;
        self.write_reg(RF_CH, &[ch])?;
        self.cfg.channel = ch;
        self.ce.set(true)?;
        std::thread::sleep(Duration::from_micros(200)); // PLL settles in 130 us
        Ok(())
    }

    pub fn status(&self) -> io::Result<u8> {
        self.command(NOP, &[], &mut [])
    }

    fn power_down(&mut self) {
        let _ = self.ce.set(false);
        let _ = self.write_reg(CONFIG, &[CONFIG_OFF]);
    }
}

impl Drop for Radio {
    fn drop(&mut self) {
        self.power_down(); // the GPIO lines and spidev are released right after
    }
}
