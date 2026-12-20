//! Minimal MQTT 3.1.1 publisher on its own thread: CONNECT with a last will, QoS 1 PUBLISH,
//! keepalive pings, automatic reconnect with back-off. Messages published while the broker is
//! away are queued and delivered after reconnecting (like paho's loop_start did).

use crate::sys::log;
use std::collections::VecDeque;
use std::io::{self, Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender, TryRecvError};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

#[derive(Clone, Debug)]
pub struct Settings {
    pub host: String,
    pub port: u16,
    pub user: Option<String>,
    pub password: Option<String>,
    pub client_id: String,
    pub keepalive: u16,
    /// retained status topic: `online` after every connect, `offline` as will and on shutdown
    pub status_topic: String,
    pub online: String,
    pub offline: String,
}

#[derive(Clone, Debug)]
pub struct Message {
    pub topic: String,
    pub payload: String,
    pub retain: bool,
}

enum Cmd {
    Publish(Message),
    Shutdown,
}

pub struct Client {
    tx: Sender<Cmd>,
    thread: Option<JoinHandle<()>>,
}

impl Client {
    pub fn start(s: Settings) -> Client {
        let (tx, rx) = mpsc::channel();
        let thread = std::thread::Builder::new()
            .name("mqtt".into())
            .spawn(move || Session::new(s, rx).run())
            .expect("spawn mqtt thread");
        Client { tx, thread: Some(thread) }
    }

    pub fn publish(&self, m: Message) {
        let _ = self.tx.send(Cmd::Publish(m));
    }

    /// Publish "offline", flush what is queued (a few seconds at most) and disconnect.
    pub fn shutdown(mut self) {
        let _ = self.tx.send(Cmd::Shutdown);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

// ---- wire format ---------------------------------------------------------------------------

fn put_str(b: &mut Vec<u8>, s: &[u8]) {
    b.extend_from_slice(&(s.len() as u16).to_be_bytes());
    b.extend_from_slice(s);
}

fn packet(header: u8, body: &[u8]) -> Vec<u8> {
    let mut out = vec![header];
    let mut n = body.len();
    loop {
        let mut byte = (n % 128) as u8;
        n /= 128;
        if n > 0 {
            byte |= 0x80;
        }
        out.push(byte);
        if n == 0 {
            break;
        }
    }
    out.extend_from_slice(body);
    out
}

fn connect_packet(s: &Settings) -> Vec<u8> {
    let mut flags = 0x02 | 0x04 | 0x08 | 0x20; // clean session, will, will QoS 1, will retain
    if s.user.is_some() {
        flags |= 0x80;
    }
    if s.password.is_some() {
        flags |= 0x40;
    }
    let mut b = Vec::new();
    put_str(&mut b, b"MQTT");
    b.push(4); // protocol level 3.1.1
    b.push(flags);
    b.extend_from_slice(&s.keepalive.to_be_bytes());
    put_str(&mut b, s.client_id.as_bytes());
    put_str(&mut b, s.status_topic.as_bytes());
    put_str(&mut b, s.offline.as_bytes());
    if let Some(u) = &s.user {
        put_str(&mut b, u.as_bytes());
    }
    if let Some(p) = &s.password {
        put_str(&mut b, p.as_bytes());
    }
    packet(0x10, &b)
}

fn publish_packet(m: &Message, id: u16) -> Vec<u8> {
    let mut b = Vec::new();
    put_str(&mut b, m.topic.as_bytes());
    b.extend_from_slice(&id.to_be_bytes());
    b.extend_from_slice(m.payload.as_bytes());
    packet(0x32 | m.retain as u8, &b) // QoS 1
}

/// Split one complete packet off the front of `buf`: (first byte, body).
fn take_packet(buf: &mut Vec<u8>) -> io::Result<Option<(u8, Vec<u8>)>> {
    let (mut len, mut mult, mut i) = (0usize, 1usize, 1usize);
    loop {
        let Some(&byte) = buf.get(i) else { return Ok(None) };
        len += (byte & 0x7F) as usize * mult;
        i += 1;
        if byte & 0x80 == 0 {
            break;
        }
        mult *= 128;
        if i > 4 {
            return Err(io::Error::new(io::ErrorKind::InvalidData, "bad MQTT length"));
        }
    }
    if buf.len() < i + len {
        return Ok(None);
    }
    let header = buf[0];
    let body = buf[i..i + len].to_vec();
    buf.drain(..i + len);
    Ok(Some((header, body)))
}

// ---- session -------------------------------------------------------------------------------

const MAX_QUEUE: usize = 1000;

struct Session {
    s: Settings,
    rx: Receiver<Cmd>,
    outbox: VecDeque<Message>,
    inflight: Vec<(u16, Message)>,
    next_id: u16,
    shutting: bool,
}

impl Session {
    fn new(s: Settings, rx: Receiver<Cmd>) -> Session {
        Session { s, rx, outbox: VecDeque::new(), inflight: Vec::new(), next_id: 0, shutting: false }
    }

    fn queue(&mut self, m: Message) {
        if self.outbox.len() >= MAX_QUEUE {
            self.outbox.pop_front();
        }
        self.outbox.push_back(m);
    }

    fn handle(&mut self, c: Cmd) {
        match c {
            Cmd::Publish(m) => self.queue(m),
            Cmd::Shutdown => self.shutting = true,
        }
    }

    /// Wait up to `d` for commands (used while disconnected).
    fn idle(&mut self, d: Duration) {
        let end = Instant::now() + d;
        while !self.shutting {
            let left = end.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return;
            }
            match self.rx.recv_timeout(left) {
                Ok(c) => self.handle(c),
                Err(RecvTimeoutError::Timeout) => return,
                Err(RecvTimeoutError::Disconnected) => self.shutting = true,
            }
        }
    }

    fn run(mut self) {
        let mut backoff = 1u64;
        let mut failures = 0u32;
        loop {
            if self.shutting {
                return; // not connected: nothing to flush; the broker's copy of the will stands
            }
            match self.connect() {
                Ok(stream) => {
                    log(format!("MQTT connected to {}:{}", self.s.host, self.s.port));
                    backoff = 1;
                    failures = 0;
                    match self.serve(stream) {
                        Ok(()) => return,
                        Err(e) => log(format!("MQTT connection lost: {e}")),
                    }
                }
                Err(e) => {
                    failures += 1;
                    if failures == 1 || failures % 30 == 0 {
                        log(format!("MQTT connect to {}:{} failed: {e} (retrying)", self.s.host, self.s.port));
                    }
                }
            }
            // anything not acknowledged goes again after reconnecting
            for (_, m) in self.inflight.drain(..).rev() {
                self.outbox.push_front(m);
            }
            self.idle(Duration::from_secs(backoff));
            backoff = (backoff * 2).min(60);
        }
    }

    fn connect(&mut self) -> io::Result<TcpStream> {
        let addr = (self.s.host.as_str(), self.s.port)
            .to_socket_addrs()?
            .next()
            .ok_or_else(|| io::Error::new(io::ErrorKind::NotFound, "host not found"))?;
        let mut st = TcpStream::connect_timeout(&addr, Duration::from_secs(10))?;
        st.set_nodelay(true)?;
        st.set_write_timeout(Some(Duration::from_secs(10)))?;
        st.set_read_timeout(Some(Duration::from_secs(10)))?;
        st.write_all(&connect_packet(&self.s))?;
        let mut ack = [0u8; 4];
        st.read_exact(&mut ack)?;
        if ack[0] != 0x20 || ack[1] != 2 {
            return Err(io::Error::new(io::ErrorKind::InvalidData, "no CONNACK"));
        }
        if ack[3] != 0 {
            let why = match ack[3] {
                1 => "protocol version refused",
                2 => "client id refused",
                3 => "server unavailable",
                4 => "bad user name or password",
                5 => "not authorised",
                _ => "refused",
            };
            return Err(io::Error::new(io::ErrorKind::PermissionDenied, why));
        }
        st.set_read_timeout(Some(Duration::from_millis(100)))?;
        Ok(st)
    }

    fn send(&mut self, st: &mut TcpStream, m: Message) -> io::Result<()> {
        self.next_id = self.next_id % 65535 + 1;
        st.write_all(&publish_packet(&m, self.next_id))?;
        self.inflight.push((self.next_id, m));
        Ok(())
    }

    /// Ok(()) after a clean shutdown; Err when the connection broke (reconnect).
    fn serve(&mut self, mut st: TcpStream) -> io::Result<()> {
        let keepalive = Duration::from_secs(self.s.keepalive.max(10) as u64);
        let online = Message { topic: self.s.status_topic.clone(), payload: self.s.online.clone(), retain: true };
        self.outbox.push_front(online);
        let mut inbuf = Vec::new();
        let mut last_tx = Instant::now();
        let mut ping_sent: Option<Instant> = None;
        let mut shutdown_deadline: Option<Instant> = None;
        loop {
            loop {
                match self.rx.try_recv() {
                    Ok(c) => self.handle(c),
                    Err(TryRecvError::Empty) => break,
                    Err(TryRecvError::Disconnected) => {
                        self.shutting = true;
                        break;
                    }
                }
            }
            if self.shutting && shutdown_deadline.is_none() {
                let off = Message { topic: self.s.status_topic.clone(), payload: self.s.offline.clone(), retain: true };
                self.queue(off);
                shutdown_deadline = Some(Instant::now() + Duration::from_secs(3));
            }
            while let Some(m) = self.outbox.pop_front() {
                self.send(&mut st, m)?;
                last_tx = Instant::now();
            }
            if let Some(dl) = shutdown_deadline {
                if self.inflight.is_empty() || Instant::now() >= dl {
                    let _ = st.write_all(&packet(0xE0, &[])); // DISCONNECT: the will is dropped
                    return Ok(());
                }
            }
            if let Some(t) = ping_sent {
                if t.elapsed() > keepalive {
                    return Err(io::Error::new(io::ErrorKind::TimedOut, "no PINGRESP from the broker"));
                }
            } else if last_tx.elapsed() >= keepalive / 2 {
                st.write_all(&packet(0xC0, &[]))?;
                ping_sent = Some(Instant::now());
                last_tx = Instant::now();
            }
            let mut chunk = [0u8; 512];
            match st.read(&mut chunk) {
                Ok(0) => return Err(io::Error::new(io::ErrorKind::UnexpectedEof, "broker closed the connection")),
                Ok(n) => inbuf.extend_from_slice(&chunk[..n]),
                Err(e) if matches!(e.kind(), io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut) => {}
                Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
                Err(e) => return Err(e),
            }
            while let Some((header, body)) = take_packet(&mut inbuf)? {
                match header >> 4 {
                    4 if body.len() >= 2 => {
                        let id = u16::from_be_bytes([body[0], body[1]]);
                        self.inflight.retain(|(i, _)| *i != id);
                    }
                    13 => ping_sent = None,
                    _ => {} // nothing subscribed: ignore anything else
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn remaining_length_encoding() {
        assert_eq!(packet(0xC0, &[]), vec![0xC0, 0]);
        let p = packet(0x30, &[0u8; 321]);
        assert_eq!(&p[..3], &[0x30, 0xC1, 0x02]);
        let mut buf = p.clone();
        buf.extend_from_slice(&[0xD0, 0]);
        let (h, b) = take_packet(&mut buf).unwrap().unwrap();
        assert_eq!((h, b.len()), (0x30, 321));
        assert_eq!(take_packet(&mut buf).unwrap(), Some((0xD0, vec![])));
        assert_eq!(take_packet(&mut buf).unwrap(), None);
    }

    #[test]
    fn publish_layout() {
        let m = Message { topic: "a/b".into(), payload: "{}".into(), retain: true };
        assert_eq!(publish_packet(&m, 7), vec![0x33, 9, 0, 3, b'a', b'/', b'b', 0, 7, b'{', b'}']);
    }
}
