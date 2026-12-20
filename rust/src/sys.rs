//! Small wrappers over the OS: ioctl, signals, local time, flock, systemd notify, logging.

use std::fs::File;
use std::io;
use std::os::fd::AsRawFd;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

/// ioctl that turns -1 into the errno as an io::Error.
///
/// # Safety
/// `arg` must point to the structure the request expects.
pub unsafe fn ioctl<T>(fd: &impl AsRawFd, request: u64, arg: *mut T) -> io::Result<i32> {
    let r = unsafe { libc::ioctl(fd.as_raw_fd(), request as _, arg) };
    if r < 0 { Err(io::Error::last_os_error()) } else { Ok(r) }
}

// ---- signals -------------------------------------------------------------------------------

static STOP: AtomicBool = AtomicBool::new(false);

extern "C" fn on_signal(_: libc::c_int) {
    STOP.store(true, Ordering::SeqCst);
}

/// SIGINT / SIGTERM ask the bridge to stop cleanly (publish "offline", power the radio down).
pub fn install_signal_handlers() {
    let handler = on_signal as extern "C" fn(libc::c_int) as libc::sighandler_t;
    unsafe {
        libc::signal(libc::SIGINT, handler);
        libc::signal(libc::SIGTERM, handler);
    }
}

pub fn stopping() -> bool {
    STOP.load(Ordering::SeqCst)
}

/// Sleep up to `d`, waking early when a stop is requested. Returns false if stopping.
pub fn nap(d: Duration) -> bool {
    let end = Instant::now() + d;
    while !stopping() {
        let now = Instant::now();
        if now >= end {
            return true;
        }
        std::thread::sleep((end - now).min(Duration::from_millis(100)));
    }
    false
}

// ---- time and logging ----------------------------------------------------------------------

pub fn unix_now() -> f64 {
    SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_secs_f64()).unwrap_or(0.0)
}

/// "YYYY-mm-dd HH:MM:SS" in local time (the format of the station this bridge replaced).
pub fn local_stamp(secs: i64) -> String {
    let t = secs as libc::time_t;
    let mut tm: libc::tm = unsafe { std::mem::zeroed() };
    unsafe { libc::localtime_r(&t, &mut tm) };
    format!(
        "{:04}-{:02}-{:02} {:02}:{:02}:{:02}",
        tm.tm_year + 1900,
        tm.tm_mon + 1,
        tm.tm_mday,
        tm.tm_hour,
        tm.tm_min,
        tm.tm_sec
    )
}

pub fn log(msg: impl AsRef<str>) {
    println!("{} {}", local_stamp(unix_now() as i64), msg.as_ref());
}

// ---- flock ---------------------------------------------------------------------------------

/// Non-blocking exclusive lock. Ok(false) if someone else holds it.
pub fn try_lock(f: &File) -> io::Result<bool> {
    if unsafe { libc::flock(f.as_raw_fd(), libc::LOCK_EX | libc::LOCK_NB) } == 0 {
        return Ok(true);
    }
    let e = io::Error::last_os_error();
    if e.raw_os_error() == Some(libc::EWOULDBLOCK) { Ok(false) } else { Err(e) }
}

pub fn unlock(f: &File) {
    unsafe { libc::flock(f.as_raw_fd(), libc::LOCK_UN) };
}

// ---- systemd -------------------------------------------------------------------------------

/// sd_notify(3) without libsystemd: READY=1, WATCHDOG=1, STOPPING=1, STATUS=...
/// Does nothing when not started by systemd with Type=notify.
pub fn sd_notify(state: &str) {
    use std::os::unix::net::{SocketAddr, UnixDatagram};
    let Some(path) = std::env::var_os("NOTIFY_SOCKET") else { return };
    let Ok(sock) = UnixDatagram::unbound() else { return };
    let path = path.to_string_lossy();
    let addr = if let Some(name) = path.strip_prefix('@') {
        use std::os::linux::net::SocketAddrExt;
        SocketAddr::from_abstract_name(name.as_bytes())
    } else {
        SocketAddr::from_pathname(path.as_ref())
    };
    if let Ok(addr) = addr {
        let _ = sock.send_to_addr(state.as_bytes(), &addr);
    }
}
