# nrf24-bridge (Rust)

The nRF24 → MQTT bridge (it replaced the original Python `bridge.py`): one 460 KB binary, its only dependency is `libc`. It talks to the
nRF24L01 directly (spidev + GPIO character device), so no pyRF24 or Python is needed.

* **Station protocol v3** ([docs/protocol.md](../docs/protocol.md), `src/proto.rs`): self-describing
  reports from any number of stations, named under `[nodes]`, published to `sensor/<name>/s`.
  Commands go out on the ACK payloads: the bridge moves the stations to `[radio] channel` and
  follows them, sets their report interval, and finds stations that fell back to the home channel.
  What it knows about them is kept in `nodes.state`.
* **Old reports still work.** ch 82, 250 kbps, pipe 1 `1Node` and
  pipe 2 `2Node`, the Pi's PA at MAX with the LNA bit set, auto-ACK and dynamic payloads. Every `BM` report
  (v1, or v2 with `lux`) goes to `sensor/bme280/s` (retained, QoS 1). v1 reports are byte-for-byte
  in the old Python bridge's format: the rounding matches Python's `round()` for every value. A report resent after a lost ACK (same runs + build) is
  published once. The status topic `sensor/station1-bridge/s` is `{"state":"online"}`, and
  `{"state":"offline"}` comes from the last will or a clean stop.
* **Same config file**: `~/.config/nrf24-bridge/mqtt.ini`. It can also have an optional `[radio]` section (see
  `src/config.rs`).
* **Shares the radio with link.py**: the same `radio.request` / `radio.lock` handshake, so
  `link.py` works unchanged while the bridge runs.
* **Wakes on the radio's IRQ line (GPIO24)** instead of polling, so it uses almost no CPU. If the line isn't
  there, it falls back to polling every 50 ms.
* **Self-checks the radio** every 10 s. If the module browns out and loses its registers, the bridge
  reprograms it.
* **systemd `Type=notify` + watchdog**: systemd restarts it if it ever hangs.
* **MQTT**: has its own small 3.1.1 client. It reconnects with back-off (1 s up to 60 s), and reports that
  arrive while the broker is away are queued and delivered later.

Build, test and install (from the project folder; see its README):

    (cd rust && cargo test)
    ./install.sh                   # -> /usr/local/bin/nrf24-bridge + systemd service
    journalctl -u nrf24-bridge -f

Try a build while the service runs: it borrows the radio the way link.py does, and gives it back on Ctrl-C:

    rust/target/release/nrf24-bridge --take --dry-run

Only the bme280 station is handled. station1's `TR` packets (station retired) are logged and ignored.
