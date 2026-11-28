**English** | [日本語](README.ja.md)

# `libjoy2` — Rust BLE Library for Joy-Con 2 (JoyCon2) & Switch 2 Controllers

[![Crates.io](https://img.shields.io/crates/v/libjoy2.svg)](https://crates.io/crates/libjoy2)
[![Docs.rs](https://docs.rs/libjoy2/badge.svg)](https://docs.rs/libjoy2)
[![CI](https://github.com/aomona/libjoy2/actions/workflows/ci.yml/badge.svg)](https://github.com/aomona/libjoy2/actions/workflows/ci.yml)
[![License](https://img.shields.io/crates/l/libjoy2.svg)](LICENSE-MIT)

Cross-platform Rust library and diagnostic CLI for communicating with Nintendo Switch 2 **Joy-Con 2** (**JoyCon2** (L) / (R)) and **Pro Controller 2** over Bluetooth Low Energy (BLE), delivering unified input events, optical mouse tracking, 6-axis IMU sensor streams, and HD Rumble 2 output control for desktop/creative tools (such as left-hand illustration controllers) and utilities.

> **Disclaimer & Trademarks**: This project is an unofficial open-source implementation and is not affiliated with Nintendo Co., Ltd. Nintendo Switch, Joy-Con, and Pro Controller are trademarks or registered trademarks of Nintendo Co., Ltd.

---

## Feature Summary & Hardware Verification Status

| Feature Category | Joy-Con 2 (L) | Joy-Con 2 (R) | Pro Controller 2 | Implementation & Hardware Verification Status |
|---|---|---|---|---|
| **Buttons & 12-bit Sticks** (incl. `SL`/`SR`, `C`, `GL`/`GR`) | Supported | Supported | Supported | `[Hardware Verified]` |
| **Left-hand Input Engine** (hold, double-tap, rapid repeat, modifier chords, stick dial, vertical/horizontal grip, disconnect failsafe) | Supported | Supported | Supported | `[Hardware Verified / Virtual-Clock Tested]` |
| **Optical Mouse Sensor** (`dx, dy`, surface/lift detection, axis lock, 1D slider) | Supported | Supported | N/A | `[Hardware Verified]` |
| **6-Axis IMU** (physical accel/gyro units, quaternion / Euler attitude, recenter, twist & shake gestures) | Supported | Supported | Supported | `[Hardware Verified]` |
| **Player LEDs** (solid & blink patterns, `0x09 0x91`) | Supported | Supported | Supported | `[Hardware Verified]` |
| **HD Rumble 2 (Presets & Continuous Raw LRA Waveforms)** | Supported | Supported | Supported | Preset `0x0A 0x91` `[Hardware Verified]` / Continuous raw LRA waveform (`42B` + auto-stop lease API) `[Hardware Verified (confirmed audio playback on JC2 L/R)]` |
| **SPI Flash** (factory device info, shell/button RGB colors, factory stick calibration via `0x02 0x91`) | Supported | Supported | Supported | `[Hardware Verified]` |
| **Multi-Controller Hub & L+R Virtual Pair** (`ControllerHub`, `PairedJoyCon2`, cross-half chords, single-side disconnect failsafe) | Supported | Supported | Supported | `[Hardware Verified / Mock Integration Tested]` |
| **Immediate BLE Discovery Connect & Host Bonding / Wake-on-Button Reconnect (`0x15`)** | Supported | Supported | Supported | `[Hardware Verified]` |
| **NFC / amiibo (`nfc` feature)** | N/A | State monitoring & generic frames | State monitoring & generic frames | `[Protocol Foundation Implemented / Real-device NFC read/write commands TBD]` |
| **3.5mm Headset Audio (`experimental-audio` feature)** | N/A | N/A | FW 2.0.0+ input | **Input (jack detect & 48kHz Mono 20ms CBR Opus recording) `[Hardware Verified]`** / **Output & TRRS voice `[Unverified]`** |

For byte layouts and the full hardware verification checklist, see [docs/protocol.md](docs/protocol.md) (Japanese).

---

## Workspace Crates

| Crate | Path | Role |
|---|---|---|
| `joy2-protocol` | [crates/joy2-protocol](crates/joy2-protocol) | Pure protocol layer independent of `tokio` and OS BLE stacks (UUIDs, advertising classifier, binary decoders, command builders, SPI/NFC/Opus, `.jsonl` capture) |
| `joy2-input` | [crates/joy2-input](crates/joy2-input) | Runtime-independent input engine (stick calibration, deadzones, dials, gestures, chords, optical mouse sliders, IMU attitude, failsafe tracker) |
| `libjoy2` | [crates/libjoy2](crates/libjoy2) | `tokio` async runtime, `Transport` trait, native macOS `CoreBluetooth` / `btleplug` / `Mock` backends, `Joy2Manager` / `Controller` / `ControllerHub` / `PairedJoyCon2` facade |
| `joy2-cli` | [crates/joy2-cli](crates/joy2-cli) | Diagnostic CLI for scanning, GATT probing, `.jsonl` capture, live monitoring, SPI flash inspection, L+R pairing, and NFC/Audio probing |

### `libjoy2` Cargo Feature Flags

| Feature | Default | Description |
|---|---|---|
| `ble-corebluetooth` | **Enabled** | Native macOS CoreBluetooth BLE backend running on a single serial dispatch queue (`DefaultTransport` on macOS) |
| `ble-btleplug` | **Enabled** | Cross-platform Windows / Linux BLE backend via `btleplug` (also usable as an explicit macOS fallback) |
| `serde` | Disabled | `Serialize` / `Deserialize` for protocol models, configs, profiles, and `.jsonl` captures |
| `mock` | Disabled | Exposes `ReplayTransport` / `MultiReplayTransport` as public testing APIs |
| `nfc` | Disabled | Enables NFC processor state monitoring, `Ntag215Image` / `NdefRecord`, and `Controller::nfc()` |
| `experimental-audio` | Disabled | Enables Pro Controller 2 headset jack detection, `50B×2` Opus reassembly, and `Controller::audio()` |

---

## Quick Start

### Dependencies (crates.io)

```bash
cargo add libjoy2
cargo add tokio --features full
```

Or add directly to `Cargo.toml` (you can also depend on `joy2-protocol = "0.1"` or `joy2-input = "0.1"` standalone if you don't need the async BLE layer):

```toml
[dependencies]
libjoy2 = "0.1"
tokio = { version = "1", features = ["full"] }
```

### Minimal Example (Left-Hand Creative Device Events)

```rust
use libjoy2::{
    Button, Buttons, ChordMode, ChordRule, ControllerConfig, ControllerEvent, InputEvent,
    Joy2Manager, Orientation, PlayerLedMask, ScanFilter,
};
use std::time::Duration;

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let manager = Joy2Manager::new().await?;

    let config = ControllerConfig::default()
        .with_orientation(Orientation::Vertical)
        .with_all_sensors()
        // Recommended for desktop tools: set LED 1 with periodic keepalive refreshes so idle controllers stay awake.
        .with_keepalive(PlayerLedMask::LED_1, Duration::from_secs(30))
        .with_chord_rule(ChordRule {
            id: 1,
            modifiers: Buttons::ZL,
            trigger: Button::DpadUp,
            mode: ChordMode::DelayedOnRelease,
        });

    let (target, controller, mut events) = manager
        .connect_first(ScanFilter::default(), Duration::from_secs(10), config)
        .await?;
    println!("Connected immediately to {} [{}]", target.id, controller.kind());
    let _ = controller.apply_factory_stick_calibration().await;

    while let Ok(ev) = events.recv().await {
        if let ControllerEvent::Input(InputEvent::ChordTriggered(chord)) = ev {
            println!("Chord triggered: rule#{}", chord.rule_id);
        }
    }
    Ok(())
}
```

### Running Examples

```bash
# Hardware-free mock replay example (modifier chords + disconnect failsafe)
cargo run -p libjoy2 --no-default-features --features mock --example offline_replay

# Single physical controller example (hold SYNC button first)
cargo run -p libjoy2 --example left_hand_device

# Virtual Joy-Con 2 (L)+(R) paired example
cargo run -p libjoy2 --example paired_joycon
```

### `joy2-cli` Diagnostic Tool

```bash
# Install from crates.io
cargo install joy2-cli
```

When running directly from this repository, replace `joy2-cli` with `cargo run -p joy2-cli --`.

```bash
# Scan, probe GATT characteristics, and record `.jsonl` captures
joy2-cli scan
joy2-cli probe --subscribe-all --output captures/trace.jsonl --duration 10

# Read factory device info, shell/button RGB colors, and stick calibration
joy2-cli info

# Live monitor (IMU, optical mouse 1D slider, factory calibration, LEDs, rumble)
joy2-cli monitor --factory-cal --sensors --mouse-slider --leds 0x01 --rumble-preset 0x03

# One-time host bonding (subsequent reconnects only require pressing any button)
joy2-cli bond
joy2-cli bond --pair

# Joy-Con 2 (L)+(R) pair monitor (pass --bond to bond on connect)
joy2-cli pair --sensors --factory-cal --leds 0x01 --double-tap-rumble

# Pro Controller 2 headset audio (.opus recording) / NTAG215 dump inspection
joy2-cli audio --record-opus captures/mic.opus --duration 10
joy2-cli nfc --parse-dump path/to/tag.bin
```

---

## OS Bluetooth Setup & Notes

> **Important (All OSes): Do NOT pair the controller in your OS Bluetooth settings beforehand.**
> Pre-pairing in macOS / Windows system settings can make Switch 2's custom GATT services unstable or unreachable. For the initial connection, hold the controller's **SYNC button until the LEDs blink**, then scan and connect directly with `joy2-cli` / `libjoy2`.
>
> **Reconnecting without SYNC next time (Host Bonding / Wake-on-Button):**
> Run `joy2-cli bond` (or `joy2-cli bond --pair` for L+R) once to register this computer's Bluetooth MAC address in controller flash (auto-detected on macOS / Linux / Windows, or overridden with `--host-mac`). Afterward, pressing **any button such as A** puts the controller into wake-reconnect advertising so `libjoy2` / `joy2-cli` reconnects automatically. (Connecting back to a Switch 2 console overwrites the host slot, so re-run `bond` when returning to PC.)

- **macOS**:
  - Grant Bluetooth permission to your terminal or IDE in **System Settings > Privacy & Security > Bluetooth** on first run.
  - When bundling inside a GUI `.app`, `NSBluetoothAlwaysUsageDescription` is required in `Info.plist`.
  - CoreBluetooth enforces a minimum BLE connection interval (around ~30 ms in practice).
- **Windows 10 / 11**:
  - Uses the WinRT BLE backend. Ensure Bluetooth is enabled and the controller is unpaired in SYNC mode (`joy2-cli bond` / `detect_local_bluetooth_address()` queries the local adapter MAC via PowerShell).
- **Linux**:
  - Building requires BlueZ D-Bus development headers (`libdbus-1-dev` and `pkg-config` on Debian/Ubuntu).
  - Ensure BlueZ permissions allow BLE scanning and GATT access without interference from other daemons.

---

## Development & Verification Commands

```bash
# Format check, test suites, and feature combinations
cargo fmt --all -- --check
cargo test --workspace
cargo test --workspace --all-features

# Feature matrix, Clippy, Rustdoc, and packaging check
cargo check -p libjoy2 --no-default-features --all-targets
cargo check -p libjoy2 --no-default-features --features nfc --all-targets
cargo check -p libjoy2 --no-default-features --features experimental-audio --all-targets
cargo clippy --workspace --all-targets --all-features -- -D warnings
RUSTDOCFLAGS="-D warnings" cargo doc --workspace --no-deps --all-features
cargo publish --workspace --dry-run
```

---

## Documentation

- API Reference (docs.rs):
  - [`libjoy2`](https://docs.rs/libjoy2)
  - [`joy2-protocol`](https://docs.rs/joy2-protocol)
  - [`joy2-input`](https://docs.rs/joy2-input)

The following architecture and protocol documents are currently written in Japanese:

- Requirements: [docs/requirements.md](docs/requirements.md)
- Architecture: [docs/architecture.md](docs/architecture.md)
- BLE GATT Protocol & Verification Checklist: [docs/protocol.md](docs/protocol.md)

---

## License

Dual-licensed under either of:

- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE))
- MIT License ([LICENSE-MIT](LICENSE-MIT))

at your option.
