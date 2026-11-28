//! Cross-platform Rust library for Nintendo Switch 2 **Joy-Con 2** (`JoyCon2` L/R) and
//! **Pro Controller 2** over Bluetooth Low Energy (BLE).
//!
//! `libjoy2` communicates directly with **Joy-Con 2 (L)**, **Joy-Con 2 (R)**, and
//! **Pro Controller 2** without OS Bluetooth pre-pairing, delivering unified input
//! events, optical mouse tracking, 6-axis IMU attitude/gestures, player LEDs, HD Rumble 2,
//! SPI flash factory calibration, host bonding (`0x15`) wake-on-button reconnect, multi-controller
//! management ([`ControllerHub`]), and virtual L+R pairing ([`PairedJoyCon2`]).
//!
//! ## Supported Controllers
//!
//! - **Joy-Con 2 (L)** (`JoyCon2` Left, PID `0x2067`): buttons, 12-bit stick, optical mouse sensor, 6-axis IMU, HD Rumble 2, player LEDs, SPI flash.
//! - **Joy-Con 2 (R)** (`JoyCon2` Right, PID `0x2066`): buttons, 12-bit stick, optical mouse sensor, 6-axis IMU, HD Rumble 2, player LEDs, SPI flash, NFC state monitoring.
//! - **Pro Controller 2** (PID `0x2069`): full dual-stick gamepad (`GL`/`GR`/`C`), 6-axis IMU, HD Rumble 2, player LEDs, SPI flash, NFC state monitoring, experimental 3.5mm headset Opus input.
//!
//! ## Cargo Features
//!
//! - `ble-corebluetooth` *(default, macOS)*: native macOS CoreBluetooth BLE backend running on a single serial dispatch queue.
//! - `ble-btleplug` *(default)*: cross-platform BLE backend powered by `btleplug` (default on Windows/Linux; opt-in fallback on macOS).
//! - `serde`: `Serialize`/`Deserialize` for controller configs, profiles, and capture records.
//! - `mock`: exposes [`transport::mock::ReplayTransport`] and multi-device replay helpers for offline tests.
//! - `nfc`: enables NFC processor monitoring, NTAG215/NDEF helpers, and `Controller::nfc()`.
//! - `experimental-audio`: enables experimental Pro Controller 2 headset jack/Opus input and `Controller::audio()`.
//!
//! ## Quick Start
//!
//! ```rust,no_run
//! # #[cfg(any(feature = "ble-btleplug", all(target_os = "macos", feature = "ble-corebluetooth")))]
//! # #[allow(dead_code)]
//! # async fn quickstart() -> Result<(), Box<dyn std::error::Error>> {
//! use libjoy2::{
//!     Button, Buttons, ChordMode, ChordRule, ControllerConfig, ControllerEvent, InputEvent,
//!     Joy2Manager, Orientation, PlayerLedMask, ScanFilter,
//! };
//! use std::time::Duration;
//!
//! let manager = Joy2Manager::new().await?;
//! let config = ControllerConfig::default()
//!     .with_orientation(Orientation::Vertical)
//!     .with_all_sensors()
//!     // Recommended for desktop sessions: keep player LED 1 active with periodic keepalives
//!     // so idle controllers stay awake without manual LED writes.
//!     .with_keepalive(PlayerLedMask::LED_1, Duration::from_secs(30))
//!     .with_chord_rule(ChordRule {
//!         id: 1,
//!         modifiers: Buttons::ZL,
//!         trigger: Button::DpadUp,
//!         mode: ChordMode::DelayedOnRelease,
//!     });
//!
//! let (_target, _controller, mut events) = manager
//!     .connect_first(ScanFilter::default(), Duration::from_secs(10), config)
//!     .await?;
//!
//! while let Ok(ev) = events.recv().await {
//!     if let ControllerEvent::Input(InputEvent::ChordTriggered(chord)) = ev {
//!         println!("Chord triggered: rule#{}", chord.rule_id);
//!     }
//! }
//! # Ok(())
//! # }
//! ```

#![cfg_attr(docsrs, feature(doc_cfg))]

#[cfg(feature = "experimental-audio")]
pub mod audio;
pub mod bond;
pub mod controller;
pub mod error;
pub mod hub;
pub mod manager;
#[cfg(feature = "nfc")]
pub mod nfc;
pub mod pair;
pub mod profile;
pub mod transport;

#[cfg(feature = "experimental-audio")]
pub use audio::{AudioEvent, AudioSession};
pub use bond::{BondResult, detect_local_bluetooth_address};
pub use controller::{
    ConnectionState, Controller, ControllerConfig, ControllerEvent, ControllerSnapshot,
    FactoryStickCalibrations, HapticPattern, HapticSafetyConfig, PlayerLedPattern, ReconnectPolicy,
};
pub use error::Joy2Error;
pub use hub::{ControllerHub, HotplugConfig, HotplugEvent, HotplugWatcher, HubEvent};
pub use joy2_input::{
    self, Button, ButtonGestureEvent, ButtonGestureKind, Buttons, Capabilities, ChordEvent,
    ChordMode, ChordRule, DEFAULT_MOUSE_LIFT_THRESHOLD, DeadzoneConfig, DecodedInputReport,
    DeviceKind, DialConfig, DialEvent, Direction4, Direction8, DirectionConfig, EulerAngles,
    FactoryDeviceInfo, FactoryStickCalibration, GestureConfig, ImuConfig, ImuGestureEvent,
    ImuGestureKind, ImuSampleRaw, ImuState, ImuTiltDirection, ImuTwistAxis, InputEvent,
    InputPipeline, InputPipelineConfig, InputSnapshot, MotionBlockRaw, MouseAxisLock, MouseConfig,
    MouseEvent, MouseRaw, MouseSliderAxis, MouseSliderEvent, MouseState, Orientation, PowerInfo,
    Quaternion, RgbColor, SpiFlashResponse, StickCalibration, StickNormalized, StickPolar,
    StickRaw, StickSide, StickState, Vec3,
};
#[cfg(feature = "experimental-audio")]
pub use joy2_protocol::audio::{
    AudioCodec, AudioConfig, AudioOutputFrame, HEADSET_AUDIO_EXPECTED_LEN,
    HEADSET_JACK_FRAME_START_BIT, HEADSET_OPUS_FRAME_DURATION_MS, HEADSET_OPUS_PACKET_BYTES,
    HEADSET_OPUS_SAMPLE_RATE_HZ, HEADSET_OPUS_SILENCE_PACKET, HEADSET_OPUS_TOC_BYTE,
    HeadsetAudioFrame, HeadsetJackState, HeadsetOpusAssembler, MIN_PROCON2_HEADSET_REPORT_LEN,
    OpusMicPacket, decode_procon2_headset_report, encode_ogg_opus_mono_48khz,
};
#[cfg(feature = "nfc")]
pub use joy2_protocol::nfc::{
    AmiiboId, NTAG215_PAGE_COUNT, NTAG215_PAGE_SIZE, NTAG215_TOTAL_BYTES, NTAG215_USER_END_PAGE,
    NTAG215_USER_START_PAGE, NdefRecord, NdefTnf, NfcError, NfcProcessorState, NfcUid,
    Ntag215Image, encode_ndef_message, parse_ndef_message,
};
pub use joy2_protocol::rumble::*;
pub use joy2_protocol::{
    self, AdvertisementInfo, AdvertisementMode, BtAddress, BtAddressParseError,
    CMD_BLUETOOTH_PAIRING, FeatureMask, HapticPreset, PlayerLedMask, SUBCMD_BOND_CONFIRM_LTK,
    SUBCMD_BOND_EXCHANGE_ADDRESSES, SUBCMD_BOND_EXCHANGE_KEYS, SUBCMD_BOND_FINALISE,
    VendorResponseFrame, build_bond_confirm_ltk, build_bond_confirm_ltk_payload,
    build_bond_exchange_addresses, build_bond_exchange_addresses_payload, build_bond_exchange_keys,
    build_bond_exchange_keys_payload, build_bond_finalise, build_bond_finalise_payload,
    build_enable_hd_rumble, build_vendor_91_command, parse_advertisement_mode,
    parse_bond_exchange_addresses_response,
};
pub use manager::Joy2Manager;
#[cfg(feature = "nfc")]
pub use nfc::{NfcEvent, NfcSession};
pub use pair::{
    PairConnectionState, PairSide, PairedConfig, PairedEvent, PairedJoyCon2, PairedSnapshot,
};
pub use profile::ControllerProfile;
#[cfg(any(
    feature = "ble-btleplug",
    all(target_os = "macos", feature = "ble-corebluetooth")
))]
pub use transport::DefaultTransport;
pub use transport::{
    BleConnection, BleScanner, CharProperties, CharacteristicInfo, DeviceId, DiscoveredDevice,
    DiscoveryStream, GattProfile, NotificationPacket, NotificationStream, ScanFilter, ServiceInfo,
    Transport, WriteMode,
};
