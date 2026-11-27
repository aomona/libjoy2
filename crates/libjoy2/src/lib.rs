//! Cross-platform Rust library for Nintendo Switch 2 controllers over BLE.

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
pub use transport::{
    BleConnection, BleScanner, CharProperties, CharacteristicInfo, DeviceId, DiscoveredDevice,
    DiscoveryStream, GattProfile, NotificationPacket, NotificationStream, ScanFilter, ServiceInfo,
    Transport, WriteMode,
};
