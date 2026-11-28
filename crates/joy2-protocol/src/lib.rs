//! Pure BLE GATT protocol layer for Nintendo Switch 2 **Joy-Con 2** (`JoyCon2` L/R) and
//! **Pro Controller 2** controllers.
//!
//! Provides GATT UUIDs, advertising classification (`0x0553`, PIDs `0x2067` / `0x2066` / `0x2069`),
//! binary input report decoders, command builders, HD Rumble 2 encoding, and SPI flash helpers —
//! intentionally independent of any async runtime or OS Bluetooth stack.
//!
//! ## Cargo Features
//!
//! - `serde`: enables `Serialize`/`Deserialize` on protocol models and `.jsonl` [`capture`] types.
//! - `nfc`: enables NFC processor state types and NTAG215/NDEF helpers in [`nfc`].
//! - `experimental-audio`: enables experimental Pro Controller 2 headset Opus/jack decoders in [`audio`].

#![cfg_attr(docsrs, feature(doc_cfg))]

pub mod advertising;
#[cfg(feature = "experimental-audio")]
pub mod audio;
#[cfg(feature = "serde")]
pub mod capture;
pub mod command;
pub mod device;
#[cfg(feature = "nfc")]
pub mod nfc;
pub mod report;
pub mod rumble;
pub mod spi;
pub mod uuid;

pub use advertising::{
    AdvertisementInfo, AdvertisementMode, BtAddress, BtAddressParseError, NINTENDO_BLE_COMPANY_ID,
    NINTENDO_VENDOR_ID, PID_JOYCON2_LEFT, PID_JOYCON2_RIGHT, PID_PROCON2, classify_advertisement,
    parse_advertisement_mode,
};
#[cfg(feature = "experimental-audio")]
pub use audio::{
    AudioCodec, AudioConfig, AudioOutputFrame, HEADSET_AUDIO_EXPECTED_LEN,
    HEADSET_JACK_FRAME_START_BIT, HEADSET_OPUS_FRAME_DURATION_MS, HEADSET_OPUS_PACKET_BYTES,
    HEADSET_OPUS_SAMPLE_RATE_HZ, HEADSET_OPUS_SILENCE_PACKET, HEADSET_OPUS_TOC_BYTE,
    HeadsetAudioFrame, HeadsetJackState, HeadsetOpusAssembler, MIN_PROCON2_HEADSET_REPORT_LEN,
    OpusMicPacket, decode_procon2_headset_report, encode_ogg_opus_mono_48khz,
};
#[cfg(feature = "serde")]
pub use capture::{CaptureDirection, CaptureRecord};
pub use command::{
    CMD_BLUETOOTH_PAIRING, FeatureMask, HapticPreset, PlayerLedMask, SUBCMD_BOND_CONFIRM_LTK,
    SUBCMD_BOND_EXCHANGE_ADDRESSES, SUBCMD_BOND_EXCHANGE_KEYS, SUBCMD_BOND_FINALISE,
    VendorResponseFrame, build_activate_features, build_bond_confirm_ltk,
    build_bond_confirm_ltk_payload, build_bond_exchange_addresses,
    build_bond_exchange_addresses_payload, build_bond_exchange_keys,
    build_bond_exchange_keys_payload, build_bond_finalise, build_bond_finalise_payload,
    build_enable_hd_rumble, build_play_haptic_preset, build_set_feature_mask,
    build_set_player_leds, build_spi_flash_read, build_vendor_91_command,
    parse_bond_exchange_addresses_response,
};
pub use device::{Button, Buttons, Capabilities, DeviceKind, Orientation, StickRaw, StickSide};
#[cfg(feature = "nfc")]
pub use nfc::{
    AmiiboId, NTAG215_PAGE_COUNT, NTAG215_PAGE_SIZE, NTAG215_TOTAL_BYTES, NTAG215_USER_END_PAGE,
    NTAG215_USER_START_PAGE, NdefRecord, NdefTnf, NfcError, NfcProcessorState, NfcUid,
    Ntag215Image, encode_ndef_message, parse_ndef_message,
};
pub use report::{
    CommonInputReport, DEFAULT_MOUSE_LIFT_THRESHOLD, DecodedInputReport, ImuRawBlock, ImuSampleRaw,
    MOTION_BLOCK_LEN, MOUSE_SURFACE_LIFTED, MotionBlockRaw, MouseRaw, PowerInfo, ProtocolError,
    SENSOR_FLAG_ACTIVE, decode_input_report, decode_joycon2_left, decode_joycon2_right,
    decode_procon2, unpack_stick_12bit,
};
pub use rumble::{
    HD_RUMBLE2_BLE_PACKET_LEN, HD_RUMBLE2_DEFAULT_CODES_PER_OCTAVE, HD_RUMBLE2_FRAME_LEN,
    HD_RUMBLE2_MAX_FREQ_HZ, HD_RUMBLE2_MAX_SAFE_AMP_CODE, HD_RUMBLE2_MIN_FREQ_HZ,
    HD_RUMBLE2_OPCODE_ACTIVE, HD_RUMBLE2_OPCODE_STOP, HdRumble2Actuator, HdRumble2EncodeOptions,
    HdRumble2Tone, amp_to_code, build_hd_rumble2_dual_packet, build_hd_rumble2_packet_for,
    build_hd_rumble2_single_packet, build_hd_rumble2_stop_packet, encode_hd_rumble2_frame,
    hz_to_freq_code, hz_to_freq_code_custom,
};
pub use spi::{
    FactoryDeviceInfo, FactoryStickCalibration, RgbColor, SPI_ADDR_FACTORY_DEVICE_INFO,
    SPI_ADDR_PRIMARY_STICK_CAL, SPI_ADDR_SECONDARY_STICK_CAL, SPI_LEN_FACTORY_DEVICE_INFO,
    SPI_LEN_STICK_CAL_READ, SPI_RESPONSE_HEADER_LEN, SpiFlashResponse,
};
