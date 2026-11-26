//! Pure protocol layer for Nintendo Switch 2 BLE controllers.
//!
//! This crate is intentionally independent of any async runtime or OS Bluetooth stack.

pub mod advertising;
#[cfg(feature = "serde")]
pub mod capture;
pub mod command;
pub mod device;
pub mod report;
pub mod spi;
pub mod uuid;

pub use advertising::{
    AdvertisementInfo, NINTENDO_BLE_COMPANY_ID, NINTENDO_VENDOR_ID, PID_JOYCON2_LEFT,
    PID_JOYCON2_RIGHT, PID_PROCON2, classify_advertisement,
};
#[cfg(feature = "serde")]
pub use capture::{CaptureDirection, CaptureRecord};
pub use command::{
    FeatureMask, HapticPreset, PlayerLedMask, build_activate_features, build_play_haptic_preset,
    build_set_feature_mask, build_set_player_leds, build_spi_flash_read,
};
pub use device::{Button, Buttons, Capabilities, DeviceKind, Orientation, StickRaw, StickSide};
pub use report::{
    CommonInputReport, DEFAULT_MOUSE_LIFT_THRESHOLD, DecodedInputReport, ImuRawBlock,
    ImuSampleRaw, MOTION_BLOCK_LEN, MOUSE_SURFACE_LIFTED, MotionBlockRaw, MouseRaw, PowerInfo,
    ProtocolError, SENSOR_FLAG_ACTIVE, decode_input_report, decode_joycon2_left,
    decode_joycon2_right, decode_procon2, unpack_stick_12bit,
};
pub use spi::{
    FactoryDeviceInfo, FactoryStickCalibration, RgbColor, SPI_ADDR_FACTORY_DEVICE_INFO,
    SPI_ADDR_PRIMARY_STICK_CAL, SPI_ADDR_SECONDARY_STICK_CAL, SPI_LEN_FACTORY_DEVICE_INFO,
    SPI_LEN_STICK_CAL_READ, SPI_RESPONSE_HEADER_LEN, SpiFlashResponse,
};
