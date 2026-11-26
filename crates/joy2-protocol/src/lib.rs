//! Pure protocol layer for Nintendo Switch 2 BLE controllers.
//!
//! This crate is intentionally independent of any async runtime or OS Bluetooth stack.

pub mod advertising;
#[cfg(feature = "serde")]
pub mod capture;
pub mod command;
pub mod device;
pub mod report;
pub mod uuid;

pub use advertising::{
    AdvertisementInfo, NINTENDO_BLE_COMPANY_ID, NINTENDO_VENDOR_ID, PID_JOYCON2_LEFT,
    PID_JOYCON2_RIGHT, PID_PROCON2, classify_advertisement,
};
#[cfg(feature = "serde")]
pub use capture::{CaptureDirection, CaptureRecord};
pub use command::{FeatureMask, build_activate_features, build_set_feature_mask};
pub use device::{Button, Buttons, Capabilities, DeviceKind, Orientation, StickRaw, StickSide};
pub use report::{
    CommonInputReport, DecodedInputReport, ImuRawBlock, PowerInfo, ProtocolError,
    decode_input_report, decode_joycon2_left, decode_joycon2_right, decode_procon2,
    unpack_stick_12bit,
};
