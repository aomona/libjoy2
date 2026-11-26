//! Cross-platform Rust library for Nintendo Switch 2 controllers over BLE.

pub mod controller;
pub mod error;
pub mod manager;
pub mod profile;
pub mod transport;

pub use controller::{
    ConnectionState, Controller, ControllerConfig, ControllerEvent, ControllerSnapshot,
    FactoryStickCalibrations, HapticPattern, HapticSafetyConfig, PlayerLedPattern, ReconnectPolicy,
};
pub use error::Joy2Error;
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
pub use joy2_protocol::{self, FeatureMask, HapticPreset, PlayerLedMask};
pub use manager::Joy2Manager;
pub use profile::ControllerProfile;
pub use transport::{
    BleConnection, BleScanner, CharProperties, CharacteristicInfo, DeviceId, DiscoveredDevice,
    GattProfile, NotificationPacket, NotificationStream, ScanFilter, ServiceInfo, Transport,
    WriteMode,
};
