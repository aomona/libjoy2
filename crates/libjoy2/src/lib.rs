//! Cross-platform Rust library for Nintendo Switch 2 controllers over BLE.

pub mod controller;
pub mod error;
pub mod manager;
pub mod transport;

pub use controller::{
    ConnectionState, Controller, ControllerConfig, ControllerEvent, ControllerSnapshot,
    ReconnectPolicy,
};
pub use error::Joy2Error;
pub use joy2_input::{
    self, Button, ButtonGestureEvent, ButtonGestureKind, Buttons, Capabilities, ChordEvent,
    ChordMode, ChordRule, DeadzoneConfig, DecodedInputReport, DeviceKind, DialConfig, DialEvent,
    Direction4, Direction8, DirectionConfig, GestureConfig, InputEvent, InputPipeline,
    InputPipelineConfig, InputSnapshot, Orientation, PowerInfo, StickCalibration, StickNormalized,
    StickPolar, StickRaw, StickSide, StickState,
};
pub use joy2_protocol;
pub use manager::Joy2Manager;
pub use transport::{
    BleConnection, BleScanner, CharProperties, CharacteristicInfo, DeviceId, DiscoveredDevice,
    GattProfile, NotificationPacket, NotificationStream, ScanFilter, ServiceInfo, Transport,
    WriteMode,
};
