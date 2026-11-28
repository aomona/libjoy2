//! Runtime-independent input processing engine for Nintendo Switch 2 **Joy-Con 2**
//! (`JoyCon2` L/R) and **Pro Controller 2** (`libjoy2`).
//!
//! All gesture timers, stick calibrations, directional conversions, dial rotations,
//! chords, optical mouse sliders, 6-axis IMU attitude/gestures, and failsafe resets operate
//! purely on explicit microsecond timestamps (`u64`) without OS or async-runtime dependencies.
//!
//! ## Cargo Features
//!
//! - `serde`: enables `Serialize`/`Deserialize` on input configs, events, and snapshots.

#![cfg_attr(docsrs, feature(doc_cfg))]

pub mod chord;
pub mod failsafe;
pub mod gesture;
pub mod imu;
pub mod mouse;
pub mod pipeline;
pub mod stick;

pub use chord::{ChordEngine, ChordEvent, ChordMode, ChordRule};
pub use failsafe::{FailsafeSummary, FailsafeTracker};
pub use gesture::{ButtonGestureEngine, ButtonGestureEvent, ButtonGestureKind, GestureConfig};
pub use imu::{
    ACCEL_LSB_PER_G, DEFAULT_GYRO_DPS_PER_LSB, EulerAngles, ImuConfig, ImuGestureEvent,
    ImuGestureKind, ImuProcessOutput, ImuProcessor, ImuState, ImuTiltDirection, ImuTwistAxis,
    Quaternion, Vec3,
};
pub use joy2_protocol::{
    Button, Buttons, Capabilities, DEFAULT_MOUSE_LIFT_THRESHOLD, DecodedInputReport, DeviceKind,
    FactoryDeviceInfo, FactoryStickCalibration, ImuSampleRaw, MotionBlockRaw, MouseRaw,
    Orientation, PowerInfo, RgbColor, SpiFlashResponse, StickRaw, StickSide,
};
pub use mouse::{
    MouseAxisLock, MouseConfig, MouseEvent, MouseProcessOutput, MouseProcessor, MouseSliderAxis,
    MouseSliderEvent, MouseState,
};
pub use pipeline::{InputEvent, InputPipeline, InputPipelineConfig, InputSnapshot};
pub use stick::{
    DeadzoneConfig, DialConfig, DialDetector, DialEvent, Direction4, Direction8, DirectionConfig,
    StickCalibration, StickConfig, StickNormalized, StickPolar, StickProcessOutput, StickProcessor,
    StickState, apply_orientation,
};
