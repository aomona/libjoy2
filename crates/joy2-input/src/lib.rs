//! Runtime-independent generic input processing engine for `libjoy2`.
//!
//! All gesture timers, stick calibrations, directional conversions, dial rotations,
//! chords, and failsafe resets operate purely on explicit microsecond timestamps (`u64`)
//! without OS or async-runtime dependencies.

pub mod chord;
pub mod failsafe;
pub mod gesture;
pub mod pipeline;
pub mod stick;

pub use chord::{ChordEngine, ChordEvent, ChordMode, ChordRule};
pub use failsafe::{FailsafeSummary, FailsafeTracker};
pub use gesture::{
    ButtonGestureEngine, ButtonGestureEvent, ButtonGestureKind, GestureConfig,
};
pub use joy2_protocol::{
    Button, Buttons, Capabilities, DecodedInputReport, DeviceKind, Orientation, PowerInfo,
    StickRaw, StickSide,
};
pub use pipeline::{InputEvent, InputPipeline, InputPipelineConfig, InputSnapshot};
pub use stick::{
    DeadzoneConfig, DialConfig, DialDetector, DialEvent, Direction4, Direction8, DirectionConfig,
    StickCalibration, StickConfig, StickNormalized, StickPolar, StickProcessOutput, StickProcessor,
    StickState, apply_orientation,
};
