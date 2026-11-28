//! Unified virtual-clock input pipeline integrating protocol reports, sticks, gestures, chords, and failsafe.

use crate::chord::{ChordEngine, ChordEvent, ChordRule};
use crate::failsafe::FailsafeTracker;
use crate::gesture::{ButtonGestureEngine, ButtonGestureEvent, GestureConfig};
use crate::imu::{ImuConfig, ImuGestureEvent, ImuProcessor, ImuState};
use crate::mouse::{MouseConfig, MouseEvent, MouseProcessor, MouseSliderEvent, MouseState};
use crate::stick::{
    DeadzoneConfig, DialConfig, DialEvent, Direction4, Direction8, DirectionConfig,
    StickCalibration, StickConfig, StickProcessor, StickState,
};
use joy2_protocol::{Buttons, DecodedInputReport, DeviceKind, Orientation, PowerInfo, StickSide};

/// Configuration passed into [`InputPipeline`].
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct InputPipelineConfig {
    pub orientation: Orientation,
    pub gesture: GestureConfig,
    pub left_calibration: StickCalibration,
    pub right_calibration: StickCalibration,
    pub auto_calibrate_range: bool,
    pub deadzone: DeadzoneConfig,
    pub direction: DirectionConfig,
    pub dial: DialConfig,
    pub mouse: MouseConfig,
    pub imu: ImuConfig,
    pub chord_rules: Vec<ChordRule>,
}

impl Default for InputPipelineConfig {
    fn default() -> Self {
        Self {
            orientation: Orientation::Vertical,
            gesture: GestureConfig::default(),
            left_calibration: StickCalibration::default(),
            right_calibration: StickCalibration::default(),
            auto_calibrate_range: true,
            deadzone: DeadzoneConfig::default(),
            direction: DirectionConfig::default(),
            dial: DialConfig::default(),
            mouse: MouseConfig::default(),
            imu: ImuConfig::default(),
            chord_rules: Vec::new(),
        }
    }
}

/// Latest processed snapshot of controller state maintained by [`InputPipeline`].
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct InputSnapshot {
    pub kind: DeviceKind,
    pub packet_counter: u8,
    pub power: PowerInfo,
    pub buttons: Buttons,
    pub left_stick: Option<StickState>,
    pub right_stick: Option<StickState>,
    pub left_dir4: Option<Direction4>,
    pub right_dir4: Option<Direction4>,
    pub left_dir8: Option<Direction8>,
    pub right_dir8: Option<Direction8>,
    pub mouse: Option<MouseState>,
    pub imu: Option<ImuState>,
}

/// High-level input events produced by [`InputPipeline`].
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[non_exhaustive]
pub enum InputEvent {
    ButtonGesture(ButtonGestureEvent),
    ChordTriggered(ChordEvent),
    StickMoved {
        side: StickSide,
        state: StickState,
    },
    StickDirection4Changed {
        side: StickSide,
        previous: Direction4,
        current: Direction4,
    },
    StickDirection8Changed {
        side: StickSide,
        previous: Direction8,
        current: Direction8,
    },
    StickDial {
        event: DialEvent,
        timestamp_us: u64,
    },
    MouseSurfaceChanged {
        on_surface: bool,
        timestamp_us: u64,
    },
    MouseMoved(MouseEvent),
    MouseSlider(MouseSliderEvent),
    ImuUpdated(ImuState),
    ImuGesture(ImuGestureEvent),
    FailsafeReset {
        released_buttons: Buttons,
        timestamp_us: u64,
    },
}

/// Pure, virtual-clock state machine turning [`DecodedInputReport`]s into snapshots and [`InputEvent`]s.
#[derive(Debug, Clone)]
pub struct InputPipeline {
    snapshot: InputSnapshot,
    gestures: ButtonGestureEngine,
    chords: ChordEngine,
    left_stick: Option<StickProcessor>,
    right_stick: Option<StickProcessor>,
    mouse: Option<MouseProcessor>,
    imu: Option<ImuProcessor>,
    failsafe: FailsafeTracker,
}

impl InputPipeline {
    #[must_use]
    pub fn new(kind: DeviceKind, config: InputPipelineConfig) -> Self {
        let caps = kind.capabilities();
        let left_stick = caps.has_left_stick.then(|| {
            StickProcessor::new(
                StickSide::Left,
                kind,
                StickConfig {
                    orientation: config.orientation,
                    calibration: config.left_calibration,
                    auto_calibrate_range: config.auto_calibrate_range,
                    deadzone: config.deadzone,
                    direction: config.direction,
                    dial: config.dial,
                },
            )
        });
        let right_stick = caps.has_right_stick.then(|| {
            StickProcessor::new(
                StickSide::Right,
                kind,
                StickConfig {
                    orientation: config.orientation,
                    calibration: config.right_calibration,
                    auto_calibrate_range: config.auto_calibrate_range,
                    deadzone: config.deadzone,
                    direction: config.direction,
                    dial: config.dial,
                },
            )
        });
        let mouse = caps
            .has_mouse_sensor
            .then(|| MouseProcessor::new(config.mouse));
        let imu = caps.has_imu.then(|| ImuProcessor::new(config.imu));

        Self {
            snapshot: InputSnapshot {
                kind,
                packet_counter: 0,
                power: PowerInfo::default(),
                buttons: Buttons::empty(),
                left_stick: None,
                right_stick: None,
                left_dir4: caps.has_left_stick.then_some(Direction4::Neutral),
                right_dir4: caps.has_right_stick.then_some(Direction4::Neutral),
                left_dir8: caps.has_left_stick.then_some(Direction8::Neutral),
                right_dir8: caps.has_right_stick.then_some(Direction8::Neutral),
                mouse: None,
                imu: None,
            },
            gestures: ButtonGestureEngine::new(config.gesture),
            chords: ChordEngine::new(config.chord_rules),
            left_stick,
            right_stick,
            mouse,
            imu,
            failsafe: FailsafeTracker::new(),
        }
    }

    /// Processes an incoming decoded input report at virtual timestamp `now_us`.
    pub fn process_report(&mut self, now_us: u64, report: &DecodedInputReport) -> Vec<InputEvent> {
        let mut events = Vec::new();
        self.snapshot.packet_counter = report.packet_counter;
        self.snapshot.power = report.power;
        self.snapshot.buttons = report.buttons;

        let (chord_events, suppressed_short) = self.chords.update(now_us, report.buttons);
        for ev in chord_events {
            events.push(InputEvent::ChordTriggered(ev));
        }

        for g in self
            .gestures
            .update(now_us, report.buttons, suppressed_short)
        {
            events.push(InputEvent::ButtonGesture(g));
        }

        if let (Some(proc), Some(raw)) = (self.left_stick.as_mut(), report.left_stick) {
            let out = proc.process(raw);
            self.snapshot.left_stick = Some(out.state);
            self.snapshot.left_dir4 = Some(proc.dir4());
            self.snapshot.left_dir8 = Some(proc.dir8());
            emit_stick_events(StickSide::Left, out, now_us, &mut events);
        }

        if let (Some(proc), Some(raw)) = (self.right_stick.as_mut(), report.right_stick) {
            let out = proc.process(raw);
            self.snapshot.right_stick = Some(out.state);
            self.snapshot.right_dir4 = Some(proc.dir4());
            self.snapshot.right_dir8 = Some(proc.dir8());
            emit_stick_events(StickSide::Right, out, now_us, &mut events);
        }

        if let (Some(proc), Some(raw_mouse)) = (self.mouse.as_mut(), report.mouse) {
            let out = proc.process(now_us, raw_mouse);
            self.snapshot.mouse = Some(out.state);
            if let Some(on_surface) = out.surface_changed {
                events.push(InputEvent::MouseSurfaceChanged {
                    on_surface,
                    timestamp_us: now_us,
                });
            }
            if let Some(moved) = out.moved {
                events.push(InputEvent::MouseMoved(moved));
            }
            if let Some(slider) = out.slider {
                events.push(InputEvent::MouseSlider(slider));
            }
        }

        if let (Some(proc), Some(raw_motion)) = (self.imu.as_mut(), report.motion) {
            let out = proc.process(now_us, raw_motion);
            self.snapshot.imu = Some(out.state);
            events.push(InputEvent::ImuUpdated(out.state));
            for gesture in out.gestures {
                events.push(InputEvent::ImuGesture(gesture));
            }
        }

        let left_active = self
            .snapshot
            .left_stick
            .is_some_and(|s| s.polar.magnitude > 0.0);
        let right_active = self
            .snapshot
            .right_stick
            .is_some_and(|s| s.polar.magnitude > 0.0);
        self.failsafe
            .observe(report.buttons, left_active, right_active);

        events
    }

    /// Sets the current IMU orientation as the zero reference for relative outputs.
    pub fn recenter_imu(&mut self) {
        if let Some(proc) = self.imu.as_mut() {
            proc.recenter();
            self.snapshot.imu = proc.state();
        }
    }

    /// Updates calibration bounds for the specified stick if supported by this controller.
    pub fn set_stick_calibration(
        &mut self,
        side: StickSide,
        calibration: StickCalibration,
    ) -> bool {
        let target = match side {
            StickSide::Left => self.left_stick.as_mut(),
            StickSide::Right => self.right_stick.as_mut(),
        };
        if let Some(proc) = target {
            proc.set_calibration(calibration);
            true
        } else {
            false
        }
    }

    /// Returns the active [`StickCalibration`] for `side`, if supported.
    #[must_use]
    pub fn stick_calibration(&self, side: StickSide) -> Option<StickCalibration> {
        match side {
            StickSide::Left => self.left_stick.as_ref().map(StickProcessor::calibration),
            StickSide::Right => self.right_stick.as_ref().map(StickProcessor::calibration),
        }
    }

    /// Updates pipeline configuration at runtime while preserving active input state,
    /// factory stick calibration (unless explicitly overridden), and learned IMU bias.
    pub fn update_config(&mut self, config: InputPipelineConfig) {
        self.gestures.update_config(config.gesture);
        self.chords.update_rules(config.chord_rules);
        if let Some(proc) = self.left_stick.as_mut() {
            proc.update_config(StickConfig {
                orientation: config.orientation,
                calibration: config.left_calibration,
                auto_calibrate_range: config.auto_calibrate_range,
                deadzone: config.deadzone,
                direction: config.direction,
                dial: config.dial,
            });
        }
        if let Some(proc) = self.right_stick.as_mut() {
            proc.update_config(StickConfig {
                orientation: config.orientation,
                calibration: config.right_calibration,
                auto_calibrate_range: config.auto_calibrate_range,
                deadzone: config.deadzone,
                direction: config.direction,
                dial: config.dial,
            });
        }
        if let Some(proc) = self.mouse.as_mut() {
            proc.update_config(config.mouse);
        }
        if let Some(proc) = self.imu.as_mut() {
            proc.update_config(config.imu);
        }
    }

    /// Advances idle gesture timers (long press, auto-repeat, double-tap expiration) at `now_us`.
    pub fn tick(&mut self, now_us: u64) -> Vec<InputEvent> {
        self.gestures
            .tick(now_us, self.snapshot.buttons)
            .into_iter()
            .map(InputEvent::ButtonGesture)
            .collect()
    }

    /// Flushes all active inputs safely upon disconnection or transport error.
    pub fn on_disconnect(&mut self, now_us: u64) -> Vec<InputEvent> {
        let mut events = Vec::new();
        let summary = self.failsafe.reset();
        self.chords.reset();

        for g in self.gestures.force_release_all(now_us) {
            events.push(InputEvent::ButtonGesture(g));
        }
        self.snapshot.buttons = Buttons::empty();

        if let Some(proc) = self.left_stick.as_mut() {
            let out = proc.reset_neutral();
            self.snapshot.left_stick = Some(out.state);
            self.snapshot.left_dir4 = Some(Direction4::Neutral);
            self.snapshot.left_dir8 = Some(Direction8::Neutral);
            emit_stick_events(StickSide::Left, out, now_us, &mut events);
        }

        if let Some(proc) = self.right_stick.as_mut() {
            let out = proc.reset_neutral();
            self.snapshot.right_stick = Some(out.state);
            self.snapshot.right_dir4 = Some(Direction4::Neutral);
            self.snapshot.right_dir8 = Some(Direction8::Neutral);
            emit_stick_events(StickSide::Right, out, now_us, &mut events);
        }

        if let Some(proc) = self.mouse.as_mut() {
            let (reset_state, was_on_surface) = proc.reset();
            self.snapshot.mouse = self.snapshot.mouse.map(|_| reset_state);
            if was_on_surface {
                events.push(InputEvent::MouseSurfaceChanged {
                    on_surface: false,
                    timestamp_us: now_us,
                });
            }
        }

        if let Some(proc) = self.imu.as_mut() {
            proc.reset();
            self.snapshot.imu = None;
        }

        if !summary.released_buttons.is_empty()
            || summary.left_stick_reset
            || summary.right_stick_reset
        {
            events.push(InputEvent::FailsafeReset {
                released_buttons: summary.released_buttons,
                timestamp_us: now_us,
            });
        }

        events
    }

    /// Returns the next virtual timestamp (`us`) when [`InputPipeline::tick`] should run.
    #[must_use]
    pub fn next_deadline_us(&self) -> Option<u64> {
        self.gestures.next_deadline_us()
    }

    /// Returns the latest processed [`InputSnapshot`].
    #[must_use]
    pub const fn snapshot(&self) -> &InputSnapshot {
        &self.snapshot
    }
}

fn emit_stick_events(
    side: StickSide,
    out: crate::stick::StickProcessOutput,
    now_us: u64,
    events: &mut Vec<InputEvent>,
) {
    if out.moved {
        events.push(InputEvent::StickMoved {
            side,
            state: out.state,
        });
    }
    if let Some((previous, current)) = out.dir4_change {
        events.push(InputEvent::StickDirection4Changed {
            side,
            previous,
            current,
        });
    }
    if let Some((previous, current)) = out.dir8_change {
        events.push(InputEvent::StickDirection8Changed {
            side,
            previous,
            current,
        });
    }
    if let Some(event) = out.dial {
        events.push(InputEvent::StickDial {
            event,
            timestamp_us: now_us,
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::chord::ChordMode;
    use crate::gesture::ButtonGestureKind;
    use crate::mouse::{MouseAxisLock, MouseSliderAxis};
    use joy2_protocol::{Button, ImuSampleRaw, MotionBlockRaw, MouseRaw, StickRaw};

    fn make_report(buttons: Buttons, left_stick: Option<StickRaw>) -> DecodedInputReport {
        DecodedInputReport {
            kind: DeviceKind::JoyCon2Left,
            report_id: 0x07,
            packet_counter: 1,
            power: PowerInfo::from_byte(0x0c),
            buttons,
            left_stick,
            right_stick: None,
            sensor_flags: 0x30,
            nfc_status: None,
            mouse: None,
            motion: None,
        }
    }

    #[test]
    fn disconnect_failsafe_releases_all_held_buttons_and_resets_stick() {
        let mut pipe = InputPipeline::new(DeviceKind::JoyCon2Left, InputPipelineConfig::default());

        let r1 = make_report(
            Buttons::ZL | Buttons::L,
            Some(StickRaw { x: 2048, y: 3350 }),
        );
        let evs = pipe.process_report(10_000, &r1);
        assert!(evs.iter().any(|e| matches!(
            e,
            InputEvent::StickDirection8Changed {
                current: Direction8::Up,
                ..
            }
        )));

        let reset_evs = pipe.on_disconnect(50_000);
        assert!(reset_evs.iter().any(|e| matches!(
            e,
            InputEvent::ButtonGesture(ButtonGestureEvent {
                button: Button::ZL,
                gesture: ButtonGestureKind::Released,
                ..
            })
        )));
        assert!(reset_evs.iter().any(|e| matches!(
            e,
            InputEvent::ButtonGesture(ButtonGestureEvent {
                button: Button::L,
                gesture: ButtonGestureKind::Released,
                ..
            })
        )));
        assert!(reset_evs.iter().any(|e| matches!(
            e,
            InputEvent::FailsafeReset {
                released_buttons,
                ..
            } if *released_buttons == (Buttons::ZL | Buttons::L)
        )));
        assert_eq!(pipe.snapshot().buttons, Buttons::empty());
        assert_eq!(pipe.snapshot().left_dir8, Some(Direction8::Neutral));
    }

    #[test]
    fn pipeline_handles_chord_and_idle_tick() {
        let cfg = InputPipelineConfig {
            chord_rules: vec![ChordRule {
                id: 1,
                modifiers: Buttons::ZL,
                trigger: Button::DpadUp,
                mode: ChordMode::DelayedOnRelease,
            }],
            ..Default::default()
        };
        let mut pipe = InputPipeline::new(DeviceKind::JoyCon2Left, cfg);

        let _ = pipe.process_report(0, &make_report(Buttons::ZL, None));
        let evs = pipe.process_report(100_000, &make_report(Buttons::ZL | Buttons::DPAD_UP, None));
        assert!(
            evs.iter()
                .any(|e| matches!(e, InputEvent::ChordTriggered(ChordEvent { rule_id: 1, .. })))
        );

        // Releasing both should NOT emit ShortPressed for ZL because it was consumed.
        let rel = pipe.process_report(150_000, &make_report(Buttons::empty(), None));
        assert!(!rel.iter().any(|e| matches!(
            e,
            InputEvent::ButtonGesture(ButtonGestureEvent {
                button: Button::ZL,
                gesture: ButtonGestureKind::ShortPressed,
                ..
            })
        )));
    }

    #[test]
    fn pipeline_processes_mouse_imu_and_resets_surface_on_disconnect() {
        let cfg = InputPipelineConfig {
            mouse: MouseConfig {
                axis_lock: MouseAxisLock::AutoDominant,
                auto_lock_threshold: 10.0,
                enable_slider: true,
                slider_step_units: 20.0,
                ..Default::default()
            },
            imu: ImuConfig {
                auto_calibrate_gyro_bias: false,
                ..Default::default()
            },
            ..Default::default()
        };
        let mut pipe = InputPipeline::new(DeviceKind::JoyCon2Right, cfg);

        let report = DecodedInputReport {
            kind: DeviceKind::JoyCon2Right,
            report_id: 0x08,
            packet_counter: 1,
            power: PowerInfo::from_byte(0x0c),
            buttons: Buttons::empty(),
            left_stick: None,
            right_stick: Some(StickRaw { x: 2048, y: 2048 }),
            sensor_flags: 0x38,
            nfc_status: Some(0),
            mouse: Some(MouseRaw {
                dx: 24,
                dy: 2,
                surface_quality: 0x20,
            }),
            motion: Some(MotionBlockRaw {
                timestamp_ms: 100,
                delta_ms: 29,
                format: 0x0F,
                flags: 3,
                gyro_integral: [0; 3],
                samples: [
                    ImuSampleRaw {
                        accel: [0, 0, 4096],
                        gyro: None,
                    },
                    ImuSampleRaw {
                        accel: [0, 0, 4096],
                        gyro: Some([0, 0, 3277]),
                    },
                    ImuSampleRaw {
                        accel: [0, 0, 4096],
                        gyro: Some([0, 0, 3277]),
                    },
                ],
            }),
        };

        let evs = pipe.process_report(29_000, &report);
        assert!(evs.iter().any(|e| matches!(
            e,
            InputEvent::MouseSurfaceChanged {
                on_surface: true,
                ..
            }
        )));
        assert!(evs.iter().any(|e| matches!(
            e,
            InputEvent::MouseSlider(s) if s.axis == MouseSliderAxis::Horizontal && s.steps == 1
        )));
        assert!(evs.iter().any(|e| matches!(e, InputEvent::ImuUpdated(_))));

        pipe.recenter_imu();
        let recentered = pipe.snapshot().imu.expect("imu snapshot present");
        assert!(recentered.euler.yaw_deg.abs() < 0.01);

        let disconnect_evs = pipe.on_disconnect(60_000);
        assert!(disconnect_evs.iter().any(|e| matches!(
            e,
            InputEvent::MouseSurfaceChanged {
                on_surface: false,
                ..
            }
        )));
        assert!(!pipe.snapshot().mouse.unwrap().on_surface);
        assert!(pipe.snapshot().imu.is_none());
    }

    #[test]
    fn applying_factory_stick_calibration_centers_idle_reading() {
        let mut pipe = InputPipeline::new(DeviceKind::JoyCon2Left, InputPipelineConfig::default());
        let factory = joy2_protocol::FactoryStickCalibration {
            center: StickRaw { x: 1958, y: 2127 },
            max_delta: StickRaw { x: 1278, y: 1215 },
            min_delta: StickRaw { x: 1160, y: 1216 },
        };

        assert!(pipe.set_stick_calibration(StickSide::Left, factory.into()));
        assert!(!pipe.set_stick_calibration(StickSide::Right, factory.into()));

        let cal = pipe.stick_calibration(StickSide::Left).unwrap();
        assert_eq!(cal.center_x, 1958);
        assert_eq!(cal.min_x, 798);
        assert_eq!(cal.max_x, 3236);

        let report = make_report(Buttons::empty(), Some(StickRaw { x: 1957, y: 2136 }));
        let _ = pipe.process_report(10_000, &report);
        let stick = pipe.snapshot().left_stick.unwrap();
        assert_eq!(stick.normalized.x, 0.0);
        assert_eq!(stick.normalized.y, 0.0);
        assert_eq!(pipe.snapshot().left_dir8, Some(Direction8::Neutral));
    }

    fn make_jc2r_motion(
        ts_ms: u16,
        delta_ms: u16,
        accel: [i16; 3],
        gyro: [i16; 3],
    ) -> MotionBlockRaw {
        MotionBlockRaw {
            timestamp_ms: ts_ms,
            delta_ms,
            format: 0x0F,
            flags: 3,
            gyro_integral: [0; 3],
            samples: [
                ImuSampleRaw { accel, gyro: None },
                ImuSampleRaw {
                    accel,
                    gyro: Some(gyro),
                },
                ImuSampleRaw {
                    accel,
                    gyro: Some(gyro),
                },
            ],
        }
    }

    fn make_jc2r_report(
        buttons: Buttons,
        mouse: Option<MouseRaw>,
        motion: Option<MotionBlockRaw>,
    ) -> DecodedInputReport {
        DecodedInputReport {
            kind: DeviceKind::JoyCon2Right,
            report_id: 0x08,
            packet_counter: 1,
            power: PowerInfo::from_byte(0x0c),
            buttons,
            left_stick: None,
            right_stick: Some(StickRaw { x: 2048, y: 2048 }),
            sensor_flags: 0x38,
            nfc_status: Some(0),
            mouse,
            motion,
        }
    }

    #[test]
    fn update_config_applies_orientation_deadzone_dial_gesture_chords_and_mouse_immediately() {
        let mut pipe = InputPipeline::new(DeviceKind::JoyCon2Left, InputPipelineConfig::default());

        // Initially Vertical: physical Left (700, 2048) maps to (-1.0, 0.0) / Direction8::Left.
        let _ = pipe.process_report(
            0,
            &make_report(Buttons::empty(), Some(StickRaw { x: 700, y: 2048 })),
        );
        let before = pipe.snapshot().left_stick.unwrap();
        assert!((before.normalized.x + 1.0).abs() < 1e-4);
        assert_eq!(pipe.snapshot().left_dir8, Some(Direction8::Left));

        // Anchor dial at rim Up (2048, 3400) before updating dial notch angle.
        let _ = pipe.process_report(
            10_000,
            &make_report(Buttons::empty(), Some(StickRaw { x: 2048, y: 3400 })),
        );

        // Apply updated orientation, deadzone, dial notch angle, gestures, chords, and mouse config.
        let updated = InputPipelineConfig {
            orientation: Orientation::Horizontal,
            gesture: GestureConfig {
                long_press_ms: 100,
                repeat_initial_delay_ms: 0,
                enable_double_tap: false,
                ..Default::default()
            },
            deadzone: DeadzoneConfig {
                inner_radial: 0.8,
                ..Default::default()
            },
            dial: DialConfig {
                min_magnitude: 0.5,
                notch_angle_rad: core::f32::consts::PI / 12.0, // 15 deg per notch
            },
            mouse: MouseConfig {
                sensitivity_x: 2.0,
                axis_lock: MouseAxisLock::Horizontal,
                enable_slider: true,
                slider_step_units: 10.0,
                ..Default::default()
            },
            chord_rules: vec![ChordRule {
                id: 99,
                modifiers: Buttons::ZL,
                trigger: Button::DpadUp,
                mode: ChordMode::DelayedOnRelease,
            }],
            ..Default::default()
        };
        pipe.update_config(updated);

        // Physical Left (700, 2048) now rotates 90 deg CW to Up in Horizontal grip.
        let _ = pipe.process_report(
            20_000,
            &make_report(Buttons::empty(), Some(StickRaw { x: 700, y: 2048 })),
        );
        let rotated = pipe.snapshot().left_stick.unwrap();
        assert!(rotated.normalized.x.abs() < 1e-4);
        assert!((rotated.normalized.y - 1.0).abs() < 1e-4);
        assert_eq!(pipe.snapshot().left_dir8, Some(Direction8::Up));

        // Mid deflection (2048, 2724 -> mag 0.5) is now suppressed by raised inner_radial = 0.8.
        let _ = pipe.process_report(
            30_000,
            &make_report(Buttons::empty(), Some(StickRaw { x: 2048, y: 2724 })),
        );
        assert_eq!(pipe.snapshot().left_stick.unwrap().polar.magnitude, 0.0);

        // Dial rotation: re-anchor at Horizontal Up -> (700, 2048) (90 deg), then rotate ~31 deg CW.
        // In Horizontal JC2L: x_h = norm.y, y_h = -norm.x; angle 59 deg => norm.y = 0.515, norm.x = -0.857.
        let _ = pipe.process_report(
            40_000,
            &make_report(Buttons::empty(), Some(StickRaw { x: 700, y: 2048 })),
        );
        let dial_evs = pipe.process_report(
            50_000,
            &make_report(Buttons::empty(), Some(StickRaw { x: 889, y: 2744 })),
        );
        assert!(dial_evs.iter().any(|e| matches!(
            e,
            InputEvent::StickDial { event, .. } if event.notch_steps == 2
        )));

        // New chord rule & gesture timing take effect immediately; repeat is disabled.
        let _ = pipe.process_report(60_000, &make_report(Buttons::ZL, None));
        let chord_evs =
            pipe.process_report(70_000, &make_report(Buttons::ZL | Buttons::DPAD_UP, None));
        assert!(
            chord_evs
                .iter()
                .any(|e| matches!(e, InputEvent::ChordTriggered(c) if c.rule_id == 99))
        );

        let tick_evs = pipe.tick(180_000);
        assert!(tick_evs.iter().any(|e| matches!(
            e,
            InputEvent::ButtonGesture(ButtonGestureEvent {
                button: Button::ZL,
                gesture: ButtonGestureKind::LongPressed,
                ..
            })
        )));
        assert!(!tick_evs.iter().any(|e| matches!(
            e,
            InputEvent::ButtonGesture(ButtonGestureEvent {
                gesture: ButtonGestureKind::Repeated { .. },
                ..
            })
        )));

        // Updated mouse config takes effect immediately (2x sensitivity, horizontal lock, 10-unit slider).
        let mut mouse_report = make_report(Buttons::empty(), None);
        mouse_report.mouse = Some(MouseRaw {
            dx: 10,
            dy: 5,
            surface_quality: 0x20,
        });
        let mouse_evs = pipe.process_report(190_000, &mouse_report);
        assert!(mouse_evs.iter().any(|e| matches!(
            e,
            InputEvent::MouseMoved(m) if (m.dx - 20.0).abs() < 1e-4 && m.dy == 0.0
        )));
        assert!(mouse_evs.iter().any(|e| matches!(
            e,
            InputEvent::MouseSlider(s) if s.axis == MouseSliderAxis::Horizontal && s.steps == 2
        )));
    }

    #[test]
    fn update_config_preserves_factory_calibration_unless_explicitly_overridden() {
        let mut pipe = InputPipeline::new(DeviceKind::JoyCon2Left, InputPipelineConfig::default());
        let factory = StickCalibration {
            center_x: 1958,
            center_y: 2127,
            min_x: 798,
            max_x: 3236,
            min_y: 911,
            max_y: 3342,
        };
        assert!(pipe.set_stick_calibration(StickSide::Left, factory));

        // Passing StickCalibration::default() preserves the applied factory calibration.
        pipe.update_config(InputPipelineConfig {
            orientation: Orientation::Horizontal,
            ..Default::default()
        });
        assert_eq!(pipe.stick_calibration(StickSide::Left), Some(factory));

        // Passing an explicit non-default calibration overrides it.
        let custom = StickCalibration {
            center_x: 2000,
            center_y: 2000,
            min_x: 800,
            max_x: 3200,
            min_y: 800,
            max_y: 3200,
        };
        pipe.update_config(InputPipelineConfig {
            left_calibration: custom,
            ..Default::default()
        });
        assert_eq!(pipe.stick_calibration(StickSide::Left), Some(custom));
    }

    #[test]
    fn update_config_preserves_learned_imu_bias_and_recenter_reference() {
        use crate::imu::{DEFAULT_GYRO_DPS_PER_LSB, ImuGestureKind, ImuTwistAxis};

        let mut pipe = InputPipeline::new(
            DeviceKind::JoyCon2Right,
            InputPipelineConfig {
                imu: ImuConfig {
                    bias_learning_rate: 0.2,
                    ..Default::default()
                },
                ..Default::default()
            },
        );

        // Learn a stationary +2.0/-2.0 dps gyro bias over 40 samples.
        let bias_raw = (2.0 / DEFAULT_GYRO_DPS_PER_LSB).round() as i16;
        for i in 0..40u64 {
            let motion =
                make_jc2r_motion(i as u16 * 25, 25, [0, 0, 4096], [bias_raw, -bias_raw, 0]);
            let _ = pipe.process_report(
                i * 25_000,
                &make_jc2r_report(Buttons::empty(), None, Some(motion)),
            );
        }
        let learned_bias = pipe.snapshot().imu.unwrap().gyro_bias_dps;
        assert!((learned_bias.x - 2.0).abs() < 0.15);
        assert!((learned_bias.y + 2.0).abs() < 0.15);

        // Rotate 45 deg in yaw (> stationary threshold so bias isn't overwritten), then recenter.
        let yaw_raw = (90.0 / DEFAULT_GYRO_DPS_PER_LSB).round() as i16;
        for i in 40..60u64 {
            let motion = make_jc2r_motion(i as u16 * 25, 25, [0, 0, 4096], [0, 0, yaw_raw]);
            let _ = pipe.process_report(
                i * 25_000,
                &make_jc2r_report(Buttons::empty(), None, Some(motion)),
            );
        }
        assert!(pipe.snapshot().imu.unwrap().euler.yaw_deg.abs() > 30.0);
        pipe.recenter_imu();
        assert!(pipe.snapshot().imu.unwrap().euler.yaw_deg.abs() < 0.01);

        // Update IMU config (enabling twist dial, disabling further bias learning).
        pipe.update_config(InputPipelineConfig {
            imu: ImuConfig {
                auto_calibrate_gyro_bias: false,
                enable_twist_dial: true,
                twist_axis: ImuTwistAxis::Roll,
                twist_step_deg: 10.0,
                ..Default::default()
            },
            ..Default::default()
        });

        // Verify learned gyro bias and recentered yaw reference survived update_config.
        let post_motion = make_jc2r_motion(1500, 25, [0, 0, 4096], [bias_raw, -bias_raw, 0]);
        let _ = pipe.process_report(
            60 * 25_000,
            &make_jc2r_report(Buttons::empty(), None, Some(post_motion)),
        );
        let imu = pipe.snapshot().imu.unwrap();
        assert!((imu.gyro_bias_dps.x - 2.0).abs() < 0.15);
        assert!(imu.gyro_dps.x.abs() < 0.15);
        assert!(imu.euler.yaw_deg.abs() < 0.5);

        // Verify the newly enabled twist dial fires immediately ((420 - 2.0 bias) * 0.025s = 10.45 deg -> 1 step).
        let roll_raw = (420.0 / DEFAULT_GYRO_DPS_PER_LSB).round() as i16;
        let twist_motion = make_jc2r_motion(1525, 25, [0, 0, 4096], [roll_raw, 0, 0]);
        let twist_evs = pipe.process_report(
            61 * 25_000,
            &make_jc2r_report(Buttons::empty(), None, Some(twist_motion)),
        );
        assert!(twist_evs.iter().any(|e| matches!(
            e,
            InputEvent::ImuGesture(ImuGestureEvent {
                kind: ImuGestureKind::TwistDial {
                    axis: ImuTwistAxis::Roll,
                    steps: 1,
                    ..
                },
                ..
            })
        )));
    }

    #[test]
    fn update_config_does_not_emit_duplicate_press_for_held_buttons() {
        let mut pipe = InputPipeline::new(DeviceKind::JoyCon2Left, InputPipelineConfig::default());

        let ev1 = pipe.process_report(0, &make_report(Buttons::ZL, None));
        assert!(ev1.iter().any(|e| matches!(
            e,
            InputEvent::ButtonGesture(ButtonGestureEvent {
                button: Button::ZL,
                gesture: ButtonGestureKind::Pressed,
                ..
            })
        )));

        pipe.update_config(InputPipelineConfig {
            gesture: GestureConfig {
                debounce_ms: 0,
                long_press_ms: 200,
                repeat_initial_delay_ms: 0,
                ..Default::default()
            },
            ..Default::default()
        });

        let ev2 = pipe.process_report(20_000, &make_report(Buttons::ZL, None));
        assert!(!ev2.iter().any(|e| matches!(
            e,
            InputEvent::ButtonGesture(ButtonGestureEvent {
                button: Button::ZL,
                gesture: ButtonGestureKind::Pressed,
                ..
            })
        )));

        let ev3 = pipe.process_report(40_000, &make_report(Buttons::empty(), None));
        assert!(ev3.iter().any(|e| matches!(
            e,
            InputEvent::ButtonGesture(ButtonGestureEvent {
                button: Button::ZL,
                gesture: ButtonGestureKind::Released,
                ..
            })
        )));
    }
}
