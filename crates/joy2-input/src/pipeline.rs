//! Unified virtual-clock input pipeline integrating protocol reports, sticks, gestures, chords, and failsafe.

use crate::chord::{ChordEngine, ChordEvent, ChordRule};
use crate::failsafe::FailsafeTracker;
use crate::gesture::{ButtonGestureEngine, ButtonGestureEvent, GestureConfig};
use crate::stick::{
    DeadzoneConfig, DialConfig, DialEvent, Direction4, Direction8, DirectionConfig,
    StickCalibration, StickConfig, StickProcessor, StickState,
};
use joy2_protocol::{
    Buttons, DecodedInputReport, DeviceKind, Orientation, PowerInfo, StickSide,
};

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
            },
            gestures: ButtonGestureEngine::new(config.gesture),
            chords: ChordEngine::new(config.chord_rules),
            left_stick,
            right_stick,
            failsafe: FailsafeTracker::new(),
        }
    }

    /// Processes an incoming decoded input report at virtual timestamp `now_us`.
    pub fn process_report(
        &mut self,
        now_us: u64,
        report: &DecodedInputReport,
    ) -> Vec<InputEvent> {
        let mut events = Vec::new();
        self.snapshot.packet_counter = report.packet_counter;
        self.snapshot.power = report.power;
        self.snapshot.buttons = report.buttons;

        let (chord_events, suppressed_short) = self.chords.update(now_us, report.buttons);
        for ev in chord_events {
            events.push(InputEvent::ChordTriggered(ev));
        }

        for g in self.gestures.update(now_us, report.buttons, suppressed_short) {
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
    use joy2_protocol::{Button, StickRaw};

    fn make_report(buttons: Buttons, left_stick: Option<StickRaw>) -> DecodedInputReport {
        DecodedInputReport {
            kind: DeviceKind::JoyCon2Left,
            report_id: 0x07,
            packet_counter: 1,
            power: PowerInfo::from_byte(0x0c),
            buttons,
            left_stick,
            right_stick: None,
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
        assert!(evs.iter().any(|e| matches!(
            e,
            InputEvent::ChordTriggered(ChordEvent { rule_id: 1, .. })
        )));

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
}
