//! Optical mouse sensor processing: lift gate, sensitivity scaling, axis lock, and 1D sliders.

use joy2_protocol::{DEFAULT_MOUSE_LIFT_THRESHOLD, MouseRaw};

/// Axis lock mode applied to optical mouse deltas (ideal for 1D sliders or straight strokes).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum MouseAxisLock {
    /// Pass through both horizontal and vertical motion freely.
    #[default]
    None,
    /// Suppress vertical motion and lock output to the horizontal axis.
    Horizontal,
    /// Suppress horizontal motion and lock output to the vertical axis.
    Vertical,
    /// Automatically lock to whichever axis reaches [`MouseConfig::auto_lock_threshold`] first until lifted.
    AutoDominant,
}

/// Primary axis reported for a 1D [`MouseSliderEvent`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum MouseSliderAxis {
    Horizontal,
    Vertical,
}

/// Configuration for [`MouseProcessor`].
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct MouseConfig {
    pub sensitivity_x: f32,
    pub sensitivity_y: f32,
    pub invert_x: bool,
    pub invert_y: bool,
    pub deadzone_raw: i16,
    /// Minimum threshold considered lifted (`surface_quality < threshold` means on surface).
    pub lift_surface_threshold: u8,
    /// Suppress movement deltas while [`MouseState::on_surface`] is `false`.
    pub require_surface_contact: bool,
    pub axis_lock: MouseAxisLock,
    pub auto_lock_threshold: f32,
    /// Emit discrete/continuous [`MouseSliderEvent`] updates when sliding.
    pub enable_slider: bool,
    pub slider_step_units: f32,
    /// Exponential moving average smoothing factor in `(0.0, 1.0]` (`1.0` disables smoothing).
    pub smoothing_alpha: f32,
}

impl Default for MouseConfig {
    fn default() -> Self {
        Self {
            sensitivity_x: 1.0,
            sensitivity_y: 1.0,
            invert_x: false,
            invert_y: false,
            deadzone_raw: 0,
            lift_surface_threshold: DEFAULT_MOUSE_LIFT_THRESHOLD,
            require_surface_contact: true,
            axis_lock: MouseAxisLock::None,
            auto_lock_threshold: 16.0,
            enable_slider: false,
            slider_step_units: 24.0,
            smoothing_alpha: 1.0,
        }
    }
}

/// Latest processed optical mouse state stored inside [`InputSnapshot`](crate::InputSnapshot).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct MouseState {
    pub raw: MouseRaw,
    pub on_surface: bool,
    pub dx: f32,
    pub dy: f32,
    pub locked_axis: Option<MouseSliderAxis>,
}

/// Processed relative optical mouse movement event.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct MouseEvent {
    pub dx: f32,
    pub dy: f32,
    pub raw_dx: i16,
    pub raw_dy: i16,
    pub surface_quality: u8,
    pub on_surface: bool,
    pub timestamp_us: u64,
}

/// 1D slider update derived from sliding a Joy-Con 2 (e.g. brush size or zoom control).
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct MouseSliderEvent {
    pub axis: MouseSliderAxis,
    pub delta: f32,
    pub steps: i32,
    pub timestamp_us: u64,
}

/// Result returned by [`MouseProcessor::process`].
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct MouseProcessOutput {
    pub state: MouseState,
    pub surface_changed: Option<bool>,
    pub moved: Option<MouseEvent>,
    pub slider: Option<MouseSliderEvent>,
}

/// Stateful optical mouse processor tracking surface contact, axis locking, and 1D slider notches.
#[derive(Debug, Clone)]
pub struct MouseProcessor {
    config: MouseConfig,
    was_on_surface: bool,
    state: MouseState,
    auto_locked_axis: Option<MouseSliderAxis>,
    auto_accum_x: f32,
    auto_accum_y: f32,
    smooth_dx: f32,
    smooth_dy: f32,
    slider_remainder: f32,
}

impl MouseProcessor {
    #[must_use]
    pub fn new(config: MouseConfig) -> Self {
        Self {
            config,
            was_on_surface: false,
            state: MouseState::default(),
            auto_locked_axis: None,
            auto_accum_x: 0.0,
            auto_accum_y: 0.0,
            smooth_dx: 0.0,
            smooth_dy: 0.0,
            slider_remainder: 0.0,
        }
    }

    /// Updates optical mouse processing configuration while preserving surface contact state.
    pub fn update_config(&mut self, config: MouseConfig) {
        if config.axis_lock != self.config.axis_lock {
            self.auto_locked_axis = None;
            self.auto_accum_x = 0.0;
            self.auto_accum_y = 0.0;
        }
        if config.slider_step_units.to_bits() != self.config.slider_step_units.to_bits()
            || !config.enable_slider
        {
            self.slider_remainder = 0.0;
        }
        self.config = config;
    }

    /// Returns whether the sensor was in surface contact on the most recent update.
    #[must_use]
    pub const fn on_surface(&self) -> bool {
        self.was_on_surface
    }

    /// Processes a raw optical mouse report sample at virtual timestamp `now_us`.
    pub fn process(&mut self, now_us: u64, raw: MouseRaw) -> MouseProcessOutput {
        let on_surface = raw.surface_quality < self.config.lift_surface_threshold;
        let surface_changed = (on_surface != self.was_on_surface).then_some(on_surface);

        if !on_surface {
            self.auto_locked_axis = None;
            self.auto_accum_x = 0.0;
            self.auto_accum_y = 0.0;
            self.smooth_dx = 0.0;
            self.smooth_dy = 0.0;
            self.slider_remainder = 0.0;
        }

        let dz = self.config.deadzone_raw.max(0) as u16;
        let rx = if raw.dx.unsigned_abs() <= dz {
            0.0
        } else {
            raw.dx as f32
        };
        let ry = if raw.dy.unsigned_abs() <= dz {
            0.0
        } else {
            raw.dy as f32
        };

        let active_motion = on_surface || !self.config.require_surface_contact;
        let (mut dx, mut dy, locked_axis) = if active_motion {
            let mut sx =
                rx * self.config.sensitivity_x * if self.config.invert_x { -1.0 } else { 1.0 };
            let mut sy =
                ry * self.config.sensitivity_y * if self.config.invert_y { -1.0 } else { 1.0 };

            let alpha = self.config.smoothing_alpha.clamp(0.01, 1.0);
            if alpha < 1.0 {
                self.smooth_dx = self.smooth_dx * (1.0 - alpha) + sx * alpha;
                self.smooth_dy = self.smooth_dy * (1.0 - alpha) + sy * alpha;
                if sx == 0.0 && self.smooth_dx.abs() < 0.05 {
                    self.smooth_dx = 0.0;
                }
                if sy == 0.0 && self.smooth_dy.abs() < 0.05 {
                    self.smooth_dy = 0.0;
                }
                sx = self.smooth_dx;
                sy = self.smooth_dy;
            } else {
                self.smooth_dx = sx;
                self.smooth_dy = sy;
            }

            let locked = match self.config.axis_lock {
                MouseAxisLock::None => None,
                MouseAxisLock::Horizontal => {
                    sy = 0.0;
                    Some(MouseSliderAxis::Horizontal)
                }
                MouseAxisLock::Vertical => {
                    sx = 0.0;
                    Some(MouseSliderAxis::Vertical)
                }
                MouseAxisLock::AutoDominant => {
                    if self.auto_locked_axis.is_none() {
                        self.auto_accum_x += sx.abs();
                        self.auto_accum_y += sy.abs();
                        let thr = self.config.auto_lock_threshold.max(0.0);
                        if self.auto_accum_x >= thr || self.auto_accum_y >= thr {
                            let axis = if self.auto_accum_x >= self.auto_accum_y {
                                MouseSliderAxis::Horizontal
                            } else {
                                MouseSliderAxis::Vertical
                            };
                            self.auto_locked_axis = Some(axis);
                        }
                    }
                    match self.auto_locked_axis {
                        Some(MouseSliderAxis::Horizontal) => {
                            sy = 0.0;
                            Some(MouseSliderAxis::Horizontal)
                        }
                        Some(MouseSliderAxis::Vertical) => {
                            sx = 0.0;
                            Some(MouseSliderAxis::Vertical)
                        }
                        None => None,
                    }
                }
            };
            (sx, sy, locked)
        } else {
            self.smooth_dx = 0.0;
            self.smooth_dy = 0.0;
            (0.0, 0.0, None)
        };

        // Normalize -0.0 cleanly to 0.0 for predictable float assertions and display.
        if dx == 0.0 {
            dx = 0.0;
        }
        if dy == 0.0 {
            dy = 0.0;
        }

        let moved = (dx != 0.0 || dy != 0.0).then_some(MouseEvent {
            dx,
            dy,
            raw_dx: raw.dx,
            raw_dy: raw.dy,
            surface_quality: raw.surface_quality,
            on_surface,
            timestamp_us: now_us,
        });

        let slider = if self.config.enable_slider && active_motion {
            let (axis, delta) = match locked_axis {
                Some(MouseSliderAxis::Horizontal) => (MouseSliderAxis::Horizontal, dx),
                Some(MouseSliderAxis::Vertical) => (MouseSliderAxis::Vertical, dy),
                None => {
                    if dx.abs() >= dy.abs() {
                        (MouseSliderAxis::Horizontal, dx)
                    } else {
                        (MouseSliderAxis::Vertical, dy)
                    }
                }
            };
            if delta != 0.0 {
                let step = self.config.slider_step_units.max(1.0);
                self.slider_remainder += delta;
                let steps = (self.slider_remainder / step).trunc() as i32;
                self.slider_remainder -= (steps as f32) * step;
                Some(MouseSliderEvent {
                    axis,
                    delta,
                    steps,
                    timestamp_us: now_us,
                })
            } else {
                None
            }
        } else {
            None
        };

        self.was_on_surface = on_surface;
        self.state = MouseState {
            raw,
            on_surface,
            dx,
            dy,
            locked_axis,
        };

        MouseProcessOutput {
            state: self.state,
            surface_changed,
            moved,
            slider,
        }
    }

    /// Resets transient surface/lock state on disconnect; returns `(reset_state, was_on_surface)`.
    pub fn reset(&mut self) -> (MouseState, bool) {
        let prev_surface = self.was_on_surface;
        self.was_on_surface = false;
        self.auto_locked_axis = None;
        self.auto_accum_x = 0.0;
        self.auto_accum_y = 0.0;
        self.smooth_dx = 0.0;
        self.smooth_dy = 0.0;
        self.slider_remainder = 0.0;
        self.state = MouseState::default();
        (self.state, prev_surface)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use joy2_protocol::MOUSE_SURFACE_LIFTED;

    fn sample(dx: i16, dy: i16, quality: u8) -> MouseRaw {
        MouseRaw {
            dx,
            dy,
            surface_quality: quality,
        }
    }

    #[test]
    fn lift_gate_blocks_motion_and_tracks_surface_transitions() {
        let mut proc = MouseProcessor::new(MouseConfig::default());

        // Lifted initially (0xFF and hovering 0xCA >= 0x60) -> motion gated.
        let out0 = proc.process(1_000, sample(15, -10, MOUSE_SURFACE_LIFTED));
        assert!(!out0.state.on_surface);
        assert_eq!(out0.surface_changed, None);
        assert!(out0.moved.is_none());

        // Hover values (e.g. near-hand 0x4d / 0x5e / 0xca >= 0x40) remain gated as lifted.
        for hover in [0x4D, 0x5E, 0xCA] {
            let out_hover = proc.process(1_500, sample(5, 5, hover));
            assert!(!out_hover.state.on_surface);
            assert_eq!(out_hover.surface_changed, None);
            assert!(out_hover.moved.is_none());
        }

        // Touches desk (< 0x40) -> surface_changed = Some(true), movement emitted.
        let out1 = proc.process(2_000, sample(15, -10, 0x20));
        assert!(out1.state.on_surface);
        assert_eq!(out1.surface_changed, Some(true));
        let ev = out1.moved.expect("movement while on surface");
        assert_eq!(ev.dx, 15.0);
        assert_eq!(ev.dy, -10.0);

        // Lifted into hover zone -> surface_changed = Some(false), movement gated.
        let out2 = proc.process(3_000, sample(50, 50, 0xCA));
        assert!(!out2.state.on_surface);
        assert_eq!(out2.surface_changed, Some(false));
        assert!(out2.moved.is_none());
    }

    #[test]
    fn axis_lock_modes_constrain_movement() {
        let mut h = MouseProcessor::new(MouseConfig {
            axis_lock: MouseAxisLock::Horizontal,
            ..Default::default()
        });
        let out_h = h.process(1_000, sample(12, 99, 0x20));
        assert_eq!(out_h.state.locked_axis, Some(MouseSliderAxis::Horizontal));
        assert_eq!(out_h.state.dx, 12.0);
        assert_eq!(out_h.state.dy, 0.0);

        let mut v = MouseProcessor::new(MouseConfig {
            axis_lock: MouseAxisLock::Vertical,
            ..Default::default()
        });
        let out_v = v.process(1_000, sample(99, -18, 0x20));
        assert_eq!(out_v.state.locked_axis, Some(MouseSliderAxis::Vertical));
        assert_eq!(out_v.state.dx, 0.0);
        assert_eq!(out_v.state.dy, -18.0);
    }

    #[test]
    fn auto_dominant_lock_sticks_until_lift_and_resets_slider() {
        let mut proc = MouseProcessor::new(MouseConfig {
            axis_lock: MouseAxisLock::AutoDominant,
            auto_lock_threshold: 10.0,
            enable_slider: true,
            slider_step_units: 20.0,
            ..Default::default()
        });

        // Initial horizontal push establishes Horizontal lock and accumulates 15/20 slider units.
        let out1 = proc.process(1_000, sample(15, 3, 0x30));
        assert_eq!(out1.state.locked_axis, Some(MouseSliderAxis::Horizontal));
        assert_eq!(out1.state.dy, 0.0);
        let s1 = out1.slider.expect("slider event");
        assert_eq!(s1.axis, MouseSliderAxis::Horizontal);
        assert_eq!(s1.steps, 0);

        // Subsequent vertical wobble is suppressed; +15 reaches 30 -> emits +1 step (rem 10).
        let out2 = proc.process(2_000, sample(15, 80, 0x30));
        assert_eq!(out2.state.locked_axis, Some(MouseSliderAxis::Horizontal));
        assert_eq!(out2.state.dy, 0.0);
        assert_eq!(out2.slider.unwrap().steps, 1);

        // Lift resets lock and remainder.
        let out3 = proc.process(3_000, sample(0, 0, MOUSE_SURFACE_LIFTED));
        assert_eq!(out3.surface_changed, Some(false));
        assert_eq!(out3.state.locked_axis, None);

        // Placing back down with vertical push switches lock to Vertical.
        let out4 = proc.process(4_000, sample(2, -25, 0x30));
        assert_eq!(out4.state.locked_axis, Some(MouseSliderAxis::Vertical));
        assert_eq!(out4.state.dx, 0.0);
        let s4 = out4.slider.unwrap();
        assert_eq!(s4.axis, MouseSliderAxis::Vertical);
        assert_eq!(s4.steps, -1);
    }

    #[test]
    fn ema_smoothing_dampens_spikes_and_resets_on_lift() {
        let mut proc = MouseProcessor::new(MouseConfig {
            smoothing_alpha: 0.5,
            ..Default::default()
        });

        // Step 1: 0 * 0.5 + 20 * 0.5 = 10.0
        let out1 = proc.process(1_000, sample(20, 0, 0x20));
        assert_eq!(out1.state.dx, 10.0);
        assert_eq!(out1.state.dy, 0.0);

        // Step 2: 10 * 0.5 + 20 * 0.5 = 15.0
        let out2 = proc.process(2_000, sample(20, 0, 0x20));
        assert_eq!(out2.state.dx, 15.0);

        // Repeated zeroes decay below 0.05 cutoff and snap to exactly 0.0.
        let mut settled = out2;
        for step in 0..16 {
            settled = proc.process((step + 3) * 1_000, sample(0, 0, 0x20));
        }
        assert_eq!(settled.state.dx, 0.0);
        assert!(settled.moved.is_none());

        // Accumulate state, lift off surface, and confirm next touchdown starts fresh from 0 -> 10.0.
        let out3 = proc.process(20_000, sample(20, 0, 0x20));
        assert_eq!(out3.state.dx, 10.0);
        let _ = proc.process(21_000, sample(0, 0, MOUSE_SURFACE_LIFTED));
        let out4 = proc.process(22_000, sample(20, 0, 0x20));
        assert_eq!(out4.state.dx, 10.0);
    }
}
