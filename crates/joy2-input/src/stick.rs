//! Analog stick calibration, orientation rotation, deadzones, directional hysteresis, and dial detection.

use core::f32::consts::{PI, TAU};
use joy2_protocol::{DeviceKind, FactoryStickCalibration, Orientation, StickRaw, StickSide};

/// Normalized analog stick coordinates in `[-1.0, 1.0]`.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct StickNormalized {
    pub x: f32,
    pub y: f32,
}

/// Polar coordinates computed from a normalized stick vector.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct StickPolar {
    /// Angle in radians (`-PI..=PI`, `0` = Right, `+PI/2` = Up).
    pub angle_rad: f32,
    /// Magnitude in `[0.0, 1.0]`.
    pub magnitude: f32,
}

/// Processed analog stick snapshot combining raw, normalized, and polar representations.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct StickState {
    pub raw: StickRaw,
    pub normalized: StickNormalized,
    pub polar: StickPolar,
}

/// Discrete 4-way directional state derived from an analog stick.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum Direction4 {
    #[default]
    Neutral,
    Up,
    Down,
    Left,
    Right,
}

/// Discrete 8-way directional state derived from an analog stick.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum Direction8 {
    #[default]
    Neutral,
    Up,
    UpRight,
    Right,
    DownRight,
    Down,
    DownLeft,
    Left,
    UpLeft,
}

/// Per-stick center and min/max calibration range for 12-bit raw coordinates.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct StickCalibration {
    pub center_x: u16,
    pub center_y: u16,
    pub min_x: u16,
    pub max_x: u16,
    pub min_y: u16,
    pub max_y: u16,
}

impl Default for StickCalibration {
    fn default() -> Self {
        Self {
            center_x: 2048,
            center_y: 2048,
            min_x: 700,
            max_x: 3400,
            min_y: 700,
            max_y: 3400,
        }
    }
}

impl StickCalibration {
    /// Creates calibration centered at `center` with symmetric initial travel `span`.
    #[must_use]
    pub const fn from_center(center: StickRaw, span: u16) -> Self {
        Self {
            center_x: center.x,
            center_y: center.y,
            min_x: center.x.saturating_sub(span),
            max_x: if center.x + span > 4095 {
                4095
            } else {
                center.x + span
            },
            min_y: center.y.saturating_sub(span),
            max_y: if center.y + span > 4095 {
                4095
            } else {
                center.y + span
            },
        }
    }

    /// Expands calibrated min/max bounds using an observed raw sample.
    pub fn observe_raw(&mut self, raw: StickRaw) {
        self.min_x = self.min_x.min(raw.x);
        self.max_x = self.max_x.max(raw.x.min(4095));
        self.min_y = self.min_y.min(raw.y);
        self.max_y = self.max_y.max(raw.y.min(4095));
    }

    /// Converts 12-bit raw stick coordinates to normalized `[-1.0, 1.0]` space.
    #[must_use]
    pub fn normalize(&self, raw: StickRaw) -> StickNormalized {
        let x = normalize_axis(raw.x, self.center_x, self.min_x, self.max_x);
        let y = normalize_axis(raw.y, self.center_y, self.min_y, self.max_y);
        StickNormalized { x, y }
    }
}

impl From<FactoryStickCalibration> for StickCalibration {
    fn from(cal: FactoryStickCalibration) -> Self {
        Self {
            center_x: cal.center.x,
            center_y: cal.center.y,
            min_x: cal.min_x(),
            max_x: cal.max_x(),
            min_y: cal.min_y(),
            max_y: cal.max_y(),
        }
    }
}

fn normalize_axis(val: u16, center: u16, min: u16, max: u16) -> f32 {
    if val >= center {
        let span = max.saturating_sub(center).max(1) as f32;
        ((val - center) as f32 / span).clamp(0.0, 1.0)
    } else {
        let span = center.saturating_sub(min).max(1) as f32;
        (-((center - val) as f32 / span)).clamp(-1.0, 0.0)
    }
}

/// Rotates normalized stick axes according to physical [`Orientation`] and [`DeviceKind`].
#[must_use]
pub fn apply_orientation(
    norm: StickNormalized,
    kind: DeviceKind,
    orientation: Orientation,
) -> StickNormalized {
    match orientation {
        Orientation::Vertical => norm,
        Orientation::Horizontal => match kind {
            // Left Joy-Con rotated 90 deg counter-clockwise into horizontal grip has
            // vertical-up (+Y) pointing Right (+X) and vertical-right (+X) pointing Down (-Y).
            // Wait: holding Left Joy-Con horizontally (SL/SR on top, stick on left) rotates
            // the vertical unit 90 deg CW: vertical +Y becomes horizontal +X? Let's trace:
            // Vertical JC(L): buttons/stick facing user, rail on right.
            // Rotate 90 deg CW so rail (SL/SR) is on TOP: vertical UP (+Y) now points RIGHT (+X),
            // and vertical RIGHT (+X) now points DOWN (-Y) -> Wait: horizontal UP is vertical LEFT (-X)!
            // Let's verify: (x_h, y_h) = (y_v, -x_v) gives:
            //   push horizontal UP => push vertical LEFT (-X) => y_h = -(-1) = +1!
            //   push horizontal RIGHT => push vertical UP (+Y) => x_h = +1!
            // Now check Right Joy-Con rotated 90 deg CCW so rail (SL/SR) is on TOP:
            //   push horizontal UP => push vertical RIGHT (+X) => y_h = +x_v!
            //   push horizontal RIGHT => push vertical DOWN (-Y) => x_h = -y_v!
            DeviceKind::JoyCon2Left => StickNormalized {
                x: norm.y,
                y: -norm.x,
            },
            DeviceKind::JoyCon2Right => StickNormalized {
                x: -norm.y,
                y: norm.x,
            },
            // ProController2, Unknown, or future models stay unrotated.
            _ => norm,
        },
    }
}

/// Radial/axial deadzone and response curve configuration.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct DeadzoneConfig {
    pub inner_radial: f32,
    pub outer_radial: f32,
    pub axial_x: f32,
    pub axial_y: f32,
    pub response_exponent: f32,
}

impl Default for DeadzoneConfig {
    fn default() -> Self {
        Self {
            inner_radial: 0.12,
            outer_radial: 0.98,
            axial_x: 0.0,
            axial_y: 0.0,
            response_exponent: 1.0,
        }
    }
}

impl DeadzoneConfig {
    /// Applies axial and radial deadzones plus power response curve.
    #[must_use]
    pub fn apply(&self, norm: StickNormalized) -> (StickNormalized, StickPolar) {
        let ax = apply_axial(norm.x, self.axial_x);
        let ay = apply_axial(norm.y, self.axial_y);

        let r = ax.hypot(ay);
        if r <= self.inner_radial || r <= 1e-6 {
            return (
                StickNormalized { x: 0.0, y: 0.0 },
                StickPolar {
                    angle_rad: 0.0,
                    magnitude: 0.0,
                },
            );
        }

        let span = (self.outer_radial - self.inner_radial).max(1e-5);
        let linear = ((r - self.inner_radial) / span).clamp(0.0, 1.0);
        let curved = linear
            .powf(self.response_exponent.max(0.01))
            .clamp(0.0, 1.0);
        let scale = curved / r;

        let out_norm = StickNormalized {
            x: (ax * scale).clamp(-1.0, 1.0),
            y: (ay * scale).clamp(-1.0, 1.0),
        };
        let out_polar = StickPolar {
            angle_rad: ay.atan2(ax),
            magnitude: curved,
        };
        (out_norm, out_polar)
    }
}

fn apply_axial(val: f32, deadzone: f32) -> f32 {
    let dz = deadzone.clamp(0.0, 0.95);
    let abs = val.abs();
    if abs <= dz {
        0.0
    } else {
        ((abs - dz) / (1.0 - dz)).clamp(0.0, 1.0) * val.signum()
    }
}

/// Hysteresis thresholds for discrete 4-way and 8-way direction conversion.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct DirectionConfig {
    /// Magnitude required to leave `Neutral`.
    pub enter_threshold: f32,
    /// Magnitude below which direction returns to `Neutral`.
    pub exit_threshold: f32,
    /// Extra angular margin (radians) favoring the current non-neutral sector.
    pub angle_hysteresis_rad: f32,
}

impl Default for DirectionConfig {
    fn default() -> Self {
        Self {
            enter_threshold: 0.50,
            exit_threshold: 0.35,
            angle_hysteresis_rad: 5.0_f32.to_radians(),
        }
    }
}

impl DirectionConfig {
    /// Updates a [`Direction4`] state with radial and angular hysteresis.
    #[must_use]
    pub fn update_dir4(&self, current: Direction4, polar: StickPolar) -> Direction4 {
        let active = match current {
            Direction4::Neutral => polar.magnitude >= self.enter_threshold,
            _ => polar.magnitude >= self.exit_threshold,
        };
        if !active {
            return Direction4::Neutral;
        }

        let current_idx = match current {
            Direction4::Neutral => None,
            Direction4::Right => Some(0),
            Direction4::Up => Some(1),
            Direction4::Left => Some(2),
            Direction4::Down => Some(3),
        };
        match classify_sector(polar.angle_rad, current_idx, 4, self.angle_hysteresis_rad) {
            0 => Direction4::Right,
            1 => Direction4::Up,
            2 => Direction4::Left,
            _ => Direction4::Down,
        }
    }

    /// Updates a [`Direction8`] state with radial and angular hysteresis.
    #[must_use]
    pub fn update_dir8(&self, current: Direction8, polar: StickPolar) -> Direction8 {
        let active = match current {
            Direction8::Neutral => polar.magnitude >= self.enter_threshold,
            _ => polar.magnitude >= self.exit_threshold,
        };
        if !active {
            return Direction8::Neutral;
        }

        let current_idx = match current {
            Direction8::Neutral => None,
            Direction8::Right => Some(0),
            Direction8::UpRight => Some(1),
            Direction8::Up => Some(2),
            Direction8::UpLeft => Some(3),
            Direction8::Left => Some(4),
            Direction8::DownLeft => Some(5),
            Direction8::Down => Some(6),
            Direction8::DownRight => Some(7),
        };
        match classify_sector(polar.angle_rad, current_idx, 8, self.angle_hysteresis_rad) {
            0 => Direction8::Right,
            1 => Direction8::UpRight,
            2 => Direction8::Up,
            3 => Direction8::UpLeft,
            4 => Direction8::Left,
            5 => Direction8::DownLeft,
            6 => Direction8::Down,
            _ => Direction8::DownRight,
        }
    }
}

fn classify_sector(
    angle_rad: f32,
    current_idx: Option<usize>,
    n_sectors: usize,
    hysteresis_rad: f32,
) -> usize {
    let step = TAU / (n_sectors as f32);
    let half_step = step * 0.5;

    if let Some(curr) = current_idx {
        let center = (curr as f32) * step;
        if wrap_pi(angle_rad - center).abs() <= half_step + hysteresis_rad {
            return curr;
        }
    }

    let mut best_idx = 0;
    let mut best_dist = f32::MAX;
    for idx in 0..n_sectors {
        let center = (idx as f32) * step;
        let dist = wrap_pi(angle_rad - center).abs();
        if dist < best_dist {
            best_dist = dist;
            best_idx = idx;
        }
    }
    best_idx
}

/// Configuration for circumferential stick dial rotation detection.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct DialConfig {
    /// Minimum stick magnitude required to track rotation.
    pub min_magnitude: f32,
    /// Angle step (radians) per discrete dial notch (`+1` / `-1`).
    pub notch_angle_rad: f32,
}

impl Default for DialConfig {
    fn default() -> Self {
        Self {
            min_magnitude: 0.65,
            notch_angle_rad: PI / 6.0, // 30 degrees per notch
        }
    }
}

/// Dial rotation event emitted when rotating an analog stick around its rim.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct DialEvent {
    pub stick: StickSide,
    /// Continuous rotation delta in radians (clockwise positive, counter-clockwise negative).
    pub delta_rad: f32,
    /// Discrete notch steps crossed during this update (`+1` clockwise, `-1` counter-clockwise).
    pub notch_steps: i32,
}

/// Tracks circumferential stick angle changes and converts them into [`DialEvent`]s.
#[derive(Debug, Clone)]
pub struct DialDetector {
    side: StickSide,
    config: DialConfig,
    last_angle: Option<f32>,
    accumulated_rad: f32,
}

impl DialDetector {
    #[must_use]
    pub fn new(side: StickSide, config: DialConfig) -> Self {
        Self {
            side,
            config,
            last_angle: None,
            accumulated_rad: 0.0,
        }
    }

    /// Updates dial detection configuration while clearing partial notch accumulation.
    pub fn update_config(&mut self, config: DialConfig) {
        self.config = config;
        self.accumulated_rad = 0.0;
    }

    /// Resets rotation tracking (used on neutral return or disconnect failsafe).
    pub fn reset(&mut self) {
        self.last_angle = None;
        self.accumulated_rad = 0.0;
    }

    /// Processes a stick polar sample and returns a [`DialEvent`] when rotation occurred.
    pub fn update(&mut self, polar: StickPolar) -> Option<DialEvent> {
        if polar.magnitude < self.config.min_magnitude {
            self.reset();
            return None;
        }

        let Some(prev) = self.last_angle else {
            self.last_angle = Some(polar.angle_rad);
            return None;
        };

        // Math angle increases CCW; negate so clockwise motion is positive.
        let delta_rad = -wrap_pi(polar.angle_rad - prev);
        self.last_angle = Some(polar.angle_rad);

        let notch_rad = self.config.notch_angle_rad.max(1e-3);
        self.accumulated_rad += delta_rad;
        let mut notch_steps = 0;
        while self.accumulated_rad >= notch_rad {
            self.accumulated_rad -= notch_rad;
            notch_steps += 1;
        }
        while self.accumulated_rad <= -notch_rad {
            self.accumulated_rad += notch_rad;
            notch_steps -= 1;
        }

        if delta_rad.abs() > 1e-4 || notch_steps != 0 {
            Some(DialEvent {
                stick: self.side,
                delta_rad,
                notch_steps,
            })
        } else {
            None
        }
    }
}

/// Output produced by [`StickProcessor::process`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StickProcessOutput {
    pub state: StickState,
    pub moved: bool,
    pub dir4_change: Option<(Direction4, Direction4)>,
    pub dir8_change: Option<(Direction8, Direction8)>,
    pub dial: Option<DialEvent>,
}

/// Bundle of configuration options for [`StickProcessor`].
#[derive(Debug, Clone, Copy, PartialEq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct StickConfig {
    pub orientation: Orientation,
    pub calibration: StickCalibration,
    pub auto_calibrate_range: bool,
    pub deadzone: DeadzoneConfig,
    pub direction: DirectionConfig,
    pub dial: DialConfig,
}

/// Stateful per-stick pipeline combining calibration, orientation, deadzone, directions, and dial.
#[derive(Debug, Clone)]
pub struct StickProcessor {
    side: StickSide,
    kind: DeviceKind,
    orientation: Orientation,
    calibration: StickCalibration,
    auto_calibrate_range: bool,
    deadzone: DeadzoneConfig,
    direction_cfg: DirectionConfig,
    dial: DialDetector,
    last_state: Option<StickState>,
    dir4: Direction4,
    dir8: Direction8,
}

impl StickProcessor {
    #[must_use]
    pub fn new(side: StickSide, kind: DeviceKind, config: StickConfig) -> Self {
        Self {
            side,
            kind,
            orientation: config.orientation,
            calibration: config.calibration,
            auto_calibrate_range: config.auto_calibrate_range,
            deadzone: config.deadzone,
            direction_cfg: config.direction,
            dial: DialDetector::new(side, config.dial),
            last_state: None,
            dir4: Direction4::Neutral,
            dir8: Direction8::Neutral,
        }
    }

    /// Processes a raw 12-bit stick reading into normalized, directional, and dial outputs.
    pub fn process(&mut self, raw: StickRaw) -> StickProcessOutput {
        if self.auto_calibrate_range {
            self.calibration.observe_raw(raw);
        }
        let norm_raw = self.calibration.normalize(raw);
        let oriented = apply_orientation(norm_raw, self.kind, self.orientation);
        let (normalized, polar) = self.deadzone.apply(oriented);
        let state = StickState {
            raw,
            normalized,
            polar,
        };

        let moved = self.last_state.is_none_or(|prev| {
            (prev.normalized.x - state.normalized.x).abs() > 1e-4
                || (prev.normalized.y - state.normalized.y).abs() > 1e-4
        });
        self.last_state = Some(state);

        let next_dir4 = self.direction_cfg.update_dir4(self.dir4, polar);
        let dir4_change = (next_dir4 != self.dir4).then_some((self.dir4, next_dir4));
        self.dir4 = next_dir4;

        let next_dir8 = self.direction_cfg.update_dir8(self.dir8, polar);
        let dir8_change = (next_dir8 != self.dir8).then_some((self.dir8, next_dir8));
        self.dir8 = next_dir8;

        let dial = self.dial.update(polar);

        StickProcessOutput {
            state,
            moved,
            dir4_change,
            dir8_change,
            dial,
        }
    }

    /// Resets stick state to neutral on disconnect failsafe.
    pub fn reset_neutral(&mut self) -> StickProcessOutput {
        self.dial.reset();
        let neutral_state = StickState {
            raw: StickRaw {
                x: self.calibration.center_x,
                y: self.calibration.center_y,
            },
            normalized: StickNormalized::default(),
            polar: StickPolar::default(),
        };
        let moved = self
            .last_state
            .is_some_and(|prev| prev.normalized.x.abs() > 1e-4 || prev.normalized.y.abs() > 1e-4);
        self.last_state = Some(neutral_state);

        let dir4_change =
            (self.dir4 != Direction4::Neutral).then_some((self.dir4, Direction4::Neutral));
        self.dir4 = Direction4::Neutral;

        let dir8_change =
            (self.dir8 != Direction8::Neutral).then_some((self.dir8, Direction8::Neutral));
        self.dir8 = Direction8::Neutral;

        StickProcessOutput {
            state: neutral_state,
            moved,
            dir4_change,
            dir8_change,
            dial: None,
        }
    }

    #[must_use]
    pub const fn side(&self) -> StickSide {
        self.side
    }

    /// Updates stick processing configuration while preserving active state and existing calibration
    /// when `config.calibration` is left at [`StickCalibration::default()`].
    pub fn update_config(&mut self, config: StickConfig) {
        self.orientation = config.orientation;
        if config.calibration != StickCalibration::default() {
            self.calibration = config.calibration;
        }
        self.auto_calibrate_range = config.auto_calibrate_range;
        self.deadzone = config.deadzone;
        self.direction_cfg = config.direction;
        self.dial.update_config(config.dial);
    }

    /// Replaces the stick calibration bounds at runtime (e.g., from factory SPI flash data).
    pub fn set_calibration(&mut self, calibration: StickCalibration) {
        self.calibration = calibration;
    }

    #[must_use]
    pub const fn calibration(&self) -> StickCalibration {
        self.calibration
    }

    #[must_use]
    pub const fn dir4(&self) -> Direction4 {
        self.dir4
    }

    #[must_use]
    pub const fn dir8(&self) -> Direction8 {
        self.dir8
    }

    #[must_use]
    pub const fn last_state(&self) -> Option<StickState> {
        self.last_state
    }
}

#[inline]
fn wrap_pi(mut angle: f32) -> f32 {
    while angle > PI {
        angle -= TAU;
    }
    while angle < -PI {
        angle += TAU;
    }
    angle
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn calibration_and_deadzone_handle_center_and_extremes() {
        let cal = StickCalibration::default();
        let dz = DeadzoneConfig::default();

        let (center_n, center_p) = dz.apply(cal.normalize(StickRaw { x: 2048, y: 2048 }));
        assert_eq!(center_n, StickNormalized { x: 0.0, y: 0.0 });
        assert_eq!(center_p.magnitude, 0.0);

        let (up_n, up_p) = dz.apply(cal.normalize(StickRaw { x: 2048, y: 3400 }));
        assert!(up_n.x.abs() < 1e-5);
        assert!((up_n.y - 1.0).abs() < 1e-5);
        assert!((up_p.angle_rad - PI / 2.0).abs() < 1e-4);
        assert!((up_p.magnitude - 1.0).abs() < 1e-5);
    }

    #[test]
    fn orientation_rotation_maps_horizontal_joycon_sticks() {
        let vertical_left = StickNormalized { x: -1.0, y: 0.0 };
        let horiz_jc_l = apply_orientation(
            vertical_left,
            DeviceKind::JoyCon2Left,
            Orientation::Horizontal,
        );
        // Pushing physically left on a vertically-oriented JC(L) is UP when rotated 90 deg CW.
        assert!((horiz_jc_l.y - 1.0).abs() < 1e-5);

        let vertical_right = StickNormalized { x: 1.0, y: 0.0 };
        let horiz_jc_r = apply_orientation(
            vertical_right,
            DeviceKind::JoyCon2Right,
            Orientation::Horizontal,
        );
        // Pushing physically right on a vertically-oriented JC(R) is UP when rotated 90 deg CCW.
        assert!((horiz_jc_r.y - 1.0).abs() < 1e-5);
    }

    #[test]
    fn direction_hysteresis_prevents_boundary_chatter() {
        let cfg = DirectionConfig::default();
        let dir = cfg.update_dir8(
            Direction8::Neutral,
            StickPolar {
                angle_rad: PI / 2.0,
                magnitude: 0.6,
            },
        );
        assert_eq!(dir, Direction8::Up);

        // Magnitude drops to 0.40 (between exit 0.35 and enter 0.50) -> stays Up.
        let dir = cfg.update_dir8(
            dir,
            StickPolar {
                angle_rad: PI / 2.0,
                magnitude: 0.40,
            },
        );
        assert_eq!(dir, Direction8::Up);

        // Magnitude drops to 0.30 (< exit 0.35) -> Neutral.
        let dir = cfg.update_dir8(
            dir,
            StickPolar {
                angle_rad: PI / 2.0,
                magnitude: 0.30,
            },
        );
        assert_eq!(dir, Direction8::Neutral);
    }

    #[test]
    fn dial_detector_accumulates_clockwise_and_ccw_notches() {
        let mut dial = DialDetector::new(
            StickSide::Left,
            DialConfig {
                min_magnitude: 0.6,
                notch_angle_rad: PI / 4.0, // 45 deg
            },
        );

        // Anchor at Up (90 deg), then rotate clockwise across PI wraparound -> 0 -> -90 deg.
        let angles_deg = [90.0_f32, 60.0, 30.0, 0.0, -30.0, -90.0];
        let mut total_steps = 0;
        for deg in angles_deg {
            if let Some(ev) = dial.update(StickPolar {
                angle_rad: deg.to_radians(),
                magnitude: 0.9,
            }) {
                assert!(ev.delta_rad > 0.0);
                total_steps += ev.notch_steps;
            }
        }
        assert_eq!(total_steps, 4); // 180 deg clockwise = 4 * 45 deg notches

        // Now rotate counter-clockwise 90 deg (-90 -> 0).
        let ccw = dial
            .update(StickPolar {
                angle_rad: 0.0,
                magnitude: 0.9,
            })
            .expect("ccw dial event");
        assert!(ccw.delta_rad < 0.0);
        assert_eq!(ccw.notch_steps, -2);
    }
}
