//! 6-axis IMU unit conversion, bias calibration, complementary attitude filter, and gestures.

use core::f32::consts::PI;
use core::ops::{Add, Mul, Sub};
use joy2_protocol::MotionBlockRaw;

/// Hardware accelerometer scale verified across JC2R & ProCon 2 (`4096 LSB = 1 G`).
pub const ACCEL_LSB_PER_G: f32 = 4096.0;

/// Default gyroscope scale factor (`±500 dps` full-scale = `500 / 32768 dps/LSB`, configurable via [`ImuConfig`]).
pub const DEFAULT_GYRO_DPS_PER_LSB: f32 = 500.0 / 32768.0;

/// 3D floating-point vector in controller body or world coordinates.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Vec3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

impl Vec3 {
    pub const ZERO: Self = Self {
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };

    #[must_use]
    pub const fn new(x: f32, y: f32, z: f32) -> Self {
        Self { x, y, z }
    }

    #[must_use]
    pub fn norm(self) -> f32 {
        (self.x * self.x + self.y * self.y + self.z * self.z).sqrt()
    }

    #[must_use]
    pub fn normalized(self) -> Option<Self> {
        let n = self.norm();
        if n > 1e-6 {
            Some(Self::new(self.x / n, self.y / n, self.z / n))
        } else {
            None
        }
    }

    #[must_use]
    pub fn dot(self, other: Self) -> f32 {
        self.x * other.x + self.y * other.y + self.z * other.z
    }

    #[must_use]
    pub fn cross(self, other: Self) -> Self {
        Self {
            x: self.y * other.z - self.z * other.y,
            y: self.z * other.x - self.x * other.z,
            z: self.x * other.y - self.y * other.x,
        }
    }
}

impl Add for Vec3 {
    type Output = Self;

    fn add(self, rhs: Self) -> Self::Output {
        Self::new(self.x + rhs.x, self.y + rhs.y, self.z + rhs.z)
    }
}

impl Sub for Vec3 {
    type Output = Self;

    fn sub(self, rhs: Self) -> Self::Output {
        Self::new(self.x - rhs.x, self.y - rhs.y, self.z - rhs.z)
    }
}

impl Mul<f32> for Vec3 {
    type Output = Self;

    fn mul(self, rhs: f32) -> Self::Output {
        Self::new(self.x * rhs, self.y * rhs, self.z * rhs)
    }
}

/// Unit quaternion `(w, x, y, z)` representing controller orientation.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Quaternion {
    pub w: f32,
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

impl Default for Quaternion {
    fn default() -> Self {
        Self::IDENTITY
    }
}

impl Quaternion {
    pub const IDENTITY: Self = Self {
        w: 1.0,
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };

    #[must_use]
    pub fn normalized(self) -> Self {
        let n = (self.w * self.w + self.x * self.x + self.y * self.y + self.z * self.z).sqrt();
        if n > 1e-6 {
            Self {
                w: self.w / n,
                x: self.x / n,
                y: self.y / n,
                z: self.z / n,
            }
        } else {
            Self::IDENTITY
        }
    }

    #[must_use]
    pub const fn conjugate(self) -> Self {
        Self {
            w: self.w,
            x: -self.x,
            y: -self.y,
            z: -self.z,
        }
    }

    #[must_use]
    pub fn from_axis_angle(axis: Vec3, angle_rad: f32) -> Self {
        let Some(unit) = axis.normalized() else {
            return Self::IDENTITY;
        };
        let half = angle_rad * 0.5;
        let (s, c) = half.sin_cos();
        Self {
            w: c,
            x: unit.x * s,
            y: unit.y * s,
            z: unit.z * s,
        }
    }

    /// Rotates a 3D vector `v` by `self` (`self * (0, v) * self.conjugate()`).
    #[must_use]
    pub fn rotate_vec3(self, v: Vec3) -> Vec3 {
        let qv = Self {
            w: 0.0,
            x: v.x,
            y: v.y,
            z: v.z,
        };
        let res = self.mul(qv).mul(self.conjugate());
        Vec3::new(res.x, res.y, res.z)
    }

    /// Converts this orientation quaternion to intrinsic ZYX [`EulerAngles`] in degrees.
    #[must_use]
    pub fn to_euler(self) -> EulerAngles {
        let q = self.normalized();
        let rad_to_deg = 180.0 / PI;

        let sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z);
        let cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
        let roll_deg = sinr_cosp.atan2(cosr_cosp) * rad_to_deg;

        let sinp = (2.0 * (q.w * q.y - q.z * q.x)).clamp(-1.0, 1.0);
        let pitch_deg = sinp.asin() * rad_to_deg;

        let siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
        let cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        let yaw_deg = siny_cosp.atan2(cosy_cosp) * rad_to_deg;

        EulerAngles {
            roll_deg,
            pitch_deg,
            yaw_deg,
        }
    }
}

impl Mul for Quaternion {
    type Output = Self;

    fn mul(self, rhs: Self) -> Self::Output {
        Self {
            w: self.w * rhs.w - self.x * rhs.x - self.y * rhs.y - self.z * rhs.z,
            x: self.w * rhs.x + self.x * rhs.w + self.y * rhs.z - self.z * rhs.y,
            y: self.w * rhs.y - self.x * rhs.z + self.y * rhs.w + self.z * rhs.x,
            z: self.w * rhs.z + self.x * rhs.y - self.y * rhs.x + self.z * rhs.w,
        }
    }
}

/// Orientation Euler angles (`-180..=180` deg for roll/yaw, `-90..=90` deg for pitch).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct EulerAngles {
    pub roll_deg: f32,
    pub pitch_deg: f32,
    pub yaw_deg: f32,
}

/// Body rotation axis tracked by [`ImuGestureKind::TwistDial`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum ImuTwistAxis {
    #[default]
    Roll,
    Pitch,
    Yaw,
}

/// Configuration for [`ImuProcessor`].
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ImuConfig {
    pub accel_lsb_per_g: f32,
    pub gyro_dps_per_lsb: f32,
    /// Complementary gyro trust weight (`0.0..=1.0`, higher relies more on gyro, `1-alpha` corrects tilt from gravity).
    pub complementary_alpha: f32,
    pub auto_calibrate_gyro_bias: bool,
    pub stationary_gyro_threshold_dps: f32,
    pub stationary_accel_tolerance_g: f32,
    pub bias_learning_rate: f32,
    pub tilt_threshold_deg: f32,
    pub tilt_hysteresis_deg: f32,
    pub shake_threshold_g: f32,
    pub shake_cooldown_ms: u64,
    /// Emit discrete [`ImuGestureKind::TwistDial`] notches when rotating the controller around [`ImuConfig::twist_axis`].
    pub enable_twist_dial: bool,
    pub twist_axis: ImuTwistAxis,
    pub twist_step_deg: f32,
    pub twist_deadzone_dps: f32,
}

impl Default for ImuConfig {
    fn default() -> Self {
        Self {
            accel_lsb_per_g: ACCEL_LSB_PER_G,
            gyro_dps_per_lsb: DEFAULT_GYRO_DPS_PER_LSB,
            complementary_alpha: 0.96,
            auto_calibrate_gyro_bias: true,
            stationary_gyro_threshold_dps: 6.0,
            stationary_accel_tolerance_g: 0.15,
            bias_learning_rate: 0.02,
            tilt_threshold_deg: 35.0,
            tilt_hysteresis_deg: 8.0,
            shake_threshold_g: 2.2,
            shake_cooldown_ms: 300,
            enable_twist_dial: false,
            twist_axis: ImuTwistAxis::Roll,
            twist_step_deg: 15.0,
            twist_deadzone_dps: 12.0,
        }
    }
}

/// Discrete controller tilt state classified from relative roll and pitch angles.
///
/// Sign convention matches [`EulerAngles`]: `roll_deg >= threshold` maps to `Right` (`<= -threshold` to `Left`),
/// `pitch_deg >= threshold` maps to `Forward` (`<= -threshold` to `Backward`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum ImuTiltDirection {
    #[default]
    Neutral,
    Left,
    Right,
    Forward,
    Backward,
}

/// Discrete motion gestures derived from IMU samples.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[non_exhaustive]
pub enum ImuGestureKind {
    TiltChanged {
        previous: ImuTiltDirection,
        current: ImuTiltDirection,
    },
    ShakeDetected {
        peak_g: f32,
    },
    TwistDial {
        axis: ImuTwistAxis,
        delta_deg: f32,
        steps: i32,
    },
}

/// Timestamped IMU gesture event emitted by [`ImuProcessor`].
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ImuGestureEvent {
    pub kind: ImuGestureKind,
    pub timestamp_us: u64,
}

/// Processed IMU state stored inside [`InputSnapshot`](crate::InputSnapshot).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ImuState {
    pub accel_g: Vec3,
    pub gyro_dps: Vec3,
    pub gyro_bias_dps: Vec3,
    pub orientation: Quaternion,
    pub euler: EulerAngles,
    pub tilt: ImuTiltDirection,
    pub delta_ms: u16,
    pub raw_timestamp_ms: u16,
}

/// Output produced by [`ImuProcessor::process`].
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ImuProcessOutput {
    pub state: ImuState,
    pub gestures: Vec<ImuGestureEvent>,
}

/// Stateful 6-axis IMU processor with stationary bias calibration, attitude fusion, and tilt/shake detection.
#[derive(Debug, Clone)]
pub struct ImuProcessor {
    config: ImuConfig,
    initialized: bool,
    raw_orientation: Quaternion,
    reference_orientation: Quaternion,
    gyro_bias_dps: Vec3,
    current_tilt: ImuTiltDirection,
    twist_remainder_deg: f32,
    last_timestamp_us: Option<u64>,
    last_shake_us: Option<u64>,
    state: Option<ImuState>,
}

impl ImuProcessor {
    #[must_use]
    pub fn new(config: ImuConfig) -> Self {
        Self {
            config,
            initialized: false,
            raw_orientation: Quaternion::IDENTITY,
            reference_orientation: Quaternion::IDENTITY,
            gyro_bias_dps: Vec3::ZERO,
            current_tilt: ImuTiltDirection::Neutral,
            twist_remainder_deg: 0.0,
            last_timestamp_us: None,
            last_shake_us: None,
            state: None,
        }
    }

    /// Updates IMU processing configuration while preserving attitude, reference orientation,
    /// and learned gyro bias.
    pub fn update_config(&mut self, config: ImuConfig) {
        if config.twist_axis != self.config.twist_axis || !config.enable_twist_dial {
            self.twist_remainder_deg = 0.0;
        }
        self.config = config;
    }

    /// Sets the current orientation as zero reference for relative Euler/Quaternion outputs.
    pub fn recenter(&mut self) {
        self.reference_orientation = self.raw_orientation;
        if let Some(state) = &mut self.state {
            state.orientation = Quaternion::IDENTITY;
            state.euler = EulerAngles::default();
            state.tilt = ImuTiltDirection::Neutral;
        }
        self.current_tilt = ImuTiltDirection::Neutral;
        self.twist_remainder_deg = 0.0;
    }

    /// Resets transient attitude and timing state (e.g., upon controller disconnection).
    pub fn reset(&mut self) {
        self.initialized = false;
        self.raw_orientation = Quaternion::IDENTITY;
        self.reference_orientation = Quaternion::IDENTITY;
        self.current_tilt = ImuTiltDirection::Neutral;
        self.twist_remainder_deg = 0.0;
        self.last_timestamp_us = None;
        self.last_shake_us = None;
        self.state = None;
    }

    /// Returns the most recently computed [`ImuState`], if any packet has been processed.
    #[must_use]
    pub const fn state(&self) -> Option<ImuState> {
        self.state
    }

    /// Processes a hardware [`MotionBlockRaw`] at virtual timestamp `now_us`.
    pub fn process(&mut self, now_us: u64, raw: MotionBlockRaw) -> ImuProcessOutput {
        let accel_scale = 1.0 / self.config.accel_lsb_per_g.max(1.0);
        let to_accel_g = |a: [i16; 3]| {
            Vec3::new(
                a[0] as f32 * accel_scale,
                a[1] as f32 * accel_scale,
                a[2] as f32 * accel_scale,
            )
        };

        let a0 = to_accel_g(raw.samples[0].accel);
        let a1 = to_accel_g(raw.samples[1].accel);
        let a2 = to_accel_g(raw.samples[2].accel);

        let raw_g1 = raw.samples[1].gyro.unwrap_or([0; 3]);
        let raw_g2 = raw.samples[2].gyro.unwrap_or(raw_g1);
        let g_scale = self.config.gyro_dps_per_lsb;
        let gyro_raw_dps = Vec3::new(
            ((raw_g1[0] as f32 + raw_g2[0] as f32) * 0.5) * g_scale,
            ((raw_g1[1] as f32 + raw_g2[1] as f32) * 0.5) * g_scale,
            ((raw_g1[2] as f32 + raw_g2[2] as f32) * 0.5) * g_scale,
        );

        let dt_s = if (1..=250).contains(&raw.delta_ms) {
            raw.delta_ms as f32 * 0.001
        } else if let Some(prev_us) = self.last_timestamp_us {
            ((now_us.saturating_sub(prev_us) as f32) * 1e-6).clamp(0.001, 0.1)
        } else {
            0.03
        };
        self.last_timestamp_us = Some(now_us);

        let a2_norm = a2.norm();
        if !self.initialized && a2_norm > 0.5 {
            if let Some(a2_unit) = a2.normalized() {
                self.raw_orientation = align_to_world_up(a2_unit);
            }
            self.initialized = true;
        }

        if self.config.auto_calibrate_gyro_bias
            && (a2_norm - 1.0).abs() < self.config.stationary_accel_tolerance_g
            && gyro_raw_dps.norm() < self.config.stationary_gyro_threshold_dps
        {
            let lr = self.config.bias_learning_rate.clamp(0.0, 1.0);
            self.gyro_bias_dps = self.gyro_bias_dps * (1.0 - lr) + gyro_raw_dps * lr;
        }

        let gyro_dps = gyro_raw_dps - self.gyro_bias_dps;
        let omega_rad = gyro_dps * (PI / 180.0);
        let theta = omega_rad.norm() * dt_s;
        if theta > 1e-7
            && let Some(axis) = omega_rad.normalized()
        {
            let delta_q = Quaternion::from_axis_angle(axis, theta);
            self.raw_orientation = self.raw_orientation.mul(delta_q).normalized();
        }

        if self.initialized
            && (a2_norm - 1.0).abs() < 0.35
            && let Some(a2_unit) = a2.normalized()
        {
            let accel_world = self.raw_orientation.rotate_vec3(a2_unit);
            let err_world = accel_world.cross(Vec3::new(0.0, 0.0, 1.0));
            let err_norm = err_world.norm();
            let gain = (1.0 - self.config.complementary_alpha).clamp(0.0, 1.0);
            if err_norm > 1e-6 && gain > 0.0 {
                let q_corr = Quaternion::from_axis_angle(err_world, err_norm.asin() * gain);
                self.raw_orientation = q_corr.mul(self.raw_orientation).normalized();
            }
        }

        let orientation = self
            .reference_orientation
            .conjugate()
            .mul(self.raw_orientation)
            .normalized();
        let euler = orientation.to_euler();

        let mut gestures = Vec::new();
        let next_tilt = classify_tilt(
            self.current_tilt,
            orientation,
            self.config.tilt_threshold_deg,
            self.config.tilt_hysteresis_deg,
        );
        if next_tilt != self.current_tilt {
            gestures.push(ImuGestureEvent {
                kind: ImuGestureKind::TiltChanged {
                    previous: self.current_tilt,
                    current: next_tilt,
                },
                timestamp_us: now_us,
            });
            self.current_tilt = next_tilt;
        }

        let peak_g = a0.norm().max(a1.norm()).max(a2_norm);
        let cooldown_us = self.config.shake_cooldown_ms.saturating_mul(1_000);
        if peak_g >= self.config.shake_threshold_g
            && self
                .last_shake_us
                .is_none_or(|prev| now_us.saturating_sub(prev) >= cooldown_us)
        {
            self.last_shake_us = Some(now_us);
            gestures.push(ImuGestureEvent {
                kind: ImuGestureKind::ShakeDetected { peak_g },
                timestamp_us: now_us,
            });
        }

        if self.config.enable_twist_dial {
            let rate_dps = match self.config.twist_axis {
                ImuTwistAxis::Roll => gyro_dps.x,
                ImuTwistAxis::Pitch => gyro_dps.y,
                ImuTwistAxis::Yaw => gyro_dps.z,
            };
            if rate_dps.abs() >= self.config.twist_deadzone_dps.max(0.0) {
                self.twist_remainder_deg += rate_dps * dt_s;
                let step = self.config.twist_step_deg.max(1.0);
                let steps = (self.twist_remainder_deg / step).trunc() as i32;
                if steps != 0 {
                    let emitted_deg = (steps as f32) * step;
                    self.twist_remainder_deg -= emitted_deg;
                    gestures.push(ImuGestureEvent {
                        kind: ImuGestureKind::TwistDial {
                            axis: self.config.twist_axis,
                            delta_deg: emitted_deg,
                            steps,
                        },
                        timestamp_us: now_us,
                    });
                }
            }
        }

        let state = ImuState {
            accel_g: a2,
            gyro_dps,
            gyro_bias_dps: self.gyro_bias_dps,
            orientation,
            euler,
            tilt: self.current_tilt,
            delta_ms: raw.delta_ms,
            raw_timestamp_ms: raw.timestamp_ms,
        };
        self.state = Some(state);

        ImuProcessOutput { state, gestures }
    }
}

fn align_to_world_up(body_up_unit: Vec3) -> Quaternion {
    let world_up = Vec3::new(0.0, 0.0, 1.0);
    let dot = body_up_unit.dot(world_up);
    if dot < -0.9995 {
        return Quaternion {
            w: 0.0,
            x: 1.0,
            y: 0.0,
            z: 0.0,
        };
    }
    let cross = body_up_unit.cross(world_up);
    Quaternion {
        w: 1.0 + dot,
        x: cross.x,
        y: cross.y,
        z: cross.z,
    }
    .normalized()
}

fn classify_tilt(
    current: ImuTiltDirection,
    orientation: Quaternion,
    threshold_deg: f32,
    hysteresis_deg: f32,
) -> ImuTiltDirection {
    // Express world +Z (up) in controller body coordinates to avoid Euler gimbal-lock flutter near ±90° pitch.
    let local_up = orientation
        .conjugate()
        .rotate_vec3(Vec3::new(0.0, 0.0, 1.0));
    let total_tilt_deg = local_up.z.clamp(-1.0, 1.0).acos() * (180.0 / PI);
    let roll_comp = local_up.y; // + when rolled Right
    let pitch_comp = -local_up.x; // + when pitched Forward

    let enter = threshold_deg.max(1.0);
    let exit = (enter - hysteresis_deg.max(0.0)).max(0.5);

    if total_tilt_deg < exit {
        return ImuTiltDirection::Neutral;
    }

    let (best_dir, best_proj) = if roll_comp.abs() >= pitch_comp.abs() {
        if roll_comp >= 0.0 {
            (ImuTiltDirection::Right, roll_comp)
        } else {
            (ImuTiltDirection::Left, -roll_comp)
        }
    } else if pitch_comp >= 0.0 {
        (ImuTiltDirection::Forward, pitch_comp)
    } else {
        (ImuTiltDirection::Backward, -pitch_comp)
    };

    if current == ImuTiltDirection::Neutral {
        return if total_tilt_deg >= enter {
            best_dir
        } else {
            ImuTiltDirection::Neutral
        };
    }

    if best_dir == current {
        return current;
    }

    let current_proj = match current {
        ImuTiltDirection::Neutral => 0.0,
        ImuTiltDirection::Right => roll_comp,
        ImuTiltDirection::Left => -roll_comp,
        ImuTiltDirection::Forward => pitch_comp,
        ImuTiltDirection::Backward => -pitch_comp,
    };

    if total_tilt_deg >= enter && (current_proj <= 0.0 || best_proj > current_proj + 0.15) {
        best_dir
    } else {
        current
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use joy2_protocol::ImuSampleRaw;

    fn make_motion(ts_ms: u16, delta_ms: u16, accel: [i16; 3], gyro: [i16; 3]) -> MotionBlockRaw {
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

    #[test]
    fn stationary_gravity_alignment_and_gyro_bias_calibration() {
        let mut proc = ImuProcessor::new(ImuConfig {
            bias_learning_rate: 0.2,
            ..Default::default()
        });

        let bias_raw = (2.0 / DEFAULT_GYRO_DPS_PER_LSB).round() as i16;
        let mut out = ImuProcessOutput::default();
        for i in 0..40u16 {
            out = proc.process(
                i as u64 * 25_000,
                make_motion(i * 25, 25, [0, 0, 4096], [bias_raw, -bias_raw, 0]),
            );
        }

        assert!(out.state.euler.roll_deg.abs() < 1.0);
        assert!(out.state.euler.pitch_deg.abs() < 1.0);
        assert!((out.state.gyro_bias_dps.x - 2.0).abs() < 0.15);
        assert!((out.state.gyro_bias_dps.y + 2.0).abs() < 0.15);
        assert!(out.state.gyro_dps.x.abs() < 0.15);
    }

    #[test]
    fn integrates_90_deg_yaw_and_recenter_zeroes_orientation() {
        let mut proc = ImuProcessor::new(ImuConfig {
            auto_calibrate_gyro_bias: false,
            ..Default::default()
        });

        // 90 dps for 1.0 s (40 steps * 25 ms) around +Z.
        let gz_lsb = (90.0 / DEFAULT_GYRO_DPS_PER_LSB).round() as i16;
        let mut out = ImuProcessOutput::default();
        for i in 0..40u16 {
            out = proc.process(
                i as u64 * 25_000,
                make_motion(i * 25, 25, [0, 0, 4096], [0, 0, gz_lsb]),
            );
        }

        assert!(
            (out.state.euler.yaw_deg - 90.0).abs() < 1.5,
            "yaw={}",
            out.state.euler.yaw_deg
        );

        proc.recenter();
        let recentered = proc.state().unwrap();
        assert!(recentered.euler.yaw_deg.abs() < 0.01);

        let after = proc.process(1_025_000, make_motion(1025, 25, [0, 0, 4096], [0, 0, 0]));
        assert!(after.state.euler.yaw_deg.abs() < 0.5);
    }

    #[test]
    fn tilt_hysteresis_and_shake_cooldown_work() {
        let mut proc = ImuProcessor::new(ImuConfig {
            complementary_alpha: 0.0, // snap cleanly to accel for deterministic tilt test
            auto_calibrate_gyro_bias: false,
            tilt_threshold_deg: 35.0,
            tilt_hysteresis_deg: 10.0,
            shake_threshold_g: 2.0,
            shake_cooldown_ms: 300,
            ..Default::default()
        });

        // Neutral flat.
        let _ = proc.process(0, make_motion(0, 25, [0, 0, 4096], [0, 0, 0]));

        // 45 deg roll Right: ay = sin(45)*4096 ≈ 2896, az = 2896.
        let out_right = proc.process(25_000, make_motion(25, 25, [0, 2896, 2896], [0, 0, 0]));
        assert_eq!(out_right.state.tilt, ImuTiltDirection::Right);
        assert!(out_right.gestures.iter().any(|g| matches!(
            g.kind,
            ImuGestureKind::TiltChanged {
                previous: ImuTiltDirection::Neutral,
                current: ImuTiltDirection::Right,
            }
        )));

        // ~30 deg roll (inside hysteresis band 25..35): stays Right.
        let out_hold = proc.process(50_000, make_motion(50, 25, [0, 2048, 3547], [0, 0, 0]));
        assert_eq!(out_hold.state.tilt, ImuTiltDirection::Right);

        // ~15 deg roll (< 25 exit): returns Neutral.
        let out_exit = proc.process(75_000, make_motion(75, 25, [0, 1060, 3956], [0, 0, 0]));
        assert_eq!(out_exit.state.tilt, ImuTiltDirection::Neutral);

        // Shake spike (2.5G = 10240 LSB) at t=100ms, another spike at t=200ms (cooldown suppressed),
        // then another at t=450ms (triggers).
        let s1 = proc.process(100_000, make_motion(100, 25, [0, 0, 10240], [0, 0, 0]));
        assert!(
            s1.gestures.iter().any(
                |g| matches!(g.kind, ImuGestureKind::ShakeDetected { peak_g } if peak_g >= 2.4)
            )
        );

        let s2 = proc.process(200_000, make_motion(200, 25, [0, 0, 10240], [0, 0, 0]));
        assert!(
            !s2.gestures
                .iter()
                .any(|g| matches!(g.kind, ImuGestureKind::ShakeDetected { .. }))
        );

        let s3 = proc.process(450_000, make_motion(450, 25, [0, 0, 10240], [0, 0, 0]));
        assert!(
            s3.gestures
                .iter()
                .any(|g| matches!(g.kind, ImuGestureKind::ShakeDetected { .. }))
        );
    }

    #[test]
    fn tilt_stays_stable_near_90_deg_pitch_without_gimbal_lock() {
        let mut proc = ImuProcessor::new(ImuConfig {
            complementary_alpha: 0.0,
            auto_calibrate_gyro_bias: false,
            tilt_threshold_deg: 35.0,
            tilt_hysteresis_deg: 8.0,
            ..Default::default()
        });

        let _ = proc.process(0, make_motion(0, 29, [0, 0, 4096], [0, 0, 0]));

        // Simulate Joy-Con 2 resting on desk rail (~-88 deg pitch) with small Y/Z vibration.
        let jitter_samples = [
            [4096i16, 120, 120],
            [4096, -120, 120],
            [4096, 80, 120],
            [4096, -80, 120],
            [4096, 110, 90],
            [4096, -110, 90],
        ];

        let mut transitions = Vec::new();
        for (idx, accel) in jitter_samples.iter().enumerate() {
            let out = proc.process(
                (idx as u64 + 1) * 29_000,
                make_motion(((idx + 1) * 29) as u16, 29, *accel, [0, 0, 0]),
            );
            assert_eq!(out.state.tilt, ImuTiltDirection::Backward);
            transitions.extend(out.gestures);
        }

        assert_eq!(transitions.len(), 1);
        assert!(matches!(
            transitions[0].kind,
            ImuGestureKind::TiltChanged {
                previous: ImuTiltDirection::Neutral,
                current: ImuTiltDirection::Backward,
            }
        ));
    }

    #[test]
    fn twist_dial_emits_steps_and_ignores_deadzone() {
        let mut proc = ImuProcessor::new(ImuConfig {
            auto_calibrate_gyro_bias: false,
            enable_twist_dial: true,
            twist_axis: ImuTwistAxis::Roll,
            twist_step_deg: 15.0,
            twist_deadzone_dps: 12.0,
            ..Default::default()
        });

        // 10 dps is below the 12 dps deadzone -> never accumulates or emits steps.
        let slow_lsb = (10.0 / DEFAULT_GYRO_DPS_PER_LSB).round() as i16;
        for i in 0..40u64 {
            let out = proc.process(
                i * 25_000,
                make_motion(i as u16 * 25, 25, [0, 0, 4096], [slow_lsb, 0, 0]),
            );
            assert!(
                !out.gestures
                    .iter()
                    .any(|g| matches!(g.kind, ImuGestureKind::TwistDial { .. }))
            );
        }

        // +125 dps over 10 * 25ms = 31.25 deg -> 2 positive steps (30.0 deg total).
        let fast_pos = (125.0 / DEFAULT_GYRO_DPS_PER_LSB).round() as i16;
        let mut pos_steps = 0i32;
        for i in 0..10u64 {
            let out = proc.process(
                (40 + i) * 25_000,
                make_motion((40 + i) as u16 * 25, 25, [0, 0, 4096], [fast_pos, 0, 0]),
            );
            for g in out.gestures {
                if let ImuGestureKind::TwistDial {
                    axis,
                    steps,
                    delta_deg,
                } = g.kind
                {
                    assert_eq!(axis, ImuTwistAxis::Roll);
                    assert!(delta_deg > 0.0);
                    pos_steps += steps;
                }
            }
        }
        assert_eq!(pos_steps, 2);

        // Partial accumulation cleared by recenter(), then negative twist emits -2 steps.
        proc.recenter();
        let fast_neg = (-125.0 / DEFAULT_GYRO_DPS_PER_LSB).round() as i16;
        let mut neg_steps = 0i32;
        for i in 0..10u64 {
            let out = proc.process(
                (50 + i) * 25_000,
                make_motion((50 + i) as u16 * 25, 25, [0, 0, 4096], [fast_neg, 0, 0]),
            );
            for g in out.gestures {
                if let ImuGestureKind::TwistDial {
                    axis,
                    steps,
                    delta_deg,
                } = g.kind
                {
                    assert_eq!(axis, ImuTwistAxis::Roll);
                    assert!(delta_deg < 0.0);
                    neg_steps += steps;
                }
            }
        }
        assert_eq!(neg_steps, -2);
    }
}
