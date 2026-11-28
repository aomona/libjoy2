//! Configuration types, reconnect policy, LED/haptic pattern helpers, and validation tests.

use joy2_input::{
    ChordRule, DeadzoneConfig, DialConfig, DirectionConfig, GestureConfig, ImuConfig,
    InputPipelineConfig, MouseConfig, Orientation, StickCalibration,
};
use joy2_protocol::{FeatureMask, HapticPreset, PlayerLedMask};
use std::collections::VecDeque;
use std::time::Duration;

/// High-level HD Rumble 2 haptic sequence built on verified `0x0A 0x91` presets.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[non_exhaustive]
pub enum HapticPattern {
    /// Single haptic pulse.
    Single(HapticPreset),
    /// Two pulses separated by `gap`.
    DoubleTap { preset: HapticPreset, gap: Duration },
    /// Up to `count` pulses spaced by `interval`.
    Burst {
        preset: HapticPreset,
        count: u8,
        interval: Duration,
    },
    /// Custom sequence of `(preset, delay_after)` steps.
    Sequence(Vec<(HapticPreset, Duration)>),
}

impl HapticPattern {
    /// Single confirmation pulse using [`HapticPreset::Connect`].
    #[must_use]
    pub const fn click() -> Self {
        Self::Single(HapticPreset::Connect)
    }

    /// Double-tap confirmation pattern (`140 ms` gap so pulse #2 clears preset `0x03` playback).
    #[must_use]
    pub const fn double_tap() -> Self {
        Self::DoubleTap {
            preset: HapticPreset::Connect,
            gap: Duration::from_millis(140),
        }
    }

    /// Triple-pulse alert burst (`120 ms` interval).
    #[must_use]
    pub const fn alert() -> Self {
        Self::Burst {
            preset: HapticPreset::Connect,
            count: 3,
            interval: Duration::from_millis(120),
        }
    }
}

/// Safety bounds enforced by the controller actor on scheduled haptic sequences.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct HapticSafetyConfig {
    pub max_pulses: u8,
    pub min_pulse_interval: Duration,
    pub max_sequence_duration: Duration,
}

impl Default for HapticSafetyConfig {
    fn default() -> Self {
        Self {
            max_pulses: 8,
            min_pulse_interval: Duration::from_millis(40),
            max_sequence_duration: Duration::from_secs(3),
        }
    }
}

/// Player LED illumination mode controlled through `0x09 0x91`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[non_exhaustive]
pub enum PlayerLedPattern {
    Off,
    Solid(PlayerLedMask),
    PlayerNumber(u8),
    Blink {
        mask: PlayerLedMask,
        off_mask: PlayerLedMask,
        interval: Duration,
    },
}

pub(super) fn expand_haptic_pattern(
    pattern: &HapticPattern,
    safety: HapticSafetyConfig,
) -> VecDeque<(HapticPreset, Duration)> {
    if safety.max_pulses == 0 {
        return VecDeque::new();
    }

    let raw: Vec<(HapticPreset, Duration)> = match pattern {
        HapticPattern::Single(preset) => vec![(*preset, Duration::ZERO)],
        HapticPattern::DoubleTap { preset, gap } => {
            vec![(*preset, *gap), (*preset, Duration::ZERO)]
        }
        HapticPattern::Burst {
            preset,
            count,
            interval,
        } => {
            let n = *count as usize;
            (0..n)
                .map(|i| {
                    let delay = if i + 1 < n { *interval } else { Duration::ZERO };
                    (*preset, delay)
                })
                .collect()
        }
        HapticPattern::Sequence(items) => items.clone(),
    };

    let mut out: VecDeque<(HapticPreset, Duration)> = VecDeque::new();
    let mut prev_fire = Duration::ZERO;
    let mut prev_delay = Duration::ZERO;

    for (idx, (preset, raw_delay)) in raw.into_iter().enumerate() {
        if out.len() >= safety.max_pulses as usize {
            break;
        }
        if idx == 0 {
            out.push_back((preset, Duration::ZERO));
            prev_delay = raw_delay.max(safety.min_pulse_interval);
        } else {
            let fire_at = prev_fire.saturating_add(prev_delay);
            if fire_at > safety.max_sequence_duration {
                break;
            }
            if let Some(last) = out.back_mut() {
                last.1 = prev_delay;
            }
            out.push_back((preset, Duration::ZERO));
            prev_fire = fire_at;
            prev_delay = raw_delay.max(safety.min_pulse_interval);
        }
    }

    out
}

pub(super) const fn led_mask_for(pattern: PlayerLedPattern, blink_on: bool) -> u8 {
    match pattern {
        PlayerLedPattern::Off => 0,
        PlayerLedPattern::Solid(mask) => mask.bits(),
        PlayerLedPattern::PlayerNumber(num) => PlayerLedMask::from_player_number(num).bits(),
        PlayerLedPattern::Blink { mask, off_mask, .. } => {
            if blink_on {
                mask.bits()
            } else {
                off_mask.bits()
            }
        }
    }
}

pub(super) fn next_led_interval(
    pattern: Option<PlayerLedPattern>,
    keepalive: Option<Duration>,
) -> Option<Duration> {
    match pattern {
        Some(PlayerLedPattern::Blink { interval, .. }) => {
            Some(interval.max(Duration::from_millis(100)))
        }
        Some(PlayerLedPattern::Solid(_) | PlayerLedPattern::PlayerNumber(_)) => {
            keepalive.map(|d| d.max(Duration::from_secs(1)))
        }
        Some(PlayerLedPattern::Off) | None => None,
    }
}

/// Connection lifecycle state of a [`crate::Controller`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum ConnectionState {
    #[default]
    Disconnected,
    Connecting,
    Initializing,
    Connected,
    CooldownWait,
    Reconnecting,
}

const fn default_reconnect_scan_window() -> Duration {
    Duration::from_secs(10)
}

/// Exponential backoff reconnection policy designed around Switch 2 BLE cooldowns.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ReconnectPolicy {
    pub enabled: bool,
    pub initial_delay: Duration,
    pub max_delay: Duration,
    pub multiplier: f64,
    pub max_attempts: Option<u32>,
    pub min_cooldown: Duration,
    /// When `true`, scans for an advertisement from this peripheral before calling `connect()`,
    /// letting sleeping bonded controllers wake on any button press rather than failing direct connects.
    ///
    /// When `false`, reconnect attempts try direct `connect()` first and, if it fails with a
    /// recoverable error (for example when macOS CoreBluetooth evicts a disconnected peripheral
    /// handle), automatically fall back to scanning for up to [`ReconnectPolicy::scan_window`]
    /// before retrying `connect()`.
    #[cfg_attr(feature = "serde", serde(default))]
    pub scan_before_connect: bool,
    /// Maximum BLE scan window per reconnect cycle, used both for wake-wait scans when
    /// [`ReconnectPolicy::scan_before_connect`] is `true` and for automatic fallback scans when
    /// direct reconnect fails while `scan_before_connect` is `false` (default `10 s`).
    #[cfg_attr(feature = "serde", serde(default = "default_reconnect_scan_window"))]
    pub scan_window: Duration,
}

impl Default for ReconnectPolicy {
    fn default() -> Self {
        Self {
            enabled: false,
            initial_delay: Duration::from_secs(1),
            max_delay: Duration::from_secs(15),
            multiplier: 2.0,
            max_attempts: Some(5),
            min_cooldown: Duration::from_secs(1),
            scan_before_connect: false,
            scan_window: default_reconnect_scan_window(),
        }
    }
}

impl ReconnectPolicy {
    /// Returns a policy with automatic exponential-backoff reconnection enabled.
    ///
    /// Leaves [`ReconnectPolicy::scan_before_connect`] as `false` so direct `connect()` is
    /// attempted first, while still falling back automatically to a BLE scan (up to
    /// [`ReconnectPolicy::scan_window`]) if direct reconnect fails with a recoverable error
    /// (such as macOS CoreBluetooth invalidating the peripheral handle after disconnect).
    #[must_use]
    pub fn auto() -> Self {
        Self {
            enabled: true,
            ..Self::default()
        }
    }

    /// Returns an unbounded wake-on-button reconnection policy that waits for BLE advertisements
    /// after standby/disconnect and immediately reconnects when a bonded controller wakes up.
    #[must_use]
    pub fn wait_for_wake() -> Self {
        Self {
            enabled: true,
            initial_delay: Duration::from_secs(1),
            max_delay: Duration::from_secs(5),
            multiplier: 1.5,
            max_attempts: None,
            min_cooldown: Duration::from_secs(1),
            scan_before_connect: true,
            scan_window: default_reconnect_scan_window(),
        }
    }

    /// Computes wait duration before reconnect `attempt` (0-indexed), respecting `min_cooldown` and `max_delay`.
    #[must_use]
    pub fn delay_for_attempt(&self, attempt: u32) -> Duration {
        let factor = self.multiplier.max(1.0).powi(attempt.min(16) as i32);
        let scaled_secs = self.initial_delay.as_secs_f64() * factor;
        let clamped = Duration::from_secs_f64(scaled_secs.min(self.max_delay.as_secs_f64()));
        clamped.max(self.min_cooldown)
    }
}

const fn default_command_write_pacing() -> Duration {
    Duration::from_millis(50)
}

const fn default_write_timeout() -> Duration {
    Duration::from_secs(3)
}

/// Configuration for connecting and driving a [`crate::Controller`].
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ControllerConfig {
    pub input: InputPipelineConfig,
    pub reconnect: ReconnectPolicy,
    pub event_channel_capacity: usize,
    pub emit_raw_reports: bool,
    /// Optional controller sensor/feature activation mask written upon connect (and reconnect).
    pub feature_mask: Option<FeatureMask>,
    /// Delay inserted between the two `0x0C 0x91` feature activation commands (default `500 ms`).
    pub feature_activation_delay: Duration,
    /// Safety bounds enforced on scheduled [`HapticPattern`] sequences.
    pub haptic_safety: HapticSafetyConfig,
    /// Optional initial [`PlayerLedPattern`] applied automatically right after connecting.
    #[cfg_attr(feature = "serde", serde(default))]
    pub initial_led_pattern: Option<PlayerLedPattern>,
    /// Optional periodic refresh interval for non-blinking active player LEDs (minimum `1 s`).
    pub keepalive_led_interval: Option<Duration>,
    /// Minimum spacing enforced between consecutive `WriteWithoutResponse` frames on
    /// `COMMAND_WRITE` (`649d4ac9-...`, default `50 ms`). Prevents back-to-back writes (e.g.
    /// LED + haptic + SPI) from colliding inside the same OS BLE connection interval.
    #[cfg_attr(feature = "serde", serde(default = "default_command_write_pacing"))]
    pub command_write_pacing: Duration,
    /// Maximum duration to wait for a single GATT write before treating the TX pipeline as
    /// stalled/disconnected (default `3 s`). Setting `Duration::ZERO` disables the actor-level
    /// write timeout (transport-level timeouts still apply).
    #[cfg_attr(feature = "serde", serde(default = "default_write_timeout"))]
    pub write_timeout: Duration,
}

impl Default for ControllerConfig {
    fn default() -> Self {
        Self {
            input: InputPipelineConfig::default(),
            reconnect: ReconnectPolicy::default(),
            event_channel_capacity: 1024,
            emit_raw_reports: false,
            feature_mask: None,
            feature_activation_delay: Duration::from_millis(500),
            haptic_safety: HapticSafetyConfig::default(),
            initial_led_pattern: None,
            keepalive_led_interval: None,
            command_write_pacing: default_command_write_pacing(),
            write_timeout: default_write_timeout(),
        }
    }
}

impl ControllerConfig {
    #[must_use]
    pub fn with_orientation(mut self, orientation: Orientation) -> Self {
        self.input.orientation = orientation;
        self
    }

    #[must_use]
    pub fn with_gesture_config(mut self, gesture: GestureConfig) -> Self {
        self.input.gesture = gesture;
        self
    }

    #[must_use]
    pub fn with_chord_rule(mut self, rule: ChordRule) -> Self {
        self.input.chord_rules.push(rule);
        self
    }

    #[must_use]
    pub fn with_dial_config(mut self, dial: DialConfig) -> Self {
        self.input.dial = dial;
        self
    }

    #[must_use]
    pub fn with_deadzone(mut self, deadzone: DeadzoneConfig) -> Self {
        self.input.deadzone = deadzone;
        self
    }

    #[must_use]
    pub fn with_direction_config(mut self, direction: DirectionConfig) -> Self {
        self.input.direction = direction;
        self
    }

    #[must_use]
    pub fn with_left_calibration(mut self, cal: StickCalibration) -> Self {
        self.input.left_calibration = cal;
        self
    }

    #[must_use]
    pub fn with_right_calibration(mut self, cal: StickCalibration) -> Self {
        self.input.right_calibration = cal;
        self
    }

    #[must_use]
    pub fn with_auto_calibrate_range(mut self, enabled: bool) -> Self {
        self.input.auto_calibrate_range = enabled;
        self
    }

    #[must_use]
    pub fn with_mouse_config(mut self, mouse: MouseConfig) -> Self {
        self.input.mouse = mouse;
        self
    }

    #[must_use]
    pub fn with_imu_config(mut self, imu: ImuConfig) -> Self {
        self.input.imu = imu;
        self
    }

    #[must_use]
    pub fn with_feature_mask(mut self, mask: FeatureMask) -> Self {
        self.feature_mask = Some(mask);
        self
    }

    #[must_use]
    pub fn with_imu(mut self, enabled: bool) -> Self {
        let base = FeatureMask::BUTTONS | FeatureMask::STICKS;
        let cur = self.feature_mask.unwrap_or(base);
        if enabled {
            self.feature_mask = Some(cur | base | FeatureMask::IMU);
        } else if let Some(mask) = self.feature_mask {
            self.feature_mask = Some(mask - FeatureMask::IMU);
        }
        self
    }

    #[must_use]
    pub fn with_mouse_sensor(mut self, enabled: bool) -> Self {
        let base = FeatureMask::BUTTONS | FeatureMask::STICKS;
        let cur = self.feature_mask.unwrap_or(base);
        if enabled {
            self.feature_mask = Some(cur | base | FeatureMask::MOUSE);
        } else if let Some(mask) = self.feature_mask {
            self.feature_mask = Some(mask - FeatureMask::MOUSE);
        }
        self
    }

    #[must_use]
    pub fn with_all_sensors(mut self) -> Self {
        self.feature_mask = Some(FeatureMask::ALL);
        self
    }

    #[must_use]
    pub fn with_feature_activation_delay(mut self, delay: Duration) -> Self {
        self.feature_activation_delay = delay;
        self
    }

    #[must_use]
    pub fn with_reconnect_policy(mut self, policy: ReconnectPolicy) -> Self {
        self.reconnect = policy;
        self
    }

    #[must_use]
    pub fn with_auto_reconnect(mut self, enabled: bool) -> Self {
        self.reconnect.enabled = enabled;
        self
    }

    /// Configures unbounded wake-on-button reconnection after controller standby or link loss.
    #[must_use]
    pub fn with_wait_for_wake_reconnect(mut self) -> Self {
        self.reconnect = ReconnectPolicy::wait_for_wake();
        self
    }

    #[must_use]
    pub fn with_emit_raw_reports(mut self, emit: bool) -> Self {
        self.emit_raw_reports = emit;
        self
    }

    #[must_use]
    pub fn with_haptic_safety(mut self, safety: HapticSafetyConfig) -> Self {
        self.haptic_safety = safety;
        self
    }

    /// Sets an initial [`PlayerLedPattern`] applied immediately upon connection (and re-applied on reconnect).
    #[must_use]
    pub fn with_initial_led_pattern(mut self, pattern: Option<PlayerLedPattern>) -> Self {
        self.initial_led_pattern = pattern;
        self
    }

    #[must_use]
    pub fn with_keepalive_led_interval(mut self, interval: Option<Duration>) -> Self {
        self.keepalive_led_interval = interval;
        self
    }

    /// Enables a solid initial player LED mask together with periodic keepalive refreshes so
    /// idle controllers stay awake during long desktop sessions.
    #[must_use]
    pub fn with_keepalive(mut self, led_mask: PlayerLedMask, interval: Duration) -> Self {
        self.initial_led_pattern = Some(PlayerLedPattern::Solid(led_mask));
        self.keepalive_led_interval = Some(interval);
        self
    }

    #[must_use]
    pub fn with_command_write_pacing(mut self, pacing: Duration) -> Self {
        self.command_write_pacing = pacing;
        self
    }

    /// Sets the per-write GATT timeout enforced by the controller actor (default `3 s`).
    ///
    /// Setting `Duration::ZERO` disables the actor-level write timeout (transport-level timeouts
    /// still apply).
    #[must_use]
    pub fn with_write_timeout(mut self, timeout: Duration) -> Self {
        self.write_timeout = timeout;
        self
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reconnect_policy_backoff_clamps_to_cooldown_and_max() {
        let policy = ReconnectPolicy::auto();
        assert_eq!(policy.delay_for_attempt(0), Duration::from_secs(1));
        assert_eq!(policy.delay_for_attempt(1), Duration::from_secs(2));
        assert_eq!(policy.delay_for_attempt(2), Duration::from_secs(4));
        assert_eq!(policy.delay_for_attempt(3), Duration::from_secs(8));
        assert_eq!(policy.delay_for_attempt(4), Duration::from_secs(15));
        assert_eq!(policy.delay_for_attempt(10), Duration::from_secs(15));
    }

    #[test]
    fn controller_config_builds_sensor_feature_masks() {
        let base = ControllerConfig::default();
        assert_eq!(base.feature_mask, None);

        let imu_only = ControllerConfig::default().with_imu(true);
        assert_eq!(
            imu_only.feature_mask,
            Some(FeatureMask::BUTTONS | FeatureMask::STICKS | FeatureMask::IMU)
        );

        let both = imu_only.with_mouse_sensor(true);
        assert_eq!(
            both.feature_mask,
            Some(
                FeatureMask::BUTTONS | FeatureMask::STICKS | FeatureMask::IMU | FeatureMask::MOUSE
            )
        );

        let cleared = both.with_imu(false);
        assert_eq!(
            cleared.feature_mask,
            Some(FeatureMask::BUTTONS | FeatureMask::STICKS | FeatureMask::MOUSE)
        );

        let all = ControllerConfig::default().with_all_sensors();
        assert_eq!(all.feature_mask, Some(FeatureMask::ALL));
        assert_eq!(
            ControllerConfig::default().write_timeout,
            Duration::from_secs(3)
        );
        assert_eq!(
            ControllerConfig::default()
                .with_write_timeout(Duration::from_millis(250))
                .write_timeout,
            Duration::from_millis(250)
        );
    }

    #[test]
    fn haptic_safety_enforces_max_pulses_interval_and_max_duration() {
        let safety = HapticSafetyConfig {
            max_pulses: 3,
            min_pulse_interval: Duration::from_millis(50),
            max_sequence_duration: Duration::from_millis(200),
        };

        // Clamps short interval up to 50ms and caps count at max_pulses=3.
        let burst = expand_haptic_pattern(
            &HapticPattern::Burst {
                preset: HapticPreset::Connect,
                count: 6,
                interval: Duration::from_millis(10),
            },
            safety,
        );
        assert_eq!(burst.len(), 3);
        assert_eq!(burst[0].1, Duration::from_millis(50));
        assert_eq!(burst[1].1, Duration::from_millis(50));
        assert_eq!(burst[2].1, Duration::ZERO);

        // Drops pulses whose onset would exceed max_sequence_duration (0ms, 150ms keep; 300ms dropped).
        let long_seq = expand_haptic_pattern(
            &HapticPattern::Burst {
                preset: HapticPreset::Connect,
                count: 5,
                interval: Duration::from_millis(150),
            },
            safety,
        );
        assert_eq!(long_seq.len(), 2);
        assert_eq!(long_seq[0].1, Duration::from_millis(150));

        // max_pulses = 0 completely inhibits haptic writes.
        let zero = expand_haptic_pattern(
            &HapticPattern::double_tap(),
            HapticSafetyConfig {
                max_pulses: 0,
                ..safety
            },
        );
        assert!(zero.is_empty());
    }

    #[test]
    fn led_pattern_helpers_compute_masks_and_clamped_intervals() {
        assert_eq!(led_mask_for(PlayerLedPattern::Off, true), 0x00);
        assert_eq!(led_mask_for(PlayerLedPattern::PlayerNumber(2), true), 0x03);
        let blink = PlayerLedPattern::Blink {
            mask: PlayerLedMask::LED_1 | PlayerLedMask::LED_4,
            off_mask: PlayerLedMask::LED_2,
            interval: Duration::from_millis(20),
        };
        assert_eq!(led_mask_for(blink, true), 0x09);
        assert_eq!(led_mask_for(blink, false), 0x02);

        // Blink intervals clamp to >= 100ms, keepalive clamps to >= 1s, Off yields None.
        assert_eq!(
            next_led_interval(Some(blink), None),
            Some(Duration::from_millis(100))
        );
        assert_eq!(
            next_led_interval(
                Some(PlayerLedPattern::Solid(PlayerLedMask::LED_1)),
                Some(Duration::from_millis(250))
            ),
            Some(Duration::from_secs(1))
        );
        assert_eq!(
            next_led_interval(Some(PlayerLedPattern::Off), Some(Duration::from_secs(5))),
            None
        );
    }
}
