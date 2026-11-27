//! Controller lifecycle, background actor loop, snapshot watch, and event streaming.

#[cfg(feature = "experimental-audio")]
use crate::audio::{AudioEvent, AudioSession};
use crate::bond::{BondResult, detect_local_bluetooth_address, generate_bond_keys};
use crate::error::Joy2Error;
#[cfg(feature = "nfc")]
use crate::nfc::{NfcEvent, NfcSession};
use crate::profile::ControllerProfile;
use crate::transport::{BleConnection, CharProperties, DeviceId, WriteMode};
use futures::StreamExt;
use futures::future::BoxFuture;
use joy2_input::{
    ChordRule, DeadzoneConfig, DialConfig, DirectionConfig, FactoryDeviceInfo,
    FactoryStickCalibration, GestureConfig, ImuConfig, InputEvent, InputPipeline,
    InputPipelineConfig, InputSnapshot, MouseConfig, Orientation, SpiFlashResponse,
    StickCalibration, StickSide,
};
#[cfg(feature = "nfc")]
use joy2_protocol::NfcProcessorState;
#[cfg(feature = "experimental-audio")]
use joy2_protocol::uuid::INPUT_PROCON2_HEADSET;
use joy2_protocol::uuid::{COMMAND_RESPONSE, COMMAND_WRITE, output_uuid_for, rumble_uuid_for};
#[cfg(feature = "experimental-audio")]
use joy2_protocol::{
    AudioConfig, HeadsetJackState, HeadsetOpusAssembler, decode_procon2_headset_report,
};
use joy2_protocol::{
    BtAddress, CMD_BLUETOOTH_PAIRING, Capabilities, DecodedInputReport, DeviceKind, FeatureMask,
    HD_RUMBLE2_BLE_PACKET_LEN, HapticPreset, HdRumble2Actuator, HdRumble2EncodeOptions,
    PlayerLedMask, PowerInfo, SPI_ADDR_FACTORY_DEVICE_INFO, SPI_ADDR_PRIMARY_STICK_CAL,
    SPI_ADDR_SECONDARY_STICK_CAL, SPI_LEN_FACTORY_DEVICE_INFO, SPI_LEN_STICK_CAL_READ,
    SUBCMD_BOND_CONFIRM_LTK, SUBCMD_BOND_EXCHANGE_ADDRESSES, SUBCMD_BOND_EXCHANGE_KEYS,
    SUBCMD_BOND_FINALISE, VendorResponseFrame, build_activate_features,
    build_bond_confirm_ltk_payload, build_bond_exchange_addresses_payload,
    build_bond_exchange_keys_payload, build_bond_finalise_payload, build_enable_hd_rumble,
    build_hd_rumble2_packet_for, build_hd_rumble2_stop_packet, build_play_haptic_preset,
    build_set_feature_mask, build_set_player_leds, build_spi_flash_read, build_vendor_91_command,
    decode_input_report, parse_bond_exchange_addresses_response,
};
use std::collections::VecDeque;
use std::sync::Arc;
use std::time::Duration;
use tokio::sync::{broadcast, mpsc, oneshot, watch};
use tokio::time::Instant;
use tracing::{debug, warn};
use uuid::Uuid;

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

fn expand_haptic_pattern(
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

const fn led_mask_for(pattern: PlayerLedPattern, blink_on: bool) -> u8 {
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

fn next_led_interval(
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

/// Connection lifecycle state of a [`Controller`].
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
    #[cfg_attr(feature = "serde", serde(default))]
    pub scan_before_connect: bool,
    /// Maximum BLE scan window per wake-wait reconnect cycle when [`ReconnectPolicy::scan_before_connect`]
    /// is enabled (default `10 s`).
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

/// Configuration for connecting and driving a [`Controller`].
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
}

/// Complete controller state snapshot published via [`tokio::sync::watch`].
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ControllerSnapshot {
    pub kind: DeviceKind,
    pub connection_state: ConnectionState,
    pub input: InputSnapshot,
}

/// Asynchronous controller event published on [`Controller::subscribe_events`].
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[non_exhaustive]
pub enum ControllerEvent {
    ConnectionStateChanged {
        from: ConnectionState,
        to: ConnectionState,
    },
    Input(InputEvent),
    PowerUpdated(PowerInfo),
    RawReport {
        characteristic: Uuid,
        report: DecodedInputReport,
        timestamp_us: u64,
    },
}

/// Factory analog stick calibration bounds loaded from SPI flash (`0x000130A8` / `0x000130E8`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct FactoryStickCalibrations {
    pub left: Option<StickCalibration>,
    pub right: Option<StickCalibration>,
}

pub(crate) type ReconnectFn =
    Arc<dyn Fn() -> BoxFuture<'static, Result<Box<dyn BleConnection>, Joy2Error>> + Send + Sync>;

enum PendingCommandReply {
    Spi {
        address: u32,
        reply: oneshot::Sender<Result<SpiFlashResponse, Joy2Error>>,
    },
    Vendor {
        cmd: u8,
        subcmd: u8,
        reply: oneshot::Sender<Result<VendorResponseFrame, Joy2Error>>,
    },
}

enum ActorCommand {
    Write {
        char_uuid: Uuid,
        data: Vec<u8>,
        mode: WriteMode,
        reply: oneshot::Sender<Result<(), Joy2Error>>,
    },
    SetFeatureMask {
        mask: FeatureMask,
        delay: Duration,
        reply: oneshot::Sender<Result<(), Joy2Error>>,
    },
    PlayHapticPattern {
        pattern: HapticPattern,
        reply: oneshot::Sender<Result<(), Joy2Error>>,
    },
    StopHaptics,
    InitHdRumble {
        reply: oneshot::Sender<Result<(), Joy2Error>>,
    },
    PlayHdRumbleTone {
        left: HdRumble2Actuator,
        right: Option<HdRumble2Actuator>,
        duration: Duration,
        options: HdRumble2EncodeOptions,
        reply: oneshot::Sender<Result<(), Joy2Error>>,
    },
    StopHdRumble {
        reply: oneshot::Sender<Result<(), Joy2Error>>,
    },
    SetPlayerLedPattern {
        pattern: PlayerLedPattern,
        reply: oneshot::Sender<Result<(), Joy2Error>>,
    },
    ReadSpiFlash {
        address: u32,
        length: u8,
        reply: oneshot::Sender<Result<SpiFlashResponse, Joy2Error>>,
    },
    SendVendorCommand {
        cmd: u8,
        subcmd: u8,
        payload: Vec<u8>,
        reply: oneshot::Sender<Result<VendorResponseFrame, Joy2Error>>,
    },
    #[cfg(feature = "experimental-audio")]
    EnableHeadsetAudio {
        reply: oneshot::Sender<Result<(), Joy2Error>>,
    },
    SetStickCalibration {
        side: StickSide,
        calibration: StickCalibration,
    },
    RecenterImu,
    ExportProfile {
        reply: oneshot::Sender<ControllerProfile>,
    },
    Disconnect {
        clear_outputs: bool,
        reply: oneshot::Sender<Result<(), Joy2Error>>,
    },
}

/// Executes the verified two-step `0x0C 0x91` sensor/feature activation sequence on `COMMAND_WRITE`.
pub(crate) async fn activate_feature_mask_on_conn(
    conn: &mut dyn BleConnection,
    mask: FeatureMask,
    delay: Duration,
) -> Result<(), Joy2Error> {
    let step1 = build_set_feature_mask(mask);
    conn.write(COMMAND_WRITE, &step1, WriteMode::WithoutResponse)
        .await?;
    if !delay.is_zero() {
        tokio::time::sleep(delay).await;
    }
    let step2 = build_activate_features(mask);
    conn.write(COMMAND_WRITE, &step2, WriteMode::WithoutResponse)
        .await?;
    Ok(())
}

/// Handle to a connected Switch 2 controller running an asynchronous input pipeline.
#[derive(Clone)]
pub struct Controller {
    id: DeviceId,
    kind: DeviceKind,
    capabilities: Capabilities,
    feature_activation_delay: Duration,
    snapshot_rx: watch::Receiver<ControllerSnapshot>,
    event_tx: broadcast::Sender<ControllerEvent>,
    cmd_tx: mpsc::Sender<ActorCommand>,
    #[cfg(feature = "nfc")]
    nfc_state_rx: watch::Receiver<NfcProcessorState>,
    #[cfg(feature = "nfc")]
    nfc_tx: broadcast::Sender<NfcEvent>,
    #[cfg(feature = "experimental-audio")]
    audio_jack_rx: watch::Receiver<HeadsetJackState>,
    #[cfg(feature = "experimental-audio")]
    audio_tx: broadcast::Sender<AudioEvent>,
}

impl Controller {
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn spawn(
        id: DeviceId,
        kind: DeviceKind,
        input_uuid: Uuid,
        has_command_response: bool,
        #[cfg_attr(not(feature = "experimental-audio"), allow(unused_variables))]
        has_headset_input: bool,
        conn: Box<dyn BleConnection>,
        config: ControllerConfig,
        reconnect_fn: Option<ReconnectFn>,
    ) -> (Self, broadcast::Receiver<ControllerEvent>) {
        let pipeline = InputPipeline::new(kind, config.input.clone());
        let initial_snapshot = ControllerSnapshot {
            kind,
            connection_state: ConnectionState::Connected,
            input: pipeline.snapshot().clone(),
        };

        let (snapshot_tx, snapshot_rx) = watch::channel(initial_snapshot);
        let (event_tx, initial_event_rx) =
            broadcast::channel(config.event_channel_capacity.max(16));
        let (cmd_tx, cmd_rx) = mpsc::channel(32);

        #[cfg(feature = "nfc")]
        let (nfc_state_tx, nfc_state_rx) = watch::channel(NfcProcessorState::Idle);
        #[cfg(feature = "nfc")]
        let (nfc_tx, _) = broadcast::channel(64);
        #[cfg(feature = "experimental-audio")]
        let (audio_jack_tx, audio_jack_rx) = watch::channel(HeadsetJackState::Disconnected);
        #[cfg(feature = "experimental-audio")]
        let (audio_tx, _) = broadcast::channel(256);

        let handle = Self {
            id: id.clone(),
            kind,
            capabilities: kind.capabilities(),
            feature_activation_delay: config.feature_activation_delay,
            snapshot_rx,
            event_tx: event_tx.clone(),
            cmd_tx,
            #[cfg(feature = "nfc")]
            nfc_state_rx,
            #[cfg(feature = "nfc")]
            nfc_tx: nfc_tx.clone(),
            #[cfg(feature = "experimental-audio")]
            audio_jack_rx,
            #[cfg(feature = "experimental-audio")]
            audio_tx: audio_tx.clone(),
        };

        tokio::spawn(run_controller_actor(
            id,
            kind,
            input_uuid,
            has_command_response,
            has_headset_input,
            conn,
            pipeline,
            config,
            reconnect_fn,
            snapshot_tx,
            event_tx,
            cmd_rx,
            #[cfg(feature = "nfc")]
            nfc_state_tx,
            #[cfg(feature = "nfc")]
            nfc_tx,
            #[cfg(feature = "experimental-audio")]
            audio_jack_tx,
            #[cfg(feature = "experimental-audio")]
            audio_tx,
        ));

        (handle, initial_event_rx)
    }

    #[must_use]
    pub fn id(&self) -> &DeviceId {
        &self.id
    }

    #[must_use]
    pub const fn kind(&self) -> DeviceKind {
        self.kind
    }

    #[must_use]
    pub const fn capabilities(&self) -> Capabilities {
        self.capabilities
    }

    /// Returns a cloned copy of the latest [`ControllerSnapshot`].
    #[must_use]
    pub fn snapshot(&self) -> ControllerSnapshot {
        self.snapshot_rx.borrow().clone()
    }

    /// Subscribes to latest-state snapshot changes.
    #[must_use]
    pub fn subscribe_snapshot(&self) -> watch::Receiver<ControllerSnapshot> {
        self.snapshot_rx.clone()
    }

    /// Subscribes to the controller's asynchronous [`ControllerEvent`] stream.
    #[must_use]
    pub fn subscribe_events(&self) -> broadcast::Receiver<ControllerEvent> {
        self.event_tx.subscribe()
    }

    /// Writes raw bytes to a GATT characteristic through the serialized actor command queue.
    pub async fn send_raw_command(
        &self,
        char_uuid: Uuid,
        data: Vec<u8>,
        mode: WriteMode,
    ) -> Result<(), Joy2Error> {
        let (reply_tx, reply_rx) = oneshot::channel();
        self.cmd_tx
            .send(ActorCommand::Write {
                char_uuid,
                data,
                mode,
                reply: reply_tx,
            })
            .await
            .map_err(|_| Joy2Error::Disconnected("controller actor closed".into()))?;
        reply_rx
            .await
            .map_err(|_| Joy2Error::Disconnected("controller actor dropped reply".into()))?
    }

    /// Runs the two-step `0x0C 0x91` feature activation sequence on the active controller connection.
    pub async fn set_feature_mask(&self, mask: FeatureMask) -> Result<(), Joy2Error> {
        let (reply_tx, reply_rx) = oneshot::channel();
        self.cmd_tx
            .send(ActorCommand::SetFeatureMask {
                mask,
                delay: self.feature_activation_delay,
                reply: reply_tx,
            })
            .await
            .map_err(|_| Joy2Error::Disconnected("controller actor closed".into()))?;
        reply_rx
            .await
            .map_err(|_| Joy2Error::Disconnected("controller actor dropped reply".into()))?
    }

    /// Sets the 4-bit player LED mask (bits `0..=3`) using `0x09 0x91`.
    pub async fn set_player_leds(&self, led_mask: u8) -> Result<(), Joy2Error> {
        self.set_player_led_pattern(PlayerLedPattern::Solid(PlayerLedMask::from_bits_retain(
            led_mask,
        )))
        .await
    }

    /// Sets the 4 player LEDs using a typed [`PlayerLedMask`].
    pub async fn set_player_led_mask(&self, mask: PlayerLedMask) -> Result<(), Joy2Error> {
        self.set_player_leds(mask.bits()).await
    }

    /// Applies a player LED pattern (`Off`, `Solid`, `PlayerNumber`, or `Blink`) via `0x09 0x91`.
    pub async fn set_player_led_pattern(&self, pattern: PlayerLedPattern) -> Result<(), Joy2Error> {
        if self.capabilities.player_led_count == 0 {
            return Err(Joy2Error::UnsupportedCapability("player_leds"));
        }
        let (reply_tx, reply_rx) = oneshot::channel();
        self.cmd_tx
            .send(ActorCommand::SetPlayerLedPattern {
                pattern,
                reply: reply_tx,
            })
            .await
            .map_err(|_| Joy2Error::Disconnected("controller actor closed".into()))?;
        reply_rx
            .await
            .map_err(|_| Joy2Error::Disconnected("controller actor dropped reply".into()))?
    }

    /// Triggers a built-in HD Rumble 2 haptic preset (`0x0A 0x91`).
    pub async fn play_haptic_preset(&self, sample_id: u8) -> Result<(), Joy2Error> {
        if !self.capabilities.has_haptics {
            return Err(Joy2Error::UnsupportedCapability("haptics"));
        }
        self.send_raw_command(
            COMMAND_WRITE,
            build_play_haptic_preset(sample_id).to_vec(),
            WriteMode::WithoutResponse,
        )
        .await
    }

    /// Triggers a built-in HD Rumble 2 preset using a typed [`HapticPreset`].
    pub async fn play_haptic(&self, preset: HapticPreset) -> Result<(), Joy2Error> {
        self.play_haptic_preset(preset.sample_id()).await
    }

    /// Plays an asynchronous [`HapticPattern`] bounded by [`ControllerConfig::haptic_safety`].
    ///
    /// Any previously queued haptic sequence is replaced, and pending pulses are automatically
    /// cancelled on [`Controller::stop_haptics`], disconnection, or actor drop.
    pub async fn play_haptic_pattern(&self, pattern: HapticPattern) -> Result<(), Joy2Error> {
        if !self.capabilities.has_haptics {
            return Err(Joy2Error::UnsupportedCapability("haptics"));
        }
        let (reply_tx, reply_rx) = oneshot::channel();
        self.cmd_tx
            .send(ActorCommand::PlayHapticPattern {
                pattern,
                reply: reply_tx,
            })
            .await
            .map_err(|_| Joy2Error::Disconnected("controller actor closed".into()))?;
        reply_rx
            .await
            .map_err(|_| Joy2Error::Disconnected("controller actor dropped reply".into()))?
    }

    /// Cancels any pending scheduled pulses from a previous [`Controller::play_haptic_pattern`] call.
    pub async fn stop_haptics(&self) -> Result<(), Joy2Error> {
        if !self.capabilities.has_haptics {
            return Err(Joy2Error::UnsupportedCapability("haptics"));
        }
        self.cmd_tx
            .send(ActorCommand::StopHaptics)
            .await
            .map_err(|_| Joy2Error::Disconnected("controller actor closed".into()))
    }

    /// Sends the `0x0A 0x91 0x01 0x08` command enabling raw continuous HD Rumble 2 waveform streaming
    /// (`` `[実機検証済み (Joy-Con 2 L/R)]` ``).
    pub async fn enable_hd_rumble(&self) -> Result<(), Joy2Error> {
        if !self.capabilities.has_haptics {
            return Err(Joy2Error::UnsupportedCapability("haptics"));
        }
        self.send_raw_command(
            COMMAND_WRITE,
            build_enable_hd_rumble().to_vec(),
            WriteMode::WithoutResponse,
        )
        .await
    }

    /// Initializes the raw continuous HD Rumble 2 subsystem (`0x07 91 01 01` + `0x0A 91 01 08`)
    /// through paced `COMMAND_WRITE` framing and remembers enabled state across automatic reconnects
    /// (`` `[実機検証済み (Joy-Con 2 L/R)]` ``).
    pub async fn init_hd_rumble(&self) -> Result<(), Joy2Error> {
        if !self.capabilities.has_haptics {
            return Err(Joy2Error::UnsupportedCapability("haptics"));
        }
        let (reply_tx, reply_rx) = oneshot::channel();
        self.cmd_tx
            .send(ActorCommand::InitHdRumble { reply: reply_tx })
            .await
            .map_err(|_| Joy2Error::Disconnected("controller actor closed".into()))?;
        reply_rx
            .await
            .map_err(|_| Joy2Error::Disconnected("controller actor dropped reply".into()))?
    }

    /// Plays a continuous HD Rumble 2 tone/chord (`actuator`) for up to `duration` (clamped to `2 s`),
    /// auto-initializing HD Rumble 2 if needed, refreshing frames cleanly, and sending an automatic
    /// stop packet when `duration` expires or [`Controller::sleep_and_disconnect`] is called
    /// (`` `[実機検証済み (Joy-Con 2 L/R)]` ``).
    pub async fn play_hd_rumble_tone(
        &self,
        actuator: HdRumble2Actuator,
        duration: Duration,
    ) -> Result<(), Joy2Error> {
        self.play_hd_rumble_with_options(
            actuator,
            None,
            duration,
            HdRumble2EncodeOptions::default(),
        )
        .await
    }

    /// Plays distinct `left` and `right` HD Rumble 2 actuator waveforms (used on Pro Controller 2;
    /// Joy-Con 2 (L) uses `left` and Joy-Con 2 (R) uses `right`) for up to `duration` (`<= 2 s`)
    /// with automatic stop on lease expiry.
    pub async fn play_hd_rumble_dual(
        &self,
        left: HdRumble2Actuator,
        right: HdRumble2Actuator,
        duration: Duration,
    ) -> Result<(), Joy2Error> {
        self.play_hd_rumble_with_options(
            left,
            Some(right),
            duration,
            HdRumble2EncodeOptions::default(),
        )
        .await
    }

    /// Plays a bounded continuous HD Rumble 2 waveform with explicit [`HdRumble2EncodeOptions`],
    /// auto-initializing and automatically sending a stop frame upon lease expiry (`<= 2 s`).
    pub async fn play_hd_rumble_with_options(
        &self,
        left: HdRumble2Actuator,
        right: Option<HdRumble2Actuator>,
        duration: Duration,
        options: HdRumble2EncodeOptions,
    ) -> Result<(), Joy2Error> {
        if !self.capabilities.has_haptics {
            return Err(Joy2Error::UnsupportedCapability("haptics"));
        }
        let (reply_tx, reply_rx) = oneshot::channel();
        self.cmd_tx
            .send(ActorCommand::PlayHdRumbleTone {
                left,
                right,
                duration,
                options,
                reply: reply_tx,
            })
            .await
            .map_err(|_| Joy2Error::Disconnected("controller actor closed".into()))?;
        reply_rx
            .await
            .map_err(|_| Joy2Error::Disconnected("controller actor dropped reply".into()))?
    }

    /// Immediately stops any active continuous HD Rumble 2 playback and transmits a stop packet.
    pub async fn stop_hd_rumble(&self) -> Result<(), Joy2Error> {
        if !self.capabilities.has_haptics {
            return Err(Joy2Error::UnsupportedCapability("haptics"));
        }
        let (reply_tx, reply_rx) = oneshot::channel();
        self.cmd_tx
            .send(ActorCommand::StopHdRumble { reply: reply_tx })
            .await
            .map_err(|_| Joy2Error::Disconnected("controller actor closed".into()))?;
        reply_rx
            .await
            .map_err(|_| Joy2Error::Disconnected("controller actor dropped reply".into()))?
    }

    /// Writes a 42-byte raw HD Rumble 2 waveform packet directly to the controller's dedicated
    /// `0x0012` rumble characteristic (`RUMBLE_*`), bypassing `COMMAND_WRITE` pacing
    /// (`` `[実機検証済み (Joy-Con 2 L/R)]` ``).
    pub async fn write_hd_rumble(
        &self,
        packet: [u8; HD_RUMBLE2_BLE_PACKET_LEN],
    ) -> Result<(), Joy2Error> {
        if !self.capabilities.has_haptics {
            return Err(Joy2Error::UnsupportedCapability("haptics"));
        }
        let char_uuid =
            rumble_uuid_for(self.kind).ok_or(Joy2Error::UnsupportedCapability("hd_rumble_uuid"))?;
        self.send_raw_command(char_uuid, packet.to_vec(), WriteMode::WithoutResponse)
            .await
    }

    /// Sends a SPI flash read request (`0x02 0x91`) for `length` bytes starting at `address`
    /// without awaiting the asynchronous notification response.
    pub async fn request_spi_flash_read(&self, address: u32, length: u8) -> Result<(), Joy2Error> {
        self.send_raw_command(
            COMMAND_WRITE,
            build_spi_flash_read(address, length).to_vec(),
            WriteMode::WithoutResponse,
        )
        .await
    }

    /// Reads `length` bytes from controller SPI flash at `address` and awaits the matching
    /// [`COMMAND_RESPONSE`] notification (with a 2-second timeout).
    pub async fn read_spi_flash(
        &self,
        address: u32,
        length: u8,
    ) -> Result<SpiFlashResponse, Joy2Error> {
        let (reply_tx, reply_rx) = oneshot::channel();
        self.cmd_tx
            .send(ActorCommand::ReadSpiFlash {
                address,
                length,
                reply: reply_tx,
            })
            .await
            .map_err(|_| Joy2Error::Disconnected("controller actor closed".into()))?;
        tokio::time::timeout(Duration::from_secs(2), reply_rx)
            .await
            .map_err(|_| {
                Joy2Error::Timeout(format!(
                    "SPI flash read timed out at addr={address:#010x} len={length}"
                ))
            })?
            .map_err(|_| Joy2Error::Disconnected("controller actor dropped reply".into()))?
    }

    /// Reads and parses factory identity, PID/VID, and RGB colors from SPI flash `0x00013000`.
    pub async fn read_factory_info(&self) -> Result<FactoryDeviceInfo, Joy2Error> {
        let resp = self
            .read_spi_flash(SPI_ADDR_FACTORY_DEVICE_INFO, SPI_LEN_FACTORY_DEVICE_INFO)
            .await?;
        Ok(FactoryDeviceInfo::parse(&resp.data)?)
    }

    /// Reads factory analog stick calibration bounds (`0x000130A8` / `0x000130E8`) for this controller.
    pub async fn read_factory_stick_calibration(
        &self,
    ) -> Result<FactoryStickCalibrations, Joy2Error> {
        match self.kind {
            DeviceKind::JoyCon2Left => {
                let primary = self
                    .read_spi_flash(SPI_ADDR_PRIMARY_STICK_CAL, SPI_LEN_STICK_CAL_READ)
                    .await?;
                let left = FactoryStickCalibration::parse(&primary.data)?.map(Into::into);
                Ok(FactoryStickCalibrations { left, right: None })
            }
            DeviceKind::JoyCon2Right => {
                let primary = self
                    .read_spi_flash(SPI_ADDR_PRIMARY_STICK_CAL, SPI_LEN_STICK_CAL_READ)
                    .await?;
                let mut right = FactoryStickCalibration::parse(&primary.data)?.map(Into::into);
                if right.is_none() {
                    let secondary = self
                        .read_spi_flash(SPI_ADDR_SECONDARY_STICK_CAL, SPI_LEN_STICK_CAL_READ)
                        .await?;
                    right = FactoryStickCalibration::parse(&secondary.data)?.map(Into::into);
                }
                Ok(FactoryStickCalibrations { left: None, right })
            }
            DeviceKind::ProController2 => {
                let primary = self
                    .read_spi_flash(SPI_ADDR_PRIMARY_STICK_CAL, SPI_LEN_STICK_CAL_READ)
                    .await?;
                let secondary = self
                    .read_spi_flash(SPI_ADDR_SECONDARY_STICK_CAL, SPI_LEN_STICK_CAL_READ)
                    .await?;
                let left = FactoryStickCalibration::parse(&primary.data)?.map(Into::into);
                let right = FactoryStickCalibration::parse(&secondary.data)?.map(Into::into);
                Ok(FactoryStickCalibrations { left, right })
            }
            DeviceKind::Unknown | _ => Err(Joy2Error::UnsupportedCapability(
                "factory_stick_calibration",
            )),
        }
    }

    /// Updates analog stick calibration bounds on the active [`InputPipeline`].
    pub async fn set_stick_calibration(
        &self,
        side: StickSide,
        calibration: StickCalibration,
    ) -> Result<(), Joy2Error> {
        self.cmd_tx
            .send(ActorCommand::SetStickCalibration { side, calibration })
            .await
            .map_err(|_| Joy2Error::Disconnected("controller actor closed".into()))
    }

    /// Reads factory analog stick calibration from SPI flash and applies any present stick bounds
    /// to the active [`InputPipeline`].
    pub async fn apply_factory_stick_calibration(
        &self,
    ) -> Result<FactoryStickCalibrations, Joy2Error> {
        let cals = self.read_factory_stick_calibration().await?;
        if let Some(left) = cals.left {
            self.set_stick_calibration(StickSide::Left, left).await?;
        }
        if let Some(right) = cals.right {
            self.set_stick_calibration(StickSide::Right, right).await?;
        }
        Ok(cals)
    }

    /// Writes a device-specific Output report payload (`output_uuid_for(self.kind())`, `WriteWithoutResponse`).
    pub async fn send_output_report(&self, data: Vec<u8>) -> Result<(), Joy2Error> {
        let Some(uuid) = output_uuid_for(self.kind) else {
            return Err(Joy2Error::UnsupportedCapability("output_report"));
        };
        self.send_raw_command(uuid, data, WriteMode::WithoutResponse)
            .await
    }

    /// Sends a generic `0x91` vendor command (`cmd`, `subcmd`, `payload`) on [`COMMAND_WRITE`]
    /// and awaits the matching [`VendorResponseFrame`] notification on [`COMMAND_RESPONSE`]
    /// (with a 2-second timeout).
    pub async fn send_vendor_91_command(
        &self,
        cmd: u8,
        subcmd: u8,
        payload: &[u8],
    ) -> Result<VendorResponseFrame, Joy2Error> {
        let (reply_tx, reply_rx) = oneshot::channel();
        self.cmd_tx
            .send(ActorCommand::SendVendorCommand {
                cmd,
                subcmd,
                payload: payload.to_vec(),
                reply: reply_tx,
            })
            .await
            .map_err(|_| Joy2Error::Disconnected("controller actor closed".into()))?;
        tokio::time::timeout(Duration::from_secs(2), reply_rx)
            .await
            .map_err(|_| {
                Joy2Error::Timeout(format!(
                    "vendor 0x91 command timed out (cmd={cmd:#04x}, subcmd={subcmd:#04x})"
                ))
            })?
            .map_err(|_| Joy2Error::Disconnected("controller actor dropped reply".into()))?
    }

    /// Runs the 4-step `0x15` pseudo-OOB bonding sequence (`0x01 -> 0x04 -> 0x02 -> 0x03`) with
    /// caller-supplied 16-byte keys so pressing any button wakes and reconnects to `host`
    /// without holding SYNC (`` `[実機検証済み]` ``).
    ///
    /// Note: Switch 2 controllers retain only one active host bond; bonding replaces the
    /// previous console/PC host until the controller is re-synced to another host.
    pub async fn bond_to_host_with_keys(
        &self,
        host: BtAddress,
        key1: [u8; 16],
        key2: [u8; 16],
    ) -> Result<BondResult, Joy2Error> {
        if host.is_zero() {
            return Err(Joy2Error::HandshakeFailed(
                "cannot bond controller to all-zero Bluetooth address".into(),
            ));
        }
        let step1_resp = self
            .send_vendor_91_command(
                CMD_BLUETOOTH_PAIRING,
                SUBCMD_BOND_EXCHANGE_ADDRESSES,
                &build_bond_exchange_addresses_payload(host),
            )
            .await?;
        let controller_address = parse_bond_exchange_addresses_response(&step1_resp);

        self.send_vendor_91_command(
            CMD_BLUETOOTH_PAIRING,
            SUBCMD_BOND_EXCHANGE_KEYS,
            &build_bond_exchange_keys_payload(key1),
        )
        .await?;

        self.send_vendor_91_command(
            CMD_BLUETOOTH_PAIRING,
            SUBCMD_BOND_CONFIRM_LTK,
            &build_bond_confirm_ltk_payload(key2),
        )
        .await?;

        self.send_vendor_91_command(
            CMD_BLUETOOTH_PAIRING,
            SUBCMD_BOND_FINALISE,
            &build_bond_finalise_payload(),
        )
        .await?;

        Ok(BondResult {
            host_address: host,
            controller_address,
        })
    }

    /// Bonds this controller to `host` using freshly generated random keys so subsequent button
    /// presses wake and advertise for `host` without holding SYNC
    /// (`` `[実機検証済み]` ``).
    pub async fn bond_to_host(&self, host: BtAddress) -> Result<BondResult, Joy2Error> {
        let (key1, key2) = generate_bond_keys();
        self.bond_to_host_with_keys(host, key1, key2).await
    }

    /// Detects the local host Bluetooth adapter address and bonds this controller to it
    /// (`` `[実機検証済み]` ``).
    pub async fn bond_to_this_host(&self) -> Result<BondResult, Joy2Error> {
        let host = tokio::task::spawn_blocking(detect_local_bluetooth_address)
            .await
            .map_err(|e| Joy2Error::Transport(format!("host BT detection task failed: {e}")))??;
        self.bond_to_host(host).await
    }

    /// Opens an [`NfcSession`] handle to monitor NFC processor states and send raw `0x91` tag
    /// commands (`Joy-Con 2 (R)` and `Pro Controller 2` only).
    #[cfg(feature = "nfc")]
    pub fn nfc(&self) -> Result<NfcSession, Joy2Error> {
        if !self.capabilities.has_nfc {
            return Err(Joy2Error::UnsupportedCapability("nfc"));
        }
        Ok(NfcSession::new(
            self.clone(),
            self.nfc_state_rx.clone(),
            self.nfc_tx.clone(),
        ))
    }

    /// Opens an experimental [`AudioSession`] handle for Pro Controller 2 3.5mm headset audio.
    #[cfg(feature = "experimental-audio")]
    pub fn audio(&self) -> Result<AudioSession, Joy2Error> {
        if !self.capabilities.has_audio_jack {
            return Err(Joy2Error::UnsupportedCapability("audio_jack"));
        }
        Ok(AudioSession::new(
            self.clone(),
            self.audio_jack_rx.clone(),
            self.audio_tx.clone(),
            AudioConfig::default(),
        ))
    }

    #[cfg(feature = "experimental-audio")]
    pub(crate) async fn enable_headset_audio_stream(&self) -> Result<(), Joy2Error> {
        if !self.capabilities.has_audio_jack {
            return Err(Joy2Error::UnsupportedCapability("audio_jack"));
        }
        let (reply_tx, reply_rx) = oneshot::channel();
        self.cmd_tx
            .send(ActorCommand::EnableHeadsetAudio { reply: reply_tx })
            .await
            .map_err(|_| Joy2Error::Disconnected("controller actor closed".into()))?;
        reply_rx
            .await
            .map_err(|_| Joy2Error::Disconnected("controller actor dropped reply".into()))?
    }

    /// Re-zeros the IMU attitude processor around the current physical controller orientation.
    pub async fn recenter_imu(&self) -> Result<(), Joy2Error> {
        if !self.capabilities.has_imu {
            return Err(Joy2Error::UnsupportedCapability("imu"));
        }
        self.cmd_tx
            .send(ActorCommand::RecenterImu)
            .await
            .map_err(|_| Joy2Error::Disconnected("controller actor closed".into()))
    }

    /// Exports the controller's active calibration and configuration profile, optionally fetching
    /// [`FactoryDeviceInfo`] from SPI flash `0x00013000`.
    pub async fn export_profile(
        &self,
        include_factory_info: bool,
    ) -> Result<ControllerProfile, Joy2Error> {
        let (reply_tx, reply_rx) = oneshot::channel();
        self.cmd_tx
            .send(ActorCommand::ExportProfile { reply: reply_tx })
            .await
            .map_err(|_| Joy2Error::Disconnected("controller actor closed".into()))?;
        let mut profile = reply_rx
            .await
            .map_err(|_| Joy2Error::Disconnected("controller actor dropped reply".into()))?;
        if include_factory_info {
            profile.factory_info = Some(self.read_factory_info().await?);
        }
        Ok(profile)
    }

    /// Clears active LEDs/haptics, flushes active inputs via failsafe, and closes the BLE link
    /// cleanly so the controller enters native low-power standby.
    pub async fn sleep_and_disconnect(&self) -> Result<(), Joy2Error> {
        let (reply_tx, reply_rx) = oneshot::channel();
        if self
            .cmd_tx
            .send(ActorCommand::Disconnect {
                clear_outputs: true,
                reply: reply_tx,
            })
            .await
            .is_err()
        {
            return Ok(());
        }
        reply_rx.await.unwrap_or(Ok(()))
    }

    /// Gracefully disconnects the controller and flushes all active inputs via failsafe.
    pub async fn disconnect(&self) -> Result<(), Joy2Error> {
        let (reply_tx, reply_rx) = oneshot::channel();
        if self
            .cmd_tx
            .send(ActorCommand::Disconnect {
                clear_outputs: false,
                reply: reply_tx,
            })
            .await
            .is_err()
        {
            return Ok(());
        }
        reply_rx.await.unwrap_or(Ok(()))
    }
}

fn build_exported_profile(
    id: &DeviceId,
    kind: DeviceKind,
    pipeline: &InputPipeline,
    config: &ControllerConfig,
    feature_mask: Option<FeatureMask>,
) -> ControllerProfile {
    ControllerProfile {
        device_id: id.clone(),
        kind,
        factory_info: None,
        left_calibration: pipeline.stick_calibration(StickSide::Left),
        right_calibration: pipeline.stick_calibration(StickSide::Right),
        orientation: config.input.orientation,
        mouse: config.input.mouse,
        imu: config.input.imu,
        feature_mask,
    }
}

const MAX_HD_RUMBLE_LEASE: Duration = Duration::from_secs(2);
const HD_RUMBLE_TICK_INTERVAL: Duration = Duration::from_millis(20);

struct HdRumbleLeaseRequest {
    left: HdRumble2Actuator,
    right: Option<HdRumble2Actuator>,
    duration: Duration,
    options: HdRumble2EncodeOptions,
}

#[derive(Default)]
struct HdRumbleLeaseState {
    enabled_ever: bool,
    enabled_this_conn: bool,
    seq: u8,
    active: bool,
    target: Option<(
        HdRumble2Actuator,
        Option<HdRumble2Actuator>,
        HdRumble2EncodeOptions,
    )>,
    lease_until: Option<Instant>,
    next_tick: Option<Instant>,
}

impl HdRumbleLeaseState {
    async fn ensure_init(
        &mut self,
        conn: &mut dyn BleConnection,
        last_cmd_write_at: &mut Option<Instant>,
        pacing: Duration,
    ) -> Result<(), Joy2Error> {
        if self.enabled_this_conn {
            return Ok(());
        }
        let step0 = build_vendor_91_command(0x07, 0x01, &[]);
        write_command_paced(conn, last_cmd_write_at, pacing, &step0).await?;
        let step1 = build_enable_hd_rumble();
        write_command_paced(conn, last_cmd_write_at, pacing, &step1).await?;
        self.enabled_ever = true;
        self.enabled_this_conn = true;
        Ok(())
    }

    async fn write_current_frame(
        &mut self,
        conn: &mut dyn BleConnection,
        kind: DeviceKind,
    ) -> Result<(), Joy2Error> {
        let Some((left, right_opt, options)) = self.target else {
            return Ok(());
        };
        let rumble_uuid =
            rumble_uuid_for(kind).ok_or(Joy2Error::UnsupportedCapability("hd_rumble_uuid"))?;
        let pkt =
            build_hd_rumble2_packet_for(kind, left, right_opt.unwrap_or(left), self.seq, options);
        self.seq = (self.seq + 1) & 0x0F;
        conn.write(rumble_uuid, &pkt, WriteMode::WithoutResponse)
            .await
    }

    async fn start_lease(
        &mut self,
        conn: &mut dyn BleConnection,
        kind: DeviceKind,
        last_cmd_write_at: &mut Option<Instant>,
        pacing: Duration,
        req: HdRumbleLeaseRequest,
    ) -> Result<(), Joy2Error> {
        if req.duration.is_zero() {
            return self.stop(conn, kind).await;
        }
        self.ensure_init(conn, last_cmd_write_at, pacing).await?;
        let now = Instant::now();
        let clamped = req.duration.min(MAX_HD_RUMBLE_LEASE);
        let until = now + clamped;
        self.target = Some((req.left, req.right, req.options));
        self.active = true;
        self.lease_until = Some(until);
        self.write_current_frame(conn, kind).await?;
        self.next_tick = Some((now + HD_RUMBLE_TICK_INTERVAL).min(until));
        Ok(())
    }

    async fn tick(
        &mut self,
        conn: &mut dyn BleConnection,
        kind: DeviceKind,
    ) -> Result<(), Joy2Error> {
        let Some(until) = self.lease_until else {
            self.next_tick = None;
            return Ok(());
        };
        let now = Instant::now();
        if now >= until {
            return self.stop(conn, kind).await;
        }
        self.write_current_frame(conn, kind).await?;
        self.next_tick = Some((now + HD_RUMBLE_TICK_INTERVAL).min(until));
        Ok(())
    }

    async fn stop(
        &mut self,
        conn: &mut dyn BleConnection,
        kind: DeviceKind,
    ) -> Result<(), Joy2Error> {
        let was_active = self.active;
        self.active = false;
        self.target = None;
        self.lease_until = None;
        self.next_tick = None;
        if !was_active {
            return Ok(());
        }
        let rumble_uuid =
            rumble_uuid_for(kind).ok_or(Joy2Error::UnsupportedCapability("hd_rumble_uuid"))?;
        let pkt = build_hd_rumble2_stop_packet(kind, self.seq);
        self.seq = (self.seq + 1) & 0x0F;
        conn.write(rumble_uuid, &pkt, WriteMode::WithoutResponse)
            .await
    }

    fn on_link_down(&mut self) {
        self.enabled_this_conn = false;
        self.active = false;
        self.target = None;
        self.lease_until = None;
        self.next_tick = None;
    }
}

#[allow(clippy::too_many_arguments)]
async fn run_controller_actor(
    id: DeviceId,
    kind: DeviceKind,
    input_uuid: Uuid,
    has_command_response: bool,
    #[cfg_attr(not(feature = "experimental-audio"), allow(unused_variables))]
    initial_headset_input: bool,
    mut conn: Box<dyn BleConnection>,
    mut pipeline: InputPipeline,
    config: ControllerConfig,
    reconnect_fn: Option<ReconnectFn>,
    snapshot_tx: watch::Sender<ControllerSnapshot>,
    event_tx: broadcast::Sender<ControllerEvent>,
    mut cmd_rx: mpsc::Receiver<ActorCommand>,
    #[cfg(feature = "nfc")] nfc_state_tx: watch::Sender<NfcProcessorState>,
    #[cfg(feature = "nfc")] nfc_tx: broadcast::Sender<NfcEvent>,
    #[cfg(feature = "experimental-audio")] audio_jack_tx: watch::Sender<HeadsetJackState>,
    #[cfg(feature = "experimental-audio")] audio_tx: broadcast::Sender<AudioEvent>,
) {
    let start = Instant::now();
    let mut conn_state = ConnectionState::Connected;
    let mut last_power: Option<PowerInfo> = None;
    let mut active_feature_mask = config.feature_mask;
    let mut cmd_response_subscribed = has_command_response;
    #[cfg(feature = "experimental-audio")]
    let mut has_headset_input = initial_headset_input;
    #[cfg(feature = "experimental-audio")]
    let mut headset_stream_enabled = false;
    #[cfg(feature = "experimental-audio")]
    let mut opus_assembler = HeadsetOpusAssembler::new();
    let mut pending_cmds: VecDeque<PendingCommandReply> = VecDeque::new();
    let mut haptic_queue: VecDeque<(HapticPreset, Duration)> = VecDeque::new();
    let mut next_haptic_at: Option<Instant> = None;
    let mut led_pattern: Option<PlayerLedPattern> = None;
    let mut led_blink_on = true;
    let mut next_led_at: Option<Instant> = None;
    let mut last_cmd_write_at: Option<Instant> = None;
    let mut hd_rumble = HdRumbleLeaseState::default();

    let mut notif_stream = match conn.notifications().await {
        Ok(s) => s,
        Err(err) => {
            warn!(id = %id, "failed to acquire notification stream: {err}");
            let now_us = start.elapsed().as_micros() as u64;
            flush_failsafe_and_publish(
                kind,
                ConnectionState::Disconnected,
                now_us,
                &mut pipeline,
                &snapshot_tx,
                &event_tx,
            );
            let _ = conn.disconnect().await;
            return;
        }
    };

    if kind.capabilities().player_led_count > 0
        && let Some(pat) = config.initial_led_pattern
    {
        led_pattern = Some(pat);
        led_blink_on = true;
        let frame = build_set_player_leds(led_mask_for(pat, true));
        let _ = write_command_paced(
            conn.as_mut(),
            &mut last_cmd_write_at,
            config.command_write_pacing,
            &frame,
        )
        .await;
        next_led_at = next_led_interval(led_pattern, config.keepalive_led_interval)
            .map(|d| Instant::now() + d);
    }

    'session: loop {
        let mut disconnect_reply: Option<oneshot::Sender<Result<(), Joy2Error>>> = None;
        let mut manual_stop = false;

        loop {
            let next_sleep = pipeline.next_deadline_us().map(|deadline_us| {
                tokio::time::sleep_until(start + Duration::from_micros(deadline_us))
            });
            tokio::pin!(next_sleep);
            let next_haptic_sleep = next_haptic_at.map(tokio::time::sleep_until);
            tokio::pin!(next_haptic_sleep);
            let next_led_sleep = next_led_at.map(tokio::time::sleep_until);
            tokio::pin!(next_led_sleep);
            let next_rumble_sleep = hd_rumble.next_tick.map(tokio::time::sleep_until);
            tokio::pin!(next_rumble_sleep);

            tokio::select! {
                maybe_pkt = notif_stream.next() => {
                    let Some(pkt) = maybe_pkt else {
                        debug!(id = %id, "notification stream ended");
                        break;
                    };
                    if pkt.characteristic == COMMAND_RESPONSE {
                        if let Ok(spi_resp) = SpiFlashResponse::parse(&pkt.payload)
                            && let Some(pos) = pending_cmds.iter().position(|entry| {
                                matches!(entry, PendingCommandReply::Spi { address, .. } if *address == spi_resp.address)
                            })
                            && let Some(PendingCommandReply::Spi { reply, .. }) = pending_cmds.remove(pos)
                        {
                            let _ = reply.send(Ok(spi_resp));
                            continue;
                        }

                        match VendorResponseFrame::parse(&pkt.payload) {
                            Ok(vendor_resp) => {
                                if let Some(pos) = pending_cmds.iter().position(|entry| {
                                    matches!(entry, PendingCommandReply::Vendor { cmd, subcmd, .. } if *cmd == vendor_resp.cmd && *subcmd == vendor_resp.subcmd)
                                }) && let Some(PendingCommandReply::Vendor { reply, .. }) = pending_cmds.remove(pos)
                                {
                                    let _ = reply.send(Ok(vendor_resp));
                                } else {
                                    debug!(
                                        id = %id,
                                        cmd = vendor_resp.cmd,
                                        direction = vendor_resp.direction,
                                        subcmd = vendor_resp.subcmd,
                                        status = ?vendor_resp.status,
                                        len = vendor_resp.payload.len(),
                                        "unmatched COMMAND_RESPONSE vendor frame"
                                    );
                                }
                            }
                            Err(err) => {
                                debug!(id = %id, "ignored unrecognized COMMAND_RESPONSE packet: {err}");
                            }
                        }
                        continue;
                    }

                    let now_us = start.elapsed().as_micros() as u64;
                    #[cfg(feature = "experimental-audio")]
                    if pkt.characteristic == INPUT_PROCON2_HEADSET {
                        match decode_procon2_headset_report(&pkt.payload) {
                            Ok((decoded, audio_frame)) => {
                                let prev_jack = *audio_jack_tx.borrow();
                                if prev_jack != audio_frame.jack_state {
                                    let _ = audio_jack_tx.send(audio_frame.jack_state);
                                    let _ = audio_tx.send(AudioEvent::JackStateChanged {
                                        previous: prev_jack,
                                        current: audio_frame.jack_state,
                                    });
                                }
                                let assembled_opus = opus_assembler.push_fragment(&audio_frame);
                                let _ = audio_tx.send(AudioEvent::MicFrameReceived(audio_frame));
                                if let Some(opus_pkt) = assembled_opus {
                                    let _ = audio_tx.send(AudioEvent::OpusPacketReceived(opus_pkt));
                                }

                                #[cfg(feature = "nfc")]
                                update_nfc_processor_state(&decoded, &nfc_state_tx, &nfc_tx);

                                dispatch_decoded_report(
                                    pkt.characteristic,
                                    kind,
                                    conn_state,
                                    now_us,
                                    decoded,
                                    config.emit_raw_reports,
                                    &mut last_power,
                                    &mut pipeline,
                                    &snapshot_tx,
                                    &event_tx,
                                );
                            }
                            Err(err) => {
                                warn!(id = %id, char = %pkt.characteristic, "ignored malformed headset packet: {err}");
                            }
                        }
                        continue;
                    }

                    match decode_input_report(pkt.characteristic, kind, &pkt.payload) {
                        Ok(decoded) => {
                            #[cfg(feature = "nfc")]
                            update_nfc_processor_state(&decoded, &nfc_state_tx, &nfc_tx);

                            dispatch_decoded_report(
                                pkt.characteristic,
                                kind,
                                conn_state,
                                now_us,
                                decoded,
                                config.emit_raw_reports,
                                &mut last_power,
                                &mut pipeline,
                                &snapshot_tx,
                                &event_tx,
                            );
                        }
                        Err(err) => {
                            warn!(id = %id, char = %pkt.characteristic, "ignored malformed/unsupported packet: {err}");
                        }
                    }
                }
                () = async {
                    if let Some(timer) = next_sleep.as_mut().as_pin_mut() {
                        timer.await;
                    } else {
                        std::future::pending::<()>().await;
                    }
                } => {
                    let now_us = start.elapsed().as_micros() as u64;
                    let ticked = pipeline.tick(now_us);
                    if !ticked.is_empty() {
                        for ev in ticked {
                            let _ = event_tx.send(ControllerEvent::Input(ev));
                        }
                        publish_snapshot(kind, conn_state, &pipeline, &snapshot_tx);
                    }
                }
                () = async {
                    if let Some(timer) = next_haptic_sleep.as_mut().as_pin_mut() {
                        timer.await;
                    } else {
                        std::future::pending::<()>().await;
                    }
                } => {
                    if let Some((preset, delay_after)) = haptic_queue.pop_front() {
                        let frame = build_play_haptic_preset(preset.sample_id());
                        match write_command_paced(
                            conn.as_mut(),
                            &mut last_cmd_write_at,
                            config.command_write_pacing,
                            &frame,
                        )
                        .await
                        {
                            Ok(()) => {
                                next_haptic_at = (!haptic_queue.is_empty())
                                    .then(|| Instant::now() + delay_after);
                            }
                            Err(err) => {
                                warn!(id = %id, "scheduled haptic write failed: {err}");
                                haptic_queue.clear();
                                next_haptic_at = None;
                            }
                        }
                    } else {
                        next_haptic_at = None;
                    }
                }
                () = async {
                    if let Some(timer) = next_led_sleep.as_mut().as_pin_mut() {
                        timer.await;
                    } else {
                        std::future::pending::<()>().await;
                    }
                } => {
                    if let Some(pat) = led_pattern {
                        let interval = next_led_interval(led_pattern, config.keepalive_led_interval);
                        let skip_keepalive_write = !matches!(pat, PlayerLedPattern::Blink { .. })
                            && interval.is_some_and(|d| {
                                last_cmd_write_at.is_some_and(|t| t.elapsed() < d / 2)
                            });
                        if !skip_keepalive_write {
                            if matches!(pat, PlayerLedPattern::Blink { .. }) {
                                led_blink_on = !led_blink_on;
                            }
                            let frame = build_set_player_leds(led_mask_for(pat, led_blink_on));
                            if let Err(err) = write_command_paced(
                                conn.as_mut(),
                                &mut last_cmd_write_at,
                                config.command_write_pacing,
                                &frame,
                            )
                            .await
                            {
                                warn!(id = %id, "scheduled LED pattern write failed: {err}");
                            }
                        }
                        next_led_at = interval.map(|d| Instant::now() + d);
                    } else {
                        next_led_at = None;
                    }
                }
                () = async {
                    if let Some(timer) = next_rumble_sleep.as_mut().as_pin_mut() {
                        timer.await;
                    } else {
                        std::future::pending::<()>().await;
                    }
                } => {
                    if let Err(err) = hd_rumble.tick(conn.as_mut(), kind).await {
                        warn!(id = %id, "scheduled HD Rumble 2 tick failed: {err}");
                        hd_rumble.on_link_down();
                    }
                }
                maybe_cmd = cmd_rx.recv() => {
                    let Some(cmd) = maybe_cmd else {
                        manual_stop = true;
                        break;
                    };
                    match cmd {
                        ActorCommand::Write { char_uuid, data, mode, reply } => {
                            let res = if char_uuid == COMMAND_WRITE && mode == WriteMode::WithoutResponse {
                                write_command_paced(
                                    conn.as_mut(),
                                    &mut last_cmd_write_at,
                                    config.command_write_pacing,
                                    &data,
                                )
                                .await
                            } else {
                                conn.write(char_uuid, &data, mode).await
                            };
                            let _ = reply.send(res);
                        }
                        ActorCommand::SetFeatureMask { mask, delay, reply } => {
                            active_feature_mask = Some(mask);
                            let res =
                                activate_feature_mask_on_conn(conn.as_mut(), mask, delay).await;
                            if res.is_ok() {
                                last_cmd_write_at = Some(Instant::now());
                            }
                            let _ = reply.send(res);
                        }
                        ActorCommand::PlayHapticPattern { pattern, reply } => {
                            let mut queue = expand_haptic_pattern(&pattern, config.haptic_safety);
                            haptic_queue.clear();
                            next_haptic_at = None;
                            if let Some((first, delay_after)) = queue.pop_front() {
                                let frame = build_play_haptic_preset(first.sample_id());
                                let res = write_command_paced(
                                    conn.as_mut(),
                                    &mut last_cmd_write_at,
                                    config.command_write_pacing,
                                    &frame,
                                )
                                .await;
                                if res.is_ok() && !queue.is_empty() {
                                    haptic_queue = queue;
                                    next_haptic_at = Some(Instant::now() + delay_after);
                                }
                                let _ = reply.send(res);
                            } else {
                                let _ = reply.send(Ok(()));
                            }
                        }
                        ActorCommand::StopHaptics => {
                            haptic_queue.clear();
                            next_haptic_at = None;
                        }
                        ActorCommand::InitHdRumble { reply } => {
                            let res = if kind.capabilities().has_haptics {
                                hd_rumble
                                    .ensure_init(
                                        conn.as_mut(),
                                        &mut last_cmd_write_at,
                                        config.command_write_pacing,
                                    )
                                    .await
                            } else {
                                Err(Joy2Error::UnsupportedCapability("haptics"))
                            };
                            let _ = reply.send(res);
                        }
                        ActorCommand::PlayHdRumbleTone {
                            left,
                            right,
                            duration,
                            options,
                            reply,
                        } => {
                            let res = if kind.capabilities().has_haptics {
                                hd_rumble
                                    .start_lease(
                                        conn.as_mut(),
                                        kind,
                                        &mut last_cmd_write_at,
                                        config.command_write_pacing,
                                        HdRumbleLeaseRequest {
                                            left,
                                            right,
                                            duration,
                                            options,
                                        },
                                    )
                                    .await
                            } else {
                                Err(Joy2Error::UnsupportedCapability("haptics"))
                            };
                            let _ = reply.send(res);
                        }
                        ActorCommand::StopHdRumble { reply } => {
                            let res = if kind.capabilities().has_haptics {
                                hd_rumble.stop(conn.as_mut(), kind).await
                            } else {
                                Err(Joy2Error::UnsupportedCapability("haptics"))
                            };
                            let _ = reply.send(res);
                        }
                        ActorCommand::SetPlayerLedPattern { pattern, reply } => {
                            let frame = build_set_player_leds(led_mask_for(pattern, true));
                            let res = write_command_paced(
                                conn.as_mut(),
                                &mut last_cmd_write_at,
                                config.command_write_pacing,
                                &frame,
                            )
                            .await;
                            if res.is_ok() {
                                led_pattern = if matches!(pattern, PlayerLedPattern::Off) {
                                    None
                                } else {
                                    Some(pattern)
                                };
                                led_blink_on = true;
                                next_led_at =
                                    next_led_interval(led_pattern, config.keepalive_led_interval)
                                        .map(|d| Instant::now() + d);
                            }
                            let _ = reply.send(res);
                        }
                        ActorCommand::ReadSpiFlash { address, length, reply } => {
                            if !cmd_response_subscribed {
                                let _ = reply.send(Err(Joy2Error::UnsupportedCapability("command_response")));
                            } else {
                                let frame = build_spi_flash_read(address, length);
                                match write_command_paced(
                                    conn.as_mut(),
                                    &mut last_cmd_write_at,
                                    config.command_write_pacing,
                                    &frame,
                                )
                                .await
                                {
                                    Ok(()) => pending_cmds.push_back(PendingCommandReply::Spi {
                                        address,
                                        reply,
                                    }),
                                    Err(err) => {
                                        let _ = reply.send(Err(err));
                                    }
                                }
                            }
                        }
                        ActorCommand::SendVendorCommand { cmd, subcmd, payload, reply } => {
                            if !cmd_response_subscribed {
                                let _ = reply.send(Err(Joy2Error::UnsupportedCapability("command_response")));
                            } else {
                                let frame = build_vendor_91_command(cmd, subcmd, &payload);
                                match write_command_paced(
                                    conn.as_mut(),
                                    &mut last_cmd_write_at,
                                    config.command_write_pacing,
                                    &frame,
                                )
                                .await
                                {
                                    Ok(()) => pending_cmds.push_back(PendingCommandReply::Vendor {
                                        cmd,
                                        subcmd,
                                        reply,
                                    }),
                                    Err(err) => {
                                        let _ = reply.send(Err(err));
                                    }
                                }
                            }
                        }
                        #[cfg(feature = "experimental-audio")]
                        ActorCommand::EnableHeadsetAudio { reply } => {
                            if !has_headset_input {
                                let _ = reply.send(Err(Joy2Error::UnsupportedCapability("procon2_headset_gatt")));
                            } else {
                                let res = conn.subscribe(INPUT_PROCON2_HEADSET).await;
                                if res.is_ok() {
                                    headset_stream_enabled = true;
                                }
                                let _ = reply.send(res);
                            }
                        }
                        ActorCommand::SetStickCalibration { side, calibration } => {
                            pipeline.set_stick_calibration(side, calibration);
                        }
                        ActorCommand::RecenterImu => {
                            pipeline.recenter_imu();
                            publish_snapshot(kind, conn_state, &pipeline, &snapshot_tx);
                        }
                        ActorCommand::ExportProfile { reply } => {
                            let _ = reply.send(build_exported_profile(
                                &id,
                                kind,
                                &pipeline,
                                &config,
                                active_feature_mask,
                            ));
                        }
                        ActorCommand::Disconnect { clear_outputs, reply } => {
                            if clear_outputs && hd_rumble.active {
                                let _ = hd_rumble.stop(conn.as_mut(), kind).await;
                            }
                            if clear_outputs && kind.capabilities().player_led_count > 0 {
                                let frame = build_set_player_leds(0x00);
                                let _ = write_command_paced(
                                    conn.as_mut(),
                                    &mut last_cmd_write_at,
                                    config.command_write_pacing,
                                    &frame,
                                )
                                .await;
                            }
                            disconnect_reply = Some(reply);
                            manual_stop = true;
                            break;
                        }
                    }
                }
            }
        }

        haptic_queue.clear();
        next_haptic_at = None;
        next_led_at = None;
        hd_rumble.on_link_down();
        #[cfg(feature = "experimental-audio")]
        opus_assembler.reset();
        while let Some(entry) = pending_cmds.pop_front() {
            match entry {
                PendingCommandReply::Spi { reply, .. } => {
                    let _ = reply.send(Err(Joy2Error::Disconnected(
                        "disconnected while awaiting SPI response".into(),
                    )));
                }
                PendingCommandReply::Vendor { reply, .. } => {
                    let _ = reply.send(Err(Joy2Error::Disconnected(
                        "disconnected while awaiting vendor response".into(),
                    )));
                }
            }
        }

        let now_us = start.elapsed().as_micros() as u64;
        let _ = conn.disconnect().await;

        if manual_stop || !config.reconnect.enabled || reconnect_fn.is_none() {
            let prev_state = conn_state;
            conn_state = ConnectionState::Disconnected;
            flush_failsafe_and_publish(
                kind,
                conn_state,
                now_us,
                &mut pipeline,
                &snapshot_tx,
                &event_tx,
            );
            if prev_state != conn_state {
                let _ = event_tx.send(ControllerEvent::ConnectionStateChanged {
                    from: prev_state,
                    to: conn_state,
                });
            }
            if let Some(reply) = disconnect_reply {
                let _ = reply.send(Ok(()));
            }
            break 'session;
        }

        if let Some(reply) = disconnect_reply {
            let _ = reply.send(Ok(()));
        }

        // Flush failsafe immediately before entering reconnect loop so held buttons never stick.
        flush_failsafe_and_publish(
            kind,
            conn_state,
            now_us,
            &mut pipeline,
            &snapshot_tx,
            &event_tx,
        );

        let connector = reconnect_fn.as_ref().expect("checked is_some above");
        let mut attempt = 0u32;
        loop {
            if let Some(max) = config.reconnect.max_attempts
                && attempt >= max
            {
                transition_state(&mut conn_state, ConnectionState::Disconnected, &event_tx);
                publish_snapshot(kind, conn_state, &pipeline, &snapshot_tx);
                break 'session;
            }

            let wait = config.reconnect.delay_for_attempt(attempt);
            transition_state(&mut conn_state, ConnectionState::CooldownWait, &event_tx);
            publish_snapshot(kind, conn_state, &pipeline, &snapshot_tx);

            tokio::select! {
                () = tokio::time::sleep(wait) => {}
                maybe_cmd = cmd_rx.recv() => {
                    if handle_reconnect_cmd(
                        maybe_cmd,
                        &id,
                        kind,
                        &config,
                        active_feature_mask,
                        &mut pipeline,
                        &mut haptic_queue,
                        &mut next_haptic_at,
                        &mut conn_state,
                        &snapshot_tx,
                        &event_tx,
                    ) {
                        break 'session;
                    }
                }
            }

            transition_state(&mut conn_state, ConnectionState::Reconnecting, &event_tx);
            publish_snapshot(kind, conn_state, &pipeline, &snapshot_tx);

            let connect_res = {
                let connect_fut = connector();
                tokio::pin!(connect_fut);
                loop {
                    tokio::select! {
                        res = &mut connect_fut => break Some(res),
                        maybe_cmd = cmd_rx.recv() => {
                            if handle_reconnect_cmd(
                                maybe_cmd,
                                &id,
                                kind,
                                &config,
                                active_feature_mask,
                                &mut pipeline,
                                &mut haptic_queue,
                                &mut next_haptic_at,
                                &mut conn_state,
                                &snapshot_tx,
                                &event_tx,
                            ) {
                                break None;
                            }
                        }
                    }
                }
            };
            let Some(connect_res) = connect_res else {
                break 'session;
            };

            match connect_res {
                Ok(mut new_conn) => {
                    let init_res = async {
                        let profile = new_conn.discover_gatt().await?;
                        new_conn.subscribe(input_uuid).await?;
                        let has_resp = if let Some(ch) =
                            profile.find_characteristic(COMMAND_RESPONSE)
                            && (ch.properties.contains(CharProperties::NOTIFY)
                                || ch.properties.contains(CharProperties::INDICATE))
                        {
                            new_conn.subscribe(COMMAND_RESPONSE).await?;
                            true
                        } else {
                            false
                        };
                        #[cfg(feature = "experimental-audio")]
                        let has_headset = profile
                            .find_characteristic(INPUT_PROCON2_HEADSET)
                            .is_some_and(|ch| {
                                ch.properties.contains(CharProperties::NOTIFY)
                                    || ch.properties.contains(CharProperties::INDICATE)
                            });
                        #[cfg(not(feature = "experimental-audio"))]
                        let has_headset = false;
                        #[cfg(feature = "experimental-audio")]
                        if headset_stream_enabled && has_headset {
                            new_conn.subscribe(INPUT_PROCON2_HEADSET).await?;
                        }
                        if let Some(mask) = active_feature_mask {
                            if profile.find_characteristic(COMMAND_WRITE).is_none() {
                                return Err(Joy2Error::HandshakeFailed(format!(
                                    "command write characteristic {COMMAND_WRITE} not present"
                                )));
                            }
                            activate_feature_mask_on_conn(
                                new_conn.as_mut(),
                                mask,
                                config.feature_activation_delay,
                            )
                            .await?;
                        }
                        let stream = new_conn.notifications().await?;
                        Ok::<_, Joy2Error>((has_resp, has_headset, stream))
                    }
                    .await;

                    match init_res {
                        Ok((has_resp, has_headset, new_stream)) => {
                            cmd_response_subscribed = has_resp;
                            #[cfg(feature = "experimental-audio")]
                            {
                                has_headset_input = has_headset;
                            }
                            #[cfg(not(feature = "experimental-audio"))]
                            let _ = has_headset;
                            conn = new_conn;
                            notif_stream = new_stream;
                            last_cmd_write_at = None;
                            if hd_rumble.enabled_ever {
                                let _ = hd_rumble
                                    .ensure_init(
                                        conn.as_mut(),
                                        &mut last_cmd_write_at,
                                        config.command_write_pacing,
                                    )
                                    .await;
                            }
                            if let Some(pat) = led_pattern {
                                led_blink_on = true;
                                let frame = build_set_player_leds(led_mask_for(pat, led_blink_on));
                                let _ = write_command_paced(
                                    conn.as_mut(),
                                    &mut last_cmd_write_at,
                                    config.command_write_pacing,
                                    &frame,
                                )
                                .await;
                                next_led_at =
                                    next_led_interval(led_pattern, config.keepalive_led_interval)
                                        .map(|d| Instant::now() + d);
                            }
                            transition_state(
                                &mut conn_state,
                                ConnectionState::Connected,
                                &event_tx,
                            );
                            publish_snapshot(kind, conn_state, &pipeline, &snapshot_tx);
                            continue 'session;
                        }
                        Err(err) => {
                            warn!(id = %id, attempt, "reconnect init failed: {err}");
                            let _ = new_conn.disconnect().await;
                        }
                    }
                }
                Err(err) => {
                    warn!(id = %id, attempt, "reconnect failed: {err}");
                }
            }
            attempt += 1;
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn handle_reconnect_cmd(
    maybe_cmd: Option<ActorCommand>,
    id: &DeviceId,
    kind: DeviceKind,
    config: &ControllerConfig,
    active_feature_mask: Option<FeatureMask>,
    pipeline: &mut InputPipeline,
    haptic_queue: &mut VecDeque<(HapticPreset, Duration)>,
    next_haptic_at: &mut Option<Instant>,
    conn_state: &mut ConnectionState,
    snapshot_tx: &watch::Sender<ControllerSnapshot>,
    event_tx: &broadcast::Sender<ControllerEvent>,
) -> bool {
    match maybe_cmd {
        None | Some(ActorCommand::Disconnect { .. }) => {
            if let Some(ActorCommand::Disconnect { reply, .. }) = maybe_cmd {
                let _ = reply.send(Ok(()));
            }
            transition_state(conn_state, ConnectionState::Disconnected, event_tx);
            publish_snapshot(kind, *conn_state, pipeline, snapshot_tx);
            true
        }
        Some(ActorCommand::Write { reply, .. })
        | Some(ActorCommand::SetFeatureMask { reply, .. })
        | Some(ActorCommand::PlayHapticPattern { reply, .. })
        | Some(ActorCommand::SetPlayerLedPattern { reply, .. })
        | Some(ActorCommand::InitHdRumble { reply })
        | Some(ActorCommand::PlayHdRumbleTone { reply, .. })
        | Some(ActorCommand::StopHdRumble { reply }) => {
            let _ = reply.send(Err(Joy2Error::Disconnected("reconnecting".into())));
            false
        }
        Some(ActorCommand::ReadSpiFlash { reply, .. }) => {
            let _ = reply.send(Err(Joy2Error::Disconnected("reconnecting".into())));
            false
        }
        Some(ActorCommand::SendVendorCommand { reply, .. }) => {
            let _ = reply.send(Err(Joy2Error::Disconnected("reconnecting".into())));
            false
        }
        #[cfg(feature = "experimental-audio")]
        Some(ActorCommand::EnableHeadsetAudio { reply }) => {
            let _ = reply.send(Err(Joy2Error::Disconnected("reconnecting".into())));
            false
        }
        Some(ActorCommand::StopHaptics) => {
            haptic_queue.clear();
            *next_haptic_at = None;
            false
        }
        Some(ActorCommand::SetStickCalibration { side, calibration }) => {
            pipeline.set_stick_calibration(side, calibration);
            false
        }
        Some(ActorCommand::RecenterImu) => {
            pipeline.recenter_imu();
            publish_snapshot(kind, *conn_state, pipeline, snapshot_tx);
            false
        }
        Some(ActorCommand::ExportProfile { reply }) => {
            let _ = reply.send(build_exported_profile(
                id,
                kind,
                pipeline,
                config,
                active_feature_mask,
            ));
            false
        }
    }
}

async fn write_command_paced(
    conn: &mut dyn BleConnection,
    last_write_at: &mut Option<Instant>,
    min_pacing: Duration,
    frame: &[u8],
) -> Result<(), Joy2Error> {
    if !min_pacing.is_zero()
        && let Some(prev) = *last_write_at
    {
        let elapsed = Instant::now().saturating_duration_since(prev);
        if let Some(remaining) = min_pacing.checked_sub(elapsed)
            && !remaining.is_zero()
        {
            tokio::time::sleep(remaining).await;
        }
    }
    let res = conn
        .write(COMMAND_WRITE, frame, WriteMode::WithoutResponse)
        .await;
    if res.is_ok() {
        *last_write_at = Some(Instant::now());
    }
    res
}

#[cfg(feature = "nfc")]
fn update_nfc_processor_state(
    decoded: &DecodedInputReport,
    nfc_state_tx: &watch::Sender<NfcProcessorState>,
    nfc_tx: &broadcast::Sender<NfcEvent>,
) {
    if let Some(raw_nfc) = decoded.nfc_status {
        let next = NfcProcessorState::from_raw(raw_nfc);
        let prev = *nfc_state_tx.borrow();
        if prev != next {
            let _ = nfc_state_tx.send(next);
            let _ = nfc_tx.send(NfcEvent::ProcessorStateChanged {
                previous: prev,
                current: next,
            });
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn dispatch_decoded_report(
    characteristic: Uuid,
    kind: DeviceKind,
    conn_state: ConnectionState,
    now_us: u64,
    decoded: DecodedInputReport,
    emit_raw_reports: bool,
    last_power: &mut Option<PowerInfo>,
    pipeline: &mut InputPipeline,
    snapshot_tx: &watch::Sender<ControllerSnapshot>,
    event_tx: &broadcast::Sender<ControllerEvent>,
) {
    if *last_power != Some(decoded.power) {
        *last_power = Some(decoded.power);
        let _ = event_tx.send(ControllerEvent::PowerUpdated(decoded.power));
    }
    if emit_raw_reports {
        let _ = event_tx.send(ControllerEvent::RawReport {
            characteristic,
            report: decoded,
            timestamp_us: now_us,
        });
    }
    for ev in pipeline.process_report(now_us, &decoded) {
        let _ = event_tx.send(ControllerEvent::Input(ev));
    }
    publish_snapshot(kind, conn_state, pipeline, snapshot_tx);
}

fn transition_state(
    current: &mut ConnectionState,
    next: ConnectionState,
    event_tx: &broadcast::Sender<ControllerEvent>,
) {
    if *current != next {
        let from = *current;
        *current = next;
        let _ = event_tx.send(ControllerEvent::ConnectionStateChanged { from, to: next });
    }
}

fn publish_snapshot(
    kind: DeviceKind,
    connection_state: ConnectionState,
    pipeline: &InputPipeline,
    snapshot_tx: &watch::Sender<ControllerSnapshot>,
) {
    let _ = snapshot_tx.send(ControllerSnapshot {
        kind,
        connection_state,
        input: pipeline.snapshot().clone(),
    });
}

fn flush_failsafe_and_publish(
    kind: DeviceKind,
    connection_state: ConnectionState,
    now_us: u64,
    pipeline: &mut InputPipeline,
    snapshot_tx: &watch::Sender<ControllerSnapshot>,
    event_tx: &broadcast::Sender<ControllerEvent>,
) {
    for ev in pipeline.on_disconnect(now_us) {
        let _ = event_tx.send(ControllerEvent::Input(ev));
    }
    publish_snapshot(kind, connection_state, pipeline, snapshot_tx);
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
