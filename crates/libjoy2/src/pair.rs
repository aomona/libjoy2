//! Virtual dual-controller pairing uniting Joy-Con 2 (L) and (R) into one logical gamepad.

use crate::bond::{BondResult, detect_local_bluetooth_address};
use crate::controller::{
    ConnectionState, Controller, ControllerConfig, ControllerEvent, FactoryStickCalibrations,
    HapticPattern, PlayerLedPattern,
};
use crate::error::Joy2Error;
use crate::manager::Joy2Manager;
use crate::transport::{DeviceId, DiscoveredDevice, ScanFilter, Transport};
use futures::{FutureExt, StreamExt};
use joy2_input::{
    Buttons, Capabilities, ChordRule, DeadzoneConfig, DecodedInputReport, DeviceKind, DialConfig,
    DirectionConfig, GestureConfig, ImuState, InputEvent, InputPipeline, InputPipelineConfig,
    InputSnapshot, MouseState, PowerInfo, StickCalibration, StickRaw, StickSide,
};
use joy2_protocol::{BtAddress, HdRumble2Actuator};
use std::time::Duration;
use tokio::sync::{broadcast, mpsc, oneshot, watch};
use tokio::time::Instant;
use tracing::{debug, warn};

/// Identifies which physical half of a [`PairedJoyCon2`] produced an event or state change.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum PairSide {
    Left,
    Right,
}

/// Overall connection state across the two Joy-Con 2 halves in a [`PairedJoyCon2`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum PairConnectionState {
    #[default]
    Disconnected,
    Partial {
        left: ConnectionState,
        right: ConnectionState,
    },
    Connected,
}

impl PairConnectionState {
    /// Derives the combined pair state from the individual left and right connection states.
    #[must_use]
    pub const fn from_halves(left: ConnectionState, right: ConnectionState) -> Self {
        match (left, right) {
            (ConnectionState::Connected, ConnectionState::Connected) => Self::Connected,
            (ConnectionState::Disconnected, ConnectionState::Disconnected) => Self::Disconnected,
            _ => Self::Partial { left, right },
        }
    }
}

/// Configuration for a virtual [`PairedJoyCon2`] session.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct PairedConfig {
    pub input: InputPipelineConfig,
    /// Includes Charging Grip rear `GL` and `GR` buttons in combined [`Capabilities`].
    pub charging_grip: bool,
    pub event_channel_capacity: usize,
}

impl Default for PairedConfig {
    fn default() -> Self {
        Self {
            input: InputPipelineConfig::default(),
            charging_grip: false,
            event_channel_capacity: 1024,
        }
    }
}

impl PairedConfig {
    #[must_use]
    pub fn with_input_config(mut self, input: InputPipelineConfig) -> Self {
        self.input = input;
        self
    }

    #[must_use]
    pub fn with_chord_rule(mut self, rule: ChordRule) -> Self {
        self.input.chord_rules.push(rule);
        self
    }

    #[must_use]
    pub fn with_gesture_config(mut self, gesture: GestureConfig) -> Self {
        self.input.gesture = gesture;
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
    pub fn with_charging_grip(mut self, enabled: bool) -> Self {
        self.charging_grip = enabled;
        self
    }
}

/// Unified snapshot combining merged L+R inputs alongside per-side battery and sensor states.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct PairedSnapshot {
    pub connection_state: PairConnectionState,
    pub left_state: ConnectionState,
    pub right_state: ConnectionState,
    pub left_power: PowerInfo,
    pub right_power: PowerInfo,
    pub input: InputSnapshot,
    pub left_mouse: Option<MouseState>,
    pub right_mouse: Option<MouseState>,
    pub left_imu: Option<ImuState>,
    pub right_imu: Option<ImuState>,
}

/// Asynchronous events emitted by a virtual [`PairedJoyCon2`] session.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[non_exhaustive]
pub enum PairedEvent {
    ConnectionStateChanged {
        from: PairConnectionState,
        to: PairConnectionState,
    },
    HalfConnectionStateChanged {
        side: PairSide,
        from: ConnectionState,
        to: ConnectionState,
    },
    HalfPowerUpdated {
        side: PairSide,
        power: PowerInfo,
    },
    Input(InputEvent),
    SideSensor {
        side: PairSide,
        event: InputEvent,
    },
    HalfFailsafeReset {
        side: PairSide,
        released_buttons: Buttons,
        timestamp_us: u64,
    },
}

enum PairActorCommand {
    SetStickCalibration {
        side: StickSide,
        calibration: StickCalibration,
        reply: oneshot::Sender<()>,
    },
    RecenterImu {
        reply: oneshot::Sender<()>,
    },
}

/// Virtual paired controller combining one Joy-Con 2 (L) and one Joy-Con 2 (R).
#[derive(Clone)]
#[doc(alias = "joycon2")]
#[doc(alias = "Joy-Con 2")]
pub struct PairedJoyCon2 {
    left: Controller,
    right: Controller,
    capabilities: Capabilities,
    snapshot_rx: watch::Receiver<PairedSnapshot>,
    event_tx: broadcast::Sender<PairedEvent>,
    cmd_tx: mpsc::Sender<PairActorCommand>,
}

impl PairedJoyCon2 {
    /// Creates a [`PairedJoyCon2`] from already-connected Left and Right [`Controller`] handles.
    ///
    /// For atomic per-packet state merging (and cross-half chords), connect the halves with
    /// [`ControllerConfig::with_emit_raw_reports`](ControllerConfig::with_emit_raw_reports)`(true)`
    /// or use [`PairedJoyCon2::connect`].
    pub fn from_controllers(
        left: Controller,
        left_events: broadcast::Receiver<ControllerEvent>,
        right: Controller,
        right_events: broadcast::Receiver<ControllerEvent>,
        config: PairedConfig,
    ) -> Result<(Self, broadcast::Receiver<PairedEvent>), Joy2Error> {
        if left.kind() != DeviceKind::JoyCon2Left {
            return Err(Joy2Error::HandshakeFailed(format!(
                "expected Joy-Con 2 (L) for left half, got {}",
                left.kind()
            )));
        }
        if right.kind() != DeviceKind::JoyCon2Right {
            return Err(Joy2Error::HandshakeFailed(format!(
                "expected Joy-Con 2 (R) for right half, got {}",
                right.kind()
            )));
        }

        let capabilities = combined_capabilities(
            left.capabilities(),
            right.capabilities(),
            config.charging_grip,
        );
        let pipeline = InputPipeline::new(DeviceKind::ProController2, config.input);

        let left_snap = left.snapshot();
        let right_snap = right.snapshot();
        let initial_snapshot = PairedSnapshot {
            connection_state: PairConnectionState::from_halves(
                left_snap.connection_state,
                right_snap.connection_state,
            ),
            left_state: left_snap.connection_state,
            right_state: right_snap.connection_state,
            left_power: left_snap.input.power,
            right_power: right_snap.input.power,
            input: pipeline.snapshot().clone(),
            left_mouse: left_snap.input.mouse,
            right_mouse: right_snap.input.mouse,
            left_imu: left_snap.input.imu,
            right_imu: right_snap.input.imu,
        };

        let (snapshot_tx, snapshot_rx) = watch::channel(initial_snapshot);
        let (event_tx, initial_rx) = broadcast::channel(config.event_channel_capacity.max(16));
        let (cmd_tx, cmd_rx) = mpsc::channel(32);

        tokio::spawn(run_pair_actor(
            left_snap,
            left_events,
            right_snap,
            right_events,
            pipeline,
            snapshot_tx,
            event_tx.clone(),
            cmd_rx,
        ));

        Ok((
            Self {
                left,
                right,
                capabilities,
                snapshot_rx,
                event_tx,
                cmd_tx,
            },
            initial_rx,
        ))
    }

    /// Connects to both `left_id` and `right_id` and launches a unified [`PairedJoyCon2`] session.
    pub async fn connect<T: Transport>(
        manager: &Joy2Manager<T>,
        left_id: &DeviceId,
        right_id: &DeviceId,
        half_config: ControllerConfig,
        pair_config: PairedConfig,
    ) -> Result<(Self, broadcast::Receiver<PairedEvent>), Joy2Error> {
        let half_cfg = half_config.with_emit_raw_reports(true);
        let (left, left_events) = manager
            .connect_with_events(left_id, half_cfg.clone())
            .await?;
        let (right, right_events) = match manager.connect_with_events(right_id, half_cfg).await {
            Ok(res) => res,
            Err(err) => {
                let _ = left.disconnect().await;
                return Err(err);
            }
        };

        match Self::from_controllers(
            left.clone(),
            left_events,
            right.clone(),
            right_events,
            pair_config,
        ) {
            Ok(pair) => Ok(pair),
            Err(err) => {
                let _ = tokio::join!(left.disconnect(), right.disconnect());
                Err(err)
            }
        }
    }

    /// Continuously scans up to `timeout` and connects immediately as Joy-Con 2 (L) and (R) are detected.
    pub async fn scan_and_connect<T: Transport>(
        manager: &Joy2Manager<T>,
        timeout: Duration,
        half_config: ControllerConfig,
        pair_config: PairedConfig,
    ) -> Result<(Self, broadcast::Receiver<PairedEvent>), Joy2Error> {
        Self::scan_and_connect_with_host_filter(
            manager,
            None,
            None,
            None,
            timeout,
            half_config,
            pair_config,
        )
        .await
    }

    /// Scans up to `timeout` (optionally filtering by L/R ID prefixes) and connects each half
    /// immediately upon detection rather than waiting for the full scan timeout.
    pub async fn scan_and_connect_filtered<T: Transport>(
        manager: &Joy2Manager<T>,
        left_id_prefix: Option<&str>,
        right_id_prefix: Option<&str>,
        timeout: Duration,
        half_config: ControllerConfig,
        pair_config: PairedConfig,
    ) -> Result<(Self, broadcast::Receiver<PairedEvent>), Joy2Error> {
        Self::scan_and_connect_with_host_filter(
            manager,
            left_id_prefix,
            right_id_prefix,
            None,
            timeout,
            half_config,
            pair_config,
        )
        .await
    }

    /// Scans up to `timeout` (optionally filtering by L/R ID prefixes and `allowed_host`) and
    /// connects each half immediately upon detection.
    pub async fn scan_and_connect_with_host_filter<T: Transport>(
        manager: &Joy2Manager<T>,
        left_id_prefix: Option<&str>,
        right_id_prefix: Option<&str>,
        allowed_host: Option<BtAddress>,
        timeout: Duration,
        half_config: ControllerConfig,
        pair_config: PairedConfig,
    ) -> Result<(Self, broadcast::Receiver<PairedEvent>), Joy2Error> {
        let deadline = Instant::now() + timeout;
        let half_cfg = half_config.with_emit_raw_reports(true);
        let has_explicit_prefix = left_id_prefix.is_some() || right_id_prefix.is_some();
        let initial_filter = ScanFilter {
            include_all_ble: has_explicit_prefix,
            target_kinds: if has_explicit_prefix {
                None
            } else {
                Some(vec![DeviceKind::JoyCon2Left, DeviceKind::JoyCon2Right])
            },
            allowed_host,
        };

        let mut stream = manager.scan_stream(initial_filter, timeout).await?;
        let mut first_dev: Option<DiscoveredDevice> = None;
        let mut drained: Vec<DiscoveredDevice> = Vec::new();
        while let Some(dev) = stream.next().await {
            if matches_any_pair_side(&dev, left_id_prefix, right_id_prefix) {
                first_dev = Some(dev);
                while let Some(Some(extra)) = stream.next().now_or_never() {
                    drained.push(extra);
                }
                break;
            }
        }
        drop(stream);
        let _ = manager.stop_scan().await;

        let first_dev = first_dev.ok_or_else(|| {
            Joy2Error::DeviceNotFound(
                "no Joy-Con 2 controller discovered before scan timeout".into(),
            )
        })?;

        let (first_ctrl, first_events) = manager
            .connect_with_events(&first_dev.id, half_cfg.clone())
            .await?;
        let first_kind = first_ctrl.kind();
        let (needed_kind, needed_prefix) = match first_kind {
            DeviceKind::JoyCon2Left => (DeviceKind::JoyCon2Right, right_id_prefix),
            DeviceKind::JoyCon2Right => (DeviceKind::JoyCon2Left, left_id_prefix),
            other => {
                let _ = first_ctrl.disconnect().await;
                return Err(Joy2Error::HandshakeFailed(format!(
                    "expected Joy-Con 2 (L) or (R) while pairing, connected {other}"
                )));
            }
        };

        let second_dev = if let Some(cached) = drained
            .into_iter()
            .find(|d| d.id != first_dev.id && matches_pair_side(d, needed_kind, needed_prefix))
        {
            cached
        } else {
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                let _ = first_ctrl.disconnect().await;
                return Err(Joy2Error::DeviceNotFound(format!(
                    "{needed_kind} not discovered before scan timeout"
                )));
            }
            let second_filter = ScanFilter {
                include_all_ble: needed_prefix.is_some(),
                target_kinds: if needed_prefix.is_some() {
                    None
                } else {
                    Some(vec![needed_kind])
                },
                allowed_host,
            };
            match manager
                .scan_first_matching(second_filter, remaining, |d| {
                    d.id != first_dev.id && matches_pair_side(d, needed_kind, needed_prefix)
                })
                .await
            {
                Ok(dev) => dev,
                Err(err) => {
                    let _ = first_ctrl.disconnect().await;
                    return Err(err);
                }
            }
        };

        let (second_ctrl, second_events) =
            match manager.connect_with_events(&second_dev.id, half_cfg).await {
                Ok(res) => res,
                Err(err) => {
                    let _ = first_ctrl.disconnect().await;
                    return Err(err);
                }
            };

        let (left, left_events, right, right_events) = match first_kind {
            DeviceKind::JoyCon2Left => (first_ctrl, first_events, second_ctrl, second_events),
            DeviceKind::JoyCon2Right => (second_ctrl, second_events, first_ctrl, first_events),
            _ => unreachable!("checked above"),
        };

        match Self::from_controllers(
            left.clone(),
            left_events,
            right.clone(),
            right_events,
            pair_config,
        ) {
            Ok(pair) => Ok(pair),
            Err(err) => {
                let _ = tokio::join!(left.disconnect(), right.disconnect());
                Err(err)
            }
        }
    }

    #[must_use]
    pub const fn left(&self) -> &Controller {
        &self.left
    }

    #[must_use]
    pub const fn right(&self) -> &Controller {
        &self.right
    }

    #[must_use]
    pub const fn capabilities(&self) -> Capabilities {
        self.capabilities
    }

    #[must_use]
    pub fn snapshot(&self) -> PairedSnapshot {
        self.snapshot_rx.borrow().clone()
    }

    #[must_use]
    pub fn subscribe_snapshot(&self) -> watch::Receiver<PairedSnapshot> {
        self.snapshot_rx.clone()
    }

    #[must_use]
    pub fn subscribe_events(&self) -> broadcast::Receiver<PairedEvent> {
        self.event_tx.subscribe()
    }

    /// Sets the same 4-bit player LED mask on both Joy-Con 2 halves.
    pub async fn set_player_leds(&self, led_mask: u8) -> Result<(), Joy2Error> {
        let (r_l, r_r) = tokio::join!(
            self.left.set_player_leds(led_mask),
            self.right.set_player_leds(led_mask),
        );
        r_l.and(r_r)
    }

    /// Applies the same [`PlayerLedPattern`] to both Joy-Con 2 halves.
    pub async fn set_player_led_pattern(&self, pattern: PlayerLedPattern) -> Result<(), Joy2Error> {
        let (r_l, r_r) = tokio::join!(
            self.left.set_player_led_pattern(pattern),
            self.right.set_player_led_pattern(pattern),
        );
        r_l.and(r_r)
    }

    /// Plays `pattern` synchronously on both Joy-Con 2 halves.
    pub async fn play_haptic_pattern(&self, pattern: HapticPattern) -> Result<(), Joy2Error> {
        let (r_l, r_r) = tokio::join!(
            self.left.play_haptic_pattern(pattern.clone()),
            self.right.play_haptic_pattern(pattern),
        );
        r_l.and(r_r)
    }

    /// Plays `pattern` on only one side (`Left` or `Right`) of the paired controllers.
    pub async fn play_haptic_pattern_side(
        &self,
        side: PairSide,
        pattern: HapticPattern,
    ) -> Result<(), Joy2Error> {
        match side {
            PairSide::Left => self.left.play_haptic_pattern(pattern).await,
            PairSide::Right => self.right.play_haptic_pattern(pattern).await,
        }
    }

    /// Cancels any pending scheduled haptic pulses on both halves.
    pub async fn stop_haptics(&self) -> Result<(), Joy2Error> {
        let (r_l, r_r) = tokio::join!(self.left.stop_haptics(), self.right.stop_haptics());
        r_l.and(r_r)
    }

    /// Initializes the raw continuous HD Rumble 2 subsystem on both halves (`0x07 91` + `0x0A 91`).
    pub async fn init_hd_rumble(&self) -> Result<(), Joy2Error> {
        let (r_l, r_r) = tokio::join!(self.left.init_hd_rumble(), self.right.init_hd_rumble());
        r_l.and(r_r)
    }

    /// Plays continuous HD Rumble 2 tones on the Left and Right halves simultaneously for
    /// `duration` (`<= 2 s`), automatically stopping when the lease expires.
    pub async fn play_hd_rumble_tone(
        &self,
        left: HdRumble2Actuator,
        right: HdRumble2Actuator,
        duration: Duration,
    ) -> Result<(), Joy2Error> {
        let (r_l, r_r) = tokio::join!(
            self.left.play_hd_rumble_tone(left, duration),
            self.right.play_hd_rumble_tone(right, duration),
        );
        r_l.and(r_r)
    }

    /// Stops any active continuous HD Rumble 2 waveform playback on both halves.
    pub async fn stop_hd_rumble(&self) -> Result<(), Joy2Error> {
        let (r_l, r_r) = tokio::join!(self.left.stop_hd_rumble(), self.right.stop_hd_rumble());
        r_l.and(r_r)
    }

    /// Updates stick calibration bounds on both the owning half and the merged pair pipeline.
    pub async fn set_stick_calibration(
        &self,
        side: StickSide,
        calibration: StickCalibration,
    ) -> Result<(), Joy2Error> {
        let target = match side {
            StickSide::Left => &self.left,
            StickSide::Right => &self.right,
        };
        target.set_stick_calibration(side, calibration).await?;
        self.set_pair_pipeline_calibration(side, calibration).await
    }

    /// Reads factory stick calibrations from both halves' SPI flash and applies them to both
    /// individual halves and the unified pair pipeline.
    pub async fn apply_factory_stick_calibrations(
        &self,
    ) -> Result<FactoryStickCalibrations, Joy2Error> {
        let (left_res, right_res) = tokio::join!(
            self.left.apply_factory_stick_calibration(),
            self.right.apply_factory_stick_calibration(),
        );
        let left_cals = left_res?;
        let right_cals = right_res?;
        if let Some(cal) = left_cals.left {
            self.set_pair_pipeline_calibration(StickSide::Left, cal)
                .await?;
        }
        if let Some(cal) = right_cals.right {
            self.set_pair_pipeline_calibration(StickSide::Right, cal)
                .await?;
        }
        Ok(FactoryStickCalibrations {
            left: left_cals.left,
            right: right_cals.right,
        })
    }

    /// Recenters the IMU orientation reference on both halves.
    pub async fn recenter_imu(&self) -> Result<(), Joy2Error> {
        let (r_l, r_r) = tokio::join!(self.left.recenter_imu(), self.right.recenter_imu());
        let (reply_tx, reply_rx) = oneshot::channel();
        if self
            .cmd_tx
            .send(PairActorCommand::RecenterImu { reply: reply_tx })
            .await
            .is_ok()
        {
            let _ = reply_rx.await;
        }
        r_l.and(r_r)
    }

    /// Bonds both Joy-Con 2 (L) and (R) to `host` so pressing any button on either half wakes
    /// and advertises for `host` without holding SYNC (`` `[実機検証済み]` ``).
    pub async fn bond_to_host(
        &self,
        host: BtAddress,
    ) -> Result<(BondResult, BondResult), Joy2Error> {
        let (r_l, r_r) = tokio::join!(self.left.bond_to_host(host), self.right.bond_to_host(host));
        Ok((r_l?, r_r?))
    }

    /// Detects the local host Bluetooth adapter address and bonds both Joy-Con 2 halves to it
    /// (`` `[実機検証済み]` ``).
    pub async fn bond_to_this_host(&self) -> Result<(BondResult, BondResult), Joy2Error> {
        let host = tokio::task::spawn_blocking(detect_local_bluetooth_address)
            .await
            .map_err(|e| Joy2Error::Transport(format!("host BT detection task failed: {e}")))??;
        self.bond_to_host(host).await
    }

    /// Gracefully disconnects both Joy-Con 2 halves.
    pub async fn disconnect(&self) -> Result<(), Joy2Error> {
        let (r_l, r_r) = tokio::join!(self.left.disconnect(), self.right.disconnect());
        r_l.and(r_r)
    }

    /// Clears active LEDs/haptics and cleanly sleeps/disconnects both Joy-Con 2 halves.
    pub async fn sleep_and_disconnect(&self) -> Result<(), Joy2Error> {
        let (r_l, r_r) = tokio::join!(
            self.left.sleep_and_disconnect(),
            self.right.sleep_and_disconnect(),
        );
        r_l.and(r_r)
    }

    async fn set_pair_pipeline_calibration(
        &self,
        side: StickSide,
        calibration: StickCalibration,
    ) -> Result<(), Joy2Error> {
        let (reply_tx, reply_rx) = oneshot::channel();
        self.cmd_tx
            .send(PairActorCommand::SetStickCalibration {
                side,
                calibration,
                reply: reply_tx,
            })
            .await
            .map_err(|_| Joy2Error::Disconnected("pair actor closed".into()))?;
        reply_rx
            .await
            .map_err(|_| Joy2Error::Disconnected("pair actor dropped reply".into()))
    }
}

const fn combined_capabilities(
    left: Capabilities,
    right: Capabilities,
    charging_grip: bool,
) -> Capabilities {
    let mut buttons = left.buttons.union(right.buttons);
    if charging_grip {
        buttons = buttons.union(Buttons::GL).union(Buttons::GR);
    }
    Capabilities {
        buttons,
        has_left_stick: left.has_left_stick || right.has_left_stick,
        has_right_stick: left.has_right_stick || right.has_right_stick,
        has_mouse_sensor: left.has_mouse_sensor || right.has_mouse_sensor,
        has_imu: left.has_imu || right.has_imu,
        has_magnetometer: left.has_magnetometer || right.has_magnetometer,
        has_haptics: left.has_haptics || right.has_haptics,
        player_led_count: if left.player_led_count >= right.player_led_count {
            left.player_led_count
        } else {
            right.player_led_count
        },
        has_nfc: left.has_nfc || right.has_nfc,
        has_audio_jack: left.has_audio_jack || right.has_audio_jack,
    }
}

struct HalfRuntime {
    side: PairSide,
    stream: broadcast::Receiver<ControllerEvent>,
    open: bool,
    conn_state: ConnectionState,
    power: PowerInfo,
    buttons: Buttons,
    stick_raw: Option<StickRaw>,
    stick_active: bool,
    saw_raw: bool,
    mouse: Option<MouseState>,
    imu: Option<ImuState>,
}

impl HalfRuntime {
    fn new(
        side: PairSide,
        snap: crate::controller::ControllerSnapshot,
        stream: broadcast::Receiver<ControllerEvent>,
    ) -> Self {
        let stick_raw = match side {
            PairSide::Left => snap.input.left_stick.map(|s| s.raw),
            PairSide::Right => snap.input.right_stick.map(|s| s.raw),
        };
        Self {
            side,
            stream,
            open: true,
            conn_state: snap.connection_state,
            power: snap.input.power,
            buttons: snap.input.buttons,
            stick_raw,
            stick_active: false,
            saw_raw: false,
            mouse: snap.input.mouse,
            imu: snap.input.imu,
        }
    }
}

#[allow(clippy::too_many_arguments)]
async fn run_pair_actor(
    left_initial: crate::controller::ControllerSnapshot,
    left_events: broadcast::Receiver<ControllerEvent>,
    right_initial: crate::controller::ControllerSnapshot,
    right_events: broadcast::Receiver<ControllerEvent>,
    mut pipeline: InputPipeline,
    snapshot_tx: watch::Sender<PairedSnapshot>,
    event_tx: broadcast::Sender<PairedEvent>,
    mut cmd_rx: mpsc::Receiver<PairActorCommand>,
) {
    let start = Instant::now();
    let mut left = HalfRuntime::new(PairSide::Left, left_initial, left_events);
    let mut right = HalfRuntime::new(PairSide::Right, right_initial, right_events);
    let mut pair_state = PairConnectionState::from_halves(left.conn_state, right.conn_state);
    let mut packet_counter = 0u8;

    while left.open || right.open {
        let next_sleep = pipeline.next_deadline_us().map(|deadline_us| {
            tokio::time::sleep_until(start + Duration::from_micros(deadline_us))
        });
        tokio::pin!(next_sleep);

        tokio::select! {
            res = left.stream.recv(), if left.open => {
                let now_us = start.elapsed().as_micros() as u64;
                handle_half_recv(
                    res,
                    &mut left,
                    &right,
                    &mut pair_state,
                    &mut packet_counter,
                    now_us,
                    &mut pipeline,
                    &event_tx,
                    &snapshot_tx,
                );
            }
            res = right.stream.recv(), if right.open => {
                let now_us = start.elapsed().as_micros() as u64;
                handle_half_recv(
                    res,
                    &mut right,
                    &left,
                    &mut pair_state,
                    &mut packet_counter,
                    now_us,
                    &mut pipeline,
                    &event_tx,
                    &snapshot_tx,
                );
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
                        let _ = event_tx.send(PairedEvent::Input(ev));
                    }
                    publish_pair_snapshot(pair_state, &left, &right, &pipeline, &snapshot_tx);
                }
            }
            maybe_cmd = cmd_rx.recv() => {
                match maybe_cmd {
                    None => break,
                    Some(PairActorCommand::SetStickCalibration { side, calibration, reply }) => {
                        pipeline.set_stick_calibration(side, calibration);
                        let _ = reply.send(());
                    }
                    Some(PairActorCommand::RecenterImu { reply }) => {
                        left.imu = None;
                        right.imu = None;
                        publish_pair_snapshot(pair_state, &left, &right, &pipeline, &snapshot_tx);
                        let _ = reply.send(());
                    }
                }
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn handle_half_recv(
    res: Result<ControllerEvent, broadcast::error::RecvError>,
    half: &mut HalfRuntime,
    other: &HalfRuntime,
    pair_state: &mut PairConnectionState,
    packet_counter: &mut u8,
    now_us: u64,
    pipeline: &mut InputPipeline,
    event_tx: &broadcast::Sender<PairedEvent>,
    snapshot_tx: &watch::Sender<PairedSnapshot>,
) {
    match res {
        Ok(ev) => {
            handle_half_event(
                ev,
                half,
                other,
                pair_state,
                packet_counter,
                now_us,
                pipeline,
                event_tx,
            );
            publish_pair_snapshot_ordered(pair_state, half, other, pipeline, snapshot_tx);
        }
        Err(broadcast::error::RecvError::Lagged(skipped)) => {
            warn!(side = ?half.side, "pair actor lagged by {skipped} event(s)");
        }
        Err(broadcast::error::RecvError::Closed) => {
            debug!(side = ?half.side, "pair half event stream closed");
            half.open = false;
            let prev_conn = half.conn_state;
            if prev_conn != ConnectionState::Disconnected {
                half.conn_state = ConnectionState::Disconnected;
                let _ = event_tx.send(PairedEvent::HalfConnectionStateChanged {
                    side: half.side,
                    from: prev_conn,
                    to: ConnectionState::Disconnected,
                });
            }
            apply_half_failsafe(half, other, pipeline, Buttons::empty(), now_us, event_tx);
            if let Some(m) = half.mouse.as_mut() {
                m.on_surface = false;
                m.dx = 0.0;
                m.dy = 0.0;
            }
            half.imu = None;
            update_pair_connection_state(pair_state, half, other, event_tx);
            publish_pair_snapshot_ordered(pair_state, half, other, pipeline, snapshot_tx);
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn handle_half_event(
    ev: ControllerEvent,
    half: &mut HalfRuntime,
    other: &HalfRuntime,
    pair_state: &mut PairConnectionState,
    packet_counter: &mut u8,
    now_us: u64,
    pipeline: &mut InputPipeline,
    event_tx: &broadcast::Sender<PairedEvent>,
) {
    match ev {
        ControllerEvent::ConnectionStateChanged { from, to } => {
            half.conn_state = to;
            let _ = event_tx.send(PairedEvent::HalfConnectionStateChanged {
                side: half.side,
                from,
                to,
            });
            if to != ConnectionState::Connected {
                apply_half_failsafe(half, other, pipeline, Buttons::empty(), now_us, event_tx);
                if let Some(m) = half.mouse.as_mut() {
                    m.on_surface = false;
                    m.dx = 0.0;
                    m.dy = 0.0;
                }
                half.imu = None;
            }
            update_pair_connection_state(pair_state, half, other, event_tx);
        }
        ControllerEvent::PowerUpdated(power) => {
            half.power = power;
            let _ = event_tx.send(PairedEvent::HalfPowerUpdated {
                side: half.side,
                power,
            });
        }
        ControllerEvent::RawReport { report, .. } => {
            half.saw_raw = true;
            half.buttons = report.buttons;
            match half.side {
                PairSide::Left => {
                    if let Some(s) = report.left_stick {
                        half.stick_raw = Some(s);
                    }
                }
                PairSide::Right => {
                    if let Some(s) = report.right_stick {
                        half.stick_raw = Some(s);
                    }
                }
            }
            *packet_counter = packet_counter.wrapping_add(1);
            process_merged_pipeline(half, other, *packet_counter, now_us, pipeline, event_tx);
        }
        ControllerEvent::Input(input_ev) => match input_ev {
            InputEvent::MouseSurfaceChanged { on_surface, .. } => {
                if let Some(m) = half.mouse.as_mut() {
                    m.on_surface = on_surface;
                    if !on_surface {
                        m.dx = 0.0;
                        m.dy = 0.0;
                        m.locked_axis = None;
                    }
                }
                let _ = event_tx.send(PairedEvent::SideSensor {
                    side: half.side,
                    event: input_ev,
                });
            }
            InputEvent::MouseMoved(m) => {
                let prev_lock = half.mouse.and_then(|s| s.locked_axis);
                half.mouse = Some(MouseState {
                    raw: joy2_protocol::MouseRaw {
                        dx: m.raw_dx,
                        dy: m.raw_dy,
                        surface_quality: m.surface_quality,
                    },
                    on_surface: m.on_surface,
                    dx: m.dx,
                    dy: m.dy,
                    locked_axis: prev_lock,
                });
                let _ = event_tx.send(PairedEvent::SideSensor {
                    side: half.side,
                    event: input_ev,
                });
            }
            InputEvent::MouseSlider(_) | InputEvent::ImuGesture(_) => {
                let _ = event_tx.send(PairedEvent::SideSensor {
                    side: half.side,
                    event: input_ev,
                });
            }
            InputEvent::ImuUpdated(imu_state) => {
                half.imu = Some(imu_state);
                let _ = event_tx.send(PairedEvent::SideSensor {
                    side: half.side,
                    event: input_ev,
                });
            }
            InputEvent::FailsafeReset {
                released_buttons, ..
            } => {
                apply_half_failsafe(half, other, pipeline, released_buttons, now_us, event_tx);
            }
            InputEvent::ButtonGesture(g) if !half.saw_raw => {
                let changed = match g.gesture {
                    joy2_input::ButtonGestureKind::Pressed => {
                        half.buttons.insert(g.button.as_flag());
                        true
                    }
                    joy2_input::ButtonGestureKind::Released => {
                        half.buttons.remove(g.button.as_flag());
                        true
                    }
                    _ => false,
                };
                if changed {
                    *packet_counter = packet_counter.wrapping_add(1);
                    process_merged_pipeline(
                        half,
                        other,
                        *packet_counter,
                        now_us,
                        pipeline,
                        event_tx,
                    );
                }
            }
            InputEvent::StickMoved { state, .. } if !half.saw_raw => {
                half.stick_raw = Some(state.raw);
                *packet_counter = packet_counter.wrapping_add(1);
                process_merged_pipeline(half, other, *packet_counter, now_us, pipeline, event_tx);
            }
            _ => {}
        },
    }
}

fn process_merged_pipeline(
    half: &mut HalfRuntime,
    other: &HalfRuntime,
    packet_counter: u8,
    now_us: u64,
    pipeline: &mut InputPipeline,
    event_tx: &broadcast::Sender<PairedEvent>,
) {
    let (left_ref, right_ref) = order_halves(half, other);
    let merged = build_merged_report(left_ref, right_ref, packet_counter);
    for ev in pipeline.process_report(now_us, &merged) {
        let _ = event_tx.send(PairedEvent::Input(ev));
    }
    let active = match half.side {
        PairSide::Left => pipeline
            .snapshot()
            .left_stick
            .is_some_and(|s| s.polar.magnitude > 0.0),
        PairSide::Right => pipeline
            .snapshot()
            .right_stick
            .is_some_and(|s| s.polar.magnitude > 0.0),
    };
    half.stick_active = active;
}

fn apply_half_failsafe(
    half: &mut HalfRuntime,
    other: &HalfRuntime,
    pipeline: &mut InputPipeline,
    released_hint: Buttons,
    now_us: u64,
    event_tx: &broadcast::Sender<PairedEvent>,
) {
    let had_buttons = half.buttons;
    let had_stick = half.stick_active;
    let effective_released = if had_buttons.is_empty() {
        released_hint
    } else {
        had_buttons
    };
    if effective_released.is_empty() && !had_stick {
        return;
    }

    half.buttons = Buttons::empty();
    let stick_side = match half.side {
        PairSide::Left => StickSide::Left,
        PairSide::Right => StickSide::Right,
    };
    if had_stick {
        half.stick_raw = Some(neutral_raw_for(pipeline, stick_side));
    }
    half.stick_active = false;

    let (left_ref, right_ref) = order_halves(half, other);
    let merged = build_merged_report(left_ref, right_ref, 0);
    for ev in pipeline.process_report(now_us, &merged) {
        let _ = event_tx.send(PairedEvent::Input(ev));
    }
    let _ = event_tx.send(PairedEvent::HalfFailsafeReset {
        side: half.side,
        released_buttons: effective_released,
        timestamp_us: now_us,
    });
}

fn neutral_raw_for(pipeline: &InputPipeline, side: StickSide) -> StickRaw {
    let cal = pipeline.stick_calibration(side).unwrap_or_default();
    StickRaw {
        x: cal.center_x,
        y: cal.center_y,
    }
}

fn order_halves<'a>(a: &'a HalfRuntime, b: &'a HalfRuntime) -> (&'a HalfRuntime, &'a HalfRuntime) {
    match a.side {
        PairSide::Left => (a, b),
        PairSide::Right => (b, a),
    }
}

fn build_merged_report(
    left: &HalfRuntime,
    right: &HalfRuntime,
    packet_counter: u8,
) -> DecodedInputReport {
    DecodedInputReport {
        kind: DeviceKind::ProController2,
        report_id: 0x09,
        packet_counter,
        power: if left.power.battery_level <= right.power.battery_level {
            left.power
        } else {
            right.power
        },
        buttons: left.buttons | right.buttons,
        left_stick: left.stick_raw,
        right_stick: right.stick_raw,
        sensor_flags: 0x30,
        nfc_status: None,
        mouse: None,
        motion: None,
    }
}

fn id_matches_prefix(id: &DeviceId, query: Option<&str>) -> bool {
    let Some(q) = query else {
        return true;
    };
    let trimmed = q.trim();
    id.as_str() == trimmed
        || id
            .as_str()
            .to_ascii_lowercase()
            .starts_with(&trimmed.to_ascii_lowercase())
}

fn matches_pair_side(dev: &DiscoveredDevice, kind: DeviceKind, prefix: Option<&str>) -> bool {
    (dev.kind == kind || (dev.kind == DeviceKind::Unknown && prefix.is_some()))
        && id_matches_prefix(&dev.id, prefix)
}

fn matches_any_pair_side(
    dev: &DiscoveredDevice,
    left_prefix: Option<&str>,
    right_prefix: Option<&str>,
) -> bool {
    match dev.kind {
        DeviceKind::JoyCon2Left => id_matches_prefix(&dev.id, left_prefix),
        DeviceKind::JoyCon2Right => id_matches_prefix(&dev.id, right_prefix),
        DeviceKind::Unknown => {
            (left_prefix.is_some() && id_matches_prefix(&dev.id, left_prefix))
                || (right_prefix.is_some() && id_matches_prefix(&dev.id, right_prefix))
        }
        _ => false,
    }
}

fn update_pair_connection_state(
    pair_state: &mut PairConnectionState,
    a: &HalfRuntime,
    b: &HalfRuntime,
    event_tx: &broadcast::Sender<PairedEvent>,
) {
    let (left_ref, right_ref) = order_halves(a, b);
    let next = PairConnectionState::from_halves(left_ref.conn_state, right_ref.conn_state);
    if *pair_state != next {
        let from = *pair_state;
        *pair_state = next;
        let _ = event_tx.send(PairedEvent::ConnectionStateChanged { from, to: next });
    }
}

fn publish_pair_snapshot_ordered(
    pair_state: &PairConnectionState,
    a: &HalfRuntime,
    b: &HalfRuntime,
    pipeline: &InputPipeline,
    snapshot_tx: &watch::Sender<PairedSnapshot>,
) {
    let (left_ref, right_ref) = order_halves(a, b);
    publish_pair_snapshot(*pair_state, left_ref, right_ref, pipeline, snapshot_tx);
}

fn publish_pair_snapshot(
    connection_state: PairConnectionState,
    left: &HalfRuntime,
    right: &HalfRuntime,
    pipeline: &InputPipeline,
    snapshot_tx: &watch::Sender<PairedSnapshot>,
) {
    let _ = snapshot_tx.send(PairedSnapshot {
        connection_state,
        left_state: left.conn_state,
        right_state: right.conn_state,
        left_power: left.power,
        right_power: right.power,
        input: pipeline.snapshot().clone(),
        left_mouse: left.mouse,
        right_mouse: right.mouse,
        left_imu: left.imu,
        right_imu: right.imu,
    });
}
