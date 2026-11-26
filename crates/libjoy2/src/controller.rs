//! Controller lifecycle, background actor loop, snapshot watch, and event streaming.

use crate::error::Joy2Error;
use crate::transport::{BleConnection, DeviceId, WriteMode};
use futures::StreamExt;
use futures::future::BoxFuture;
use joy2_input::{
    ChordRule, DeadzoneConfig, DialConfig, DirectionConfig, GestureConfig, ImuConfig, InputEvent,
    InputPipeline, InputPipelineConfig, InputSnapshot, MouseConfig, Orientation, StickCalibration,
};
use joy2_protocol::uuid::COMMAND_WRITE;
use joy2_protocol::{
    Capabilities, DecodedInputReport, DeviceKind, FeatureMask, HapticPreset, PlayerLedMask,
    PowerInfo, build_activate_features, build_play_haptic_preset, build_set_feature_mask,
    build_set_player_leds, build_spi_flash_read, decode_input_report,
};
use std::sync::Arc;
use std::time::Duration;
use tokio::sync::{broadcast, mpsc, oneshot, watch};
use tokio::time::Instant;
use tracing::{debug, warn};
use uuid::Uuid;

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

    /// Computes wait duration before reconnect `attempt` (0-indexed), respecting `min_cooldown` and `max_delay`.
    #[must_use]
    pub fn delay_for_attempt(&self, attempt: u32) -> Duration {
        let factor = self.multiplier.max(1.0).powi(attempt.min(16) as i32);
        let scaled_secs = self.initial_delay.as_secs_f64() * factor;
        let clamped = Duration::from_secs_f64(scaled_secs.min(self.max_delay.as_secs_f64()));
        clamped.max(self.min_cooldown)
    }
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

    #[must_use]
    pub fn with_emit_raw_reports(mut self, emit: bool) -> Self {
        self.emit_raw_reports = emit;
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

pub(crate) type ReconnectFn =
    Arc<dyn Fn() -> BoxFuture<'static, Result<Box<dyn BleConnection>, Joy2Error>> + Send + Sync>;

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
    RecenterImu,
    Disconnect {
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
}

impl Controller {
    pub(crate) fn spawn(
        id: DeviceId,
        kind: DeviceKind,
        input_uuid: Uuid,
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

        let handle = Self {
            id: id.clone(),
            kind,
            capabilities: kind.capabilities(),
            feature_activation_delay: config.feature_activation_delay,
            snapshot_rx,
            event_tx: event_tx.clone(),
            cmd_tx,
        };

        tokio::spawn(run_controller_actor(
            id,
            kind,
            input_uuid,
            conn,
            pipeline,
            config,
            reconnect_fn,
            snapshot_tx,
            event_tx,
            cmd_rx,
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
        if self.capabilities.player_led_count == 0 {
            return Err(Joy2Error::UnsupportedCapability("player_leds"));
        }
        self.send_raw_command(
            COMMAND_WRITE,
            build_set_player_leds(led_mask).to_vec(),
            WriteMode::WithoutResponse,
        )
        .await
    }

    /// Sets the 4 player LEDs using a typed [`PlayerLedMask`].
    pub async fn set_player_led_mask(&self, mask: PlayerLedMask) -> Result<(), Joy2Error> {
        self.set_player_leds(mask.bits()).await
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

    /// Sends a SPI flash read request (`0x02 0x91`) for `length` bytes starting at `address`.
    pub async fn request_spi_flash_read(&self, address: u32, length: u8) -> Result<(), Joy2Error> {
        self.send_raw_command(
            COMMAND_WRITE,
            build_spi_flash_read(address, length).to_vec(),
            WriteMode::WithoutResponse,
        )
        .await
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

    /// Gracefully disconnects the controller and flushes all active inputs via failsafe.
    pub async fn disconnect(&self) -> Result<(), Joy2Error> {
        let (reply_tx, reply_rx) = oneshot::channel();
        if self
            .cmd_tx
            .send(ActorCommand::Disconnect { reply: reply_tx })
            .await
            .is_err()
        {
            return Ok(());
        }
        reply_rx.await.unwrap_or(Ok(()))
    }
}

#[allow(clippy::too_many_arguments)]
async fn run_controller_actor(
    id: DeviceId,
    kind: DeviceKind,
    input_uuid: Uuid,
    mut conn: Box<dyn BleConnection>,
    mut pipeline: InputPipeline,
    config: ControllerConfig,
    reconnect_fn: Option<ReconnectFn>,
    snapshot_tx: watch::Sender<ControllerSnapshot>,
    event_tx: broadcast::Sender<ControllerEvent>,
    mut cmd_rx: mpsc::Receiver<ActorCommand>,
) {
    let start = Instant::now();
    let mut conn_state = ConnectionState::Connected;
    let mut last_power: Option<PowerInfo> = None;
    let mut active_feature_mask = config.feature_mask;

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

    'session: loop {
        let mut disconnect_reply: Option<oneshot::Sender<Result<(), Joy2Error>>> = None;
        let mut manual_stop = false;

        loop {
            let next_sleep = pipeline
                .next_deadline_us()
                .map(|deadline_us| tokio::time::sleep_until(start + Duration::from_micros(deadline_us)));
            tokio::pin!(next_sleep);

            tokio::select! {
                maybe_pkt = notif_stream.next() => {
                    let Some(pkt) = maybe_pkt else {
                        debug!(id = %id, "notification stream ended");
                        break;
                    };
                    let now_us = start.elapsed().as_micros() as u64;
                    match decode_input_report(pkt.characteristic, kind, &pkt.payload) {
                        Ok(decoded) => {
                            if last_power != Some(decoded.power) {
                                last_power = Some(decoded.power);
                                let _ = event_tx.send(ControllerEvent::PowerUpdated(decoded.power));
                            }
                            if config.emit_raw_reports {
                                let _ = event_tx.send(ControllerEvent::RawReport {
                                    characteristic: pkt.characteristic,
                                    report: decoded,
                                    timestamp_us: now_us,
                                });
                            }
                            for ev in pipeline.process_report(now_us, &decoded) {
                                let _ = event_tx.send(ControllerEvent::Input(ev));
                            }
                            publish_snapshot(kind, conn_state, &pipeline, &snapshot_tx);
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
                maybe_cmd = cmd_rx.recv() => {
                    let Some(cmd) = maybe_cmd else {
                        manual_stop = true;
                        break;
                    };
                    match cmd {
                        ActorCommand::Write { char_uuid, data, mode, reply } => {
                            let res = conn.write(char_uuid, &data, mode).await;
                            let _ = reply.send(res);
                        }
                        ActorCommand::SetFeatureMask { mask, delay, reply } => {
                            active_feature_mask = Some(mask);
                            let res =
                                activate_feature_mask_on_conn(conn.as_mut(), mask, delay).await;
                            let _ = reply.send(res);
                        }
                        ActorCommand::RecenterImu => {
                            pipeline.recenter_imu();
                            publish_snapshot(kind, conn_state, &pipeline, &snapshot_tx);
                        }
                        ActorCommand::Disconnect { reply } => {
                            disconnect_reply = Some(reply);
                            manual_stop = true;
                            break;
                        }
                    }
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
                    match maybe_cmd {
                        None | Some(ActorCommand::Disconnect { .. }) => {
                            if let Some(ActorCommand::Disconnect { reply }) = maybe_cmd {
                                let _ = reply.send(Ok(()));
                            }
                            transition_state(&mut conn_state, ConnectionState::Disconnected, &event_tx);
                            publish_snapshot(kind, conn_state, &pipeline, &snapshot_tx);
                            break 'session;
                        }
                        Some(ActorCommand::Write { reply, .. })
                        | Some(ActorCommand::SetFeatureMask { reply, .. }) => {
                            let _ = reply.send(Err(Joy2Error::Disconnected("reconnecting".into())));
                        }
                        Some(ActorCommand::RecenterImu) => {
                            pipeline.recenter_imu();
                            publish_snapshot(kind, conn_state, &pipeline, &snapshot_tx);
                        }
                    }
                }
            }

            transition_state(&mut conn_state, ConnectionState::Reconnecting, &event_tx);
            publish_snapshot(kind, conn_state, &pipeline, &snapshot_tx);

            match connector().await {
                Ok(mut new_conn) => {
                    let init_res = async {
                        let profile = new_conn.discover_gatt().await?;
                        new_conn.subscribe(input_uuid).await?;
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
                        new_conn.notifications().await
                    }
                    .await;

                    match init_res {
                        Ok(new_stream) => {
                            conn = new_conn;
                            notif_stream = new_stream;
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
                FeatureMask::BUTTONS
                    | FeatureMask::STICKS
                    | FeatureMask::IMU
                    | FeatureMask::MOUSE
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
}
