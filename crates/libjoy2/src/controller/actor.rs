//! Active GATT controller actor loop and command scheduling helpers.

#[cfg(feature = "experimental-audio")]
use crate::audio::AudioEvent;
use crate::controller::config::{expand_haptic_pattern, led_mask_for, next_led_interval};
use crate::controller::{
    ConnectionState, ControllerConfig, ControllerEvent, ControllerSnapshot, HapticPattern,
    PlayerLedPattern,
};
use crate::error::Joy2Error;
#[cfg(feature = "nfc")]
use crate::nfc::NfcEvent;
use crate::profile::ControllerProfile;
use crate::transport::{BleConnection, CharProperties, DeviceId, WriteMode};
use futures::StreamExt;
use futures::future::BoxFuture;
use joy2_input::{
    DecodedInputReport, InputPipeline, InputPipelineConfig, PowerInfo, SpiFlashResponse,
    StickCalibration, StickSide,
};
#[cfg(feature = "nfc")]
use joy2_protocol::NfcProcessorState;
#[cfg(feature = "experimental-audio")]
use joy2_protocol::uuid::INPUT_PROCON2_HEADSET;
use joy2_protocol::uuid::{COMMAND_RESPONSE, COMMAND_WRITE, rumble_uuid_for};
use joy2_protocol::{
    DeviceKind, FeatureMask, HapticPreset, HdRumble2Actuator, HdRumble2EncodeOptions,
    VendorResponseFrame, build_activate_features, build_enable_hd_rumble,
    build_hd_rumble2_packet_for, build_hd_rumble2_stop_packet, build_play_haptic_preset,
    build_set_feature_mask, build_set_player_leds, build_spi_flash_read, build_vendor_91_command,
    decode_input_report,
};
#[cfg(feature = "experimental-audio")]
use joy2_protocol::{HeadsetJackState, HeadsetOpusAssembler, decode_procon2_headset_report};
use std::collections::VecDeque;
use std::sync::Arc;
use std::time::Duration;
use tokio::sync::{broadcast, mpsc, oneshot, watch};
use tokio::time::Instant;
use tracing::{debug, warn};
use uuid::Uuid;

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

pub(super) enum ActorCommand {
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
    UpdateInputConfig {
        config: InputPipelineConfig,
        reply: oneshot::Sender<()>,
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

pub(super) fn build_exported_profile(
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
pub(super) async fn run_controller_actor(
    id: DeviceId,
    kind: DeviceKind,
    input_uuid: Uuid,
    has_command_response: bool,
    #[cfg_attr(not(feature = "experimental-audio"), allow(unused_variables))]
    initial_headset_input: bool,
    mut conn: Box<dyn BleConnection>,
    mut pipeline: InputPipeline,
    mut config: ControllerConfig,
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

    let mut initial_link_lost = false;
    if kind.capabilities().player_led_count > 0
        && let Some(pat) = config.initial_led_pattern
    {
        led_pattern = Some(pat);
        led_blink_on = true;
        let frame = build_set_player_leds(led_mask_for(pat, true));
        if let Err(err) = write_command_paced(
            conn.as_mut(),
            &mut last_cmd_write_at,
            config.command_write_pacing,
            &frame,
        )
        .await
        {
            warn!(id = %id, "initial LED pattern write failed: {err}");
            if is_link_loss(&err, conn.as_ref()).await {
                initial_link_lost = true;
            }
        }
        next_led_at = next_led_interval(led_pattern, config.keepalive_led_interval)
            .map(|d| Instant::now() + d);
    }

    'session: loop {
        let mut disconnect_reply: Option<oneshot::Sender<Result<(), Joy2Error>>> = None;
        let mut manual_stop = false;

        if !std::mem::take(&mut initial_link_lost) {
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
                                    if is_link_loss(&err, conn.as_ref()).await {
                                        break;
                                    }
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
                                    if is_link_loss(&err, conn.as_ref()).await {
                                        break;
                                    }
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
                            if is_link_loss(&err, conn.as_ref()).await {
                                break;
                            }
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
                                let link_lost = match &res {
                                    Err(err) => {
                                        let lost = is_link_loss(err, conn.as_ref()).await;
                                        if lost {
                                            warn!(id = %id, char = %char_uuid, "write failed due to link loss: {err}");
                                        }
                                        lost
                                    }
                                    Ok(()) => false,
                                };
                                let _ = reply.send(res);
                                if link_lost {
                                    break;
                                }
                            }
                            ActorCommand::SetFeatureMask { mask, delay, reply } => {
                                active_feature_mask = Some(mask);
                                let res =
                                    activate_feature_mask_on_conn(conn.as_mut(), mask, delay).await;
                                let link_lost = match &res {
                                    Ok(()) => {
                                        last_cmd_write_at = Some(Instant::now());
                                        false
                                    }
                                    Err(err) => {
                                        let lost = is_link_loss(err, conn.as_ref()).await;
                                        if lost {
                                            warn!(id = %id, "feature mask activation failed due to link loss: {err}");
                                        }
                                        lost
                                    }
                                };
                                let _ = reply.send(res);
                                if link_lost {
                                    break;
                                }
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
                                    let link_lost = match &res {
                                        Ok(()) => {
                                            if !queue.is_empty() {
                                                haptic_queue = queue;
                                                next_haptic_at = Some(Instant::now() + delay_after);
                                            }
                                            false
                                        }
                                        Err(err) => {
                                            let lost = is_link_loss(err, conn.as_ref()).await;
                                            if lost {
                                                warn!(id = %id, "haptic pattern write failed due to link loss: {err}");
                                            }
                                            lost
                                        }
                                    };
                                    let _ = reply.send(res);
                                    if link_lost {
                                        break;
                                    }
                                } else {
                                    let _ = reply.send(Ok(()));
                                }
                            }
                            ActorCommand::StopHaptics => {
                                haptic_queue.clear();
                                next_haptic_at = None;
                            }
                            ActorCommand::InitHdRumble { reply } => {
                                let (res, link_lost) = if kind.capabilities().has_haptics {
                                    let res = hd_rumble
                                        .ensure_init(
                                            conn.as_mut(),
                                            &mut last_cmd_write_at,
                                            config.command_write_pacing,
                                        )
                                        .await;
                                    let link_lost = match &res {
                                        Err(err)
                                            if !matches!(err, Joy2Error::UnsupportedCapability(_)) =>
                                        {
                                            let lost = is_link_loss(err, conn.as_ref()).await;
                                            if lost {
                                                warn!(id = %id, "HD Rumble 2 init failed due to link loss: {err}");
                                            }
                                            lost
                                        }
                                        _ => false,
                                    };
                                    (res, link_lost)
                                } else {
                                    (Err(Joy2Error::UnsupportedCapability("haptics")), false)
                                };
                                let _ = reply.send(res);
                                if link_lost {
                                    break;
                                }
                            }
                            ActorCommand::PlayHdRumbleTone {
                                left,
                                right,
                                duration,
                                options,
                                reply,
                            } => {
                                let (res, link_lost) = if kind.capabilities().has_haptics {
                                    let res = hd_rumble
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
                                        .await;
                                    let link_lost = match &res {
                                        Err(err)
                                            if !matches!(err, Joy2Error::UnsupportedCapability(_)) =>
                                        {
                                            let lost = is_link_loss(err, conn.as_ref()).await;
                                            if lost {
                                                warn!(id = %id, "HD Rumble 2 tone write failed due to link loss: {err}");
                                            }
                                            lost
                                        }
                                        _ => false,
                                    };
                                    (res, link_lost)
                                } else {
                                    (Err(Joy2Error::UnsupportedCapability("haptics")), false)
                                };
                                let _ = reply.send(res);
                                if link_lost {
                                    break;
                                }
                            }
                            ActorCommand::StopHdRumble { reply } => {
                                let (res, link_lost) = if kind.capabilities().has_haptics {
                                    let res = hd_rumble.stop(conn.as_mut(), kind).await;
                                    let link_lost = match &res {
                                        Err(err)
                                            if !matches!(err, Joy2Error::UnsupportedCapability(_)) =>
                                        {
                                            let lost = is_link_loss(err, conn.as_ref()).await;
                                            if lost {
                                                warn!(id = %id, "HD Rumble 2 stop write failed due to link loss: {err}");
                                            }
                                            lost
                                        }
                                        _ => false,
                                    };
                                    (res, link_lost)
                                } else {
                                    (Err(Joy2Error::UnsupportedCapability("haptics")), false)
                                };
                                let _ = reply.send(res);
                                if link_lost {
                                    break;
                                }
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
                                let link_lost = match &res {
                                    Ok(()) => {
                                        led_pattern = if matches!(pattern, PlayerLedPattern::Off) {
                                            None
                                        } else {
                                            Some(pattern)
                                        };
                                        led_blink_on = true;
                                        next_led_at =
                                            next_led_interval(led_pattern, config.keepalive_led_interval)
                                                .map(|d| Instant::now() + d);
                                        false
                                    }
                                    Err(err) => {
                                        let lost = is_link_loss(err, conn.as_ref()).await;
                                        if lost {
                                            warn!(id = %id, "player LED write failed due to link loss: {err}");
                                        }
                                        lost
                                    }
                                };
                                let _ = reply.send(res);
                                if link_lost {
                                    break;
                                }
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
                                            let link_lost = is_link_loss(&err, conn.as_ref()).await;
                                            if link_lost {
                                                warn!(id = %id, "SPI flash read write failed due to link loss: {err}");
                                            }
                                            let _ = reply.send(Err(err));
                                            if link_lost {
                                                break;
                                            }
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
                                            let link_lost = is_link_loss(&err, conn.as_ref()).await;
                                            if link_lost {
                                                warn!(id = %id, "vendor command write failed due to link loss: {err}");
                                            }
                                            let _ = reply.send(Err(err));
                                            if link_lost {
                                                break;
                                            }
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
                                    let link_lost = match &res {
                                        Ok(()) => {
                                            headset_stream_enabled = true;
                                            false
                                        }
                                        Err(err) => {
                                            let lost = is_link_loss(err, conn.as_ref()).await;
                                            if lost {
                                                warn!(id = %id, "headset audio subscribe failed due to link loss: {err}");
                                            }
                                            lost
                                        }
                                    };
                                    let _ = reply.send(res);
                                    if link_lost {
                                        break;
                                    }
                                }
                            }
                            ActorCommand::SetStickCalibration { side, calibration } => {
                                pipeline.set_stick_calibration(side, calibration);
                            }
                            ActorCommand::UpdateInputConfig {
                                config: new_input,
                                reply,
                            } => {
                                apply_input_config_update(&mut pipeline, &mut config, new_input);
                                let _ = reply.send(());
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
                        &mut config,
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
                                &mut config,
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
                            let mut restore_link_lost = false;
                            if hd_rumble.enabled_ever
                                && let Err(err) = hd_rumble
                                    .ensure_init(
                                        conn.as_mut(),
                                        &mut last_cmd_write_at,
                                        config.command_write_pacing,
                                    )
                                    .await
                            {
                                warn!(id = %id, attempt, "reconnect HD Rumble 2 init failed: {err}");
                                if is_link_loss(&err, conn.as_ref()).await {
                                    restore_link_lost = true;
                                }
                            }
                            if !restore_link_lost && let Some(pat) = led_pattern {
                                led_blink_on = true;
                                let frame = build_set_player_leds(led_mask_for(pat, led_blink_on));
                                if let Err(err) = write_command_paced(
                                    conn.as_mut(),
                                    &mut last_cmd_write_at,
                                    config.command_write_pacing,
                                    &frame,
                                )
                                .await
                                {
                                    warn!(id = %id, attempt, "reconnect LED pattern write failed: {err}");
                                    if is_link_loss(&err, conn.as_ref()).await {
                                        restore_link_lost = true;
                                    }
                                }
                                if !restore_link_lost {
                                    next_led_at = next_led_interval(
                                        led_pattern,
                                        config.keepalive_led_interval,
                                    )
                                    .map(|d| Instant::now() + d);
                                }
                            }
                            if restore_link_lost {
                                hd_rumble.on_link_down();
                                next_led_at = None;
                                let _ = conn.disconnect().await;
                            } else {
                                transition_state(
                                    &mut conn_state,
                                    ConnectionState::Connected,
                                    &event_tx,
                                );
                                publish_snapshot(kind, conn_state, &pipeline, &snapshot_tx);
                                continue 'session;
                            }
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

fn apply_input_config_update(
    pipeline: &mut InputPipeline,
    config: &mut ControllerConfig,
    new_input: InputPipelineConfig,
) {
    pipeline.update_config(new_input.clone());
    config.input = new_input;
    if let Some(cal) = pipeline.stick_calibration(StickSide::Left) {
        config.input.left_calibration = cal;
    }
    if let Some(cal) = pipeline.stick_calibration(StickSide::Right) {
        config.input.right_calibration = cal;
    }
}

#[allow(clippy::too_many_arguments)]
fn handle_reconnect_cmd(
    maybe_cmd: Option<ActorCommand>,
    id: &DeviceId,
    kind: DeviceKind,
    config: &mut ControllerConfig,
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
        Some(ActorCommand::UpdateInputConfig {
            config: new_input,
            reply,
        }) => {
            apply_input_config_update(pipeline, config, new_input);
            let _ = reply.send(());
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

async fn is_link_loss(err: &Joy2Error, conn: &dyn BleConnection) -> bool {
    matches!(err, Joy2Error::Disconnected(_))
        || matches!(
            conn.is_connected().await,
            Ok(false) | Err(Joy2Error::Disconnected(_))
        )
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
