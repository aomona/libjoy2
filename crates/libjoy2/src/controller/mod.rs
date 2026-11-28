//! Controller lifecycle, configuration, snapshot watch, and event streaming.

mod actor;
mod config;

pub use config::{
    ConnectionState, ControllerConfig, HapticPattern, HapticSafetyConfig, PlayerLedPattern,
    ReconnectPolicy,
};

#[cfg(feature = "experimental-audio")]
use crate::audio::{AudioEvent, AudioSession};
use crate::bond::{BondResult, detect_local_bluetooth_address, generate_bond_keys};
use crate::error::Joy2Error;
#[cfg(feature = "nfc")]
use crate::nfc::{NfcEvent, NfcSession};
use crate::profile::ControllerProfile;
use crate::transport::{BleConnection, DeviceId, WriteMode};
use actor::{ActorCommand, run_controller_actor};
pub(crate) use actor::{ReconnectFn, activate_feature_mask_on_conn};
use joy2_input::{
    DecodedInputReport, FactoryDeviceInfo, FactoryStickCalibration, InputEvent, InputPipeline,
    InputPipelineConfig, InputSnapshot, PowerInfo, SpiFlashResponse, StickCalibration, StickSide,
};
#[cfg(feature = "nfc")]
use joy2_protocol::NfcProcessorState;
use joy2_protocol::uuid::{COMMAND_WRITE, output_uuid_for, rumble_uuid_for};
#[cfg(feature = "experimental-audio")]
use joy2_protocol::{AudioConfig, HeadsetJackState};
use joy2_protocol::{
    BtAddress, CMD_BLUETOOTH_PAIRING, Capabilities, DeviceKind, FeatureMask,
    HD_RUMBLE2_BLE_PACKET_LEN, HapticPreset, HdRumble2Actuator, HdRumble2EncodeOptions,
    PlayerLedMask, SPI_ADDR_FACTORY_DEVICE_INFO, SPI_ADDR_PRIMARY_STICK_CAL,
    SPI_ADDR_SECONDARY_STICK_CAL, SPI_LEN_FACTORY_DEVICE_INFO, SPI_LEN_STICK_CAL_READ,
    SUBCMD_BOND_CONFIRM_LTK, SUBCMD_BOND_EXCHANGE_ADDRESSES, SUBCMD_BOND_EXCHANGE_KEYS,
    SUBCMD_BOND_FINALISE, VendorResponseFrame, build_bond_confirm_ltk_payload,
    build_bond_exchange_addresses_payload, build_bond_exchange_keys_payload,
    build_bond_finalise_payload, build_enable_hd_rumble, build_play_haptic_preset,
    build_spi_flash_read, parse_bond_exchange_addresses_response,
};
use std::time::Duration;
use tokio::sync::{broadcast, mpsc, oneshot, watch};
use uuid::Uuid;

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

/// Handle to a connected Switch 2 controller (Joy-Con 2 or Pro Controller 2) running an asynchronous input pipeline.
#[derive(Clone)]
#[doc(alias = "joycon2")]
#[doc(alias = "Joy-Con 2")]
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

    /// Returns `true` if the underlying controller actor task has terminated.
    #[must_use]
    pub fn is_closed(&self) -> bool {
        self.cmd_tx.is_closed()
    }

    /// Waits until the underlying controller actor task has terminated.
    pub async fn closed(&self) {
        self.cmd_tx.closed().await;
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
    /// [`COMMAND_RESPONSE`](joy2_protocol::uuid::COMMAND_RESPONSE) notification (with a 2-second timeout).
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
        FactoryDeviceInfo::parse(&resp.data).map_err(Into::into)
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
    /// and awaits the matching [`VendorResponseFrame`] notification on
    /// [`COMMAND_RESPONSE`](joy2_protocol::uuid::COMMAND_RESPONSE) (with a 2-second timeout).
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

    /// Updates the active [`InputPipelineConfig`] at runtime without disconnecting BLE.
    ///
    /// Previously applied factory stick calibrations and learned IMU bias are preserved when the
    /// stick calibration fields are left at [`StickCalibration::default`].
    pub async fn update_input_config(&self, config: InputPipelineConfig) -> Result<(), Joy2Error> {
        let (reply_tx, reply_rx) = oneshot::channel();
        self.cmd_tx
            .send(ActorCommand::UpdateInputConfig {
                config,
                reply: reply_tx,
            })
            .await
            .map_err(|_| Joy2Error::Disconnected("controller actor closed".into()))?;
        reply_rx
            .await
            .map_err(|_| Joy2Error::Disconnected("controller actor dropped reply".into()))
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
