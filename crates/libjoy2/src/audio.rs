//! Feature-gated (`experimental-audio`) Pro Controller 2 3.5mm headset audio session.

use crate::controller::Controller;
use crate::error::Joy2Error;
use crate::transport::WriteMode;
use joy2_protocol::audio::{
    AudioConfig, AudioOutputFrame, HeadsetAudioFrame, HeadsetJackState, OpusMicPacket,
};
use tokio::sync::{broadcast, watch};
use uuid::Uuid;

/// Asynchronous events emitted by [`AudioSession`].
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[non_exhaustive]
pub enum AudioEvent {
    JackStateChanged {
        previous: HeadsetJackState,
        current: HeadsetJackState,
    },
    MicFrameReceived(HeadsetAudioFrame),
    OpusPacketReceived(OpusMicPacket),
}

/// Experimental Pro Controller 2 headset audio & 3.5mm jack session (`7492866c-...0f9`).
#[derive(Clone)]
pub struct AudioSession {
    controller: Controller,
    jack_rx: watch::Receiver<HeadsetJackState>,
    event_tx: broadcast::Sender<AudioEvent>,
    config: AudioConfig,
}

impl AudioSession {
    pub(crate) const fn new(
        controller: Controller,
        jack_rx: watch::Receiver<HeadsetJackState>,
        event_tx: broadcast::Sender<AudioEvent>,
        config: AudioConfig,
    ) -> Self {
        Self {
            controller,
            jack_rx,
            event_tx,
            config,
        }
    }

    /// Returns the most recently reported 3.5mm headset jack state.
    #[must_use]
    pub fn jack_state(&self) -> HeadsetJackState {
        *self.jack_rx.borrow()
    }

    /// Returns the default/active experimental audio configuration.
    #[must_use]
    pub const fn config(&self) -> AudioConfig {
        self.config
    }

    /// Subscribes to `7492866c-...0f9` (`INPUT_PROCON2_HEADSET`) notifications if present on the
    /// connected controller's GATT table (FW 2.0.0+).
    pub async fn enable_headset_stream(&self) -> Result<(), Joy2Error> {
        self.controller.enable_headset_audio_stream().await
    }

    /// Subscribes to jack state changes and captured headset mic/audio frames.
    #[must_use]
    pub fn subscribe_events(&self) -> broadcast::Receiver<AudioEvent> {
        self.event_tx.subscribe()
    }

    /// Writes an outbound raw experimental audio payload to `char_uuid` (`WriteWithoutResponse`).
    pub async fn send_raw_audio_packet(
        &self,
        char_uuid: Uuid,
        frame: AudioOutputFrame,
    ) -> Result<(), Joy2Error> {
        self.controller
            .send_raw_command(char_uuid, frame.payload, WriteMode::WithoutResponse)
            .await
    }
}
