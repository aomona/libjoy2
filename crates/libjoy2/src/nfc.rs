//! Feature-gated (`nfc`) Switch 2 NFC processor monitor and raw command session.

use crate::controller::Controller;
use crate::error::Joy2Error;
use joy2_protocol::VendorResponseFrame;
use joy2_protocol::nfc::{AmiiboId, NfcProcessorState, NfcUid};
use tokio::sync::{broadcast, watch};

/// Asynchronous events emitted by [`NfcSession`].
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[non_exhaustive]
pub enum NfcEvent {
    ProcessorStateChanged {
        previous: NfcProcessorState,
        current: NfcProcessorState,
    },
    TagDetected {
        uid: NfcUid,
        amiibo_id: Option<AmiiboId>,
    },
    TagRemoved,
    RawCommandResponse(VendorResponseFrame),
}

/// High-level NFC monitor and raw `0x91` vendor command session for a connected controller.
#[derive(Clone)]
pub struct NfcSession {
    controller: Controller,
    state_rx: watch::Receiver<NfcProcessorState>,
    event_tx: broadcast::Sender<NfcEvent>,
}

impl NfcSession {
    pub(crate) const fn new(
        controller: Controller,
        state_rx: watch::Receiver<NfcProcessorState>,
        event_tx: broadcast::Sender<NfcEvent>,
    ) -> Self {
        Self {
            controller,
            state_rx,
            event_tx,
        }
    }

    /// Returns the most recently observed onboard NFC processor state (`Idle` / `Active(raw)`).
    #[must_use]
    pub fn processor_state(&self) -> NfcProcessorState {
        *self.state_rx.borrow()
    }

    /// Subscribes to [`NfcEvent`] state transitions and command responses.
    #[must_use]
    pub fn subscribe_events(&self) -> broadcast::Receiver<NfcEvent> {
        self.event_tx.subscribe()
    }

    /// Sends a generic `0x91` vendor command on `COMMAND_WRITE` and awaits its matching
    /// [`VendorResponseFrame`] notification on `COMMAND_RESPONSE`.
    pub async fn send_raw_command(
        &self,
        cmd: u8,
        subcmd: u8,
        payload: &[u8],
    ) -> Result<VendorResponseFrame, Joy2Error> {
        let frame = self
            .controller
            .send_vendor_91_command(cmd, subcmd, payload)
            .await?;
        let _ = self
            .event_tx
            .send(NfcEvent::RawCommandResponse(frame.clone()));
        Ok(frame)
    }
}
