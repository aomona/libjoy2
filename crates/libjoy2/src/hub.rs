//! Multi-controller connection hub aggregating events and lifecycles across multiple devices.

use crate::controller::{Controller, ControllerConfig, ControllerEvent, ControllerSnapshot};
use crate::error::Joy2Error;
use crate::manager::Joy2Manager;
use crate::transport::{DeviceId, Transport};
use joy2_protocol::DeviceKind;
use std::collections::HashMap;
use std::time::Duration;
use tokio::sync::broadcast;
use tokio::task::JoinHandle;
use tracing::warn;

const DEFAULT_HUB_CHANNEL_CAPACITY: usize = 2048;
const FORWARD_DRAIN_TIMEOUT: Duration = Duration::from_millis(250);

/// Asynchronous event tagged with the originating controller's [`DeviceId`] and [`DeviceKind`].
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct HubEvent {
    pub device_id: DeviceId,
    pub kind: DeviceKind,
    pub event: ControllerEvent,
}

struct ManagedController {
    controller: Controller,
    forward_task: JoinHandle<()>,
}

/// Coordinates multiple simultaneously connected controllers and merges their event streams.
pub struct ControllerHub {
    controllers: HashMap<DeviceId, ManagedController>,
    event_tx: broadcast::Sender<HubEvent>,
}

impl Default for ControllerHub {
    fn default() -> Self {
        Self::new()
    }
}

impl ControllerHub {
    /// Creates an empty [`ControllerHub`] with the default merged event buffer (`2048`).
    #[must_use]
    pub fn new() -> Self {
        Self::with_capacity(DEFAULT_HUB_CHANNEL_CAPACITY)
    }

    /// Creates an empty [`ControllerHub`] with a custom broadcast channel capacity.
    #[must_use]
    pub fn with_capacity(capacity: usize) -> Self {
        let (event_tx, _) = broadcast::channel(capacity.max(16));
        Self {
            controllers: HashMap::new(),
            event_tx,
        }
    }

    /// Subscribes to merged [`HubEvent`] notifications from all managed controllers.
    #[must_use]
    pub fn subscribe_events(&self) -> broadcast::Receiver<HubEvent> {
        self.event_tx.subscribe()
    }

    /// Attaches an already connected [`Controller`] and its event receiver to this hub.
    pub fn attach(
        &mut self,
        controller: Controller,
        mut events: broadcast::Receiver<ControllerEvent>,
    ) -> DeviceId {
        let id = controller.id().clone();
        let kind = controller.kind();
        if let Some(prev) = self.controllers.remove(&id) {
            prev.forward_task.abort();
        }

        let hub_tx = self.event_tx.clone();
        let task_id = id.clone();
        let forward_task = tokio::spawn(async move {
            loop {
                match events.recv().await {
                    Ok(event) => {
                        let _ = hub_tx.send(HubEvent {
                            device_id: task_id.clone(),
                            kind,
                            event,
                        });
                    }
                    Err(broadcast::error::RecvError::Lagged(skipped)) => {
                        warn!(id = %task_id, "hub forwarder lagged by {skipped} controller event(s)");
                    }
                    Err(broadcast::error::RecvError::Closed) => break,
                }
            }
        });

        self.controllers.insert(
            id.clone(),
            ManagedController {
                controller,
                forward_task,
            },
        );
        id
    }

    /// Connects to `id` through `manager`, attaches the resulting controller, and returns its handle.
    pub async fn connect<T: Transport>(
        &mut self,
        manager: &Joy2Manager<T>,
        id: &DeviceId,
        config: ControllerConfig,
    ) -> Result<Controller, Joy2Error> {
        let (controller, events) = manager.connect_with_events(id, config).await?;
        let _ = self.attach(controller.clone(), events);
        Ok(controller)
    }

    /// Returns a reference to the [`Controller`] registered under `id`, if present.
    #[must_use]
    pub fn get(&self, id: &DeviceId) -> Option<&Controller> {
        self.controllers.get(id).map(|entry| &entry.controller)
    }

    /// Returns the number of controllers currently registered in the hub.
    #[must_use]
    pub fn len(&self) -> usize {
        self.controllers.len()
    }

    /// Returns `true` if no controllers are currently attached.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.controllers.is_empty()
    }

    /// Collects all registered [`DeviceId`]s.
    #[must_use]
    pub fn device_ids(&self) -> Vec<DeviceId> {
        self.controllers.keys().cloned().collect()
    }

    /// Iterates over all attached [`Controller`] handles.
    pub fn controllers(&self) -> impl Iterator<Item = &Controller> {
        self.controllers.values().map(|entry| &entry.controller)
    }

    /// Collects the latest [`ControllerSnapshot`] for every attached controller.
    #[must_use]
    pub fn snapshots(&self) -> Vec<(DeviceId, ControllerSnapshot)> {
        self.controllers
            .iter()
            .map(|(id, entry)| (id.clone(), entry.controller.snapshot()))
            .collect()
    }

    /// Detaches `id` from hub forwarding and returns its [`Controller`] without disconnecting it.
    pub fn detach(&mut self, id: &DeviceId) -> Option<Controller> {
        let entry = self.controllers.remove(id)?;
        entry.forward_task.abort();
        Some(entry.controller)
    }

    /// Disconnects `id`, waits briefly for its final failsafe events to flush, and removes it.
    pub async fn disconnect(&mut self, id: &DeviceId) -> Result<(), Joy2Error> {
        let Some(entry) = self.controllers.remove(id) else {
            return Err(Joy2Error::DeviceNotFound(id.to_string()));
        };
        disconnect_entry(entry, false).await
    }

    /// Clears outputs, puts `id` to sleep via BLE disconnect, drains final events, and removes it.
    pub async fn sleep_and_disconnect(&mut self, id: &DeviceId) -> Result<(), Joy2Error> {
        let Some(entry) = self.controllers.remove(id) else {
            return Err(Joy2Error::DeviceNotFound(id.to_string()));
        };
        disconnect_entry(entry, true).await
    }

    /// Disconnects every attached controller cleanly.
    pub async fn disconnect_all(&mut self) {
        let entries: Vec<ManagedController> =
            self.controllers.drain().map(|(_, entry)| entry).collect();
        futures::future::join_all(
            entries
                .into_iter()
                .map(|entry| disconnect_entry(entry, false)),
        )
        .await;
    }

    /// Clears outputs and sleeps/disconnects every attached controller cleanly.
    pub async fn sleep_all(&mut self) {
        let entries: Vec<ManagedController> =
            self.controllers.drain().map(|(_, entry)| entry).collect();
        futures::future::join_all(
            entries
                .into_iter()
                .map(|entry| disconnect_entry(entry, true)),
        )
        .await;
    }
}

impl Drop for ControllerHub {
    fn drop(&mut self) {
        for (_, entry) in self.controllers.drain() {
            entry.forward_task.abort();
        }
    }
}

async fn disconnect_entry(
    mut entry: ManagedController,
    clear_outputs: bool,
) -> Result<(), Joy2Error> {
    let res = if clear_outputs {
        entry.controller.sleep_and_disconnect().await
    } else {
        entry.controller.disconnect().await
    };
    if tokio::time::timeout(FORWARD_DRAIN_TIMEOUT, &mut entry.forward_task)
        .await
        .is_err()
    {
        entry.forward_task.abort();
    }
    res
}
