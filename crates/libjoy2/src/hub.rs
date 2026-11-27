//! Multi-controller connection hub and hotplug watcher aggregating events across devices.

use crate::controller::{
    ConnectionState, Controller, ControllerConfig, ControllerEvent, ControllerSnapshot,
};
use crate::error::Joy2Error;
use crate::manager::Joy2Manager;
use crate::transport::{DeviceId, DiscoveredDevice, ScanFilter, Transport};
use futures::StreamExt;
use joy2_protocol::{AdvertisementMode, BtAddress, DeviceKind};
use std::collections::{HashMap, HashSet};
use std::fmt;
use std::sync::{Arc, Mutex as StdMutex};
use std::time::Duration;
use tokio::sync::{broadcast, mpsc, watch};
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

    /// Attaches the controller from a [`HotplugEvent::Connected`] into this hub, returning its
    /// [`DeviceId`], or returns `None` for non-connection events.
    pub fn attach_hotplug(&mut self, event: HotplugEvent) -> Option<DeviceId> {
        match event {
            HotplugEvent::Connected {
                controller, events, ..
            } => Some(self.attach(controller, events)),
            HotplugEvent::ConnectFailed { .. } => None,
        }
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

/// Configuration for [`HotplugWatcher`], which continuously detects newly powered or button-woken
/// Switch 2 controllers and joins them into an application session.
#[derive(Debug, Clone, PartialEq)]
pub struct HotplugConfig {
    pub filter: ScanFilter,
    pub scan_window: Duration,
    pub idle_pause: Duration,
    pub controller_config: ControllerConfig,
    pub max_controllers: Option<usize>,
    pub auto_bond_host: Option<BtAddress>,
}

impl Default for HotplugConfig {
    fn default() -> Self {
        Self {
            filter: ScanFilter::default(),
            scan_window: Duration::from_secs(5),
            idle_pause: Duration::from_millis(250),
            controller_config: ControllerConfig::default(),
            max_controllers: None,
            auto_bond_host: None,
        }
    }
}

impl HotplugConfig {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    #[must_use]
    pub fn with_filter(mut self, filter: ScanFilter) -> Self {
        self.filter = filter;
        self
    }

    #[must_use]
    pub const fn with_scan_window(mut self, window: Duration) -> Self {
        self.scan_window = window;
        self
    }

    #[must_use]
    pub const fn with_idle_pause(mut self, pause: Duration) -> Self {
        self.idle_pause = pause;
        self
    }

    #[must_use]
    pub fn with_controller_config(mut self, config: ControllerConfig) -> Self {
        self.controller_config = config;
        self
    }

    #[must_use]
    pub const fn with_max_controllers(mut self, max: Option<usize>) -> Self {
        self.max_controllers = max;
        self
    }

    #[must_use]
    pub const fn with_auto_bond_host(mut self, host: Option<BtAddress>) -> Self {
        self.auto_bond_host = host;
        self
    }
}

/// Event yielded by [`HotplugWatcher`] when a controller joins or fails to connect.
#[non_exhaustive]
pub enum HotplugEvent {
    Connected {
        device: DiscoveredDevice,
        controller: Controller,
        events: broadcast::Receiver<ControllerEvent>,
    },
    ConnectFailed {
        device: DiscoveredDevice,
        error: String,
    },
}

impl fmt::Debug for HotplugEvent {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Connected { device, .. } => f
                .debug_struct("HotplugEvent::Connected")
                .field("id", &device.id)
                .field("kind", &device.kind)
                .finish(),
            Self::ConnectFailed { device, error } => f
                .debug_struct("HotplugEvent::ConnectFailed")
                .field("id", &device.id)
                .field("kind", &device.kind)
                .field("error", error)
                .finish(),
        }
    }
}

/// Background scanner that automatically connects newly discovered Switch 2 controllers and
/// allows disconnected controllers to rejoin upon subsequent button-wake advertisements.
pub struct HotplugWatcher {
    stop_tx: Option<watch::Sender<bool>>,
    task: Option<JoinHandle<()>>,
}

impl HotplugWatcher {
    /// Spawns a [`HotplugWatcher`] backed by `manager` and returns `(watcher, events)`.
    #[must_use]
    pub fn spawn<T: Transport>(
        manager: Arc<Joy2Manager<T>>,
        config: HotplugConfig,
    ) -> (Self, mpsc::Receiver<HotplugEvent>) {
        let (stop_tx, stop_rx) = watch::channel(false);
        let (event_tx, event_rx) = mpsc::channel(32);
        let task = tokio::spawn(run_hotplug_loop(manager, config, stop_rx, event_tx));
        (
            Self {
                stop_tx: Some(stop_tx),
                task: Some(task),
            },
            event_rx,
        )
    }

    /// Signals the watcher to stop scanning and waits for the background task to exit.
    pub async fn stop(mut self) {
        if let Some(tx) = self.stop_tx.take() {
            let _ = tx.send(true);
        }
        if let Some(task) = self.task.take() {
            let _ = task.await;
        }
    }
}

impl Drop for HotplugWatcher {
    fn drop(&mut self) {
        if let Some(tx) = self.stop_tx.take() {
            let _ = tx.send(true);
        }
        if let Some(task) = self.task.take() {
            task.abort();
        }
    }
}

async fn wait_or_stop(stop_rx: &mut watch::Receiver<bool>, duration: Duration) -> bool {
    if *stop_rx.borrow() {
        return true;
    }
    tokio::select! {
        _ = stop_rx.changed() => true,
        () = tokio::time::sleep(duration) => *stop_rx.borrow(),
    }
}

async fn run_hotplug_loop<T: Transport>(
    manager: Arc<Joy2Manager<T>>,
    config: HotplugConfig,
    mut stop_rx: watch::Receiver<bool>,
    event_tx: mpsc::Sender<HotplugEvent>,
) {
    let active_ids: Arc<StdMutex<HashSet<DeviceId>>> = Arc::new(StdMutex::new(HashSet::new()));

    while !*stop_rx.borrow() {
        if let Some(max) = config.max_controllers
            && active_ids.lock().expect("active_ids mutex poisoned").len() >= max
        {
            if wait_or_stop(&mut stop_rx, config.idle_pause).await {
                break;
            }
            continue;
        }

        let mut stream = match manager
            .scan_stream(config.filter.clone(), config.scan_window)
            .await
        {
            Ok(s) => s,
            Err(err) => {
                warn!("hotplug scan_stream failed: {err}");
                if wait_or_stop(&mut stop_rx, config.idle_pause).await {
                    break;
                }
                continue;
            }
        };

        let mut candidate: Option<DiscoveredDevice> = None;
        loop {
            tokio::select! {
                _ = stop_rx.changed() => {
                    drop(stream);
                    let _ = manager.stop_scan().await;
                    return;
                }
                maybe_dev = stream.next() => {
                    let Some(dev) = maybe_dev else {
                        break;
                    };
                    let already_active = active_ids
                        .lock()
                        .expect("active_ids mutex poisoned")
                        .contains(&dev.id);
                    if !already_active {
                        candidate = Some(dev);
                        break;
                    }
                }
            }
        }
        drop(stream);
        let _ = manager.stop_scan().await;

        let Some(dev) = candidate else {
            if wait_or_stop(&mut stop_rx, config.idle_pause).await {
                break;
            }
            continue;
        };

        if let Some(max) = config.max_controllers
            && active_ids.lock().expect("active_ids mutex poisoned").len() >= max
        {
            continue;
        }

        match manager
            .connect_with_events(&dev.id, config.controller_config.clone())
            .await
        {
            Ok((controller, events)) => {
                if let Some(host) = config.auto_bond_host {
                    let already_bonded = matches!(
                        dev.advertisement_mode(),
                        AdvertisementMode::Reconnect { target_host, .. } if target_host == host
                    );
                    if !already_bonded && let Err(err) = controller.bond_to_host(host).await {
                        warn!(id = %dev.id, "hotplug auto_bond_host failed: {err}");
                    }
                }

                {
                    active_ids
                        .lock()
                        .expect("active_ids mutex poisoned")
                        .insert(dev.id.clone());
                }

                let active_clone = Arc::clone(&active_ids);
                let cleanup_id = dev.id.clone();
                let mut snap_rx = controller.subscribe_snapshot();
                tokio::spawn(async move {
                    while snap_rx.borrow().connection_state != ConnectionState::Disconnected {
                        if snap_rx.changed().await.is_err() {
                            break;
                        }
                    }
                    active_clone
                        .lock()
                        .expect("active_ids mutex poisoned")
                        .remove(&cleanup_id);
                });

                if event_tx
                    .send(HotplugEvent::Connected {
                        device: dev,
                        controller,
                        events,
                    })
                    .await
                    .is_err()
                {
                    break;
                }
            }
            Err(err) => {
                if event_tx
                    .send(HotplugEvent::ConnectFailed {
                        device: dev,
                        error: err.to_string(),
                    })
                    .await
                    .is_err()
                {
                    break;
                }
                if wait_or_stop(&mut stop_rx, config.idle_pause).await {
                    break;
                }
            }
        }
    }
}
