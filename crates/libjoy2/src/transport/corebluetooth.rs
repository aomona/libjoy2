//! Native macOS CoreBluetooth BLE transport backed directly by `objc2-core-bluetooth` and `dispatch2`.
//!
//! All CoreBluetooth objects (`CBCentralManager`, `CBPeripheral`, `CBService`, `CBCharacteristic`)
//! are created, accessed, and dropped exclusively on a single serial GCD [`DispatchQueue`], the same
//! queue that delivers all `CBCentralManagerDelegate` and `CBPeripheralDelegate` callbacks. This
//! eliminates the cross-thread lock-free race and lost-wakeup TX queue stall present in `btleplug`'s
//! CoreBluetooth backend.

use crate::error::Joy2Error;
use crate::transport::{
    BleConnection, BleScanner, CharProperties, CharacteristicInfo, DeviceId, DiscoveredDevice,
    DiscoveryStream, GattProfile, NotificationPacket, NotificationStream, ScanFilter, ServiceInfo,
    Transport, WriteMode,
};
use async_trait::async_trait;
use dispatch2::{
    DispatchQoS, DispatchQueue, DispatchQueueAttr, DispatchRetained, GlobalQueueIdentifier,
};
use joy2_protocol::{AdvertisementInfo, DeviceKind, classify_advertisement};
use objc2::rc::Retained;
use objc2::runtime::{AnyObject, ProtocolObject};
use objc2::{AnyThread, DefinedClass, Message, define_class, msg_send};
use objc2_core_bluetooth::{
    CBAdvertisementDataLocalNameKey, CBAdvertisementDataManufacturerDataKey,
    CBAdvertisementDataOverflowServiceUUIDsKey, CBAdvertisementDataServiceUUIDsKey,
    CBCentralManager, CBCentralManagerDelegate, CBCentralManagerOptionShowPowerAlertKey,
    CBCentralManagerScanOptionAllowDuplicatesKey, CBCharacteristic, CBCharacteristicProperties,
    CBCharacteristicWriteType, CBError, CBManager, CBManagerAuthorization, CBManagerState,
    CBPeripheral, CBPeripheralDelegate, CBPeripheralState, CBService, CBUUID,
};
use objc2_foundation::{
    NSArray, NSData, NSDictionary, NSError, NSNumber, NSObject, NSObjectProtocol, NSString, NSUUID,
};
use std::collections::{HashMap, HashSet, VecDeque};
use std::future::Future;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, Weak};
use std::time::Duration;
use tokio::sync::{mpsc, oneshot, watch};
use tokio::time::Instant;
use tracing::{debug, trace, warn};
use uuid::Uuid;

const ADAPTER_READY_TIMEOUT: Duration = Duration::from_secs(5);
const CONNECT_TIMEOUT: Duration = Duration::from_secs(10);
const DISCOVER_SERVICES_TIMEOUT: Duration = Duration::from_secs(10);
const SUBSCRIBE_TIMEOUT: Duration = Duration::from_secs(5);
const WRITE_TIMEOUT: Duration = Duration::from_secs(3);
const WRITE_READY_WAIT: Duration = Duration::from_millis(100);
const DISCONNECT_TIMEOUT: Duration = Duration::from_secs(5);
const NOTIFICATION_CHANNEL_CAPACITY: usize = 2048;
const SCAN_EVENT_CHANNEL_CAPACITY: usize = 256;

/// Native macOS BLE transport backed directly by CoreBluetooth on a single serial dispatch queue.
#[derive(Debug, Default, Clone)]
pub struct CoreBluetoothTransport;

impl CoreBluetoothTransport {
    /// Creates a new [`CoreBluetoothTransport`].
    #[must_use]
    pub fn new() -> Self {
        Self
    }
}

#[async_trait]
impl Transport for CoreBluetoothTransport {
    type Scanner = CoreBluetoothScanner;

    async fn scanner(&self) -> Result<Self::Scanner, Joy2Error> {
        let runtime = CbRuntime::create().await?;
        Ok(CoreBluetoothScanner { runtime })
    }
}

/// BLE scanner backed by a native CoreBluetooth `CBCentralManager`.
#[derive(Clone)]
pub struct CoreBluetoothScanner {
    runtime: Arc<CbRuntime>,
}

#[async_trait]
impl BleScanner for CoreBluetoothScanner {
    async fn discover(
        &mut self,
        filter: ScanFilter,
        timeout: Duration,
    ) -> Result<Vec<DiscoveredDevice>, Joy2Error> {
        self.runtime.ensure_adapter_ready().await?;

        let (raw_tx, mut raw_rx) = mpsc::channel(SCAN_EVENT_CHANNEL_CAPACITY);
        let scan_gen = self
            .runtime
            .scan_ctrl
            .start_scan(self.runtime.as_ref(), raw_tx)
            .await?;
        let mut stop_guard = ScanStopGuard {
            runtime: Arc::clone(&self.runtime),
            scan_gen,
            armed: true,
        };

        let deadline = Instant::now() + timeout;
        let mut adapter_rx = self.runtime.subscribe_adapter_state();
        let mut merged_by_id: HashMap<Uuid, AdvertisementInfo> = HashMap::new();

        loop {
            if !self.runtime.scan_ctrl.is_current(scan_gen) {
                break;
            }
            if *adapter_rx.borrow() != CbAdapterState::PoweredOn {
                break;
            }
            tokio::select! {
                biased;
                () = tokio::time::sleep_until(deadline) => break,
                res = adapter_rx.changed() => {
                    if res.is_err() || *adapter_rx.borrow() != CbAdapterState::PoweredOn {
                        break;
                    }
                }
                maybe_ev = raw_rx.recv() => {
                    let Some(ev) = maybe_ev else {
                        break;
                    };
                    let entry = merged_by_id.entry(ev.uuid).or_default();
                    merge_advertisement(entry, ev.advertisement);
                }
            }
        }

        stop_guard.armed = false;
        if let Err(err) = self
            .runtime
            .scan_ctrl
            .stop_scan_if_current(self.runtime.as_ref(), scan_gen)
            .await
        {
            debug!("CoreBluetooth stop_scan returned non-fatal error: {err}");
        }

        let mut discovered: Vec<DiscoveredDevice> = merged_by_id
            .into_iter()
            .filter_map(|(uuid, adv)| {
                let classified = classify_advertisement(&adv);
                filter
                    .matches_advertisement(&adv, classified)
                    .map(|kind| DiscoveredDevice {
                        id: DeviceId(uuid.to_string()),
                        kind,
                        advertisement: adv,
                    })
            })
            .collect();

        // Sort strongest RSSI first, then deterministically by DeviceId.
        discovered.sort_by(|a, b| {
            let rssi_cmp = b
                .advertisement
                .rssi
                .unwrap_or(i16::MIN)
                .cmp(&a.advertisement.rssi.unwrap_or(i16::MIN));
            rssi_cmp.then_with(|| a.id.cmp(&b.id))
        });

        Ok(discovered)
    }

    async fn discover_stream(
        &mut self,
        filter: ScanFilter,
        timeout: Duration,
    ) -> Result<DiscoveryStream, Joy2Error> {
        self.runtime.ensure_adapter_ready().await?;

        let (raw_tx, mut raw_rx) = mpsc::channel(SCAN_EVENT_CHANNEL_CAPACITY);
        let scan_gen = self
            .runtime
            .scan_ctrl
            .start_scan(self.runtime.as_ref(), raw_tx)
            .await?;

        let (out_tx, out_rx) = mpsc::channel::<DiscoveredDevice>(64);
        let runtime = Arc::clone(&self.runtime);
        let mut adapter_rx = runtime.subscribe_adapter_state();
        let deadline = Instant::now() + timeout;

        tokio::spawn(async move {
            let mut deduper = DiscoverStreamDeduper::new(filter);
            loop {
                if out_tx.is_closed() || !runtime.scan_ctrl.is_current(scan_gen) {
                    break;
                }
                if *adapter_rx.borrow() != CbAdapterState::PoweredOn {
                    break;
                }
                tokio::select! {
                    biased;
                    () = out_tx.closed() => break,
                    () = tokio::time::sleep_until(deadline) => break,
                    res = adapter_rx.changed() => {
                        if res.is_err() || *adapter_rx.borrow() != CbAdapterState::PoweredOn {
                            break;
                        }
                    }
                    maybe_ev = raw_rx.recv() => {
                        let Some(ev) = maybe_ev else {
                            break;
                        };
                        if !runtime.scan_ctrl.is_current(scan_gen) {
                            break;
                        }
                        if let Some(dev) = deduper.process(ev.uuid, ev.advertisement)
                            && out_tx.send(dev).await.is_err()
                        {
                            break;
                        }
                    }
                }
            }
            if let Err(err) = runtime
                .scan_ctrl
                .stop_scan_if_current(runtime.as_ref(), scan_gen)
                .await
            {
                debug!("CoreBluetooth stop_scan returned non-fatal error: {err}");
            }
        });

        Ok(Box::pin(futures::stream::unfold(
            out_rx,
            |mut rx| async move { rx.recv().await.map(|dev| (dev, rx)) },
        )))
    }

    async fn stop_scan(&mut self) -> Result<(), Joy2Error> {
        if let Err(err) = self
            .runtime
            .scan_ctrl
            .force_stop_scan(self.runtime.as_ref())
            .await
        {
            debug!("CoreBluetooth force_stop_scan returned non-fatal error: {err}");
        }
        Ok(())
    }

    async fn connect(&self, id: &DeviceId) -> Result<Box<dyn BleConnection>, Joy2Error> {
        self.runtime.ensure_adapter_ready().await?;
        let uuid = Uuid::parse_str(id.as_str().trim())
            .map_err(|_| Joy2Error::DeviceNotFound(id.to_string()))?;

        let (session_id, maybe_rx) = self.runtime.on_queue(|| -> Result<_, Joy2Error> {
            let (session_id, maybe_rx, old_peripheral, peripheral, delegate, central_to_connect) = {
                let mut state = self.runtime.lock_state();
                state.require_powered_on()?;
                let central = state
                    .central
                    .as_ref()
                    .ok_or(Joy2Error::AdapterUnavailable)?
                    .0
                    .clone();
                let delegate = state
                    .delegate
                    .as_ref()
                    .ok_or(Joy2Error::AdapterUnavailable)?
                    .0
                    .clone();

                let peripheral =
                    resolve_cb_peripheral(&central, &state.discovered_peripherals, uuid)
                        .ok_or_else(|| Joy2Error::DeviceNotFound(id.to_string()))?;

                let old_peripheral = state.sessions.remove(&uuid).map(|mut old| {
                    old.terminate(Joy2Error::Disconnected(
                        "replaced by newer connection attempt".into(),
                    ));
                    old.peripheral.0
                });

                let session_id = state.next_session_id();
                let mut session = PeripheralSession::new(session_id, peripheral.clone());

                state
                    .discovered_peripherals
                    .insert(uuid, QueueBound(peripheral.clone()));

                let current_state = unsafe { peripheral.state() };
                if current_state == CBPeripheralState::Connected {
                    state.sessions.insert(uuid, session);
                    (session_id, None, old_peripheral, peripheral, delegate, None)
                } else {
                    let (tx, rx) = oneshot::channel();
                    session.connect_waiter = Some(tx);
                    state.sessions.insert(uuid, session);
                    (
                        session_id,
                        Some(rx),
                        old_peripheral,
                        peripheral,
                        delegate,
                        Some(central),
                    )
                }
            };

            if let Some(old_periph) = old_peripheral {
                unsafe { old_periph.setDelegate(None) };
            }
            let proto: &ProtocolObject<dyn CBPeripheralDelegate> =
                ProtocolObject::from_ref(&*delegate);
            unsafe { peripheral.setDelegate(Some(proto)) };
            if let Some(central) = central_to_connect {
                unsafe { central.connectPeripheral_options(&peripheral, None) };
            }
            Ok((session_id, maybe_rx))
        })?;

        if let Some(rx) = maybe_rx {
            let mut cancel_guard = ConnectCancelGuard {
                runtime: Arc::clone(&self.runtime),
                uuid,
                session_id,
                armed: true,
            };
            match tokio::time::timeout(CONNECT_TIMEOUT, rx).await {
                Ok(Ok(Ok(()))) => {
                    cancel_guard.armed = false;
                }
                Ok(Ok(Err(err))) => {
                    cancel_guard.armed = false;
                    return Err(err);
                }
                Ok(Err(_closed)) => {
                    cancel_guard.armed = false;
                    return Err(Joy2Error::Disconnected(format!(
                        "CoreBluetooth connect channel closed for {uuid}"
                    )));
                }
                Err(_) => {
                    cancel_guard.armed = false;
                    self.runtime.cancel_and_remove_session(uuid, session_id);
                    return Err(Joy2Error::Timeout(format!(
                        "connect {uuid} timed out after {CONNECT_TIMEOUT:?}"
                    )));
                }
            }
        }

        Ok(Box::new(CoreBluetoothConnection {
            runtime: Arc::clone(&self.runtime),
            uuid,
            session_id,
        }))
    }
}

struct ScanStopGuard {
    runtime: Arc<CbRuntime>,
    scan_gen: u64,
    armed: bool,
}

impl Drop for ScanStopGuard {
    fn drop(&mut self) {
        if self.armed {
            let weak_state = Arc::downgrade(&self.runtime.state);
            let scan_ctrl = self.runtime.scan_ctrl.clone();
            let scan_gen = self.scan_gen;
            self.runtime.queue.exec_async(move || {
                let Some(state_arc) = weak_state.upgrade() else {
                    return;
                };
                let central_to_stop = {
                    let mut state = state_arc
                        .lock()
                        .expect("corebluetooth state mutex poisoned");
                    if state.is_shutdown {
                        return;
                    }
                    let matches_active = state
                        .active_scan
                        .as_ref()
                        .is_some_and(|(active_gen, _)| *active_gen == scan_gen);
                    if matches_active && scan_ctrl.try_claim_stop(scan_gen) {
                        state.active_scan = None;
                        if state.adapter_state == CbAdapterState::PoweredOn {
                            state.central.as_ref().map(|c| c.0.clone())
                        } else {
                            None
                        }
                    } else {
                        None
                    }
                };
                if let Some(central) = central_to_stop {
                    unsafe { central.stopScan() };
                }
            });
        }
    }
}

struct ConnectCancelGuard {
    runtime: Arc<CbRuntime>,
    uuid: Uuid,
    session_id: u64,
    armed: bool,
}

impl Drop for ConnectCancelGuard {
    fn drop(&mut self) {
        if self.armed {
            self.runtime
                .cancel_and_remove_session_async(self.uuid, self.session_id);
        }
    }
}

/// Active GATT connection wrapping a CoreBluetooth `CBPeripheral` on a serial dispatch queue.
pub struct CoreBluetoothConnection {
    runtime: Arc<CbRuntime>,
    uuid: Uuid,
    session_id: u64,
}

impl Drop for CoreBluetoothConnection {
    fn drop(&mut self) {
        self.runtime
            .cancel_and_remove_session_async(self.uuid, self.session_id);
    }
}

#[async_trait]
impl BleConnection for CoreBluetoothConnection {
    async fn discover_gatt(&mut self) -> Result<GattProfile, Joy2Error> {
        let deadline = Instant::now() + DISCOVER_SERVICES_TIMEOUT;
        let uuid = self.uuid;
        let session_id = self.session_id;

        let services_rx = self.runtime.on_queue(|| -> Result<_, Joy2Error> {
            let (peripheral, rx) = {
                let mut state = self.runtime.lock_state();
                state.require_powered_on()?;
                let session = state.active_connected_session_mut(uuid, session_id)?;
                let (tx, rx) = oneshot::channel();
                session.discover_services_waiters.push(tx);
                (session.peripheral.0.clone(), rx)
            };
            unsafe { peripheral.discoverServices(None) };
            Ok(rx)
        })?;

        let services_meta = match tokio::time::timeout_at(deadline, services_rx).await {
            Ok(Ok(Ok(list))) => list,
            Ok(Ok(Err(err))) => return Err(map_gatt_setup_error(err)),
            Ok(Err(_)) => {
                return Err(Joy2Error::Disconnected(format!(
                    "service discovery waiter closed for {uuid}"
                )));
            }
            Err(_) => {
                return Err(Joy2Error::Timeout(format!(
                    "discover_services {uuid} timed out after {DISCOVER_SERVICES_TIMEOUT:?}"
                )));
            }
        };

        let mut profile_services = Vec::with_capacity(services_meta.len());
        for (service_uuid, primary) in services_meta {
            let chars_rx = self.runtime.on_queue(|| -> Result<_, Joy2Error> {
                let (peripheral, service, rx) = {
                    let mut state = self.runtime.lock_state();
                    state.require_powered_on()?;
                    let session = state.active_connected_session_mut(uuid, session_id)?;
                    let service = session
                        .services
                        .get(&service_uuid)
                        .ok_or_else(|| {
                            Joy2Error::HandshakeFailed(format!(
                                "discovered service {service_uuid} handle missing"
                            ))
                        })?
                        .0
                        .clone();
                    let peripheral = session.peripheral.0.clone();
                    let (tx, rx) = oneshot::channel();
                    session
                        .discover_chars_waiters
                        .entry(service_uuid)
                        .or_default()
                        .push_back(tx);
                    (peripheral, service, rx)
                };
                unsafe { peripheral.discoverCharacteristics_forService(None, &service) };
                Ok(rx)
            })?;

            let chars = match tokio::time::timeout_at(deadline, chars_rx).await {
                Ok(Ok(Ok(chars))) => chars,
                Ok(Ok(Err(err))) => return Err(map_gatt_setup_error(err)),
                Ok(Err(_)) => {
                    return Err(Joy2Error::Disconnected(format!(
                        "characteristic discovery waiter closed for {service_uuid}"
                    )));
                }
                Err(_) => {
                    return Err(Joy2Error::Timeout(format!(
                        "discover_characteristics {service_uuid} timed out after {DISCOVER_SERVICES_TIMEOUT:?}"
                    )));
                }
            };

            profile_services.push(ServiceInfo {
                uuid: service_uuid,
                primary,
                characteristics: chars,
            });
        }

        Ok(GattProfile {
            services: profile_services,
        })
    }

    async fn subscribe(&mut self, char_uuid: Uuid) -> Result<(), Joy2Error> {
        let uuid = self.uuid;
        let session_id = self.session_id;

        let maybe_rx = self.runtime.on_queue(|| -> Result<_, Joy2Error> {
            let maybe_sub = {
                let mut state = self.runtime.lock_state();
                state.require_powered_on()?;
                let session = state.active_connected_session_mut(uuid, session_id)?;
                let ch = session.get_characteristic(char_uuid)?;

                if session.subscribed.contains(&char_uuid) && unsafe { ch.isNotifying() } {
                    None
                } else {
                    let peripheral = session.peripheral.0.clone();
                    let (tx, rx) = oneshot::channel();
                    session
                        .subscribe_waiters
                        .entry(char_uuid)
                        .or_default()
                        .push_back(tx);
                    Some((peripheral, ch, rx))
                }
            };
            match maybe_sub {
                None => Ok(None),
                Some((peripheral, ch, rx)) => {
                    unsafe { peripheral.setNotifyValue_forCharacteristic(true, &ch) };
                    Ok(Some(rx))
                }
            }
        })?;

        let Some(rx) = maybe_rx else {
            return Ok(());
        };

        match tokio::time::timeout(SUBSCRIBE_TIMEOUT, rx).await {
            Ok(Ok(Ok(()))) => Ok(()),
            Ok(Ok(Err(err))) => {
                if is_link_or_adapter_error(&err) {
                    Err(err)
                } else {
                    Err(Joy2Error::HandshakeFailed(format!(
                        "subscribe {char_uuid}: {err}"
                    )))
                }
            }
            Ok(Err(_)) => Err(Joy2Error::Disconnected(format!(
                "subscribe waiter closed for {char_uuid}"
            ))),
            Err(_) => {
                self.runtime.with_queue(|state| {
                    if let Some(session) = state.session_if_matches_mut(uuid, session_id)
                        && let Some(waiters) = session.subscribe_waiters.get_mut(&char_uuid)
                    {
                        waiters.retain(|tx| !tx.is_closed());
                    }
                });
                Err(Joy2Error::Timeout(format!(
                    "subscribe {char_uuid} timed out after {SUBSCRIBE_TIMEOUT:?}"
                )))
            }
        }
    }

    async fn notifications(&mut self) -> Result<NotificationStream, Joy2Error> {
        let uuid = self.uuid;
        let session_id = self.session_id;

        let maybe_channels = self.runtime.with_queue(|state| {
            if state.adapter_state != CbAdapterState::PoweredOn {
                return None;
            }
            let session = state.session_if_matches_mut(uuid, session_id)?;
            if unsafe { session.peripheral.0.state() } != CBPeripheralState::Connected
                || *session.link_down_tx.borrow()
            {
                return None;
            }
            let rx = match session.notif_rx.take() {
                Some(rx) => rx,
                None => {
                    let (tx, rx) = mpsc::channel(NOTIFICATION_CHANNEL_CAPACITY);
                    session.notif_tx = Some(tx);
                    rx
                }
            };
            let link_down_rx = session.link_down_tx.subscribe();
            Some((rx, link_down_rx))
        });

        match maybe_channels {
            Some((rx, link_down_rx)) => Ok(build_cb_notification_stream(rx, link_down_rx)),
            None => {
                debug!(id = %uuid, "CoreBluetooth link already down before notifications(); returning empty stream");
                Ok(Box::pin(futures::stream::empty()))
            }
        }
    }

    async fn write(
        &mut self,
        char_uuid: Uuid,
        data: &[u8],
        mode: WriteMode,
    ) -> Result<(), Joy2Error> {
        match mode {
            WriteMode::WithoutResponse => self.write_without_response(char_uuid, data).await,
            WriteMode::WithResponse => self.write_with_response(char_uuid, data).await,
        }
    }

    async fn is_connected(&self) -> Result<bool, Joy2Error> {
        let uuid = self.uuid;
        let session_id = self.session_id;
        Ok(self.runtime.with_queue(|state| {
            if state.adapter_state != CbAdapterState::PoweredOn {
                return false;
            }
            let Some(session) = state.session_if_matches(uuid, session_id) else {
                return false;
            };
            !*session.link_down_tx.borrow()
                && unsafe { session.peripheral.0.state() } == CBPeripheralState::Connected
        }))
    }

    async fn disconnect(&mut self) -> Result<(), Joy2Error> {
        let uuid = self.uuid;
        let session_id = self.session_id;

        let maybe_rx = self.runtime.on_queue(|| {
            enum DisconnectAction {
                None,
                ClearDelegateOnly(Retained<CBPeripheral>),
                CancelConnection {
                    central: Retained<CBCentralManager>,
                    peripheral: Retained<CBPeripheral>,
                    rx: oneshot::Receiver<()>,
                },
            }

            let action = {
                let mut guard = self.runtime.lock_state();
                let state = &mut *guard;
                if let Some(session) = state.sessions.get_mut(&uuid)
                    && session.session_id == session_id
                {
                    session.mark_link_down_and_fail_ops(Joy2Error::Disconnected(
                        "client initiated disconnect".into(),
                    ));

                    let connected = state.adapter_state == CbAdapterState::PoweredOn
                        && unsafe { session.peripheral.0.state() }
                            != CBPeripheralState::Disconnected;
                    if !connected {
                        if let Some(mut removed) = state.sessions.remove(&uuid) {
                            removed.complete_disconnect_waiters();
                            DisconnectAction::ClearDelegateOnly(removed.peripheral.0)
                        } else {
                            DisconnectAction::None
                        }
                    } else if let Some(central) = state.central.as_ref().map(|c| c.0.clone()) {
                        let peripheral = session.peripheral.0.clone();
                        let (tx, rx) = oneshot::channel();
                        session.disconnect_waiters.push(tx);
                        DisconnectAction::CancelConnection {
                            central,
                            peripheral,
                            rx,
                        }
                    } else if let Some(mut removed) = state.sessions.remove(&uuid) {
                        removed.complete_disconnect_waiters();
                        DisconnectAction::ClearDelegateOnly(removed.peripheral.0)
                    } else {
                        DisconnectAction::None
                    }
                } else {
                    DisconnectAction::None
                }
            };

            match action {
                DisconnectAction::None => None,
                DisconnectAction::ClearDelegateOnly(peripheral) => {
                    unsafe { peripheral.setDelegate(None) };
                    None
                }
                DisconnectAction::CancelConnection {
                    central,
                    peripheral,
                    rx,
                } => {
                    unsafe { central.cancelPeripheralConnection(&peripheral) };
                    Some(rx)
                }
            }
        });

        let Some(rx) = maybe_rx else {
            return Ok(());
        };

        match tokio::time::timeout(DISCONNECT_TIMEOUT, rx).await {
            Ok(Ok(())) | Ok(Err(_)) => Ok(()),
            Err(_) => {
                self.runtime.cancel_and_remove_session(uuid, session_id);
                warn!(id = %uuid, timeout = ?DISCONNECT_TIMEOUT, "CoreBluetooth disconnect timed out; evicted session");
                Err(Joy2Error::Timeout(format!(
                    "disconnect {uuid} timed out after {DISCONNECT_TIMEOUT:?}"
                )))
            }
        }
    }
}

impl CoreBluetoothConnection {
    async fn write_without_response(&self, char_uuid: Uuid, data: &[u8]) -> Result<(), Joy2Error> {
        let uuid = self.uuid;
        let session_id = self.session_id;
        let payload = data.to_vec();

        let op = execute_write_without_response(
            WRITE_READY_WAIT,
            || {
                let bytes = payload.clone();
                async move {
                    self.runtime.on_queue(|| {
                        enum PrepareWrite {
                            SendNow(Retained<CBPeripheral>, Retained<CBCharacteristic>),
                            Wait(oneshot::Receiver<Result<(), Joy2Error>>),
                        }

                        let prepared = {
                            let mut state = self.runtime.lock_state();
                            state.require_powered_on()?;
                            let session = state.active_connected_session_mut(uuid, session_id)?;
                            let ch = session.get_characteristic(char_uuid)?;
                            let peripheral = session.peripheral.0.clone();

                            if unsafe { peripheral.canSendWriteWithoutResponse() } {
                                Ok::<_, Joy2Error>(PrepareWrite::SendNow(peripheral, ch))
                            } else {
                                session.write_ready_waiters.retain(|tx| !tx.is_closed());
                                let (tx, rx) = oneshot::channel();
                                session.write_ready_waiters.push_back(tx);
                                Ok(PrepareWrite::Wait(rx))
                            }
                        }?;

                        match prepared {
                            PrepareWrite::SendNow(peripheral, ch) => {
                                let ns_data = NSData::with_bytes(&bytes);
                                unsafe {
                                    peripheral.writeValue_forCharacteristic_type(
                                        &ns_data,
                                        &ch,
                                        CBCharacteristicWriteType::WithoutResponse,
                                    );
                                }
                                Ok(WriteNoRspStep::SentImmediately)
                            }
                            PrepareWrite::Wait(rx) => Ok(WriteNoRspStep::WaitReady(rx)),
                        }
                    })
                }
            },
            || {
                let bytes = payload.clone();
                async move {
                    self.runtime.on_queue(|| {
                        let (peripheral, ch, can_send) = {
                            let mut state = self.runtime.lock_state();
                            state.require_powered_on()?;
                            let session = state.active_connected_session_mut(uuid, session_id)?;
                            session.write_ready_waiters.retain(|tx| !tx.is_closed());
                            let ch = session.get_characteristic(char_uuid)?;
                            let peripheral = session.peripheral.0.clone();
                            let can_send = unsafe { peripheral.canSendWriteWithoutResponse() };
                            Ok::<_, Joy2Error>((peripheral, ch, can_send))
                        }?;

                        if can_send {
                            debug!(
                                id = %uuid,
                                char = %char_uuid,
                                "CoreBluetooth canSendWriteWithoutResponse recovered before fallback"
                            );
                        } else {
                            warn!(
                                id = %uuid,
                                char = %char_uuid,
                                wait = ?WRITE_READY_WAIT,
                                "CoreBluetooth peripheralIsReadyToSendWriteWithoutResponse did not fire; issuing best-effort WriteWithoutResponse"
                            );
                        }
                        let ns_data = NSData::with_bytes(&bytes);
                        unsafe {
                            peripheral.writeValue_forCharacteristic_type(
                                &ns_data,
                                &ch,
                                CBCharacteristicWriteType::WithoutResponse,
                            );
                        }
                        Ok(can_send)
                    })
                }
            },
        );

        match tokio::time::timeout(WRITE_TIMEOUT, op).await {
            Ok(res) => res,
            Err(_) => {
                self.runtime.with_queue(|state| {
                    if let Some(session) = state.session_if_matches_mut(uuid, session_id) {
                        session.write_ready_waiters.retain(|tx| !tx.is_closed());
                    }
                });
                Err(Joy2Error::Disconnected(format!(
                    "GATT write-without-response to {char_uuid} timed out after {WRITE_TIMEOUT:?}"
                )))
            }
        }
    }

    async fn write_with_response(&self, char_uuid: Uuid, data: &[u8]) -> Result<(), Joy2Error> {
        let uuid = self.uuid;
        let session_id = self.session_id;
        let payload = data.to_vec();

        let rx = self.runtime.on_queue(|| -> Result<_, Joy2Error> {
            let (peripheral, ch, rx) = {
                let mut state = self.runtime.lock_state();
                state.require_powered_on()?;
                let session = state.active_connected_session_mut(uuid, session_id)?;
                let ch = session.get_characteristic(char_uuid)?;
                let peripheral = session.peripheral.0.clone();
                let (tx, rx) = oneshot::channel();
                session
                    .write_response_waiters
                    .entry(char_uuid)
                    .or_default()
                    .push_back(tx);
                (peripheral, ch, rx)
            };
            let ns_data = NSData::with_bytes(&payload);
            unsafe {
                peripheral.writeValue_forCharacteristic_type(
                    &ns_data,
                    &ch,
                    CBCharacteristicWriteType::WithResponse,
                );
            }
            Ok(rx)
        })?;

        match tokio::time::timeout(WRITE_TIMEOUT, rx).await {
            Ok(Ok(res)) => res,
            Ok(Err(_)) => Err(Joy2Error::Disconnected(format!(
                "write-with-response waiter closed for {char_uuid}"
            ))),
            Err(_) => {
                self.runtime.with_queue(|state| {
                    if let Some(session) = state.session_if_matches_mut(uuid, session_id)
                        && let Some(waiters) = session.write_response_waiters.get_mut(&char_uuid)
                    {
                        waiters.retain(|tx| !tx.is_closed());
                    }
                });
                Err(Joy2Error::Timeout(format!(
                    "GATT write-with-response to {char_uuid} timed out after {WRITE_TIMEOUT:?}"
                )))
            }
        }
    }
}

/// Objective-C object wrapper guaranteed to only be created, accessed, and dropped on the
/// serial CoreBluetooth dispatch queue.
struct QueueBound<T>(T);

unsafe impl<T> Send for QueueBound<T> {}
unsafe impl<T> Sync for QueueBound<T> {}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum CbAdapterState {
    Unknown,
    Resetting,
    Unsupported,
    Unauthorized,
    PoweredOff,
    PoweredOn,
}

impl From<CBManagerState> for CbAdapterState {
    fn from(value: CBManagerState) -> Self {
        match value {
            CBManagerState::Unknown => Self::Unknown,
            CBManagerState::Resetting => Self::Resetting,
            CBManagerState::Unsupported => Self::Unsupported,
            CBManagerState::Unauthorized => Self::Unauthorized,
            CBManagerState::PoweredOff => Self::PoweredOff,
            CBManagerState::PoweredOn => Self::PoweredOn,
            _ => Self::Unknown,
        }
    }
}

#[derive(Debug, Clone)]
struct RawDiscoveryEvent {
    uuid: Uuid,
    advertisement: AdvertisementInfo,
}

type DiscoverServicesWaiter = oneshot::Sender<Result<Vec<(Uuid, bool)>, Joy2Error>>;
type DiscoverCharsWaiter = oneshot::Sender<Result<Vec<CharacteristicInfo>, Joy2Error>>;

struct PeripheralSession {
    session_id: u64,
    peripheral: QueueBound<Retained<CBPeripheral>>,
    services: HashMap<Uuid, QueueBound<Retained<CBService>>>,
    characteristics: HashMap<Uuid, QueueBound<Retained<CBCharacteristic>>>,
    subscribed: HashSet<Uuid>,
    connect_waiter: Option<oneshot::Sender<Result<(), Joy2Error>>>,
    discover_services_waiters: Vec<DiscoverServicesWaiter>,
    discover_chars_waiters: HashMap<Uuid, VecDeque<DiscoverCharsWaiter>>,
    subscribe_waiters: HashMap<Uuid, VecDeque<oneshot::Sender<Result<(), Joy2Error>>>>,
    write_response_waiters: HashMap<Uuid, VecDeque<oneshot::Sender<Result<(), Joy2Error>>>>,
    write_ready_waiters: VecDeque<oneshot::Sender<Result<(), Joy2Error>>>,
    disconnect_waiters: Vec<oneshot::Sender<()>>,
    notif_tx: Option<mpsc::Sender<NotificationPacket>>,
    notif_rx: Option<mpsc::Receiver<NotificationPacket>>,
    link_down_tx: watch::Sender<bool>,
}

impl PeripheralSession {
    fn new(session_id: u64, peripheral: Retained<CBPeripheral>) -> Self {
        let (notif_tx, notif_rx) = mpsc::channel(NOTIFICATION_CHANNEL_CAPACITY);
        let (link_down_tx, _) = watch::channel(false);
        Self {
            session_id,
            peripheral: QueueBound(peripheral),
            services: HashMap::new(),
            characteristics: HashMap::new(),
            subscribed: HashSet::new(),
            connect_waiter: None,
            discover_services_waiters: Vec::new(),
            discover_chars_waiters: HashMap::new(),
            subscribe_waiters: HashMap::new(),
            write_response_waiters: HashMap::new(),
            write_ready_waiters: VecDeque::new(),
            disconnect_waiters: Vec::new(),
            notif_tx: Some(notif_tx),
            notif_rx: Some(notif_rx),
            link_down_tx,
        }
    }

    fn get_characteristic(&self, char_uuid: Uuid) -> Result<Retained<CBCharacteristic>, Joy2Error> {
        self.characteristics
            .get(&char_uuid)
            .ok_or_else(|| {
                Joy2Error::HandshakeFailed(format!(
                    "characteristic {char_uuid} not found (call discover_gatt first)"
                ))
            })
            .map(|ch| ch.0.clone())
    }

    fn mark_link_down_and_fail_ops(&mut self, err: Joy2Error) {
        self.link_down_tx.send_replace(true);
        self.notif_tx = None;

        if let Some(tx) = self.connect_waiter.take() {
            let _ = tx.send(Err(clone_joy2_error(&err)));
        }
        for tx in self.discover_services_waiters.drain(..) {
            let _ = tx.send(Err(clone_joy2_error(&err)));
        }
        for (_, mut q) in self.discover_chars_waiters.drain() {
            while let Some(tx) = q.pop_front() {
                let _ = tx.send(Err(clone_joy2_error(&err)));
            }
        }
        for (_, mut q) in self.subscribe_waiters.drain() {
            while let Some(tx) = q.pop_front() {
                let _ = tx.send(Err(clone_joy2_error(&err)));
            }
        }
        for (_, mut q) in self.write_response_waiters.drain() {
            while let Some(tx) = q.pop_front() {
                let _ = tx.send(Err(clone_joy2_error(&err)));
            }
        }
        while let Some(tx) = self.write_ready_waiters.pop_front() {
            let _ = tx.send(Err(clone_joy2_error(&err)));
        }
    }

    fn complete_disconnect_waiters(&mut self) {
        for tx in self.disconnect_waiters.drain(..) {
            let _ = tx.send(());
        }
    }

    fn terminate(&mut self, err: Joy2Error) {
        self.mark_link_down_and_fail_ops(err);
        self.complete_disconnect_waiters();
    }
}

struct QueueState {
    is_shutdown: bool,
    adapter_state: CbAdapterState,
    adapter_state_tx: watch::Sender<CbAdapterState>,
    central: Option<QueueBound<Retained<CBCentralManager>>>,
    delegate: Option<QueueBound<Retained<LibJoy2CoreBluetoothDelegate>>>,
    discovered_peripherals: HashMap<Uuid, QueueBound<Retained<CBPeripheral>>>,
    sessions: HashMap<Uuid, PeripheralSession>,
    active_scan: Option<(u64, mpsc::Sender<RawDiscoveryEvent>)>,
    next_session_seq: u64,
}

impl QueueState {
    fn new(adapter_state_tx: watch::Sender<CbAdapterState>) -> Self {
        Self {
            is_shutdown: false,
            adapter_state: CbAdapterState::Unknown,
            adapter_state_tx,
            central: None,
            delegate: None,
            discovered_peripherals: HashMap::new(),
            sessions: HashMap::new(),
            active_scan: None,
            next_session_seq: 1,
        }
    }

    fn next_session_id(&mut self) -> u64 {
        let id = self.next_session_seq;
        self.next_session_seq = self.next_session_seq.wrapping_add(1).max(1);
        id
    }

    fn require_powered_on(&self) -> Result<(), Joy2Error> {
        match self.adapter_state {
            CbAdapterState::PoweredOn => Ok(()),
            CbAdapterState::Unauthorized => Err(Joy2Error::PermissionDenied),
            _ => Err(Joy2Error::AdapterUnavailable),
        }
    }

    fn session_if_matches(&self, uuid: Uuid, session_id: u64) -> Option<&PeripheralSession> {
        self.sessions
            .get(&uuid)
            .filter(|s| s.session_id == session_id)
    }

    fn session_if_matches_mut(
        &mut self,
        uuid: Uuid,
        session_id: u64,
    ) -> Option<&mut PeripheralSession> {
        self.sessions
            .get_mut(&uuid)
            .filter(|s| s.session_id == session_id)
    }

    fn active_connected_session_mut(
        &mut self,
        uuid: Uuid,
        session_id: u64,
    ) -> Result<&mut PeripheralSession, Joy2Error> {
        let session = self
            .session_if_matches_mut(uuid, session_id)
            .ok_or_else(|| Joy2Error::Disconnected(format!("session closed for {uuid}")))?;
        if *session.link_down_tx.borrow()
            || unsafe { session.peripheral.0.state() } != CBPeripheralState::Connected
        {
            return Err(Joy2Error::Disconnected(format!(
                "peripheral {uuid} is not connected"
            )));
        }
        Ok(session)
    }

    fn take_shutdown_handles(&mut self) -> ShutdownHandles {
        self.is_shutdown = true;
        self.active_scan = None;
        let powered_on = self.adapter_state == CbAdapterState::PoweredOn;
        let central = self.central.take().map(|c| c.0);
        let delegate = self.delegate.take().map(|d| d.0);

        let mut sessions_peripherals = Vec::with_capacity(self.sessions.len());
        for (_, mut session) in self.sessions.drain() {
            session.terminate(Joy2Error::Disconnected(
                "CoreBluetooth transport shut down".into(),
            ));
            sessions_peripherals.push(session.peripheral.0);
        }

        let mut discovered_peripherals = Vec::with_capacity(self.discovered_peripherals.len());
        for (_, periph) in self.discovered_peripherals.drain() {
            discovered_peripherals.push(periph.0);
        }

        ShutdownHandles {
            central,
            powered_on,
            sessions_peripherals,
            discovered_peripherals,
            delegate,
        }
    }
}

struct ShutdownHandles {
    central: Option<Retained<CBCentralManager>>,
    powered_on: bool,
    sessions_peripherals: Vec<Retained<CBPeripheral>>,
    discovered_peripherals: Vec<Retained<CBPeripheral>>,
    delegate: Option<Retained<LibJoy2CoreBluetoothDelegate>>,
}

fn shutdown_on_queue(state_arc: &Mutex<QueueState>) {
    let handles = {
        let mut state = state_arc
            .lock()
            .expect("corebluetooth state mutex poisoned");
        state.take_shutdown_handles()
    };

    if handles.powered_on
        && let Some(ref c) = handles.central
    {
        unsafe { c.stopScan() };
    }
    for periph in handles.sessions_peripherals {
        unsafe { periph.setDelegate(None) };
        if handles.powered_on
            && unsafe { periph.state() } != CBPeripheralState::Disconnected
            && let Some(ref c) = handles.central
        {
            unsafe { c.cancelPeripheralConnection(&periph) };
        }
    }
    for periph in handles.discovered_peripherals {
        unsafe { periph.setDelegate(None) };
    }
    if let Some(c) = handles.central {
        unsafe { c.setDelegate(None) };
    }
    drop(handles.delegate);
}

struct CbRuntime {
    queue: DispatchRetained<DispatchQueue>,
    state: Arc<Mutex<QueueState>>,
    adapter_state_rx: watch::Receiver<CbAdapterState>,
    scan_ctrl: ScanController,
}

impl CbRuntime {
    async fn create() -> Result<Arc<Self>, Joy2Error> {
        match unsafe { CBManager::authorization_class() } {
            CBManagerAuthorization::Denied | CBManagerAuthorization::Restricted => {
                return Err(Joy2Error::PermissionDenied);
            }
            CBManagerAuthorization::AllowedAlways | CBManagerAuthorization::NotDetermined => {}
            _ => {}
        }

        let global = DispatchQueue::global_queue(GlobalQueueIdentifier::QualityOfService(
            DispatchQoS::UserInitiated,
        ));
        let queue = DispatchQueue::new_with_target(
            "io.libjoy2.corebluetooth",
            DispatchQueueAttr::SERIAL,
            Some(&global),
        );

        let (adapter_state_tx, adapter_state_rx) = watch::channel(CbAdapterState::Unknown);
        let state = Arc::new(Mutex::new(QueueState::new(adapter_state_tx)));

        let runtime = Arc::new(Self {
            queue,
            state,
            adapter_state_rx,
            scan_ctrl: ScanController::new(),
        });

        let weak_state = Arc::downgrade(&runtime.state);
        runtime.on_queue(|| {
            let delegate = LibJoy2CoreBluetoothDelegate::new(weak_state);
            let proto: &ProtocolObject<dyn CBCentralManagerDelegate> =
                ProtocolObject::from_ref(&*delegate);
            let show_alert_key = unsafe { CBCentralManagerOptionShowPowerAlertKey };
            let show_alert_val: Retained<AnyObject> = NSNumber::new_bool(false)
                .into_super()
                .into_super()
                .into_super();
            let options = NSDictionary::from_retained_objects(&[show_alert_key], &[show_alert_val]);

            let central = unsafe {
                let this = CBCentralManager::alloc();
                CBCentralManager::initWithDelegate_queue_options(
                    this,
                    Some(proto),
                    Some(&runtime.queue),
                    Some(&options),
                )
            };

            let initial_state = CbAdapterState::from(unsafe { central.state() });
            let mut guard = runtime.lock_state();
            guard.adapter_state = initial_state;
            guard.adapter_state_tx.send_replace(initial_state);
            guard.central = Some(QueueBound(central));
            guard.delegate = Some(QueueBound(delegate));
        });

        runtime.ensure_adapter_ready().await?;
        Ok(runtime)
    }

    fn on_queue<F, R>(&self, f: F) -> R
    where
        F: FnOnce() -> R + Send,
        R: Send,
    {
        let mut out: Option<R> = None;
        self.queue.exec_sync(|| {
            out = Some(f());
        });
        out.expect("CoreBluetooth serial queue closure did not run")
    }

    fn lock_state(&self) -> std::sync::MutexGuard<'_, QueueState> {
        self.state
            .lock()
            .expect("corebluetooth state mutex poisoned")
    }

    fn with_queue<F, R>(&self, f: F) -> R
    where
        F: FnOnce(&mut QueueState) -> R + Send,
        R: Send,
    {
        self.on_queue(|| {
            let mut state = self.lock_state();
            f(&mut state)
        })
    }

    fn subscribe_adapter_state(&self) -> watch::Receiver<CbAdapterState> {
        self.adapter_state_rx.clone()
    }

    async fn ensure_adapter_ready(&self) -> Result<(), Joy2Error> {
        let mut rx = self.adapter_state_rx.clone();
        wait_for_adapter_ready(&mut rx, ADAPTER_READY_TIMEOUT).await
    }

    fn cancel_and_remove_session(&self, uuid: Uuid, session_id: u64) {
        self.on_queue(|| {
            cancel_session_if_matches_on_queue(&self.state, uuid, session_id);
        });
    }

    fn cancel_and_remove_session_async(&self, uuid: Uuid, session_id: u64) {
        // Capture only `Weak<Mutex<QueueState>>` so `CbRuntime::drop` never executes on `self.queue`.
        let weak_state = Arc::downgrade(&self.state);
        self.queue.exec_async(move || {
            let Some(state_arc) = weak_state.upgrade() else {
                return;
            };
            cancel_session_if_matches_on_queue(&state_arc, uuid, session_id);
        });
    }
}

impl Drop for CbRuntime {
    fn drop(&mut self) {
        self.on_queue(|| {
            shutdown_on_queue(&self.state);
        });
    }
}

fn cancel_session_if_matches_on_queue(state_arc: &Mutex<QueueState>, uuid: Uuid, session_id: u64) {
    let maybe_cancel = {
        let mut state = state_arc
            .lock()
            .expect("corebluetooth state mutex poisoned");
        if state.is_shutdown {
            return;
        }
        let matches = state
            .sessions
            .get(&uuid)
            .is_some_and(|s| s.session_id == session_id);
        if !matches {
            return;
        }
        state.sessions.remove(&uuid).map(|mut session| {
            session.terminate(Joy2Error::Disconnected("connection closed".into()));
            let central = if state.adapter_state == CbAdapterState::PoweredOn {
                state.central.as_ref().map(|c| c.0.clone())
            } else {
                None
            };
            (session.peripheral.0, central)
        })
    };

    if let Some((peripheral, maybe_central)) = maybe_cancel {
        unsafe { peripheral.setDelegate(None) };
        if let Some(central) = maybe_central
            && unsafe { peripheral.state() } != CBPeripheralState::Disconnected
        {
            unsafe { central.cancelPeripheralConnection(&peripheral) };
        }
    }
}

#[derive(Debug)]
struct DelegateIvars {
    state: Weak<Mutex<QueueState>>,
}

define_class!(
    #[unsafe(super(NSObject))]
    #[thread_kind = AnyThread]
    #[ivars = DelegateIvars]
    #[derive(Debug)]
    struct LibJoy2CoreBluetoothDelegate;

    unsafe impl NSObjectProtocol for LibJoy2CoreBluetoothDelegate {}

    unsafe impl CBCentralManagerDelegate for LibJoy2CoreBluetoothDelegate {
        #[unsafe(method(centralManagerDidUpdateState:))]
        fn did_update_state(&self, central: &CBCentralManager) {
            let Some(state_arc) = self.ivars().state.upgrade() else {
                return;
            };
            let new_state = CbAdapterState::from(unsafe { central.state() });
            let peripherals_to_clear = {
                let mut state = state_arc
                    .lock()
                    .expect("corebluetooth state mutex poisoned");
                if state.is_shutdown {
                    return;
                }
                state.adapter_state = new_state;
                state.adapter_state_tx.send_replace(new_state);
                debug!(state = ?new_state, "CoreBluetooth central state updated");

                if new_state != CbAdapterState::PoweredOn {
                    state.active_scan = None;
                    let err_template = if new_state == CbAdapterState::Unauthorized {
                        Joy2Error::PermissionDenied
                    } else {
                        Joy2Error::AdapterUnavailable
                    };
                    let mut to_clear = Vec::new();
                    for (_, mut session) in state.sessions.drain() {
                        session.terminate(clone_joy2_error(&err_template));
                        to_clear.push(session.peripheral.0);
                    }
                    if matches!(
                        new_state,
                        CbAdapterState::PoweredOff
                            | CbAdapterState::Resetting
                            | CbAdapterState::Unsupported
                            | CbAdapterState::Unauthorized
                    ) {
                        for (_, periph) in state.discovered_peripherals.drain() {
                            to_clear.push(periph.0);
                        }
                    }
                    to_clear
                } else {
                    Vec::new()
                }
            };

            for peripheral in peripherals_to_clear {
                unsafe { peripheral.setDelegate(None) };
            }
        }

        #[unsafe(method(centralManager:didDiscoverPeripheral:advertisementData:RSSI:))]
        fn did_discover_peripheral(
            &self,
            _central: &CBCentralManager,
            peripheral: &CBPeripheral,
            adv_data: &NSDictionary<NSString, AnyObject>,
            rssi: &NSNumber,
        ) {
            let Some(state_arc) = self.ivars().state.upgrade() else {
                return;
            };
            let Some(uuid) = peripheral_uuid(peripheral) else {
                return;
            };

            let adv = extract_advertisement_info(peripheral, adv_data, rssi);
            trace!(id = %uuid, name = ?adv.local_name, rssi = ?adv.rssi, "CoreBluetooth discovered peripheral");

            let mut state = state_arc
                .lock()
                .expect("corebluetooth state mutex poisoned");
            if state.is_shutdown {
                return;
            }
            let retained = peripheral.retain();
            state
                .discovered_peripherals
                .insert(uuid, QueueBound(retained));

            if let Some((_, ref scan_tx)) = state.active_scan
                && let Err(err) = scan_tx.try_send(RawDiscoveryEvent {
                    uuid,
                    advertisement: adv,
                })
            {
                trace!(id = %uuid, "dropped CoreBluetooth scan event: {err}");
            }
        }

        #[unsafe(method(centralManager:didConnectPeripheral:))]
        fn did_connect_peripheral(&self, _central: &CBCentralManager, peripheral: &CBPeripheral) {
            let Some(state_arc) = self.ivars().state.upgrade() else {
                return;
            };
            let Some(uuid) = peripheral_uuid(peripheral) else {
                return;
            };
            let (connect_tx, has_session) = {
                let mut state = state_arc
                    .lock()
                    .expect("corebluetooth state mutex poisoned");
                if state.is_shutdown {
                    return;
                }
                let connect_tx = state
                    .sessions
                    .get_mut(&uuid)
                    .and_then(|session| session.connect_waiter.take());
                let has_session = state.sessions.contains_key(&uuid);
                (connect_tx, has_session)
            };
            if has_session {
                let proto: &ProtocolObject<dyn CBPeripheralDelegate> =
                    ProtocolObject::from_ref(self);
                unsafe { peripheral.setDelegate(Some(proto)) };
            }
            if let Some(tx) = connect_tx {
                let _ = tx.send(Ok(()));
            }
        }

        #[unsafe(method(centralManager:didFailToConnectPeripheral:error:))]
        fn did_fail_to_connect_peripheral(
            &self,
            _central: &CBCentralManager,
            peripheral: &CBPeripheral,
            error: Option<&NSError>,
        ) {
            let Some(state_arc) = self.ivars().state.upgrade() else {
                return;
            };
            let Some(uuid) = peripheral_uuid(peripheral) else {
                return;
            };
            let err = error.map_or_else(
                || Joy2Error::Disconnected("CoreBluetooth connection failed".into()),
                map_nserror,
            );
            let removed_peripheral = {
                let mut state = state_arc
                    .lock()
                    .expect("corebluetooth state mutex poisoned");
                if state.is_shutdown {
                    return;
                }
                state.sessions.remove(&uuid).map(|mut session| {
                    session.terminate(err);
                    session.peripheral.0
                })
            };
            if let Some(removed_peripheral) = removed_peripheral {
                unsafe { removed_peripheral.setDelegate(None) };
            }
        }

        #[unsafe(method(centralManager:didDisconnectPeripheral:error:))]
        fn did_disconnect_peripheral(
            &self,
            _central: &CBCentralManager,
            peripheral: &CBPeripheral,
            error: Option<&NSError>,
        ) {
            let Some(state_arc) = self.ivars().state.upgrade() else {
                return;
            };
            let Some(uuid) = peripheral_uuid(peripheral) else {
                return;
            };
            let reason = error.map_or_else(
                || "CoreBluetooth peripheral disconnected".to_owned(),
                |e| e.localizedDescription().to_string(),
            );
            debug!(id = %uuid, reason = %reason, "CoreBluetooth peripheral disconnected");

            let removed_peripheral = {
                let mut state = state_arc
                    .lock()
                    .expect("corebluetooth state mutex poisoned");
                if state.is_shutdown {
                    return;
                }
                state.sessions.remove(&uuid).map(|mut session| {
                    session.terminate(Joy2Error::Disconnected(reason));
                    session.peripheral.0
                })
            };
            if let Some(removed_peripheral) = removed_peripheral {
                unsafe { removed_peripheral.setDelegate(None) };
            }
        }
    }

    unsafe impl CBPeripheralDelegate for LibJoy2CoreBluetoothDelegate {
        #[unsafe(method(peripheral:didModifyServices:))]
        fn did_modify_services(
            &self,
            peripheral: &CBPeripheral,
            invalidated_services: &NSArray<CBService>,
        ) {
            if let Some(uuid) = peripheral_uuid(peripheral) {
                debug!(
                    id = %uuid,
                    count = invalidated_services.len(),
                    "CoreBluetooth peripheral modified services"
                );
            }
        }

        #[unsafe(method(peripheral:didDiscoverServices:))]
        fn did_discover_services(&self, peripheral: &CBPeripheral, error: Option<&NSError>) {
            let Some(state_arc) = self.ivars().state.upgrade() else {
                return;
            };
            let Some(uuid) = peripheral_uuid(peripheral) else {
                return;
            };
            let mut state = state_arc
                .lock()
                .expect("corebluetooth state mutex poisoned");
            if state.is_shutdown {
                return;
            }
            let Some(session) = state.sessions.get_mut(&uuid) else {
                return;
            };

            let result = if let Some(err) = error {
                Err(map_nserror(err))
            } else {
                let mut services_meta = Vec::new();
                session.services.clear();
                session.characteristics.clear();
                if let Some(services) = unsafe { peripheral.services() } {
                    for svc in services.iter() {
                        let cb_uuid = unsafe { svc.UUID() };
                        if let Some(svc_uuid) = cbuuid_to_uuid(&cb_uuid) {
                            let is_primary = unsafe { svc.isPrimary() };
                            if !session.services.contains_key(&svc_uuid) {
                                services_meta.push((svc_uuid, is_primary));
                            }
                            session.services.insert(svc_uuid, QueueBound(svc));
                        }
                    }
                }
                Ok(services_meta)
            };

            for tx in session.discover_services_waiters.drain(..) {
                let res = match &result {
                    Ok(v) => Ok(v.clone()),
                    Err(e) => Err(clone_joy2_error(e)),
                };
                let _ = tx.send(res);
            }
        }

        #[unsafe(method(peripheral:didDiscoverCharacteristicsForService:error:))]
        fn did_discover_characteristics_for_service(
            &self,
            peripheral: &CBPeripheral,
            service: &CBService,
            error: Option<&NSError>,
        ) {
            let Some(state_arc) = self.ivars().state.upgrade() else {
                return;
            };
            let Some(uuid) = peripheral_uuid(peripheral) else {
                return;
            };
            let svc_cbuuid = unsafe { service.UUID() };
            let Some(service_uuid) = cbuuid_to_uuid(&svc_cbuuid) else {
                return;
            };

            let mut state = state_arc
                .lock()
                .expect("corebluetooth state mutex poisoned");
            if state.is_shutdown {
                return;
            }
            let Some(session) = state.sessions.get_mut(&uuid) else {
                return;
            };

            let result = if let Some(err) = error {
                Err(map_nserror(err))
            } else {
                let mut infos = Vec::new();
                if let Some(chars) = unsafe { service.characteristics() } {
                    for ch in chars.iter() {
                        let cb_uuid = unsafe { ch.UUID() };
                        if let Some(char_uuid) = cbuuid_to_uuid(&cb_uuid) {
                            let props = map_cb_char_props(unsafe { ch.properties() });
                            infos.push(CharacteristicInfo {
                                uuid: char_uuid,
                                service_uuid,
                                properties: props,
                            });
                            session.characteristics.insert(char_uuid, QueueBound(ch));
                        }
                    }
                }
                Ok(infos)
            };

            if let Some(mut queue) = session.discover_chars_waiters.remove(&service_uuid) {
                while let Some(tx) = queue.pop_front() {
                    let res = match &result {
                        Ok(v) => Ok(v.clone()),
                        Err(e) => Err(clone_joy2_error(e)),
                    };
                    let _ = tx.send(res);
                }
            }
        }

        #[unsafe(method(peripheral:didUpdateNotificationStateForCharacteristic:error:))]
        fn did_update_notification_state_for_characteristic(
            &self,
            peripheral: &CBPeripheral,
            characteristic: &CBCharacteristic,
            error: Option<&NSError>,
        ) {
            let Some(state_arc) = self.ivars().state.upgrade() else {
                return;
            };
            let Some(uuid) = peripheral_uuid(peripheral) else {
                return;
            };
            let char_cbuuid = unsafe { characteristic.UUID() };
            let Some(char_uuid) = cbuuid_to_uuid(&char_cbuuid) else {
                return;
            };

            let mut state = state_arc
                .lock()
                .expect("corebluetooth state mutex poisoned");
            if state.is_shutdown {
                return;
            }
            let Some(session) = state.sessions.get_mut(&uuid) else {
                return;
            };

            let result = if let Some(err) = error {
                Err(map_nserror(err))
            } else {
                if unsafe { characteristic.isNotifying() } {
                    session.subscribed.insert(char_uuid);
                } else {
                    session.subscribed.remove(&char_uuid);
                }
                Ok(())
            };

            if let Some(queue) = session.subscribe_waiters.get_mut(&char_uuid) {
                while let Some(tx) = queue.pop_front() {
                    if !tx.is_closed() {
                        let _ = tx.send(match &result {
                            Ok(()) => Ok(()),
                            Err(e) => Err(clone_joy2_error(e)),
                        });
                        break;
                    }
                }
            }
        }

        #[unsafe(method(peripheral:didUpdateValueForCharacteristic:error:))]
        fn did_update_value_for_characteristic(
            &self,
            peripheral: &CBPeripheral,
            characteristic: &CBCharacteristic,
            error: Option<&NSError>,
        ) {
            let Some(state_arc) = self.ivars().state.upgrade() else {
                return;
            };
            let Some(uuid) = peripheral_uuid(peripheral) else {
                return;
            };
            let char_cbuuid = unsafe { characteristic.UUID() };
            let Some(char_uuid) = cbuuid_to_uuid(&char_cbuuid) else {
                return;
            };

            if let Some(err) = error {
                debug!(
                    id = %uuid,
                    char = %char_uuid,
                    error = %err.localizedDescription(),
                    "CoreBluetooth characteristic value update error"
                );
                return;
            }

            let payload = unsafe { characteristic.value() }
                .map(|data| data.to_vec())
                .unwrap_or_default();

            let state = state_arc
                .lock()
                .expect("corebluetooth state mutex poisoned");
            if state.is_shutdown {
                return;
            }
            let Some(session) = state.sessions.get(&uuid) else {
                return;
            };
            if let Some(ref notif_tx) = session.notif_tx
                && let Err(err) = notif_tx.try_send(NotificationPacket {
                    characteristic: char_uuid,
                    payload,
                })
            {
                trace!(id = %uuid, char = %char_uuid, "dropped CoreBluetooth notification: {err}");
            }
        }

        #[unsafe(method(peripheral:didWriteValueForCharacteristic:error:))]
        fn did_write_value_for_characteristic(
            &self,
            peripheral: &CBPeripheral,
            characteristic: &CBCharacteristic,
            error: Option<&NSError>,
        ) {
            let Some(state_arc) = self.ivars().state.upgrade() else {
                return;
            };
            let Some(uuid) = peripheral_uuid(peripheral) else {
                return;
            };
            let char_cbuuid = unsafe { characteristic.UUID() };
            let Some(char_uuid) = cbuuid_to_uuid(&char_cbuuid) else {
                return;
            };

            let result = error.map_or(Ok(()), |err| Err(map_nserror(err)));
            let mut state = state_arc
                .lock()
                .expect("corebluetooth state mutex poisoned");
            if state.is_shutdown {
                return;
            }
            let Some(session) = state.sessions.get_mut(&uuid) else {
                return;
            };
            if let Some(queue) = session.write_response_waiters.get_mut(&char_uuid) {
                while let Some(tx) = queue.pop_front() {
                    if !tx.is_closed() {
                        let _ = tx.send(result);
                        break;
                    }
                }
            }
        }

        #[unsafe(method(peripheralIsReadyToSendWriteWithoutResponse:))]
        fn is_ready_to_send_write_without_response(&self, peripheral: &CBPeripheral) {
            let Some(state_arc) = self.ivars().state.upgrade() else {
                return;
            };
            let Some(uuid) = peripheral_uuid(peripheral) else {
                return;
            };
            let mut state = state_arc
                .lock()
                .expect("corebluetooth state mutex poisoned");
            if state.is_shutdown {
                return;
            }
            let Some(session) = state.sessions.get_mut(&uuid) else {
                return;
            };
            while let Some(tx) = session.write_ready_waiters.pop_front() {
                if tx.send(Ok(())).is_ok() {
                    break;
                }
            }
        }
    }
);

impl LibJoy2CoreBluetoothDelegate {
    fn new(state: Weak<Mutex<QueueState>>) -> Retained<Self> {
        let this = Self::alloc().set_ivars(DelegateIvars { state });
        unsafe { msg_send![super(this), init] }
    }
}

/// Coordinates `start_scan` / `stop_scan` transitions across overlapping scan lifetimes.
#[derive(Clone, Debug, Default)]
struct ScanController {
    generation: Arc<AtomicU64>,
    op_lock: Arc<tokio::sync::Mutex<()>>,
}

impl ScanController {
    fn new() -> Self {
        Self::default()
    }

    fn begin_scan(&self) -> u64 {
        self.generation
            .fetch_add(1, Ordering::SeqCst)
            .wrapping_add(1)
    }

    fn invalidate(&self) {
        self.generation.fetch_add(1, Ordering::SeqCst);
    }

    fn is_current(&self, expected_gen: u64) -> bool {
        self.generation.load(Ordering::SeqCst) == expected_gen
    }

    fn try_claim_stop(&self, expected_gen: u64) -> bool {
        self.generation
            .compare_exchange(
                expected_gen,
                expected_gen.wrapping_add(1),
                Ordering::SeqCst,
                Ordering::SeqCst,
            )
            .is_ok()
    }

    async fn start_scan<A: ScanDriver>(
        &self,
        driver: &A,
        sink: mpsc::Sender<RawDiscoveryEvent>,
    ) -> Result<u64, Joy2Error> {
        let _guard = self.op_lock.lock().await;
        let scan_gen = self.begin_scan();
        driver.start_scan(scan_gen, sink)?;
        Ok(scan_gen)
    }

    async fn stop_scan_if_current<A: ScanDriver>(
        &self,
        driver: &A,
        expected_gen: u64,
    ) -> Result<bool, Joy2Error> {
        let _guard = self.op_lock.lock().await;
        if self.try_claim_stop(expected_gen) {
            driver.stop_scan(Some(expected_gen))?;
            Ok(true)
        } else {
            Ok(false)
        }
    }

    async fn force_stop_scan<A: ScanDriver>(&self, driver: &A) -> Result<(), Joy2Error> {
        let _guard = self.op_lock.lock().await;
        self.invalidate();
        driver.stop_scan(None)
    }
}

trait ScanDriver: Send + Sync {
    fn start_scan(
        &self,
        scan_gen: u64,
        sink: mpsc::Sender<RawDiscoveryEvent>,
    ) -> Result<(), Joy2Error>;
    fn stop_scan(&self, expected_gen: Option<u64>) -> Result<(), Joy2Error>;
}

impl ScanDriver for CbRuntime {
    fn start_scan(
        &self,
        scan_gen: u64,
        sink: mpsc::Sender<RawDiscoveryEvent>,
    ) -> Result<(), Joy2Error> {
        self.on_queue(|| {
            let central = {
                let mut state = self.lock_state();
                state.require_powered_on()?;
                let central = state
                    .central
                    .as_ref()
                    .ok_or(Joy2Error::AdapterUnavailable)?
                    .0
                    .clone();
                state.active_scan = Some((scan_gen, sink));
                central
            };

            let allow_dups_key = unsafe { CBCentralManagerScanOptionAllowDuplicatesKey };
            let allow_dups_val: Retained<AnyObject> = NSNumber::new_bool(true)
                .into_super()
                .into_super()
                .into_super();
            let options = NSDictionary::from_retained_objects(&[allow_dups_key], &[allow_dups_val]);

            // Scan without OS service UUID filters because Switch 2 controllers classify
            // primarily via Nintendo Company ID 0x0553 manufacturer data.
            unsafe { central.scanForPeripheralsWithServices_options(None, Some(&options)) };
            Ok(())
        })
    }

    fn stop_scan(&self, expected_gen: Option<u64>) -> Result<(), Joy2Error> {
        self.on_queue(|| {
            let central_to_stop = {
                let mut state = self.lock_state();
                let should_clear = match (expected_gen, &state.active_scan) {
                    (None, _) => true,
                    (Some(gen_id), Some((active_gen, _))) => *active_gen == gen_id,
                    (Some(_), None) => false,
                };
                if should_clear {
                    state.active_scan = None;
                }
                if state.adapter_state == CbAdapterState::PoweredOn {
                    state.central.as_ref().map(|c| c.0.clone())
                } else {
                    None
                }
            };
            if let Some(central) = central_to_stop {
                unsafe { central.stopScan() };
            }
            Ok(())
        })
    }
}

fn resolve_cb_peripheral(
    central: &CBCentralManager,
    discovered: &HashMap<Uuid, QueueBound<Retained<CBPeripheral>>>,
    uuid: Uuid,
) -> Option<Retained<CBPeripheral>> {
    if let Some(nsuuid) = uuid_to_nsuuid(uuid) {
        let identifiers = NSArray::from_retained_slice(&[nsuuid]);
        let found = unsafe { central.retrievePeripheralsWithIdentifiers(&identifiers) };
        if let Some(first) = found.iter().next() {
            return Some(first);
        }
    }
    discovered.get(&uuid).map(|b| b.0.clone())
}

fn uuid_to_nsuuid(uuid: Uuid) -> Option<Retained<NSUUID>> {
    // Avoid `NSUUID::from_bytes` which panics without `objc2/disable-encoding-assertions`.
    let s = NSString::from_str(&uuid.to_string());
    NSUUID::from_string(&s)
}

fn peripheral_uuid(peripheral: &CBPeripheral) -> Option<Uuid> {
    let nsuuid = unsafe { peripheral.identifier() };
    Uuid::parse_str(&nsuuid.UUIDString().to_string()).ok()
}

fn cbuuid_to_uuid(cbuuid: &CBUUID) -> Option<Uuid> {
    let raw = unsafe { cbuuid.UUIDString() }.to_string();
    cbuuid_string_to_uuid(&raw)
}

fn cbuuid_string_to_uuid(raw: &str) -> Option<Uuid> {
    const BT_BASE_UUID_TAIL: u128 = 0x0000_0000_0000_1000_8000_0080_5f9b_34fb;
    let trimmed = raw.trim();
    match trimmed.len() {
        4 => {
            let short = u16::from_str_radix(trimmed, 16).ok()?;
            Some(Uuid::from_u128(BT_BASE_UUID_TAIL | ((short as u128) << 96)))
        }
        8 => {
            let short = u32::from_str_radix(trimmed, 16).ok()?;
            Some(Uuid::from_u128(BT_BASE_UUID_TAIL | ((short as u128) << 96)))
        }
        _ => Uuid::parse_str(trimmed).ok(),
    }
}

fn extract_advertisement_info(
    peripheral: &CBPeripheral,
    adv_data: &NSDictionary<NSString, AnyObject>,
    rssi_num: &NSNumber,
) -> AdvertisementInfo {
    let adv_name = adv_data
        .objectForKey(unsafe { CBAdvertisementDataLocalNameKey })
        .and_then(|obj| obj.downcast::<NSString>().ok())
        .map(|s| s.to_string())
        .filter(|s| !s.is_empty());
    let local_name = adv_name.or_else(|| {
        unsafe { peripheral.name() }
            .map(|s| s.to_string())
            .filter(|s| !s.is_empty())
    });

    let raw_rssi = rssi_num.as_i16();
    let rssi = (raw_rssi != 127).then_some(raw_rssi);

    let mut manufacturer_data = Vec::new();
    if let Some(mfg) = adv_data
        .objectForKey(unsafe { CBAdvertisementDataManufacturerDataKey })
        .and_then(|obj| obj.downcast::<NSData>().ok())
    {
        let bytes = mfg.to_vec();
        if bytes.len() >= 2 {
            let company_id = u16::from_le_bytes([bytes[0], bytes[1]]);
            manufacturer_data.push((company_id, bytes[2..].to_vec()));
        }
    }

    let mut service_uuids = Vec::new();
    for key in [unsafe { CBAdvertisementDataServiceUUIDsKey }, unsafe {
        CBAdvertisementDataOverflowServiceUUIDsKey
    }] {
        if let Some(arr) = adv_data
            .objectForKey(key)
            .and_then(|obj| obj.downcast::<NSArray>().ok())
        {
            for obj in arr.iter() {
                if let Some(cb_uuid) = obj.downcast::<CBUUID>().ok().as_deref()
                    && let Some(uuid) = cbuuid_to_uuid(cb_uuid)
                    && !service_uuids.contains(&uuid)
                {
                    service_uuids.push(uuid);
                }
            }
        }
    }

    AdvertisementInfo {
        local_name,
        rssi,
        manufacturer_data,
        service_uuids,
    }
}

fn merge_advertisement(dst: &mut AdvertisementInfo, src: AdvertisementInfo) {
    if let Some(name) = src.local_name.filter(|s| !s.is_empty()) {
        dst.local_name = Some(name);
    }
    if let Some(rssi) = src.rssi {
        dst.rssi = Some(rssi);
    }
    if !src.manufacturer_data.is_empty() {
        for (company_id, payload) in src.manufacturer_data {
            if let Some(existing) = dst
                .manufacturer_data
                .iter_mut()
                .find(|(cid, _)| *cid == company_id)
            {
                existing.1 = payload;
            } else {
                dst.manufacturer_data.push((company_id, payload));
            }
        }
        dst.manufacturer_data.sort_by_key(|(cid, _)| *cid);
    }
    for uuid in src.service_uuids {
        if !dst.service_uuids.contains(&uuid) {
            dst.service_uuids.push(uuid);
        }
    }
}

struct DiscoverStreamDeduper {
    filter: ScanFilter,
    merged: HashMap<Uuid, AdvertisementInfo>,
    emitted: HashMap<Uuid, DeviceKind>,
}

impl DiscoverStreamDeduper {
    fn new(filter: ScanFilter) -> Self {
        Self {
            filter,
            merged: HashMap::new(),
            emitted: HashMap::new(),
        }
    }

    fn process(&mut self, uuid: Uuid, adv: AdvertisementInfo) -> Option<DiscoveredDevice> {
        let entry = self.merged.entry(uuid).or_default();
        merge_advertisement(entry, adv);

        let classified = classify_advertisement(entry);
        let kind = self.filter.matches_advertisement(entry, classified)?;
        let should_emit = match self.emitted.get(&uuid) {
            None => true,
            Some(&prev) => prev == DeviceKind::Unknown && kind != DeviceKind::Unknown,
        };
        if !should_emit {
            return None;
        }
        self.emitted.insert(uuid, kind);
        Some(DiscoveredDevice {
            id: DeviceId(uuid.to_string()),
            kind,
            advertisement: entry.clone(),
        })
    }
}

async fn wait_for_adapter_ready(
    rx: &mut watch::Receiver<CbAdapterState>,
    timeout: Duration,
) -> Result<(), Joy2Error> {
    let deadline = Instant::now() + timeout;
    loop {
        match *rx.borrow() {
            CbAdapterState::PoweredOn => return Ok(()),
            CbAdapterState::Unauthorized => return Err(Joy2Error::PermissionDenied),
            CbAdapterState::PoweredOff | CbAdapterState::Unsupported => {
                return Err(Joy2Error::AdapterUnavailable);
            }
            CbAdapterState::Unknown | CbAdapterState::Resetting => {}
        }
        match tokio::time::timeout_at(deadline, rx.changed()).await {
            Ok(Ok(())) => {}
            Ok(Err(_)) | Err(_) => return Err(Joy2Error::AdapterUnavailable),
        }
    }
}

fn build_cb_notification_stream(
    rx: mpsc::Receiver<NotificationPacket>,
    link_down_rx: watch::Receiver<bool>,
) -> NotificationStream {
    if *link_down_rx.borrow() {
        return Box::pin(futures::stream::empty());
    }
    Box::pin(futures::stream::unfold(
        (rx, link_down_rx),
        |(mut rx, mut link_down_rx)| async move {
            let maybe_pkt = {
                let link_down_fut = link_down_rx.wait_for(|&down| down);
                tokio::select! {
                    biased;
                    _ = link_down_fut => None,
                    pkt = rx.recv() => pkt,
                }
            };
            maybe_pkt.map(|pkt| (pkt, (rx, link_down_rx)))
        },
    ))
}

#[derive(Debug)]
enum WriteNoRspStep {
    SentImmediately,
    WaitReady(oneshot::Receiver<Result<(), Joy2Error>>),
}

async fn execute_write_without_response<TryWriteFn, TryWriteFut, FallbackFn, FallbackFut>(
    ready_wait: Duration,
    mut try_write_or_wait: TryWriteFn,
    fallback_write_if_connected: FallbackFn,
) -> Result<(), Joy2Error>
where
    TryWriteFn: FnMut() -> TryWriteFut,
    TryWriteFut: Future<Output = Result<WriteNoRspStep, Joy2Error>>,
    FallbackFn: FnOnce() -> FallbackFut,
    FallbackFut: Future<Output = Result<bool, Joy2Error>>,
{
    let mut rx = match try_write_or_wait().await? {
        WriteNoRspStep::SentImmediately => return Ok(()),
        WriteNoRspStep::WaitReady(rx) => rx,
    };

    if !ready_wait.is_zero() {
        let deadline = Instant::now() + ready_wait;
        while Instant::now() < deadline {
            match tokio::time::timeout_at(deadline, &mut rx).await {
                Ok(Ok(Ok(()))) => match try_write_or_wait().await? {
                    WriteNoRspStep::SentImmediately => return Ok(()),
                    WriteNoRspStep::WaitReady(next_rx) => {
                        rx = next_rx;
                    }
                },
                Ok(Ok(Err(err))) => return Err(err),
                Ok(Err(_closed)) => {
                    return Err(Joy2Error::Disconnected(
                        "CoreBluetooth ready-to-write waiter closed".into(),
                    ));
                }
                Err(_elapsed) => break,
            }
        }
    }

    // Drop the timed-out receiver before invoking fallback so `write_ready_waiters.retain`
    // immediately observes `tx.is_closed() == true` and purges the stale waiter.
    drop(rx);
    let _can_send = fallback_write_if_connected().await?;
    Ok(())
}

fn map_cb_char_props(props: CBCharacteristicProperties) -> CharProperties {
    let mut out = CharProperties::empty();
    if props.contains(CBCharacteristicProperties::Broadcast) {
        out |= CharProperties::BROADCAST;
    }
    if props.contains(CBCharacteristicProperties::Read) {
        out |= CharProperties::READ;
    }
    if props.contains(CBCharacteristicProperties::WriteWithoutResponse) {
        out |= CharProperties::WRITE_WITHOUT_RESPONSE;
    }
    if props.contains(CBCharacteristicProperties::Write) {
        out |= CharProperties::WRITE;
    }
    if props.contains(CBCharacteristicProperties::Notify) {
        out |= CharProperties::NOTIFY;
    }
    if props.contains(CBCharacteristicProperties::Indicate) {
        out |= CharProperties::INDICATE;
    }
    if props.contains(CBCharacteristicProperties::AuthenticatedSignedWrites) {
        out |= CharProperties::AUTHENTICATED_SIGNED_WRITES;
    }
    if props.contains(CBCharacteristicProperties::ExtendedProperties) {
        out |= CharProperties::EXTENDED_PROPERTIES;
    }
    out
}

fn is_link_or_adapter_error(err: &Joy2Error) -> bool {
    matches!(
        err,
        Joy2Error::Disconnected(_) | Joy2Error::AdapterUnavailable | Joy2Error::PermissionDenied
    )
}

fn map_gatt_setup_error(err: Joy2Error) -> Joy2Error {
    if is_link_or_adapter_error(&err) || matches!(err, Joy2Error::Timeout(_)) {
        err
    } else {
        Joy2Error::HandshakeFailed(err.to_string())
    }
}

fn clone_joy2_error(err: &Joy2Error) -> Joy2Error {
    match err {
        Joy2Error::AdapterUnavailable => Joy2Error::AdapterUnavailable,
        Joy2Error::PermissionDenied => Joy2Error::PermissionDenied,
        Joy2Error::DeviceNotFound(s) => Joy2Error::DeviceNotFound(s.clone()),
        Joy2Error::ConnectionCooldown { retry_after_ms } => Joy2Error::ConnectionCooldown {
            retry_after_ms: *retry_after_ms,
        },
        Joy2Error::HandshakeFailed(s) => Joy2Error::HandshakeFailed(s.clone()),
        Joy2Error::Disconnected(s) => Joy2Error::Disconnected(s.clone()),
        Joy2Error::ProtocolDecode { report_id, reason } => Joy2Error::ProtocolDecode {
            report_id: *report_id,
            reason: reason.clone(),
        },
        Joy2Error::UnsupportedCapability(cap) => Joy2Error::UnsupportedCapability(cap),
        Joy2Error::Timeout(s) => Joy2Error::Timeout(s.clone()),
        Joy2Error::Transport(s) => Joy2Error::Transport(s.clone()),
    }
}

fn is_disconnect_error_message(msg: &str) -> bool {
    let lower = msg.to_ascii_lowercase();
    [
        "not connected",
        "disconnected",
        "peripheral no longer available",
        "peripheral not found",
        "unreachable",
    ]
    .iter()
    .any(|needle| lower.contains(needle))
}

fn map_nserror(err: &NSError) -> Joy2Error {
    let domain = err.domain().to_string();
    let code = err.code();
    let desc = err.localizedDescription().to_string();
    map_cb_error_parts(&domain, code, &desc)
}

fn map_cb_error_parts(domain: &str, code: isize, desc: &str) -> Joy2Error {
    if domain == "CBErrorDomain" {
        match CBError(code) {
            CBError::NotConnected | CBError::PeripheralDisconnected => {
                return Joy2Error::Disconnected(desc.to_owned());
            }
            CBError::ConnectionTimeout | CBError::EncryptionTimedOut => {
                return Joy2Error::Timeout(desc.to_owned());
            }
            CBError::UnknownDevice => {
                return Joy2Error::DeviceNotFound(desc.to_owned());
            }
            _ => {}
        }
    } else if domain == "CBATTErrorDomain" {
        return Joy2Error::Transport(format!("ATT error {code:#04x}: {desc}"));
    }

    if is_disconnect_error_message(desc) {
        Joy2Error::Disconnected(desc.to_owned())
    } else {
        Joy2Error::Transport(desc.to_owned())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use futures::StreamExt;
    use joy2_protocol::NINTENDO_BLE_COMPANY_ID;
    use joy2_protocol::uuid::{COMMAND_RESPONSE, INPUT_JOYCON2_L, INPUT_PROCON2_HEADSET};
    use std::sync::atomic::AtomicUsize;

    const TEST_TIMEOUT: Duration = Duration::from_secs(2);

    fn sync_mfg_payload() -> Vec<u8> {
        vec![
            0x01, 0x00, 0x03, 0x7E, 0x05, 0x67, 0x20, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00,
        ]
    }

    fn wake_mfg_payload(host_mac: &str) -> Vec<u8> {
        let host = joy2_protocol::BtAddress::parse(host_mac).unwrap();
        let le = host.to_le_bytes();
        vec![
            0x01, 0x00, 0x03, 0x7E, 0x05, 0x67, 0x20, 0x00, 0x01, 0x81, le[0], le[1], le[2], le[3],
            le[4], le[5],
        ]
    }

    #[tokio::test]
    async fn adapter_ready_state_transitions() {
        let (_tx, mut rx) = watch::channel(CbAdapterState::PoweredOn);
        assert!(
            wait_for_adapter_ready(&mut rx, Duration::from_millis(50))
                .await
                .is_ok()
        );

        let (tx, mut rx) = watch::channel(CbAdapterState::Unknown);
        tokio::spawn(async move {
            tokio::time::sleep(Duration::from_millis(10)).await;
            tx.send_replace(CbAdapterState::Resetting);
            tokio::time::sleep(Duration::from_millis(10)).await;
            tx.send_replace(CbAdapterState::PoweredOn);
        });
        assert!(wait_for_adapter_ready(&mut rx, TEST_TIMEOUT).await.is_ok());

        let (tx, mut rx) = watch::channel(CbAdapterState::Unknown);
        tokio::spawn(async move {
            tokio::time::sleep(Duration::from_millis(10)).await;
            tx.send_replace(CbAdapterState::Unauthorized);
        });
        assert!(matches!(
            wait_for_adapter_ready(&mut rx, TEST_TIMEOUT).await,
            Err(Joy2Error::PermissionDenied)
        ));

        let (tx, mut rx) = watch::channel(CbAdapterState::Unknown);
        tokio::spawn(async move {
            tokio::time::sleep(Duration::from_millis(10)).await;
            tx.send_replace(CbAdapterState::PoweredOff);
        });
        assert!(matches!(
            wait_for_adapter_ready(&mut rx, TEST_TIMEOUT).await,
            Err(Joy2Error::AdapterUnavailable)
        ));

        let (_tx, mut rx) = watch::channel(CbAdapterState::Unknown);
        assert!(matches!(
            wait_for_adapter_ready(&mut rx, Duration::from_millis(20)).await,
            Err(Joy2Error::AdapterUnavailable)
        ));
    }

    #[test]
    fn merge_advertisement_preserves_and_updates_fields() {
        let mut dst = AdvertisementInfo::default();
        let pkt1 = AdvertisementInfo {
            local_name: None,
            rssi: Some(-48),
            manufacturer_data: vec![(
                NINTENDO_BLE_COMPANY_ID,
                wake_mfg_payload("48:F1:EB:85:11:5F"),
            )],
            service_uuids: vec![INPUT_JOYCON2_L],
        };
        merge_advertisement(&mut dst, pkt1);
        assert_eq!(dst.rssi, Some(-48));
        assert_eq!(dst.manufacturer_data.len(), 1);
        assert_eq!(dst.service_uuids, vec![INPUT_JOYCON2_L]);

        // Scan response with local_name only preserves prior 0x0553 manufacturer data.
        let pkt2 = AdvertisementInfo {
            local_name: Some("Joy-Con 2 (L)".into()),
            rssi: None,
            manufacturer_data: vec![],
            service_uuids: vec![INPUT_JOYCON2_L, COMMAND_RESPONSE],
        };
        merge_advertisement(&mut dst, pkt2);
        assert_eq!(dst.local_name.as_deref(), Some("Joy-Con 2 (L)"));
        assert_eq!(dst.rssi, Some(-48));
        assert_eq!(dst.manufacturer_data.len(), 1);
        assert_eq!(dst.service_uuids, vec![INPUT_JOYCON2_L, COMMAND_RESPONSE]);

        // Subsequent SYNC packet replaces 0x0553 manufacturer bytes in-place.
        let pkt3 = AdvertisementInfo {
            local_name: None,
            rssi: Some(-40),
            manufacturer_data: vec![(NINTENDO_BLE_COMPANY_ID, sync_mfg_payload())],
            service_uuids: vec![],
        };
        merge_advertisement(&mut dst, pkt3);
        assert_eq!(dst.rssi, Some(-40));
        assert_eq!(
            dst.manufacturer_data,
            vec![(NINTENDO_BLE_COMPANY_ID, sync_mfg_payload())]
        );
    }

    #[test]
    fn discover_stream_deduper_allows_sync_transition_after_allowed_host_rejection() {
        let our_host = joy2_protocol::BtAddress::parse("11:22:33:44:55:66").unwrap();
        let filter = ScanFilter::new().with_allowed_host(our_host);
        let mut deduper = DiscoverStreamDeduper::new(filter);
        let dev_uuid = Uuid::from_u128(0xAABBCCDD_1122_3344_5566_778899001122);

        // First advertisement wakes a different console -> filtered out, NOT marked emitted.
        let other_wake = AdvertisementInfo {
            local_name: Some("Joy-Con 2 (L)".into()),
            rssi: Some(-50),
            manufacturer_data: vec![(
                NINTENDO_BLE_COMPANY_ID,
                wake_mfg_payload("48:F1:EB:85:11:5F"),
            )],
            service_uuids: vec![],
        };
        assert!(deduper.process(dev_uuid, other_wake).is_none());

        // User holds SYNC -> AllowDuplicates delivers updated 0x0553 payload and now matches.
        let sync_pkt = AdvertisementInfo {
            local_name: None,
            rssi: Some(-44),
            manufacturer_data: vec![(NINTENDO_BLE_COMPANY_ID, sync_mfg_payload())],
            service_uuids: vec![],
        };
        let dev = deduper
            .process(dev_uuid, sync_pkt.clone())
            .expect("SYNC packet after rejected wake should emit");
        assert_eq!(dev.kind, DeviceKind::JoyCon2Left);
        assert_eq!(
            dev.advertisement.local_name.as_deref(),
            Some("Joy-Con 2 (L)")
        );

        // Further duplicates with same known kind are suppressed.
        assert!(deduper.process(dev_uuid, sync_pkt).is_none());

        // Include-all-BLE Unknown -> JoyCon2Left upgrade re-emits once.
        let mut all_deduper =
            DiscoverStreamDeduper::new(ScanFilter::new().with_include_all_ble(true));
        let other_uuid = Uuid::from_u128(0x11111111_2222_3333_4444_555566667777);
        let unknown = all_deduper
            .process(
                other_uuid,
                AdvertisementInfo {
                    local_name: Some("Mystery".into()),
                    ..Default::default()
                },
            )
            .expect("first Unknown should emit under include_all_ble");
        assert_eq!(unknown.kind, DeviceKind::Unknown);
        let upgraded = all_deduper
            .process(
                other_uuid,
                AdvertisementInfo {
                    manufacturer_data: vec![(NINTENDO_BLE_COMPANY_ID, sync_mfg_payload())],
                    ..Default::default()
                },
            )
            .expect("upgrade from Unknown to JoyCon2Left should re-emit");
        assert_eq!(upgraded.kind, DeviceKind::JoyCon2Left);
        assert!(
            all_deduper
                .process(other_uuid, AdvertisementInfo::default())
                .is_none()
        );
    }

    #[derive(Default)]
    struct MockScanDriver {
        active_gen: Mutex<Option<u64>>,
        starts: AtomicUsize,
        stops: AtomicUsize,
    }

    impl ScanDriver for MockScanDriver {
        fn start_scan(
            &self,
            scan_gen: u64,
            _sink: mpsc::Sender<RawDiscoveryEvent>,
        ) -> Result<(), Joy2Error> {
            *self.active_gen.lock().unwrap() = Some(scan_gen);
            self.starts.fetch_add(1, Ordering::SeqCst);
            Ok(())
        }

        fn stop_scan(&self, expected_gen: Option<u64>) -> Result<(), Joy2Error> {
            let mut active = self.active_gen.lock().unwrap();
            let should_stop = match (expected_gen, *active) {
                (None, _) => true,
                (Some(e), Some(a)) => e == a,
                (Some(_), None) => false,
            };
            if should_stop {
                *active = None;
                self.stops.fetch_add(1, Ordering::SeqCst);
            }
            Ok(())
        }
    }

    #[tokio::test]
    async fn scan_controller_generation_guards_overlapping_scans() {
        let ctrl = ScanController::new();
        let driver = MockScanDriver::default();
        let (tx1, _rx1) = mpsc::channel(4);
        let (tx2, _rx2) = mpsc::channel(4);

        let g1 = ctrl.start_scan(&driver, tx1).await.unwrap();
        let g2 = ctrl.start_scan(&driver, tx2).await.unwrap();
        assert!(!ctrl.is_current(g1));
        assert!(ctrl.is_current(g2));

        // Delayed cleanup from scan 1 must NOT stop scan 2.
        assert!(!ctrl.stop_scan_if_current(&driver, g1).await.unwrap());
        assert_eq!(*driver.active_gen.lock().unwrap(), Some(g2));
        assert_eq!(driver.stops.load(Ordering::SeqCst), 0);

        // Explicit force_stop_scan invalidates scan 2 so subsequent stop_scan_if_current is a no-op.
        ctrl.force_stop_scan(&driver).await.unwrap();
        assert_eq!(*driver.active_gen.lock().unwrap(), None);
        assert_eq!(driver.stops.load(Ordering::SeqCst), 1);
        assert!(!ctrl.stop_scan_if_current(&driver, g2).await.unwrap());
        assert_eq!(driver.stops.load(Ordering::SeqCst), 1);
    }

    #[tokio::test]
    async fn write_without_response_fast_path_sends_immediately() {
        let try_calls = AtomicUsize::new(0);
        let fallback_calls = AtomicUsize::new(0);

        let res = execute_write_without_response(
            Duration::from_millis(100),
            || {
                try_calls.fetch_add(1, Ordering::SeqCst);
                async { Ok(WriteNoRspStep::SentImmediately) }
            },
            || {
                fallback_calls.fetch_add(1, Ordering::SeqCst);
                async { Ok(true) }
            },
        )
        .await;

        assert!(res.is_ok());
        assert_eq!(try_calls.load(Ordering::SeqCst), 1);
        assert_eq!(fallback_calls.load(Ordering::SeqCst), 0);
    }

    #[tokio::test]
    async fn write_without_response_waits_for_ready_callback_and_sends() {
        let try_calls = Arc::new(AtomicUsize::new(0));
        let fallback_calls = Arc::new(AtomicUsize::new(0));
        let ready_tx_slot = Arc::new(Mutex::new(None::<oneshot::Sender<Result<(), Joy2Error>>>));

        let try_calls_c = Arc::clone(&try_calls);
        let slot_c = Arc::clone(&ready_tx_slot);
        let fb_c = Arc::clone(&fallback_calls);

        let task = tokio::spawn(async move {
            execute_write_without_response(
                Duration::from_millis(200),
                move || {
                    let n = try_calls_c.fetch_add(1, Ordering::SeqCst);
                    let slot = Arc::clone(&slot_c);
                    async move {
                        if n == 0 {
                            let (tx, rx) = oneshot::channel();
                            *slot.lock().unwrap() = Some(tx);
                            Ok(WriteNoRspStep::WaitReady(rx))
                        } else {
                            Ok(WriteNoRspStep::SentImmediately)
                        }
                    }
                },
                move || {
                    fb_c.fetch_add(1, Ordering::SeqCst);
                    async { Ok(true) }
                },
            )
            .await
        });

        tokio::time::sleep(Duration::from_millis(15)).await;
        ready_tx_slot
            .lock()
            .unwrap()
            .take()
            .expect("ready waiter should be registered")
            .send(Ok(()))
            .unwrap();

        tokio::time::timeout(TEST_TIMEOUT, task)
            .await
            .unwrap()
            .unwrap()
            .expect("ready callback should unblock and send");
        assert_eq!(try_calls.load(Ordering::SeqCst), 2);
        assert_eq!(fallback_calls.load(Ordering::SeqCst), 0);
    }

    #[tokio::test]
    async fn write_without_response_falls_back_best_effort_when_ready_callback_missing_on_connected_link()
     {
        let try_calls = Arc::new(AtomicUsize::new(0));
        let fallback_calls = Arc::new(AtomicUsize::new(0));
        let stale_tx = Arc::new(Mutex::new(None::<oneshot::Sender<Result<(), Joy2Error>>>));

        let try_c = Arc::clone(&try_calls);
        let fb_c = Arc::clone(&fallback_calls);
        let stale_tx_try = Arc::clone(&stale_tx);
        let stale_tx_fb = Arc::clone(&stale_tx);

        let res = execute_write_without_response(
            Duration::from_millis(20),
            move || {
                try_c.fetch_add(1, Ordering::SeqCst);
                let stale_tx = Arc::clone(&stale_tx_try);
                async move {
                    let (tx, rx) = oneshot::channel();
                    // Simulate lost OS callback while keeping the registered waiter alive.
                    *stale_tx.lock().unwrap() = Some(tx);
                    Ok(WriteNoRspStep::WaitReady(rx))
                }
            },
            move || {
                fb_c.fetch_add(1, Ordering::SeqCst);
                let is_closed = stale_tx_fb
                    .lock()
                    .unwrap()
                    .as_ref()
                    .expect("waiter sender must be registered")
                    .is_closed();
                async move {
                    assert!(
                        is_closed,
                        "timed-out ReadyToWrite receiver must be dropped before fallback retain"
                    );
                    Ok(false)
                }
            },
        )
        .await;

        assert!(
            res.is_ok(),
            "best-effort fallback on connected link must succeed, got {res:?}"
        );
        assert_eq!(try_calls.load(Ordering::SeqCst), 1);
        assert_eq!(fallback_calls.load(Ordering::SeqCst), 1);
    }

    #[tokio::test]
    async fn write_without_response_aborts_immediately_on_disconnect_during_wait() {
        let ready_tx_slot = Arc::new(Mutex::new(None::<oneshot::Sender<Result<(), Joy2Error>>>));
        let fallback_calls = Arc::new(AtomicUsize::new(0));
        let slot_c = Arc::clone(&ready_tx_slot);
        let fb_c = Arc::clone(&fallback_calls);

        let task = tokio::spawn(async move {
            execute_write_without_response(
                Duration::from_secs(5),
                move || {
                    let slot = Arc::clone(&slot_c);
                    async move {
                        let (tx, rx) = oneshot::channel();
                        *slot.lock().unwrap() = Some(tx);
                        Ok(WriteNoRspStep::WaitReady(rx))
                    }
                },
                move || {
                    fb_c.fetch_add(1, Ordering::SeqCst);
                    async { Ok(true) }
                },
            )
            .await
        });

        tokio::time::sleep(Duration::from_millis(10)).await;
        ready_tx_slot
            .lock()
            .unwrap()
            .take()
            .unwrap()
            .send(Err(Joy2Error::Disconnected("peer dropped".into())))
            .unwrap();

        let res = tokio::time::timeout(TEST_TIMEOUT, task)
            .await
            .unwrap()
            .unwrap();
        assert!(matches!(res, Err(Joy2Error::Disconnected(_))));
        assert_eq!(fallback_calls.load(Ordering::SeqCst), 0);
    }

    #[tokio::test]
    async fn write_without_response_returns_disconnected_if_link_dropped_before_fallback() {
        let res = execute_write_without_response(
            Duration::from_millis(15),
            || async {
                let (tx, rx) = oneshot::channel();
                std::mem::forget(tx);
                Ok(WriteNoRspStep::WaitReady(rx))
            },
            || async { Err(Joy2Error::Disconnected("link gone".into())) },
        )
        .await;

        assert!(matches!(res, Err(Joy2Error::Disconnected(_))));
    }

    #[tokio::test]
    async fn write_without_response_stress_150_writes_with_intermittent_backpressure_and_missing_callbacks()
     {
        let fallback_count = Arc::new(AtomicUsize::new(0));
        let total_writes = Arc::new(AtomicUsize::new(0));

        for i in 0..150usize {
            let attempt_in_op = Arc::new(AtomicUsize::new(0));
            let attempt_c = Arc::clone(&attempt_in_op);
            let fb_c = Arc::clone(&fallback_count);
            let total_c1 = Arc::clone(&total_writes);
            let total_c2 = Arc::clone(&total_writes);

            let res = execute_write_without_response(
                Duration::from_millis(2),
                move || {
                    let call_idx = attempt_c.fetch_add(1, Ordering::SeqCst);
                    let total_c = Arc::clone(&total_c1);
                    async move {
                        match i % 3 {
                            // Immediate ready
                            0 => {
                                total_c.fetch_add(1, Ordering::SeqCst);
                                Ok(WriteNoRspStep::SentImmediately)
                            }
                            // Backpressure resolved immediately via ReadyToWrite callback
                            1 => {
                                if call_idx == 0 {
                                    let (tx, rx) = oneshot::channel();
                                    let _ = tx.send(Ok(()));
                                    Ok(WriteNoRspStep::WaitReady(rx))
                                } else {
                                    total_c.fetch_add(1, Ordering::SeqCst);
                                    Ok(WriteNoRspStep::SentImmediately)
                                }
                            }
                            // Missing OS callback -> best-effort fallback without wedging
                            _ => {
                                let (tx, rx) = oneshot::channel();
                                tokio::spawn(async move {
                                    tokio::time::sleep(Duration::from_millis(10)).await;
                                    drop(tx);
                                });
                                Ok(WriteNoRspStep::WaitReady(rx))
                            }
                        }
                    }
                },
                move || {
                    fb_c.fetch_add(1, Ordering::SeqCst);
                    total_c2.fetch_add(1, Ordering::SeqCst);
                    async { Ok(false) }
                },
            )
            .await;

            assert!(res.is_ok(), "write #{i} failed unexpectedly: {res:?}");
        }

        assert_eq!(total_writes.load(Ordering::SeqCst), 150);
        assert_eq!(fallback_count.load(Ordering::SeqCst), 50);
    }

    #[tokio::test]
    async fn notification_stream_delivers_buffered_and_runtime_subscribed_packets_and_terminates_on_link_down()
     {
        let (tx, rx) = mpsc::channel(16);
        let (down_tx, down_rx) = watch::channel(false);

        let pre_pkt = NotificationPacket {
            characteristic: INPUT_JOYCON2_L,
            payload: vec![1, 2, 3],
        };
        let runtime_pkt = NotificationPacket {
            characteristic: INPUT_PROCON2_HEADSET,
            payload: vec![4, 5, 6],
        };

        tx.send(pre_pkt.clone()).await.unwrap();
        let mut stream = build_cb_notification_stream(rx, down_rx);

        assert_eq!(
            tokio::time::timeout(TEST_TIMEOUT, stream.next())
                .await
                .unwrap(),
            Some(pre_pkt)
        );

        tx.send(runtime_pkt.clone()).await.unwrap();
        assert_eq!(
            tokio::time::timeout(TEST_TIMEOUT, stream.next())
                .await
                .unwrap(),
            Some(runtime_pkt)
        );

        let next_fut = tokio::spawn(async move { stream.next().await });
        tokio::task::yield_now().await;
        down_tx.send_replace(true);
        assert_eq!(
            tokio::time::timeout(TEST_TIMEOUT, next_fut)
                .await
                .unwrap()
                .unwrap(),
            None
        );
    }

    #[tokio::test]
    async fn notification_stream_returns_empty_immediately_when_already_down() {
        let (_tx, rx) = mpsc::channel(4);
        let (_down_tx, down_rx) = watch::channel(true);
        let mut stream = build_cb_notification_stream(rx, down_rx);
        assert_eq!(
            tokio::time::timeout(TEST_TIMEOUT, stream.next())
                .await
                .unwrap(),
            None
        );
    }

    #[test]
    fn stale_session_id_never_disconnects_newer_session() {
        let (adapter_tx, _adapter_rx) = watch::channel(CbAdapterState::PoweredOn);
        let mut state = QueueState::new(adapter_tx);
        let s1 = state.next_session_id();
        let s2 = state.next_session_id();
        assert_eq!(s1, 1);
        assert_eq!(s2, 2);

        state.next_session_seq = u64::MAX;
        assert_eq!(state.next_session_id(), u64::MAX);
        assert_eq!(state.next_session_id(), 1);
        assert!(state.session_if_matches(Uuid::nil(), s1).is_none());
        assert!(state.session_if_matches_mut(Uuid::nil(), s2).is_none());
    }

    #[test]
    fn cbuuid_string_parsing_handles_16_32_and_128_bit_uuids() {
        assert_eq!(
            cbuuid_string_to_uuid("180F"),
            Some(Uuid::from_u128(0x0000180f_0000_1000_8000_00805f9b34fb))
        );
        assert_eq!(
            cbuuid_string_to_uuid("ABCD1234"),
            Some(Uuid::from_u128(0xabcd1234_0000_1000_8000_00805f9b34fb))
        );
        assert_eq!(
            cbuuid_string_to_uuid("649D4AC9-8EB7-4E6C-AF44-1EA54FE5F005"),
            Some(Uuid::parse_str("649d4ac9-8eb7-4e6c-af44-1ea54fe5f005").unwrap())
        );
        assert_eq!(cbuuid_string_to_uuid("invalid"), None);
    }

    #[test]
    fn corebluetooth_error_and_char_properties_mapping() {
        assert!(matches!(
            map_cb_error_parts("CBErrorDomain", CBError::NotConnected.0, "not connected"),
            Joy2Error::Disconnected(_)
        ));
        assert!(matches!(
            map_cb_error_parts(
                "CBErrorDomain",
                CBError::PeripheralDisconnected.0,
                "peripheral disconnected"
            ),
            Joy2Error::Disconnected(_)
        ));
        assert!(matches!(
            map_cb_error_parts("CBErrorDomain", CBError::ConnectionTimeout.0, "timed out"),
            Joy2Error::Timeout(_)
        ));
        assert!(matches!(
            map_cb_error_parts("CBErrorDomain", CBError::UnknownDevice.0, "unknown device"),
            Joy2Error::DeviceNotFound(_)
        ));
        assert!(matches!(
            map_cb_error_parts("CBATTErrorDomain", 0x0e, "unlikely error"),
            Joy2Error::Transport(ref msg) if msg.contains("ATT error")
        ));
        assert!(matches!(
            map_cb_error_parts("CustomDomain", 1, "Device is unreachable"),
            Joy2Error::Disconnected(_)
        ));
        assert!(matches!(
            map_cb_error_parts("CustomDomain", 1, "other failure"),
            Joy2Error::Transport(_)
        ));

        let cb_flags = CBCharacteristicProperties::Broadcast
            | CBCharacteristicProperties::Read
            | CBCharacteristicProperties::WriteWithoutResponse
            | CBCharacteristicProperties::Write
            | CBCharacteristicProperties::Notify
            | CBCharacteristicProperties::Indicate
            | CBCharacteristicProperties::AuthenticatedSignedWrites
            | CBCharacteristicProperties::ExtendedProperties;
        let mapped = map_cb_char_props(cb_flags);
        assert_eq!(
            mapped,
            CharProperties::BROADCAST
                | CharProperties::READ
                | CharProperties::WRITE_WITHOUT_RESPONSE
                | CharProperties::WRITE
                | CharProperties::NOTIFY
                | CharProperties::INDICATE
                | CharProperties::AUTHENTICATED_SIGNED_WRITES
                | CharProperties::EXTENDED_PROPERTIES
        );
    }
}
