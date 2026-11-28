//! Tier 1 (`btleplug`) BLE transport implementation for macOS, Windows, and Linux.

use crate::error::Joy2Error;
use crate::transport::{
    BleConnection, BleScanner, CharProperties, CharacteristicInfo, DeviceId, DiscoveredDevice,
    DiscoveryStream, GattProfile, NotificationPacket, NotificationStream, ScanFilter, ServiceInfo,
    Transport, WriteMode,
};
use async_trait::async_trait;
use btleplug::api::{
    Central, CentralEvent, CentralState, CharPropFlags, Characteristic as BtleCharacteristic,
    Manager as _, Peripheral as _, ScanFilter as BtleScanFilter, WriteType,
};
use btleplug::platform::{Adapter, Manager, Peripheral, PeripheralId};
use futures::{Stream, StreamExt};
use joy2_protocol::{AdvertisementInfo, DeviceKind, classify_advertisement};
use std::collections::HashMap;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;
use tokio::sync::oneshot;
use tracing::{debug, trace, warn};
use uuid::Uuid;

const CONNECT_TIMEOUT: Duration = Duration::from_secs(10);
const DISCOVER_SERVICES_TIMEOUT: Duration = Duration::from_secs(10);
const SUBSCRIBE_TIMEOUT: Duration = Duration::from_secs(5);
const NOTIFICATIONS_TIMEOUT: Duration = Duration::from_secs(5);
const WRITE_TIMEOUT: Duration = Duration::from_secs(3);
const IS_CONNECTED_TIMEOUT: Duration = Duration::from_secs(2);
const DISCONNECT_TIMEOUT: Duration = Duration::from_secs(5);

/// Cross-platform BLE transport backed by [`btleplug`].
#[derive(Debug, Default, Clone)]
pub struct BtleplugTransport;

impl BtleplugTransport {
    /// Creates a new [`BtleplugTransport`].
    #[must_use]
    pub fn new() -> Self {
        Self
    }
}

#[async_trait]
impl Transport for BtleplugTransport {
    type Scanner = BtleplugScanner;

    async fn scanner(&self) -> Result<Self::Scanner, Joy2Error> {
        let manager = Manager::new().await.map_err(map_btleplug_err)?;
        let adapters = manager.adapters().await.map_err(map_btleplug_err)?;
        let adapter = adapters
            .into_iter()
            .next()
            .ok_or(Joy2Error::AdapterUnavailable)?;

        if let Ok(CentralState::PoweredOff) = adapter.adapter_state().await {
            return Err(Joy2Error::AdapterUnavailable);
        }

        Ok(BtleplugScanner {
            adapter,
            peripherals: Arc::new(Mutex::new(HashMap::new())),
            scan_ctrl: ScanController::new(),
        })
    }
}

/// BLE scanner backed by a `btleplug` [`Adapter`].
#[derive(Clone)]
pub struct BtleplugScanner {
    adapter: Adapter,
    peripherals: Arc<Mutex<HashMap<String, Peripheral>>>,
    scan_ctrl: ScanController,
}

#[async_trait]
trait ScanAdapter: Clone + Send + Sync + 'static {
    async fn start_scan(&self) -> Result<(), Joy2Error>;
    async fn stop_scan(&self) -> Result<(), Joy2Error>;
}

#[async_trait]
impl ScanAdapter for Adapter {
    async fn start_scan(&self) -> Result<(), Joy2Error> {
        // Scan without OS-level service UUID filters so controllers that advertise
        // only manufacturer data (e.g. Company ID 0x0553) are reliably captured.
        Central::start_scan(self, BtleScanFilter::default())
            .await
            .map_err(map_btleplug_err)
    }

    async fn stop_scan(&self) -> Result<(), Joy2Error> {
        Central::stop_scan(self).await.map_err(map_btleplug_err)
    }
}

/// Coordinates `start_scan` / `stop_scan` transitions across overlapping scan lifetimes.
///
/// Prevents a dropped or timed-out `discover_stream` background task from calling
/// `stop_scan()` after a newer scan has already started on the same BLE adapter.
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

    async fn start_scan<A: ScanAdapter>(&self, adapter: &A) -> Result<u64, Joy2Error> {
        let _guard = self.op_lock.lock().await;
        let scan_gen = self.begin_scan();
        adapter.start_scan().await?;
        Ok(scan_gen)
    }

    async fn stop_scan_if_current<A: ScanAdapter>(
        &self,
        adapter: &A,
        expected_gen: u64,
    ) -> Result<bool, Joy2Error> {
        let _guard = self.op_lock.lock().await;
        if self.try_claim_stop(expected_gen) {
            adapter.stop_scan().await?;
            Ok(true)
        } else {
            Ok(false)
        }
    }

    async fn force_stop_scan<A: ScanAdapter>(&self, adapter: &A) -> Result<(), Joy2Error> {
        let _guard = self.op_lock.lock().await;
        self.invalidate();
        adapter.stop_scan().await
    }
}

#[async_trait]
trait ScanEventProcessor: Send + 'static {
    type Event: Send + 'static;

    async fn process_event(&mut self, event: Self::Event) -> Option<DiscoveredDevice>;
}

struct BtleplugEventProcessor {
    adapter: Adapter,
    filter: ScanFilter,
    peripherals: Arc<Mutex<HashMap<String, Peripheral>>>,
    emitted: HashMap<String, DeviceKind>,
}

#[async_trait]
impl ScanEventProcessor for BtleplugEventProcessor {
    type Event = CentralEvent;

    async fn process_event(&mut self, event: Self::Event) -> Option<DiscoveredDevice> {
        let periph_id = match event {
            CentralEvent::DeviceDiscovered(id)
            | CentralEvent::DeviceUpdated(id)
            | CentralEvent::ManufacturerDataAdvertisement { id, .. }
            | CentralEvent::ServicesAdvertisement { id, .. }
            | CentralEvent::RssiUpdate { id, .. } => id,
            CentralEvent::DeviceDisconnected(id) => {
                let id_str = id.to_string();
                evict_cached_peripheral(&self.peripherals, &id_str);
                self.emitted.remove(&id_str);
                debug!(id = %id_str, "evicted disconnected peripheral from cache");
                return None;
            }
            _ => return None,
        };
        let peripheral = self.adapter.peripheral(&periph_id).await.ok()?;
        let (id_str, dev) = inspect_peripheral(&peripheral, &self.filter).await.ok()??;
        let should_emit = match self.emitted.get(&id_str) {
            None => true,
            Some(&prev) => prev == DeviceKind::Unknown && dev.kind != DeviceKind::Unknown,
        };
        if !should_emit {
            return None;
        }
        self.emitted.insert(id_str.clone(), dev.kind);
        {
            let mut cache = self.peripherals.lock().expect("peripherals mutex poisoned");
            cache.insert(id_str, peripheral);
        }
        Some(dev)
    }
}

async fn run_guarded_discover_window<A: ScanAdapter>(
    adapter: &A,
    scan_ctrl: &ScanController,
    timeout: Duration,
) -> Result<(), Joy2Error> {
    let scan_gen = scan_ctrl.start_scan(adapter).await?;

    tokio::time::sleep(timeout).await;

    if let Err(err) = scan_ctrl.stop_scan_if_current(adapter, scan_gen).await {
        debug!("btleplug stop_scan returned non-fatal error: {err}");
    }
    Ok(())
}

async fn start_guarded_discovery_stream<A, S, P>(
    adapter: A,
    scan_ctrl: ScanController,
    mut events: S,
    timeout: Duration,
    mut processor: P,
) -> Result<DiscoveryStream, Joy2Error>
where
    A: ScanAdapter,
    S: Stream<Item = P::Event> + Unpin + Send + 'static,
    P: ScanEventProcessor,
{
    let scan_gen = scan_ctrl.start_scan(&adapter).await?;

    let (tx, rx) = tokio::sync::mpsc::channel::<DiscoveredDevice>(64);
    let deadline = tokio::time::Instant::now() + timeout;

    tokio::spawn(async move {
        loop {
            if tx.is_closed() || !scan_ctrl.is_current(scan_gen) {
                break;
            }
            tokio::select! {
                biased;
                () = tx.closed() => break,
                () = tokio::time::sleep_until(deadline) => break,
                maybe_ev = events.next() => {
                    if !scan_ctrl.is_current(scan_gen) {
                        break;
                    }
                    let Some(ev) = maybe_ev else {
                        break;
                    };
                    if let Some(dev) = processor.process_event(ev).await {
                        if !scan_ctrl.is_current(scan_gen) {
                            break;
                        }
                        if tx.send(dev).await.is_err() {
                            break;
                        }
                    }
                }
            }
        }
        if let Err(err) = scan_ctrl.stop_scan_if_current(&adapter, scan_gen).await {
            debug!("btleplug stop_scan returned non-fatal error: {err}");
        }
        drop(processor);
    });

    Ok(Box::pin(futures::stream::unfold(rx, |mut rx| async move {
        rx.recv().await.map(|dev| (dev, rx))
    })))
}

async fn inspect_peripheral(
    peripheral: &Peripheral,
    filter: &ScanFilter,
) -> Result<Option<(String, DiscoveredDevice)>, Joy2Error> {
    let id_str = peripheral.id().to_string();
    let props = peripheral
        .properties()
        .await
        .map_err(map_btleplug_err)?
        .unwrap_or_default();

    let local_name = props.local_name.or(props.advertisement_name);
    let mut mfg_data: Vec<(u16, Vec<u8>)> = props.manufacturer_data.into_iter().collect();
    mfg_data.sort_by_key(|(company_id, _)| *company_id);

    let adv = AdvertisementInfo {
        local_name,
        rssi: props.rssi,
        manufacturer_data: mfg_data,
        service_uuids: props.services,
    };

    let classified = classify_advertisement(&adv);
    trace!(id = %id_str, ?classified, name = ?adv.local_name, "scanned BLE peripheral");

    Ok(filter.matches_advertisement(&adv, classified).map(|kind| {
        (
            id_str.clone(),
            DiscoveredDevice {
                id: DeviceId(id_str),
                kind,
                advertisement: adv,
            },
        )
    }))
}

#[async_trait]
impl BleScanner for BtleplugScanner {
    async fn discover(
        &mut self,
        filter: ScanFilter,
        timeout: Duration,
    ) -> Result<Vec<DiscoveredDevice>, Joy2Error> {
        if let Ok(CentralState::PoweredOff) = self.adapter.adapter_state().await {
            return Err(Joy2Error::AdapterUnavailable);
        }

        run_guarded_discover_window(&self.adapter, &self.scan_ctrl, timeout).await?;

        let found = self.adapter.peripherals().await.map_err(map_btleplug_err)?;
        let mut discovered = Vec::new();
        let mut cache_updates = Vec::new();

        for peripheral in found {
            if let Some((id_str, dev)) = inspect_peripheral(&peripheral, &filter).await? {
                cache_updates.push((id_str, peripheral));
                discovered.push(dev);
            }
        }

        {
            let mut cache = self.peripherals.lock().expect("peripherals mutex poisoned");
            for (id, peripheral) in cache_updates {
                cache.insert(id, peripheral);
            }
        }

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
        if let Ok(CentralState::PoweredOff) = self.adapter.adapter_state().await {
            return Err(Joy2Error::AdapterUnavailable);
        }

        // Subscribe to CentralEvent stream before starting scan so initial packets are not missed.
        let events = self.adapter.events().await.map_err(map_btleplug_err)?;
        let processor = BtleplugEventProcessor {
            adapter: self.adapter.clone(),
            filter,
            peripherals: Arc::clone(&self.peripherals),
            emitted: HashMap::new(),
        };
        start_guarded_discovery_stream(
            self.adapter.clone(),
            self.scan_ctrl.clone(),
            events,
            timeout,
            processor,
        )
        .await
    }

    async fn stop_scan(&mut self) -> Result<(), Joy2Error> {
        if let Err(err) = self.scan_ctrl.force_stop_scan(&self.adapter).await {
            debug!("btleplug stop_scan returned non-fatal error: {err}");
        }
        Ok(())
    }

    async fn connect(&self, id: &DeviceId) -> Result<Box<dyn BleConnection>, Joy2Error> {
        let peripheral = resolve_peripheral(
            &self.peripherals,
            id.as_str(),
            |p| p.id(),
            |p| p.id().to_string(),
            |pid| {
                let adapter = self.adapter.clone();
                async move { adapter.peripheral(&pid).await }
            },
            || async { self.adapter.peripherals().await.map_err(map_btleplug_err) },
        )
        .await?;

        connect_or_evict(&self.peripherals, id.as_str(), || async {
            peripheral
                .connect_with_timeout(CONNECT_TIMEOUT)
                .await
                .map_err(map_btleplug_err)
        })
        .await?;

        Ok(Box::new(BtleplugConnection {
            adapter: self.adapter.clone(),
            peripheral,
            peripherals: Arc::clone(&self.peripherals),
            characteristics: HashMap::new(),
        }))
    }
}

/// Active GATT connection wrapping a `btleplug` [`Peripheral`].
pub struct BtleplugConnection {
    adapter: Adapter,
    peripheral: Peripheral,
    peripherals: Arc<Mutex<HashMap<String, Peripheral>>>,
    characteristics: HashMap<Uuid, BtleCharacteristic>,
}

#[async_trait]
impl BleConnection for BtleplugConnection {
    async fn discover_gatt(&mut self) -> Result<GattProfile, Joy2Error> {
        self.peripheral
            .discover_services_with_timeout(DISCOVER_SERVICES_TIMEOUT)
            .await
            .map_err(|err| Joy2Error::HandshakeFailed(err.to_string()))?;

        self.characteristics.clear();
        let mut services = Vec::new();

        for svc in self.peripheral.services() {
            let mut chars = Vec::with_capacity(svc.characteristics.len());
            for ch in svc.characteristics {
                let props = map_char_props(ch.properties);
                chars.push(CharacteristicInfo {
                    uuid: ch.uuid,
                    service_uuid: ch.service_uuid,
                    properties: props,
                });
                self.characteristics.insert(ch.uuid, ch);
            }
            services.push(ServiceInfo {
                uuid: svc.uuid,
                primary: svc.primary,
                characteristics: chars,
            });
        }

        Ok(GattProfile { services })
    }

    async fn subscribe(&mut self, char_uuid: Uuid) -> Result<(), Joy2Error> {
        let ch = self.characteristics.get(&char_uuid).ok_or_else(|| {
            Joy2Error::HandshakeFailed(format!(
                "characteristic {char_uuid} not found (call discover_gatt first)"
            ))
        })?;
        match tokio::time::timeout(SUBSCRIBE_TIMEOUT, self.peripheral.subscribe(ch)).await {
            Ok(Ok(())) => Ok(()),
            Ok(Err(err)) => {
                let raw = err.to_string();
                let mapped = map_btleplug_err(err);
                if matches!(mapped, Joy2Error::Disconnected(_)) {
                    evict_cached_peripheral(&self.peripherals, &self.peripheral.id().to_string());
                    Err(mapped)
                } else {
                    Err(Joy2Error::HandshakeFailed(format!(
                        "subscribe {char_uuid}: {raw}"
                    )))
                }
            }
            Err(_) => {
                let id = self.peripheral.id().to_string();
                evict_cached_peripheral(&self.peripherals, &id);
                warn!(
                    id = %id,
                    char = %char_uuid,
                    timeout = ?SUBSCRIBE_TIMEOUT,
                    "GATT subscribe timed out; evicted cached peripheral"
                );
                Err(Joy2Error::Timeout(format!(
                    "subscribe {char_uuid} timed out after {SUBSCRIBE_TIMEOUT:?}"
                )))
            }
        }
    }

    async fn notifications(&mut self) -> Result<NotificationStream, Joy2Error> {
        // Subscribe to adapter events before checking connection state so a disconnect
        // racing with setup is not missed.
        let events = tokio::time::timeout(NOTIFICATIONS_TIMEOUT, self.adapter.events())
            .await
            .map_err(|_| {
                Joy2Error::Timeout(format!(
                    "adapter events subscription timed out after {NOTIFICATIONS_TIMEOUT:?}"
                ))
            })?
            .map_err(map_btleplug_err)?;
        let notif_stream = match tokio::time::timeout(
            NOTIFICATIONS_TIMEOUT,
            self.peripheral.notifications(),
        )
        .await
        {
            Ok(res) => res.map_err(map_btleplug_err)?,
            Err(_) => {
                let id = self.peripheral.id().to_string();
                evict_cached_peripheral(&self.peripherals, &id);
                warn!(
                    id = %id,
                    timeout = ?NOTIFICATIONS_TIMEOUT,
                    "notifications() timed out; evicted cached peripheral"
                );
                return Err(Joy2Error::Timeout(format!(
                    "peripheral notifications timed out after {NOTIFICATIONS_TIMEOUT:?}"
                )));
            }
        };

        let is_connected = match tokio::time::timeout(
            IS_CONNECTED_TIMEOUT,
            self.peripheral.is_connected(),
        )
        .await
        {
            Ok(res) => res.map_err(map_btleplug_err),
            Err(_) => Err(Joy2Error::Timeout(format!(
                "is_connected timed out after {IS_CONNECTED_TIMEOUT:?}"
            ))),
        };
        let adapter_state =
            match tokio::time::timeout(IS_CONNECTED_TIMEOUT, self.adapter.adapter_state()).await {
                Ok(res) => res.map_err(map_btleplug_err),
                Err(_) => Err(Joy2Error::Timeout(format!(
                    "adapter_state timed out after {IS_CONNECTED_TIMEOUT:?}"
                ))),
            };

        let mapped_notifs = notif_stream.map(|notif| NotificationPacket {
            characteristic: notif.uuid,
            payload: notif.value,
        });
        let link_events = events.map(map_central_event);
        let peripherals = Arc::clone(&self.peripherals);
        let evicted_id = self.peripheral.id().to_string();

        Ok(build_notification_stream(
            is_connected,
            adapter_state,
            self.peripheral.id(),
            mapped_notifs,
            link_events,
            move || {
                evict_cached_peripheral(&peripherals, &evicted_id);
            },
        ))
    }

    async fn write(
        &mut self,
        char_uuid: Uuid,
        data: &[u8],
        mode: WriteMode,
    ) -> Result<(), Joy2Error> {
        let ch = self.characteristics.get(&char_uuid).ok_or_else(|| {
            Joy2Error::HandshakeFailed(format!(
                "characteristic {char_uuid} not found (call discover_gatt first)"
            ))
        })?;
        let write_type = match mode {
            WriteMode::WithResponse => WriteType::WithResponse,
            WriteMode::WithoutResponse => WriteType::WithoutResponse,
        };
        let id = self.peripheral.id().to_string();
        write_with_timeout_and_evict(
            &self.peripherals,
            &id,
            char_uuid,
            mode,
            WRITE_TIMEOUT,
            IS_CONNECTED_TIMEOUT,
            || self.peripheral.write(ch, data, write_type),
            || self.peripheral.is_connected(),
        )
        .await
    }

    async fn is_connected(&self) -> Result<bool, Joy2Error> {
        match tokio::time::timeout(IS_CONNECTED_TIMEOUT, self.peripheral.is_connected()).await {
            Ok(res) => res.map_err(map_btleplug_err),
            Err(_) => Err(Joy2Error::Timeout(format!(
                "is_connected timed out after {IS_CONNECTED_TIMEOUT:?}"
            ))),
        }
    }

    async fn disconnect(&mut self) -> Result<(), Joy2Error> {
        let id = self.peripheral.id().to_string();
        let peripheral = &self.peripheral;
        disconnect_with_timeout_and_evict(&self.peripherals, &id, DISCONNECT_TIMEOUT, || async {
            peripheral.disconnect().await.map_err(map_btleplug_err)
        })
        .await
    }
}

fn evict_cached_peripheral<P>(cache: &Mutex<HashMap<String, P>>, id: &str) -> bool {
    cache
        .lock()
        .expect("peripherals mutex poisoned")
        .remove(id)
        .is_some()
}

async fn resolve_peripheral<P, K, E, LookupFut, LookupFn, ListFut, ListFn>(
    cache: &Mutex<HashMap<String, P>>,
    id: &str,
    key_of: impl Fn(&P) -> K,
    id_string_of: impl Fn(&P) -> String,
    mut lookup_by_key: LookupFn,
    list_all: ListFn,
) -> Result<P, Joy2Error>
where
    P: Clone,
    LookupFn: FnMut(K) -> LookupFut,
    LookupFut: Future<Output = Result<P, E>>,
    ListFn: FnOnce() -> ListFut,
    ListFut: Future<Output = Result<Vec<P>, Joy2Error>>,
{
    let cached_key = {
        let guard = cache.lock().expect("peripherals mutex poisoned");
        guard.get(id).map(&key_of)
    };

    if let Some(key) = cached_key {
        match lookup_by_key(key).await {
            Ok(fresh) => {
                let mut guard = cache.lock().expect("peripherals mutex poisoned");
                guard.insert(id.to_owned(), fresh.clone());
                return Ok(fresh);
            }
            Err(_) => {
                evict_cached_peripheral(cache, id);
            }
        }
    }

    let all = list_all().await?;
    if let Some(found) = all.into_iter().find(|p| id_string_of(p) == id) {
        let mut guard = cache.lock().expect("peripherals mutex poisoned");
        guard.insert(id.to_owned(), found.clone());
        return Ok(found);
    }

    Err(Joy2Error::DeviceNotFound(id.to_owned()))
}

async fn connect_or_evict<P, F, Fut>(
    cache: &Mutex<HashMap<String, P>>,
    id: &str,
    connect_op: F,
) -> Result<(), Joy2Error>
where
    F: FnOnce() -> Fut,
    Fut: Future<Output = Result<(), Joy2Error>>,
{
    let res = connect_op().await;
    if res.is_err() {
        evict_cached_peripheral(cache, id);
    }
    res
}

async fn disconnect_and_evict<P, F, Fut>(
    cache: &Mutex<HashMap<String, P>>,
    id: &str,
    disconnect_op: F,
) -> Result<(), Joy2Error>
where
    F: FnOnce() -> Fut,
    Fut: Future<Output = Result<(), Joy2Error>>,
{
    let res = disconnect_op().await;
    evict_cached_peripheral(cache, id);
    res
}

#[allow(clippy::too_many_arguments)]
async fn write_with_timeout_and_evict<P, WriteFut, IsConnFut>(
    cache: &Mutex<HashMap<String, P>>,
    id: &str,
    char_uuid: Uuid,
    mode: WriteMode,
    write_timeout: Duration,
    is_connected_timeout: Duration,
    write_op: impl FnOnce() -> WriteFut,
    is_connected_op: impl FnOnce() -> IsConnFut,
) -> Result<(), Joy2Error>
where
    WriteFut: Future<Output = Result<(), btleplug::Error>>,
    IsConnFut: Future<Output = Result<bool, btleplug::Error>>,
{
    match tokio::time::timeout(write_timeout, write_op()).await {
        Ok(Ok(())) => Ok(()),
        Err(_) => {
            evict_cached_peripheral(cache, id);
            warn!(
                id = %id,
                char = %char_uuid,
                ?mode,
                timeout = ?write_timeout,
                "GATT write timed out; evicted cached peripheral"
            );
            let err = match mode {
                WriteMode::WithoutResponse => Joy2Error::Disconnected(format!(
                    "GATT write-without-response to {char_uuid} timed out after {write_timeout:?} (TX queue stalled)"
                )),
                WriteMode::WithResponse => Joy2Error::Timeout(format!(
                    "GATT write-with-response to {char_uuid} timed out after {write_timeout:?}"
                )),
            };
            Err(err)
        }
        Ok(Err(err)) => {
            let raw_msg = err.to_string();
            let mapped = map_btleplug_err(err);
            let result_err = if matches!(mapped, Joy2Error::Disconnected(_)) {
                mapped
            } else {
                match tokio::time::timeout(is_connected_timeout, is_connected_op()).await {
                    Ok(Ok(false)) => Joy2Error::Disconnected(raw_msg),
                    Err(_) => Joy2Error::Disconnected(format!(
                        "{raw_msg} (is_connected timed out after {is_connected_timeout:?})"
                    )),
                    Ok(Err(conn_err)) => {
                        let conn_mapped = map_btleplug_err(conn_err);
                        if matches!(conn_mapped, Joy2Error::Disconnected(_)) {
                            conn_mapped
                        } else {
                            mapped
                        }
                    }
                    Ok(Ok(true)) => mapped,
                }
            };
            if matches!(result_err, Joy2Error::Disconnected(_)) {
                evict_cached_peripheral(cache, id);
            }
            Err(result_err)
        }
    }
}

async fn disconnect_with_timeout_and_evict<P, F, Fut>(
    cache: &Mutex<HashMap<String, P>>,
    id: &str,
    timeout: Duration,
    disconnect_op: F,
) -> Result<(), Joy2Error>
where
    F: FnOnce() -> Fut,
    Fut: Future<Output = Result<(), Joy2Error>>,
{
    disconnect_and_evict(cache, id, || async {
        match tokio::time::timeout(timeout, disconnect_op()).await {
            Ok(res) => res,
            Err(_) => {
                warn!(id = %id, ?timeout, "GATT disconnect timed out; evicting cached peripheral");
                Err(Joy2Error::Timeout(format!(
                    "disconnect {id} timed out after {timeout:?}"
                )))
            }
        }
    })
    .await
}

fn map_char_props(flags: CharPropFlags) -> CharProperties {
    let mut out = CharProperties::empty();
    if flags.contains(CharPropFlags::BROADCAST) {
        out |= CharProperties::BROADCAST;
    }
    if flags.contains(CharPropFlags::READ) {
        out |= CharProperties::READ;
    }
    if flags.contains(CharPropFlags::WRITE_WITHOUT_RESPONSE) {
        out |= CharProperties::WRITE_WITHOUT_RESPONSE;
    }
    if flags.contains(CharPropFlags::WRITE) {
        out |= CharProperties::WRITE;
    }
    if flags.contains(CharPropFlags::NOTIFY) {
        out |= CharProperties::NOTIFY;
    }
    if flags.contains(CharPropFlags::INDICATE) {
        out |= CharProperties::INDICATE;
    }
    if flags.contains(CharPropFlags::AUTHENTICATED_SIGNED_WRITES) {
        out |= CharProperties::AUTHENTICATED_SIGNED_WRITES;
    }
    if flags.contains(CharPropFlags::EXTENDED_PROPERTIES) {
        out |= CharProperties::EXTENDED_PROPERTIES;
    }
    out
}

fn is_disconnect_error_message(msg: &str) -> bool {
    let lower = msg.to_ascii_lowercase();
    [
        "not connected",
        "disconnected",
        "peripheral no longer available",
        "peripheral not found",
        "unreachable",
        "object has been closed",
        "unknownobject",
        "no such object",
    ]
    .iter()
    .any(|needle| lower.contains(needle))
}

fn map_btleplug_err(err: btleplug::Error) -> Joy2Error {
    match err {
        btleplug::Error::PermissionDenied => Joy2Error::PermissionDenied,
        btleplug::Error::NoAdapterAvailable => Joy2Error::AdapterUnavailable,
        btleplug::Error::DeviceNotFound => Joy2Error::DeviceNotFound("unknown".into()),
        btleplug::Error::NotConnected => Joy2Error::Disconnected("not connected".into()),
        btleplug::Error::RuntimeError(msg) => {
            if is_disconnect_error_message(&msg) {
                Joy2Error::Disconnected(msg)
            } else {
                Joy2Error::Transport(format!("Runtime Error: {msg}"))
            }
        }
        btleplug::Error::Other(err) => {
            let msg = err.to_string();
            if is_disconnect_error_message(&msg) {
                Joy2Error::Disconnected(msg)
            } else {
                Joy2Error::Transport(msg)
            }
        }
        other => Joy2Error::Transport(other.to_string()),
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
enum LinkEvent<Id> {
    DeviceDisconnected(Id),
    AdapterPoweredOff,
    Other,
}

fn map_central_event(event: CentralEvent) -> LinkEvent<PeripheralId> {
    match event {
        CentralEvent::DeviceDisconnected(id) => LinkEvent::DeviceDisconnected(id),
        CentralEvent::StateUpdate(CentralState::PoweredOff) => LinkEvent::AdapterPoweredOff,
        _ => LinkEvent::Other,
    }
}

fn is_link_already_down<E1, E2>(
    is_connected: &Result<bool, E1>,
    adapter_state: &Result<CentralState, E2>,
) -> bool {
    !matches!(is_connected, Ok(true)) || matches!(adapter_state, Ok(CentralState::PoweredOff))
}

fn build_notification_stream<Id, NS, ES, E1, E2, F>(
    is_connected: Result<bool, E1>,
    adapter_state: Result<CentralState, E2>,
    target_id: Id,
    notif_stream: NS,
    link_events: ES,
    on_disconnect: F,
) -> NotificationStream
where
    Id: PartialEq + Send + 'static,
    NS: Stream<Item = NotificationPacket> + Send + 'static,
    ES: Stream<Item = LinkEvent<Id>> + Send + 'static,
    F: FnOnce() + Send + 'static,
{
    if is_link_already_down(&is_connected, &adapter_state) {
        debug!(
            connected = matches!(is_connected, Ok(true)),
            powered_off = matches!(adapter_state, Ok(CentralState::PoweredOff)),
            "BLE link already down before watching notifications; returning empty stream"
        );
        on_disconnect();
        return Box::pin(futures::stream::empty());
    }
    watch_notifications_with_link_events(target_id, notif_stream, link_events, on_disconnect)
}

fn watch_notifications_with_link_events<Id, NS, ES, F>(
    target_id: Id,
    notif_stream: NS,
    link_events: ES,
    on_disconnect: F,
) -> NotificationStream
where
    Id: PartialEq + Send + 'static,
    NS: Stream<Item = NotificationPacket> + Send + 'static,
    ES: Stream<Item = LinkEvent<Id>> + Send + 'static,
    F: FnOnce() + Send + 'static,
{
    let (disconnect_tx, disconnect_rx) = oneshot::channel::<()>();
    let (stop_tx, mut stop_rx) = oneshot::channel::<()>();
    let mut on_disconnect = Some(on_disconnect);

    // Continuously drain adapter events in a lightweight background task so btleplug's
    // 16-slot broadcast::channel in AdapterManager does not lag while the actor is busy
    // (for example, during command-pacing sleeps).
    tokio::spawn(async move {
        tokio::pin!(link_events);
        loop {
            tokio::select! {
                _ = &mut stop_rx => break,
                maybe_ev = link_events.next() => {
                    match maybe_ev {
                        Some(LinkEvent::DeviceDisconnected(id)) if id == target_id => {
                            debug!("BLE peripheral disconnected; terminating notification stream");
                            if let Some(cb) = on_disconnect.take() {
                                cb();
                            }
                            let _ = disconnect_tx.send(());
                            break;
                        }
                        Some(LinkEvent::AdapterPoweredOff) => {
                            debug!("BLE adapter powered off; terminating notification stream");
                            if let Some(cb) = on_disconnect.take() {
                                cb();
                            }
                            let _ = disconnect_tx.send(());
                            break;
                        }
                        Some(LinkEvent::DeviceDisconnected(_) | LinkEvent::Other) => {}
                        None => {
                            debug!("BLE adapter event stream closed; terminating notification stream");
                            if let Some(cb) = on_disconnect.take() {
                                cb();
                            }
                            let _ = disconnect_tx.send(());
                            break;
                        }
                    }
                }
            }
        }
    });

    let notif_stream = Box::pin(notif_stream);
    Box::pin(futures::stream::unfold(
        (notif_stream, disconnect_rx, stop_tx),
        |(mut notif_stream, mut disconnect_rx, stop_tx)| async move {
            tokio::select! {
                _ = &mut disconnect_rx => None,
                maybe_pkt = notif_stream.next() => {
                    maybe_pkt.map(|pkt| (pkt, (notif_stream, disconnect_rx, stop_tx)))
                }
            }
        },
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::pin::Pin;
    use std::sync::atomic::{AtomicBool, AtomicUsize};
    use tokio::sync::{broadcast, mpsc};

    const TEST_TIMEOUT: Duration = Duration::from_secs(1);

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    enum AdapterOp {
        Start,
        Stop,
    }

    #[derive(Debug, Default)]
    struct MockAdapterState {
        scanning: bool,
        ops: Vec<AdapterOp>,
        start_count: usize,
        stop_count: usize,
    }

    #[derive(Clone, Default)]
    struct MockScanAdapter {
        state: Arc<Mutex<MockAdapterState>>,
        in_flight_ops: Arc<AtomicUsize>,
        max_concurrent_ops: Arc<AtomicUsize>,
        yield_on_ops: bool,
        start_notify: Arc<tokio::sync::Notify>,
    }

    impl MockScanAdapter {
        fn new(yield_on_ops: bool) -> Self {
            Self {
                yield_on_ops,
                ..Self::default()
            }
        }

        fn record_enter(&self) {
            let active = self.in_flight_ops.fetch_add(1, Ordering::SeqCst) + 1;
            self.max_concurrent_ops.fetch_max(active, Ordering::SeqCst);
        }

        fn record_exit(&self) {
            self.in_flight_ops.fetch_sub(1, Ordering::SeqCst);
        }

        fn is_scanning(&self) -> bool {
            self.state
                .lock()
                .expect("mock adapter mutex poisoned")
                .scanning
        }

        fn ops(&self) -> Vec<AdapterOp> {
            self.state
                .lock()
                .expect("mock adapter mutex poisoned")
                .ops
                .clone()
        }

        fn start_count(&self) -> usize {
            self.state
                .lock()
                .expect("mock adapter mutex poisoned")
                .start_count
        }

        fn stop_count(&self) -> usize {
            self.state
                .lock()
                .expect("mock adapter mutex poisoned")
                .stop_count
        }

        fn max_concurrent_ops(&self) -> usize {
            self.max_concurrent_ops.load(Ordering::SeqCst)
        }
    }

    #[async_trait]
    impl ScanAdapter for MockScanAdapter {
        async fn start_scan(&self) -> Result<(), Joy2Error> {
            self.record_enter();
            if self.yield_on_ops {
                tokio::task::yield_now().await;
            }
            {
                let mut state = self.state.lock().expect("mock adapter mutex poisoned");
                state.scanning = true;
                state.start_count += 1;
                state.ops.push(AdapterOp::Start);
            }
            self.start_notify.notify_waiters();
            self.record_exit();
            Ok(())
        }

        async fn stop_scan(&self) -> Result<(), Joy2Error> {
            self.record_enter();
            if self.yield_on_ops {
                tokio::task::yield_now().await;
            }
            {
                let mut state = self.state.lock().expect("mock adapter mutex poisoned");
                state.scanning = false;
                state.stop_count += 1;
                state.ops.push(AdapterOp::Stop);
            }
            self.record_exit();
            Ok(())
        }
    }

    struct MockEvent {
        device: Option<DiscoveredDevice>,
        yield_once: bool,
    }

    struct MockEventProcessor {
        entered_tx: Option<tokio::sync::oneshot::Sender<()>>,
        release_rx: Option<tokio::sync::oneshot::Receiver<()>>,
        done_tx: Option<tokio::sync::oneshot::Sender<()>>,
    }

    impl MockEventProcessor {
        fn immediate() -> (Self, tokio::sync::oneshot::Receiver<()>) {
            let (done_tx, done_rx) = tokio::sync::oneshot::channel();
            (
                Self {
                    entered_tx: None,
                    release_rx: None,
                    done_tx: Some(done_tx),
                },
                done_rx,
            )
        }

        fn gated() -> (
            Self,
            tokio::sync::oneshot::Receiver<()>,
            tokio::sync::oneshot::Sender<()>,
            tokio::sync::oneshot::Receiver<()>,
        ) {
            let (entered_tx, entered_rx) = tokio::sync::oneshot::channel();
            let (release_tx, release_rx) = tokio::sync::oneshot::channel();
            let (done_tx, done_rx) = tokio::sync::oneshot::channel();
            (
                Self {
                    entered_tx: Some(entered_tx),
                    release_rx: Some(release_rx),
                    done_tx: Some(done_tx),
                },
                entered_rx,
                release_tx,
                done_rx,
            )
        }
    }

    #[async_trait]
    impl ScanEventProcessor for MockEventProcessor {
        type Event = MockEvent;

        async fn process_event(&mut self, event: Self::Event) -> Option<DiscoveredDevice> {
            if let Some(entered_tx) = self.entered_tx.take() {
                let _ = entered_tx.send(());
            }
            if let Some(release_rx) = self.release_rx.take() {
                let _ = release_rx.await;
            }
            if event.yield_once {
                tokio::task::yield_now().await;
            }
            event.device
        }
    }

    impl Drop for MockEventProcessor {
        fn drop(&mut self) {
            if let Some(done_tx) = self.done_tx.take() {
                let _ = done_tx.send(());
            }
        }
    }

    fn mock_event_stream() -> (
        tokio::sync::mpsc::UnboundedSender<MockEvent>,
        Pin<Box<dyn Stream<Item = MockEvent> + Send>>,
    ) {
        let (tx, rx) = tokio::sync::mpsc::unbounded_channel();
        let stream = Box::pin(futures::stream::unfold(rx, |mut rx| async move {
            rx.recv().await.map(|ev| (ev, rx))
        }));
        (tx, stream)
    }

    fn dummy_device(id: &str) -> DiscoveredDevice {
        DiscoveredDevice {
            id: DeviceId(id.to_owned()),
            kind: DeviceKind::JoyCon2Left,
            advertisement: AdvertisementInfo::default(),
        }
    }

    async fn await_done(done_rx: tokio::sync::oneshot::Receiver<()>) {
        tokio::time::timeout(Duration::from_secs(2), done_rx)
            .await
            .expect("scan task did not finish within timeout")
            .expect("scan task dropped unexpectedly");
    }

    #[test]
    fn scan_controller_generation_semantics() {
        let ctrl = ScanController::new();
        let g1 = ctrl.begin_scan();
        assert_eq!(g1, 1);
        assert!(ctrl.is_current(g1));
        assert!(!ctrl.is_current(g1 + 1));

        let g2 = ctrl.begin_scan();
        assert_eq!(g2, 2);
        assert!(!ctrl.is_current(g1));
        assert!(ctrl.is_current(g2));

        assert!(!ctrl.try_claim_stop(g1));
        assert!(ctrl.try_claim_stop(g2));
        assert!(!ctrl.try_claim_stop(g2));
        assert!(!ctrl.is_current(g2));

        let g3 = ctrl.begin_scan();
        assert!(ctrl.is_current(g3));
        ctrl.invalidate();
        assert!(!ctrl.is_current(g3));
        assert!(!ctrl.try_claim_stop(g3));
    }

    #[tokio::test]
    async fn dropping_stream_1_and_starting_stream_2_never_stops_scan_2() {
        let adapter = MockScanAdapter::new(false);
        let scan_ctrl = ScanController::new();

        let (ev1_tx, ev1_stream) = mock_event_stream();
        let (proc1, entered1_rx, release1_tx, done1_rx) = MockEventProcessor::gated();
        let stream1 = start_guarded_discovery_stream(
            adapter.clone(),
            scan_ctrl.clone(),
            ev1_stream,
            Duration::from_secs(30),
            proc1,
        )
        .await
        .expect("stream1 should start");
        assert!(adapter.is_scanning());

        ev1_tx
            .send(MockEvent {
                device: None,
                yield_once: false,
            })
            .expect("send event1");
        tokio::time::timeout(Duration::from_secs(2), entered1_rx)
            .await
            .expect("task1 should enter process_event")
            .expect("entered1 channel closed");

        // Drop stream #1 while task #1 is still paused mid-loop, then immediately start stream #2.
        drop(stream1);
        let (ev2_tx, ev2_stream) = mock_event_stream();
        let (proc2, done2_rx) = MockEventProcessor::immediate();
        let mut stream2 = start_guarded_discovery_stream(
            adapter.clone(),
            scan_ctrl.clone(),
            ev2_stream,
            Duration::from_secs(30),
            proc2,
        )
        .await
        .expect("stream2 should start");

        // Release task #1 so its delayed exit cleanup runs after scan #2 has already started.
        release1_tx.send(()).expect("release task1");
        await_done(done1_rx).await;

        assert!(adapter.is_scanning());
        assert_eq!(adapter.stop_count(), 0);
        assert_eq!(adapter.ops(), vec![AdapterOp::Start, AdapterOp::Start]);

        let expected = dummy_device("joycon-2");
        ev2_tx
            .send(MockEvent {
                device: Some(expected.clone()),
                yield_once: false,
            })
            .expect("send event2");
        let received = tokio::time::timeout(Duration::from_secs(2), stream2.next())
            .await
            .expect("stream2 should receive device");
        assert_eq!(received, Some(expected));

        drop(stream2);
        await_done(done2_rx).await;
        assert!(!adapter.is_scanning());
        assert_eq!(adapter.stop_count(), 1);
        assert_eq!(
            adapter.ops(),
            vec![AdapterOp::Start, AdapterOp::Start, AdapterOp::Stop]
        );
    }

    #[tokio::test]
    async fn explicit_stop_scan_invalidates_stream_1_delayed_cleanup() {
        let adapter = MockScanAdapter::new(false);
        let scan_ctrl = ScanController::new();

        let (ev1_tx, ev1_stream) = mock_event_stream();
        let (proc1, entered1_rx, release1_tx, done1_rx) = MockEventProcessor::gated();
        let stream1 = start_guarded_discovery_stream(
            adapter.clone(),
            scan_ctrl.clone(),
            ev1_stream,
            Duration::from_secs(30),
            proc1,
        )
        .await
        .expect("stream1 should start");

        ev1_tx
            .send(MockEvent {
                device: None,
                yield_once: false,
            })
            .expect("send event1");
        tokio::time::timeout(Duration::from_secs(2), entered1_rx)
            .await
            .expect("task1 should enter process_event")
            .expect("entered1 channel closed");

        drop(stream1);
        scan_ctrl
            .force_stop_scan(&adapter)
            .await
            .expect("force_stop_scan should succeed");
        assert!(!adapter.is_scanning());
        assert_eq!(adapter.stop_count(), 1);

        let (_ev2_tx, ev2_stream) = mock_event_stream();
        let (proc2, done2_rx) = MockEventProcessor::immediate();
        let stream2 = start_guarded_discovery_stream(
            adapter.clone(),
            scan_ctrl.clone(),
            ev2_stream,
            Duration::from_secs(30),
            proc2,
        )
        .await
        .expect("stream2 should start");
        assert!(adapter.is_scanning());
        assert_eq!(adapter.start_count(), 2);

        // Task #1's delayed cleanup runs after stop_scan() + scan #2 start and must not stop scan #2.
        release1_tx.send(()).expect("release task1");
        await_done(done1_rx).await;

        assert!(adapter.is_scanning());
        assert_eq!(adapter.stop_count(), 1);
        assert_eq!(
            adapter.ops(),
            vec![AdapterOp::Start, AdapterOp::Stop, AdapterOp::Start]
        );

        drop(stream2);
        await_done(done2_rx).await;
        assert!(!adapter.is_scanning());
        assert_eq!(adapter.stop_count(), 2);
    }

    #[tokio::test]
    async fn explicit_stop_scan_prevents_duplicate_stop_before_next_scan() {
        let adapter = MockScanAdapter::new(false);
        let scan_ctrl = ScanController::new();

        let (ev1_tx, ev1_stream) = mock_event_stream();
        let (proc1, entered1_rx, release1_tx, done1_rx) = MockEventProcessor::gated();
        let stream1 = start_guarded_discovery_stream(
            adapter.clone(),
            scan_ctrl.clone(),
            ev1_stream,
            Duration::from_secs(30),
            proc1,
        )
        .await
        .expect("stream1 should start");

        ev1_tx
            .send(MockEvent {
                device: None,
                yield_once: false,
            })
            .expect("send event1");
        tokio::time::timeout(Duration::from_secs(2), entered1_rx)
            .await
            .expect("task1 should enter process_event")
            .expect("entered1 channel closed");

        drop(stream1);
        scan_ctrl
            .force_stop_scan(&adapter)
            .await
            .expect("force_stop_scan should succeed");

        release1_tx.send(()).expect("release task1");
        await_done(done1_rx).await;

        assert!(!adapter.is_scanning());
        assert_eq!(adapter.stop_count(), 1);
        assert_eq!(adapter.ops(), vec![AdapterOp::Start, AdapterOp::Stop]);
    }

    #[tokio::test]
    async fn normal_timeout_calls_stop_scan_once() {
        let adapter = MockScanAdapter::new(false);
        let scan_ctrl = ScanController::new();

        let (_ev_tx, ev_stream) = mock_event_stream();
        let (proc1, done1_rx) = MockEventProcessor::immediate();
        let mut stream1 = start_guarded_discovery_stream(
            adapter.clone(),
            scan_ctrl,
            ev_stream,
            Duration::from_millis(25),
            proc1,
        )
        .await
        .expect("stream1 should start");

        let item = tokio::time::timeout(Duration::from_secs(2), stream1.next())
            .await
            .expect("stream1 should complete on timeout");
        assert!(item.is_none());
        await_done(done1_rx).await;

        assert!(!adapter.is_scanning());
        assert_eq!(adapter.start_count(), 1);
        assert_eq!(adapter.stop_count(), 1);
        assert_eq!(adapter.ops(), vec![AdapterOp::Start, AdapterOp::Stop]);
    }

    #[tokio::test]
    async fn normal_drop_without_newer_scan_calls_stop_scan_once() {
        let adapter = MockScanAdapter::new(false);
        let scan_ctrl = ScanController::new();

        let (_ev_tx, ev_stream) = mock_event_stream();
        let (proc1, done1_rx) = MockEventProcessor::immediate();
        let stream1 = start_guarded_discovery_stream(
            adapter.clone(),
            scan_ctrl,
            ev_stream,
            Duration::from_secs(30),
            proc1,
        )
        .await
        .expect("stream1 should start");
        assert!(adapter.is_scanning());

        drop(stream1);
        await_done(done1_rx).await;

        assert!(!adapter.is_scanning());
        assert_eq!(adapter.start_count(), 1);
        assert_eq!(adapter.stop_count(), 1);
        assert_eq!(adapter.ops(), vec![AdapterOp::Start, AdapterOp::Stop]);
    }

    #[tokio::test]
    async fn discover_window_does_not_stop_superseding_scan() {
        let adapter = MockScanAdapter::new(false);
        let scan_ctrl = ScanController::new();
        let start_notified = adapter.start_notify.notified();

        let adapter_bg = adapter.clone();
        let ctrl_bg = scan_ctrl.clone();
        let discover_task = tokio::spawn(async move {
            run_guarded_discover_window(&adapter_bg, &ctrl_bg, Duration::from_millis(60)).await
        });

        tokio::time::timeout(Duration::from_secs(2), start_notified)
            .await
            .expect("discover window should start scan");

        let (_ev2_tx, ev2_stream) = mock_event_stream();
        let (proc2, done2_rx) = MockEventProcessor::immediate();
        let stream2 = start_guarded_discovery_stream(
            adapter.clone(),
            scan_ctrl,
            ev2_stream,
            Duration::from_secs(30),
            proc2,
        )
        .await
        .expect("stream2 should start");

        discover_task
            .await
            .expect("discover task join")
            .expect("discover window should succeed");

        assert!(adapter.is_scanning());
        assert_eq!(adapter.stop_count(), 0);
        assert_eq!(adapter.ops(), vec![AdapterOp::Start, AdapterOp::Start]);

        drop(stream2);
        await_done(done2_rx).await;
        assert!(!adapter.is_scanning());
        assert_eq!(adapter.stop_count(), 1);
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn rapid_concurrent_start_drop_stop_start_cycles_leave_newest_scan_active() {
        let adapter = MockScanAdapter::new(true);
        let scan_ctrl = ScanController::new();
        let mut prior_txs = Vec::new();
        let mut prior_dones = Vec::new();

        for i in 0..50usize {
            let (ev_tx, ev_stream) = mock_event_stream();
            let (proc_i, done_rx) = MockEventProcessor::immediate();
            let stream = start_guarded_discovery_stream(
                adapter.clone(),
                scan_ctrl.clone(),
                ev_stream,
                Duration::from_secs(30),
                proc_i,
            )
            .await
            .expect("cycle stream should start");

            let _ = ev_tx.send(MockEvent {
                device: (i % 2 == 0).then(|| dummy_device(&format!("dev-{i}"))),
                yield_once: true,
            });
            prior_txs.push(ev_tx);
            prior_dones.push(done_rx);

            drop(stream);
            if i % 2 == 0 {
                scan_ctrl
                    .force_stop_scan(&adapter)
                    .await
                    .expect("force_stop_scan should succeed");
            }
        }

        let (final_ev_tx, final_ev_stream) = mock_event_stream();
        let (final_proc, final_done_rx) = MockEventProcessor::immediate();
        let mut final_stream = start_guarded_discovery_stream(
            adapter.clone(),
            scan_ctrl.clone(),
            final_ev_stream,
            Duration::from_secs(30),
            final_proc,
        )
        .await
        .expect("final stream should start");

        for done_rx in prior_dones {
            await_done(done_rx).await;
        }
        drop(prior_txs);

        assert!(adapter.is_scanning());
        assert!(adapter.max_concurrent_ops() <= 1);

        let expected = dummy_device("newest-joycon");
        final_ev_tx
            .send(MockEvent {
                device: Some(expected.clone()),
                yield_once: false,
            })
            .expect("send final event");
        let received = tokio::time::timeout(Duration::from_secs(2), final_stream.next())
            .await
            .expect("final stream should remain active");
        assert_eq!(received, Some(expected));

        drop(final_stream);
        await_done(final_done_rx).await;
        assert!(!adapter.is_scanning());
    }

    fn unbounded_stream<T: Send + 'static>(
        rx: mpsc::UnboundedReceiver<T>,
    ) -> impl Stream<Item = T> + Send {
        futures::stream::unfold(rx, |mut rx| async move {
            rx.recv().await.map(|item| (item, rx))
        })
    }

    fn test_packet(byte: u8) -> NotificationPacket {
        NotificationPacket {
            characteristic: Uuid::from_u128(0x1234),
            payload: vec![byte],
        }
    }

    #[tokio::test]
    async fn notifications_pass_through_unrelated_link_events() {
        assert_eq!(
            map_central_event(CentralEvent::StateUpdate(CentralState::PoweredOff)),
            LinkEvent::AdapterPoweredOff
        );
        assert_eq!(
            map_central_event(CentralEvent::StateUpdate(CentralState::PoweredOn)),
            LinkEvent::Other
        );
        assert_eq!(
            map_central_event(CentralEvent::StateUpdate(CentralState::Unknown)),
            LinkEvent::Other
        );

        let (notif_tx, notif_rx) = mpsc::unbounded_channel();
        let (event_tx, event_rx) = mpsc::unbounded_channel();

        let mut stream = watch_notifications_with_link_events(
            1u64,
            unbounded_stream(notif_rx),
            unbounded_stream(event_rx),
            || {},
        );

        let pkt1 = test_packet(1);
        let pkt2 = test_packet(2);

        event_tx.send(LinkEvent::Other).unwrap();
        tokio::task::yield_now().await;
        notif_tx.send(pkt1.clone()).unwrap();
        assert_eq!(
            tokio::time::timeout(TEST_TIMEOUT, stream.next())
                .await
                .unwrap(),
            Some(pkt1)
        );

        event_tx.send(LinkEvent::DeviceDisconnected(2)).unwrap();
        tokio::task::yield_now().await;
        notif_tx.send(pkt2.clone()).unwrap();
        assert_eq!(
            tokio::time::timeout(TEST_TIMEOUT, stream.next())
                .await
                .unwrap(),
            Some(pkt2)
        );

        drop(notif_tx);
        assert_eq!(
            tokio::time::timeout(TEST_TIMEOUT, stream.next())
                .await
                .unwrap(),
            None
        );
    }

    #[tokio::test]
    async fn device_disconnected_for_target_terminates_pending_notifications() {
        let (event_tx, event_rx) = mpsc::unbounded_channel();
        let evicted = Arc::new(AtomicBool::new(false));
        let evicted_cb = Arc::clone(&evicted);
        let mut stream = watch_notifications_with_link_events(
            42u64,
            futures::stream::pending::<NotificationPacket>(),
            unbounded_stream(event_rx),
            move || {
                evicted_cb.store(true, Ordering::SeqCst);
            },
        );

        let next_task = tokio::spawn(async move { stream.next().await });
        tokio::task::yield_now().await;

        event_tx.send(LinkEvent::DeviceDisconnected(42)).unwrap();
        let res = tokio::time::timeout(TEST_TIMEOUT, next_task)
            .await
            .expect("stream.next() should wake on target disconnect")
            .unwrap();
        assert_eq!(res, None);
        assert!(evicted.load(Ordering::SeqCst));
    }

    #[tokio::test]
    async fn adapter_powered_off_terminates_pending_notifications() {
        let (event_tx, event_rx) = mpsc::unbounded_channel();
        let mut stream = watch_notifications_with_link_events(
            42u64,
            futures::stream::pending::<NotificationPacket>(),
            unbounded_stream(event_rx),
            || {},
        );

        let next_task = tokio::spawn(async move { stream.next().await });
        tokio::task::yield_now().await;

        event_tx.send(LinkEvent::AdapterPoweredOff).unwrap();
        let res = tokio::time::timeout(TEST_TIMEOUT, next_task)
            .await
            .expect("stream.next() should wake on adapter power-off")
            .unwrap();
        assert_eq!(res, None);
    }

    #[tokio::test]
    async fn closed_link_events_stream_terminates_pending_notifications() {
        let (event_tx, event_rx) = mpsc::unbounded_channel();
        let mut stream = watch_notifications_with_link_events(
            42u64,
            futures::stream::pending::<NotificationPacket>(),
            unbounded_stream(event_rx),
            || {},
        );

        let next_task = tokio::spawn(async move { stream.next().await });
        tokio::task::yield_now().await;

        drop(event_tx);
        let res = tokio::time::timeout(TEST_TIMEOUT, next_task)
            .await
            .expect("stream.next() should wake when link event stream closes")
            .unwrap();
        assert_eq!(res, None);
    }

    #[tokio::test]
    async fn pre_disconnected_check_returns_empty_stream_immediately() {
        let pkt = test_packet(9);

        let down_cases: [(Result<bool, ()>, Result<CentralState, ()>); 3] = [
            (Ok(false), Ok(CentralState::PoweredOn)),
            (Err(()), Ok(CentralState::PoweredOn)),
            (Ok(true), Ok(CentralState::PoweredOff)),
        ];

        for (is_connected, adapter_state) in down_cases {
            let (event_tx, event_rx) = mpsc::unbounded_channel();
            let evicted = Arc::new(AtomicBool::new(false));
            let evicted_cb = Arc::clone(&evicted);
            let mut stream = build_notification_stream(
                is_connected,
                adapter_state,
                1u64,
                futures::stream::iter([pkt.clone()]),
                unbounded_stream(event_rx),
                move || {
                    evicted_cb.store(true, Ordering::SeqCst);
                },
            );
            assert!(evicted.load(Ordering::SeqCst));
            assert!(event_tx.is_closed());
            assert_eq!(
                tokio::time::timeout(TEST_TIMEOUT, stream.next())
                    .await
                    .unwrap(),
                None
            );
        }

        let live_states: [Result<CentralState, ()>; 2] = [Ok(CentralState::Unknown), Err(())];
        for adapter_state in live_states {
            let (event_tx, event_rx) = mpsc::unbounded_channel();
            let evicted = Arc::new(AtomicBool::new(false));
            let evicted_cb = Arc::clone(&evicted);
            let mut stream = build_notification_stream(
                Ok::<bool, ()>(true),
                adapter_state,
                1u64,
                futures::stream::iter([pkt.clone()]),
                unbounded_stream(event_rx),
                move || {
                    evicted_cb.store(true, Ordering::SeqCst);
                },
            );
            assert!(!evicted.load(Ordering::SeqCst));
            assert!(!event_tx.is_closed());
            assert_eq!(
                tokio::time::timeout(TEST_TIMEOUT, stream.next())
                    .await
                    .unwrap(),
                Some(pkt.clone())
            );
            drop(stream);
            tokio::time::timeout(TEST_TIMEOUT, event_tx.closed())
                .await
                .unwrap();
        }
    }

    #[tokio::test]
    async fn dropping_notification_stream_stops_background_watcher_task() {
        let (event_tx, event_rx) = mpsc::unbounded_channel();
        let stream = watch_notifications_with_link_events(
            1u64,
            futures::stream::pending::<NotificationPacket>(),
            unbounded_stream(event_rx),
            || {},
        );

        assert!(!event_tx.is_closed());
        drop(stream);
        tokio::time::timeout(TEST_TIMEOUT, event_tx.closed())
            .await
            .expect("watcher task should exit when NotificationStream is dropped");

        let (notif_tx, notif_rx) = mpsc::unbounded_channel::<NotificationPacket>();
        let (event_tx2, event_rx2) = mpsc::unbounded_channel();
        let mut stream2 = watch_notifications_with_link_events(
            1u64,
            unbounded_stream(notif_rx),
            unbounded_stream(event_rx2),
            || {},
        );

        drop(notif_tx);
        assert_eq!(
            tokio::time::timeout(TEST_TIMEOUT, stream2.next())
                .await
                .unwrap(),
            None
        );
        tokio::time::timeout(TEST_TIMEOUT, event_tx2.closed())
            .await
            .expect("watcher task should exit when notification stream ends naturally");
    }

    #[tokio::test]
    async fn background_watcher_drains_bounded_broadcast_without_lag() {
        let (event_tx, event_rx) = broadcast::channel::<LinkEvent<u64>>(16);
        let event_stream = futures::stream::unfold(event_rx, |mut rx| async move {
            match rx.recv().await {
                Ok(item) => Some((item, rx)),
                Err(broadcast::error::RecvError::Lagged(n)) => {
                    panic!("watcher lagged by {n} events while draining 16-slot broadcast channel")
                }
                Err(broadcast::error::RecvError::Closed) => None,
            }
        });

        let mut stream = watch_notifications_with_link_events(
            7u64,
            futures::stream::pending::<NotificationPacket>(),
            event_stream,
            || {},
        );

        // Send more than the 16-slot buffer before polling NotificationStream at all.
        for _ in 0..32 {
            event_tx.send(LinkEvent::Other).unwrap();
            tokio::task::yield_now().await;
        }
        event_tx.send(LinkEvent::DeviceDisconnected(7)).unwrap();

        let res = tokio::time::timeout(TEST_TIMEOUT, stream.next())
            .await
            .expect("stream should terminate promptly on disconnect after burst of other events");
        assert_eq!(res, None);
    }

    #[derive(Clone, Debug, PartialEq, Eq)]
    struct FakePeripheral {
        id: String,
        generation: u32,
    }

    #[tokio::test]
    async fn disconnect_evicts_cached_peripheral_on_ok_and_error() {
        let cache = Mutex::new(HashMap::from([
            (
                "dev-ok".to_owned(),
                FakePeripheral {
                    id: "dev-ok".to_owned(),
                    generation: 1,
                },
            ),
            (
                "dev-err".to_owned(),
                FakePeripheral {
                    id: "dev-err".to_owned(),
                    generation: 1,
                },
            ),
            (
                "dev-other".to_owned(),
                FakePeripheral {
                    id: "dev-other".to_owned(),
                    generation: 1,
                },
            ),
        ]));

        let ok_res = disconnect_and_evict(&cache, "dev-ok", || async { Ok(()) }).await;
        assert!(ok_res.is_ok());

        let err_res = disconnect_and_evict(&cache, "dev-err", || async {
            Err(Joy2Error::Transport("already disconnected".into()))
        })
        .await;
        assert!(matches!(err_res, Err(Joy2Error::Transport(_))));

        let guard = cache.lock().expect("cache mutex poisoned");
        assert!(!guard.contains_key("dev-ok"));
        assert!(!guard.contains_key("dev-err"));
        assert!(guard.contains_key("dev-other"));
    }

    #[tokio::test]
    async fn resolve_peripheral_replaces_cached_entry_with_fresh_handle() {
        let cache = Mutex::new(HashMap::from([(
            "dev-1".to_owned(),
            FakePeripheral {
                id: "dev-1".to_owned(),
                generation: 1,
            },
        )]));
        let list_called = AtomicBool::new(false);

        let resolved = resolve_peripheral(
            &cache,
            "dev-1",
            |p| p.id.clone(),
            |p| p.id.clone(),
            |key| async move {
                assert_eq!(key, "dev-1");
                Ok::<_, ()>(FakePeripheral {
                    id: "dev-1".to_owned(),
                    generation: 2,
                })
            },
            || {
                list_called.store(true, Ordering::SeqCst);
                async { Ok(Vec::new()) }
            },
        )
        .await
        .expect("fresh peripheral handle should resolve");

        assert_eq!(resolved.generation, 2);
        assert!(!list_called.load(Ordering::SeqCst));
        let guard = cache.lock().expect("cache mutex poisoned");
        assert_eq!(guard.get("dev-1").map(|p| p.generation), Some(2));
    }

    #[tokio::test]
    async fn resolve_peripheral_evicts_stale_entry_when_adapter_drops_it() {
        let cache = Mutex::new(HashMap::from([(
            "dev-1".to_owned(),
            FakePeripheral {
                id: "dev-1".to_owned(),
                generation: 1,
            },
        )]));

        let err = resolve_peripheral(
            &cache,
            "dev-1",
            |p| p.id.clone(),
            |p| p.id.clone(),
            |_| async { Err::<FakePeripheral, _>(()) },
            || async { Ok(Vec::new()) },
        )
        .await
        .expect_err("dropped peripheral should fail with DeviceNotFound");

        assert!(matches!(err, Joy2Error::DeviceNotFound(ref id) if id == "dev-1"));
        assert!(
            !cache
                .lock()
                .expect("cache mutex poisoned")
                .contains_key("dev-1")
        );

        // When adapter.peripheral(&id) fails but adapter.peripherals() has a fresh handle,
        // resolve_peripheral falls back to list_all and caches the fresh handle.
        cache.lock().expect("cache mutex poisoned").insert(
            "dev-1".to_owned(),
            FakePeripheral {
                id: "dev-1".to_owned(),
                generation: 1,
            },
        );
        let resolved = resolve_peripheral(
            &cache,
            "dev-1",
            |p| p.id.clone(),
            |p| p.id.clone(),
            |_| async { Err::<FakePeripheral, _>(()) },
            || async {
                Ok(vec![FakePeripheral {
                    id: "dev-1".to_owned(),
                    generation: 3,
                }])
            },
        )
        .await
        .expect("fallback adapter list should provide fresh handle");

        assert_eq!(resolved.generation, 3);
        assert_eq!(
            cache
                .lock()
                .expect("cache mutex poisoned")
                .get("dev-1")
                .map(|p| p.generation),
            Some(3)
        );
    }

    #[tokio::test]
    async fn connect_or_evict_removes_entry_only_on_failure() {
        let cache = Mutex::new(HashMap::from([
            (
                "dev-keep".to_owned(),
                FakePeripheral {
                    id: "dev-keep".to_owned(),
                    generation: 1,
                },
            ),
            (
                "dev-drop".to_owned(),
                FakePeripheral {
                    id: "dev-drop".to_owned(),
                    generation: 1,
                },
            ),
        ]));

        let ok_res = connect_or_evict(&cache, "dev-keep", || async { Ok(()) }).await;
        assert!(ok_res.is_ok());

        let err_res = connect_or_evict(&cache, "dev-drop", || async {
            Err(Joy2Error::Transport(
                "Peripheral no longer available".into(),
            ))
        })
        .await;
        assert!(matches!(err_res, Err(Joy2Error::Transport(_))));

        let guard = cache.lock().expect("cache mutex poisoned");
        assert!(guard.contains_key("dev-keep"));
        assert!(!guard.contains_key("dev-drop"));
    }

    #[test]
    fn maps_explicit_not_connected_and_backend_disconnect_messages() {
        assert!(matches!(
            map_btleplug_err(btleplug::Error::NotConnected),
            Joy2Error::Disconnected(_)
        ));

        for msg in [
            "Peripheral not found",
            "PERIPHERAL NO LONGER AVAILABLE",
            "org.freedesktop.DBus.Error.UnknownObject: Method \"WriteValue\" with signature \"aya{sv}\" on interface \"org.bluez.GattCharacteristic1\" doesn't exist",
            "No such object '/org/bluez/hci0/dev_AA_BB/service0010/char0011'",
            "The device is unreachable",
            "The object has been closed",
            "Device not connected",
            "Peer Disconnected from host",
        ] {
            assert!(
                matches!(
                    map_btleplug_err(btleplug::Error::RuntimeError(msg.into())),
                    Joy2Error::Disconnected(_)
                ),
                "expected RuntimeError({msg:?}) to map to Disconnected"
            );
            assert!(
                matches!(
                    map_btleplug_err(btleplug::Error::Other(Box::new(std::io::Error::other(msg)))),
                    Joy2Error::Disconnected(_)
                ),
                "expected Other({msg:?}) to map to Disconnected"
            );
        }
    }

    #[test]
    fn preserves_non_disconnect_transport_and_typed_errors() {
        for msg in [
            "Service no longer available",
            "Characteristic not found",
            "Service not found",
            "GATT write failed: invalid length",
            "ATT error 0x0e",
        ] {
            assert!(
                matches!(
                    map_btleplug_err(btleplug::Error::RuntimeError(msg.into())),
                    Joy2Error::Transport(_)
                ),
                "expected RuntimeError({msg:?}) to remain Transport"
            );
            assert!(
                matches!(
                    map_btleplug_err(btleplug::Error::Other(Box::new(std::io::Error::other(msg)))),
                    Joy2Error::Transport(_)
                ),
                "expected Other({msg:?}) to remain Transport"
            );
        }

        assert!(matches!(
            map_btleplug_err(btleplug::Error::NoSuchCharacteristic),
            Joy2Error::Transport(_)
        ));
        assert!(matches!(
            map_btleplug_err(btleplug::Error::TimedOut(Duration::from_secs(5))),
            Joy2Error::Transport(_)
        ));
        assert!(matches!(
            map_btleplug_err(btleplug::Error::PermissionDenied),
            Joy2Error::PermissionDenied
        ));
        assert!(matches!(
            map_btleplug_err(btleplug::Error::NoAdapterAvailable),
            Joy2Error::AdapterUnavailable
        ));
        assert!(matches!(
            map_btleplug_err(btleplug::Error::DeviceNotFound),
            Joy2Error::DeviceNotFound(_)
        ));
    }

    #[tokio::test]
    async fn stalled_write_without_response_times_out_evicts_cache_and_returns_disconnected() {
        let cache = Mutex::new(HashMap::from([(
            "dev-stalled".to_owned(),
            FakePeripheral {
                id: "dev-stalled".to_owned(),
                generation: 1,
            },
        )]));
        let char_uuid = Uuid::from_u128(0x649d4ac9_0000_1000_8000_00805f9b34fb);
        let err = write_with_timeout_and_evict(
            &cache,
            "dev-stalled",
            char_uuid,
            WriteMode::WithoutResponse,
            Duration::from_millis(20),
            Duration::from_millis(20),
            std::future::pending::<Result<(), btleplug::Error>>,
            || async { Ok::<bool, btleplug::Error>(true) },
        )
        .await
        .expect_err("stalled WriteWithoutResponse should fail with Disconnected");

        assert!(
            matches!(err, Joy2Error::Disconnected(ref msg) if msg.contains("TX queue stalled")),
            "expected Disconnected(TX queue stalled), got {err:?}"
        );
        assert!(
            !cache
                .lock()
                .expect("cache mutex poisoned")
                .contains_key("dev-stalled")
        );
    }

    #[tokio::test]
    async fn stalled_write_with_response_times_out_and_evicts_cache() {
        let cache = Mutex::new(HashMap::from([(
            "dev-wresp".to_owned(),
            FakePeripheral {
                id: "dev-wresp".to_owned(),
                generation: 1,
            },
        )]));
        let char_uuid = Uuid::from_u128(0x649d4ac9_0000_1000_8000_00805f9b34fb);
        let err = write_with_timeout_and_evict(
            &cache,
            "dev-wresp",
            char_uuid,
            WriteMode::WithResponse,
            Duration::from_millis(20),
            Duration::from_millis(20),
            std::future::pending::<Result<(), btleplug::Error>>,
            || async { Ok::<bool, btleplug::Error>(true) },
        )
        .await
        .expect_err("stalled WriteWithResponse should fail with Timeout");

        assert!(
            matches!(err, Joy2Error::Timeout(_)),
            "expected Timeout, got {err:?}"
        );
        assert!(
            !cache
                .lock()
                .expect("cache mutex poisoned")
                .contains_key("dev-wresp")
        );
    }

    #[tokio::test]
    async fn stalled_is_connected_after_write_error_evicts_cache_and_returns_disconnected() {
        let cache = Mutex::new(HashMap::from([(
            "dev-isconn".to_owned(),
            FakePeripheral {
                id: "dev-isconn".to_owned(),
                generation: 1,
            },
        )]));
        let char_uuid = Uuid::from_u128(0x649d4ac9_0000_1000_8000_00805f9b34fb);
        let err = write_with_timeout_and_evict(
            &cache,
            "dev-isconn",
            char_uuid,
            WriteMode::WithoutResponse,
            Duration::from_millis(100),
            Duration::from_millis(20),
            || async { Err(btleplug::Error::RuntimeError("backend failure".into())) },
            std::future::pending::<Result<bool, btleplug::Error>>,
        )
        .await
        .expect_err("timed-out is_connected after write error should become Disconnected");

        assert!(
            matches!(err, Joy2Error::Disconnected(_)),
            "expected Disconnected, got {err:?}"
        );
        assert!(
            !cache
                .lock()
                .expect("cache mutex poisoned")
                .contains_key("dev-isconn")
        );
    }

    #[tokio::test]
    async fn stalled_disconnect_times_out_and_still_evicts_cache() {
        let cache = Mutex::new(HashMap::from([(
            "dev-disc-timeout".to_owned(),
            FakePeripheral {
                id: "dev-disc-timeout".to_owned(),
                generation: 1,
            },
        )]));
        let err = disconnect_with_timeout_and_evict(
            &cache,
            "dev-disc-timeout",
            Duration::from_millis(20),
            std::future::pending::<Result<(), Joy2Error>>,
        )
        .await
        .expect_err("stalled disconnect should fail with Timeout");

        assert!(matches!(err, Joy2Error::Timeout(_)));
        assert!(
            !cache
                .lock()
                .expect("cache mutex poisoned")
                .contains_key("dev-disc-timeout")
        );
    }
}
