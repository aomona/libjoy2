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
use btleplug::platform::{Adapter, Manager, Peripheral};
use futures::StreamExt;
use joy2_protocol::{AdvertisementInfo, DeviceKind, classify_advertisement};
use std::collections::HashMap;
use std::sync::{Arc, Mutex};
use std::time::Duration;
use tracing::{debug, trace};
use uuid::Uuid;

const CONNECT_TIMEOUT: Duration = Duration::from_secs(10);
const DISCOVER_SERVICES_TIMEOUT: Duration = Duration::from_secs(10);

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
        })
    }
}

/// BLE scanner backed by a `btleplug` [`Adapter`].
#[derive(Clone)]
pub struct BtleplugScanner {
    adapter: Adapter,
    peripherals: Arc<Mutex<HashMap<String, Peripheral>>>,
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

        // Scan without OS-level service UUID filters so controllers that advertise
        // only manufacturer data (e.g. Company ID 0x0553) are reliably captured.
        self.adapter
            .start_scan(BtleScanFilter::default())
            .await
            .map_err(map_btleplug_err)?;

        tokio::time::sleep(timeout).await;

        let stop_res = self.adapter.stop_scan().await;
        if let Err(err) = stop_res {
            debug!("btleplug stop_scan returned non-fatal error: {err}");
        }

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
        let mut events = self.adapter.events().await.map_err(map_btleplug_err)?;
        self.adapter
            .start_scan(BtleScanFilter::default())
            .await
            .map_err(map_btleplug_err)?;

        let (tx, rx) = tokio::sync::mpsc::channel::<DiscoveredDevice>(64);
        let adapter = self.adapter.clone();
        let peripherals = Arc::clone(&self.peripherals);
        let deadline = tokio::time::Instant::now() + timeout;

        tokio::spawn(async move {
            let mut emitted: HashMap<String, DeviceKind> = HashMap::new();
            loop {
                if tx.is_closed() {
                    break;
                }
                tokio::select! {
                    () = tx.closed() => break,
                    () = tokio::time::sleep_until(deadline) => break,
                    maybe_ev = events.next() => {
                        let Some(ev) = maybe_ev else {
                            break;
                        };
                        let periph_id = match ev {
                            CentralEvent::DeviceDiscovered(id)
                            | CentralEvent::DeviceUpdated(id)
                            | CentralEvent::ManufacturerDataAdvertisement { id, .. }
                            | CentralEvent::ServicesAdvertisement { id, .. }
                            | CentralEvent::RssiUpdate { id, .. } => id,
                            _ => continue,
                        };
                        let Ok(peripheral) = adapter.peripheral(&periph_id).await else {
                            continue;
                        };
                        let Ok(Some((id_str, dev))) = inspect_peripheral(&peripheral, &filter).await else {
                            continue;
                        };
                        let should_emit = match emitted.get(&id_str) {
                            None => true,
                            Some(&prev) => prev == DeviceKind::Unknown && dev.kind != DeviceKind::Unknown,
                        };
                        if should_emit {
                            emitted.insert(id_str.clone(), dev.kind);
                            {
                                let mut cache = peripherals.lock().expect("peripherals mutex poisoned");
                                cache.insert(id_str, peripheral);
                            }
                            if tx.send(dev).await.is_err() {
                                break;
                            }
                        }
                    }
                }
            }
            let _ = adapter.stop_scan().await;
        });

        Ok(Box::pin(futures::stream::unfold(rx, |mut rx| async move {
            rx.recv().await.map(|dev| (dev, rx))
        })))
    }

    async fn stop_scan(&mut self) -> Result<(), Joy2Error> {
        if let Err(err) = self.adapter.stop_scan().await {
            debug!("btleplug stop_scan returned non-fatal error: {err}");
        }
        Ok(())
    }

    async fn connect(&self, id: &DeviceId) -> Result<Box<dyn BleConnection>, Joy2Error> {
        let peripheral = {
            let cache = self.peripherals.lock().expect("peripherals mutex poisoned");
            cache.get(id.as_str()).cloned()
        };

        let peripheral = match peripheral {
            Some(p) => p,
            None => {
                // Fallback lookup in adapter cache if caller already had a DeviceId.
                let all = self.adapter.peripherals().await.map_err(map_btleplug_err)?;
                all.into_iter()
                    .find(|p| p.id().to_string() == id.as_str())
                    .ok_or_else(|| Joy2Error::DeviceNotFound(id.to_string()))?
            }
        };

        peripheral
            .connect_with_timeout(CONNECT_TIMEOUT)
            .await
            .map_err(map_btleplug_err)?;

        Ok(Box::new(BtleplugConnection {
            peripheral,
            characteristics: HashMap::new(),
        }))
    }
}

/// Active GATT connection wrapping a `btleplug` [`Peripheral`].
pub struct BtleplugConnection {
    peripheral: Peripheral,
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
        self.peripheral
            .subscribe(ch)
            .await
            .map_err(|err| Joy2Error::HandshakeFailed(format!("subscribe {char_uuid}: {err}")))
    }

    async fn notifications(&mut self) -> Result<NotificationStream, Joy2Error> {
        let stream = self
            .peripheral
            .notifications()
            .await
            .map_err(map_btleplug_err)?;
        let mapped = stream.map(|notif| NotificationPacket {
            characteristic: notif.uuid,
            payload: notif.value,
        });
        Ok(Box::pin(mapped))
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
        self.peripheral
            .write(ch, data, write_type)
            .await
            .map_err(map_btleplug_err)
    }

    async fn disconnect(&mut self) -> Result<(), Joy2Error> {
        self.peripheral.disconnect().await.map_err(map_btleplug_err)
    }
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

fn map_btleplug_err(err: btleplug::Error) -> Joy2Error {
    match err {
        btleplug::Error::PermissionDenied => Joy2Error::PermissionDenied,
        btleplug::Error::NoAdapterAvailable => Joy2Error::AdapterUnavailable,
        btleplug::Error::DeviceNotFound => Joy2Error::DeviceNotFound("unknown".into()),
        btleplug::Error::NotConnected => Joy2Error::Disconnected("not connected".into()),
        other => Joy2Error::Transport(other.to_string()),
    }
}
