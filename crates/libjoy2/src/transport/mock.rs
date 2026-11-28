//! Mock and `.jsonl` replay transport implementations for offline testing.

use crate::error::Joy2Error;
use crate::transport::{
    BleConnection, BleScanner, CharProperties, CharacteristicInfo, DeviceId, DiscoveredDevice,
    DiscoveryStream, GattProfile, NotificationPacket, NotificationStream, ScanFilter, ServiceInfo,
    Transport, WriteMode,
};
use async_trait::async_trait;
use futures::stream;
use joy2_protocol::uuid::{
    COMMAND_RESPONSE, COMMAND_WRITE, PRIMARY_SERVICE, infer_kind_from_characteristics,
    rumble_uuid_for,
};
use joy2_protocol::{AdvertisementInfo, BtAddress, CaptureDirection, CaptureRecord, DeviceKind};
use std::collections::{BTreeMap, BTreeSet};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;
use tokio::sync::mpsc;
use uuid::Uuid;

/// Recorded GATT write emitted by a caller during a replay/mock session.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RecordedWrite {
    pub characteristic: Uuid,
    pub data: Vec<u8>,
    pub mode: WriteMode,
}

type LiveTxSlot = Arc<Mutex<Option<mpsc::UnboundedSender<NotificationPacket>>>>;

/// Replay transport backed by captured [`CaptureRecord`] traces and optional SPI flash pages.
#[derive(Debug, Clone)]
pub struct ReplayTransport {
    device_id: DeviceId,
    kind: DeviceKind,
    advertisement: AdvertisementInfo,
    records: Vec<CaptureRecord>,
    writes: Arc<Mutex<Vec<RecordedWrite>>>,
    spi_pages: Arc<BTreeMap<u32, Vec<u8>>>,
    live_txs: Arc<Mutex<Vec<LiveTxSlot>>>,
    keep_open: bool,
    expose_command_response: bool,
    bond_controller_addr: Option<BtAddress>,
    discoverable: Arc<AtomicBool>,
    discover_delay: Duration,
    fail_writes_disconnected: Arc<AtomicBool>,
}

impl ReplayTransport {
    /// Constructs a replay transport from parsed [`CaptureRecord`] entries.
    #[must_use]
    pub fn from_records(id: impl Into<String>, records: Vec<CaptureRecord>) -> Self {
        let inferred_kind = records
            .iter()
            .find(|r| r.device_kind != DeviceKind::Unknown)
            .map(|r| r.device_kind)
            .unwrap_or_else(|| {
                let uuids: Vec<Uuid> = records.iter().map(|r| r.characteristic).collect();
                infer_kind_from_characteristics(&uuids)
            });

        Self {
            device_id: DeviceId(id.into()),
            kind: inferred_kind,
            advertisement: AdvertisementInfo {
                local_name: Some(inferred_kind.to_string()),
                rssi: Some(-42),
                manufacturer_data: vec![],
                service_uuids: vec![PRIMARY_SERVICE],
            },
            records,
            writes: Arc::new(Mutex::new(Vec::new())),
            spi_pages: Arc::new(BTreeMap::new()),
            live_txs: Arc::new(Mutex::new(Vec::new())),
            keep_open: false,
            expose_command_response: false,
            bond_controller_addr: None,
            discoverable: Arc::new(AtomicBool::new(true)),
            discover_delay: Duration::ZERO,
            fail_writes_disconnected: Arc::new(AtomicBool::new(false)),
        }
    }

    /// Toggles whether this mock peripheral currently responds to BLE scans (simulates standby vs
    /// button-wake advertising).
    pub fn set_advertising(&self, enabled: bool) {
        self.discoverable.store(enabled, Ordering::SeqCst);
    }

    /// Toggles simulated link loss on GATT writes (and [`BleConnection::is_connected`]) while
    /// keeping any active mock notification stream open.
    pub fn set_write_disconnected(&self, disconnected: bool) {
        self.fail_writes_disconnected
            .store(disconnected, Ordering::SeqCst);
    }

    /// Drops all active notification senders, simulating an unexpected BLE disconnect.
    pub fn drop_live_connections(&self) {
        let mut slots = self.live_txs.lock().expect("live_txs mutex poisoned");
        for slot in slots.drain(..) {
            *slot.lock().expect("spi_tx mutex poisoned") = None;
        }
    }

    /// Overrides the simulated BLE advertisement metadata yielded during discovery.
    #[must_use]
    pub fn with_advertisement(mut self, advertisement: AdvertisementInfo) -> Self {
        self.advertisement = advertisement;
        self
    }

    /// Responds automatically to `0x15` host bonding subcommands (`0x01`/`0x04`/`0x02`/`0x03`) on
    /// [`COMMAND_RESPONSE`], reporting `controller_addr` in step 1.
    #[must_use]
    pub const fn with_bond_responder(mut self, controller_addr: BtAddress) -> Self {
        self.expose_command_response = true;
        self.bond_controller_addr = Some(controller_addr);
        self
    }

    /// Simulates an advertisement arrival delay before [`BleScanner::discover_stream`] yields this device.
    #[must_use]
    pub const fn with_discover_delay(mut self, delay: Duration) -> Self {
        self.discover_delay = delay;
        self
    }

    /// Populates simulated SPI flash pages returned as `0x02 0x01 0x01 0x04` notifications on
    /// [`COMMAND_RESPONSE`] whenever `0x02 0x91 0x01 0x04` reads are written to [`COMMAND_WRITE`].
    #[must_use]
    pub fn with_spi_flash_pages(mut self, pages: impl IntoIterator<Item = (u32, Vec<u8>)>) -> Self {
        let mut map = BTreeMap::new();
        for (addr, data) in pages {
            map.insert(addr, data);
        }
        self.spi_pages = Arc::new(map);
        self
    }

    /// Keeps the mock notification stream open until [`BleConnection::disconnect`] is called,
    /// instead of closing immediately after all pre-loaded trace records are emitted.
    #[must_use]
    pub fn with_keep_open(mut self, keep_open: bool) -> Self {
        self.keep_open = keep_open;
        self
    }

    /// Exposes [`COMMAND_RESPONSE`] in the simulated GATT profile and keeps notifications open for
    /// vendor command replies even when no SPI pages are pre-populated.
    #[must_use]
    pub fn with_command_response(mut self, enabled: bool) -> Self {
        self.expose_command_response = enabled;
        self
    }

    /// Parses a newline-delimited `.jsonl` capture string into a [`ReplayTransport`].
    pub fn from_jsonl(id: impl Into<String>, jsonl: &str) -> Result<Self, Joy2Error> {
        let mut records = Vec::new();
        for (line_idx, raw_line) in jsonl.lines().enumerate() {
            let line = raw_line.trim();
            if line.is_empty() {
                continue;
            }
            let record = CaptureRecord::from_json_line(line).map_err(|e| {
                Joy2Error::Transport(format!(
                    "invalid capture JSONL at line {}: {e}",
                    line_idx + 1
                ))
            })?;
            records.push(record);
        }
        Ok(Self::from_records(id, records))
    }

    /// Returns all GATT writes recorded by connections opened from this transport.
    #[must_use]
    pub fn recorded_writes(&self) -> Vec<RecordedWrite> {
        self.writes.lock().expect("writes mutex poisoned").clone()
    }

    /// Injects an incoming notification packet into all currently open mock notification streams.
    pub fn push_notification(&self, characteristic: Uuid, payload: &[u8]) -> usize {
        let mut slots = self.live_txs.lock().expect("live_txs mutex poisoned");
        slots.retain(|slot| {
            slot.lock()
                .expect("spi_tx mutex poisoned")
                .as_ref()
                .is_some_and(|tx| !tx.is_closed())
        });
        let mut sent = 0usize;
        for slot in slots.iter() {
            if let Some(tx) = slot.lock().expect("spi_tx mutex poisoned").as_ref()
                && tx
                    .send(NotificationPacket {
                        characteristic,
                        payload: payload.to_vec(),
                    })
                    .is_ok()
            {
                sent += 1;
            }
        }
        sent
    }

    pub(crate) fn discovered_device(&self, filter: &ScanFilter) -> Option<DiscoveredDevice> {
        if !self.discoverable.load(Ordering::SeqCst) {
            return None;
        }
        let kind = filter.matches_advertisement(&self.advertisement, Some(self.kind))?;
        Some(DiscoveredDevice {
            id: self.device_id.clone(),
            kind,
            advertisement: self.advertisement.clone(),
        })
    }

    pub(crate) fn open_connection(&self) -> ReplayConnection {
        ReplayConnection {
            kind: self.kind,
            records: self.records.clone(),
            subscribed: BTreeSet::new(),
            writes: Arc::clone(&self.writes),
            spi_pages: Arc::clone(&self.spi_pages),
            live_txs: Arc::clone(&self.live_txs),
            keep_open: self.keep_open,
            expose_command_response: self.expose_command_response,
            bond_controller_addr: self.bond_controller_addr,
            spi_tx: Arc::new(Mutex::new(None)),
            connected: true,
            fail_writes_disconnected: Arc::clone(&self.fail_writes_disconnected),
        }
    }
}

#[async_trait]
impl Transport for ReplayTransport {
    type Scanner = ReplayScanner;

    async fn scanner(&self) -> Result<Self::Scanner, Joy2Error> {
        Ok(ReplayScanner {
            transport: self.clone(),
        })
    }
}

/// Scanner backed by [`ReplayTransport`].
#[derive(Debug, Clone)]
pub struct ReplayScanner {
    transport: ReplayTransport,
}

#[async_trait]
impl BleScanner for ReplayScanner {
    async fn discover(
        &mut self,
        filter: ScanFilter,
        timeout: Duration,
    ) -> Result<Vec<DiscoveredDevice>, Joy2Error> {
        Ok(self
            .transport
            .discovered_device(&filter)
            .filter(|_| self.transport.discover_delay <= timeout)
            .into_iter()
            .collect())
    }

    async fn discover_stream(
        &mut self,
        filter: ScanFilter,
        timeout: Duration,
    ) -> Result<DiscoveryStream, Joy2Error> {
        let candidate = self.transport.discovered_device(&filter);
        let delay = self.transport.discover_delay;
        let (tx, rx) = mpsc::channel(4);
        tokio::spawn(async move {
            if let Some(dev) = candidate
                && delay <= timeout
            {
                if delay.is_zero() {
                    let _ = tx.send(dev).await;
                } else {
                    tokio::select! {
                        () = tx.closed() => {}
                        () = tokio::time::sleep(delay) => {
                            let _ = tx.send(dev).await;
                        }
                    }
                }
            }
        });
        Ok(Box::pin(stream::unfold(rx, |mut rx| async move {
            rx.recv().await.map(|dev| (dev, rx))
        })))
    }

    async fn connect(&self, id: &DeviceId) -> Result<Box<dyn BleConnection>, Joy2Error> {
        if *id != self.transport.device_id {
            return Err(Joy2Error::DeviceNotFound(id.to_string()));
        }

        Ok(Box::new(self.transport.open_connection()))
    }
}

/// Multi-device mock [`Transport`] hosting multiple independent [`ReplayTransport`] peripherals.
#[derive(Debug, Clone, Default)]
pub struct MultiReplayTransport {
    devices: Vec<ReplayTransport>,
}

impl MultiReplayTransport {
    /// Creates a multi-device transport populated from `devices`.
    #[must_use]
    pub fn new(devices: impl IntoIterator<Item = ReplayTransport>) -> Self {
        Self {
            devices: devices.into_iter().collect(),
        }
    }

    /// Adds a virtual controller peripheral to this transport.
    pub fn push(&mut self, device: ReplayTransport) {
        self.devices.push(device);
    }
}

#[async_trait]
impl Transport for MultiReplayTransport {
    type Scanner = MultiReplayScanner;

    async fn scanner(&self) -> Result<Self::Scanner, Joy2Error> {
        Ok(MultiReplayScanner {
            devices: self.devices.clone(),
        })
    }
}

/// Scanner backed by [`MultiReplayTransport`].
#[derive(Debug, Clone)]
pub struct MultiReplayScanner {
    devices: Vec<ReplayTransport>,
}

#[async_trait]
impl BleScanner for MultiReplayScanner {
    async fn discover(
        &mut self,
        filter: ScanFilter,
        timeout: Duration,
    ) -> Result<Vec<DiscoveredDevice>, Joy2Error> {
        Ok(self
            .devices
            .iter()
            .filter(|dev| dev.discover_delay <= timeout)
            .filter_map(|dev| dev.discovered_device(&filter))
            .collect())
    }

    async fn discover_stream(
        &mut self,
        filter: ScanFilter,
        timeout: Duration,
    ) -> Result<DiscoveryStream, Joy2Error> {
        let mut scheduled: Vec<(Duration, DiscoveredDevice)> = self
            .devices
            .iter()
            .filter(|dev| dev.discover_delay <= timeout)
            .filter_map(|dev| {
                dev.discovered_device(&filter)
                    .map(|d| (dev.discover_delay, d))
            })
            .collect();
        scheduled.sort_by_key(|(delay, _)| *delay);

        let (tx, rx) = mpsc::channel(scheduled.len().max(4));
        tokio::spawn(async move {
            let start = tokio::time::Instant::now();
            for (delay, dev) in scheduled {
                if tx.is_closed() {
                    break;
                }
                if !delay.is_zero() {
                    let target = start + delay;
                    tokio::select! {
                        () = tx.closed() => break,
                        () = tokio::time::sleep_until(target) => {}
                    }
                }
                if tx.send(dev).await.is_err() {
                    break;
                }
            }
        });
        Ok(Box::pin(stream::unfold(rx, |mut rx| async move {
            rx.recv().await.map(|dev| (dev, rx))
        })))
    }

    async fn connect(&self, id: &DeviceId) -> Result<Box<dyn BleConnection>, Joy2Error> {
        self.devices
            .iter()
            .find(|dev| dev.device_id == *id)
            .map(|dev| Box::new(dev.open_connection()) as Box<dyn BleConnection>)
            .ok_or_else(|| Joy2Error::DeviceNotFound(id.to_string()))
    }
}

/// Connection replaying RX notifications from captured trace records.
pub struct ReplayConnection {
    kind: DeviceKind,
    records: Vec<CaptureRecord>,
    subscribed: BTreeSet<Uuid>,
    writes: Arc<Mutex<Vec<RecordedWrite>>>,
    spi_pages: Arc<BTreeMap<u32, Vec<u8>>>,
    live_txs: Arc<Mutex<Vec<LiveTxSlot>>>,
    keep_open: bool,
    expose_command_response: bool,
    bond_controller_addr: Option<BtAddress>,
    spi_tx: LiveTxSlot,
    connected: bool,
    fail_writes_disconnected: Arc<AtomicBool>,
}

impl ReplayConnection {
    fn send_command_response(&self, payload: Vec<u8>) {
        if let Some(tx) = self.spi_tx.lock().expect("spi_tx mutex poisoned").as_ref() {
            let _ = tx.send(NotificationPacket {
                characteristic: COMMAND_RESPONSE,
                payload,
            });
        }
    }
}

#[async_trait]
impl BleConnection for ReplayConnection {
    async fn discover_gatt(&mut self) -> Result<GattProfile, Joy2Error> {
        if !self.connected {
            return Err(Joy2Error::Disconnected("replay connection closed".into()));
        }

        let mut chars: BTreeMap<Uuid, CharProperties> = BTreeMap::new();
        for rec in &self.records {
            let prop = match rec.direction {
                CaptureDirection::Rx => CharProperties::NOTIFY,
                CaptureDirection::Tx => {
                    CharProperties::WRITE | CharProperties::WRITE_WITHOUT_RESPONSE
                }
            };
            chars
                .entry(rec.characteristic)
                .and_modify(|existing| *existing |= prop)
                .or_insert(prop);
        }
        chars
            .entry(COMMAND_WRITE)
            .or_insert(CharProperties::WRITE | CharProperties::WRITE_WITHOUT_RESPONSE);
        if let Some(rumble_uuid) = rumble_uuid_for(self.kind) {
            chars
                .entry(rumble_uuid)
                .and_modify(|existing| *existing |= CharProperties::WRITE_WITHOUT_RESPONSE)
                .or_insert(CharProperties::WRITE_WITHOUT_RESPONSE);
        }
        if self.expose_command_response || !self.spi_pages.is_empty() {
            chars
                .entry(COMMAND_RESPONSE)
                .and_modify(|existing| *existing |= CharProperties::NOTIFY)
                .or_insert(CharProperties::NOTIFY);
        }

        let characteristics = chars
            .into_iter()
            .map(|(uuid, properties)| CharacteristicInfo {
                uuid,
                service_uuid: PRIMARY_SERVICE,
                properties,
            })
            .collect();

        Ok(GattProfile {
            services: vec![ServiceInfo {
                uuid: PRIMARY_SERVICE,
                primary: true,
                characteristics,
            }],
        })
    }

    async fn subscribe(&mut self, char_uuid: Uuid) -> Result<(), Joy2Error> {
        if !self.connected {
            return Err(Joy2Error::Disconnected("replay connection closed".into()));
        }
        self.subscribed.insert(char_uuid);
        Ok(())
    }

    async fn notifications(&mut self) -> Result<NotificationStream, Joy2Error> {
        if !self.connected {
            return Err(Joy2Error::Disconnected("replay connection closed".into()));
        }

        let mut packets = Vec::new();
        for rec in &self.records {
            if rec.direction != CaptureDirection::Rx {
                continue;
            }
            if !self.subscribed.is_empty() && !self.subscribed.contains(&rec.characteristic) {
                continue;
            }
            let payload = rec.payload_bytes()?;
            packets.push(NotificationPacket {
                characteristic: rec.characteristic,
                payload,
            });
        }

        if !self.keep_open && !self.expose_command_response && self.spi_pages.is_empty() {
            Ok(Box::pin(stream::iter(packets)))
        } else {
            let (tx, rx) = mpsc::unbounded_channel();
            for pkt in packets {
                let _ = tx.send(pkt);
            }
            *self.spi_tx.lock().expect("spi_tx mutex poisoned") = Some(tx);
            self.live_txs
                .lock()
                .expect("live_txs mutex poisoned")
                .push(Arc::clone(&self.spi_tx));
            Ok(Box::pin(stream::unfold(rx, |mut rx| async move {
                rx.recv().await.map(|pkt| (pkt, rx))
            })))
        }
    }

    async fn write(
        &mut self,
        char_uuid: Uuid,
        data: &[u8],
        mode: WriteMode,
    ) -> Result<(), Joy2Error> {
        if !self.connected || self.fail_writes_disconnected.load(Ordering::SeqCst) {
            return Err(Joy2Error::Disconnected("replay connection closed".into()));
        }
        self.writes
            .lock()
            .expect("writes mutex poisoned")
            .push(RecordedWrite {
                characteristic: char_uuid,
                data: data.to_vec(),
                mode,
            });

        if !self.spi_pages.is_empty()
            && char_uuid == COMMAND_WRITE
            && data.len() >= 16
            && data[0] == 0x02
            && data[1] == 0x91
            && data[3] == 0x04
        {
            let req_len = data[8];
            let addr = u32::from_le_bytes([data[12], data[13], data[14], data[15]]);
            if let Some(page) = self.spi_pages.get(&addr) {
                let mut payload = Vec::with_capacity(16 + req_len as usize);
                payload.extend_from_slice(&[0x02, 0x01, 0x01, 0x04, 0x10, 0x78, 0x00, 0x00]);
                payload.extend_from_slice(&(req_len as u32).to_le_bytes());
                payload.extend_from_slice(&addr.to_le_bytes());
                for i in 0..req_len as usize {
                    payload.push(page.get(i).copied().unwrap_or(0xFF));
                }
                self.send_command_response(payload);
            }
        }

        if let Some(ctrl_addr) = self.bond_controller_addr
            && char_uuid == COMMAND_WRITE
            && data.len() >= 8
            && data[0] == 0x15
            && data[1] == 0x91
            && data[2] == 0x01
        {
            let subcmd = data[3];
            let mut payload = vec![0x15, 0x01, 0x01, subcmd, 0x10, 0x78, 0x00, 0x00];
            let matched = match subcmd {
                0x01 => {
                    payload.extend_from_slice(&[0x01, 0x00, 0x01]);
                    payload.extend_from_slice(&ctrl_addr.to_le_bytes());
                    true
                }
                0x04 => {
                    payload.push(0x01);
                    payload.extend_from_slice(&[
                        0x5C, 0xF6, 0xEE, 0x79, 0x2C, 0xDF, 0x05, 0xE1, 0xBA, 0x2B, 0x63, 0x25,
                        0xC4, 0x1A, 0x5F, 0x10,
                    ]);
                    true
                }
                0x02 => {
                    payload.push(0x01);
                    payload.extend_from_slice(&[0xAA; 16]);
                    true
                }
                0x03 => {
                    payload.push(0x01);
                    true
                }
                _ => false,
            };
            if matched {
                self.send_command_response(payload);
            }
        }
        Ok(())
    }

    async fn is_connected(&self) -> Result<bool, Joy2Error> {
        Ok(self.connected && !self.fail_writes_disconnected.load(Ordering::SeqCst))
    }

    async fn disconnect(&mut self) -> Result<(), Joy2Error> {
        self.connected = false;
        *self.spi_tx.lock().expect("spi_tx mutex poisoned") = None;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use futures::StreamExt;
    use joy2_protocol::CommonInputReport;
    use joy2_protocol::uuid::INPUT_COMMON;

    #[tokio::test]
    async fn replays_jsonl_through_transport_traits_and_parses_report() {
        let mut raw = [0u8; 63];
        raw[0x00..0x04].copy_from_slice(&7u32.to_le_bytes());
        raw[0x04..0x08].copy_from_slice(&[0x10, 0x00, 0x00, 0x00]);
        raw[0x0A..0x0D].copy_from_slice(&[0x00, 0x08, 0x80]);
        raw[0x0D..0x10].copy_from_slice(&[0xFF, 0x0F, 0x00]);

        let rec = CaptureRecord::new(
            1_000,
            DeviceKind::JoyCon2Left,
            CaptureDirection::Rx,
            INPUT_COMMON,
            &raw,
            Some("sample".into()),
        );
        let jsonl = rec.to_json_line().unwrap();

        let transport = ReplayTransport::from_jsonl("mock-jc2l", &jsonl).unwrap();
        let mut scanner = transport.scanner().await.unwrap();
        let devices = scanner
            .discover(ScanFilter::default(), Duration::from_secs(1))
            .await
            .unwrap();
        assert_eq!(devices.len(), 1);
        assert_eq!(devices[0].kind, DeviceKind::JoyCon2Left);

        let mut conn = scanner.connect(&devices[0].id).await.unwrap();
        let profile = conn.discover_gatt().await.unwrap();
        assert!(profile.find_characteristic(INPUT_COMMON).is_some());

        conn.subscribe(INPUT_COMMON).await.unwrap();
        conn.write(COMMAND_WRITE, &[0x0C, 0x91], WriteMode::WithoutResponse)
            .await
            .unwrap();

        let mut stream = conn.notifications().await.unwrap();
        let pkt = stream.next().await.expect("one notification packet");
        let parsed = CommonInputReport::parse(&pkt.payload).unwrap();
        assert_eq!(parsed.packet_counter, 7);
        assert_eq!(parsed.button_bytes, [0x10, 0x00, 0x00, 0x00]);
        assert_eq!(parsed.left_stick_raw.x, 2048);
        assert_eq!(parsed.right_stick_raw.x, 4095);

        assert_eq!(transport.recorded_writes().len(), 1);
        conn.disconnect().await.unwrap();
    }
}
