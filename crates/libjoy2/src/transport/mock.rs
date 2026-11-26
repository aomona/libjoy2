//! Mock and `.jsonl` replay transport implementations for offline testing.

use crate::error::Joy2Error;
use crate::transport::{
    BleConnection, BleScanner, CharProperties, CharacteristicInfo, DeviceId, DiscoveredDevice,
    GattProfile, NotificationPacket, NotificationStream, ScanFilter, ServiceInfo, Transport,
    WriteMode,
};
use async_trait::async_trait;
use futures::stream;
use joy2_protocol::uuid::{
    COMMAND_RESPONSE, COMMAND_WRITE, PRIMARY_SERVICE, infer_kind_from_characteristics,
};
use joy2_protocol::{AdvertisementInfo, CaptureDirection, CaptureRecord, DeviceKind};
use std::collections::{BTreeMap, BTreeSet};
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

/// Replay transport backed by captured [`CaptureRecord`] traces and optional SPI flash pages.
#[derive(Debug, Clone)]
pub struct ReplayTransport {
    device_id: DeviceId,
    kind: DeviceKind,
    advertisement: AdvertisementInfo,
    records: Vec<CaptureRecord>,
    writes: Arc<Mutex<Vec<RecordedWrite>>>,
    spi_pages: Arc<BTreeMap<u32, Vec<u8>>>,
    keep_open: bool,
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
            keep_open: false,
        }
    }

    /// Populates simulated SPI flash pages returned as `0x02 0x01 0x01 0x04` notifications on
    /// [`COMMAND_RESPONSE`] whenever `0x02 0x91 0x01 0x04` reads are written to [`COMMAND_WRITE`].
    #[must_use]
    pub fn with_spi_flash_pages(
        mut self,
        pages: impl IntoIterator<Item = (u32, Vec<u8>)>,
    ) -> Self {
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

    /// Parses a newline-delimited `.jsonl` capture string into a [`ReplayTransport`].
    pub fn from_jsonl(id: impl Into<String>, jsonl: &str) -> Result<Self, Joy2Error> {
        let mut records = Vec::new();
        for (line_idx, raw_line) in jsonl.lines().enumerate() {
            let line = raw_line.trim();
            if line.is_empty() {
                continue;
            }
            let record = CaptureRecord::from_json_line(line).map_err(|e| Joy2Error::Transport(
                format!("invalid capture JSONL at line {}: {e}", line_idx + 1),
            ))?;
            records.push(record);
        }
        Ok(Self::from_records(id, records))
    }

    /// Returns all GATT writes recorded by connections opened from this transport.
    #[must_use]
    pub fn recorded_writes(&self) -> Vec<RecordedWrite> {
        self.writes.lock().expect("writes mutex poisoned").clone()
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
        _timeout: Duration,
    ) -> Result<Vec<DiscoveredDevice>, Joy2Error> {
        let Some(kind) = filter.matches(Some(self.transport.kind)) else {
            return Ok(Vec::new());
        };

        Ok(vec![DiscoveredDevice {
            id: self.transport.device_id.clone(),
            kind,
            advertisement: self.transport.advertisement.clone(),
        }])
    }

    async fn connect(&self, id: &DeviceId) -> Result<Box<dyn BleConnection>, Joy2Error> {
        if *id != self.transport.device_id {
            return Err(Joy2Error::DeviceNotFound(id.to_string()));
        }

        Ok(Box::new(ReplayConnection {
            records: self.transport.records.clone(),
            subscribed: BTreeSet::new(),
            writes: Arc::clone(&self.transport.writes),
            spi_pages: Arc::clone(&self.transport.spi_pages),
            keep_open: self.transport.keep_open,
            spi_tx: None,
            connected: true,
        }))
    }
}

/// Connection replaying RX notifications from captured trace records.
pub struct ReplayConnection {
    records: Vec<CaptureRecord>,
    subscribed: BTreeSet<Uuid>,
    writes: Arc<Mutex<Vec<RecordedWrite>>>,
    spi_pages: Arc<BTreeMap<u32, Vec<u8>>>,
    keep_open: bool,
    spi_tx: Option<mpsc::UnboundedSender<NotificationPacket>>,
    connected: bool,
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
                CaptureDirection::Tx => CharProperties::WRITE | CharProperties::WRITE_WITHOUT_RESPONSE,
            };
            chars
                .entry(rec.characteristic)
                .and_modify(|existing| *existing |= prop)
                .or_insert(prop);
        }
        chars
            .entry(COMMAND_WRITE)
            .or_insert(CharProperties::WRITE | CharProperties::WRITE_WITHOUT_RESPONSE);
        if !self.spi_pages.is_empty() {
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

        if !self.keep_open && self.spi_pages.is_empty() {
            Ok(Box::pin(stream::iter(packets)))
        } else {
            let (tx, rx) = mpsc::unbounded_channel();
            for pkt in packets {
                let _ = tx.send(pkt);
            }
            self.spi_tx = Some(tx);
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
        if !self.connected {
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
            if let (Some(tx), Some(page)) = (self.spi_tx.as_ref(), self.spi_pages.get(&addr)) {
                let mut payload = Vec::with_capacity(16 + req_len as usize);
                payload.extend_from_slice(&[0x02, 0x01, 0x01, 0x04, 0x10, 0x78, 0x00, 0x00]);
                payload.extend_from_slice(&(req_len as u32).to_le_bytes());
                payload.extend_from_slice(&addr.to_le_bytes());
                for i in 0..req_len as usize {
                    payload.push(page.get(i).copied().unwrap_or(0xFF));
                }
                let _ = tx.send(NotificationPacket {
                    characteristic: COMMAND_RESPONSE,
                    payload,
                });
            }
        }
        Ok(())
    }

    async fn disconnect(&mut self) -> Result<(), Joy2Error> {
        self.connected = false;
        self.spi_tx = None;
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
