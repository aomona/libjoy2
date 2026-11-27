//! Transport abstractions and platform/test backends.

#[cfg(feature = "ble-btleplug")]
pub mod btleplug;
#[cfg(any(test, feature = "mock"))]
pub mod mock;

use crate::error::Joy2Error;
use async_trait::async_trait;
use bitflags::bitflags;
use core::fmt;
use futures::Stream;
use joy2_protocol::{AdvertisementInfo, AdvertisementMode, DeviceKind, parse_advertisement_mode};
use std::pin::Pin;
use std::time::Duration;
use uuid::Uuid;

/// Opaque, platform-portable identifier for a discovered BLE device.
#[derive(Debug, Clone, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct DeviceId(pub String);

impl DeviceId {
    /// Returns the underlying string representation.
    #[must_use]
    pub fn as_str(&self) -> &str {
        &self.0
    }
}

impl AsRef<str> for DeviceId {
    fn as_ref(&self) -> &str {
        &self.0
    }
}

impl fmt::Display for DeviceId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

/// Device metadata yielded by a BLE scan.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct DiscoveredDevice {
    pub id: DeviceId,
    pub kind: DeviceKind,
    pub advertisement: AdvertisementInfo,
}

impl DiscoveredDevice {
    /// Parses whether this advertisement is a SYNC pairing broadcast or a button-wake reconnect
    /// targeting a specific bonded host (`` `[実機検証済み]` ``).
    #[must_use]
    pub fn advertisement_mode(&self) -> AdvertisementMode {
        parse_advertisement_mode(&self.advertisement)
    }
}

/// Filter applied while scanning for BLE devices.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct ScanFilter {
    /// When `true`, returns every discovered BLE device rather than filtering for Switch 2 candidates.
    pub include_all_ble: bool,
    /// Optional explicit allowlist of controller kinds to return.
    pub target_kinds: Option<Vec<DeviceKind>>,
}

impl ScanFilter {
    /// Returns `true` if `device` satisfies this scan filter.
    #[must_use]
    pub fn matches(&self, kind: Option<DeviceKind>) -> Option<DeviceKind> {
        let resolved = if self.include_all_ble {
            kind.unwrap_or(DeviceKind::Unknown)
        } else {
            kind?
        };

        if let Some(targets) = &self.target_kinds
            && !targets.contains(&resolved)
        {
            return None;
        }
        Some(resolved)
    }
}

bitflags! {
    /// GATT characteristic capability flags.
    #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
    #[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
    pub struct CharProperties: u16 {
        const BROADCAST                 = 1 << 0;
        const READ                      = 1 << 1;
        const WRITE_WITHOUT_RESPONSE    = 1 << 2;
        const WRITE                     = 1 << 3;
        const NOTIFY                    = 1 << 4;
        const INDICATE                  = 1 << 5;
        const AUTHENTICATED_SIGNED_WRITES = 1 << 6;
        const EXTENDED_PROPERTIES       = 1 << 7;
    }
}

impl CharProperties {
    /// Formats flags as a human-readable comma-separated label for diagnostics.
    #[must_use]
    pub fn format_labels(self) -> String {
        let mut parts = Vec::new();
        if self.contains(Self::READ) {
            parts.push("READ");
        }
        if self.contains(Self::WRITE_WITHOUT_RESPONSE) {
            parts.push("WRITE_NO_RSP");
        }
        if self.contains(Self::WRITE) {
            parts.push("WRITE");
        }
        if self.contains(Self::NOTIFY) {
            parts.push("NOTIFY");
        }
        if self.contains(Self::INDICATE) {
            parts.push("INDICATE");
        }
        if self.contains(Self::BROADCAST) {
            parts.push("BROADCAST");
        }
        if self.contains(Self::AUTHENTICATED_SIGNED_WRITES) {
            parts.push("SIGNED_WRITE");
        }
        if self.contains(Self::EXTENDED_PROPERTIES) {
            parts.push("EXTENDED");
        }
        if parts.is_empty() {
            "NONE".to_owned()
        } else {
            parts.join(", ")
        }
    }
}

/// Discovered GATT characteristic descriptor.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct CharacteristicInfo {
    pub uuid: Uuid,
    pub service_uuid: Uuid,
    pub properties: CharProperties,
}

/// Discovered GATT service and its characteristics.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ServiceInfo {
    pub uuid: Uuid,
    pub primary: bool,
    pub characteristics: Vec<CharacteristicInfo>,
}

/// Complete GATT profile discovered on a connected peripheral.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct GattProfile {
    pub services: Vec<ServiceInfo>,
}

impl GattProfile {
    /// Iterates over every characteristic across all discovered services.
    pub fn all_characteristics(&self) -> impl Iterator<Item = &CharacteristicInfo> {
        self.services.iter().flat_map(|s| s.characteristics.iter())
    }

    /// Finds the first characteristic matching `uuid`.
    #[must_use]
    pub fn find_characteristic(&self, uuid: Uuid) -> Option<&CharacteristicInfo> {
        self.all_characteristics().find(|c| c.uuid == uuid)
    }

    /// Collects all characteristic UUIDs in discovery order.
    #[must_use]
    pub fn characteristic_uuids(&self) -> Vec<Uuid> {
        self.all_characteristics().map(|c| c.uuid).collect()
    }
}

/// GATT characteristic write mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum WriteMode {
    WithResponse,
    WithoutResponse,
}

/// Raw notification packet received from a subscribed GATT characteristic.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NotificationPacket {
    pub characteristic: Uuid,
    pub payload: Vec<u8>,
}

/// Asynchronous stream of BLE characteristic notifications.
pub type NotificationStream = Pin<Box<dyn Stream<Item = NotificationPacket> + Send>>;

/// Asynchronous stream of newly discovered BLE controller candidates.
pub type DiscoveryStream = Pin<Box<dyn Stream<Item = DiscoveredDevice> + Send>>;

/// Top-level factory creating BLE scanners for a transport implementation.
#[async_trait]
pub trait Transport: Send + Sync + 'static {
    type Scanner: BleScanner;

    async fn scanner(&self) -> Result<Self::Scanner, Joy2Error>;
}

/// Scans for BLE peripherals and opens GATT connections.
#[async_trait]
pub trait BleScanner: Send + Sync + 'static {
    async fn discover(
        &mut self,
        filter: ScanFilter,
        timeout: Duration,
    ) -> Result<Vec<DiscoveredDevice>, Joy2Error>;

    /// Streams matching BLE peripherals immediately as advertisements arrive until `timeout` elapses.
    ///
    /// Transports that do not support live streaming fall back to emitting the batch result of
    /// [`BleScanner::discover`].
    async fn discover_stream(
        &mut self,
        filter: ScanFilter,
        timeout: Duration,
    ) -> Result<DiscoveryStream, Joy2Error> {
        let devices = self.discover(filter, timeout).await?;
        Ok(Box::pin(futures::stream::iter(devices)))
    }

    /// Stops any active BLE scan started by this scanner, if supported by the transport.
    async fn stop_scan(&mut self) -> Result<(), Joy2Error> {
        Ok(())
    }

    async fn connect(&self, id: &DeviceId) -> Result<Box<dyn BleConnection>, Joy2Error>;
}

/// Active GATT connection to a single Switch 2 peripheral.
#[async_trait]
pub trait BleConnection: Send + Sync + 'static {
    async fn discover_gatt(&mut self) -> Result<GattProfile, Joy2Error>;
    async fn subscribe(&mut self, char_uuid: Uuid) -> Result<(), Joy2Error>;
    async fn notifications(&mut self) -> Result<NotificationStream, Joy2Error>;
    async fn write(
        &mut self,
        char_uuid: Uuid,
        data: &[u8],
        mode: WriteMode,
    ) -> Result<(), Joy2Error>;
    async fn disconnect(&mut self) -> Result<(), Joy2Error>;
}
