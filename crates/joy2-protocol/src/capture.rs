//! JSON Lines (`.jsonl`) packet capture record types for `joy2-cli probe` and replay tests.

use crate::device::DeviceKind;
use crate::report::ProtocolError;
use serde::{Deserialize, Serialize};
use uuid::Uuid;

/// Direction of a captured BLE GATT packet relative to the host.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum CaptureDirection {
    /// Received from the controller (notification or read).
    Rx,
    /// Transmitted from the host to the controller (write command).
    Tx,
}

/// Single JSONL trace record matching `docs/protocol.md` Section 6.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct CaptureRecord {
    pub timestamp_us: u64,
    pub device_kind: DeviceKind,
    pub direction: CaptureDirection,
    pub characteristic: Uuid,
    pub payload_hex: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

impl CaptureRecord {
    /// Creates a new capture record by hex-encoding `payload`.
    #[must_use]
    pub fn new(
        timestamp_us: u64,
        device_kind: DeviceKind,
        direction: CaptureDirection,
        characteristic: Uuid,
        payload: &[u8],
        note: Option<String>,
    ) -> Self {
        Self {
            timestamp_us,
            device_kind,
            direction,
            characteristic,
            payload_hex: hex::encode(payload),
            note,
        }
    }

    /// Decodes `payload_hex` back into raw bytes.
    pub fn payload_bytes(&self) -> Result<Vec<u8>, ProtocolError> {
        hex::decode(&self.payload_hex).map_err(|e| ProtocolError::InvalidHex(e.to_string()))
    }

    /// Serializes this record to a single JSON line without a trailing newline.
    pub fn to_json_line(&self) -> Result<String, serde_json::Error> {
        serde_json::to_string(self)
    }

    /// Deserializes a single JSON line into a [`CaptureRecord`].
    pub fn from_json_line(line: &str) -> Result<Self, serde_json::Error> {
        serde_json::from_str(line)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::uuid::INPUT_COMMON;

    #[test]
    fn roundtrips_jsonl_capture_record() {
        let rec = CaptureRecord::new(
            16_120,
            DeviceKind::JoyCon2Left,
            CaptureDirection::Rx,
            INPUT_COMMON,
            &[0x01, 0xAB, 0xFF],
            Some("press L".into()),
        );
        let line = rec.to_json_line().expect("serialize");
        assert!(line.contains("\"direction\":\"rx\""));
        let decoded = CaptureRecord::from_json_line(&line).expect("deserialize");
        assert_eq!(decoded, rec);
        assert_eq!(decoded.payload_bytes().unwrap(), vec![0x01, 0xAB, 0xFF]);
    }
}
