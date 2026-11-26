//! Structured error types exposed by `libjoy2`.

use joy2_protocol::ProtocolError;
use thiserror::Error;

/// Structured errors returned by `libjoy2` operations.
#[derive(Debug, Error)]
#[non_exhaustive]
pub enum Joy2Error {
    #[error("Bluetooth adapter not found or powered off")]
    AdapterUnavailable,
    #[error("Bluetooth permission denied by OS (check OS Bluetooth privacy settings)")]
    PermissionDenied,
    #[error("device not found: {0}")]
    DeviceNotFound(String),
    #[error("controller is in connection cooldown; retry after {retry_after_ms} ms")]
    ConnectionCooldown { retry_after_ms: u64 },
    #[error("GATT handshake or characteristic discovery failed: {0}")]
    HandshakeFailed(String),
    #[error("connection lost: {0}")]
    Disconnected(String),
    #[error("invalid or unsupported packet (report_id={report_id:#04x}): {reason}")]
    ProtocolDecode { report_id: u8, reason: String },
    #[error("feature not supported by this controller: {0}")]
    UnsupportedCapability(&'static str),
    #[error("request timed out: {0}")]
    Timeout(String),
    #[error("transport error: {0}")]
    Transport(String),
}

impl From<ProtocolError> for Joy2Error {
    fn from(err: ProtocolError) -> Self {
        Self::ProtocolDecode {
            report_id: 0,
            reason: err.to_string(),
        }
    }
}
