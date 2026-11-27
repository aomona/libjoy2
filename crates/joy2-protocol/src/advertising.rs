//! BLE advertisement classification and wake-mode decoding for Switch 2 controllers.

use crate::device::DeviceKind;
use crate::uuid::PRIMARY_SERVICE;
use core::fmt;
use core::str::FromStr;
use thiserror::Error;
use uuid::Uuid;

/// Error returned when parsing a 6-byte Bluetooth MAC address string.
#[derive(Debug, Clone, PartialEq, Eq, Error)]
pub enum BtAddressParseError {
    #[error("invalid Bluetooth address `{0}` (expected AA:BB:CC:DD:EE:FF or AA-BB-CC-DD-EE-FF)")]
    InvalidFormat(String),
}

/// Canonical 6-byte Bluetooth MAC address stored in display (big-endian) byte order.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct BtAddress([u8; 6]);

impl BtAddress {
    /// All-zero Bluetooth address (present in Switch 2 SYNC pairing advertisements).
    pub const ZERO: Self = Self([0; 6]);

    /// Constructs a [`BtAddress`] from canonical big-endian bytes (`[AA, BB, CC, DD, EE, FF]`).
    #[must_use]
    pub const fn from_be_bytes(bytes: [u8; 6]) -> Self {
        Self(bytes)
    }

    /// Constructs a [`BtAddress`] from little-endian (reversed) bytes used in Switch 2 BLE payloads.
    #[must_use]
    pub const fn from_le_bytes(le: [u8; 6]) -> Self {
        Self([le[5], le[4], le[3], le[2], le[1], le[0]])
    }

    /// Returns the address bytes in canonical big-endian order (`[AA, BB, CC, DD, EE, FF]`).
    #[must_use]
    pub const fn to_be_bytes(self) -> [u8; 6] {
        self.0
    }

    /// Returns the address bytes in little-endian (reversed) order for Switch 2 BLE payloads.
    #[must_use]
    pub const fn to_le_bytes(self) -> [u8; 6] {
        [
            self.0[5], self.0[4], self.0[3], self.0[2], self.0[1], self.0[0],
        ]
    }

    /// Returns `true` when all six bytes are `0x00`.
    #[must_use]
    pub const fn is_zero(self) -> bool {
        matches!(self.0, [0, 0, 0, 0, 0, 0])
    }

    /// Parses `AA:BB:CC:DD:EE:FF` or `aa-bb-cc-dd-ee-ff` (consistent `:` or `-` separator).
    pub fn parse(text: &str) -> Result<Self, BtAddressParseError> {
        let trimmed = text.trim();
        let bytes = trimmed.as_bytes();
        if bytes.len() != 17 {
            return Err(BtAddressParseError::InvalidFormat(trimmed.to_owned()));
        }
        let sep = bytes[2];
        if sep != b':' && sep != b'-' {
            return Err(BtAddressParseError::InvalidFormat(trimmed.to_owned()));
        }
        let mut out = [0u8; 6];
        for (i, slot) in out.iter_mut().enumerate() {
            let offset = i * 3;
            if i < 5 && bytes[offset + 2] != sep {
                return Err(BtAddressParseError::InvalidFormat(trimmed.to_owned()));
            }
            let octet = &trimmed[offset..offset + 2];
            if !octet.bytes().all(|b| b.is_ascii_hexdigit()) {
                return Err(BtAddressParseError::InvalidFormat(trimmed.to_owned()));
            }
            *slot = u8::from_str_radix(octet, 16)
                .map_err(|_| BtAddressParseError::InvalidFormat(trimmed.to_owned()))?;
        }
        Ok(Self(out))
    }
}

impl fmt::Display for BtAddress {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{:02X}:{:02X}:{:02X}:{:02X}:{:02X}:{:02X}",
            self.0[0], self.0[1], self.0[2], self.0[3], self.0[4], self.0[5]
        )
    }
}

impl FromStr for BtAddress {
    type Err = BtAddressParseError;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        Self::parse(s)
    }
}

/// Decoded Switch 2 controller advertisement intent parsed from `0x0553` Manufacturer Data.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum AdvertisementMode {
    /// Controller is broadcasting SYNC pairing mode (`target_host == 00:00:00:00:00:00`).
    Pairing,
    /// Controller is broadcasting a button-press reconnect / wake advertisement targeting `target_host`
    /// (`` `[実機検証済み]` ``).
    Reconnect {
        target_host: BtAddress,
        wake_console: bool,
    },
    /// Advertisement does not carry a structured `0x0553` payload containing a host slot.
    #[default]
    Unknown,
}

/// Parses [`AdvertisementMode`] from a Switch 2 controller's `0x0553` manufacturer data payload
/// (`` `[実機検証済み]` ``).
#[must_use]
pub fn parse_advertisement_mode(info: &AdvertisementInfo) -> AdvertisementMode {
    for (id, payload) in &info.manufacturer_data {
        if *id == NINTENDO_BLE_COMPANY_ID
            && payload.len() >= 16
            && u16::from_le_bytes([payload[3], payload[4]]) == NINTENDO_VENDOR_ID
        {
            let wake_console = payload[9] == 0x81;
            let target_host = BtAddress::from_le_bytes([
                payload[10],
                payload[11],
                payload[12],
                payload[13],
                payload[14],
                payload[15],
            ]);
            if target_host.is_zero() {
                return AdvertisementMode::Pairing;
            }
            return AdvertisementMode::Reconnect {
                target_host,
                wake_console,
            };
        }
    }
    AdvertisementMode::Unknown
}

/// Nintendo USB / Hardware Vendor ID.
pub const NINTENDO_VENDOR_ID: u16 = 0x057E;

/// Nintendo BLE Bluetooth SIG Company Identifier observed in Switch 2 advertisements.
pub const NINTENDO_BLE_COMPANY_ID: u16 = 0x0553;

/// Product ID for Joy-Con 2 (R) (verified via hardware `0x0553` scan).
pub const PID_JOYCON2_RIGHT: u16 = 0x2066;

/// Product ID for Joy-Con 2 (L) (verified via hardware `0x0553` scan).
pub const PID_JOYCON2_LEFT: u16 = 0x2067;

/// Product ID for Nintendo Switch 2 Pro Controller.
pub const PID_PROCON2: u16 = 0x2069;

/// Portable advertisement payload metadata collected during BLE scanning.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct AdvertisementInfo {
    pub local_name: Option<String>,
    pub rssi: Option<i16>,
    pub manufacturer_data: Vec<(u16, Vec<u8>)>,
    pub service_uuids: Vec<Uuid>,
}

/// Classifies whether an advertisement belongs to a Switch 2 controller candidate.
///
/// Returns `Some(DeviceKind)` if the advertisement matches Nintendo Switch 2 markers
/// (manufacturer ID, primary GATT service, or name hints), or `None` otherwise.
#[must_use]
pub fn classify_advertisement(info: &AdvertisementInfo) -> Option<DeviceKind> {
    let nintendo_mfg_payloads: Vec<&[u8]> = info
        .manufacturer_data
        .iter()
        .filter(|(id, _)| *id == NINTENDO_BLE_COMPANY_ID || *id == NINTENDO_VENDOR_ID)
        .map(|(_, data)| data.as_slice())
        .collect();

    let has_primary_service = info.service_uuids.contains(&PRIMARY_SERVICE);
    let lower_name = info.local_name.as_deref().map(str::to_ascii_lowercase);
    let has_name_hint = lower_name.as_deref().is_some_and(|name| {
        name.contains("joy-con")
            || name.contains("joycon")
            || name.contains("pro controller")
            || name.contains("nintendo")
    });

    if nintendo_mfg_payloads.is_empty() && !has_primary_service && !has_name_hint {
        return None;
    }

    for payload in &nintendo_mfg_payloads {
        if let Some(pid) = extract_structured_pid(payload)
            && let Some(kind) = classify_pid(pid)
        {
            return Some(kind);
        }
    }

    for payload in &nintendo_mfg_payloads {
        if contains_pid(payload, PID_JOYCON2_LEFT) {
            return Some(DeviceKind::JoyCon2Left);
        }
        if contains_pid(payload, PID_JOYCON2_RIGHT) {
            return Some(DeviceKind::JoyCon2Right);
        }
        if contains_pid(payload, PID_PROCON2) {
            return Some(DeviceKind::ProController2);
        }
    }

    if let Some(name) = lower_name.as_deref() {
        if name.contains("pro controller") {
            return Some(DeviceKind::ProController2);
        }
        if name.contains("(l)") || name.ends_with(" l") {
            return Some(DeviceKind::JoyCon2Left);
        }
        if name.contains("(r)") || name.ends_with(" r") {
            return Some(DeviceKind::JoyCon2Right);
        }
    }

    Some(DeviceKind::Unknown)
}

/// Extracts the little-endian Product ID at `payload[5..7]` when `payload[3..5]`
/// matches Nintendo Vendor ID `0x057E` LE (`7e 05`), as observed in `0x0553` scan data.
fn extract_structured_pid(payload: &[u8]) -> Option<u16> {
    if payload.len() >= 7 && u16::from_le_bytes([payload[3], payload[4]]) == NINTENDO_VENDOR_ID {
        Some(u16::from_le_bytes([payload[5], payload[6]]))
    } else {
        None
    }
}

const fn classify_pid(pid: u16) -> Option<DeviceKind> {
    match pid {
        PID_JOYCON2_LEFT => Some(DeviceKind::JoyCon2Left),
        PID_JOYCON2_RIGHT => Some(DeviceKind::JoyCon2Right),
        PID_PROCON2 => Some(DeviceKind::ProController2),
        _ => None,
    }
}

fn contains_pid(payload: &[u8], pid: u16) -> bool {
    let le = pid.to_le_bytes();
    let be = pid.to_be_bytes();
    payload.windows(2).any(|w| w == le || w == be)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ignores_unrelated_ble_devices() {
        let adv = AdvertisementInfo {
            local_name: Some("Random Headphones".into()),
            rssi: Some(-55),
            manufacturer_data: vec![(0x004C, vec![0x01, 0x02, 0x03])],
            service_uuids: vec![],
        };
        assert_eq!(classify_advertisement(&adv), None);
    }

    #[test]
    fn classifies_real_hardware_0553_manufacturer_payloads() {
        // Real capture for Joy-Con 2 (R): 010003 7e05 6620 ...
        let jc2r_payload = hex::decode("0100037e0566200001000000000000000f00000000000000").unwrap();
        let adv_r = AdvertisementInfo {
            local_name: None,
            manufacturer_data: vec![(NINTENDO_BLE_COMPANY_ID, jc2r_payload)],
            ..Default::default()
        };
        assert_eq!(
            classify_advertisement(&adv_r),
            Some(DeviceKind::JoyCon2Right)
        );

        // Real capture for Joy-Con 2 (L): 010003 7e05 6720 ...
        let jc2l_payload = hex::decode("0100037e0567200001000000000000000f00000000000000").unwrap();
        let adv_l = AdvertisementInfo {
            local_name: None,
            manufacturer_data: vec![(NINTENDO_BLE_COMPANY_ID, jc2l_payload)],
            ..Default::default()
        };
        assert_eq!(
            classify_advertisement(&adv_l),
            Some(DeviceKind::JoyCon2Left)
        );

        let adv_pro = AdvertisementInfo {
            manufacturer_data: vec![(NINTENDO_BLE_COMPANY_ID, vec![0x20, 0x69, 0x00])],
            ..Default::default()
        };
        assert_eq!(
            classify_advertisement(&adv_pro),
            Some(DeviceKind::ProController2)
        );
    }

    #[test]
    fn classifies_unknown_nintendo_ble_without_dropping_it() {
        let adv = AdvertisementInfo {
            manufacturer_data: vec![(NINTENDO_BLE_COMPANY_ID, vec![0xAA, 0xBB])],
            ..Default::default()
        };
        assert_eq!(classify_advertisement(&adv), Some(DeviceKind::Unknown));
    }

    #[test]
    fn classifies_by_primary_service_and_name() {
        let adv = AdvertisementInfo {
            local_name: Some("Joy-Con 2 (R)".into()),
            service_uuids: vec![PRIMARY_SERVICE],
            ..Default::default()
        };
        assert_eq!(classify_advertisement(&adv), Some(DeviceKind::JoyCon2Right));
    }

    #[test]
    fn bt_address_parses_converts_and_formats() {
        let addr = BtAddress::parse("48:f1:eb:85:11:5f").unwrap();
        assert_eq!(addr.to_string(), "48:F1:EB:85:11:5F");
        assert_eq!(addr.to_be_bytes(), [0x48, 0xF1, 0xEB, 0x85, 0x11, 0x5F]);
        assert_eq!(addr.to_le_bytes(), [0x5F, 0x11, 0x85, 0xEB, 0xF1, 0x48]);
        assert_eq!(
            BtAddress::from_le_bytes([0x5F, 0x11, 0x85, 0xEB, 0xF1, 0x48]),
            addr
        );
        assert_eq!(BtAddress::parse("48-F1-EB-85-11-5F").unwrap(), addr);
        assert!(BtAddress::ZERO.is_zero());
        assert!(!addr.is_zero());

        assert!(BtAddress::parse("48:F1-EB:85:11:5F").is_err());
        assert!(BtAddress::parse("48:F1:EB:85:11").is_err());
        assert!(BtAddress::parse("ZZ:F1:EB:85:11:5F").is_err());
    }

    #[test]
    fn parses_sync_pairing_vs_reconnect_and_wake_advertisements() {
        let sync_payload = hex::decode("0100037e0566200001000000000000000f00000000000000").unwrap();
        let adv_sync = AdvertisementInfo {
            manufacturer_data: vec![(NINTENDO_BLE_COMPANY_ID, sync_payload)],
            ..Default::default()
        };
        assert_eq!(
            parse_advertisement_mode(&adv_sync),
            AdvertisementMode::Pairing
        );

        let expected_host = BtAddress::parse("48:F1:EB:85:11:5F").unwrap();
        let reconnect_payload =
            hex::decode("0100037e0569200001005f1185ebf1480f00000000000000").unwrap();
        let adv_reconnect = AdvertisementInfo {
            manufacturer_data: vec![(NINTENDO_BLE_COMPANY_ID, reconnect_payload)],
            ..Default::default()
        };
        assert_eq!(
            classify_advertisement(&adv_reconnect),
            Some(DeviceKind::ProController2)
        );
        assert_eq!(
            parse_advertisement_mode(&adv_reconnect),
            AdvertisementMode::Reconnect {
                target_host: expected_host,
                wake_console: false,
            }
        );

        let wake_payload = hex::decode("0100037e0569200001815f1185ebf1480f00000000000000").unwrap();
        let adv_wake = AdvertisementInfo {
            manufacturer_data: vec![(NINTENDO_BLE_COMPANY_ID, wake_payload)],
            ..Default::default()
        };
        assert_eq!(
            parse_advertisement_mode(&adv_wake),
            AdvertisementMode::Reconnect {
                target_host: expected_host,
                wake_console: true,
            }
        );

        let short_adv = AdvertisementInfo {
            manufacturer_data: vec![(NINTENDO_BLE_COMPANY_ID, vec![0x20, 0x69, 0x00])],
            ..Default::default()
        };
        assert_eq!(
            parse_advertisement_mode(&short_adv),
            AdvertisementMode::Unknown
        );
    }
}
