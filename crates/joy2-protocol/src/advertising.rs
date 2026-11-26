//! BLE advertisement classification for Switch 2 controllers.

use crate::device::DeviceKind;
use crate::uuid::PRIMARY_SERVICE;
use uuid::Uuid;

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
}
