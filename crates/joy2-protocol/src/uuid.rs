//! Switch 2 BLE GATT service and characteristic UUID constants.

use crate::device::DeviceKind;
use uuid::{Uuid, uuid};

/// Primary vendor BLE GATT service UUID for Switch 2 controllers.
pub const PRIMARY_SERVICE: Uuid = uuid!("ab7de9be-89fe-49ad-828f-118f09df7fd0");

/// Common input notification characteristic (Report `0x05`).
pub const INPUT_COMMON: Uuid = uuid!("ab7de9be-89fe-49ad-828f-118f09df7fd2");

/// Joy-Con 2 (L) specific input notification characteristic (Report `0x07`, verified).
pub const INPUT_JOYCON2_L: Uuid = uuid!("cc1bbbb5-7354-4d32-a716-a81cb241a32a");

/// Joy-Con 2 (R) specific input notification characteristic (Report `0x08`, verified).
pub const INPUT_JOYCON2_R: Uuid = uuid!("d5a9e01e-2ffc-4cca-b20c-8b67142bf442");

/// Pro Controller 2 specific input notification characteristic (Report `0x09`, verified).
pub const INPUT_PROCON2: Uuid = uuid!("7492866c-ec3e-4619-8258-32755ffcc0f8");

/// Pro Controller 2 extended input + headset audio notification characteristic (`[コミュニティ知見]`, FW 2.0.0+).
pub const INPUT_PROCON2_HEADSET: Uuid = uuid!("7492866c-ec3e-4619-8258-32755ffcc0f9");

/// Secondary GATT service present on Switch 2 controllers (associated with headset audio endpoints on ProCon 2).
pub const HEADSET_AUDIO_SERVICE: Uuid = uuid!("00c5af5d-1964-4e30-8f51-1956f96bd280");

/// Secondary audio service characteristic 1 (`READ`).
pub const HEADSET_AUDIO_CHAR_1: Uuid = uuid!("00c5af5d-1964-4e30-8f51-1956f96bd281");

/// Secondary audio service characteristic 2 (`WRITE`).
pub const HEADSET_AUDIO_CHAR_2: Uuid = uuid!("00c5af5d-1964-4e30-8f51-1956f96bd282");

/// Secondary audio service characteristic 3 (`READ`).
pub const HEADSET_AUDIO_CHAR_3: Uuid = uuid!("00c5af5d-1964-4e30-8f51-1956f96bd283");

/// Command write characteristic (`WriteWithoutResponse`).
pub const COMMAND_WRITE: Uuid = uuid!("649d4ac9-8eb7-4e6c-af44-1ea54fe5f005");

/// Command / SPI flash response notification characteristic (`Notify`, verified on JC2(L)).
pub const COMMAND_RESPONSE: Uuid = uuid!("c765a961-d9d8-4d36-a20a-5315b111836a");

/// Large command / OTA transfer characteristic (`WriteWithoutResponse`).
pub const LARGE_COMMAND_WRITE: Uuid = uuid!("4147423d-fdae-4df7-a4f7-d23e5df59f8d");

/// Output (HD Rumble 2 + command) characteristic for Joy-Con 2 (L) (`WriteWithoutResponse`).
pub const OUTPUT_JOYCON2_L: Uuid = uuid!("ce49a830-dced-48ae-931e-c8cf88aadbea");

/// Dedicated vibration output characteristic for Joy-Con 2 (L) (`WriteWithoutResponse`).
pub const RUMBLE_JOYCON2_L: Uuid = uuid!("289326cb-a471-485d-a8f4-240c14f18241");

/// Output (HD Rumble 2 + command) characteristic for Joy-Con 2 (R).
pub const OUTPUT_JOYCON2_R: Uuid = uuid!("65a724b3-f1e7-4a61-8078-a342376b27ff");

/// Dedicated vibration output characteristic for Joy-Con 2 (R) (`WriteWithoutResponse`, `` `[実機検証済み]` ``).
pub const RUMBLE_JOYCON2_R: Uuid = uuid!("fa19b0fb-cd1f-46a7-84a1-bbb09e00c149");

/// Output (HD Rumble 2 + command) characteristic for Pro Controller 2.
pub const OUTPUT_PROCON2: Uuid = uuid!("3dacbc7e-6955-40b5-8eaf-6f9809e8b379");

/// Dedicated vibration output characteristic for Pro Controller 2 (`WriteWithoutResponse`, `` `[コミュニティ知見・要実機検証]` ``).
pub const RUMBLE_PROCON2: Uuid = uuid!("cc483f51-9258-427d-a939-630c31f72b05");

/// Output (HD Rumble 2 + command) characteristic for NSO GameCube Controller.
pub const OUTPUT_GC: Uuid = uuid!("af95885e-44b3-4a24-9cf0-483cc129469a");

/// Dedicated vibration output characteristic for NSO GameCube Controller (`WriteWithoutResponse`, `` `[コミュニティ知見・要実機検証]` ``).
pub const RUMBLE_GC: Uuid = uuid!("3f8fb670-ab25-45bf-b540-38c72834d064");

/// Returns all known Switch 2 input notification characteristic UUIDs.
#[must_use]
pub const fn known_input_uuids() -> [Uuid; 5] {
    [
        INPUT_COMMON,
        INPUT_JOYCON2_L,
        INPUT_JOYCON2_R,
        INPUT_PROCON2,
        INPUT_PROCON2_HEADSET,
    ]
}

/// Returns `true` if `uuid` matches any known Switch 2 input notification characteristic.
#[must_use]
pub fn is_known_input_uuid(uuid: Uuid) -> bool {
    known_input_uuids().contains(&uuid)
}

/// Returns the preferred model-specific input notification characteristic UUID for `kind`.
#[must_use]
pub const fn input_uuid_for(kind: DeviceKind) -> Option<Uuid> {
    match kind {
        DeviceKind::JoyCon2Left => Some(INPUT_JOYCON2_L),
        DeviceKind::JoyCon2Right => Some(INPUT_JOYCON2_R),
        DeviceKind::ProController2 => Some(INPUT_PROCON2),
        DeviceKind::Unknown => None,
    }
}

/// Maps a model-specific input notification UUID back to its [`DeviceKind`].
#[must_use]
pub fn kind_from_input_uuid(uuid: Uuid) -> DeviceKind {
    if uuid == INPUT_JOYCON2_L {
        DeviceKind::JoyCon2Left
    } else if uuid == INPUT_JOYCON2_R {
        DeviceKind::JoyCon2Right
    } else if uuid == INPUT_PROCON2 || uuid == INPUT_PROCON2_HEADSET {
        DeviceKind::ProController2
    } else {
        DeviceKind::Unknown
    }
}

/// Returns the output characteristic UUID for a known [`DeviceKind`], if any.
#[must_use]
pub const fn output_uuid_for(kind: DeviceKind) -> Option<Uuid> {
    match kind {
        DeviceKind::JoyCon2Left => Some(OUTPUT_JOYCON2_L),
        DeviceKind::JoyCon2Right => Some(OUTPUT_JOYCON2_R),
        DeviceKind::ProController2 => Some(OUTPUT_PROCON2),
        DeviceKind::Unknown => None,
    }
}

/// Returns the dedicated HD Rumble 2 output characteristic UUID (`0x0012`) for `kind`, if any.
///
/// (`RUMBLE_JOYCON2_L` / `RUMBLE_JOYCON2_R`: `` `[実機検証済み]` ``, `RUMBLE_PROCON2`: `` `[コミュニティ知見・要実機検証]` ``)
#[must_use]
pub const fn rumble_uuid_for(kind: DeviceKind) -> Option<Uuid> {
    match kind {
        DeviceKind::JoyCon2Left => Some(RUMBLE_JOYCON2_L),
        DeviceKind::JoyCon2Right => Some(RUMBLE_JOYCON2_R),
        DeviceKind::ProController2 => Some(RUMBLE_PROCON2),
        DeviceKind::Unknown => None,
    }
}

/// Infers the [`DeviceKind`] from discovered GATT characteristic UUIDs.
///
/// Prioritizes device-specific input characteristics over output characteristics,
/// since output UUIDs may be shared across the primary service on some controllers.
#[must_use]
pub fn infer_kind_from_characteristics(uuids: &[Uuid]) -> DeviceKind {
    if uuids.contains(&INPUT_JOYCON2_L) {
        DeviceKind::JoyCon2Left
    } else if uuids.contains(&INPUT_JOYCON2_R) {
        DeviceKind::JoyCon2Right
    } else if uuids.contains(&INPUT_PROCON2) || uuids.contains(&INPUT_PROCON2_HEADSET) {
        DeviceKind::ProController2
    } else if uuids.contains(&OUTPUT_JOYCON2_L) || uuids.contains(&RUMBLE_JOYCON2_L) {
        DeviceKind::JoyCon2Left
    } else if uuids.contains(&OUTPUT_JOYCON2_R) || uuids.contains(&RUMBLE_JOYCON2_R) {
        DeviceKind::JoyCon2Right
    } else if uuids.contains(&OUTPUT_PROCON2) || uuids.contains(&RUMBLE_PROCON2) {
        DeviceKind::ProController2
    } else {
        DeviceKind::Unknown
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn infer_device_kind_prioritizes_input_uuids() {
        assert_eq!(
            infer_kind_from_characteristics(&[INPUT_COMMON, INPUT_JOYCON2_L]),
            DeviceKind::JoyCon2Left
        );
        assert_eq!(
            infer_kind_from_characteristics(&[OUTPUT_JOYCON2_L, COMMAND_RESPONSE]),
            DeviceKind::JoyCon2Left
        );
        assert_eq!(
            infer_kind_from_characteristics(&[RUMBLE_JOYCON2_L]),
            DeviceKind::JoyCon2Left
        );
        assert_eq!(
            infer_kind_from_characteristics(&[RUMBLE_JOYCON2_R]),
            DeviceKind::JoyCon2Right
        );
        assert_eq!(
            infer_kind_from_characteristics(&[RUMBLE_PROCON2]),
            DeviceKind::ProController2
        );
        assert_eq!(
            infer_kind_from_characteristics(&[INPUT_COMMON, INPUT_JOYCON2_R, OUTPUT_JOYCON2_R]),
            DeviceKind::JoyCon2Right
        );
        assert_eq!(
            infer_kind_from_characteristics(&[INPUT_COMMON, INPUT_PROCON2, OUTPUT_PROCON2]),
            DeviceKind::ProController2
        );
        assert_eq!(
            infer_kind_from_characteristics(&[INPUT_COMMON]),
            DeviceKind::Unknown
        );
    }

    #[test]
    fn input_and_output_uuid_helpers_work() {
        assert_eq!(
            input_uuid_for(DeviceKind::JoyCon2Left),
            Some(INPUT_JOYCON2_L)
        );
        assert_eq!(
            kind_from_input_uuid(INPUT_JOYCON2_R),
            DeviceKind::JoyCon2Right
        );
        assert_eq!(
            output_uuid_for(DeviceKind::JoyCon2Left),
            Some(OUTPUT_JOYCON2_L)
        );
        assert_eq!(
            output_uuid_for(DeviceKind::JoyCon2Right),
            Some(OUTPUT_JOYCON2_R)
        );
        assert_eq!(
            output_uuid_for(DeviceKind::ProController2),
            Some(OUTPUT_PROCON2)
        );
        assert_eq!(
            rumble_uuid_for(DeviceKind::JoyCon2Left),
            Some(RUMBLE_JOYCON2_L)
        );
        assert_eq!(
            rumble_uuid_for(DeviceKind::JoyCon2Right),
            Some(RUMBLE_JOYCON2_R)
        );
        assert_eq!(
            rumble_uuid_for(DeviceKind::ProController2),
            Some(RUMBLE_PROCON2)
        );
        assert_eq!(rumble_uuid_for(DeviceKind::Unknown), None);
        assert!(is_known_input_uuid(INPUT_COMMON));
        assert!(is_known_input_uuid(INPUT_PROCON2));
        assert!(is_known_input_uuid(INPUT_PROCON2_HEADSET));
        assert_eq!(
            kind_from_input_uuid(INPUT_PROCON2_HEADSET),
            DeviceKind::ProController2
        );
        assert_eq!(
            infer_kind_from_characteristics(&[INPUT_PROCON2_HEADSET]),
            DeviceKind::ProController2
        );
        assert!(!is_known_input_uuid(COMMAND_WRITE));
        assert!(!is_known_input_uuid(COMMAND_RESPONSE));
    }
}
