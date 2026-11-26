//! Verified BLE input report decoders (`0x07`, `0x08`, `0x09`) and tentative `0x05` parser.

use crate::device::{Buttons, DeviceKind, StickRaw};
use crate::uuid::kind_from_input_uuid;
use thiserror::Error;
use uuid::Uuid;

/// Minimum length (bytes) required to decode Common Input Report `0x05` (`0x00..=0x0F`).
pub const MIN_COMMON_INPUT_LEN: usize = 0x10;

/// Minimum length (bytes) required for Joy-Con 2 (L) (`0x07`) and (R) (`0x08`) BLE input reports.
pub const MIN_JOYCON2_REPORT_LEN: usize = 0x08;

/// Minimum length (bytes) required for Pro Controller 2 (`0x09`) BLE input reports.
pub const MIN_PROCON2_REPORT_LEN: usize = 0x0B;

/// Errors returned while decoding binary controller payloads or capture hex strings.
#[derive(Debug, Error, Clone, PartialEq, Eq)]
pub enum ProtocolError {
    #[error("payload too short: expected at least {expected} bytes, got {actual}")]
    PayloadTooShort { expected: usize, actual: usize },
    #[error("invalid hex payload in capture record: {0}")]
    InvalidHex(String),
    #[error("unsupported or unknown device kind for input decoding: {0}")]
    UnsupportedDeviceKind(DeviceKind),
}

/// Power and battery telemetry parsed from byte `0x01` of `0x07`/`0x08`/`0x09` reports.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct PowerInfo {
    /// Whether external USB/rail power is detected (`bit 0`).
    pub external_power: bool,
    /// Whether the battery is actively charging (`bit 1`).
    pub charging: bool,
    /// Coarse battery level indicator (`0..=9`, `bits 2..=5`).
    pub battery_level: u8,
    /// Raw `0x01` byte value for diagnostics.
    pub raw: u8,
}

impl PowerInfo {
    /// Decodes power telemetry from byte `0x01`.
    #[must_use]
    pub const fn from_byte(raw: u8) -> Self {
        Self {
            external_power: (raw & 0x01) != 0,
            charging: (raw & 0x02) != 0,
            battery_level: (raw >> 2) & 0x0F,
            raw,
        }
    }
}

/// Verified decoded input report produced from BLE notifications `0x07`, `0x08`, or `0x09`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct DecodedInputReport {
    pub kind: DeviceKind,
    pub report_id: u8,
    pub packet_counter: u8,
    pub power: PowerInfo,
    pub buttons: Buttons,
    pub left_stick: Option<StickRaw>,
    pub right_stick: Option<StickRaw>,
}

/// Decodes a BLE notification payload using `characteristic` (or `fallback_kind` if generic).
pub fn decode_input_report(
    characteristic: Uuid,
    fallback_kind: DeviceKind,
    payload: &[u8],
) -> Result<DecodedInputReport, ProtocolError> {
    let kind = match kind_from_input_uuid(characteristic) {
        DeviceKind::Unknown => fallback_kind,
        detected => detected,
    };

    match kind {
        DeviceKind::JoyCon2Left => decode_joycon2_left(payload),
        DeviceKind::JoyCon2Right => decode_joycon2_right(payload),
        DeviceKind::ProController2 => decode_procon2(payload),
        DeviceKind::Unknown => Err(ProtocolError::UnsupportedDeviceKind(kind)),
    }
}

/// Decodes Joy-Con 2 (L) input notification (`cc1bbbb5-...`, Report `0x07`).
pub fn decode_joycon2_left(payload: &[u8]) -> Result<DecodedInputReport, ProtocolError> {
    if payload.len() < MIN_JOYCON2_REPORT_LEN {
        return Err(ProtocolError::PayloadTooShort {
            expected: MIN_JOYCON2_REPORT_LEN,
            actual: payload.len(),
        });
    }

    let b2 = payload[0x02];
    let b3 = payload[0x03];
    let buttons = decode_left_half_byte(b2) | decode_jc2l_extra_byte(b3);
    let left_stick = Some(unpack_stick_12bit([
        payload[0x05],
        payload[0x06],
        payload[0x07],
    ]));

    Ok(DecodedInputReport {
        kind: DeviceKind::JoyCon2Left,
        report_id: 0x07,
        packet_counter: payload[0x00],
        power: PowerInfo::from_byte(payload[0x01]),
        buttons,
        left_stick,
        right_stick: None,
    })
}

/// Decodes Joy-Con 2 (R) input notification (`d5a9e01e-...`, Report `0x08`).
pub fn decode_joycon2_right(payload: &[u8]) -> Result<DecodedInputReport, ProtocolError> {
    if payload.len() < MIN_JOYCON2_REPORT_LEN {
        return Err(ProtocolError::PayloadTooShort {
            expected: MIN_JOYCON2_REPORT_LEN,
            actual: payload.len(),
        });
    }

    let b2 = payload[0x02];
    let b3 = payload[0x03];
    let buttons = decode_right_half_byte(b2) | decode_jc2r_extra_byte(b3);
    let right_stick = Some(unpack_stick_12bit([
        payload[0x05],
        payload[0x06],
        payload[0x07],
    ]));

    Ok(DecodedInputReport {
        kind: DeviceKind::JoyCon2Right,
        report_id: 0x08,
        packet_counter: payload[0x00],
        power: PowerInfo::from_byte(payload[0x01]),
        buttons,
        left_stick: None,
        right_stick,
    })
}

/// Decodes Pro Controller 2 input notification (`7492866c-...`, Report `0x09`).
pub fn decode_procon2(payload: &[u8]) -> Result<DecodedInputReport, ProtocolError> {
    if payload.len() < MIN_PROCON2_REPORT_LEN {
        return Err(ProtocolError::PayloadTooShort {
            expected: MIN_PROCON2_REPORT_LEN,
            actual: payload.len(),
        });
    }

    let b2 = payload[0x02];
    let b3 = payload[0x03];
    let b4 = payload[0x04];
    let buttons =
        decode_right_half_byte(b2) | decode_left_half_byte(b3) | decode_procon2_extra_byte(b4);

    let left_stick = Some(unpack_stick_12bit([
        payload[0x05],
        payload[0x06],
        payload[0x07],
    ]));
    let right_stick = Some(unpack_stick_12bit([
        payload[0x08],
        payload[0x09],
        payload[0x0A],
    ]));

    Ok(DecodedInputReport {
        kind: DeviceKind::ProController2,
        report_id: 0x09,
        packet_counter: payload[0x00],
        power: PowerInfo::from_byte(payload[0x01]),
        buttons,
        left_stick,
        right_stick,
    })
}

#[inline]
fn decode_left_half_byte(b: u8) -> Buttons {
    let mut out = Buttons::empty();
    if b & 0x01 != 0 {
        out |= Buttons::DPAD_DOWN;
    }
    if b & 0x02 != 0 {
        out |= Buttons::DPAD_RIGHT;
    }
    if b & 0x04 != 0 {
        out |= Buttons::DPAD_LEFT;
    }
    if b & 0x08 != 0 {
        out |= Buttons::DPAD_UP;
    }
    if b & 0x10 != 0 {
        out |= Buttons::L;
    }
    if b & 0x20 != 0 {
        out |= Buttons::ZL;
    }
    if b & 0x40 != 0 {
        out |= Buttons::MINUS;
    }
    if b & 0x80 != 0 {
        out |= Buttons::L3;
    }
    out
}

#[inline]
fn decode_right_half_byte(b: u8) -> Buttons {
    let mut out = Buttons::empty();
    if b & 0x01 != 0 {
        out |= Buttons::B;
    }
    if b & 0x02 != 0 {
        out |= Buttons::A;
    }
    if b & 0x04 != 0 {
        out |= Buttons::Y;
    }
    if b & 0x08 != 0 {
        out |= Buttons::X;
    }
    if b & 0x10 != 0 {
        out |= Buttons::R;
    }
    if b & 0x20 != 0 {
        out |= Buttons::ZR;
    }
    if b & 0x40 != 0 {
        out |= Buttons::PLUS;
    }
    if b & 0x80 != 0 {
        out |= Buttons::R3;
    }
    out
}

#[inline]
fn decode_jc2l_extra_byte(b: u8) -> Buttons {
    let mut out = Buttons::empty();
    if b & 0x01 != 0 {
        out |= Buttons::CAPTURE;
    }
    if b & 0x40 != 0 {
        out |= Buttons::SL;
    }
    if b & 0x80 != 0 {
        out |= Buttons::SR;
    }
    out
}

#[inline]
fn decode_jc2r_extra_byte(b: u8) -> Buttons {
    let mut out = Buttons::empty();
    if b & 0x01 != 0 {
        out |= Buttons::HOME;
    }
    if b & 0x10 != 0 {
        out |= Buttons::C;
    }
    if b & 0x40 != 0 {
        out |= Buttons::SL;
    }
    if b & 0x80 != 0 {
        out |= Buttons::SR;
    }
    out
}

#[inline]
fn decode_procon2_extra_byte(b: u8) -> Buttons {
    let mut out = Buttons::empty();
    if b & 0x01 != 0 {
        out |= Buttons::HOME;
    }
    if b & 0x02 != 0 {
        out |= Buttons::CAPTURE;
    }
    if b & 0x04 != 0 {
        out |= Buttons::GR;
    }
    if b & 0x08 != 0 {
        out |= Buttons::GL;
    }
    if b & 0x10 != 0 {
        out |= Buttons::C;
    }
    out
}

/// Raw 6-axis IMU + temperature block located at offset `0x2A..0x3C` when enabled on Report `0x05`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ImuRawBlock {
    pub timestamp: u32,
    pub temperature: i16,
    pub accel: [i16; 3],
    pub gyro: [i16; 3],
}

/// Decoded fields from the tentative Common Input Report (`0x05`, `ab7de9be-...fd2`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct CommonInputReport {
    pub packet_counter: u32,
    pub button_bytes: [u8; 4],
    pub left_stick_raw: StickRaw,
    pub right_stick_raw: StickRaw,
    pub mouse_raw: Option<[u8; 8]>,
    pub magnetometer_raw: Option<[i16; 3]>,
    pub battery_voltage_mv: Option<u16>,
    pub charging_state: Option<u8>,
    pub battery_current: Option<i16>,
    pub imu_raw: Option<ImuRawBlock>,
}

impl CommonInputReport {
    /// Parses a tentative Common Input Report (`0x05`) slice.
    pub fn parse(payload: &[u8]) -> Result<Self, ProtocolError> {
        if payload.len() < MIN_COMMON_INPUT_LEN {
            return Err(ProtocolError::PayloadTooShort {
                expected: MIN_COMMON_INPUT_LEN,
                actual: payload.len(),
            });
        }

        let packet_counter = read_u32_le(payload, 0x00);
        let button_bytes = [payload[0x04], payload[0x05], payload[0x06], payload[0x07]];
        let left_stick_raw = unpack_stick_12bit([payload[0x0A], payload[0x0B], payload[0x0C]]);
        let right_stick_raw = unpack_stick_12bit([payload[0x0D], payload[0x0E], payload[0x0F]]);

        let mouse_raw = (payload.len() >= 0x18).then(|| {
            let mut buf = [0u8; 8];
            buf.copy_from_slice(&payload[0x10..0x18]);
            buf
        });

        let magnetometer_raw = (payload.len() >= 0x1F).then(|| {
            [
                read_i16_le(payload, 0x19),
                read_i16_le(payload, 0x1B),
                read_i16_le(payload, 0x1D),
            ]
        });

        let battery_voltage_mv = (payload.len() >= 0x21).then(|| read_u16_le(payload, 0x1F));
        let charging_state = (payload.len() >= 0x22).then(|| payload[0x21]);
        let battery_current = (payload.len() >= 0x24).then(|| read_i16_le(payload, 0x22));

        let imu_raw = (payload.len() >= 0x3C).then(|| ImuRawBlock {
            timestamp: read_u32_le(payload, 0x2A),
            temperature: read_i16_le(payload, 0x2E),
            accel: [
                read_i16_le(payload, 0x30),
                read_i16_le(payload, 0x32),
                read_i16_le(payload, 0x34),
            ],
            gyro: [
                read_i16_le(payload, 0x36),
                read_i16_le(payload, 0x38),
                read_i16_le(payload, 0x3A),
            ],
        });

        Ok(Self {
            packet_counter,
            button_bytes,
            left_stick_raw,
            right_stick_raw,
            mouse_raw,
            magnetometer_raw,
            battery_voltage_mv,
            charging_state,
            battery_current,
            imu_raw,
        })
    }
}

/// Unpacks 3 bytes into two 12-bit stick axes (`0..=4095`, centered near `0x800`).
#[must_use]
pub const fn unpack_stick_12bit(bytes: [u8; 3]) -> StickRaw {
    let b0 = bytes[0] as u16;
    let b1 = bytes[1] as u16;
    let b2 = bytes[2] as u16;
    StickRaw {
        x: b0 | ((b1 & 0x0F) << 8),
        y: (b1 >> 4) | (b2 << 4),
    }
}

#[inline]
fn read_u16_le(buf: &[u8], offset: usize) -> u16 {
    u16::from_le_bytes([buf[offset], buf[offset + 1]])
}

#[inline]
fn read_i16_le(buf: &[u8], offset: usize) -> i16 {
    i16::from_le_bytes([buf[offset], buf[offset + 1]])
}

#[inline]
fn read_u32_le(buf: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes([
        buf[offset],
        buf[offset + 1],
        buf[offset + 2],
        buf[offset + 3],
    ])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::uuid::{INPUT_JOYCON2_L, INPUT_JOYCON2_R, INPUT_PROCON2};

    #[test]
    fn unpacks_12bit_stick_center_and_extremes() {
        assert_eq!(
            unpack_stick_12bit([0x00, 0x08, 0x80]),
            StickRaw { x: 2048, y: 2048 }
        );
        assert_eq!(
            unpack_stick_12bit([0xFF, 0x0F, 0x00]),
            StickRaw { x: 4095, y: 0 }
        );
        assert_eq!(
            unpack_stick_12bit([0x00, 0xF0, 0xFF]),
            StickRaw { x: 0, y: 4095 }
        );
    }

    #[test]
    fn rejects_too_short_payload_without_panicking() {
        let err = CommonInputReport::parse(&[0u8; 8]).unwrap_err();
        assert_eq!(
            err,
            ProtocolError::PayloadTooShort {
                expected: MIN_COMMON_INPUT_LEN,
                actual: 8,
            }
        );

        let err2 = decode_joycon2_left(&[0u8; 7]).unwrap_err();
        assert_eq!(
            err2,
            ProtocolError::PayloadTooShort {
                expected: MIN_JOYCON2_REPORT_LEN,
                actual: 7,
            }
        );

        let err3 = decode_procon2(&[0u8; 10]).unwrap_err();
        assert_eq!(
            err3,
            ProtocolError::PayloadTooShort {
                expected: MIN_PROCON2_REPORT_LEN,
                actual: 10,
            }
        );
    }

    #[test]
    fn decodes_joycon2_left_and_right_reports() {
        let mut jc_l = [0u8; 63];
        jc_l[0] = 2;
        jc_l[1] = 0x0c; // battery level 3
        jc_l[2] = 0x28; // ZL (0x20) + DpadUp (0x08)
        jc_l[3] = 0xC1; // SL (0x40) + SR (0x80) + Capture (0x01)
        jc_l[5..8].copy_from_slice(&[0xd3, 0xe7, 0x85]);
        let decoded_l = decode_input_report(INPUT_JOYCON2_L, DeviceKind::Unknown, &jc_l).unwrap();
        assert_eq!(decoded_l.kind, DeviceKind::JoyCon2Left);
        assert_eq!(decoded_l.power.battery_level, 3);
        assert_eq!(
            decoded_l.buttons,
            Buttons::ZL | Buttons::DPAD_UP | Buttons::SL | Buttons::SR | Buttons::CAPTURE
        );
        assert!(decoded_l.left_stick.is_some());
        assert!(decoded_l.right_stick.is_none());

        let mut jc_r = [0u8; 63];
        jc_r[0] = 3;
        jc_r[1] = 0x0c;
        jc_r[2] = 0x02; // A
        jc_r[3] = 0x11; // C (0x10) + Home (0x01)
        jc_r[5..8].copy_from_slice(&[0x4c, 0x18, 0x7b]);
        let decoded_r = decode_input_report(INPUT_JOYCON2_R, DeviceKind::Unknown, &jc_r).unwrap();
        assert_eq!(decoded_r.kind, DeviceKind::JoyCon2Right);
        assert_eq!(decoded_r.buttons, Buttons::A | Buttons::C | Buttons::HOME);
        assert!(decoded_r.left_stick.is_none());
        assert!(decoded_r.right_stick.is_some());
    }

    #[test]
    fn decodes_procon2_including_c_gl_gr() {
        let mut pro = [0u8; 63];
        pro[0] = 5;
        pro[1] = 0x18; // battery level 6
        pro[2] = 0x22; // A (0x02) + ZR (0x20)
        pro[3] = 0x14; // DpadLeft (0x04) + L (0x10)
        pro[4] = 0x1F; // Home + Capture + GR + GL + C
        pro[5..8].copy_from_slice(&[0x2b, 0x18, 0x8b]);
        pro[8..11].copy_from_slice(&[0x35, 0x48, 0x80]);

        let decoded = decode_input_report(INPUT_PROCON2, DeviceKind::Unknown, &pro).unwrap();
        assert_eq!(decoded.kind, DeviceKind::ProController2);
        assert_eq!(decoded.power.battery_level, 6);
        assert_eq!(
            decoded.buttons,
            Buttons::A
                | Buttons::ZR
                | Buttons::DPAD_LEFT
                | Buttons::L
                | Buttons::HOME
                | Buttons::CAPTURE
                | Buttons::GR
                | Buttons::GL
                | Buttons::C
        );
        assert!(decoded.left_stick.is_some());
        assert!(decoded.right_stick.is_some());
    }

    #[test]
    fn parses_full_63_byte_common_report_layout() {
        let mut buf = [0u8; 63];
        buf[0x00..0x04].copy_from_slice(&42u32.to_le_bytes());
        buf[0x04..0x08].copy_from_slice(&[0x01, 0x02, 0x04, 0x08]);
        buf[0x0A..0x0D].copy_from_slice(&[0x00, 0x08, 0x80]);
        buf[0x0D..0x10].copy_from_slice(&[0xFF, 0x0F, 0x00]);
        buf[0x1F..0x21].copy_from_slice(&3950u16.to_le_bytes());
        buf[0x21] = 1;
        buf[0x30..0x32].copy_from_slice(&4096i16.to_le_bytes());
        buf[0x36..0x38].copy_from_slice(&(-125i16).to_le_bytes());

        let parsed = CommonInputReport::parse(&buf).expect("valid 63-byte report");
        assert_eq!(parsed.packet_counter, 42);
        assert_eq!(parsed.button_bytes, [0x01, 0x02, 0x04, 0x08]);
        assert_eq!(parsed.left_stick_raw, StickRaw { x: 2048, y: 2048 });
        assert_eq!(parsed.right_stick_raw, StickRaw { x: 4095, y: 0 });
        assert_eq!(parsed.battery_voltage_mv, Some(3950));
        assert_eq!(parsed.charging_state, Some(1));
        let imu = parsed.imu_raw.expect("imu present");
        assert_eq!(imu.accel[0], 4096);
        assert_eq!(imu.gyro[0], -125);
    }
}
