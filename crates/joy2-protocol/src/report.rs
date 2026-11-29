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

/// Byte length of the Switch 2 packed 3-sample Motion/IMU block (`0x28` = 40 bytes = 320 bits).
pub const MOTION_BLOCK_LEN: usize = 0x28;

/// Sensor-active flag bit in the report status byte (`0x08` on JC2L/R, `0x0B` on ProCon 2: `0x30` idle -> `0x38` active).
pub const SENSOR_FLAG_ACTIVE: u8 = 0x08;

/// Optical mouse surface quality sentinel indicating the sensor is lifted or sees no surface.
pub const MOUSE_SURFACE_LIFTED: u8 = 0xFF;

/// Calibrated default surface-contact threshold (`surface_quality < threshold` = on surface).
///
/// Verified on Joy-Con 2 (L) and (R) hardware: `0x04..=0x26` while resting/sliding on a desk,
/// `0x4d..=0x5e` during near-hand hover, and `0x76..=0xFF` when lifted away from surfaces.
pub const DEFAULT_MOUSE_LIFT_THRESHOLD: u8 = 0x40;

/// Errors returned while decoding binary controller payloads or capture hex strings.
#[derive(Debug, Error, Clone, PartialEq, Eq)]
pub enum ProtocolError {
    #[error("payload too short: expected at least {expected} bytes, got {actual}")]
    PayloadTooShort { expected: usize, actual: usize },
    #[error("invalid hex payload in capture record: {0}")]
    InvalidHex(String),
    #[error(
        "unexpected command response header (cmd={cmd:#04x}, dir={dir:#04x}, subcmd={subcmd:#04x})"
    )]
    UnexpectedResponseHeader { cmd: u8, dir: u8, subcmd: u8 },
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

/// Raw optical mouse sensor telemetry decoded from Joy-Con 2 reports (`0x09..=0x0D`, 5 bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct MouseRaw {
    /// Relative horizontal displacement (`+dx` = right on desk for both L and R).
    pub dx: i16,
    /// Relative vertical displacement (`+dy` = toward user / screen-down for both L and R).
    pub dy: i16,
    /// Surface distance/quality (`0x04..=0x26` on desk, `0x76..=0xFF` hovering/lifted).
    pub surface_quality: u8,
}

impl MouseRaw {
    /// Returns `true` when `surface_quality` is below [`DEFAULT_MOUSE_LIFT_THRESHOLD`] (`0x40`).
    #[must_use]
    pub const fn is_on_surface(self) -> bool {
        self.surface_quality < DEFAULT_MOUSE_LIFT_THRESHOLD
    }
}

/// Single IMU sample within [`MotionBlockRaw`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ImuSampleRaw {
    /// Linear acceleration `(X, Y, Z)` scaled so `4096 = 1 G`.
    pub accel: [i16; 3],
    /// Angular velocity `(X, Y, Z)` in raw gyroscope units (present for samples 1 and 2).
    pub gyro: Option<[i16; 3]>,
}

/// Verified 320-bit (`0x28` = 40-byte) packed 3-sample Motion/IMU block.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct MotionBlockRaw {
    pub timestamp_ms: u16,
    pub delta_ms: u16,
    pub format: u8,
    pub flags: u8,
    pub gyro_integral: [i32; 3],
    pub samples: [ImuSampleRaw; 3],
}

impl MotionBlockRaw {
    /// Parses a 40-byte (`0x28`) LSB-first packed Motion/IMU block.
    pub fn parse(block: &[u8]) -> Result<Self, ProtocolError> {
        if block.len() < MOTION_BLOCK_LEN {
            return Err(ProtocolError::PayloadTooShort {
                expected: MOTION_BLOCK_LEN,
                actual: block.len(),
            });
        }

        let timestamp_ms = read_bits_u32(block, 0, 12) as u16;
        let delta_ms = read_bits_u32(block, 12, 12) as u16;
        let format = read_bits_u32(block, 24, 8) as u8;
        let flags = read_bits_u32(block, 32, 5) as u8;

        let gyro_integral = [
            read_bits_i32(block, 37, 21),
            read_bits_i32(block, 58, 21),
            read_bits_i32(block, 79, 21),
        ];

        let s0_accel = [
            read_bits_i32(block, 100, 14) as i16,
            read_bits_i32(block, 114, 14) as i16,
            read_bits_i32(block, 128, 14) as i16,
        ];
        let s1_gyro = [
            read_bits_i32(block, 142, 16) as i16,
            read_bits_i32(block, 158, 16) as i16,
            read_bits_i32(block, 174, 16) as i16,
        ];
        // Sample 1 accel uses 13-bit signed integers at half sensitivity; scale by 2 to match 4096 = 1 G.
        let s1_accel = [
            (read_bits_i32(block, 190, 13) * 2) as i16,
            (read_bits_i32(block, 203, 13) * 2) as i16,
            (read_bits_i32(block, 216, 13) * 2) as i16,
        ];
        let s2_gyro = [
            read_bits_i32(block, 229, 16) as i16,
            read_bits_i32(block, 245, 16) as i16,
            read_bits_i32(block, 261, 16) as i16,
        ];
        let s2_accel = [
            read_bits_i32(block, 277, 14) as i16,
            read_bits_i32(block, 291, 14) as i16,
            read_bits_i32(block, 305, 14) as i16,
        ];

        Ok(Self {
            timestamp_ms,
            delta_ms,
            format,
            flags,
            gyro_integral,
            samples: [
                ImuSampleRaw {
                    accel: s0_accel,
                    gyro: None,
                },
                ImuSampleRaw {
                    accel: s1_accel,
                    gyro: Some(s1_gyro),
                },
                ImuSampleRaw {
                    accel: s2_accel,
                    gyro: Some(s2_gyro),
                },
            ],
        })
    }

    /// Returns the newest acceleration sample (`samples[2].accel`).
    #[must_use]
    pub const fn latest_accel(&self) -> [i16; 3] {
        self.samples[2].accel
    }

    /// Returns the newest angular velocity sample (`samples[2].gyro`).
    #[must_use]
    pub const fn latest_gyro(&self) -> [i16; 3] {
        match self.samples[2].gyro {
            Some(g) => g,
            None => [0, 0, 0],
        }
    }

    /// Computes the signed 21-bit wrapping difference `self.gyro_integral - previous.gyro_integral`.
    #[must_use]
    pub fn gyro_integral_delta(&self, previous: &Self) -> [i32; 3] {
        const MOD: i32 = 1 << 21;
        const HALF: i32 = 1 << 20;
        [
            (self.gyro_integral[0] - previous.gyro_integral[0] + HALF).rem_euclid(MOD) - HALF,
            (self.gyro_integral[1] - previous.gyro_integral[1] + HALF).rem_euclid(MOD) - HALF,
            (self.gyro_integral[2] - previous.gyro_integral[2] + HALF).rem_euclid(MOD) - HALF,
        ]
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
    pub sensor_flags: u8,
    /// Optional 1-byte NFC status (`0x0E` on Joy-Con 2 (R), `0x0D` on Pro Controller 2; `None` on Joy-Con 2 (L)).
    pub nfc_status: Option<u8>,
    pub mouse: Option<MouseRaw>,
    pub motion: Option<MotionBlockRaw>,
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

fn decode_joycon2_sensors(
    payload: &[u8],
    motion_len_offset: usize,
) -> (u8, Option<MouseRaw>, Option<MotionBlockRaw>) {
    let sensor_flags = payload.get(0x08).copied().unwrap_or(0);
    let mouse = (payload.len() >= 0x0E
        && ((sensor_flags & SENSOR_FLAG_ACTIVE) != 0
            || payload[0x09..0x0E].iter().any(|&b| b != 0)))
    .then(|| MouseRaw {
        dx: read_i16_le(payload, 0x09),
        dy: read_i16_le(payload, 0x0B),
        surface_quality: payload[0x0D],
    });
    let motion_start = motion_len_offset + 1;
    let motion = (payload.len() >= motion_start + MOTION_BLOCK_LEN
        && payload[motion_len_offset] == MOTION_BLOCK_LEN as u8)
        .then(|| {
            MotionBlockRaw::parse(&payload[motion_start..motion_start + MOTION_BLOCK_LEN]).ok()
        })
        .flatten();
    (sensor_flags, mouse, motion)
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
    let (sensor_flags, mouse, motion) = decode_joycon2_sensors(payload, 0x0E);

    Ok(DecodedInputReport {
        kind: DeviceKind::JoyCon2Left,
        report_id: 0x07,
        packet_counter: payload[0x00],
        power: PowerInfo::from_byte(payload[0x01]),
        buttons,
        left_stick,
        right_stick: None,
        sensor_flags,
        nfc_status: None,
        mouse,
        motion,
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
    let (sensor_flags, mouse, motion) = decode_joycon2_sensors(payload, 0x0F);

    Ok(DecodedInputReport {
        kind: DeviceKind::JoyCon2Right,
        report_id: 0x08,
        packet_counter: payload[0x00],
        power: PowerInfo::from_byte(payload[0x01]),
        buttons,
        left_stick: None,
        right_stick,
        sensor_flags,
        nfc_status: payload.get(0x0E).copied(),
        mouse,
        motion,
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

    let sensor_flags = payload.get(0x0B).copied().unwrap_or(0);
    let motion = (payload.len() >= 0x0F + MOTION_BLOCK_LEN
        && payload[0x0E] == MOTION_BLOCK_LEN as u8)
        .then(|| MotionBlockRaw::parse(&payload[0x0F..0x0F + MOTION_BLOCK_LEN]).ok())
        .flatten();

    Ok(DecodedInputReport {
        kind: DeviceKind::ProController2,
        report_id: 0x09,
        packet_counter: payload[0x00],
        power: PowerInfo::from_byte(payload[0x01]),
        buttons,
        left_stick,
        right_stick,
        sensor_flags,
        nfc_status: payload.get(0x0D).copied(),
        mouse: None,
        motion,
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
        out |= Buttons::SR;
    }
    if b & 0x80 != 0 {
        out |= Buttons::SL;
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

#[inline]
fn read_bits_u32(data: &[u8], start_bit: usize, width: usize) -> u32 {
    let mut out = 0u32;
    for i in 0..width {
        let bit_idx = start_bit + i;
        if ((data[bit_idx >> 3] >> (bit_idx & 7)) & 1) != 0 {
            out |= 1u32 << i;
        }
    }
    out
}

#[inline]
fn read_bits_i32(data: &[u8], start_bit: usize, width: usize) -> i32 {
    let raw = read_bits_u32(data, start_bit, width);
    let shift = 32 - width;
    ((raw << shift) as i32) >> shift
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

        let err4 = MotionBlockRaw::parse(&[0u8; 39]).unwrap_err();
        assert_eq!(
            err4,
            ProtocolError::PayloadTooShort {
                expected: MOTION_BLOCK_LEN,
                actual: 39,
            }
        );
    }

    #[test]
    fn accepts_minimal_length_reports_without_panicking() {
        let l = decode_joycon2_left(&[0u8; MIN_JOYCON2_REPORT_LEN]).unwrap();
        assert!(l.mouse.is_none());
        assert!(l.motion.is_none());

        let r = decode_joycon2_right(&[0u8; MIN_JOYCON2_REPORT_LEN]).unwrap();
        assert!(r.mouse.is_none());
        assert!(r.motion.is_none());

        let p = decode_procon2(&[0u8; MIN_PROCON2_REPORT_LEN]).unwrap();
        assert!(p.mouse.is_none());
        assert!(p.motion.is_none());
    }

    #[test]
    fn decodes_joycon2_left_and_right_reports() {
        let mut jc_l = [0u8; 63];
        jc_l[0] = 2;
        jc_l[1] = 0x0c; // battery level 3
        jc_l[2] = 0x28; // ZL (0x20) + DpadUp (0x08)
        jc_l[3] = 0xC1; // SR (0x40) + SL (0x80) + Capture (0x01)
        jc_l[5..8].copy_from_slice(&[0xd3, 0xe7, 0x85]);
        jc_l[8] = 0x30; // idle sensor flag
        let decoded_l = decode_input_report(INPUT_JOYCON2_L, DeviceKind::Unknown, &jc_l).unwrap();
        assert_eq!(decoded_l.kind, DeviceKind::JoyCon2Left);
        assert_eq!(decoded_l.power.battery_level, 3);
        assert_eq!(
            decoded_l.buttons,
            Buttons::ZL | Buttons::DPAD_UP | Buttons::SL | Buttons::SR | Buttons::CAPTURE
        );
        assert!(decoded_l.left_stick.is_some());
        assert!(decoded_l.right_stick.is_none());
        assert_eq!(decoded_l.sensor_flags, 0x30);
        assert!(decoded_l.mouse.is_none());
        assert!(decoded_l.motion.is_none());

        let mut jc_l_sr = [0u8; MIN_JOYCON2_REPORT_LEN];
        jc_l_sr[3] = 0x40;
        assert_eq!(decode_joycon2_left(&jc_l_sr).unwrap().buttons, Buttons::SR);
        let mut jc_l_sl = [0u8; MIN_JOYCON2_REPORT_LEN];
        jc_l_sl[3] = 0x80;
        assert_eq!(decode_joycon2_left(&jc_l_sl).unwrap().buttons, Buttons::SL);

        let mut jc_r = [0u8; 63];
        jc_r[0] = 3;
        jc_r[1] = 0x0c;
        jc_r[2] = 0x02; // A
        jc_r[3] = 0x11; // C (0x10) + Home (0x01)
        jc_r[5..8].copy_from_slice(&[0x4c, 0x18, 0x7b]);
        jc_r[8] = 0x30;
        let decoded_r = decode_input_report(INPUT_JOYCON2_R, DeviceKind::Unknown, &jc_r).unwrap();
        assert_eq!(decoded_r.kind, DeviceKind::JoyCon2Right);
        assert_eq!(decoded_r.buttons, Buttons::A | Buttons::C | Buttons::HOME);
        assert!(decoded_r.left_stick.is_none());
        assert!(decoded_r.right_stick.is_some());
        assert_eq!(decoded_r.sensor_flags, 0x30);
        assert!(decoded_r.mouse.is_none());
        assert!(decoded_r.motion.is_none());

        let mut jc_r_sl = [0u8; MIN_JOYCON2_REPORT_LEN];
        jc_r_sl[3] = 0x40;
        assert_eq!(decode_joycon2_right(&jc_r_sl).unwrap().buttons, Buttons::SL);
        let mut jc_r_sr = [0u8; MIN_JOYCON2_REPORT_LEN];
        jc_r_sr[3] = 0x80;
        assert_eq!(decode_joycon2_right(&jc_r_sr).unwrap().buttons, Buttons::SR);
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
        pro[11] = 0x30;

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
        assert_eq!(decoded.sensor_flags, 0x30);
        assert!(decoded.mouse.is_none());
        assert!(decoded.motion.is_none());
    }

    #[test]
    fn decodes_real_jc2r_motion_blocks_and_mouse_telemetry() {
        let samples = [
            (
                "5cd4010f63852e2aa04568d1ec297411170eb680667fe53f50701117875860a5bff09f4da822861c",
                1116u16,
                29u16,
                [670i16, 1117, 3607],
                [728i16, -614, -107],
                [640i16, 1116, 3630],
                [708i16, -725, -123],
                [620i16, 1109, 3651],
            ),
            (
                "78c4010f83b3302690c5c4ceac253811548e74c099bfa9bf48401133272c60ee3fc8bf43a022f61c",
                1144u16,
                28u16,
                [602i16, 1102, 3668],
                [466i16, -409, -346],
                [580i16, 1104, 3686],
                [353i16, -141, -447],
                [541i16, 1108, 3707],
            ),
            (
                "95d4010f837b31aa9645e5c9cc1e541190ce46c05080823f385811552724804800bc7f3420238a1d",
                1173u16,
                29u16,
                [492i16, 1109, 3728],
                [283i16, 323, -502],
                [448i16, 1110, 3754],
                [289i16, 580, -544],
                [419i16, 1124, 3781],
            ),
        ];

        let mut prev_motion: Option<MotionBlockRaw> = None;
        for (idx, (motion_hex, ts, dt, a0, g1, a1, g2, a2)) in samples.iter().enumerate() {
            let block = hex::decode(motion_hex).unwrap();
            let mut pkt = [0u8; 63];
            pkt[0] = idx as u8;
            pkt[1] = 0x0c;
            pkt[5..8].copy_from_slice(&[0x00, 0x08, 0x80]);
            pkt[8] = 0x38;
            // Optical mouse telemetry (dx = -12, dy = +34, on-desk quality = 0x10)
            pkt[0x09..0x0B].copy_from_slice(&(-12i16).to_le_bytes());
            pkt[0x0B..0x0D].copy_from_slice(&(34i16).to_le_bytes());
            pkt[0x0D] = 0x10;
            pkt[0x0E] = 0x00;
            pkt[0x0F] = MOTION_BLOCK_LEN as u8;
            pkt[0x10..0x38].copy_from_slice(&block);

            let decoded = decode_input_report(INPUT_JOYCON2_R, DeviceKind::Unknown, &pkt).unwrap();
            assert_eq!(decoded.sensor_flags, 0x38);
            assert_eq!(decoded.nfc_status, Some(0x00));
            let mouse = decoded.mouse.expect("mouse present");
            assert_eq!(mouse.dx, -12);
            assert_eq!(mouse.dy, 34);
            assert_eq!(mouse.surface_quality, 0x10);
            assert!(mouse.is_on_surface());
            assert!(
                !MouseRaw {
                    dx: 0,
                    dy: 0,
                    surface_quality: 0x4d,
                }
                .is_on_surface()
            );

            let motion = decoded.motion.expect("motion present");
            assert_eq!(motion.timestamp_ms, *ts);
            assert_eq!(motion.delta_ms, *dt);
            assert_eq!(motion.format, 0x0F);
            assert_eq!(motion.flags, 3);
            assert_eq!(motion.samples[0].accel, *a0);
            assert_eq!(motion.samples[0].gyro, None);
            assert_eq!(motion.samples[1].accel, *a1);
            assert_eq!(motion.samples[1].gyro, Some(*g1));
            assert_eq!(motion.samples[2].accel, *a2);
            assert_eq!(motion.samples[2].gyro, Some(*g2));
            assert_eq!(motion.latest_accel(), *a2);
            assert_eq!(motion.latest_gyro(), *g2);

            if let Some(prev) = prev_motion {
                let d_int = motion.gyro_integral_delta(&prev);
                // Gyro integral changes smoothly across 28-29 ms.
                assert!(d_int.iter().all(|&v| v.abs() < 10_000));
            }
            prev_motion = Some(motion);
        }
    }

    #[test]
    fn decodes_joycon2_left_mouse_and_motion_without_nfc_offset() {
        let block = hex::decode(
            "5cd4010f63852e2aa04568d1ec297411170eb680667fe53f50701117875860a5bff09f4da822861c",
        )
        .unwrap();
        let mut pkt = [0u8; 63];
        pkt[0] = 7;
        pkt[1] = 0x0c;
        pkt[5..8].copy_from_slice(&[0x00, 0x08, 0x80]);
        pkt[8] = 0x38;
        pkt[0x09..0x0B].copy_from_slice(&(-58i16).to_le_bytes());
        pkt[0x0B..0x0D].copy_from_slice(&(-133i16).to_le_bytes());
        pkt[0x0D] = 0x0c;
        // On Joy-Con 2 (L), byte 0x0E is MotionBlockLen (0x28), with payload at 0x0F..=0x36.
        pkt[0x0E] = MOTION_BLOCK_LEN as u8;
        pkt[0x0F..0x37].copy_from_slice(&block);

        let decoded = decode_input_report(INPUT_JOYCON2_L, DeviceKind::Unknown, &pkt).unwrap();
        assert_eq!(decoded.sensor_flags, 0x38);
        assert_eq!(decoded.nfc_status, None);
        let mouse = decoded.mouse.expect("mouse present");
        assert_eq!(mouse.dx, -58);
        assert_eq!(mouse.dy, -133);
        assert_eq!(mouse.surface_quality, 0x0c);
        assert!(mouse.is_on_surface());

        let motion = decoded.motion.expect("JC2L motion block at 0x0E/0x0F");
        assert_eq!(motion.timestamp_ms, 1116);
        assert_eq!(motion.delta_ms, 29);
        assert_eq!(motion.samples[0].accel, [670, 1117, 3607]);
    }

    #[test]
    fn gyro_integral_delta_handles_21bit_wraparound() {
        let a = MotionBlockRaw {
            gyro_integral: [1_048_570, -1_048_570, 0],
            ..Default::default()
        };
        let b = MotionBlockRaw {
            gyro_integral: [-1_048_570, 1_048_570, -25],
            ..Default::default()
        };
        // -1_048_570 - 1_048_570 mod 2^21 == +12; 1_048_570 - (-1_048_570) mod 2^21 == -12.
        assert_eq!(b.gyro_integral_delta(&a), [12, -12, -25]);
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
