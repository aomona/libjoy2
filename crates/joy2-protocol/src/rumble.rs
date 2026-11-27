//! Switch 2 HD Rumble 2 raw dual-band LRA waveform encoder
//! (`` `[実機検証済み (Joy-Con 2 L/R 音楽再生確認)]` ``).
//!
//! Encodes 40-bit dual-band `(low, high)` LRA frequency and amplitude frames into the 42-byte
//! BLE output report sent to [`RUMBLE_JOYCON2_L`](crate::uuid::RUMBLE_JOYCON2_L),
//! [`RUMBLE_JOYCON2_R`](crate::uuid::RUMBLE_JOYCON2_R), or
//! [`RUMBLE_PROCON2`](crate::uuid::RUMBLE_PROCON2).

use crate::device::DeviceKind;

/// Total length of a Switch 2 BLE HD Rumble 2 output report written to `0x0012` characteristics.
pub const HD_RUMBLE2_BLE_PACKET_LEN: usize = 42;

/// Length of a single 40-bit dual-band HD Rumble 2 sample frame in bytes.
pub const HD_RUMBLE2_FRAME_LEN: usize = 5;

/// Minimum LRA driving frequency clamped by the encoder (Hz).
pub const HD_RUMBLE2_MIN_FREQ_HZ: f32 = 40.0;

/// Maximum LRA driving frequency clamped by the encoder (Hz).
pub const HD_RUMBLE2_MAX_FREQ_HZ: f32 = 1252.0;

/// Default logarithmic frequency resolution in codes per octave (`1 + 96 * log2(hz / 10)`).
pub const HD_RUMBLE2_DEFAULT_CODES_PER_OCTAVE: f32 = 96.0;

/// Hard upper bound applied to the 10-bit amplitude code (`0..=1023`) to protect the LRAs.
pub const HD_RUMBLE2_MAX_SAFE_AMP_CODE: u16 = 450;

/// Upper nibble opcode byte signaling an active rumble sample block (`0x50 | (seq & 0x0F)`).
pub const HD_RUMBLE2_OPCODE_ACTIVE: u8 = 0x50;

/// Upper nibble opcode byte signaling a silent/stop rumble sample block (`0x10 | (seq & 0x0F)`).
pub const HD_RUMBLE2_OPCODE_STOP: u8 = 0x10;

/// Single sinusoidal band `(freq_hz, amp)` targeting a Switch 2 LRA actuator
/// (`` `[実機検証済み (Joy-Con 2 L/R)]` ``).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct HdRumble2Tone {
    pub freq_hz: f32,
    pub amp: f32,
}

impl HdRumble2Tone {
    /// Silent zero-amplitude tone.
    pub const SILENT: Self = Self {
        freq_hz: 0.0,
        amp: 0.0,
    };

    /// Creates a tone with frequency `freq_hz` (Hz) and normalized amplitude `amp` (`0.0..=1.0`).
    #[must_use]
    pub const fn new(freq_hz: f32, amp: f32) -> Self {
        Self { freq_hz, amp }
    }
}

/// Dual-band (`low` + `high`) target waveform for a single LRA actuator
/// (`` `[実機検証済み (Joy-Con 2 L/R)]` ``).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct HdRumble2Actuator {
    pub low: HdRumble2Tone,
    pub high: HdRumble2Tone,
}

impl HdRumble2Actuator {
    /// Silent actuator state (zero amplitude on both bands).
    pub const SILENT: Self = Self {
        low: HdRumble2Tone::SILENT,
        high: HdRumble2Tone::SILENT,
    };

    /// Creates a single-tone actuator command using the low band and silencing the high band.
    #[must_use]
    pub const fn single(freq_hz: f32, amp: f32) -> Self {
        Self {
            low: HdRumble2Tone::new(freq_hz, amp),
            high: HdRumble2Tone::SILENT,
        }
    }

    /// Creates a dual-band actuator command driving two simultaneous frequencies on one LRA.
    #[must_use]
    pub const fn dual(low_hz: f32, low_amp: f32, high_hz: f32, high_amp: f32) -> Self {
        Self {
            low: HdRumble2Tone::new(low_hz, low_amp),
            high: HdRumble2Tone::new(high_hz, high_amp),
        }
    }
}

/// Tuning parameters for Switch 2 HD Rumble 2 encoding (`` `[実機検証済み (Joy-Con 2 L/R)]` ``).
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct HdRumble2EncodeOptions {
    pub codes_per_octave: f32,
    pub max_freq_hz: f32,
    pub max_amp_code: u16,
    pub fill_all_three_slots: bool,
}

impl Default for HdRumble2EncodeOptions {
    fn default() -> Self {
        Self {
            codes_per_octave: HD_RUMBLE2_DEFAULT_CODES_PER_OCTAVE,
            max_freq_hz: HD_RUMBLE2_MAX_FREQ_HZ,
            max_amp_code: HD_RUMBLE2_MAX_SAFE_AMP_CODE,
            fill_all_three_slots: false,
        }
    }
}

/// Converts a frequency in Hz to the default 10-bit Switch 2 logarithmic frequency code.
#[must_use]
pub fn hz_to_freq_code(hz: f32) -> u16 {
    hz_to_freq_code_custom(
        hz,
        HD_RUMBLE2_DEFAULT_CODES_PER_OCTAVE,
        HD_RUMBLE2_MAX_FREQ_HZ,
    )
}

/// Converts a frequency in Hz to a 10-bit logarithmic code using custom slope and upper clamp.
#[must_use]
pub fn hz_to_freq_code_custom(hz: f32, codes_per_octave: f32, max_freq_hz: f32) -> u16 {
    if !hz.is_finite() || hz <= 0.0 || !codes_per_octave.is_finite() || codes_per_octave <= 0.0 {
        return 0;
    }
    let upper = if max_freq_hz.is_finite() {
        max_freq_hz.max(HD_RUMBLE2_MIN_FREQ_HZ)
    } else {
        HD_RUMBLE2_MAX_FREQ_HZ
    };
    let clamped = hz.clamp(HD_RUMBLE2_MIN_FREQ_HZ, upper);
    let code = (1.0 + codes_per_octave * (clamped / 10.0).log2()).round();
    code.clamp(1.0, 1023.0) as u16
}

/// Converts a normalized amplitude (`0.0..=1.0`) to a bounded 10-bit code (`<= 450`).
#[must_use]
pub fn amp_to_code(amp: f32, max_amp_code: u16) -> u16 {
    if !amp.is_finite() || amp <= 0.0 {
        return 0;
    }
    let cap = max_amp_code.min(HD_RUMBLE2_MAX_SAFE_AMP_CODE);
    let scaled = (amp.clamp(0.0, 1.0) * f32::from(cap)).round();
    (scaled.clamp(0.0, f32::from(cap)) as u16).min(cap)
}

/// Bit-packs four 10-bit HD Rumble 2 values into a 5-byte little-endian LRA frame.
#[must_use]
pub const fn encode_hd_rumble2_frame(
    low_freq_code: u16,
    low_amp_code: u16,
    high_freq_code: u16,
    high_amp_code: u16,
) -> [u8; HD_RUMBLE2_FRAME_LEN] {
    let word: u64 = ((low_freq_code & 0x3FF) as u64)
        | (((low_amp_code & 0x3FF) as u64) << 10)
        | (((high_freq_code & 0x3FF) as u64) << 20)
        | (((high_amp_code & 0x3FF) as u64) << 30);
    [
        (word & 0xFF) as u8,
        ((word >> 8) & 0xFF) as u8,
        ((word >> 16) & 0xFF) as u8,
        ((word >> 24) & 0xFF) as u8,
        ((word >> 32) & 0xFF) as u8,
    ]
}

fn encode_actuator_block(
    actuator: HdRumble2Actuator,
    seq: u8,
    opts: HdRumble2EncodeOptions,
    out: &mut [u8; 16],
) {
    *out = [0u8; 16];
    let cap = opts.max_amp_code.min(HD_RUMBLE2_MAX_SAFE_AMP_CODE);
    let mut la = if actuator.low.freq_hz.is_finite() && actuator.low.freq_hz > 0.0 {
        amp_to_code(actuator.low.amp, cap)
    } else {
        0
    };
    let mut ha = if actuator.high.freq_hz.is_finite() && actuator.high.freq_hz > 0.0 {
        amp_to_code(actuator.high.amp, cap)
    } else {
        0
    };

    // Enforce combined dual-band energy cap so simultaneous notes never overdrive one LRA.
    if la > 0 && ha > 0 && u32::from(la) + u32::from(ha) > u32::from(cap) {
        let total = f32::from(la) + f32::from(ha);
        let scale = f32::from(cap) / total;
        la = ((f32::from(la) * scale).floor() as u16).min(cap);
        ha = ((f32::from(ha) * scale).floor() as u16).min(cap.saturating_sub(la));
    }

    let lf = if la > 0 {
        hz_to_freq_code_custom(
            actuator.low.freq_hz,
            opts.codes_per_octave,
            opts.max_freq_hz,
        )
    } else {
        0
    };
    let hf = if ha > 0 {
        hz_to_freq_code_custom(
            actuator.high.freq_hz,
            opts.codes_per_octave,
            opts.max_freq_hz,
        )
    } else {
        0
    };

    let active = la > 0 || ha > 0;
    let opcode = if active {
        HD_RUMBLE2_OPCODE_ACTIVE
    } else {
        HD_RUMBLE2_OPCODE_STOP
    };
    out[0] = opcode | (seq & 0x0F);

    let frame = encode_hd_rumble2_frame(lf, la, hf, ha);
    out[1..6].copy_from_slice(&frame);
    if opts.fill_all_three_slots && active {
        out[6..11].copy_from_slice(&frame);
        out[11..16].copy_from_slice(&frame);
    }
}

/// Builds a 42-byte single-actuator BLE HD Rumble 2 packet (Joy-Con 2 L or R).
#[must_use]
pub fn build_hd_rumble2_single_packet(
    actuator: HdRumble2Actuator,
    seq: u8,
    opts: HdRumble2EncodeOptions,
) -> [u8; HD_RUMBLE2_BLE_PACKET_LEN] {
    let mut pkt = [0u8; HD_RUMBLE2_BLE_PACKET_LEN];
    let mut block = [0u8; 16];
    encode_actuator_block(actuator, seq, opts, &mut block);
    pkt[1..17].copy_from_slice(&block);
    pkt
}

/// Builds a 42-byte dual-actuator BLE HD Rumble 2 packet (Pro Controller 2 left + right LRAs).
#[must_use]
pub fn build_hd_rumble2_dual_packet(
    left: HdRumble2Actuator,
    right: HdRumble2Actuator,
    seq: u8,
    opts: HdRumble2EncodeOptions,
) -> [u8; HD_RUMBLE2_BLE_PACKET_LEN] {
    let mut pkt = [0u8; HD_RUMBLE2_BLE_PACKET_LEN];
    let mut left_block = [0u8; 16];
    let mut right_block = [0u8; 16];
    encode_actuator_block(left, seq, opts, &mut left_block);
    encode_actuator_block(right, seq, opts, &mut right_block);
    pkt[1..17].copy_from_slice(&left_block);
    pkt[17..33].copy_from_slice(&right_block);
    pkt
}

/// Builds a 42-byte BLE HD Rumble 2 packet tailored for `kind`.
#[must_use]
pub fn build_hd_rumble2_packet_for(
    kind: DeviceKind,
    left: HdRumble2Actuator,
    right: HdRumble2Actuator,
    seq: u8,
    opts: HdRumble2EncodeOptions,
) -> [u8; HD_RUMBLE2_BLE_PACKET_LEN] {
    match kind {
        DeviceKind::JoyCon2Left | DeviceKind::Unknown => {
            build_hd_rumble2_single_packet(left, seq, opts)
        }
        DeviceKind::JoyCon2Right => build_hd_rumble2_single_packet(right, seq, opts),
        DeviceKind::ProController2 => build_hd_rumble2_dual_packet(left, right, seq, opts),
    }
}

/// Builds a silent/stop 42-byte BLE HD Rumble 2 packet for `kind`.
#[must_use]
pub fn build_hd_rumble2_stop_packet(kind: DeviceKind, seq: u8) -> [u8; HD_RUMBLE2_BLE_PACKET_LEN] {
    build_hd_rumble2_packet_for(
        kind,
        HdRumble2Actuator::SILENT,
        HdRumble2Actuator::SILENT,
        seq,
        HdRumble2EncodeOptions::default(),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn freq_code_matches_known_anchors() {
        assert_eq!(hz_to_freq_code(40.0), 193);
        assert_eq!(hz_to_freq_code(160.0), 385);
        assert_eq!(hz_to_freq_code(320.0), 481);
        assert_eq!(hz_to_freq_code(440.0), 525);
        assert_eq!(hz_to_freq_code(640.0), 577);
        assert_eq!(hz_to_freq_code(1252.0), 670);
        assert_eq!(hz_to_freq_code(0.0), 0);
        assert_eq!(hz_to_freq_code(f32::NAN), 0);
        assert_eq!(hz_to_freq_code(f32::INFINITY), 0);
        assert_eq!(hz_to_freq_code(1.0), 193);
        assert_eq!(hz_to_freq_code(4000.0), 670);
    }

    #[test]
    fn encodes_known_five_byte_frame_vector() {
        assert_eq!(
            encode_hd_rumble2_frame(385, 96, 481, 69),
            [0x81, 0x81, 0x11, 0x5E, 0x11]
        );
        assert_eq!(encode_hd_rumble2_frame(0, 0, 0, 0), [0, 0, 0, 0, 0]);
    }

    #[test]
    fn enforces_safety_cap_and_dual_band_energy_budget() {
        assert_eq!(amp_to_code(10.0, 1000), HD_RUMBLE2_MAX_SAFE_AMP_CODE);
        assert_eq!(amp_to_code(-0.5, 450), 0);
        assert_eq!(amp_to_code(f32::NAN, 450), 0);

        let pkt = build_hd_rumble2_single_packet(
            HdRumble2Actuator::dual(220.0, 1.0, 440.0, 1.0),
            3,
            HdRumble2EncodeOptions {
                max_amp_code: 1000,
                ..HdRumble2EncodeOptions::default()
            },
        );
        assert_eq!(pkt[1], 0x53);
        let word = u64::from_le_bytes([pkt[2], pkt[3], pkt[4], pkt[5], pkt[6], 0, 0, 0]);
        let la = ((word >> 10) & 0x3FF) as u16;
        let ha = ((word >> 30) & 0x3FF) as u16;
        assert!(la > 0 && ha > 0);
        assert!(la + ha <= HD_RUMBLE2_MAX_SAFE_AMP_CODE);
    }

    #[test]
    fn single_dual_stop_and_three_slot_packets_are_laid_out_correctly() {
        let tone = HdRumble2Actuator::single(440.0, 0.5);
        let opts = HdRumble2EncodeOptions {
            fill_all_three_slots: true,
            ..HdRumble2EncodeOptions::default()
        };
        let single = build_hd_rumble2_packet_for(
            DeviceKind::JoyCon2Right,
            HdRumble2Actuator::SILENT,
            tone,
            0x1F,
            opts,
        );
        assert_eq!(single[0], 0x00);
        assert_eq!(single[1], 0x5F);
        assert_eq!(&single[2..7], &single[7..12]);
        assert_eq!(&single[2..7], &single[12..17]);
        assert!(single[17..].iter().all(|&b| b == 0));

        let dual = build_hd_rumble2_packet_for(
            DeviceKind::ProController2,
            tone,
            HdRumble2Actuator::SILENT,
            2,
            HdRumble2EncodeOptions::default(),
        );
        assert_eq!(dual[1], 0x52);
        assert_eq!(dual[17], 0x12);
        assert!(dual[18..].iter().all(|&b| b == 0));

        let stop = build_hd_rumble2_stop_packet(DeviceKind::ProController2, 5);
        assert_eq!(stop[1], 0x15);
        assert_eq!(stop[17], 0x15);
        assert!(stop[2..17].iter().all(|&b| b == 0));
        assert!(stop[18..].iter().all(|&b| b == 0));
    }
}
