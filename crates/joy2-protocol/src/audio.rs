//! Experimental Pro Controller 2 3.5mm headset audio models, BLE decoder, and Opus reassembler.
//!
//! Inbound `7492866c-...0f9` framing, jack detection (`0x00`/`0x04`/`0x05`/`0x07` + `bit 3` fragment flag),
//! and 50B×2 → 100B CBR 48 kHz mono 20 ms Opus (`TOC 0xF8`) codec are verified on real FW 2.0.0+ hardware;
//! outbound headset playback remains unverified (`[コミュニティ知見・要実機検証]`).

use crate::report::{DecodedInputReport, MIN_PROCON2_REPORT_LEN, ProtocolError, decode_procon2};

/// Minimum length (bytes) of a Pro Controller 2 headset notification on `7492866c-...0f9`.
pub const MIN_PROCON2_HEADSET_REPORT_LEN: usize = 0x0F;

/// Byte length reported at offset `0x0E` in Pro Controller 2 active headset notifications (`[実機検証済み]`).
pub const HEADSET_AUDIO_EXPECTED_LEN: usize = 0x32;

/// Bit 3 of offset `0x0D` indicating the start fragment (`Fragment 0`) of a 100-byte Opus packet (`[実機検証済み]`).
pub const HEADSET_JACK_FRAME_START_BIT: u8 = 0x08;

/// Reassembled CBR Opus mic/silence packet length emitted every two consecutive 50-byte fragments (`[実機検証済み]`).
pub const HEADSET_OPUS_PACKET_BYTES: usize = HEADSET_AUDIO_EXPECTED_LEN * 2;

/// Verified RFC 6716 Opus TOC byte (CELT-only, Fullband 48 kHz, 20 ms frame, mono).
pub const HEADSET_OPUS_TOC_BYTE: u8 = 0xF8;

/// Canonical 3-byte RFC 6716 Opus silence/DTX frame carried inside zero-padded 100-byte packets (`[実機検証済み]`).
pub const HEADSET_OPUS_SILENCE_PACKET: [u8; 3] = [0xF8, 0xFF, 0xFE];

/// Verified Pro Controller 2 headset Opus sample rate in Hz.
pub const HEADSET_OPUS_SAMPLE_RATE_HZ: u32 = 48_000;

/// Verified Pro Controller 2 headset Opus frame duration in milliseconds (`960` samples @ 48 kHz).
pub const HEADSET_OPUS_FRAME_DURATION_MS: u8 = 20;

/// Pro Controller 2 3.5mm jack connection state parsed from lower 3 bits (`raw & 0x07`) of offset `0x0D` (`[実機検証済み]`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum HeadsetJackState {
    #[default]
    Disconnected,
    Detecting,
    Headphones,
    HeadsetWithMic,
    Unknown(u8),
}

impl HeadsetJackState {
    /// Decodes the logical 3.5mm jack state from offset `0x0D` (`raw & 0x07`), ignoring fragment bit 3 (`0x08`).
    #[must_use]
    pub const fn from_byte(raw: u8) -> Self {
        match raw & 0x07 {
            0x00 => Self::Disconnected,
            0x04 => Self::Detecting,
            0x05 => Self::Headphones,
            0x07 => Self::HeadsetWithMic,
            other => Self::Unknown(other),
        }
    }

    /// Returns `true` when bit 3 (`0x08`) indicates `Fragment 0` of a 2-fragment Opus packet.
    #[must_use]
    pub const fn is_opus_frame_start(raw: u8) -> bool {
        (raw & HEADSET_JACK_FRAME_START_BIT) != 0
    }
}

/// Codec identifier for headset audio frames.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[non_exhaustive]
pub enum AudioCodec {
    #[default]
    ProprietaryRaw,
    Pcm16Le {
        sample_rate_hz: u32,
        channels: u8,
    },
    Opus {
        sample_rate_hz: u32,
        channels: u8,
    },
}

/// Experimental audio stream parameters.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct AudioConfig {
    pub sample_rate_hz: u32,
    pub channels: u8,
    pub mic_enabled: bool,
    pub output_gain: f32,
}

impl Default for AudioConfig {
    fn default() -> Self {
        Self {
            sample_rate_hz: HEADSET_OPUS_SAMPLE_RATE_HZ,
            channels: 1,
            mic_enabled: true,
            output_gain: 1.0,
        }
    }
}

/// Decoded inbound audio fragment paired with jack, fragment boundary, and NFC status metadata.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct HeadsetAudioFrame {
    pub packet_counter: u8,
    pub jack_state: HeadsetJackState,
    pub raw_jack_byte: u8,
    pub is_frame_start: bool,
    pub nfc_state: u8,
    pub codec: AudioCodec,
    pub payload: Vec<u8>,
}

/// Reassembled complete RFC 6716 Opus packet built from two consecutive 50-byte BLE fragments.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct OpusMicPacket {
    pub jack_state: HeadsetJackState,
    pub sample_rate_hz: u32,
    pub channels: u8,
    pub frame_duration_ms: u8,
    pub is_silence: bool,
    pub data: Vec<u8>,
}

#[derive(Debug, Clone)]
struct PendingOpusFragment {
    jack_state: HeadsetJackState,
    packet_counter: u8,
    first_half: [u8; HEADSET_AUDIO_EXPECTED_LEN],
}

/// Stateful reassembler pairing consecutive 50-byte BLE fragments (`bit 3 = 1` then `0`)
/// into 100-byte CBR 48 kHz mono 20 ms Opus packets (`F8 ...`).
#[derive(Debug, Default, Clone)]
pub struct HeadsetOpusAssembler {
    pending: Option<PendingOpusFragment>,
}

impl HeadsetOpusAssembler {
    /// Creates a new empty Opus fragment reassembler.
    #[must_use]
    pub const fn new() -> Self {
        Self { pending: None }
    }

    /// Discards any half-assembled fragment (e.g. on disconnect).
    pub fn reset(&mut self) {
        self.pending = None;
    }

    /// Feeds one decoded [`HeadsetAudioFrame`] and emits a complete [`OpusMicPacket`] once
    /// a matching `Fragment 0` (`is_frame_start == true`) is followed by `Fragment 1`
    /// with `packet_counter == prev.wrapping_add(1)` and identical `jack_state`.
    pub fn push_fragment(&mut self, frame: &HeadsetAudioFrame) -> Option<OpusMicPacket> {
        if frame.payload.len() != HEADSET_AUDIO_EXPECTED_LEN {
            self.reset();
            return None;
        }

        if frame.is_frame_start {
            let mut first_half = [0u8; HEADSET_AUDIO_EXPECTED_LEN];
            first_half.copy_from_slice(&frame.payload);
            self.pending = Some(PendingOpusFragment {
                jack_state: frame.jack_state,
                packet_counter: frame.packet_counter,
                first_half,
            });
            return None;
        }

        let pending = self.pending.take()?;
        if pending.jack_state != frame.jack_state
            || frame.packet_counter != pending.packet_counter.wrapping_add(1)
        {
            return None;
        }

        let mut combined = Vec::with_capacity(HEADSET_OPUS_PACKET_BYTES);
        combined.extend_from_slice(&pending.first_half);
        combined.extend_from_slice(&frame.payload);

        let is_silence = combined[..HEADSET_OPUS_SILENCE_PACKET.len()]
            == HEADSET_OPUS_SILENCE_PACKET
            && combined[HEADSET_OPUS_SILENCE_PACKET.len()..]
                .iter()
                .all(|&b| b == 0);
        let data = if is_silence {
            HEADSET_OPUS_SILENCE_PACKET.to_vec()
        } else {
            combined
        };

        Some(OpusMicPacket {
            jack_state: frame.jack_state,
            sample_rate_hz: HEADSET_OPUS_SAMPLE_RATE_HZ,
            channels: 1,
            frame_duration_ms: HEADSET_OPUS_FRAME_DURATION_MS,
            is_silence,
            data,
        })
    }
}

/// Outbound experimental audio frame sent to a controller GATT audio characteristic.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct AudioOutputFrame {
    pub codec: AudioCodec,
    pub payload: Vec<u8>,
}

/// Decodes a Pro Controller 2 extended headset audio + HID input packet (`7492866c-...0f9`).
pub fn decode_procon2_headset_report(
    payload: &[u8],
) -> Result<(DecodedInputReport, HeadsetAudioFrame), ProtocolError> {
    if payload.len() < MIN_PROCON2_HEADSET_REPORT_LEN {
        return Err(ProtocolError::PayloadTooShort {
            expected: MIN_PROCON2_HEADSET_REPORT_LEN,
            actual: payload.len(),
        });
    }

    let mut report = decode_procon2(&payload[..MIN_PROCON2_REPORT_LEN])?;
    report.sensor_flags = payload[0x0B];
    let nfc_state = payload[0x0C];
    report.nfc_status = Some(nfc_state);

    let raw_jack_byte = payload[0x0D];
    let jack_state = HeadsetJackState::from_byte(raw_jack_byte);
    let is_frame_start = HeadsetJackState::is_opus_frame_start(raw_jack_byte);
    let audio_len = payload[0x0E] as usize;
    let audio_end = MIN_PROCON2_HEADSET_REPORT_LEN
        .saturating_add(audio_len)
        .min(payload.len());
    let audio_slice = &payload[MIN_PROCON2_HEADSET_REPORT_LEN..audio_end];
    let codec = if audio_slice.len() == HEADSET_AUDIO_EXPECTED_LEN {
        AudioCodec::Opus {
            sample_rate_hz: HEADSET_OPUS_SAMPLE_RATE_HZ,
            channels: 1,
        }
    } else {
        AudioCodec::ProprietaryRaw
    };

    let frame = HeadsetAudioFrame {
        packet_counter: report.packet_counter,
        jack_state,
        raw_jack_byte,
        is_frame_start,
        nfc_state,
        codec,
        payload: audio_slice.to_vec(),
    };

    Ok((report, frame))
}

/// Encodes assembled 48 kHz mono 20 ms Opus packets (from [`HeadsetOpusAssembler`]) into a
/// standard Ogg Opus (`.opus`) container byte stream playable by `ffmpeg`, `ffplay`, and VLC.
#[must_use]
pub fn encode_ogg_opus_mono_48khz(packets: &[&[u8]]) -> Vec<u8> {
    const STREAM_SERIAL: u32 = 0x4A4F_5932; // "JOY2"
    const SAMPLES_PER_FRAME_48KHZ: i64 = 960;

    let mut opus_head = Vec::with_capacity(19);
    opus_head.extend_from_slice(b"OpusHead");
    opus_head.push(1); // version
    opus_head.push(1); // channel count (mono)
    opus_head.extend_from_slice(&0u16.to_le_bytes()); // pre-skip
    opus_head.extend_from_slice(&HEADSET_OPUS_SAMPLE_RATE_HZ.to_le_bytes());
    opus_head.extend_from_slice(&0i16.to_le_bytes()); // output gain
    opus_head.push(0); // channel mapping family 0

    let vendor = b"libjoy2";
    let mut opus_tags = Vec::with_capacity(16 + vendor.len());
    opus_tags.extend_from_slice(b"OpusTags");
    opus_tags.extend_from_slice(&(vendor.len() as u32).to_le_bytes());
    opus_tags.extend_from_slice(vendor);
    opus_tags.extend_from_slice(&0u32.to_le_bytes()); // user comment count

    let mut out = Vec::with_capacity(128 + packets.len() * (HEADSET_OPUS_PACKET_BYTES + 32));
    append_ogg_page(&mut out, 0x02, 0, STREAM_SERIAL, 0, &[&opus_head]);
    let tags_flags = if packets.is_empty() { 0x04 } else { 0x00 };
    append_ogg_page(&mut out, tags_flags, 0, STREAM_SERIAL, 1, &[&opus_tags]);

    let mut granule = 0i64;
    for (idx, &pkt) in packets.iter().enumerate() {
        granule += SAMPLES_PER_FRAME_48KHZ;
        let header_type = if idx + 1 == packets.len() { 0x04 } else { 0x00 };
        append_ogg_page(
            &mut out,
            header_type,
            granule,
            STREAM_SERIAL,
            (idx + 2) as u32,
            &[pkt],
        );
    }
    out
}

fn ogg_crc32(data: &[u8]) -> u32 {
    let mut crc = 0u32;
    for &byte in data {
        crc ^= (byte as u32) << 24;
        for _ in 0..8 {
            if (crc & 0x8000_0000) != 0 {
                crc = (crc << 1) ^ 0x04C1_1DB7;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}

fn append_ogg_page(
    out: &mut Vec<u8>,
    header_type: u8,
    granule: i64,
    serial: u32,
    sequence: u32,
    packets: &[&[u8]],
) {
    let mut lacing = Vec::new();
    for &pkt in packets {
        let mut remaining = pkt.len();
        while remaining >= 255 {
            lacing.push(255);
            remaining -= 255;
        }
        lacing.push(remaining as u8);
    }

    let page_start = out.len();
    out.extend_from_slice(b"OggS");
    out.push(0); // stream structure version
    out.push(header_type);
    out.extend_from_slice(&granule.to_le_bytes());
    out.extend_from_slice(&serial.to_le_bytes());
    out.extend_from_slice(&sequence.to_le_bytes());
    out.extend_from_slice(&[0u8; 4]); // CRC placeholder
    out.push(lacing.len() as u8);
    out.extend_from_slice(&lacing);
    for &pkt in packets {
        out.extend_from_slice(pkt);
    }

    let crc = ogg_crc32(&out[page_start..]);
    out[page_start + 22..page_start + 26].copy_from_slice(&crc.to_le_bytes());
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::device::Buttons;

    fn sample_headset_pkt(cnt: u8, raw_jack: u8, audio: &[u8]) -> Vec<u8> {
        let mut pkt = vec![0u8; MIN_PROCON2_HEADSET_REPORT_LEN + audio.len()];
        pkt[0x00] = cnt;
        pkt[0x01] = 0x18;
        pkt[0x02] = 0x02; // A
        pkt[0x05..0x08].copy_from_slice(&[0x00, 0x08, 0x80]);
        pkt[0x08..0x0B].copy_from_slice(&[0x00, 0x08, 0x80]);
        pkt[0x0B] = 0x30;
        pkt[0x0C] = 0x02; // NFC state
        pkt[0x0D] = raw_jack;
        pkt[0x0E] = audio.len() as u8;
        pkt[MIN_PROCON2_HEADSET_REPORT_LEN..].copy_from_slice(audio);
        pkt
    }

    #[test]
    fn decodes_headset_jack_states_and_50_byte_audio_payload() {
        let frag = vec![0x5Au8; HEADSET_AUDIO_EXPECTED_LEN];
        let pkt = sample_headset_pkt(42, 0x0F, &frag);

        let (report, frame) = decode_procon2_headset_report(&pkt).unwrap();
        assert!(report.buttons.contains(Buttons::A));
        assert_eq!(report.nfc_status, Some(0x02));
        assert_eq!(frame.jack_state, HeadsetJackState::HeadsetWithMic);
        assert_eq!(frame.raw_jack_byte, 0x0F);
        assert!(frame.is_frame_start);
        assert_eq!(frame.nfc_state, 0x02);
        assert_eq!(
            frame.codec,
            AudioCodec::Opus {
                sample_rate_hz: 48_000,
                channels: 1
            }
        );
        assert_eq!(frame.payload.len(), HEADSET_AUDIO_EXPECTED_LEN);
        assert!(frame.payload.iter().all(|&b| b == 0x5A));

        assert_eq!(
            HeadsetJackState::from_byte(0x00),
            HeadsetJackState::Disconnected
        );
        assert_eq!(
            HeadsetJackState::from_byte(0x04),
            HeadsetJackState::Detecting
        );
        assert_eq!(
            HeadsetJackState::from_byte(0x05),
            HeadsetJackState::Headphones
        );
        assert_eq!(
            HeadsetJackState::from_byte(0x0D),
            HeadsetJackState::Headphones
        );
        assert_eq!(
            HeadsetJackState::from_byte(0x07),
            HeadsetJackState::HeadsetWithMic
        );
        assert_eq!(
            HeadsetJackState::from_byte(0x0F),
            HeadsetJackState::HeadsetWithMic
        );
        assert!(!HeadsetJackState::is_opus_frame_start(0x05));
        assert!(HeadsetJackState::is_opus_frame_start(0x0D));
        assert!(!HeadsetJackState::is_opus_frame_start(0x07));
        assert!(HeadsetJackState::is_opus_frame_start(0x0F));
    }

    #[test]
    fn assembles_two_50b_fragments_into_opus_silence_and_100b_voice_packets() {
        let mut assembler = HeadsetOpusAssembler::new();

        // Headphones silence packet: [F8 FF FE 00...] + [00...]
        let mut s0 = vec![0u8; HEADSET_AUDIO_EXPECTED_LEN];
        s0[..3].copy_from_slice(&HEADSET_OPUS_SILENCE_PACKET);
        let s1 = vec![0u8; HEADSET_AUDIO_EXPECTED_LEN];

        let (_, f0) = decode_procon2_headset_report(&sample_headset_pkt(255, 0x0D, &s0)).unwrap();
        let (_, f1) = decode_procon2_headset_report(&sample_headset_pkt(0, 0x05, &s1)).unwrap();
        assert!(assembler.push_fragment(&f0).is_none());
        let silence_pkt = assembler
            .push_fragment(&f1)
            .expect("wraparound 255->0 must assemble");
        assert!(silence_pkt.is_silence);
        assert_eq!(silence_pkt.jack_state, HeadsetJackState::Headphones);
        assert_eq!(silence_pkt.data, HEADSET_OPUS_SILENCE_PACKET);

        // Voice packet: two 50B fragments with matching HeadsetWithMic jack state
        let mut v0 = vec![0xAAu8; HEADSET_AUDIO_EXPECTED_LEN];
        v0[0] = HEADSET_OPUS_TOC_BYTE;
        let v1 = vec![0xBBu8; HEADSET_AUDIO_EXPECTED_LEN];

        let (_, vf0) = decode_procon2_headset_report(&sample_headset_pkt(10, 0x0F, &v0)).unwrap();
        let (_, vf1) = decode_procon2_headset_report(&sample_headset_pkt(11, 0x07, &v1)).unwrap();
        assert!(assembler.push_fragment(&vf0).is_none());
        let voice_pkt = assembler.push_fragment(&vf1).expect("expected 100B Opus");
        assert!(!voice_pkt.is_silence);
        assert_eq!(voice_pkt.jack_state, HeadsetJackState::HeadsetWithMic);
        assert_eq!(voice_pkt.sample_rate_hz, 48_000);
        assert_eq!(voice_pkt.channels, 1);
        assert_eq!(voice_pkt.frame_duration_ms, 20);
        assert_eq!(voice_pkt.data.len(), HEADSET_OPUS_PACKET_BYTES);
        assert_eq!(&voice_pkt.data[..HEADSET_AUDIO_EXPECTED_LEN], &v0);
        assert_eq!(&voice_pkt.data[HEADSET_AUDIO_EXPECTED_LEN..], &v1);

        // Dropped counter gap or mismatched jack state must discard fragment without pairing
        let (_, gap0) = decode_procon2_headset_report(&sample_headset_pkt(20, 0x0F, &v0)).unwrap();
        let (_, gap1) = decode_procon2_headset_report(&sample_headset_pkt(22, 0x07, &v1)).unwrap();
        assert!(assembler.push_fragment(&gap0).is_none());
        assert!(assembler.push_fragment(&gap1).is_none());
    }

    #[test]
    fn encodes_valid_ogg_opus_pages_with_headers_and_eos() {
        let mut voice = vec![0x11u8; HEADSET_OPUS_PACKET_BYTES];
        voice[0] = HEADSET_OPUS_TOC_BYTE;
        let ogg = encode_ogg_opus_mono_48khz(&[&HEADSET_OPUS_SILENCE_PACKET, &voice]);

        assert_eq!(&ogg[..4], b"OggS");
        assert_eq!(ogg[5], 0x02); // BOS on first page
        assert!(ogg.windows(8).any(|w| w == b"OpusHead"));
        assert!(ogg.windows(8).any(|w| w == b"OpusTags"));
        // Locate last OggS header and verify EOS bit 0x04 and granule 1920 (2 * 960 samples)
        let last_ogg = ogg
            .windows(4)
            .rposition(|w| w == b"OggS")
            .expect("EOS OggS page");
        assert_eq!(ogg[last_ogg + 5], 0x04);
        assert_eq!(
            i64::from_le_bytes(ogg[last_ogg + 6..last_ogg + 14].try_into().unwrap()),
            1_920
        );
    }

    #[test]
    fn rejects_short_headset_payload() {
        assert_eq!(
            decode_procon2_headset_report(&[0u8; 14]),
            Err(ProtocolError::PayloadTooShort {
                expected: MIN_PROCON2_HEADSET_REPORT_LEN,
                actual: 14,
            })
        );
    }
}
