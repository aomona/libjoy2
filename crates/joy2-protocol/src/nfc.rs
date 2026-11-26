//! ISO 14443-A NTAG215, NDEF record/TLV codecs, amiibo metadata, and NFC state models.

use core::fmt;
use thiserror::Error;

/// Bytes per page in an NTAG215 EEPROM image.
pub const NTAG215_PAGE_SIZE: usize = 4;

/// Total number of 4-byte pages in NTAG215 (`0..=134`).
pub const NTAG215_PAGE_COUNT: usize = 135;

/// Total byte size of a full NTAG215 / amiibo dump (`135 * 4 = 540` bytes).
pub const NTAG215_TOTAL_BYTES: usize = 540;

/// First user-writable page on NTAG215 (starts after UID + Capability Container).
pub const NTAG215_USER_START_PAGE: u8 = 4;

/// Last user-writable page on NTAG215 (before dynamic lock / config / PWD pages).
pub const NTAG215_USER_END_PAGE: u8 = 129;

const NTAG215_USER_BYTE_START: usize = (NTAG215_USER_START_PAGE as usize) * NTAG215_PAGE_SIZE;
const NTAG215_USER_BYTE_END: usize = (NTAG215_USER_END_PAGE as usize + 1) * NTAG215_PAGE_SIZE;
const NTAG215_AMIIBO_MODEL_OFFSET: usize = 0x54;

/// Errors raised while parsing or encoding NTAG215, Type 2 TLV, or NDEF structures.
#[derive(Debug, Error, Clone, PartialEq, Eq)]
pub enum NfcError {
    #[error("invalid NTAG215 image size: expected {expected} bytes, got {actual}")]
    InvalidImageLength { expected: usize, actual: usize },
    #[error("invalid NFC UID length {0} bytes (expected 4, 7, or 10)")]
    InvalidUidLength(usize),
    #[error("NTAG215 page {0} out of range (valid: 0..135)")]
    PageOutOfRange(u8),
    #[error("NTAG215 page {0} is read-only manufacturer/UID storage")]
    ReadOnlyPage(u8),
    #[error("NDEF payload requires {needed} bytes, exceeding {available}-byte NTAG215 user area")]
    NdefCapacityExceeded { needed: usize, available: usize },
    #[error("malformed Type 2 TLV block: {0}")]
    MalformedTlv(&'static str),
    #[error("malformed NDEF message: {0}")]
    MalformedNdef(&'static str),
}

/// Onboard NFC processor status byte reported in Switch 2 BLE input reports (`0x0E` JC2R / `0x0D` ProCon2 / `0x0C` headset).
///
/// Community research (`switch2_controller_research`) reports `0x00` = Idle and `0x01..=0x07` = active processor states.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum NfcProcessorState {
    #[default]
    Idle,
    Active(u8),
}

impl NfcProcessorState {
    /// Decodes the raw NFC status byte reported by the controller.
    #[must_use]
    pub const fn from_raw(raw: u8) -> Self {
        if raw == 0 {
            Self::Idle
        } else {
            Self::Active(raw)
        }
    }

    /// Returns the raw hardware status byte (`0x00` for [`NfcProcessorState::Idle`]).
    #[must_use]
    pub const fn raw(self) -> u8 {
        match self {
            Self::Idle => 0,
            Self::Active(v) => v,
        }
    }
}

/// ISO 14443-A UID (4, 7, or 10 bytes) with standard NTAG215 amiibo password derivation.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct NfcUid(Vec<u8>);

impl NfcUid {
    /// Validates and wraps a 4-, 7-, or 10-byte NFC tag UID.
    pub fn from_slice(uid: &[u8]) -> Result<Self, NfcError> {
        match uid.len() {
            4 | 7 | 10 => Ok(Self(uid.to_vec())),
            other => Err(NfcError::InvalidUidLength(other)),
        }
    }

    #[must_use]
    pub fn as_bytes(&self) -> &[u8] {
        &self.0
    }

    /// Derives the standard 4-byte NTAG215 amiibo write password (`PWD`) for a 7-byte UID.
    #[must_use]
    pub fn amiibo_write_password(&self) -> Option<[u8; 4]> {
        if self.0.len() != 7 {
            return None;
        }
        let u = &self.0;
        Some([
            u[1] ^ u[3] ^ 0xAA,
            u[2] ^ u[4] ^ 0x55,
            u[3] ^ u[5] ^ 0xAA,
            u[4] ^ u[6] ^ 0x55,
        ])
    }
}

impl fmt::Display for NfcUid {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for (idx, byte) in self.0.iter().enumerate() {
            if idx > 0 {
                f.write_str(":")?;
            }
            write!(f, "{byte:02X}")?;
        }
        Ok(())
    }
}

/// 8-byte amiibo character/model identifier stored at NTAG215 pages `21..=22` (`0x54..=0x5B`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct AmiiboId {
    pub raw: [u8; 8],
}

impl AmiiboId {
    #[must_use]
    pub const fn character_id(&self) -> u16 {
        u16::from_be_bytes([self.raw[0], self.raw[1]])
    }

    #[must_use]
    pub const fn variant(&self) -> u8 {
        self.raw[2]
    }

    #[must_use]
    pub const fn figure_type(&self) -> u8 {
        self.raw[3]
    }

    #[must_use]
    pub const fn model_number(&self) -> u16 {
        u16::from_be_bytes([self.raw[4], self.raw[5]])
    }

    #[must_use]
    pub const fn series(&self) -> u8 {
        self.raw[6]
    }

    #[must_use]
    pub fn hex_id(&self) -> String {
        hex::encode(self.raw)
    }
}

/// Owned 540-byte ISO 14443-A NTAG215 EEPROM image (`135` pages × `4` bytes).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Ntag215Image {
    data: [u8; NTAG215_TOTAL_BYTES],
}

impl Ntag215Image {
    /// Parses a raw 540-byte NTAG215 binary dump.
    pub fn from_bytes(bytes: &[u8]) -> Result<Self, NfcError> {
        let data: [u8; NTAG215_TOTAL_BYTES] =
            bytes.try_into().map_err(|_| NfcError::InvalidImageLength {
                expected: NTAG215_TOTAL_BYTES,
                actual: bytes.len(),
            })?;
        Ok(Self { data })
    }

    /// Creates a valid blank NTAG215 image initialized with `uid`, valid BCC0/BCC1 check bytes,
    /// standard 504-byte NDEF Capability Container (`E1 10 3E 00`), and an empty Terminator TLV.
    #[must_use]
    pub fn new_blank_with_uid(uid: [u8; 7]) -> Self {
        let mut data = [0u8; NTAG215_TOTAL_BYTES];
        let bcc0 = 0x88 ^ uid[0] ^ uid[1] ^ uid[2];
        let bcc1 = uid[3] ^ uid[4] ^ uid[5] ^ uid[6];
        data[0..4].copy_from_slice(&[uid[0], uid[1], uid[2], bcc0]);
        data[4..8].copy_from_slice(&[uid[3], uid[4], uid[5], uid[6]]);
        data[8..12].copy_from_slice(&[bcc1, 0x48, 0x00, 0x00]);
        data[12..16].copy_from_slice(&[0xE1, 0x10, 0x3E, 0x00]);
        data[16] = 0xFE; // Empty Type 2 Terminator TLV
        Self { data }
    }

    #[must_use]
    pub const fn as_bytes(&self) -> &[u8; NTAG215_TOTAL_BYTES] {
        &self.data
    }

    /// Extracts the 7-byte ISO 14443-A UID from pages 0 and 1.
    #[must_use]
    pub fn uid(&self) -> [u8; 7] {
        [
            self.data[0],
            self.data[1],
            self.data[2],
            self.data[4],
            self.data[5],
            self.data[6],
            self.data[7],
        ]
    }

    /// Verifies both ISO 14443-A Cascade Tag / UID XOR check bytes (`BCC0` and `BCC1`).
    #[must_use]
    pub fn verify_uid_bcc(&self) -> bool {
        let bcc0 = 0x88 ^ self.data[0] ^ self.data[1] ^ self.data[2];
        let bcc1 = self.data[4] ^ self.data[5] ^ self.data[6] ^ self.data[7];
        self.data[3] == bcc0 && self.data[8] == bcc1
    }

    #[must_use]
    pub fn capability_container(&self) -> [u8; 4] {
        [self.data[12], self.data[13], self.data[14], self.data[15]]
    }

    #[must_use]
    pub fn page(&self, page: u8) -> Option<[u8; 4]> {
        let idx = (page as usize) * NTAG215_PAGE_SIZE;
        self.data
            .get(idx..idx + NTAG215_PAGE_SIZE)
            .map(|s| [s[0], s[1], s[2], s[3]])
    }

    pub fn write_page(&mut self, page: u8, bytes: [u8; 4]) -> Result<(), NfcError> {
        if page <= 2 {
            return Err(NfcError::ReadOnlyPage(page));
        }
        if (page as usize) >= NTAG215_PAGE_COUNT {
            return Err(NfcError::PageOutOfRange(page));
        }
        let idx = (page as usize) * NTAG215_PAGE_SIZE;
        self.data[idx..idx + NTAG215_PAGE_SIZE].copy_from_slice(&bytes);
        Ok(())
    }

    /// Returns the unencrypted 8-byte amiibo character/model identifier (`0x54..=0x5B`), if non-blank.
    #[must_use]
    pub fn amiibo_model_id(&self) -> Option<AmiiboId> {
        let raw: [u8; 8] = self.data[NTAG215_AMIIBO_MODEL_OFFSET..NTAG215_AMIIBO_MODEL_OFFSET + 8]
            .try_into()
            .ok()?;
        if raw.iter().all(|&b| b == 0x00) || raw.iter().all(|&b| b == 0xFF) {
            return None;
        }
        Some(AmiiboId { raw })
    }

    /// Extracts the raw NDEF message bytes wrapped inside the first Type 2 `0x03` TLV block.
    pub fn read_ndef_payload(&self) -> Result<Option<Vec<u8>>, NfcError> {
        let user = &self.data[NTAG215_USER_BYTE_START..NTAG215_USER_BYTE_END];
        let mut i = 0usize;
        while i < user.len() {
            match user[i] {
                0x00 => i += 1,
                0xFE => return Ok(None),
                tag => {
                    if i + 1 >= user.len() {
                        return Err(NfcError::MalformedTlv("truncated TLV length byte"));
                    }
                    let (len, hdr_len) = if user[i + 1] == 0xFF {
                        if i + 3 >= user.len() {
                            return Err(NfcError::MalformedTlv("truncated 3-byte TLV length"));
                        }
                        let ext = u16::from_be_bytes([user[i + 2], user[i + 3]]) as usize;
                        (ext, 4usize)
                    } else {
                        (user[i + 1] as usize, 2usize)
                    };

                    let start = i + hdr_len;
                    let end = start
                        .checked_add(len)
                        .ok_or(NfcError::MalformedTlv("TLV length overflow"))?;
                    if end > user.len() {
                        return Err(NfcError::MalformedTlv("TLV length exceeds user memory"));
                    }
                    if tag == 0x03 {
                        return Ok(Some(user[start..end].to_vec()));
                    }
                    i = end;
                }
            }
        }
        Ok(None)
    }

    /// Writes `ndef_msg` wrapped in an NDEF TLV (`0x03`) + Terminator TLV (`0xFE`) into user pages.
    pub fn write_ndef_payload(&mut self, ndef_msg: &[u8]) -> Result<(), NfcError> {
        let user = &mut self.data[NTAG215_USER_BYTE_START..NTAG215_USER_BYTE_END];
        let hdr: Vec<u8> = if ndef_msg.len() <= 0xFE {
            vec![0x03, ndef_msg.len() as u8]
        } else if ndef_msg.len() <= u16::MAX as usize {
            let len_be = (ndef_msg.len() as u16).to_be_bytes();
            vec![0x03, 0xFF, len_be[0], len_be[1]]
        } else {
            return Err(NfcError::NdefCapacityExceeded {
                needed: ndef_msg.len(),
                available: user.len(),
            });
        };

        let needed = hdr.len() + ndef_msg.len() + 1;
        if needed > user.len() {
            return Err(NfcError::NdefCapacityExceeded {
                needed,
                available: user.len(),
            });
        }

        user.fill(0x00);
        user[..hdr.len()].copy_from_slice(&hdr);
        let msg_start = hdr.len();
        let msg_end = msg_start + ndef_msg.len();
        user[msg_start..msg_end].copy_from_slice(ndef_msg);
        user[msg_end] = 0xFE;
        Ok(())
    }
}

/// NFC Forum NDEF Type Name Format (TNF) code.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[repr(u8)]
pub enum NdefTnf {
    Empty = 0x00,
    WellKnown = 0x01,
    MimeMedia = 0x02,
    AbsoluteUri = 0x03,
    External = 0x04,
    Unknown = 0x05,
    Unchanged = 0x06,
    Reserved = 0x07,
}

impl NdefTnf {
    #[must_use]
    pub const fn from_u8(v: u8) -> Self {
        match v & 0x07 {
            0x00 => Self::Empty,
            0x01 => Self::WellKnown,
            0x02 => Self::MimeMedia,
            0x03 => Self::AbsoluteUri,
            0x04 => Self::External,
            0x05 => Self::Unknown,
            0x06 => Self::Unchanged,
            _ => Self::Reserved,
        }
    }
}

/// Individual NFC Forum NDEF record.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct NdefRecord {
    pub tnf: NdefTnf,
    pub record_type: Vec<u8>,
    pub id: Vec<u8>,
    pub payload: Vec<u8>,
}

const URI_PREFIX_TABLE: [(u8, &str); 4] = [
    (0x02, "https://www."),
    (0x01, "http://www."),
    (0x04, "https://"),
    (0x03, "http://"),
];

impl NdefRecord {
    /// Builds a UTF-8 NFC Forum Well-Known Text (`"T"`) record.
    #[must_use]
    pub fn text(lang: &str, text: &str) -> Self {
        let lang_bytes = &lang.as_bytes()[..lang.len().min(63)];
        let mut payload = Vec::with_capacity(1 + lang_bytes.len() + text.len());
        payload.push(lang_bytes.len() as u8);
        payload.extend_from_slice(lang_bytes);
        payload.extend_from_slice(text.as_bytes());
        Self {
            tnf: NdefTnf::WellKnown,
            record_type: b"T".to_vec(),
            id: Vec::new(),
            payload,
        }
    }

    /// Builds an NFC Forum Well-Known URI (`"U"`) record with prefix compression.
    #[must_use]
    pub fn uri(uri: &str) -> Self {
        let (code, rest) = URI_PREFIX_TABLE
            .iter()
            .find_map(|&(code, prefix)| uri.strip_prefix(prefix).map(|r| (code, r)))
            .unwrap_or((0x00, uri));
        let mut payload = Vec::with_capacity(1 + rest.len());
        payload.push(code);
        payload.extend_from_slice(rest.as_bytes());
        Self {
            tnf: NdefTnf::WellKnown,
            record_type: b"U".to_vec(),
            id: Vec::new(),
            payload,
        }
    }

    /// Decodes a Well-Known Text (`"T"`) record as `(language_code, text)`.
    #[must_use]
    pub fn as_text(&self) -> Option<(&str, &str)> {
        if self.tnf != NdefTnf::WellKnown || self.record_type != b"T" || self.payload.is_empty() {
            return None;
        }
        let status = self.payload[0];
        if (status & 0x80) != 0 {
            return None; // UTF-16 is rare; return None instead of mis-decoding UTF-8
        }
        let lang_len = (status & 0x3F) as usize;
        if 1 + lang_len > self.payload.len() {
            return None;
        }
        let lang = core::str::from_utf8(&self.payload[1..1 + lang_len]).ok()?;
        let body = core::str::from_utf8(&self.payload[1 + lang_len..]).ok()?;
        Some((lang, body))
    }

    /// Decodes a Well-Known URI (`"U"`) record into a full URI string.
    #[must_use]
    pub fn as_uri(&self) -> Option<String> {
        if self.tnf != NdefTnf::WellKnown || self.record_type != b"U" || self.payload.is_empty() {
            return None;
        }
        let prefix = match self.payload[0] {
            0x00 => "",
            0x01 => "http://www.",
            0x02 => "https://www.",
            0x03 => "http://",
            0x04 => "https://",
            _ => return None,
        };
        let suffix = core::str::from_utf8(&self.payload[1..]).ok()?;
        Some(format!("{prefix}{suffix}"))
    }
}

/// Parses an NDEF byte message into one or more [`NdefRecord`]s.
pub fn parse_ndef_message(bytes: &[u8]) -> Result<Vec<NdefRecord>, NfcError> {
    if bytes.is_empty() {
        return Ok(Vec::new());
    }

    let mut records = Vec::new();
    let mut offset = 0usize;

    loop {
        if offset >= bytes.len() {
            return Err(NfcError::MalformedNdef("unexpected end before ME record"));
        }
        let flags = bytes[offset];
        offset += 1;

        let is_mb = (flags & 0x80) != 0;
        let is_me = (flags & 0x40) != 0;
        let is_cf = (flags & 0x20) != 0;
        let is_sr = (flags & 0x10) != 0;
        let is_il = (flags & 0x08) != 0;
        let tnf = NdefTnf::from_u8(flags);

        if records.is_empty() && !is_mb {
            return Err(NfcError::MalformedNdef("missing MB bit on first record"));
        }
        if is_cf {
            return Err(NfcError::MalformedNdef("chunked NDEF records unsupported"));
        }
        if offset >= bytes.len() {
            return Err(NfcError::MalformedNdef("truncated NDEF type_len"));
        }
        let type_len = bytes[offset] as usize;
        offset += 1;

        let payload_len = if is_sr {
            if offset >= bytes.len() {
                return Err(NfcError::MalformedNdef("truncated short payload_len"));
            }
            let l = bytes[offset] as usize;
            offset += 1;
            l
        } else {
            if offset + 4 > bytes.len() {
                return Err(NfcError::MalformedNdef("truncated 32-bit payload_len"));
            }
            let l = u32::from_be_bytes([
                bytes[offset],
                bytes[offset + 1],
                bytes[offset + 2],
                bytes[offset + 3],
            ]) as usize;
            offset += 4;
            l
        };

        let id_len = if is_il {
            if offset >= bytes.len() {
                return Err(NfcError::MalformedNdef("truncated id_len"));
            }
            let l = bytes[offset] as usize;
            offset += 1;
            l
        } else {
            0
        };

        let total_data = type_len
            .checked_add(id_len)
            .and_then(|n| n.checked_add(payload_len))
            .ok_or(NfcError::MalformedNdef("record field length overflow"))?;
        if offset + total_data > bytes.len() {
            return Err(NfcError::MalformedNdef("record fields exceed NDEF buffer"));
        }

        let record_type = bytes[offset..offset + type_len].to_vec();
        offset += type_len;
        let id = bytes[offset..offset + id_len].to_vec();
        offset += id_len;
        let payload = bytes[offset..offset + payload_len].to_vec();
        offset += payload_len;

        records.push(NdefRecord {
            tnf,
            record_type,
            id,
            payload,
        });

        if is_me {
            break;
        }
    }

    Ok(records)
}

/// Serializes a slice of [`NdefRecord`]s into standard binary NDEF format.
pub fn encode_ndef_message(records: &[NdefRecord]) -> Vec<u8> {
    if records.is_empty() {
        return vec![0xD0, 0x00, 0x00]; // MB + ME + SR Empty record
    }

    let mut out = Vec::new();
    let last_idx = records.len() - 1;
    for (idx, rec) in records.iter().enumerate() {
        let mut flags = (rec.tnf as u8) & 0x07;
        if idx == 0 {
            flags |= 0x80; // MB
        }
        if idx == last_idx {
            flags |= 0x40; // ME
        }
        let is_sr = rec.payload.len() < 256;
        if is_sr {
            flags |= 0x10;
        }
        if !rec.id.is_empty() {
            flags |= 0x08;
        }
        out.push(flags);
        out.push(rec.record_type.len().min(255) as u8);
        if is_sr {
            out.push(rec.payload.len() as u8);
        } else {
            out.extend_from_slice(&(rec.payload.len() as u32).to_be_bytes());
        }
        if !rec.id.is_empty() {
            out.push(rec.id.len().min(255) as u8);
        }
        out.extend_from_slice(&rec.record_type[..rec.record_type.len().min(255)]);
        if !rec.id.is_empty() {
            out.extend_from_slice(&rec.id[..rec.id.len().min(255)]);
        }
        out.extend_from_slice(&rec.payload);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ntag215_blank_image_checks_bcc_pwd_and_amiibo_id() {
        let uid = [0x04, 0xA1, 0xB2, 0xC3, 0xD4, 0xE5, 0xF6];
        let mut img = Ntag215Image::new_blank_with_uid(uid);
        assert_eq!(img.uid(), uid);
        assert!(img.verify_uid_bcc());
        assert_eq!(img.capability_container(), [0xE1, 0x10, 0x3E, 0x00]);
        assert!(img.amiibo_model_id().is_none());
        assert_eq!(img.read_ndef_payload().unwrap(), None);

        let nfc_uid = NfcUid::from_slice(&uid).unwrap();
        assert_eq!(nfc_uid.to_string(), "04:A1:B2:C3:D4:E5:F6");
        assert_eq!(
            nfc_uid.amiibo_write_password(),
            Some([
                0xA1 ^ 0xC3 ^ 0xAA,
                0xB2 ^ 0xD4 ^ 0x55,
                0xC3 ^ 0xE5 ^ 0xAA,
                0xD4 ^ 0xF6 ^ 0x55,
            ])
        );

        // Read-only UID pages cannot be overwritten; page 21..22 hold amiibo ID.
        assert_eq!(img.write_page(0, [0; 4]), Err(NfcError::ReadOnlyPage(0)));
        assert_eq!(
            img.write_page(200, [0; 4]),
            Err(NfcError::PageOutOfRange(200))
        );
        img.write_page(21, [0x01, 0x00, 0x00, 0x00]).unwrap();
        img.write_page(22, [0x00, 0x34, 0x00, 0x02]).unwrap();
        let id = img.amiibo_model_id().expect("amiibo ID present");
        assert_eq!(id.character_id(), 0x0100);
        assert_eq!(id.model_number(), 0x0034);
        assert_eq!(id.hex_id(), "0100000000340002");
    }

    #[test]
    fn ntag215_and_ndef_round_trip_short_and_long_messages() {
        let mut img = Ntag215Image::new_blank_with_uid([0x04, 1, 2, 3, 4, 5, 6]);

        let records = vec![
            NdefRecord::text("ja", "こんにちは libjoy2"),
            NdefRecord::uri("https://github.com/example/libjoy2"),
        ];
        let encoded = encode_ndef_message(&records);
        img.write_ndef_payload(&encoded).unwrap();

        let extracted = img.read_ndef_payload().unwrap().unwrap();
        let decoded = parse_ndef_message(&extracted).unwrap();
        assert_eq!(decoded, records);
        assert_eq!(decoded[0].as_text(), Some(("ja", "こんにちは libjoy2")));
        assert_eq!(
            decoded[1].as_uri().as_deref(),
            Some("https://github.com/example/libjoy2")
        );

        // Long (> 254 bytes) NDEF uses 3-byte `0xFF` TLV length encoding.
        let big_text = "x".repeat(300);
        let long_msg = encode_ndef_message(&[NdefRecord::text("en", &big_text)]);
        assert!(long_msg.len() > 254);
        img.write_ndef_payload(&long_msg).unwrap();
        let extracted_long = img.read_ndef_payload().unwrap().unwrap();
        let decoded_long = parse_ndef_message(&extracted_long).unwrap();
        assert_eq!(decoded_long[0].as_text(), Some(("en", big_text.as_str())));

        // Exceeding 504-byte NTAG215 user memory fails cleanly without truncation.
        let huge = vec![0xAA; 505];
        assert!(matches!(
            img.write_ndef_payload(&huge),
            Err(NfcError::NdefCapacityExceeded { .. })
        ));
    }

    #[test]
    fn rejects_invalid_image_and_uid_lengths() {
        assert_eq!(
            Ntag215Image::from_bytes(&[0u8; 539]),
            Err(NfcError::InvalidImageLength {
                expected: 540,
                actual: 539
            })
        );
        assert_eq!(
            NfcUid::from_slice(&[1, 2, 3]),
            Err(NfcError::InvalidUidLength(3))
        );
    }
}
