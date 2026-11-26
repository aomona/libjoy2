//! SPI flash response parsing, factory device info (`0x00013000`), and stick calibration (`0x000130A8` / `0x000130E8`).

use crate::device::StickRaw;
use crate::report::{ProtocolError, unpack_stick_12bit};
use core::fmt;

/// Fixed 16-byte header length of a BLE `0x02 0x01 0x01 0x04` SPI flash response notification.
pub const SPI_RESPONSE_HEADER_LEN: usize = 16;

/// SPI flash base address storing serial number, VID/PID, hardware flags, and RGB chassis colors.
pub const SPI_ADDR_FACTORY_DEVICE_INFO: u32 = 0x0001_3000;

/// Default byte length read from [`SPI_ADDR_FACTORY_DEVICE_INFO`].
pub const SPI_LEN_FACTORY_DEVICE_INFO: u8 = 0x40;

/// SPI flash base address for primary (single Joy-Con or Left ProCon 2) 9-byte factory stick calibration.
pub const SPI_ADDR_PRIMARY_STICK_CAL: u32 = 0x0001_30A8;

/// SPI flash base address for secondary (Right ProCon 2) 9-byte factory stick calibration.
pub const SPI_ADDR_SECONDARY_STICK_CAL: u32 = 0x0001_30E8;

/// Hardware-verified read length for stick calibration SPI queries.
pub const SPI_LEN_STICK_CAL_READ: u8 = 0x40;

/// Parsed SPI flash read response received on [`COMMAND_RESPONSE`](crate::uuid::COMMAND_RESPONSE).
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SpiFlashResponse {
    pub address: u32,
    pub requested_len: u32,
    pub data: Vec<u8>,
}

impl SpiFlashResponse {
    /// Parses a raw BLE notification packet (`02 01 01 04 ...`) from `c765a961-...`.
    pub fn parse(packet: &[u8]) -> Result<Self, ProtocolError> {
        if packet.len() < SPI_RESPONSE_HEADER_LEN {
            return Err(ProtocolError::PayloadTooShort {
                expected: SPI_RESPONSE_HEADER_LEN,
                actual: packet.len(),
            });
        }
        if packet[0] != 0x02 || packet[1] != 0x01 || packet[3] != 0x04 {
            return Err(ProtocolError::UnexpectedResponseHeader {
                cmd: packet[0],
                dir: packet[1],
                subcmd: packet[3],
            });
        }

        let requested_len =
            u32::from_le_bytes([packet[8], packet[9], packet[10], packet[11]]);
        let address = u32::from_le_bytes([packet[12], packet[13], packet[14], packet[15]]);
        let payload = &packet[SPI_RESPONSE_HEADER_LEN..];
        let take_len = (requested_len as usize).min(payload.len());

        Ok(Self {
            address,
            requested_len,
            data: payload[..take_len].to_vec(),
        })
    }
}

/// 24-bit RGB hardware color stored in SPI flash (`0x00013019+`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct RgbColor {
    pub r: u8,
    pub g: u8,
    pub b: u8,
}

impl fmt::Display for RgbColor {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "#{:02X}{:02X}{:02X}", self.r, self.g, self.b)
    }
}

/// Factory identity and hardware color profile decoded from SPI flash `0x00013000`.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct FactoryDeviceInfo {
    pub serial_number: String,
    pub vendor_id: u16,
    pub product_id: u16,
    pub hardware_flags: [u8; 3],
    pub body_color: Option<RgbColor>,
    pub button_color: Option<RgbColor>,
    pub accent_color: Option<RgbColor>,
    pub secondary_color: Option<RgbColor>,
}

impl FactoryDeviceInfo {
    /// Parses factory device info from the payload bytes of an `0x00013000` SPI read.
    pub fn parse(data: &[u8]) -> Result<Self, ProtocolError> {
        const MIN_INFO_LEN: usize = 0x19;
        if data.len() < MIN_INFO_LEN {
            return Err(ProtocolError::PayloadTooShort {
                expected: MIN_INFO_LEN,
                actual: data.len(),
            });
        }

        let serial_end = data[0x02..0x12]
            .iter()
            .position(|&b| b == 0x00 || b == 0xFF)
            .map_or(0x12, |idx| 0x02 + idx);
        let serial_number = String::from_utf8_lossy(&data[0x02..serial_end])
            .trim()
            .to_owned();

        let vendor_id = u16::from_le_bytes([data[0x12], data[0x13]]);
        let product_id = u16::from_le_bytes([data[0x14], data[0x15]]);
        let hardware_flags = [data[0x16], data[0x17], data[0x18]];

        Ok(Self {
            serial_number,
            vendor_id,
            product_id,
            hardware_flags,
            body_color: parse_optional_rgb(data, 0x19),
            button_color: parse_optional_rgb(data, 0x1C),
            accent_color: parse_optional_rgb(data, 0x1F),
            secondary_color: parse_optional_rgb(data, 0x22),
        })
    }
}

fn parse_optional_rgb(data: &[u8], offset: usize) -> Option<RgbColor> {
    let slice = data.get(offset..offset + 3)?;
    if slice == [0xFF, 0xFF, 0xFF] {
        return None;
    }
    Some(RgbColor {
        r: slice[0],
        g: slice[1],
        b: slice[2],
    })
}

/// 9-byte packed 12-bit factory analog stick calibration decoded from `0x000130A8` or `0x000130E8`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct FactoryStickCalibration {
    pub center: StickRaw,
    pub max_delta: StickRaw,
    pub min_delta: StickRaw,
}

impl FactoryStickCalibration {
    /// Parses a 9-byte stick calibration entry.
    ///
    /// Returns `Ok(None)` when flash bytes are erased (`0xFF`), all zero, or contain a zeroed axis/delta.
    pub fn parse(data: &[u8]) -> Result<Option<Self>, ProtocolError> {
        if data.len() < 9 {
            return Err(ProtocolError::PayloadTooShort {
                expected: 9,
                actual: data.len(),
            });
        }

        let raw = &data[..9];
        if raw.iter().all(|&b| b == 0xFF) || raw.iter().all(|&b| b == 0x00) {
            return Ok(None);
        }

        let center = unpack_stick_12bit([raw[0], raw[1], raw[2]]);
        let max_delta = unpack_stick_12bit([raw[3], raw[4], raw[5]]);
        let min_delta = unpack_stick_12bit([raw[6], raw[7], raw[8]]);

        if center.x == 0
            || center.y == 0
            || max_delta.x == 0
            || max_delta.y == 0
            || min_delta.x == 0
            || min_delta.y == 0
        {
            return Ok(None);
        }

        Ok(Some(Self {
            center,
            max_delta,
            min_delta,
        }))
    }

    #[must_use]
    pub const fn min_x(self) -> u16 {
        self.center.x.saturating_sub(self.min_delta.x)
    }

    #[must_use]
    pub const fn max_x(self) -> u16 {
        let sum = self.center.x.saturating_add(self.max_delta.x);
        if sum > 4095 { 4095 } else { sum }
    }

    #[must_use]
    pub const fn min_y(self) -> u16 {
        self.center.y.saturating_sub(self.min_delta.y)
    }

    #[must_use]
    pub const fn max_y(self) -> u16 {
        let sum = self.center.y.saturating_add(self.max_delta.y);
        if sum > 4095 { 4095 } else { sum }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_anonymized_factory_device_info_response() {
        // Real 0x02 0x01 0x01 0x04 header + 0x13000 JC2(L) block with anonymized ASCII serial.
        let mut packet =
            hex::decode(
                "020101041078000040000000003001000100484257303030303030303030303100007e056720010802323232aaaaaa9be1e6323232ffffffffffffffffffffffffffffffffffffffffffffffffffffff",
            )
            .unwrap();
        assert_eq!(packet.len(), 80);

        let resp = SpiFlashResponse::parse(&packet).unwrap();
        assert_eq!(resp.address, SPI_ADDR_FACTORY_DEVICE_INFO);
        assert_eq!(resp.requested_len, 0x40);
        assert_eq!(resp.data.len(), 0x40);

        let info = FactoryDeviceInfo::parse(&resp.data).unwrap();
        assert_eq!(info.serial_number, "HBW00000000001");
        assert_eq!(info.vendor_id, 0x057E);
        assert_eq!(info.product_id, 0x2067);
        assert_eq!(info.hardware_flags, [0x01, 0x08, 0x02]);
        assert_eq!(info.body_color.unwrap().to_string(), "#323232");
        assert_eq!(info.button_color.unwrap().to_string(), "#AAAAAA");
        assert_eq!(info.accent_color.unwrap().to_string(), "#9BE1E6");
        assert_eq!(info.secondary_color.unwrap().to_string(), "#323232");

        // Corrupt header is rejected cleanly.
        packet[0] = 0x09;
        assert_eq!(
            SpiFlashResponse::parse(&packet).unwrap_err(),
            ProtocolError::UnexpectedResponseHeader {
                cmd: 0x09,
                dir: 0x01,
                subcmd: 0x04,
            }
        );
    }

    #[test]
    fn parses_real_jc2l_factory_stick_calibration_and_handles_erased_flash() {
        let packet = hex::decode(
            "020101041078000040000000a8300100a6f784fef44b88044cffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffff",
        )
        .unwrap();

        let resp = SpiFlashResponse::parse(&packet).unwrap();
        assert_eq!(resp.address, SPI_ADDR_PRIMARY_STICK_CAL);
        assert_eq!(resp.data.len(), 0x40);

        let cal = FactoryStickCalibration::parse(&resp.data)
            .unwrap()
            .expect("present primary calibration");
        assert_eq!(cal.center, StickRaw { x: 1958, y: 2127 });
        assert_eq!(cal.max_delta, StickRaw { x: 1278, y: 1215 });
        assert_eq!(cal.min_delta, StickRaw { x: 1160, y: 1216 });
        assert_eq!(cal.min_x(), 798);
        assert_eq!(cal.max_x(), 3236);
        assert_eq!(cal.min_y(), 911);
        assert_eq!(cal.max_y(), 3342);

        // Erased 0xFF flash returns Ok(None).
        assert_eq!(FactoryStickCalibration::parse(&[0xFF; 16]).unwrap(), None);
        assert_eq!(FactoryStickCalibration::parse(&[0x00; 16]).unwrap(), None);
        assert!(FactoryStickCalibration::parse(&[0xFF; 8]).is_err());
    }
}
