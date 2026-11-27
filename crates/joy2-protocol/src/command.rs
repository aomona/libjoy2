//! Command builders sent to the controller GATT write characteristics.

use crate::advertising::BtAddress;
use crate::report::ProtocolError;
use bitflags::bitflags;

/// Vendor command ID for Switch 2 Bluetooth pseudo-OOB host bonding (`` `[実機検証済み]` ``).
pub const CMD_BLUETOOTH_PAIRING: u8 = 0x15;
/// Step 1 (`0x15/0x01`): Exchange host and controller Bluetooth addresses.
pub const SUBCMD_BOND_EXCHANGE_ADDRESSES: u8 = 0x01;
/// Step 3 (`0x15/0x02`): Send LTK confirmation challenge.
pub const SUBCMD_BOND_CONFIRM_LTK: u8 = 0x02;
/// Step 4 (`0x15/0x03`): Commit host address and LTK to controller flash.
pub const SUBCMD_BOND_FINALISE: u8 = 0x03;
/// Step 2 (`0x15/0x04`): Exchange 16-byte public keys used for LTK derivation.
pub const SUBCMD_BOND_EXCHANGE_KEYS: u8 = 0x04;

bitflags! {
    /// Feature activation bitmask used in the `649d4ac9-...` command sequence.
    #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
    #[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
    pub struct FeatureMask: u8 {
        const BUTTONS = 0x01;
        const STICKS = 0x02;
        const IMU = 0x04;
        const MOUSE = 0x10;
        const BATTERY_CURRENT = 0x20;
        const MAGNETOMETER = 0x80;
        const ALL = 0xFF;
    }
}

bitflags! {
    /// 4-bit Player LED bitmask (`LED_1`..`LED_4`) verified on real Joy-Con 2 hardware via `0x09 0x91`.
    #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
    #[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
    pub struct PlayerLedMask: u8 {
        const LED_1 = 0x01;
        const LED_2 = 0x02;
        const LED_3 = 0x04;
        const LED_4 = 0x08;
        const ALL   = 0x0F;
    }
}

impl PlayerLedMask {
    /// Returns the solid bar mask corresponding to player number `1..=4` (empty otherwise).
    #[must_use]
    pub const fn from_player_number(player: u8) -> Self {
        match player {
            1 => Self::LED_1,
            2 => Self::LED_1.union(Self::LED_2),
            3 => Self::LED_1.union(Self::LED_2).union(Self::LED_3),
            4 => Self::ALL,
            _ => Self::empty(),
        }
    }
}

/// Built-in HD Rumble 2 preset triggered via `0x0A 0x91`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[non_exhaustive]
pub enum HapticPreset {
    /// Standard Switch 2 connection confirmation chime/pulse (`0x03`, hardware-verified).
    Connect,
    /// Raw preset sample identifier byte passed directly to `0x0A 0x91`.
    Raw(u8),
}

impl HapticPreset {
    /// Returns the raw hardware `sample_id` byte for this preset.
    #[must_use]
    pub const fn sample_id(self) -> u8 {
        match self {
            Self::Connect => 0x03,
            Self::Raw(id) => id,
        }
    }
}

/// Generic parsed notification response received on [`COMMAND_RESPONSE`](crate::uuid::COMMAND_RESPONSE).
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct VendorResponseFrame {
    pub cmd: u8,
    pub direction: u8,
    pub interface: u8,
    pub subcmd: u8,
    pub status: [u8; 4],
    pub payload: Vec<u8>,
}

impl VendorResponseFrame {
    /// Parses a generic `0x91`-family command response packet (minimum 8-byte header).
    pub fn parse(packet: &[u8]) -> Result<Self, ProtocolError> {
        if packet.len() < 8 {
            return Err(ProtocolError::PayloadTooShort {
                expected: 8,
                actual: packet.len(),
            });
        }
        Ok(Self {
            cmd: packet[0],
            direction: packet[1],
            interface: packet[2],
            subcmd: packet[3],
            status: [packet[4], packet[5], packet[6], packet[7]],
            payload: packet[8..].to_vec(),
        })
    }
}

/// Builds a generic Switch 2 BLE `0x91` vendor command packet (`cmd`, `0x91`, `0x01`, `subcmd`, len LE, `payload`).
#[must_use]
pub fn build_vendor_91_command(cmd: u8, subcmd: u8, payload: &[u8]) -> Vec<u8> {
    let payload_len = u16::try_from(payload.len()).unwrap_or(u16::MAX);
    let len_le = payload_len.to_le_bytes();
    let mut out = Vec::with_capacity(8 + payload_len as usize);
    out.extend_from_slice(&[cmd, 0x91, 0x01, subcmd, 0x00, len_le[0], len_le[1], 0x00]);
    out.extend_from_slice(&payload[..payload_len as usize]);
    out
}

/// Builds step 1 of the sensor activation sequence (`Set Feature Mask`).
#[must_use]
pub const fn build_set_feature_mask(mask: FeatureMask) -> [u8; 12] {
    [
        0x0C,
        0x91,
        0x01,
        0x02,
        0x00,
        0x04,
        0x00,
        0x00,
        mask.bits(),
        0x00,
        0x00,
        0x00,
    ]
}

/// Builds step 2 of the sensor activation sequence (`Activate Features`).
#[must_use]
pub const fn build_activate_features(mask: FeatureMask) -> [u8; 12] {
    [
        0x0C,
        0x91,
        0x01,
        0x04,
        0x00,
        0x04,
        0x00,
        0x00,
        mask.bits(),
        0x00,
        0x00,
        0x00,
    ]
}

/// Builds a `0x09 0x91` BLE command to set the 4-bit player LED mask (bits `0..=3`).
#[must_use]
pub const fn build_set_player_leds(led_mask: u8) -> [u8; 16] {
    [
        0x09, 0x91, 0x01, 0x07, 0x00, 0x08, 0x00, 0x00, led_mask, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00,
    ]
}

/// Builds a `0x0A 0x91` BLE command to trigger a built-in HD Rumble 2 haptic preset (`sample_id`).
#[must_use]
pub const fn build_play_haptic_preset(sample_id: u8) -> [u8; 12] {
    [
        0x0A, 0x91, 0x01, 0x02, 0x00, 0x04, 0x00, 0x00, sample_id, 0x00, 0x00, 0x00,
    ]
}

/// Builds the `0x0A 0x91 0x01 0x08` BLE command that enables raw HD Rumble 2 waveform streaming
/// (`` `[実機検証済み (Joy-Con 2 L/R)]` ``).
#[must_use]
pub const fn build_enable_hd_rumble() -> [u8; 28] {
    [
        0x0A, 0x91, 0x01, 0x08, 0x00, 0x14, 0x00, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
        0xFF, 0xFF, 0x35, 0x00, 0x46, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    ]
}

/// Builds a `0x02 0x91` BLE command requesting a SPI flash read at `address` of `length` bytes.
#[must_use]
pub const fn build_spi_flash_read(address: u32, length: u8) -> [u8; 16] {
    let addr = address.to_le_bytes();
    [
        0x02, 0x91, 0x01, 0x04, 0x00, 0x08, 0x00, 0x00, length, 0x7E, 0x00, 0x00, addr[0], addr[1],
        addr[2], addr[3],
    ]
}

/// Builds the 14-byte payload for bonding step 1 (`0x15 / 0x01` Exchange Addresses)
/// (`` `[実機検証済み]` ``).
#[must_use]
pub const fn build_bond_exchange_addresses_payload(host: BtAddress) -> [u8; 14] {
    let le = host.to_le_bytes();
    [
        0x00, 0x02, le[0], le[1], le[2], le[3], le[4], le[5], le[0], le[1], le[2], le[3], le[4],
        le[5],
    ]
}

/// Builds the full 22-byte BLE command for bonding step 1 (`0x15 / 0x01` Exchange Addresses)
/// (`` `[実機検証済み]` ``).
#[must_use]
pub const fn build_bond_exchange_addresses(host: BtAddress) -> [u8; 22] {
    let p = build_bond_exchange_addresses_payload(host);
    [
        CMD_BLUETOOTH_PAIRING,
        0x91,
        0x01,
        SUBCMD_BOND_EXCHANGE_ADDRESSES,
        0x00,
        0x0E,
        0x00,
        0x00,
        p[0],
        p[1],
        p[2],
        p[3],
        p[4],
        p[5],
        p[6],
        p[7],
        p[8],
        p[9],
        p[10],
        p[11],
        p[12],
        p[13],
    ]
}

const fn build_bond_16b_payload(bytes: [u8; 16]) -> [u8; 17] {
    [
        0x00, bytes[0], bytes[1], bytes[2], bytes[3], bytes[4], bytes[5], bytes[6], bytes[7],
        bytes[8], bytes[9], bytes[10], bytes[11], bytes[12], bytes[13], bytes[14], bytes[15],
    ]
}

const fn build_bond_16b_command(subcmd: u8, bytes: [u8; 16]) -> [u8; 25] {
    [
        CMD_BLUETOOTH_PAIRING,
        0x91,
        0x01,
        subcmd,
        0x00,
        0x11,
        0x00,
        0x00,
        0x00,
        bytes[0],
        bytes[1],
        bytes[2],
        bytes[3],
        bytes[4],
        bytes[5],
        bytes[6],
        bytes[7],
        bytes[8],
        bytes[9],
        bytes[10],
        bytes[11],
        bytes[12],
        bytes[13],
        bytes[14],
        bytes[15],
    ]
}

/// Builds the 17-byte payload for bonding step 2 (`0x15 / 0x04` Exchange Keys)
/// (`` `[実機検証済み]` ``).
#[must_use]
pub const fn build_bond_exchange_keys_payload(key1: [u8; 16]) -> [u8; 17] {
    build_bond_16b_payload(key1)
}

/// Builds the full 25-byte BLE command for bonding step 2 (`0x15 / 0x04` Exchange Keys)
/// (`` `[実機検証済み]` ``).
#[must_use]
pub const fn build_bond_exchange_keys(key1: [u8; 16]) -> [u8; 25] {
    build_bond_16b_command(SUBCMD_BOND_EXCHANGE_KEYS, key1)
}

/// Builds the 17-byte payload for bonding step 3 (`0x15 / 0x02` Confirm LTK Challenge)
/// (`` `[実機検証済み]` ``).
#[must_use]
pub const fn build_bond_confirm_ltk_payload(key2: [u8; 16]) -> [u8; 17] {
    build_bond_16b_payload(key2)
}

/// Builds the full 25-byte BLE command for bonding step 3 (`0x15 / 0x02` Confirm LTK Challenge)
/// (`` `[実機検証済み]` ``).
#[must_use]
pub const fn build_bond_confirm_ltk(key2: [u8; 16]) -> [u8; 25] {
    build_bond_16b_command(SUBCMD_BOND_CONFIRM_LTK, key2)
}

/// Builds the 1-byte payload for bonding step 4 (`0x15 / 0x03` Finalise Pairing)
/// (`` `[実機検証済み]` ``).
#[must_use]
pub const fn build_bond_finalise_payload() -> [u8; 1] {
    [0x00]
}

/// Builds the full 9-byte BLE command for bonding step 4 (`0x15 / 0x03` Finalise Pairing)
/// (`` `[実機検証済み]` ``).
#[must_use]
pub const fn build_bond_finalise() -> [u8; 9] {
    [
        CMD_BLUETOOTH_PAIRING,
        0x91,
        0x01,
        SUBCMD_BOND_FINALISE,
        0x00,
        0x01,
        0x00,
        0x00,
        0x00,
    ]
}

/// Extracts the controller's Bluetooth address from a `0x15 / 0x01` response frame, if present.
#[must_use]
pub fn parse_bond_exchange_addresses_response(frame: &VendorResponseFrame) -> Option<BtAddress> {
    if frame.cmd != CMD_BLUETOOTH_PAIRING
        || frame.subcmd != SUBCMD_BOND_EXCHANGE_ADDRESSES
        || frame.payload.len() < 9
    {
        return None;
    }
    let addr = BtAddress::from_le_bytes([
        frame.payload[3],
        frame.payload[4],
        frame.payload[5],
        frame.payload[6],
        frame.payload[7],
        frame.payload[8],
    ]);
    (!addr.is_zero()).then_some(addr)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn builds_feature_enable_frames() {
        assert_eq!(
            build_set_feature_mask(FeatureMask::IMU),
            [
                0x0C, 0x91, 0x01, 0x02, 0x00, 0x04, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00
            ]
        );
        assert_eq!(
            build_activate_features(FeatureMask::ALL),
            [
                0x0C, 0x91, 0x01, 0x04, 0x00, 0x04, 0x00, 0x00, 0xFF, 0x00, 0x00, 0x00
            ]
        );
        assert_eq!(FeatureMask::BUTTONS.bits(), 0x01);
        assert_eq!(FeatureMask::STICKS.bits(), 0x02);
        assert_eq!(FeatureMask::MOUSE.bits(), 0x10);
    }

    #[test]
    fn builds_led_haptic_and_spi_flash_commands() {
        assert_eq!(
            build_set_player_leds(0x05),
            [
                0x09, 0x91, 0x01, 0x07, 0x00, 0x08, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00,
                0x00, 0x00
            ]
        );
        assert_eq!(
            build_play_haptic_preset(0x03),
            [
                0x0A, 0x91, 0x01, 0x02, 0x00, 0x04, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00
            ]
        );
        assert_eq!(
            build_enable_hd_rumble(),
            [
                0x0A, 0x91, 0x01, 0x08, 0x00, 0x14, 0x00, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
                0xFF, 0xFF, 0xFF, 0x35, 0x00, 0x46, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            ]
        );
        assert_eq!(
            build_spi_flash_read(0x0001_30A8, 0x40),
            [
                0x02, 0x91, 0x01, 0x04, 0x00, 0x08, 0x00, 0x00, 0x40, 0x7E, 0x00, 0x00, 0xA8, 0x30,
                0x01, 0x00
            ]
        );
    }

    #[test]
    fn player_led_mask_and_haptic_preset_helpers_work() {
        assert_eq!(PlayerLedMask::from_player_number(0), PlayerLedMask::empty());
        assert_eq!(PlayerLedMask::from_player_number(1), PlayerLedMask::LED_1);
        assert_eq!(
            PlayerLedMask::from_player_number(2),
            PlayerLedMask::LED_1 | PlayerLedMask::LED_2
        );
        assert_eq!(
            PlayerLedMask::from_player_number(3),
            PlayerLedMask::LED_1 | PlayerLedMask::LED_2 | PlayerLedMask::LED_3
        );
        assert_eq!(PlayerLedMask::from_player_number(4), PlayerLedMask::ALL);
        assert_eq!(PlayerLedMask::from_player_number(9), PlayerLedMask::empty());

        assert_eq!(HapticPreset::Connect.sample_id(), 0x03);
        assert_eq!(HapticPreset::Raw(0x07).sample_id(), 0x07);
    }

    #[test]
    fn vendor_91_command_and_response_frame_roundtrip() {
        let built = build_vendor_91_command(0x0A, 0x02, &[0x03, 0x00, 0x00, 0x00]);
        assert_eq!(built, build_play_haptic_preset(0x03));

        let custom = build_vendor_91_command(0x10, 0x01, &[0xAA, 0xBB]);
        assert_eq!(
            custom,
            vec![0x10, 0x91, 0x01, 0x01, 0x00, 0x02, 0x00, 0x00, 0xAA, 0xBB]
        );

        let raw_resp = [0x02, 0x01, 0x01, 0x04, 0x10, 0x78, 0x00, 0x00, 0xDE, 0xAD];
        let parsed = VendorResponseFrame::parse(&raw_resp).unwrap();
        assert_eq!(parsed.cmd, 0x02);
        assert_eq!(parsed.direction, 0x01);
        assert_eq!(parsed.interface, 0x01);
        assert_eq!(parsed.subcmd, 0x04);
        assert_eq!(parsed.status, [0x10, 0x78, 0x00, 0x00]);
        assert_eq!(parsed.payload, vec![0xDE, 0xAD]);

        assert!(VendorResponseFrame::parse(&[0x02; 7]).is_err());
    }

    #[test]
    fn builds_0x15_bonding_commands_and_parses_controller_address_response() {
        let host = BtAddress::parse("48:F1:EB:85:11:5E").unwrap();
        let step1 = build_bond_exchange_addresses(host);
        assert_eq!(
            step1.as_slice(),
            build_vendor_91_command(
                CMD_BLUETOOTH_PAIRING,
                SUBCMD_BOND_EXCHANGE_ADDRESSES,
                &build_bond_exchange_addresses_payload(host)
            )
            .as_slice()
        );
        assert_eq!(
            step1,
            [
                0x15, 0x91, 0x01, 0x01, 0x00, 0x0E, 0x00, 0x00, 0x00, 0x02, 0x5E, 0x11, 0x85, 0xEB,
                0xF1, 0x48, 0x5E, 0x11, 0x85, 0xEB, 0xF1, 0x48,
            ]
        );

        let key1 = [
            0x35, 0x03, 0xE9, 0x29, 0x82, 0x87, 0x71, 0x24, 0xBE, 0xA8, 0x0C, 0x66, 0x46, 0x15,
            0x83, 0x4B,
        ];
        let step2 = build_bond_exchange_keys(key1);
        assert_eq!(
            step2.as_slice(),
            build_vendor_91_command(
                CMD_BLUETOOTH_PAIRING,
                SUBCMD_BOND_EXCHANGE_KEYS,
                &build_bond_exchange_keys_payload(key1)
            )
            .as_slice()
        );
        assert_eq!(
            &step2[..9],
            &[0x15, 0x91, 0x01, 0x04, 0x00, 0x11, 0x00, 0x00, 0x00]
        );
        assert_eq!(&step2[9..], &key1);

        let key2 = [0xAA; 16];
        let step3 = build_bond_confirm_ltk(key2);
        assert_eq!(
            step3.as_slice(),
            build_vendor_91_command(
                CMD_BLUETOOTH_PAIRING,
                SUBCMD_BOND_CONFIRM_LTK,
                &build_bond_confirm_ltk_payload(key2)
            )
            .as_slice()
        );
        assert_eq!(
            &step3[..9],
            &[0x15, 0x91, 0x01, 0x02, 0x00, 0x11, 0x00, 0x00, 0x00]
        );

        let step4 = build_bond_finalise();
        assert_eq!(
            step4.as_slice(),
            build_vendor_91_command(
                CMD_BLUETOOTH_PAIRING,
                SUBCMD_BOND_FINALISE,
                &build_bond_finalise_payload()
            )
            .as_slice()
        );
        assert_eq!(
            step4,
            [0x15, 0x91, 0x01, 0x03, 0x00, 0x01, 0x00, 0x00, 0x00]
        );

        // Simulated 0x15/0x01 response returning controller MAC 11:22:33:44:55:66 (LE in payload[3..9])
        let resp = VendorResponseFrame::parse(&[
            0x15, 0x01, 0x01, 0x01, 0x10, 0x78, 0x00, 0x00, 0x01, 0x00, 0x01, 0x66, 0x55, 0x44,
            0x33, 0x22, 0x11,
        ])
        .unwrap();
        assert_eq!(
            parse_bond_exchange_addresses_response(&resp),
            Some(BtAddress::parse("11:22:33:44:55:66").unwrap())
        );
    }
}
