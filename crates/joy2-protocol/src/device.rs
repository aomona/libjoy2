//! Core device, button, and stick metadata types shared across `libjoy2`.

use bitflags::bitflags;
use core::fmt;

/// Identified Nintendo Switch 2 controller model (Joy-Con 2 / Pro Controller 2).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[doc(alias = "joycon2")]
#[doc(alias = "Joy-Con 2")]
#[doc(alias = "switch2")]
#[non_exhaustive]
pub enum DeviceKind {
    /// Left Joy-Con 2 controller.
    JoyCon2Left,
    /// Right Joy-Con 2 controller.
    JoyCon2Right,
    /// Nintendo Switch 2 Pro Controller.
    ProController2,
    /// Candidate Switch 2 controller whose exact model is not yet identified.
    Unknown,
}

impl fmt::Display for DeviceKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::JoyCon2Left => f.write_str("Joy-Con 2 (L)"),
            Self::JoyCon2Right => f.write_str("Joy-Con 2 (R)"),
            Self::ProController2 => f.write_str("Pro Controller 2"),
            Self::Unknown => f.write_str("Unknown Switch 2 Device"),
        }
    }
}

impl DeviceKind {
    /// Returns the hardware capabilities associated with this device kind.
    #[must_use]
    pub const fn capabilities(self) -> Capabilities {
        match self {
            Self::JoyCon2Left => Capabilities {
                buttons: Buttons::DPAD_UP
                    .union(Buttons::DPAD_DOWN)
                    .union(Buttons::DPAD_LEFT)
                    .union(Buttons::DPAD_RIGHT)
                    .union(Buttons::L)
                    .union(Buttons::ZL)
                    .union(Buttons::SL)
                    .union(Buttons::SR)
                    .union(Buttons::MINUS)
                    .union(Buttons::CAPTURE)
                    .union(Buttons::L3),
                has_left_stick: true,
                has_right_stick: false,
                has_mouse_sensor: true,
                has_imu: true,
                has_magnetometer: true,
                has_haptics: true,
                player_led_count: 4,
                has_nfc: false,
                has_audio_jack: false,
            },
            Self::JoyCon2Right => Capabilities {
                buttons: Buttons::A
                    .union(Buttons::B)
                    .union(Buttons::X)
                    .union(Buttons::Y)
                    .union(Buttons::R)
                    .union(Buttons::ZR)
                    .union(Buttons::SL)
                    .union(Buttons::SR)
                    .union(Buttons::PLUS)
                    .union(Buttons::HOME)
                    .union(Buttons::C)
                    .union(Buttons::R3),
                has_left_stick: false,
                has_right_stick: true,
                has_mouse_sensor: true,
                has_imu: true,
                has_magnetometer: true,
                has_haptics: true,
                player_led_count: 4,
                has_nfc: true,
                has_audio_jack: false,
            },
            Self::ProController2 => Capabilities {
                buttons: Buttons::DPAD_UP
                    .union(Buttons::DPAD_DOWN)
                    .union(Buttons::DPAD_LEFT)
                    .union(Buttons::DPAD_RIGHT)
                    .union(Buttons::A)
                    .union(Buttons::B)
                    .union(Buttons::X)
                    .union(Buttons::Y)
                    .union(Buttons::L)
                    .union(Buttons::ZL)
                    .union(Buttons::R)
                    .union(Buttons::ZR)
                    .union(Buttons::MINUS)
                    .union(Buttons::PLUS)
                    .union(Buttons::HOME)
                    .union(Buttons::CAPTURE)
                    .union(Buttons::C)
                    .union(Buttons::L3)
                    .union(Buttons::R3)
                    .union(Buttons::GL)
                    .union(Buttons::GR),
                has_left_stick: true,
                has_right_stick: true,
                has_mouse_sensor: false,
                has_imu: true,
                has_magnetometer: true,
                has_haptics: true,
                player_led_count: 4,
                has_nfc: true,
                has_audio_jack: true,
            },
            Self::Unknown => Capabilities {
                buttons: Buttons::empty(),
                has_left_stick: false,
                has_right_stick: false,
                has_mouse_sensor: false,
                has_imu: false,
                has_magnetometer: false,
                has_haptics: false,
                player_led_count: 0,
                has_nfc: false,
                has_audio_jack: false,
            },
        }
    }
}

/// Hardware capabilities of a connected controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Capabilities {
    pub buttons: Buttons,
    pub has_left_stick: bool,
    pub has_right_stick: bool,
    pub has_mouse_sensor: bool,
    pub has_imu: bool,
    pub has_magnetometer: bool,
    pub has_haptics: bool,
    pub player_led_count: u8,
    pub has_nfc: bool,
    pub has_audio_jack: bool,
}

/// Physical grip orientation used for stick and directional mapping.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum Orientation {
    /// Standard vertical handheld grip (typical for single-hand left-hand drawing devices).
    #[default]
    Vertical,
    /// Sideways horizontal grip (e.g., Joy-Con held horizontally with SL/SR on top).
    Horizontal,
}

/// Identifies left or right analog stick.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum StickSide {
    Left,
    Right,
}

/// Uncalibrated 12-bit packed stick coordinates (`0..=4095`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct StickRaw {
    pub x: u16,
    pub y: u16,
}

/// Physical buttons supported across Joy-Con 2 (L), Joy-Con 2 (R), and Pro Controller 2.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[repr(u8)]
#[non_exhaustive]
pub enum Button {
    DpadUp = 0,
    DpadDown = 1,
    DpadLeft = 2,
    DpadRight = 3,
    A = 4,
    B = 5,
    X = 6,
    Y = 7,
    L = 8,
    ZL = 9,
    R = 10,
    ZR = 11,
    SL = 12,
    SR = 13,
    Minus = 14,
    Plus = 15,
    Home = 16,
    Capture = 17,
    C = 18,
    L3 = 19,
    R3 = 20,
    GL = 21,
    GR = 22,
}

impl Button {
    /// All physical [`Button`] variants in canonical bit order.
    pub const ALL: [Self; 23] = [
        Self::DpadUp,
        Self::DpadDown,
        Self::DpadLeft,
        Self::DpadRight,
        Self::A,
        Self::B,
        Self::X,
        Self::Y,
        Self::L,
        Self::ZL,
        Self::R,
        Self::ZR,
        Self::SL,
        Self::SR,
        Self::Minus,
        Self::Plus,
        Self::Home,
        Self::Capture,
        Self::C,
        Self::L3,
        Self::R3,
        Self::GL,
        Self::GR,
    ];

    /// Converts a single [`Button`] variant into its corresponding [`Buttons`] flag.
    #[must_use]
    pub const fn as_flag(self) -> Buttons {
        match self {
            Self::DpadUp => Buttons::DPAD_UP,
            Self::DpadDown => Buttons::DPAD_DOWN,
            Self::DpadLeft => Buttons::DPAD_LEFT,
            Self::DpadRight => Buttons::DPAD_RIGHT,
            Self::A => Buttons::A,
            Self::B => Buttons::B,
            Self::X => Buttons::X,
            Self::Y => Buttons::Y,
            Self::L => Buttons::L,
            Self::ZL => Buttons::ZL,
            Self::R => Buttons::R,
            Self::ZR => Buttons::ZR,
            Self::SL => Buttons::SL,
            Self::SR => Buttons::SR,
            Self::Minus => Buttons::MINUS,
            Self::Plus => Buttons::PLUS,
            Self::Home => Buttons::HOME,
            Self::Capture => Buttons::CAPTURE,
            Self::C => Buttons::C,
            Self::L3 => Buttons::L3,
            Self::R3 => Buttons::R3,
            Self::GL => Buttons::GL,
            Self::GR => Buttons::GR,
        }
    }
}

bitflags! {
    /// Zero-allocation bitmask representing currently active buttons.
    #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
    #[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
    pub struct Buttons: u32 {
        const DPAD_UP    = 1 << 0;
        const DPAD_DOWN  = 1 << 1;
        const DPAD_LEFT  = 1 << 2;
        const DPAD_RIGHT = 1 << 3;
        const A          = 1 << 4;
        const B          = 1 << 5;
        const X          = 1 << 6;
        const Y          = 1 << 7;
        const L          = 1 << 8;
        const ZL         = 1 << 9;
        const R          = 1 << 10;
        const ZR         = 1 << 11;
        const SL         = 1 << 12;
        const SR         = 1 << 13;
        const MINUS      = 1 << 14;
        const PLUS       = 1 << 15;
        const HOME       = 1 << 16;
        const CAPTURE    = 1 << 17;
        const C          = 1 << 18;
        const L3         = 1 << 19;
        const R3         = 1 << 20;
        const GL         = 1 << 21;
        const GR         = 1 << 22;
    }
}

impl Buttons {
    /// Iterates over every individual [`Button`] currently set in this bitmask.
    pub fn iter_buttons(self) -> impl Iterator<Item = Button> {
        Button::ALL
            .iter()
            .copied()
            .filter(move |b| self.contains(b.as_flag()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn device_capabilities_match_hardware_specs() {
        let jc_l = DeviceKind::JoyCon2Left.capabilities();
        assert!(jc_l.has_left_stick);
        assert!(!jc_l.has_right_stick);
        assert!(jc_l.has_mouse_sensor);
        assert!(!jc_l.has_nfc);
        assert!(!jc_l.has_audio_jack);
        assert!(
            jc_l.buttons
                .contains(Buttons::SL | Buttons::SR | Buttons::ZL)
        );
        assert!(!jc_l.buttons.contains(Buttons::C));

        let jc_r = DeviceKind::JoyCon2Right.capabilities();
        assert!(!jc_r.has_left_stick);
        assert!(jc_r.has_right_stick);
        assert!(jc_r.has_mouse_sensor);
        assert!(jc_r.has_nfc);
        assert!(
            jc_r.buttons
                .contains(Buttons::C | Buttons::HOME | Buttons::ZR)
        );

        let pro = DeviceKind::ProController2.capabilities();
        assert!(pro.has_left_stick && pro.has_right_stick);
        assert!(!pro.has_mouse_sensor);
        assert!(pro.has_nfc);
        assert!(pro.has_audio_jack);
        assert!(pro.buttons.contains(Buttons::GL | Buttons::GR | Buttons::C));
    }

    #[test]
    fn button_as_flag_matches_expected_bits() {
        assert_eq!(Button::C.as_flag(), Buttons::C);
        assert_eq!(Button::GL.as_flag(), Buttons::GL);
        assert_eq!(Button::GR.as_flag(), Buttons::GR);
    }
}
