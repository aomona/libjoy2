//! Command builders sent to the controller GATT write characteristics.

use bitflags::bitflags;

bitflags! {
    /// Feature activation bitmask used in the `649d4ac9-...` command sequence.
    #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
    #[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
    pub struct FeatureMask: u8 {
        const IMU = 0x04;
        const BATTERY_CURRENT = 0x20;
        const MAGNETOMETER = 0x80;
        const ALL = 0xFF;
    }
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn builds_feature_enable_frames() {
        assert_eq!(
            build_set_feature_mask(FeatureMask::IMU),
            [0x0C, 0x91, 0x01, 0x02, 0x00, 0x04, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00]
        );
        assert_eq!(
            build_activate_features(FeatureMask::ALL),
            [0x0C, 0x91, 0x01, 0x04, 0x00, 0x04, 0x00, 0x00, 0xFF, 0x00, 0x00, 0x00]
        );
    }
}
