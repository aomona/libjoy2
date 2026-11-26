//! Serializable device profile combining controller metadata, stick calibrations, and input settings.

use crate::controller::ControllerConfig;
use crate::transport::DeviceId;
use joy2_input::{
    DeviceKind, FactoryDeviceInfo, ImuConfig, MouseConfig, Orientation, StickCalibration,
};
use joy2_protocol::FeatureMask;

/// Persistent per-controller calibration and input configuration profile.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ControllerProfile {
    pub device_id: DeviceId,
    pub kind: DeviceKind,
    pub factory_info: Option<FactoryDeviceInfo>,
    pub left_calibration: Option<StickCalibration>,
    pub right_calibration: Option<StickCalibration>,
    pub orientation: Orientation,
    pub mouse: MouseConfig,
    pub imu: ImuConfig,
    pub feature_mask: Option<FeatureMask>,
}

impl ControllerProfile {
    /// Builds a [`ControllerConfig`] pre-populated with this profile's calibrations and sensor settings.
    #[must_use]
    pub fn to_controller_config(&self) -> ControllerConfig {
        let mut cfg = ControllerConfig::default()
            .with_orientation(self.orientation)
            .with_mouse_config(self.mouse)
            .with_imu_config(self.imu);
        if let Some(left) = self.left_calibration {
            cfg = cfg.with_left_calibration(left);
        }
        if let Some(right) = self.right_calibration {
            cfg = cfg.with_right_calibration(right);
        }
        if let Some(mask) = self.feature_mask {
            cfg = cfg.with_feature_mask(mask);
        }
        cfg
    }

    /// Serializes this profile to pretty-printed JSON.
    #[cfg(feature = "serde")]
    pub fn to_json_pretty(&self) -> Result<String, serde_json::Error> {
        serde_json::to_string_pretty(self)
    }

    /// Deserializes a [`ControllerProfile`] from JSON text.
    #[cfg(feature = "serde")]
    pub fn from_json(json: &str) -> Result<Self, serde_json::Error> {
        serde_json::from_str(json)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use joy2_input::RgbColor;

    fn sample_profile() -> ControllerProfile {
        ControllerProfile {
            device_id: DeviceId("demo-jc2l".to_owned()),
            kind: DeviceKind::JoyCon2Left,
            factory_info: Some(FactoryDeviceInfo {
                serial_number: "HBW00000000001".to_owned(),
                vendor_id: 0x057E,
                product_id: 0x2067,
                hardware_flags: [0x01, 0x08, 0x02],
                body_color: Some(RgbColor {
                    r: 0x32,
                    g: 0x32,
                    b: 0x32,
                }),
                button_color: Some(RgbColor {
                    r: 0xAA,
                    g: 0xAA,
                    b: 0xAA,
                }),
                accent_color: Some(RgbColor {
                    r: 0x9B,
                    g: 0xE1,
                    b: 0xE6,
                }),
                secondary_color: Some(RgbColor {
                    r: 0x32,
                    g: 0x32,
                    b: 0x32,
                }),
            }),
            left_calibration: Some(StickCalibration {
                center_x: 1958,
                center_y: 2127,
                min_x: 798,
                max_x: 3236,
                min_y: 911,
                max_y: 3342,
            }),
            right_calibration: None,
            orientation: Orientation::Vertical,
            mouse: MouseConfig::default(),
            imu: ImuConfig::default(),
            feature_mask: Some(FeatureMask::ALL),
        }
    }

    #[test]
    fn profile_builds_controller_config() {
        let profile = sample_profile();
        let cfg = profile.to_controller_config();
        assert_eq!(cfg.input.orientation, Orientation::Vertical);
        assert_eq!(
            cfg.input.left_calibration,
            profile.left_calibration.unwrap()
        );
        assert_eq!(cfg.feature_mask, Some(FeatureMask::ALL));
    }

    #[cfg(feature = "serde")]
    #[test]
    fn profile_json_round_trip() {
        let profile = sample_profile();
        let json = profile.to_json_pretty().unwrap();
        let parsed = ControllerProfile::from_json(&json).unwrap();
        assert_eq!(parsed, profile);
    }
}
