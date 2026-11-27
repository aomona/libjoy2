//! Host Bluetooth bonding helpers for Switch 2 controller wake-on-button reconnection.

use crate::error::Joy2Error;
use joy2_protocol::BtAddress;
use std::collections::hash_map::RandomState;
use std::hash::{BuildHasher, Hasher};
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{SystemTime, UNIX_EPOCH};

/// Result returned after completing the Switch 2 `0x15` pseudo-OOB host bonding sequence
/// (`` `[実機検証済み]` ``).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct BondResult {
    /// Host Bluetooth MAC address written into the controller's active bond slot.
    pub host_address: BtAddress,
    /// Controller's own Bluetooth MAC address returned in step 1 (`0x15 / 0x01`), if present.
    pub controller_address: Option<BtAddress>,
}

/// Detects the local host Bluetooth adapter MAC address using safe OS queries.
///
/// Because platform tools such as `system_profiler` spawn a subprocess on macOS, callers inside an
/// async runtime should invoke [`Controller::bond_to_this_host`](crate::Controller::bond_to_this_host)
/// or wrap this function in `tokio::task::spawn_blocking`.
pub fn detect_local_bluetooth_address() -> Result<BtAddress, Joy2Error> {
    #[cfg(target_os = "macos")]
    {
        let output = std::process::Command::new("system_profiler")
            .args(["SPBluetoothDataType", "-json"])
            .output()
            .map_err(|e| {
                Joy2Error::Transport(format!(
                    "failed to query local Bluetooth address via system_profiler: {e}"
                ))
            })?;
        if !output.status.success() {
            return Err(Joy2Error::Transport(format!(
                "system_profiler SPBluetoothDataType exited with status {}",
                output.status
            )));
        }
        let stdout = String::from_utf8_lossy(&output.stdout);
        parse_macos_system_profiler_json(&stdout).ok_or_else(|| {
            Joy2Error::Transport(
                "could not find host `controller_address` in system_profiler SPBluetoothDataType output; pass `--host-mac AA:BB:CC:DD:EE:FF` explicitly".into(),
            )
        })
    }

    #[cfg(target_os = "linux")]
    {
        if let Ok(raw) = std::fs::read_to_string("/sys/class/bluetooth/hci0/address")
            && let Ok(addr) = BtAddress::parse(&raw)
            && !addr.is_zero()
        {
            return Ok(addr);
        }
        if let Ok(output) = std::process::Command::new("bluetoothctl")
            .arg("show")
            .output()
            && output.status.success()
        {
            let stdout = String::from_utf8_lossy(&output.stdout);
            if let Some(addr) = parse_linux_bluetoothctl_show(&stdout) {
                return Ok(addr);
            }
        }
        Err(Joy2Error::Transport(
            "could not detect local Bluetooth address via /sys/class/bluetooth/hci0/address or bluetoothctl; pass an explicit BtAddress".into(),
        ))
    }

    #[cfg(target_os = "windows")]
    {
        for script in [
            "Get-NetAdapter | Where-Object { $_.InterfaceDescription -match 'Bluetooth' } | Select-Object -ExpandProperty MacAddress",
            "Get-CimInstance -ClassName Win32_NetworkAdapter | Where-Object { $_.Description -match 'Bluetooth' -and $_.MACAddress } | Select-Object -ExpandProperty MACAddress",
        ] {
            if let Ok(output) = std::process::Command::new("powershell")
                .args(["-NoProfile", "-NonInteractive", "-Command", script])
                .output()
                && output.status.success()
            {
                let stdout = String::from_utf8_lossy(&output.stdout);
                if let Some(addr) = parse_windows_mac_lines(&stdout) {
                    return Ok(addr);
                }
            }
        }
        Err(Joy2Error::Transport(
            "could not detect local Bluetooth address via PowerShell Get-NetAdapter or Win32_NetworkAdapter; pass an explicit BtAddress (--host-mac)".into(),
        ))
    }

    #[cfg(not(any(target_os = "macos", target_os = "linux", target_os = "windows")))]
    {
        Err(Joy2Error::Transport(
            "automatic local Bluetooth address detection is unsupported on this OS; pass an explicit BtAddress (--host-mac)".into(),
        ))
    }
}

/// Parses `"controller_address" : "XX:XX:XX:XX:XX:XX"` from `system_profiler SPBluetoothDataType -json`
/// without requiring `serde_json`, intentionally ignoring `"device_address"` entries of accessories.
#[cfg_attr(not(target_os = "macos"), allow(dead_code))]
pub(crate) fn parse_macos_system_profiler_json(json: &str) -> Option<BtAddress> {
    const KEY: &str = "\"controller_address\"";
    let mut rest = json;
    while let Some(idx) = rest.find(KEY) {
        let after_key = &rest[idx + KEY.len()..];
        let trimmed = after_key.trim_start();
        if let Some(after_colon) = trimmed.strip_prefix(':') {
            let value_start = after_colon.trim_start();
            if let Some(after_quote) = value_start.strip_prefix('"')
                && let Some(end_quote) = after_quote.find('"')
            {
                let candidate = &after_quote[..end_quote];
                if let Ok(addr) = BtAddress::parse(candidate)
                    && !addr.is_zero()
                {
                    return Some(addr);
                }
            }
        }
        rest = after_key;
    }
    None
}

#[cfg_attr(not(target_os = "linux"), allow(dead_code))]
pub(crate) fn parse_linux_bluetoothctl_show(text: &str) -> Option<BtAddress> {
    for line in text.lines() {
        let trimmed = line.trim();
        if let Some(rest) = trimmed.strip_prefix("Controller ")
            && let Some(token) = rest.split_whitespace().next()
            && let Ok(addr) = BtAddress::parse(token)
            && !addr.is_zero()
        {
            return Some(addr);
        }
    }
    None
}

#[cfg_attr(not(target_os = "windows"), allow(dead_code))]
pub(crate) fn parse_windows_mac_lines(text: &str) -> Option<BtAddress> {
    for line in text.lines() {
        let trimmed = line.trim();
        if let Ok(addr) = BtAddress::parse(trimmed)
            && !addr.is_zero()
        {
            return Some(addr);
        }
    }
    None
}

static KEY_SEQ: AtomicU64 = AtomicU64::new(1);

fn random_16_bytes(domain_salt: u64) -> [u8; 16] {
    let now = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos() as u64;
    let pid = u64::from(std::process::id());
    let seq = KEY_SEQ.fetch_add(1, Ordering::Relaxed);

    let rs1 = RandomState::new();
    let mut h1 = rs1.build_hasher();
    h1.write_u64(now);
    h1.write_u64(pid);
    h1.write_u64(seq);
    h1.write_u64(domain_salt);
    let lo = h1.finish();

    let rs2 = RandomState::new();
    let mut h2 = rs2.build_hasher();
    h2.write_u64(lo ^ 0x9E37_79B9_7F4A_7C15);
    h2.write_u64(domain_salt.wrapping_add(1));
    let hi = h2.finish();

    let mut out = [0u8; 16];
    out[..8].copy_from_slice(&lo.to_le_bytes());
    out[8..].copy_from_slice(&hi.to_le_bytes());
    if out.iter().all(|&b| b == 0) {
        out[0] = 0x5A;
    }
    out
}

/// Generates two distinct non-zero 16-byte keys (`key1`, `key2`) for `0x15` pseudo-OOB bonding.
pub(crate) fn generate_bond_keys() -> ([u8; 16], [u8; 16]) {
    let key1 = random_16_bytes(0xB0AD_0001);
    let mut key2 = random_16_bytes(0xB0AD_0002);
    if key2 == key1 {
        key2[0] ^= 0xA5;
    }
    (key1, key2)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_macos_system_profiler_controller_address_only() {
        let sample = r#"{
          "SPBluetoothDataType" : [
            {
              "device_not_connected" : [
                {
                  "Accessory" : {
                    "device_address" : "AA:BB:CC:DD:EE:01"
                  }
                }
              ],
              "controller_properties" : {
                "controller_address" : "11:22:33:44:55:66",
                "controller_state" : "attrib_on"
              }
            }
          ]
        }"#;
        assert_eq!(
            parse_macos_system_profiler_json(sample),
            Some(BtAddress::parse("11:22:33:44:55:66").unwrap())
        );

        let no_host = r#"{ "device_address": "AA:BB:CC:DD:EE:01" }"#;
        assert_eq!(parse_macos_system_profiler_json(no_host), None);
    }

    #[test]
    fn parses_linux_bluetoothctl_show_output() {
        let sample = "\
Controller 22:33:44:55:66:77 (public)
\tName: workstation
\tPowered: yes
";
        assert_eq!(
            parse_linux_bluetoothctl_show(sample),
            Some(BtAddress::parse("22:33:44:55:66:77").unwrap())
        );
    }

    #[test]
    fn parses_windows_powershell_bluetooth_mac_lines() {
        let hyphenated = "\r\n00-00-00-00-00-00\r\n33-44-55-66-77-88\r\n";
        assert_eq!(
            parse_windows_mac_lines(hyphenated),
            Some(BtAddress::parse("33:44:55:66:77:88").unwrap())
        );

        let colon = "\n44:55:66:77:88:99\n";
        assert_eq!(
            parse_windows_mac_lines(colon),
            Some(BtAddress::parse("44:55:66:77:88:99").unwrap())
        );

        assert_eq!(parse_windows_mac_lines("\n00:00:00:00:00:00\n   \n"), None);
    }

    #[test]
    fn generates_distinct_nonzero_bond_keys() {
        let (k1, k2) = generate_bond_keys();
        assert!(k1.iter().any(|&b| b != 0));
        assert!(k2.iter().any(|&b| b != 0));
        assert_ne!(k1, k2);
    }
}
