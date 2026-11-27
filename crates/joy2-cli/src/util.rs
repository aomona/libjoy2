use joy2_protocol::{CaptureDirection, CaptureRecord, DeviceKind, VendorResponseFrame};
use libjoy2::{
    AdvertisementMode, BondResult, BtAddress, Controller, ControllerConfig, DiscoveredDevice,
    Joy2Error, Joy2Manager, ScanFilter, detect_local_bluetooth_address,
};
use std::fs::{self, File};
use std::io::{BufWriter, Write};
use std::path::Path;
use std::time::{Duration, Instant};
use uuid::Uuid;

pub(crate) async fn connect_single_controller(
    id: Option<&str>,
    scan_timeout_secs: u64,
    config: ControllerConfig,
) -> Result<Option<Controller>, Joy2Error> {
    let manager = Joy2Manager::new().await?;
    let filter = ScanFilter::new().with_include_all_ble(id.is_some());

    println!(
        "Scanning for Switch 2 controller (connecting on detection, up to {scan_timeout_secs}s)..."
    );
    match manager
        .connect_first_matching(
            filter,
            Duration::from_secs(scan_timeout_secs),
            |d| id_query_matches(d, id),
            config,
        )
        .await
    {
        Ok((target, controller, _events)) => {
            println!("Connected to {} [{}].", target.id, target.kind);
            Ok(Some(controller))
        }
        Err(Joy2Error::DeviceNotFound(_)) => {
            println!("No matching Switch 2 controller found.");
            print_no_device_hints(false);
            Ok(None)
        }
        Err(err) => Err(err),
    }
}

pub(crate) fn write_tx_record(
    writer: Option<&mut BufWriter<File>>,
    start: Instant,
    kind: DeviceKind,
    characteristic: Uuid,
    payload: &[u8],
    note: &str,
) -> Result<(), Joy2Error> {
    write_capture_record(
        writer,
        start,
        kind,
        CaptureDirection::Tx,
        characteristic,
        payload,
        note,
    )
}

pub(crate) fn write_capture_record(
    writer: Option<&mut BufWriter<File>>,
    start: Instant,
    kind: DeviceKind,
    direction: CaptureDirection,
    characteristic: Uuid,
    payload: &[u8],
    note: &str,
) -> Result<(), Joy2Error> {
    let Some(w) = writer else {
        return Ok(());
    };
    let rec = CaptureRecord::new(
        start.elapsed().as_micros() as u64,
        kind,
        direction,
        characteristic,
        payload,
        Some(note.to_owned()),
    );
    let line = rec
        .to_json_line()
        .map_err(|e| Joy2Error::Transport(e.to_string()))?;
    writeln!(w, "{line}").map_err(|e| Joy2Error::Transport(e.to_string()))?;
    w.flush().map_err(|e| Joy2Error::Transport(e.to_string()))?;
    Ok(())
}

pub(crate) fn open_capture_writer(
    path: Option<&Path>,
) -> Result<Option<BufWriter<File>>, Joy2Error> {
    let Some(path) = path else {
        return Ok(None);
    };
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent).map_err(|e| {
            Joy2Error::Transport(format!("failed to create {}: {e}", parent.display()))
        })?;
    }
    let file = File::create(path)
        .map_err(|e| Joy2Error::Transport(format!("failed to create {}: {e}", path.display())))?;
    Ok(Some(BufWriter::new(file)))
}

pub(crate) fn id_query_matches(dev: &DiscoveredDevice, query: Option<&str>) -> bool {
    let Some(q) = query else {
        return true;
    };
    let trimmed = q.trim();
    dev.id.as_str() == trimmed
        || dev
            .id
            .as_str()
            .to_ascii_lowercase()
            .starts_with(&trimmed.to_ascii_lowercase())
}

pub(crate) fn format_advertisement_mode(dev: &DiscoveredDevice) -> String {
    match dev.advertisement_mode() {
        AdvertisementMode::Pairing => "SYNC Pairing".to_owned(),
        AdvertisementMode::Reconnect {
            target_host,
            wake_console: true,
        } => format!("Home-Wake -> {target_host}"),
        AdvertisementMode::Reconnect {
            target_host,
            wake_console: false,
        } => format!("Button-Wake -> {target_host}"),
        AdvertisementMode::Unknown => "Unknown".to_owned(),
    }
}

pub(crate) async fn resolve_host_mac(override_mac: Option<&str>) -> Result<BtAddress, Joy2Error> {
    if let Some(raw) = override_mac {
        let addr = BtAddress::parse(raw).map_err(|e| Joy2Error::Transport(e.to_string()))?;
        if addr.is_zero() {
            return Err(Joy2Error::Transport(
                "host Bluetooth MAC cannot be 00:00:00:00:00:00".into(),
            ));
        }
        return Ok(addr);
    }
    tokio::task::spawn_blocking(detect_local_bluetooth_address)
        .await
        .map_err(|e| Joy2Error::Transport(format!("host BT detection task failed: {e}")))?
}

pub(crate) async fn resolve_optional_host_filter(
    enabled: bool,
    cached_host: Option<BtAddress>,
    override_mac: Option<&str>,
) -> Result<Option<BtAddress>, Joy2Error> {
    if !enabled {
        return Ok(None);
    }
    match cached_host {
        Some(addr) => Ok(Some(addr)),
        None => Ok(Some(resolve_host_mac(override_mac).await?)),
    }
}

pub(crate) fn print_bond_result(label: &str, res: &BondResult) {
    let ctrl_str = res
        .controller_address
        .map_or_else(|| "unknown".to_owned(), |a| a.to_string());
    println!(
        "Bonded {label} to host {} (controller MAC: {ctrl_str}).",
        res.host_address
    );
}

pub(crate) async fn bond_single_if_needed(
    controller: &Controller,
    dev: &DiscoveredDevice,
    host: BtAddress,
) -> Result<(), Joy2Error> {
    if let AdvertisementMode::Reconnect { target_host, .. } = dev.advertisement_mode()
        && target_host == host
    {
        println!("Controller already bonded to this host ({host}); skipping flash write.");
        return Ok(());
    }
    let res = controller.bond_to_host(host).await?;
    print_bond_result(&controller.kind().to_string(), &res);
    Ok(())
}

pub(crate) fn format_vendor_response(frame: &VendorResponseFrame) -> String {
    format!(
        "cmd={:#04x} dir={:#04x} if={:#04x} sub={:#04x} st={:02x?} payload={}",
        frame.cmd,
        frame.direction,
        frame.interface,
        frame.subcmd,
        frame.status,
        if frame.payload.is_empty() {
            "<empty>".to_owned()
        } else {
            hex::encode(&frame.payload)
        }
    )
}

pub(crate) fn parse_hex_bytes(raw: &str) -> Result<Vec<u8>, String> {
    let clean: String = strip_hex_prefix(raw)
        .chars()
        .filter(|c| !c.is_ascii_whitespace() && *c != '_')
        .collect();
    if clean.is_empty() {
        return Err(format!("empty hex payload `{raw}`"));
    }
    hex::decode(&clean).map_err(|e| format!("invalid hex payload `{raw}`: {e}"))
}

pub(crate) fn parse_nfc_cmd_spec(raw: &str) -> Result<(u8, u8, Vec<u8>), String> {
    let mut parts = raw.splitn(3, ':');
    let cmd_str = parts
        .next()
        .ok_or_else(|| format!("invalid --send `{raw}` (expected CMD:SUBCMD[:HEX_PAYLOAD])"))?;
    let subcmd_str = parts
        .next()
        .ok_or_else(|| format!("invalid --send `{raw}` (expected CMD:SUBCMD[:HEX_PAYLOAD])"))?;
    let cmd = parse_hex_u8(cmd_str)?;
    let subcmd = parse_hex_u8(subcmd_str)?;
    let payload = match parts.next() {
        Some(p) if !p.trim().is_empty() => parse_hex_bytes(p)?,
        _ => Vec::new(),
    };
    Ok((cmd, subcmd, payload))
}

fn strip_hex_prefix(raw: &str) -> &str {
    let trimmed = raw.trim();
    trimmed
        .strip_prefix("0x")
        .or_else(|| trimmed.strip_prefix("0X"))
        .unwrap_or(trimmed)
}

pub(crate) fn parse_hex_u8(raw: &str) -> Result<u8, String> {
    u8::from_str_radix(strip_hex_prefix(raw), 16)
        .map_err(|e| format!("invalid hex byte `{raw}`: {e}"))
}

pub(crate) fn parse_spi_read_spec(raw: &str) -> Result<(u32, u8), String> {
    let (addr_str, len_str) = raw.split_once(':').ok_or_else(|| {
        format!("invalid --spi-read `{raw}` (expected ADDR:LEN, e.g. 0x13000:0x40)")
    })?;
    let addr = u32::from_str_radix(strip_hex_prefix(addr_str), 16)
        .map_err(|e| format!("invalid SPI address in `{raw}`: {e}"))?;
    let len = u8::from_str_radix(strip_hex_prefix(len_str), 16)
        .map_err(|e| format!("invalid SPI length in `{raw}`: {e}"))?;
    Ok((addr, len))
}

pub(crate) fn print_no_device_hints(scanned_all: bool) {
    eprintln!("Hints:");
    eprintln!(
        "  1. If previously bonded via `joy2-cli bond`, press ANY button; otherwise hold SYNC until LEDs flash."
    );
    eprintln!("  2. Do NOT pair the controller in macOS/Windows Bluetooth settings beforehand.");
    eprintln!(
        "  3. On macOS, ensure your Terminal/IDE is allowed under System Settings > Privacy & Security > Bluetooth."
    );
    if !scanned_all {
        eprintln!("  4. Retry with `--all` to verify whether any BLE peripherals are visible.");
    }
}

pub(crate) fn print_error_hints(err: &Joy2Error) {
    if matches!(err, Joy2Error::PermissionDenied) {
        eprintln!(
            "Hint: Allow Bluetooth access for your terminal/app under System Settings > Privacy & Security > Bluetooth."
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_hex_and_spi_read_specs() {
        assert_eq!(parse_hex_u8("0x03").unwrap(), 0x03);
        assert_eq!(parse_hex_u8("FF").unwrap(), 0xFF);
        assert_eq!(
            parse_spi_read_spec("0x13000:0x40").unwrap(),
            (0x13000, 0x40)
        );
        assert_eq!(parse_spi_read_spec("130A8:18").unwrap(), (0x130A8, 0x18));
        assert!(parse_spi_read_spec("13000").is_err());
        assert_eq!(
            parse_hex_bytes("0x0c 91_01").unwrap(),
            vec![0x0c, 0x91, 0x01]
        );
        assert!(parse_hex_bytes("   ").is_err());
        assert_eq!(
            parse_nfc_cmd_spec("0x04:0x01:de ad").unwrap(),
            (0x04, 0x01, vec![0xde, 0xad])
        );
        assert_eq!(
            parse_nfc_cmd_spec("02:91").unwrap(),
            (0x02, 0x91, Vec::new())
        );
        assert!(parse_nfc_cmd_spec("0x04").is_err());
    }
}
