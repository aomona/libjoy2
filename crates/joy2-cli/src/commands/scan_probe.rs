use crate::util::{
    format_advertisement_mode, format_vendor_response, id_query_matches, open_capture_writer,
    parse_hex_bytes, parse_hex_u8, parse_spi_read_spec, print_no_device_hints,
    resolve_optional_host_filter, write_tx_record,
};
use futures::StreamExt;
use joy2_protocol::uuid::{
    COMMAND_RESPONSE, COMMAND_WRITE, HEADSET_AUDIO_CHAR_1, HEADSET_AUDIO_CHAR_2,
    HEADSET_AUDIO_CHAR_3, HEADSET_AUDIO_SERVICE, INPUT_PROCON2_HEADSET, LARGE_COMMAND_WRITE,
    PRIMARY_SERVICE, RUMBLE_JOYCON2_L, infer_kind_from_characteristics, is_known_input_uuid,
    output_uuid_for,
};
use joy2_protocol::{
    CaptureDirection, CaptureRecord, CommonInputReport, DeviceKind, FeatureMask,
    VendorResponseFrame, build_activate_features, build_set_feature_mask, build_spi_flash_read,
    decode_input_report, decode_procon2_headset_report,
};
use libjoy2::transport::btleplug::BtleplugTransport;
use libjoy2::{
    BleConnection, BleScanner, CharProperties, DiscoveredDevice, GattProfile, Joy2Error,
    ScanFilter, Transport, WriteMode,
};
use std::collections::HashMap;
use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::PathBuf;
use std::time::{Duration, Instant};
use uuid::Uuid;

pub(crate) struct ProbeOptions {
    pub id: Option<String>,
    pub scan_timeout_secs: u64,
    pub duration_secs: Option<u64>,
    pub output_path: Option<PathBuf>,
    pub subscribe_uuids: Vec<Uuid>,
    pub subscribe_all: bool,
    pub enable_features: Option<String>,
    pub spi_reads: Vec<String>,
    pub raw_cmds: Vec<String>,
    pub diff_only: bool,
}

struct ParsedProbeOptions {
    duration_secs: Option<u64>,
    output_path: Option<PathBuf>,
    subscribe_uuids: Vec<Uuid>,
    subscribe_all: bool,
    feature_mask: Option<FeatureMask>,
    spi_reads: Vec<(u32, u8)>,
    raw_cmds: Vec<Vec<u8>>,
    diff_only: bool,
}

pub(crate) async fn cmd_scan(
    timeout_secs: u64,
    all: bool,
    host_only: bool,
) -> Result<(), Joy2Error> {
    let transport = BtleplugTransport::new();
    let mut scanner = transport.scanner().await?;
    let allowed_host = resolve_optional_host_filter(host_only && !all, None, None).await?;
    let filter = ScanFilter {
        include_all_ble: all,
        target_kinds: None,
        allowed_host,
    };

    println!(
        "Scanning for {} for {timeout_secs}s...",
        if all {
            "all BLE peripherals"
        } else {
            "Switch 2 controllers"
        }
    );

    let mut stream = scanner
        .discover_stream(filter, Duration::from_secs(timeout_secs))
        .await?;

    let mut count = 0usize;
    while let Some(dev) = stream.next().await {
        count += 1;
        if count == 1 {
            println!();
        }
        print_device_entry(count, &dev);
    }
    drop(stream);
    let _ = scanner.stop_scan().await;

    if count == 0 {
        println!("\nNo matching BLE devices found.");
        print_no_device_hints(all);
        return Ok(());
    }

    println!("\nDiscovered {count} device(s).");
    Ok(())
}

pub(crate) async fn cmd_probe(opts: ProbeOptions) -> Result<(), Joy2Error> {
    let feature_mask = opts
        .enable_features
        .as_deref()
        .map(parse_hex_u8)
        .transpose()
        .map_err(Joy2Error::Transport)?
        .map(FeatureMask::from_bits_retain);
    let spi_reads = opts
        .spi_reads
        .iter()
        .map(|s| parse_spi_read_spec(s))
        .collect::<Result<Vec<_>, _>>()
        .map_err(Joy2Error::Transport)?;
    let raw_cmds = opts
        .raw_cmds
        .iter()
        .map(|s| parse_hex_bytes(s))
        .collect::<Result<Vec<_>, _>>()
        .map_err(Joy2Error::Transport)?;

    let transport = BtleplugTransport::new();
    let mut scanner = transport.scanner().await?;
    let filter = ScanFilter::new().with_include_all_ble(opts.id.is_some());

    println!(
        "Scanning for target device (connecting on detection, up to {}s)...",
        opts.scan_timeout_secs
    );
    let mut stream = scanner
        .discover_stream(filter, Duration::from_secs(opts.scan_timeout_secs))
        .await?;
    let mut target: Option<DiscoveredDevice> = None;
    while let Some(dev) = stream.next().await {
        if id_query_matches(&dev, opts.id.as_deref()) {
            target = Some(dev);
            break;
        }
    }
    drop(stream);
    let _ = scanner.stop_scan().await;

    let Some(target) = target else {
        println!("No matching Switch 2 controllers found.");
        print_no_device_hints(opts.id.is_some());
        return Ok(());
    };

    println!(
        "Connecting to {} [{}] ({})...",
        target.id,
        target.kind,
        target
            .advertisement
            .local_name
            .as_deref()
            .unwrap_or("<unnamed>")
    );

    let mut conn = scanner.connect(&target.id).await?;
    let parsed_opts = ParsedProbeOptions {
        duration_secs: opts.duration_secs,
        output_path: opts.output_path,
        subscribe_uuids: opts.subscribe_uuids,
        subscribe_all: opts.subscribe_all,
        feature_mask,
        spi_reads,
        raw_cmds,
        diff_only: opts.diff_only,
    };
    let probe_result = run_probe_session(conn.as_mut(), &target, parsed_opts).await;

    let _ = conn.disconnect().await;
    probe_result
}

async fn run_probe_session(
    conn: &mut dyn BleConnection,
    target: &DiscoveredDevice,
    opts: ParsedProbeOptions,
) -> Result<(), Joy2Error> {
    let profile = conn.discover_gatt().await?;
    let inferred = infer_kind_from_characteristics(&profile.characteristic_uuids());
    let resolved_kind = if inferred != DeviceKind::Unknown {
        inferred
    } else {
        target.kind
    };

    println!("\n=== GATT Profile (inferred kind: {resolved_kind}) ===");
    print_gatt_profile(&profile, resolved_kind);

    let targets =
        resolve_subscription_targets(&profile, &opts.subscribe_uuids, opts.subscribe_all)?;
    if targets.is_empty() {
        println!("\nNo NOTIFY/INDICATE characteristics found to subscribe.");
        return Ok(());
    }

    println!("\nSubscribing to {} characteristic(s):", targets.len());
    for uuid in &targets {
        println!("  - {uuid}");
        conn.subscribe(*uuid).await?;
    }

    if let Some(path) = opts.output_path.as_deref()
        && path.exists()
    {
        println!("Note: overwriting existing file {}", path.display());
    }
    let mut writer = open_capture_writer(opts.output_path.as_deref())?;
    let start = Instant::now();
    let mut notifications = conn.notifications().await?;

    if let Some(mask) = opts.feature_mask {
        send_feature_enable(conn, &profile, resolved_kind, mask, start, writer.as_mut()).await?;
    }
    if !opts.spi_reads.is_empty() {
        send_spi_reads(
            conn,
            &profile,
            resolved_kind,
            &opts.spi_reads,
            start,
            writer.as_mut(),
        )
        .await?;
    }
    if !opts.raw_cmds.is_empty() {
        send_raw_cmds(
            conn,
            &profile,
            resolved_kind,
            &opts.raw_cmds,
            start,
            writer.as_mut(),
        )
        .await?;
    }

    println!(
        "\nListening for notifications{}... (press Ctrl-C to stop)\n",
        if opts.diff_only { " [diff-only]" } else { "" }
    );

    let deadline = opts
        .duration_secs
        .map(|s| tokio::time::sleep(Duration::from_secs(s)));
    tokio::pin!(deadline);

    let mut packet_count: u64 = 0;
    let mut prev_by_char: HashMap<Uuid, Vec<u8>> = HashMap::new();

    loop {
        tokio::select! {
            _ = tokio::signal::ctrl_c() => {
                println!("\nCtrl-C received; stopping probe.");
                break;
            }
            () = async {
                if let Some(timer) = deadline.as_mut().as_pin_mut() {
                    timer.await;
                } else {
                    std::future::pending::<()>().await;
                }
            } => {
                println!("\nCapture duration elapsed; stopping probe.");
                break;
            }
            maybe_pkt = notifications.next() => {
                let Some(pkt) = maybe_pkt else {
                    println!("\nNotification stream ended (device disconnected).");
                    break;
                };
                packet_count += 1;
                let elapsed = start.elapsed();
                let elapsed_us = elapsed.as_micros() as u64;

                if let Some(w) = writer.as_mut() {
                    let rec = CaptureRecord::new(
                        elapsed_us,
                        resolved_kind,
                        CaptureDirection::Rx,
                        pkt.characteristic,
                        &pkt.payload,
                        None,
                    );
                    let line = rec.to_json_line().map_err(|e| Joy2Error::Transport(e.to_string()))?;
                    writeln!(w, "{line}").map_err(|e| Joy2Error::Transport(e.to_string()))?;
                    w.flush().map_err(|e| Joy2Error::Transport(e.to_string()))?;
                }

                let is_input = is_known_input_uuid(pkt.characteristic);
                let prev = prev_by_char.get(&pkt.characteristic);
                let changed_offsets = compute_diffs(prev.map(Vec::as_slice), &pkt.payload);
                let should_print = !is_input
                    || !opts.diff_only
                    || prev.is_none()
                    || !changed_offsets.is_empty();

                if should_print {
                    print_packet_line(
                        elapsed.as_millis() as u64,
                        pkt.characteristic,
                        resolved_kind,
                        &pkt.payload,
                        &changed_offsets,
                        opts.diff_only,
                    );
                }

                prev_by_char.insert(pkt.characteristic, pkt.payload);
            }
        }
    }

    println!("Captured {packet_count} notification packet(s).");
    if let Some(path) = opts.output_path {
        println!("Saved capture trace to {}", path.display());
    }
    Ok(())
}

async fn send_spi_reads(
    conn: &mut dyn BleConnection,
    profile: &GattProfile,
    kind: DeviceKind,
    reads: &[(u32, u8)],
    start: Instant,
    mut writer: Option<&mut BufWriter<File>>,
) -> Result<(), Joy2Error> {
    if profile.find_characteristic(COMMAND_WRITE).is_none() {
        return Err(Joy2Error::HandshakeFailed(format!(
            "command write characteristic {COMMAND_WRITE} not present on peripheral"
        )));
    }

    for &(addr, len) in reads {
        let frame = build_spi_flash_read(addr, len);
        println!(
            "Writing SpiFlashRead (addr={addr:#010x}, len={len:#04x}): {}",
            hex::encode(frame)
        );
        conn.write(COMMAND_WRITE, &frame, WriteMode::WithoutResponse)
            .await?;
        write_tx_record(
            writer.as_deref_mut(),
            start,
            kind,
            COMMAND_WRITE,
            &frame,
            &format!("spi flash read {addr:#010x} len={len:#04x}"),
        )?;
        tokio::time::sleep(Duration::from_millis(150)).await;
    }
    Ok(())
}

async fn send_raw_cmds(
    conn: &mut dyn BleConnection,
    profile: &GattProfile,
    kind: DeviceKind,
    raw_cmds: &[Vec<u8>],
    start: Instant,
    mut writer: Option<&mut BufWriter<File>>,
) -> Result<(), Joy2Error> {
    if profile.find_characteristic(COMMAND_WRITE).is_none() {
        return Err(Joy2Error::HandshakeFailed(format!(
            "command write characteristic {COMMAND_WRITE} not present on peripheral"
        )));
    }

    for payload in raw_cmds {
        println!(
            "Writing RawCommand (len={}): {}",
            payload.len(),
            hex::encode(payload)
        );
        conn.write(COMMAND_WRITE, payload, WriteMode::WithoutResponse)
            .await?;
        write_tx_record(
            writer.as_deref_mut(),
            start,
            kind,
            COMMAND_WRITE,
            payload,
            "raw command",
        )?;
        tokio::time::sleep(Duration::from_millis(150)).await;
    }
    Ok(())
}

async fn send_feature_enable(
    conn: &mut dyn BleConnection,
    profile: &GattProfile,
    kind: DeviceKind,
    mask: FeatureMask,
    start: Instant,
    mut writer: Option<&mut BufWriter<File>>,
) -> Result<(), Joy2Error> {
    if profile.find_characteristic(COMMAND_WRITE).is_none() {
        return Err(Joy2Error::HandshakeFailed(format!(
            "command write characteristic {COMMAND_WRITE} not present on peripheral"
        )));
    }

    let step1 = build_set_feature_mask(mask);
    println!(
        "Writing SetFeatureMask (mask={:#04x}): {}",
        mask.bits(),
        hex::encode(step1)
    );
    conn.write(COMMAND_WRITE, &step1, WriteMode::WithoutResponse)
        .await?;
    write_tx_record(
        writer.as_deref_mut(),
        start,
        kind,
        COMMAND_WRITE,
        &step1,
        "set feature mask",
    )?;

    tokio::time::sleep(Duration::from_millis(500)).await;

    let step2 = build_activate_features(mask);
    println!(
        "Writing ActivateFeatures (mask={:#04x}): {}",
        mask.bits(),
        hex::encode(step2)
    );
    conn.write(COMMAND_WRITE, &step2, WriteMode::WithoutResponse)
        .await?;
    write_tx_record(
        writer,
        start,
        kind,
        COMMAND_WRITE,
        &step2,
        "activate features",
    )?;
    Ok(())
}

fn print_device_entry(index: usize, dev: &DiscoveredDevice) {
    let name = dev
        .advertisement
        .local_name
        .as_deref()
        .unwrap_or("<unnamed>");
    let rssi = dev
        .advertisement
        .rssi
        .map_or_else(|| "n/a".to_owned(), |r| format!("{r} dBm"));
    let mode = format_advertisement_mode(dev);
    println!(
        "[{index}] {} | kind={} | mode={mode} | name=\"{}\" | rssi={}",
        dev.id, dev.kind, name, rssi
    );
    if !dev.advertisement.service_uuids.is_empty() {
        let svcs: Vec<String> = dev
            .advertisement
            .service_uuids
            .iter()
            .map(Uuid::to_string)
            .collect();
        println!("    services: {}", svcs.join(", "));
    }
    if !dev.advertisement.manufacturer_data.is_empty() {
        let mfg: Vec<String> = dev
            .advertisement
            .manufacturer_data
            .iter()
            .map(|(cid, data)| format!("{cid:#06x}: {}", hex::encode(data)))
            .collect();
        println!("    mfg_data: {}", mfg.join(" | "));
    }
}

fn resolve_subscription_targets(
    profile: &GattProfile,
    explicit: &[Uuid],
    subscribe_all: bool,
) -> Result<Vec<Uuid>, Joy2Error> {
    if !explicit.is_empty() {
        for uuid in explicit {
            if profile.find_characteristic(*uuid).is_none() {
                eprintln!("Warning: requested characteristic {uuid} not found in GATT profile");
            }
        }
        return Ok(explicit.to_vec());
    }

    let is_subscribable = |props: CharProperties| {
        props.contains(CharProperties::NOTIFY) || props.contains(CharProperties::INDICATE)
    };

    if subscribe_all {
        return Ok(profile
            .all_characteristics()
            .filter(|c| is_subscribable(c.properties))
            .map(|c| c.uuid)
            .collect());
    }

    let known: Vec<Uuid> = profile
        .all_characteristics()
        .filter(|c| is_known_input_uuid(c.uuid) && is_subscribable(c.properties))
        .map(|c| c.uuid)
        .collect();
    if !known.is_empty() {
        return Ok(known);
    }

    let primary_notify: Vec<Uuid> = profile
        .all_characteristics()
        .filter(|c| c.service_uuid == PRIMARY_SERVICE && is_subscribable(c.properties))
        .map(|c| c.uuid)
        .collect();
    if !primary_notify.is_empty() {
        return Ok(primary_notify);
    }

    Ok(profile
        .all_characteristics()
        .filter(|c| is_subscribable(c.properties))
        .map(|c| c.uuid)
        .collect())
}

fn print_gatt_profile(profile: &GattProfile, kind: DeviceKind) {
    let expected_output = output_uuid_for(kind);
    for svc in &profile.services {
        let primary_tag = if svc.primary { "primary" } else { "secondary" };
        let known_svc = if svc.uuid == PRIMARY_SERVICE {
            " [Nintendo Primary Service]"
        } else if svc.uuid == HEADSET_AUDIO_SERVICE {
            " [Experimental Headset Audio Service]"
        } else {
            ""
        };
        println!("Service {} ({primary_tag}){known_svc}", svc.uuid);
        for ch in &svc.characteristics {
            let tag = if ch.uuid == INPUT_PROCON2_HEADSET {
                " [Known Input / ProCon2 Headset]"
            } else if is_known_input_uuid(ch.uuid) {
                " [Known Input]"
            } else if ch.uuid == COMMAND_WRITE {
                " [Command Write]"
            } else if ch.uuid == COMMAND_RESPONSE {
                " [Command Response]"
            } else if ch.uuid == LARGE_COMMAND_WRITE {
                " [Large Command Write]"
            } else if ch.uuid == RUMBLE_JOYCON2_L {
                " [Rumble Output]"
            } else if ch.uuid == HEADSET_AUDIO_CHAR_1
                || ch.uuid == HEADSET_AUDIO_CHAR_2
                || ch.uuid == HEADSET_AUDIO_CHAR_3
            {
                " [Experimental Headset Char]"
            } else if expected_output == Some(ch.uuid) {
                " [Known Output]"
            } else {
                ""
            };
            println!(
                "  Char {} ({}){tag}",
                ch.uuid,
                ch.properties.format_labels()
            );
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct ByteDiff {
    offset: usize,
    old: u8,
    new: u8,
}

fn compute_diffs(prev: Option<&[u8]>, curr: &[u8]) -> Vec<ByteDiff> {
    let Some(prev) = prev else {
        return Vec::new();
    };
    let start_offset = if prev.len() >= 8 && curr.len() >= 8 {
        1 // Ignore byte 0x00 packet counter in 0x07/0x08/0x09 reports
    } else {
        0
    };
    let common_len = prev.len().min(curr.len());
    let mut diffs = Vec::new();
    for offset in start_offset..common_len {
        if prev[offset] != curr[offset] {
            diffs.push(ByteDiff {
                offset,
                old: prev[offset],
                new: curr[offset],
            });
        }
    }
    diffs
}

fn print_packet_line(
    elapsed_ms: u64,
    char_uuid: Uuid,
    kind: DeviceKind,
    payload: &[u8],
    diffs: &[ByteDiff],
    diff_only: bool,
) {
    let uuid_str = char_uuid.to_string();
    let short_uuid = uuid_str
        .get(uuid_str.len().saturating_sub(8)..)
        .unwrap_or(&uuid_str);

    if !is_known_input_uuid(char_uuid) {
        if char_uuid == COMMAND_RESPONSE
            && let Ok(frame) = VendorResponseFrame::parse(payload)
        {
            println!(
                "[+{elapsed_ms:>7}ms] ..{short_uuid} len={:>2} [RESP {}] hex={}",
                payload.len(),
                format_vendor_response(&frame),
                hex::encode(payload)
            );
        } else {
            println!(
                "[+{elapsed_ms:>7}ms] ..{short_uuid} len={:>2} [RESP] hex={}",
                payload.len(),
                hex::encode(payload)
            );
        }
        return;
    }

    let parsed_summary = if char_uuid == INPUT_PROCON2_HEADSET {
        if let Ok((dec, frame)) = decode_procon2_headset_report(payload) {
            let btns: Vec<String> = dec
                .buttons
                .iter_buttons()
                .map(|b| format!("{b:?}"))
                .collect();
            let l_str = dec
                .left_stick
                .map_or_else(String::new, |s| format!(" L=({},{})", s.x, s.y));
            let r_str = dec
                .right_stick
                .map_or_else(String::new, |s| format!(" R=({},{})", s.x, s.y));
            format!(
                "cnt={} bat={}/9 btn=[{}]{l_str}{r_str} headset(jack={:?} nfc={:#04x} len={})",
                dec.packet_counter,
                dec.power.battery_level,
                btns.join(","),
                frame.jack_state,
                frame.nfc_state,
                frame.payload.len(),
            )
        } else {
            format!("headset_raw len={}", payload.len())
        }
    } else if let Ok(dec) = decode_input_report(char_uuid, kind, payload) {
        let btns: Vec<String> = dec
            .buttons
            .iter_buttons()
            .map(|b| format!("{b:?}"))
            .collect();
        let l_str = dec
            .left_stick
            .map_or_else(String::new, |s| format!(" L=({},{})", s.x, s.y));
        let r_str = dec
            .right_stick
            .map_or_else(String::new, |s| format!(" R=({},{})", s.x, s.y));
        let nfc_str = dec
            .nfc_status
            .map_or_else(String::new, |n| format!(" nfc={n:#04x}"));
        let mouse_str = dec.mouse.map_or_else(String::new, |m| {
            format!(
                " mouse=({:+},{:+},surf={:#04x})",
                m.dx, m.dy, m.surface_quality
            )
        });
        let imu_str = dec.motion.map_or_else(String::new, |m| {
            let a2 = m.latest_accel();
            let g2 = m.latest_gyro();
            format!(
                " imu(dt={}ms a2=({},{},{}) g2=({},{},{}))",
                m.delta_ms, a2[0], a2[1], a2[2], g2[0], g2[1], g2[2]
            )
        });
        format!(
            "cnt={} bat={}/9 btn=[{}]{l_str}{r_str}{nfc_str}{mouse_str}{imu_str}",
            dec.packet_counter,
            dec.power.battery_level,
            btns.join(",")
        )
    } else if let Ok(r) = CommonInputReport::parse(payload) {
        let vbat = r
            .battery_voltage_mv
            .map_or_else(String::new, |mv| format!(" vbat={mv}mV"));
        format!(
            "cnt={} btn={:02x}{:02x}{:02x}{:02x} L=({},{}) R=({},{}){vbat}",
            r.packet_counter,
            r.button_bytes[0],
            r.button_bytes[1],
            r.button_bytes[2],
            r.button_bytes[3],
            r.left_stick_raw.x,
            r.left_stick_raw.y,
            r.right_stick_raw.x,
            r.right_stick_raw.y,
        )
    } else {
        "raw".to_owned()
    };

    let diff_str = if diffs.is_empty() {
        String::new()
    } else {
        let items: Vec<String> = diffs
            .iter()
            .take(8)
            .map(|d| format!("{:#04x}:{:02x}->{:02x}", d.offset, d.old, d.new))
            .collect();
        let extra = if diffs.len() > 8 { ", ..." } else { "" };
        format!(" diff=[{}{}]", items.join(", "), extra)
    };

    if diff_only {
        println!(
            "[+{elapsed_ms:>7}ms] ..{short_uuid} len={:>2} {parsed_summary}{diff_str}",
            payload.len()
        );
    } else {
        println!(
            "[+{elapsed_ms:>7}ms] ..{short_uuid} len={:>2} {parsed_summary}{diff_str} hex={}",
            payload.len(),
            hex::encode(payload)
        );
    }
}
