use clap::{Parser, Subcommand, ValueEnum};
use futures::StreamExt;
use joy2_protocol::uuid::{
    COMMAND_WRITE, PRIMARY_SERVICE, infer_kind_from_characteristics, is_known_input_uuid,
    output_uuid_for,
};
use joy2_protocol::{
    CaptureDirection, CaptureRecord, CommonInputReport, DeviceKind, FeatureMask,
    build_activate_features, build_set_feature_mask, decode_input_report,
};
use libjoy2::transport::btleplug::BtleplugTransport;
use libjoy2::{
    BleConnection, BleScanner, Button, Buttons, CharProperties, ChordMode, ChordRule,
    ConnectionState, ControllerConfig, ControllerEvent, DiscoveredDevice, GattProfile,
    GestureConfig, InputEvent, Joy2Error, Joy2Manager, Orientation, ScanFilter, Transport,
    WriteMode,
};
use std::collections::HashMap;
use std::fs::{self, File};
use std::io::{BufWriter, Write};
use std::path::PathBuf;
use std::time::{Duration, Instant};
use tracing_subscriber::EnvFilter;
use uuid::Uuid;

#[derive(Debug, Parser)]
#[command(name = "joy2-cli", version, about = "Nintendo Switch 2 BLE probe & diagnostic CLI")]
struct Cli {
    #[command(subcommand)]
    command: Commands,
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum OrientationArg {
    Vertical,
    Horizontal,
}

impl From<OrientationArg> for Orientation {
    fn from(value: OrientationArg) -> Self {
        match value {
            OrientationArg::Vertical => Self::Vertical,
            OrientationArg::Horizontal => Self::Horizontal,
        }
    }
}

#[derive(Debug, Subcommand)]
enum Commands {
    /// Scan for Switch 2 controllers (or all BLE peripherals with --all)
    Scan {
        /// Scan duration in seconds
        #[arg(long, default_value_t = 5)]
        timeout: u64,
        /// Show all discovered BLE peripherals instead of filtering Switch 2 candidates
        #[arg(long)]
        all: bool,
    },
    /// Connect to a controller, dump GATT services/characteristics, and capture input notifications
    Probe {
        /// Optional device ID (or unique prefix) from `joy2-cli scan`
        #[arg(long)]
        id: Option<String>,
        /// BLE scan timeout in seconds when locating the target device
        #[arg(long, default_value_t = 5)]
        scan_timeout: u64,
        /// Optional capture duration in seconds (defaults to running until Ctrl-C)
        #[arg(long)]
        duration: Option<u64>,
        /// Optional JSONL capture output file path
        #[arg(long)]
        output: Option<PathBuf>,
        /// Characteristic UUIDs to subscribe to (defaults to known Nintendo input characteristics)
        #[arg(long = "subscribe")]
        subscribe_uuids: Vec<Uuid>,
        /// Optional hex feature mask (e.g. 0x04 for IMU, 0xFF for all) written via 649d4ac9-...
        #[arg(long)]
        enable_features: Option<String>,
        /// Only print notifications when non-counter bytes change relative to previous packet
        #[arg(long)]
        diff_only: bool,
    },
    /// Connect using the full `libjoy2` pipeline and display decoded inputs, chords, dials, and gestures
    Monitor {
        /// Optional device ID (or unique prefix) from `joy2-cli scan`
        #[arg(long)]
        id: Option<String>,
        /// BLE scan timeout in seconds when locating the target device
        #[arg(long, default_value_t = 5)]
        scan_timeout: u64,
        /// Physical controller grip orientation
        #[arg(long, value_enum, default_value_t = OrientationArg::Vertical)]
        orientation: OrientationArg,
        /// Print continuous analog stick movement events
        #[arg(long)]
        show_sticks: bool,
        /// Enable double-tap gesture detection (adds double-tap window latency to ShortPressed)
        #[arg(long)]
        enable_double_tap: bool,
        /// Enable automatic exponential-backoff reconnection if the connection drops
        #[arg(long)]
        auto_reconnect: bool,
    },
}

#[tokio::main]
async fn main() {
    init_tracing();
    let cli = Cli::parse();

    let exit_code = match run(cli).await {
        Ok(()) => 0,
        Err(err) => {
            eprintln!("Error: {err}");
            print_error_hints(&err);
            1
        }
    };
    if exit_code != 0 {
        std::process::exit(exit_code);
    }
}

fn init_tracing() {
    let filter = EnvFilter::try_from_default_env().unwrap_or_else(|_| EnvFilter::new("info"));
    let _ = tracing_subscriber::fmt()
        .with_env_filter(filter)
        .with_target(false)
        .try_init();
}

async fn run(cli: Cli) -> Result<(), Joy2Error> {
    match cli.command {
        Commands::Scan { timeout, all } => cmd_scan(timeout, all).await,
        Commands::Probe {
            id,
            scan_timeout,
            duration,
            output,
            subscribe_uuids,
            enable_features,
            diff_only,
        } => {
            cmd_probe(
                id,
                scan_timeout,
                duration,
                output,
                subscribe_uuids,
                enable_features,
                diff_only,
            )
            .await
        }
        Commands::Monitor {
            id,
            scan_timeout,
            orientation,
            show_sticks,
            enable_double_tap,
            auto_reconnect,
        } => {
            cmd_monitor(
                id,
                scan_timeout,
                orientation.into(),
                show_sticks,
                enable_double_tap,
                auto_reconnect,
            )
            .await
        }
    }
}

async fn cmd_scan(timeout_secs: u64, all: bool) -> Result<(), Joy2Error> {
    let transport = BtleplugTransport::new();
    let mut scanner = transport.scanner().await?;
    let filter = ScanFilter {
        include_all_ble: all,
        target_kinds: None,
    };

    println!(
        "Scanning for {} for {timeout_secs}s...",
        if all {
            "all BLE peripherals"
        } else {
            "Switch 2 controllers"
        }
    );

    let devices = scanner
        .discover(filter, Duration::from_secs(timeout_secs))
        .await?;

    if devices.is_empty() {
        println!("\nNo matching BLE devices found.");
        print_no_device_hints(all);
        return Ok(());
    }

    println!("\nDiscovered {} device(s):", devices.len());
    print_device_list(&devices);
    Ok(())
}

async fn cmd_monitor(
    id: Option<String>,
    scan_timeout_secs: u64,
    orientation: Orientation,
    show_sticks: bool,
    enable_double_tap: bool,
    auto_reconnect: bool,
) -> Result<(), Joy2Error> {
    let manager = Joy2Manager::new().await?;
    let filter = ScanFilter {
        include_all_ble: id.is_some(),
        target_kinds: None,
    };

    println!("Scanning for Switch 2 controller ({scan_timeout_secs}s)...");
    let devices = manager
        .scan_with_filter(filter, Duration::from_secs(scan_timeout_secs))
        .await?;

    let Some(target) = select_target_device(&devices, id.as_deref())? else {
        return Ok(());
    };

    let mut cfg = ControllerConfig::default()
        .with_orientation(orientation)
        .with_auto_reconnect(auto_reconnect)
        .with_gesture_config(GestureConfig {
            enable_double_tap,
            ..GestureConfig::default()
        });

    // Sample left-hand device chords for all 3 models.
    cfg = cfg
        .with_chord_rule(ChordRule {
            id: 1,
            modifiers: Buttons::ZL,
            trigger: Button::DpadUp,
            mode: ChordMode::DelayedOnRelease,
        })
        .with_chord_rule(ChordRule {
            id: 2,
            modifiers: Buttons::ZL,
            trigger: Button::DpadDown,
            mode: ChordMode::DelayedOnRelease,
        })
        .with_chord_rule(ChordRule {
            id: 3,
            modifiers: Buttons::SL,
            trigger: Button::L,
            mode: ChordMode::DelayedOnRelease,
        })
        .with_chord_rule(ChordRule {
            id: 4,
            modifiers: Buttons::ZR,
            trigger: Button::X,
            mode: ChordMode::DelayedOnRelease,
        })
        .with_chord_rule(ChordRule {
            id: 5,
            modifiers: Buttons::GL,
            trigger: Button::X,
            mode: ChordMode::DelayedOnRelease,
        });

    println!("Connecting to {} [{}]...", target.id, target.kind);
    let (controller, mut events) = manager.connect_with_events(&target.id, cfg).await?;
    let caps = controller.capabilities();
    println!(
        "Connected: {} | orientation={orientation:?} | sticks=({},{}) | leds={} | mouse={} | imu={} | nfc={}",
        controller.kind(),
        caps.has_left_stick,
        caps.has_right_stick,
        caps.player_led_count,
        caps.has_mouse_sensor,
        caps.has_imu,
        caps.has_nfc,
    );
    println!("Sample chords active: [1]=ZL+DpadUp [2]=ZL+DpadDown [3]=SL+L [4]=ZR+X [5]=GL+X");
    println!("Monitoring live events... (press Ctrl-C to disconnect)\n");

    loop {
        tokio::select! {
            _ = tokio::signal::ctrl_c() => {
                println!("\nCtrl-C received; disconnecting cleanly...");
                break;
            }
            res = events.recv() => {
                match res {
                    Ok(ev) => {
                        let is_final = matches!(
                            ev,
                            ControllerEvent::ConnectionStateChanged {
                                to: ConnectionState::Disconnected,
                                ..
                            }
                        ) && !auto_reconnect;
                        print_monitor_event(&ev, show_sticks);
                        if is_final {
                            break;
                        }
                    }
                    Err(tokio::sync::broadcast::error::RecvError::Lagged(n)) => {
                        eprintln!("Warning: event stream lagged by {n} event(s)");
                    }
                    Err(tokio::sync::broadcast::error::RecvError::Closed) => break,
                }
            }
        }
    }

    controller.disconnect().await?;
    println!("Disconnected.");
    Ok(())
}

fn print_monitor_event(ev: &ControllerEvent, show_sticks: bool) {
    match ev {
        ControllerEvent::ConnectionStateChanged { from, to } => {
            println!("[STATE] {from:?} -> {to:?}");
        }
        ControllerEvent::PowerUpdated(p) => {
            println!(
                "[POWER] level={}/9 charging={} external_power={} (raw={:#04x})",
                p.battery_level, p.charging, p.external_power, p.raw
            );
        }
        ControllerEvent::Input(input_ev) => match input_ev {
            InputEvent::ButtonGesture(g) => {
                println!(
                    "[BTN]   {:?} -> {:?} (modifiers={:?})",
                    g.button, g.gesture, g.active_modifiers
                );
            }
            InputEvent::ChordTriggered(c) => {
                println!(
                    "[CHORD] rule#{} {:?} + {:?}",
                    c.rule_id, c.modifiers, c.trigger
                );
            }
            InputEvent::StickDirection8Changed {
                side,
                previous,
                current,
            } => {
                println!("[DIR8]  {side:?}: {previous:?} -> {current:?}");
            }
            InputEvent::StickDial { event, .. } => {
                if event.notch_steps != 0 || show_sticks {
                    println!(
                        "[DIAL]  {:?}: notches={:+} delta={:+.3}rad",
                        event.stick, event.notch_steps, event.delta_rad
                    );
                }
            }
            InputEvent::StickMoved { side, state } if show_sticks => {
                println!(
                    "[STICK] {side:?}: norm=({:+.2},{:+.2}) mag={:.2} raw=({},{})",
                    state.normalized.x,
                    state.normalized.y,
                    state.polar.magnitude,
                    state.raw.x,
                    state.raw.y
                );
            }
            InputEvent::FailsafeReset {
                released_buttons, ..
            } => {
                println!("[FAILSAFE] released_buttons={released_buttons:?}");
            }
            _ => {}
        },
        _ => {}
    }
}

async fn cmd_probe(
    id: Option<String>,
    scan_timeout_secs: u64,
    duration_secs: Option<u64>,
    output_path: Option<PathBuf>,
    subscribe_uuids: Vec<Uuid>,
    enable_features: Option<String>,
    diff_only: bool,
) -> Result<(), Joy2Error> {
    let feature_mask = enable_features
        .as_deref()
        .map(parse_hex_u8)
        .transpose()
        .map_err(Joy2Error::Transport)?
        .map(FeatureMask::from_bits_retain);

    let transport = BtleplugTransport::new();
    let mut scanner = transport.scanner().await?;
    let filter = ScanFilter {
        include_all_ble: id.is_some(),
        target_kinds: None,
    };

    println!("Scanning for target device ({scan_timeout_secs}s)...");
    let devices = scanner
        .discover(filter, Duration::from_secs(scan_timeout_secs))
        .await?;

    let Some(target) = select_target_device(&devices, id.as_deref())? else {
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
    let probe_result = run_probe_session(
        conn.as_mut(),
        target,
        duration_secs,
        output_path,
        &subscribe_uuids,
        feature_mask,
        diff_only,
    )
    .await;

    let _ = conn.disconnect().await;
    probe_result
}

async fn run_probe_session(
    conn: &mut dyn BleConnection,
    target: &DiscoveredDevice,
    duration_secs: Option<u64>,
    output_path: Option<PathBuf>,
    explicit_subscribe: &[Uuid],
    feature_mask: Option<FeatureMask>,
    diff_only: bool,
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

    let targets = resolve_subscription_targets(&profile, explicit_subscribe)?;
    if targets.is_empty() {
        println!("\nNo NOTIFY/INDICATE characteristics found to subscribe.");
        return Ok(());
    }

    println!("\nSubscribing to {} characteristic(s):", targets.len());
    for uuid in &targets {
        println!("  - {uuid}");
        conn.subscribe(*uuid).await?;
    }

    let mut writer = open_capture_writer(output_path.as_deref())?;
    let start = Instant::now();
    let mut notifications = conn.notifications().await?;

    if let Some(mask) = feature_mask {
        send_feature_enable(conn, &profile, resolved_kind, mask, start, writer.as_mut()).await?;
    }

    println!(
        "\nListening for notifications{}... (press Ctrl-C to stop)\n",
        if diff_only { " [diff-only]" } else { "" }
    );

    let deadline = duration_secs.map(|s| tokio::time::sleep(Duration::from_secs(s)));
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

                let prev = prev_by_char.get(&pkt.characteristic);
                let changed_offsets = compute_diffs(prev.map(Vec::as_slice), &pkt.payload);
                let should_print = !diff_only || prev.is_none() || !changed_offsets.is_empty();

                if should_print {
                    print_packet_line(
                        elapsed.as_millis() as u64,
                        pkt.characteristic,
                        resolved_kind,
                        &pkt.payload,
                        &changed_offsets,
                        diff_only,
                    );
                }

                prev_by_char.insert(pkt.characteristic, pkt.payload);
            }
        }
    }

    println!("Captured {packet_count} notification packet(s).");
    if let Some(path) = output_path {
        println!("Saved capture trace to {}", path.display());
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

fn write_tx_record(
    writer: Option<&mut BufWriter<File>>,
    start: Instant,
    kind: DeviceKind,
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
        CaptureDirection::Tx,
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

fn open_capture_writer(path: Option<&std::path::Path>) -> Result<Option<BufWriter<File>>, Joy2Error> {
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
    let file = File::create(path).map_err(|e| {
        Joy2Error::Transport(format!("failed to create {}: {e}", path.display()))
    })?;
    Ok(Some(BufWriter::new(file)))
}

fn select_target_device<'a>(
    devices: &'a [DiscoveredDevice],
    requested_id: Option<&str>,
) -> Result<Option<&'a DiscoveredDevice>, Joy2Error> {
    match requested_id {
        Some(query) => {
            if let Some(exact) = devices.iter().find(|d| d.id.as_str() == query) {
                return Ok(Some(exact));
            }
            let prefix_matches: Vec<&DiscoveredDevice> = devices
                .iter()
                .filter(|d| d.id.as_str().starts_with(query))
                .collect();
            match prefix_matches.len() {
                0 => Err(Joy2Error::DeviceNotFound(query.to_owned())),
                1 => Ok(Some(prefix_matches[0])),
                _ => {
                    println!("Multiple devices match prefix `{query}`:");
                    for dev in prefix_matches {
                        println!("  - {} ({})", dev.id, dev.kind);
                    }
                    Err(Joy2Error::DeviceNotFound(format!(
                        "ambiguous ID prefix `{query}`"
                    )))
                }
            }
        }
        None => match devices.len() {
            0 => {
                println!("No Switch 2 controllers found.");
                print_no_device_hints(false);
                Ok(None)
            }
            1 => Ok(Some(&devices[0])),
            _ => {
                println!("Multiple Switch 2 controllers found. Specify one with `--id <ID>`:");
                print_device_list(devices);
                Ok(None)
            }
        },
    }
}

fn resolve_subscription_targets(
    profile: &GattProfile,
    explicit: &[Uuid],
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

fn print_device_list(devices: &[DiscoveredDevice]) {
    for (idx, dev) in devices.iter().enumerate() {
        let name = dev
            .advertisement
            .local_name
            .as_deref()
            .unwrap_or("<unnamed>");
        let rssi = dev
            .advertisement
            .rssi
            .map_or_else(|| "n/a".to_owned(), |r| format!("{r} dBm"));
        println!(
            "[{}] {} | kind={} | name=\"{}\" | rssi={}",
            idx + 1,
            dev.id,
            dev.kind,
            name,
            rssi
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
}

fn print_gatt_profile(profile: &GattProfile, kind: DeviceKind) {
    let expected_output = output_uuid_for(kind);
    for svc in &profile.services {
        let primary_tag = if svc.primary { "primary" } else { "secondary" };
        let known_svc = if svc.uuid == PRIMARY_SERVICE {
            " [Nintendo Primary Service]"
        } else {
            ""
        };
        println!("Service {} ({primary_tag}){known_svc}", svc.uuid);
        for ch in &svc.characteristics {
            let tag = if is_known_input_uuid(ch.uuid) {
                " [Known Input]"
            } else if ch.uuid == COMMAND_WRITE {
                " [Command Write]"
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

    let parsed_summary = if let Ok(dec) = decode_input_report(char_uuid, kind, payload) {
        let btns: Vec<String> = dec.buttons.iter_buttons().map(|b| format!("{b:?}")).collect();
        let l_str = dec
            .left_stick
            .map_or_else(String::new, |s| format!(" L=({},{})", s.x, s.y));
        let r_str = dec
            .right_stick
            .map_or_else(String::new, |s| format!(" R=({},{})", s.x, s.y));
        format!(
            "cnt={} bat={}/9 btn=[{}]{l_str}{r_str}",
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

fn parse_hex_u8(raw: &str) -> Result<u8, String> {
    let trimmed = raw.trim();
    let stripped = trimmed
        .strip_prefix("0x")
        .or_else(|| trimmed.strip_prefix("0X"))
        .unwrap_or(trimmed);
    u8::from_str_radix(stripped, 16)
        .map_err(|e| format!("invalid hex byte `{raw}` for --enable-features: {e}"))
}

fn print_no_device_hints(scanned_all: bool) {
    eprintln!("Hints:");
    eprintln!("  1. Hold the controller's SYNC button until the player LEDs flash.");
    eprintln!("  2. Do NOT pair the controller in macOS/Windows Bluetooth settings beforehand.");
    eprintln!("  3. On macOS, ensure your Terminal/IDE is allowed under System Settings > Privacy & Security > Bluetooth.");
    if !scanned_all {
        eprintln!("  4. Retry with `--all` to verify whether any BLE peripherals are visible.");
    }
}

fn print_error_hints(err: &Joy2Error) {
    if matches!(err, Joy2Error::PermissionDenied) {
        eprintln!(
            "Hint: Allow Bluetooth access for your terminal/app under System Settings > Privacy & Security > Bluetooth."
        );
    }
}
