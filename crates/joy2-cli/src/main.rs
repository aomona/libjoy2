use clap::{Parser, Subcommand, ValueEnum};
use futures::StreamExt;
use joy2_protocol::uuid::{
    COMMAND_RESPONSE, COMMAND_WRITE, LARGE_COMMAND_WRITE, PRIMARY_SERVICE, RUMBLE_JOYCON2_L,
    infer_kind_from_characteristics, is_known_input_uuid, output_uuid_for,
};
use joy2_protocol::{
    CaptureDirection, CaptureRecord, CommonInputReport, DeviceKind, FeatureMask,
    build_activate_features, build_set_feature_mask, build_spi_flash_read, decode_input_report,
};
use libjoy2::transport::btleplug::BtleplugTransport;
use libjoy2::{
    BleConnection, BleScanner, Button, Buttons, CharProperties, ChordMode, ChordRule,
    ConnectionState, ControllerConfig, ControllerEvent, DiscoveredDevice, GattProfile,
    GestureConfig, HapticPattern, ImuConfig, InputEvent, Joy2Error, Joy2Manager, MouseAxisLock,
    MouseConfig, Orientation, PlayerLedMask, PlayerLedPattern, ScanFilter, Transport, WriteMode,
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
        /// Subscribe to ALL NOTIFY/INDICATE characteristics across all services
        #[arg(long)]
        subscribe_all: bool,
        /// Optional hex feature mask (e.g. 0x04 for IMU, 0xFF for all) written via 649d4ac9-...
        #[arg(long)]
        enable_features: Option<String>,
        /// Send `0x02 0x91` SPI flash read command(s) as `ADDR:LEN` hex pairs (e.g. `0x13000:0x40`)
        #[arg(long = "spi-read")]
        spi_reads: Vec<String>,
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
        /// Enable both IMU and optical mouse sensors (`FeatureMask::ALL`)
        #[arg(long)]
        sensors: bool,
        /// Enable and display 6-axis IMU attitude and motion gestures
        #[arg(long)]
        imu: bool,
        /// Enable and display Joy-Con 2 optical mouse tracking
        #[arg(long)]
        mouse: bool,
        /// Enable 1D auto-dominant mouse slider mode (brush size / zoom testing)
        #[arg(long)]
        mouse_slider: bool,
        /// Override feature enable hex bitmask (e.g. 0x04, 0x10, 0xFF)
        #[arg(long)]
        feature_mask: Option<String>,
        /// Set 4-bit player LED mask (hex, e.g. 0x01..=0x0F) after connecting
        #[arg(long)]
        leds: Option<String>,
        /// Blink player LEDs at 400ms (uses --leds mask or defaults to LED 1)
        #[arg(long)]
        blink_leds: bool,
        /// Trigger built-in HD Rumble 2 haptic preset ID (hex, e.g. 0x03) after connecting
        #[arg(long)]
        rumble_preset: Option<String>,
        /// Trigger a double-tap HD Rumble 2 confirmation pattern after connecting
        #[arg(long)]
        double_tap_rumble: bool,
        /// Enable IMU wrist-twist dial step detection (15 deg/step around roll axis)
        #[arg(long)]
        twist_dial: bool,
        /// Minimum interval in milliseconds between printed [IMU] attitude lines
        #[arg(long, default_value_t = 250)]
        imu_interval_ms: u64,
        /// Read and apply factory analog stick calibration from SPI flash upon connecting
        #[arg(long)]
        factory_cal: bool,
    },
    /// Read SPI flash factory identity, hardware RGB colors, and stick calibration bounds
    Info {
        /// Optional device ID (or unique prefix) from `joy2-cli scan`
        #[arg(long)]
        id: Option<String>,
        /// BLE scan timeout in seconds when locating the target device
        #[arg(long, default_value_t = 5)]
        scan_timeout: u64,
        /// Optional output JSON file path to save a `ControllerProfile` snapshot
        #[arg(long)]
        save_profile: Option<PathBuf>,
    },
}

struct ProbeOptions {
    id: Option<String>,
    scan_timeout_secs: u64,
    duration_secs: Option<u64>,
    output_path: Option<PathBuf>,
    subscribe_uuids: Vec<Uuid>,
    subscribe_all: bool,
    enable_features: Option<String>,
    spi_reads: Vec<String>,
    diff_only: bool,
}

struct ParsedProbeOptions {
    duration_secs: Option<u64>,
    output_path: Option<PathBuf>,
    subscribe_uuids: Vec<Uuid>,
    subscribe_all: bool,
    feature_mask: Option<FeatureMask>,
    spi_reads: Vec<(u32, u8)>,
    diff_only: bool,
}

struct MonitorOptions {
    id: Option<String>,
    scan_timeout_secs: u64,
    orientation: Orientation,
    show_sticks: bool,
    enable_double_tap: bool,
    auto_reconnect: bool,
    sensors: bool,
    imu: bool,
    mouse: bool,
    mouse_slider: bool,
    feature_mask: Option<String>,
    leds: Option<String>,
    blink_leds: bool,
    rumble_preset: Option<String>,
    double_tap_rumble: bool,
    twist_dial: bool,
    imu_interval_ms: u64,
    factory_cal: bool,
}

struct MonitorDisplay {
    show_sticks: bool,
    show_mouse: bool,
    show_imu: bool,
    imu_interval: Duration,
    last_imu_print: Option<Instant>,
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
    let filter =
        EnvFilter::try_from_default_env().unwrap_or_else(|_| EnvFilter::new("info,btleplug=off"));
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
            subscribe_all,
            enable_features,
            spi_reads,
            diff_only,
        } => {
            cmd_probe(ProbeOptions {
                id,
                scan_timeout_secs: scan_timeout,
                duration_secs: duration,
                output_path: output,
                subscribe_uuids,
                subscribe_all,
                enable_features,
                spi_reads,
                diff_only,
            })
            .await
        }
        Commands::Monitor {
            id,
            scan_timeout,
            orientation,
            show_sticks,
            enable_double_tap,
            auto_reconnect,
            sensors,
            imu,
            mouse,
            mouse_slider,
            feature_mask,
            leds,
            blink_leds,
            rumble_preset,
            double_tap_rumble,
            twist_dial,
            imu_interval_ms,
            factory_cal,
        } => {
            cmd_monitor(MonitorOptions {
                id,
                scan_timeout_secs: scan_timeout,
                orientation: orientation.into(),
                show_sticks,
                enable_double_tap,
                auto_reconnect,
                sensors,
                imu,
                mouse,
                mouse_slider,
                feature_mask,
                leds,
                blink_leds,
                rumble_preset,
                double_tap_rumble,
                twist_dial,
                imu_interval_ms,
                factory_cal,
            })
            .await
        }
        Commands::Info {
            id,
            scan_timeout,
            save_profile,
        } => cmd_info(id, scan_timeout, save_profile).await,
    }
}

async fn cmd_info(
    id: Option<String>,
    scan_timeout_secs: u64,
    save_profile: Option<PathBuf>,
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

    println!("Connecting to {} [{}]...", target.id, target.kind);
    let controller = manager
        .connect(&target.id, ControllerConfig::default())
        .await?;

    let info_res = controller.read_factory_info().await;
    let cal_res = controller.read_factory_stick_calibration().await;
    let profile_res = if save_profile.is_some() {
        Some(controller.export_profile(false).await)
    } else {
        None
    };
    let _ = controller.sleep_and_disconnect().await;

    let info = info_res?;
    let cals = cal_res?;

    println!("\n=== Factory Device Info ({}) ===", controller.kind());
    println!("Serial Number : {}", info.serial_number);
    println!("VID / PID     : {:#06x} / {:#06x}", info.vendor_id, info.product_id);
    println!("Hardware Flags: {:02x?}", info.hardware_flags);
    let fmt_color = |c: Option<libjoy2::RgbColor>| {
        c.map_or_else(|| "none".to_owned(), |rgb| rgb.to_string())
    };
    println!("Body Color    : {}", fmt_color(info.body_color));
    println!("Button Color  : {}", fmt_color(info.button_color));
    println!("Accent Color  : {}", fmt_color(info.accent_color));
    println!("Secondary Col.: {}", fmt_color(info.secondary_color));

    println!("\n=== Factory Stick Calibration ===");
    if let Some(left) = cals.left {
        println!(
            "Left Stick    : center=({}, {}) X=[{}..={}] Y=[{}..={}]",
            left.center_x, left.center_y, left.min_x, left.max_x, left.min_y, left.max_y
        );
    }
    if let Some(right) = cals.right {
        println!(
            "Right Stick   : center=({}, {}) X=[{}..={}] Y=[{}..={}]",
            right.center_x, right.center_y, right.min_x, right.max_x, right.min_y, right.max_y
        );
    }
    if cals.left.is_none() && cals.right.is_none() {
        println!("(none present / erased)");
    }

    if let Some(path) = save_profile {
        let mut profile = profile_res.expect("requested when save_profile is Some")?;
        profile.factory_info = Some(info);
        profile.left_calibration = cals.left;
        profile.right_calibration = cals.right;
        let json = profile
            .to_json_pretty()
            .map_err(|e| Joy2Error::Transport(e.to_string()))?;
        if let Some(parent) = path.parent()
            && !parent.as_os_str().is_empty()
        {
            fs::create_dir_all(parent).map_err(|e| Joy2Error::Transport(e.to_string()))?;
        }
        fs::write(&path, json).map_err(|e| Joy2Error::Transport(e.to_string()))?;
        println!("\nSaved controller profile to {}", path.display());
    }

    Ok(())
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

async fn cmd_monitor(opts: MonitorOptions) -> Result<(), Joy2Error> {
    let parsed_mask = opts
        .feature_mask
        .as_deref()
        .map(parse_hex_u8)
        .transpose()
        .map_err(Joy2Error::Transport)?
        .map(FeatureMask::from_bits_retain);
    let parsed_leds = opts
        .leds
        .as_deref()
        .map(parse_hex_u8)
        .transpose()
        .map_err(Joy2Error::Transport)?;
    let parsed_rumble = opts
        .rumble_preset
        .as_deref()
        .map(parse_hex_u8)
        .transpose()
        .map_err(Joy2Error::Transport)?;

    let show_imu = opts.sensors || opts.imu || opts.twist_dial || opts.feature_mask.is_some();
    let show_mouse =
        opts.sensors || opts.mouse || opts.mouse_slider || opts.feature_mask.is_some();
    let active_mask = parsed_mask.or_else(|| (show_imu || show_mouse).then_some(FeatureMask::ALL));

    let manager = Joy2Manager::new().await?;
    let filter = ScanFilter {
        include_all_ble: opts.id.is_some(),
        target_kinds: None,
    };

    println!("Scanning for Switch 2 controller ({}s)...", opts.scan_timeout_secs);
    let devices = manager
        .scan_with_filter(filter, Duration::from_secs(opts.scan_timeout_secs))
        .await?;

    let Some(target) = select_target_device(&devices, opts.id.as_deref())? else {
        return Ok(());
    };

    let mut cfg = ControllerConfig::default()
        .with_orientation(opts.orientation)
        .with_auto_reconnect(opts.auto_reconnect)
        .with_gesture_config(GestureConfig {
            enable_double_tap: opts.enable_double_tap,
            ..GestureConfig::default()
        });

    if opts.twist_dial {
        cfg = cfg.with_imu_config(ImuConfig {
            enable_twist_dial: true,
            ..ImuConfig::default()
        });
    }
    if opts.mouse_slider {
        cfg = cfg.with_mouse_config(MouseConfig {
            axis_lock: MouseAxisLock::AutoDominant,
            enable_slider: true,
            ..MouseConfig::default()
        });
    }
    if let Some(mask) = active_mask {
        cfg = cfg.with_feature_mask(mask);
    }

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
        "Connected: {} | orientation={:?} | sticks=({},{}) | leds={} | mouse={} | imu={} | nfc={}",
        controller.kind(),
        opts.orientation,
        caps.has_left_stick,
        caps.has_right_stick,
        caps.player_led_count,
        caps.has_mouse_sensor,
        caps.has_imu,
        caps.has_nfc,
    );
    if let Some(mask) = active_mask {
        println!("Activated feature mask: {:#04x}", mask.bits());
    }
    if opts.blink_leds {
        let mask = PlayerLedMask::from_bits_retain(
            parsed_leds.unwrap_or(PlayerLedMask::LED_1.bits()),
        );
        println!("Blinking player LEDs (mask={:#04x}, 400ms)...", mask.bits());
        controller
            .set_player_led_pattern(PlayerLedPattern::Blink {
                mask,
                off_mask: PlayerLedMask::empty(),
                interval: Duration::from_millis(400),
            })
            .await?;
    } else if let Some(led_mask) = parsed_leds {
        println!("Setting player LEDs (mask={led_mask:#04x})...");
        controller.set_player_leds(led_mask).await?;
    }
    if opts.double_tap_rumble {
        println!("Playing double-tap haptic pattern...");
        controller
            .play_haptic_pattern(HapticPattern::double_tap())
            .await?;
    } else if let Some(sample_id) = parsed_rumble {
        println!("Playing haptic preset (id={sample_id:#04x})...");
        controller.play_haptic_preset(sample_id).await?;
    }
    if opts.factory_cal {
        let applied = controller.apply_factory_stick_calibration().await?;
        if let Some(left) = applied.left {
            println!(
                "Applied Left factory calibration: center=({}, {}) X=[{}..={}] Y=[{}..={}]",
                left.center_x, left.center_y, left.min_x, left.max_x, left.min_y, left.max_y
            );
        }
        if let Some(right) = applied.right {
            println!(
                "Applied Right factory calibration: center=({}, {}) X=[{}..={}] Y=[{}..={}]",
                right.center_x, right.center_y, right.min_x, right.max_x, right.min_y, right.max_y
            );
        }
    }

    println!("Sample chords active: [1]=ZL+DpadUp [2]=ZL+DpadDown [3]=SL+L [4]=ZR+X [5]=GL+X");
    println!("Monitoring live events... (press Ctrl-C to disconnect)\n");

    let mut display = MonitorDisplay {
        show_sticks: opts.show_sticks,
        show_mouse,
        show_imu,
        imu_interval: Duration::from_millis(opts.imu_interval_ms),
        last_imu_print: None,
    };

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
                        ) && !opts.auto_reconnect;
                        print_monitor_event(&ev, &mut display);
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

    controller.sleep_and_disconnect().await?;
    println!("Disconnected.");
    Ok(())
}

fn print_monitor_event(ev: &ControllerEvent, display: &mut MonitorDisplay) {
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
                if event.notch_steps != 0 || display.show_sticks {
                    println!(
                        "[DIAL]  {:?}: notches={:+} delta={:+.3}rad",
                        event.stick, event.notch_steps, event.delta_rad
                    );
                }
            }
            InputEvent::StickMoved { side, state } if display.show_sticks => {
                println!(
                    "[STICK] {side:?}: norm=({:+.2},{:+.2}) mag={:.2} raw=({},{})",
                    state.normalized.x,
                    state.normalized.y,
                    state.polar.magnitude,
                    state.raw.x,
                    state.raw.y
                );
            }
            InputEvent::MouseSurfaceChanged { on_surface, .. } if display.show_mouse => {
                println!("[SURF]  on_surface={on_surface}");
            }
            InputEvent::MouseMoved(m) if display.show_mouse => {
                println!(
                    "[MOUSE] dx={:+.1} dy={:+.1} raw=({:+},{:+}) surf={:#04x}",
                    m.dx, m.dy, m.raw_dx, m.raw_dy, m.surface_quality
                );
            }
            InputEvent::MouseSlider(s) if display.show_mouse => {
                println!(
                    "[SLIDER] {:?}: delta={:+.1} steps={:+}",
                    s.axis, s.delta, s.steps
                );
            }
            InputEvent::ImuUpdated(imu)
                if display.show_imu
                    && display
                        .last_imu_print
                        .is_none_or(|t| t.elapsed() >= display.imu_interval) =>
            {
                display.last_imu_print = Some(Instant::now());
                println!(
                    "[IMU]   dt={}ms rpy=({:+6.1},{:+6.1},{:+6.1})deg acc=({:+.2},{:+.2},{:+.2})g gyro=({:+6.1},{:+6.1},{:+6.1})dps tilt={:?}",
                    imu.delta_ms,
                    imu.euler.roll_deg,
                    imu.euler.pitch_deg,
                    imu.euler.yaw_deg,
                    imu.accel_g.x,
                    imu.accel_g.y,
                    imu.accel_g.z,
                    imu.gyro_dps.x,
                    imu.gyro_dps.y,
                    imu.gyro_dps.z,
                    imu.tilt,
                );
            }
            InputEvent::ImuGesture(g) if display.show_imu => {
                println!("[IMU-G] {:?}", g.kind);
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

async fn cmd_probe(opts: ProbeOptions) -> Result<(), Joy2Error> {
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

    let transport = BtleplugTransport::new();
    let mut scanner = transport.scanner().await?;
    let filter = ScanFilter {
        include_all_ble: opts.id.is_some(),
        target_kinds: None,
    };

    println!("Scanning for target device ({}s)...", opts.scan_timeout_secs);
    let devices = scanner
        .discover(filter, Duration::from_secs(opts.scan_timeout_secs))
        .await?;

    let Some(target) = select_target_device(&devices, opts.id.as_deref())? else {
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
        diff_only: opts.diff_only,
    };
    let probe_result = run_probe_session(conn.as_mut(), target, parsed_opts).await;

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
            } else if ch.uuid == COMMAND_RESPONSE {
                " [Command Response]"
            } else if ch.uuid == LARGE_COMMAND_WRITE {
                " [Large Command Write]"
            } else if ch.uuid == RUMBLE_JOYCON2_L {
                " [Rumble Output]"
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
        println!(
            "[+{elapsed_ms:>7}ms] ..{short_uuid} len={:>2} [RESP] hex={}",
            payload.len(),
            hex::encode(payload)
        );
        return;
    }

    let parsed_summary = if let Ok(dec) = decode_input_report(char_uuid, kind, payload) {
        let btns: Vec<String> = dec.buttons.iter_buttons().map(|b| format!("{b:?}")).collect();
        let l_str = dec
            .left_stick
            .map_or_else(String::new, |s| format!(" L=({},{})", s.x, s.y));
        let r_str = dec
            .right_stick
            .map_or_else(String::new, |s| format!(" R=({},{})", s.x, s.y));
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
            "cnt={} bat={}/9 btn=[{}]{l_str}{r_str}{mouse_str}{imu_str}",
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

fn strip_hex_prefix(raw: &str) -> &str {
    let trimmed = raw.trim();
    trimmed
        .strip_prefix("0x")
        .or_else(|| trimmed.strip_prefix("0X"))
        .unwrap_or(trimmed)
}

fn parse_hex_u8(raw: &str) -> Result<u8, String> {
    u8::from_str_radix(strip_hex_prefix(raw), 16)
        .map_err(|e| format!("invalid hex byte `{raw}`: {e}"))
}

fn parse_spi_read_spec(raw: &str) -> Result<(u32, u8), String> {
    let (addr_str, len_str) = raw.split_once(':').ok_or_else(|| {
        format!("invalid --spi-read `{raw}` (expected ADDR:LEN, e.g. 0x13000:0x40)")
    })?;
    let addr = u32::from_str_radix(strip_hex_prefix(addr_str), 16)
        .map_err(|e| format!("invalid SPI address in `{raw}`: {e}"))?;
    let len = u8::from_str_radix(strip_hex_prefix(len_str), 16)
        .map_err(|e| format!("invalid SPI length in `{raw}`: {e}"))?;
    Ok((addr, len))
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_hex_and_spi_read_specs() {
        assert_eq!(parse_hex_u8("0x03").unwrap(), 0x03);
        assert_eq!(parse_hex_u8("FF").unwrap(), 0xFF);
        assert_eq!(parse_spi_read_spec("0x13000:0x40").unwrap(), (0x13000, 0x40));
        assert_eq!(parse_spi_read_spec("130A8:18").unwrap(), (0x130A8, 0x18));
        assert!(parse_spi_read_spec("13000").is_err());
    }
}
