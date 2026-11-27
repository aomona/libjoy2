use clap::{Parser, Subcommand, ValueEnum};
use futures::StreamExt;
use joy2_protocol::uuid::{
    COMMAND_RESPONSE, COMMAND_WRITE, HEADSET_AUDIO_CHAR_1, HEADSET_AUDIO_CHAR_2,
    HEADSET_AUDIO_CHAR_3, HEADSET_AUDIO_SERVICE, INPUT_PROCON2_HEADSET, LARGE_COMMAND_WRITE,
    PRIMARY_SERVICE, RUMBLE_JOYCON2_L, infer_kind_from_characteristics, is_known_input_uuid,
    output_uuid_for,
};
use joy2_protocol::{
    CaptureDirection, CaptureRecord, CommonInputReport, DeviceKind, FeatureMask, NdefRecord,
    NfcUid, Ntag215Image, VendorResponseFrame, build_activate_features, build_set_feature_mask,
    build_spi_flash_read, decode_input_report, decode_procon2_headset_report,
    encode_ogg_opus_mono_48khz, parse_ndef_message,
};
use libjoy2::transport::btleplug::BtleplugTransport;
use libjoy2::{
    AdvertisementMode, AudioEvent, BleConnection, BleScanner, BondResult, BtAddress, Button,
    Buttons, CharProperties, ChordMode, ChordRule, ConnectionState, Controller, ControllerConfig,
    ControllerEvent, DiscoveredDevice, GattProfile, GestureConfig, HapticPattern, HapticPreset,
    HdRumble2Actuator, HeadsetJackState, ImuConfig, InputEvent, Joy2Error, Joy2Manager,
    MouseAxisLock, MouseConfig, NfcEvent, Orientation, PairConnectionState, PairSide, PairedConfig,
    PairedEvent, PairedJoyCon2, PlayerLedMask, PlayerLedPattern, ScanFilter, Transport, WriteMode,
    detect_local_bluetooth_address,
};
use std::collections::HashMap;
use std::fs::{self, File};
use std::io::{BufWriter, Write};
use std::path::PathBuf;
use std::time::{Duration, Instant};
use tracing_subscriber::EnvFilter;
use uuid::Uuid;

#[derive(Debug, Parser)]
#[command(
    name = "joy2-cli",
    version,
    about = "Nintendo Switch 2 BLE probe & diagnostic CLI"
)]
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
        /// Ignore reconnect advertisements targeting a different host Bluetooth MAC
        #[arg(long)]
        host_only: bool,
    },
    /// Connect to a controller, dump GATT services/characteristics, and capture input notifications
    Probe {
        /// Optional device ID (or unique prefix) from `joy2-cli scan`
        #[arg(long)]
        id: Option<String>,
        /// BLE scan timeout in seconds when locating the target device
        #[arg(long, default_value_t = 10)]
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
        /// Send raw hex byte payload(s) directly to `COMMAND_WRITE` (`649d4ac9-...`)
        #[arg(long = "raw-cmd")]
        raw_cmds: Vec<String>,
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
        #[arg(long, default_value_t = 10)]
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
        /// Wait indefinitely after disconnect/standby and auto-reconnect when the controller wakes on button press
        #[arg(long)]
        wait_wake: bool,
        /// Enable periodic solid Player LED keepalive refreshes (interval in seconds, e.g. 5)
        #[arg(long)]
        keepalive_secs: Option<u64>,
        /// Ignore reconnect advertisements targeting a different host Bluetooth MAC (e.g. a Switch 2 console)
        #[arg(long)]
        host_only: bool,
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
        /// Play a 250ms pitched HD Rumble 2 continuous waveform tone (Hz, e.g. 440) after connecting
        #[arg(long)]
        rumble_tone: Option<f32>,
        /// Enable IMU wrist-twist dial step detection (15 deg/step around roll axis)
        #[arg(long)]
        twist_dial: bool,
        /// Minimum interval in milliseconds between printed `[IMU]` attitude lines
        #[arg(long, default_value_t = 250)]
        imu_interval_ms: u64,
        /// Read and apply factory analog stick calibration from SPI flash upon connecting
        #[arg(long)]
        factory_cal: bool,
        /// Write `0x15` host bond after connecting so pressing any button wakes and reconnects without SYNC
        #[arg(long)]
        bond: bool,
        /// Override host Bluetooth MAC (`AA:BB:CC:DD:EE:FF`) used with --bond
        #[arg(long)]
        host_mac: Option<String>,
    },
    /// Remember this computer on controller flash (`0x15` bonding) so any button wakes & reconnects without SYNC
    Bond {
        /// Optional device ID (or unique prefix) from `joy2-cli scan` (single controller mode)
        #[arg(long)]
        id: Option<String>,
        /// Bond one Joy-Con 2 (L) and one Joy-Con 2 (R) together as a pair
        #[arg(long)]
        pair: bool,
        /// Override local Bluetooth MAC (`AA:BB:CC:DD:EE:FF`) instead of auto-detecting
        #[arg(long)]
        host_mac: Option<String>,
        /// BLE scan timeout in seconds when locating controllers
        #[arg(long, default_value_t = 15)]
        scan_timeout: u64,
    },
    /// Read SPI flash factory identity, hardware RGB colors, and stick calibration bounds
    Info {
        /// Optional device ID (or unique prefix) from `joy2-cli scan`
        #[arg(long)]
        id: Option<String>,
        /// BLE scan timeout in seconds when locating the target device
        #[arg(long, default_value_t = 10)]
        scan_timeout: u64,
        /// Optional output JSON file path to save a `ControllerProfile` snapshot
        #[arg(long)]
        save_profile: Option<PathBuf>,
    },
    /// Connect to one Joy-Con 2 (L) and one Joy-Con 2 (R) simultaneously as a single virtual pair
    Pair {
        /// Optional Left Joy-Con 2 ID (or unique prefix) from `joy2-cli scan`
        #[arg(long)]
        left_id: Option<String>,
        /// Optional Right Joy-Con 2 ID (or unique prefix) from `joy2-cli scan`
        #[arg(long)]
        right_id: Option<String>,
        /// BLE scan timeout in seconds when locating controllers
        #[arg(long, default_value_t = 10)]
        scan_timeout: u64,
        /// Enable IMU and optical mouse sensors on both halves
        #[arg(long)]
        sensors: bool,
        /// Enable 1D auto-dominant mouse slider mode on both halves
        #[arg(long)]
        mouse_slider: bool,
        /// Read and apply factory stick calibrations from both halves via SPI flash
        #[arg(long)]
        factory_cal: bool,
        /// Set 4-bit player LED mask (hex, e.g. 0x01..=0x0F) on both halves
        #[arg(long)]
        leds: Option<String>,
        /// Blink player LEDs at 400ms on both halves
        #[arg(long)]
        blink_leds: bool,
        /// Trigger double-tap HD Rumble 2 confirmation on both halves
        #[arg(long)]
        double_tap_rumble: bool,
        /// Expose Charging Grip rear GL/GR capabilities on the virtual pair
        #[arg(long)]
        charging_grip: bool,
        /// Print continuous analog stick movement events
        #[arg(long)]
        show_sticks: bool,
        /// Minimum interval in milliseconds between printed `[L-IMU]`/`[R-IMU]` lines
        #[arg(long, default_value_t = 250)]
        imu_interval_ms: u64,
        /// Write `0x15` host bond to both halves so pressing any button wakes and reconnects without SYNC
        #[arg(long)]
        bond: bool,
        /// Override host Bluetooth MAC (`AA:BB:CC:DD:EE:FF`) used with --bond
        #[arg(long)]
        host_mac: Option<String>,
        /// Ignore reconnect advertisements targeting a different host Bluetooth MAC
        #[arg(long)]
        host_only: bool,
    },
    /// Probe NFC processor state (Joy-Con 2 (R) / ProCon 2), send raw 0x91 vendor commands, or parse a 540-byte NTAG215 dump
    Nfc {
        /// Optional device ID (or unique prefix) from `joy2-cli scan`
        #[arg(long)]
        id: Option<String>,
        /// BLE scan timeout in seconds when locating the target device
        #[arg(long, default_value_t = 10)]
        scan_timeout: u64,
        /// Parse an offline 540-byte NTAG215 / amiibo binary dump without connecting over BLE
        #[arg(long)]
        parse_dump: Option<PathBuf>,
        /// Activate feature mask (hex, e.g. `0xFF` or `0x40`) before probing NFC state
        #[arg(long)]
        enable_features: Option<String>,
        /// Send raw `0x91` vendor command(s) formatted as `CMD:SUBCMD[:HEX_PAYLOAD]` (e.g. `0x04:0x01:0102`)
        #[arg(long = "send")]
        send_cmds: Vec<String>,
        /// Optional monitor duration in seconds (defaults to running until Ctrl-C)
        #[arg(long)]
        duration: Option<u64>,
    },
    /// Probe Pro Controller 2 (FW 2.0.0+) experimental 3.5mm headset jack & audio stream
    Audio {
        /// Optional device ID (or unique prefix) from `joy2-cli scan`
        #[arg(long)]
        id: Option<String>,
        /// BLE scan timeout in seconds when locating the target device
        #[arg(long, default_value_t = 10)]
        scan_timeout: u64,
        /// Optional feature activation mask (hex, e.g. `0xFF`) in addition to subscribing to `7492866c-...`
        #[arg(long)]
        enable_features: Option<String>,
        /// Optional JSONL capture output file path for raw 50B headset audio fragments
        #[arg(long)]
        capture: Option<PathBuf>,
        /// Optional Ogg Opus (`.opus`, 48 kHz mono) file path to save assembled TRRS microphone packets
        #[arg(long)]
        record_opus: Option<PathBuf>,
        /// Optional monitor duration in seconds (defaults to running until Ctrl-C)
        #[arg(long)]
        duration: Option<u64>,
        /// Print every received 50B BLE fragment in addition to assembled Opus packets
        #[arg(long)]
        verbose_frames: bool,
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
    raw_cmds: Vec<String>,
    diff_only: bool,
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

struct NfcOptions {
    id: Option<String>,
    scan_timeout_secs: u64,
    parse_dump: Option<PathBuf>,
    enable_features: Option<String>,
    send_cmds: Vec<String>,
    duration_secs: Option<u64>,
}

struct AudioOptions {
    id: Option<String>,
    scan_timeout_secs: u64,
    enable_features: Option<String>,
    capture_path: Option<PathBuf>,
    record_opus_path: Option<PathBuf>,
    duration_secs: Option<u64>,
    verbose_frames: bool,
}

struct MonitorOptions {
    id: Option<String>,
    scan_timeout_secs: u64,
    orientation: Orientation,
    show_sticks: bool,
    enable_double_tap: bool,
    auto_reconnect: bool,
    wait_wake: bool,
    keepalive_secs: Option<u64>,
    host_only: bool,
    sensors: bool,
    imu: bool,
    mouse: bool,
    mouse_slider: bool,
    feature_mask: Option<String>,
    leds: Option<String>,
    blink_leds: bool,
    rumble_preset: Option<String>,
    double_tap_rumble: bool,
    rumble_tone: Option<f32>,
    twist_dial: bool,
    imu_interval_ms: u64,
    factory_cal: bool,
    bond: bool,
    host_mac: Option<String>,
}

struct PairOptions {
    left_id: Option<String>,
    right_id: Option<String>,
    scan_timeout_secs: u64,
    sensors: bool,
    mouse_slider: bool,
    factory_cal: bool,
    leds: Option<String>,
    blink_leds: bool,
    double_tap_rumble: bool,
    charging_grip: bool,
    show_sticks: bool,
    imu_interval_ms: u64,
    bond: bool,
    host_mac: Option<String>,
    host_only: bool,
}

struct MonitorDisplay {
    show_sticks: bool,
    show_mouse: bool,
    show_imu: bool,
    imu_interval: Duration,
    last_imu_print: Option<Instant>,
}

struct PairDisplay {
    show_sticks: bool,
    show_mouse: bool,
    show_imu: bool,
    imu_interval: Duration,
    last_left_imu: Option<Instant>,
    last_right_imu: Option<Instant>,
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
        Commands::Scan {
            timeout,
            all,
            host_only,
        } => cmd_scan(timeout, all, host_only).await,
        Commands::Probe {
            id,
            scan_timeout,
            duration,
            output,
            subscribe_uuids,
            subscribe_all,
            enable_features,
            spi_reads,
            raw_cmds,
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
                raw_cmds,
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
            wait_wake,
            keepalive_secs,
            host_only,
            sensors,
            imu,
            mouse,
            mouse_slider,
            feature_mask,
            leds,
            blink_leds,
            rumble_preset,
            double_tap_rumble,
            rumble_tone,
            twist_dial,
            imu_interval_ms,
            factory_cal,
            bond,
            host_mac,
        } => {
            cmd_monitor(MonitorOptions {
                id,
                scan_timeout_secs: scan_timeout,
                orientation: orientation.into(),
                show_sticks,
                enable_double_tap,
                auto_reconnect,
                wait_wake,
                keepalive_secs,
                host_only,
                sensors,
                imu,
                mouse,
                mouse_slider,
                feature_mask,
                leds,
                blink_leds,
                rumble_preset,
                double_tap_rumble,
                rumble_tone,
                twist_dial,
                imu_interval_ms,
                factory_cal,
                bond,
                host_mac,
            })
            .await
        }
        Commands::Bond {
            id,
            pair,
            host_mac,
            scan_timeout,
        } => cmd_bond(id, pair, host_mac, scan_timeout).await,
        Commands::Info {
            id,
            scan_timeout,
            save_profile,
        } => cmd_info(id, scan_timeout, save_profile).await,
        Commands::Pair {
            left_id,
            right_id,
            scan_timeout,
            sensors,
            mouse_slider,
            factory_cal,
            leds,
            blink_leds,
            double_tap_rumble,
            charging_grip,
            show_sticks,
            imu_interval_ms,
            bond,
            host_mac,
            host_only,
        } => {
            cmd_pair(PairOptions {
                left_id,
                right_id,
                scan_timeout_secs: scan_timeout,
                sensors,
                mouse_slider,
                factory_cal,
                leds,
                blink_leds,
                double_tap_rumble,
                charging_grip,
                show_sticks,
                imu_interval_ms,
                bond,
                host_mac,
                host_only,
            })
            .await
        }
        Commands::Nfc {
            id,
            scan_timeout,
            parse_dump,
            enable_features,
            send_cmds,
            duration,
        } => {
            cmd_nfc(NfcOptions {
                id,
                scan_timeout_secs: scan_timeout,
                parse_dump,
                enable_features,
                send_cmds,
                duration_secs: duration,
            })
            .await
        }
        Commands::Audio {
            id,
            scan_timeout,
            enable_features,
            capture,
            record_opus,
            duration,
            verbose_frames,
        } => {
            cmd_audio(AudioOptions {
                id,
                scan_timeout_secs: scan_timeout,
                enable_features,
                capture_path: capture,
                record_opus_path: record_opus,
                duration_secs: duration,
                verbose_frames,
            })
            .await
        }
    }
}

async fn cmd_info(
    id: Option<String>,
    scan_timeout_secs: u64,
    save_profile: Option<PathBuf>,
) -> Result<(), Joy2Error> {
    let manager = Joy2Manager::new().await?;
    let filter = ScanFilter::new().with_include_all_ble(id.is_some());

    println!(
        "Scanning for Switch 2 controller (connecting on detection, up to {scan_timeout_secs}s)..."
    );
    let (target, controller, _events) = manager
        .connect_first_matching(
            filter,
            Duration::from_secs(scan_timeout_secs),
            |d| id_query_matches(d, id.as_deref()),
            ControllerConfig::default(),
        )
        .await?;
    println!("Connected to {} [{}].", target.id, target.kind);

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
    println!(
        "VID / PID     : {:#06x} / {:#06x}",
        info.vendor_id, info.product_id
    );
    println!("Hardware Flags: {:02x?}", info.hardware_flags);
    let fmt_color =
        |c: Option<libjoy2::RgbColor>| c.map_or_else(|| "none".to_owned(), |rgb| rgb.to_string());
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

async fn cmd_scan(timeout_secs: u64, all: bool, host_only: bool) -> Result<(), Joy2Error> {
    let transport = BtleplugTransport::new();
    let mut scanner = transport.scanner().await?;
    let allowed_host = if host_only && !all {
        Some(resolve_host_mac(None).await?)
    } else {
        None
    };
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
    let show_mouse = opts.sensors || opts.mouse || opts.mouse_slider || opts.feature_mask.is_some();
    let active_mask = parsed_mask.or_else(|| (show_imu || show_mouse).then_some(FeatureMask::ALL));
    let bond_host = if opts.bond {
        Some(resolve_host_mac(opts.host_mac.as_deref()).await?)
    } else {
        None
    };
    let allowed_host = if opts.host_only {
        Some(match bond_host {
            Some(addr) => addr,
            None => resolve_host_mac(opts.host_mac.as_deref()).await?,
        })
    } else {
        None
    };

    let manager = Joy2Manager::new().await?;
    let filter = ScanFilter {
        include_all_ble: opts.id.is_some(),
        target_kinds: None,
        allowed_host,
    };

    println!(
        "Scanning for Switch 2 controller (connecting on detection, up to {}s)...",
        opts.scan_timeout_secs
    );

    let mut cfg = ControllerConfig::default()
        .with_orientation(opts.orientation)
        .with_gesture_config(GestureConfig {
            enable_double_tap: opts.enable_double_tap,
            ..GestureConfig::default()
        });
    if opts.wait_wake {
        cfg = cfg.with_wait_for_wake_reconnect();
    } else if opts.auto_reconnect {
        cfg = cfg.with_auto_reconnect(true);
    }
    if let Some(secs) = opts.keepalive_secs {
        let mask =
            PlayerLedMask::from_bits_retain(parsed_leds.unwrap_or(PlayerLedMask::LED_1.bits()));
        cfg = cfg.with_keepalive(mask, Duration::from_secs(secs.max(1)));
    }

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

    let requested_id = opts.id.clone();
    let (target, controller, mut events) = manager
        .connect_first_matching(
            filter,
            Duration::from_secs(opts.scan_timeout_secs),
            move |d| id_query_matches(d, requested_id.as_deref()),
            cfg,
        )
        .await?;
    println!(
        "Connecting/connected {} [{}] (adv={})...",
        target.id,
        target.kind,
        format_advertisement_mode(&target)
    );
    if let Some(host) = bond_host {
        bond_single_if_needed(&controller, &target, host).await?;
    }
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
        let mask =
            PlayerLedMask::from_bits_retain(parsed_leds.unwrap_or(PlayerLedMask::LED_1.bits()));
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
    } else if let Some(hz) = opts.rumble_tone {
        println!("Playing 250ms HD Rumble 2 tone ({hz:.1} Hz)...");
        controller
            .play_hd_rumble_tone(
                HdRumble2Actuator::single(hz, 0.5),
                Duration::from_millis(250),
            )
            .await?;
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
                        ) && !opts.auto_reconnect
                            && !opts.wait_wake;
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

async fn cmd_pair(opts: PairOptions) -> Result<(), Joy2Error> {
    let parsed_leds = opts
        .leds
        .as_deref()
        .map(parse_hex_u8)
        .transpose()
        .map_err(Joy2Error::Transport)?;
    let bond_host = if opts.bond {
        Some(resolve_host_mac(opts.host_mac.as_deref()).await?)
    } else {
        None
    };
    let allowed_host = if opts.host_only {
        Some(match bond_host {
            Some(addr) => addr,
            None => resolve_host_mac(opts.host_mac.as_deref()).await?,
        })
    } else {
        None
    };

    let show_sensors = opts.sensors || opts.mouse_slider;
    let manager = Joy2Manager::new().await?;

    let mut half_cfg = ControllerConfig::default();
    if show_sensors {
        half_cfg = half_cfg.with_all_sensors();
    }
    if opts.mouse_slider {
        half_cfg = half_cfg.with_mouse_config(MouseConfig {
            axis_lock: MouseAxisLock::AutoDominant,
            enable_slider: true,
            ..MouseConfig::default()
        });
    }

    let pair_cfg = PairedConfig::default()
        .with_charging_grip(opts.charging_grip)
        .with_chord_rule(ChordRule {
            id: 1,
            modifiers: Buttons::ZL,
            trigger: Button::A,
            mode: ChordMode::DelayedOnRelease,
        })
        .with_chord_rule(ChordRule {
            id: 2,
            modifiers: Buttons::ZL,
            trigger: Button::DpadUp,
            mode: ChordMode::DelayedOnRelease,
        })
        .with_chord_rule(ChordRule {
            id: 3,
            modifiers: Buttons::ZR,
            trigger: Button::X,
            mode: ChordMode::DelayedOnRelease,
        })
        .with_chord_rule(ChordRule {
            id: 4,
            modifiers: Buttons::L,
            trigger: Button::R,
            mode: ChordMode::Immediate,
        });

    println!(
        "Scanning for Joy-Con 2 (L) & (R) (connecting immediately as each appears, up to {}s)...",
        opts.scan_timeout_secs
    );
    let (pair, mut events) = PairedJoyCon2::scan_and_connect_with_host_filter(
        &manager,
        opts.left_id.as_deref(),
        opts.right_id.as_deref(),
        allowed_host,
        Duration::from_secs(opts.scan_timeout_secs),
        half_cfg,
        pair_cfg,
    )
    .await?;

    let caps = pair.capabilities();
    println!(
        "Paired Joy-Con 2 ready | sticks=({},{}) | mouse={} | imu={} | gl_gr={} | nfc={}",
        caps.has_left_stick,
        caps.has_right_stick,
        caps.has_mouse_sensor,
        caps.has_imu,
        caps.buttons.contains(Buttons::GL | Buttons::GR),
        caps.has_nfc,
    );
    if let Some(host) = bond_host {
        let (res_l, res_r) = pair.bond_to_host(host).await?;
        print_bond_result("Left", &res_l);
        print_bond_result("Right", &res_r);
    }

    if opts.blink_leds {
        let mask =
            PlayerLedMask::from_bits_retain(parsed_leds.unwrap_or(PlayerLedMask::LED_1.bits()));
        println!(
            "Blinking player LEDs on both halves (mask={:#04x}, 400ms)...",
            mask.bits()
        );
        pair.set_player_led_pattern(PlayerLedPattern::Blink {
            mask,
            off_mask: PlayerLedMask::empty(),
            interval: Duration::from_millis(400),
        })
        .await?;
    } else if let Some(led_mask) = parsed_leds {
        println!("Setting player LEDs on both halves (mask={led_mask:#04x})...");
        pair.set_player_leds(led_mask).await?;
    }
    if opts.double_tap_rumble {
        println!("Playing double-tap haptic pattern on both halves...");
        pair.play_haptic_pattern(HapticPattern::double_tap())
            .await?;
    }
    if opts.factory_cal {
        let applied = pair.apply_factory_stick_calibrations().await?;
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

    println!("Cross-half chords active: [1]=ZL+A [2]=ZL+DpadUp [3]=ZR+X [4]=L+R");
    println!("Monitoring paired L+R events... (press Ctrl-C to sleep & disconnect)\n");

    let mut display = PairDisplay {
        show_sticks: opts.show_sticks,
        show_mouse: show_sensors,
        show_imu: show_sensors,
        imu_interval: Duration::from_millis(opts.imu_interval_ms),
        last_left_imu: None,
        last_right_imu: None,
    };

    loop {
        tokio::select! {
            _ = tokio::signal::ctrl_c() => {
                println!("\nCtrl-C received; putting both halves to sleep cleanly...");
                break;
            }
            res = events.recv() => {
                match res {
                    Ok(ev) => {
                        let is_final = matches!(
                            ev,
                            PairedEvent::ConnectionStateChanged {
                                to: PairConnectionState::Disconnected,
                                ..
                            }
                        );
                        print_pair_event(&ev, &mut display);
                        if is_final {
                            break;
                        }
                    }
                    Err(tokio::sync::broadcast::error::RecvError::Lagged(n)) => {
                        eprintln!("Warning: pair event stream lagged by {n} event(s)");
                    }
                    Err(tokio::sync::broadcast::error::RecvError::Closed) => break,
                }
            }
        }
    }

    pair.sleep_and_disconnect().await?;
    println!("Paired session disconnected.");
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
        ControllerEvent::Input(input_ev) => print_input_event(
            input_ev,
            "",
            display.show_sticks,
            display.show_mouse,
            display.show_imu,
            display.imu_interval,
            &mut display.last_imu_print,
        ),
        _ => {}
    }
}

fn print_pair_event(ev: &PairedEvent, display: &mut PairDisplay) {
    match ev {
        PairedEvent::ConnectionStateChanged { from, to } => {
            println!("[PAIR-STATE] {from:?} -> {to:?}");
        }
        PairedEvent::HalfConnectionStateChanged { side, from, to } => {
            println!("[HALF-STATE] {side:?}: {from:?} -> {to:?}");
        }
        PairedEvent::HalfPowerUpdated { side, power } => {
            println!(
                "[HALF-POWER] {side:?}: level={}/9 charging={} external_power={} (raw={:#04x})",
                power.battery_level, power.charging, power.external_power, power.raw
            );
        }
        PairedEvent::HalfFailsafeReset {
            side,
            released_buttons,
            ..
        } => {
            println!("[HALF-FAILSAFE] {side:?}: released={released_buttons:?}");
        }
        PairedEvent::Input(input_ev) => {
            let mut dummy = None;
            print_input_event(
                input_ev,
                "",
                display.show_sticks,
                false,
                false,
                display.imu_interval,
                &mut dummy,
            );
        }
        PairedEvent::SideSensor { side, event } => {
            let (prefix, last_imu) = match side {
                PairSide::Left => ("L-", &mut display.last_left_imu),
                PairSide::Right => ("R-", &mut display.last_right_imu),
            };
            print_input_event(
                event,
                prefix,
                display.show_sticks,
                display.show_mouse,
                display.show_imu,
                display.imu_interval,
                last_imu,
            );
        }
        _ => {}
    }
}

fn print_input_event(
    input_ev: &InputEvent,
    prefix: &str,
    show_sticks: bool,
    show_mouse: bool,
    show_imu: bool,
    imu_interval: Duration,
    last_imu_print: &mut Option<Instant>,
) {
    match input_ev {
        InputEvent::ButtonGesture(g) => {
            println!(
                "[{prefix}BTN]   {:?} -> {:?} (modifiers={:?})",
                g.button, g.gesture, g.active_modifiers
            );
        }
        InputEvent::ChordTriggered(c) => {
            println!(
                "[{prefix}CHORD] rule#{} {:?} + {:?}",
                c.rule_id, c.modifiers, c.trigger
            );
        }
        InputEvent::StickDirection8Changed {
            side,
            previous,
            current,
        } => {
            println!("[{prefix}DIR8]  {side:?}: {previous:?} -> {current:?}");
        }
        InputEvent::StickDial { event, .. } => {
            if event.notch_steps != 0 || show_sticks {
                println!(
                    "[{prefix}DIAL]  {:?}: notches={:+} delta={:+.3}rad",
                    event.stick, event.notch_steps, event.delta_rad
                );
            }
        }
        InputEvent::StickMoved { side, state } if show_sticks => {
            println!(
                "[{prefix}STICK] {side:?}: norm=({:+.2},{:+.2}) mag={:.2} raw=({},{})",
                state.normalized.x,
                state.normalized.y,
                state.polar.magnitude,
                state.raw.x,
                state.raw.y
            );
        }
        InputEvent::MouseSurfaceChanged { on_surface, .. } if show_mouse => {
            println!("[{prefix}SURF]  on_surface={on_surface}");
        }
        InputEvent::MouseMoved(m) if show_mouse => {
            println!(
                "[{prefix}MOUSE] dx={:+.1} dy={:+.1} raw=({:+},{:+}) surf={:#04x}",
                m.dx, m.dy, m.raw_dx, m.raw_dy, m.surface_quality
            );
        }
        InputEvent::MouseSlider(s) if show_mouse => {
            println!(
                "[{prefix}SLIDER] {:?}: delta={:+.1} steps={:+}",
                s.axis, s.delta, s.steps
            );
        }
        InputEvent::ImuUpdated(imu)
            if show_imu && last_imu_print.is_none_or(|t| t.elapsed() >= imu_interval) =>
        {
            *last_imu_print = Some(Instant::now());
            println!(
                "[{prefix}IMU]   dt={}ms rpy=({:+6.1},{:+6.1},{:+6.1})deg acc=({:+.2},{:+.2},{:+.2})g gyro=({:+6.1},{:+6.1},{:+6.1})dps tilt={:?}",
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
        InputEvent::ImuGesture(g) if show_imu => {
            println!("[{prefix}IMU-G] {:?}", g.kind);
        }
        InputEvent::FailsafeReset {
            released_buttons, ..
        } => {
            println!("[{prefix}FAILSAFE] released_buttons={released_buttons:?}");
        }
        _ => {}
    }
}

async fn connect_single_controller(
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

async fn cmd_nfc(opts: NfcOptions) -> Result<(), Joy2Error> {
    let enable_mask = opts
        .enable_features
        .as_deref()
        .map(parse_hex_u8)
        .transpose()
        .map_err(Joy2Error::Transport)?
        .map(FeatureMask::from_bits_retain);
    let send_specs = opts
        .send_cmds
        .iter()
        .map(|s| parse_nfc_cmd_spec(s))
        .collect::<Result<Vec<_>, _>>()
        .map_err(Joy2Error::Transport)?;

    if let Some(dump_path) = opts.parse_dump.as_deref() {
        let raw = fs::read(dump_path).map_err(|e| {
            Joy2Error::Transport(format!("failed to read {}: {e}", dump_path.display()))
        })?;
        let img =
            Ntag215Image::from_bytes(&raw).map_err(|e| Joy2Error::Transport(e.to_string()))?;
        let uid =
            NfcUid::from_slice(&img.uid()).map_err(|e| Joy2Error::Transport(e.to_string()))?;
        println!("\n=== NTAG215 Dump ({}) ===", dump_path.display());
        println!(
            "UID            : {uid} (BCC valid: {})",
            img.verify_uid_bcc()
        );
        if let Some(pwd) = uid.amiibo_write_password() {
            println!("Write Password : {}", hex::encode(pwd));
        }
        println!(
            "CC (Page 3)    : {}",
            hex::encode(img.capability_container())
        );
        if let Some(amiibo) = img.amiibo_model_id() {
            println!(
                "Amiibo Model   : {} (char={:#06x} var={:#04x} type={:#04x} model={:#06x} series={:#04x})",
                amiibo.hex_id(),
                amiibo.character_id(),
                amiibo.variant(),
                amiibo.figure_type(),
                amiibo.model_number(),
                amiibo.series(),
            );
        } else {
            println!("Amiibo Model   : none/blank");
        }
        match img.read_ndef_payload() {
            Ok(Some(ndef_bytes)) => {
                println!("NDEF TLV Bytes : {} bytes", ndef_bytes.len());
                match parse_ndef_message(&ndef_bytes) {
                    Ok(records) => {
                        println!("NDEF Records   : {}", records.len());
                        for (idx, rec) in records.iter().enumerate() {
                            print_ndef_record(idx, rec);
                        }
                    }
                    Err(err) => println!("NDEF Parse Err : {err}"),
                }
            }
            Ok(None) => println!("NDEF TLV Bytes : none"),
            Err(err) => println!("NDEF TLV Err   : {err}"),
        }
        return Ok(());
    }

    let Some(controller) = connect_single_controller(
        opts.id.as_deref(),
        opts.scan_timeout_secs,
        ControllerConfig::default(),
    )
    .await?
    else {
        return Ok(());
    };

    println!(
        "Connected: {} | capabilities: nfc={}",
        controller.kind(),
        controller.capabilities().has_nfc
    );

    let nfc = match controller.nfc() {
        Ok(session) => session,
        Err(err) => {
            let _ = controller.sleep_and_disconnect().await;
            return Err(err);
        }
    };

    let mut events = nfc.subscribe_events();
    if let Some(mask) = enable_mask {
        println!("Activating feature mask {:#04x}...", mask.bits());
        if let Err(err) = controller.set_feature_mask(mask).await {
            let _ = controller.sleep_and_disconnect().await;
            return Err(err);
        }
    }

    println!("Initial NFC processor state: {:?}", nfc.processor_state());
    for (cmd, subcmd, payload) in send_specs {
        println!(
            "Sending 0x91 vendor cmd={cmd:#04x} subcmd={subcmd:#04x} payload={}...",
            if payload.is_empty() {
                "<empty>".to_owned()
            } else {
                hex::encode(&payload)
            }
        );
        match nfc.send_raw_command(cmd, subcmd, &payload).await {
            Ok(resp) => println!("[NFC-RESP] {}", format_vendor_response(&resp)),
            Err(err) => eprintln!("[NFC-ERR]  {err}"),
        }
    }

    println!("Monitoring NFC events... (press Ctrl-C to stop)\n");
    let deadline = opts
        .duration_secs
        .map(|s| tokio::time::Instant::now() + Duration::from_secs(s));
    let mut ctrl_c = std::pin::pin!(tokio::signal::ctrl_c());

    loop {
        tokio::select! {
            _ = &mut ctrl_c => {
                println!("\nCtrl-C received, shutting down...");
                break;
            }
            _ = async {
                if let Some(dl) = deadline {
                    tokio::time::sleep_until(dl).await;
                } else {
                    std::future::pending::<()>().await;
                }
            } => {
                println!("\nDuration elapsed, disconnecting...");
                break;
            }
            ev = events.recv() => {
                match ev {
                    Ok(NfcEvent::ProcessorStateChanged { previous, current }) => {
                        println!("[NFC-STATE] {previous:?} -> {current:?}");
                    }
                    Ok(NfcEvent::TagDetected { uid, amiibo_id }) => {
                        let model = amiibo_id.map_or_else(|| "none".to_owned(), |id| id.hex_id());
                        println!("[NFC-TAG]   uid={uid} amiibo={model}");
                    }
                    Ok(NfcEvent::TagRemoved) => {
                        println!("[NFC-TAG]   removed");
                    }
                    // RawCommandResponse is already printed upon `send_raw_command`.
                    Ok(_) => {}
                    Err(tokio::sync::broadcast::error::RecvError::Lagged(skipped)) => {
                        eprintln!("[NFC-WARN]  dropped {skipped} event(s)");
                    }
                    Err(tokio::sync::broadcast::error::RecvError::Closed) => break,
                }
            }
        }
    }

    controller.sleep_and_disconnect().await?;
    Ok(())
}

fn print_ndef_record(index: usize, rec: &NdefRecord) {
    if let Some((lang, text)) = rec.as_text() {
        println!("  [{index}] Text ({lang}): {text:?}");
    } else if let Some(uri) = rec.as_uri() {
        println!("  [{index}] URI: {uri}");
    } else {
        println!(
            "  [{index}] {:?} type={} payload={}",
            rec.tnf,
            String::from_utf8_lossy(&rec.record_type),
            hex::encode(&rec.payload)
        );
    }
}

async fn cmd_audio(opts: AudioOptions) -> Result<(), Joy2Error> {
    let enable_mask = opts
        .enable_features
        .as_deref()
        .map(parse_hex_u8)
        .transpose()
        .map_err(Joy2Error::Transport)?
        .map(FeatureMask::from_bits_retain);

    let Some(controller) = connect_single_controller(
        opts.id.as_deref(),
        opts.scan_timeout_secs,
        ControllerConfig::default(),
    )
    .await?
    else {
        return Ok(());
    };

    let kind = controller.kind();
    println!("Connected: {kind} (experimental ProCon 2 headset audio probe)");

    let audio = match controller.audio() {
        Ok(session) => session,
        Err(err) => {
            let _ = controller.sleep_and_disconnect().await;
            return Err(err);
        }
    };

    let mut events = audio.subscribe_events();
    if let Err(err) = audio.enable_headset_stream().await {
        let _ = controller.sleep_and_disconnect().await;
        return Err(err);
    }
    if let Some(mask) = enable_mask {
        println!("Activating feature mask {:#04x}...", mask.bits());
        if let Err(err) = controller.set_feature_mask(mask).await {
            let _ = controller.sleep_and_disconnect().await;
            return Err(err);
        }
    }

    if let Some(path) = opts.capture_path.as_deref()
        && path.exists()
    {
        println!("Note: overwriting existing file {}", path.display());
    }
    if let Some(path) = opts.record_opus_path.as_deref()
        && path.exists()
    {
        println!("Note: overwriting existing file {}", path.display());
    }
    let mut writer = match open_capture_writer(opts.capture_path.as_deref()) {
        Ok(w) => w,
        Err(err) => {
            let _ = controller.sleep_and_disconnect().await;
            return Err(err);
        }
    };

    let cfg = audio.config();
    println!(
        "Initial jack={:?} | config: {}Hz ch={} mic={} | subscribed to {INPUT_PROCON2_HEADSET}",
        audio.jack_state(),
        cfg.sample_rate_hz,
        cfg.channels,
        cfg.mic_enabled
    );
    println!("Monitoring ProCon 2 headset audio events... (press Ctrl-C to stop)\n");

    let start = Instant::now();
    let deadline = opts
        .duration_secs
        .map(|s| tokio::time::Instant::now() + Duration::from_secs(s));
    let mut ctrl_c = std::pin::pin!(tokio::signal::ctrl_c());
    let mut frame_count: u64 = 0;
    let mut opus_count: u64 = 0;
    let mut recorded_opus_packets: Vec<Vec<u8>> = Vec::new();

    loop {
        tokio::select! {
            _ = &mut ctrl_c => {
                println!("\nCtrl-C received, shutting down...");
                break;
            }
            _ = async {
                if let Some(dl) = deadline {
                    tokio::time::sleep_until(dl).await;
                } else {
                    std::future::pending::<()>().await;
                }
            } => {
                println!("\nDuration elapsed, disconnecting...");
                break;
            }
            ev = events.recv() => {
                match ev {
                    Ok(AudioEvent::JackStateChanged { previous, current }) => {
                        println!("[AUDIO-JACK] {previous:?} -> {current:?}");
                    }
                    Ok(AudioEvent::MicFrameReceived(frame)) => {
                        frame_count += 1;
                        let non_zero = frame.payload.iter().filter(|&&b| b != 0).count();
                        write_capture_record(
                            writer.as_mut(),
                            start,
                            kind,
                            CaptureDirection::Rx,
                            INPUT_PROCON2_HEADSET,
                            &frame.payload,
                            &format!(
                                "audio_payload cnt={} jack={:?} raw={:#04x} start={} nfc={:#04x} len={}",
                                frame.packet_counter,
                                frame.jack_state,
                                frame.raw_jack_byte,
                                frame.is_frame_start,
                                frame.nfc_state,
                                frame.payload.len()
                            ),
                        )?;
                        if opts.verbose_frames {
                            println!(
                                "[AUDIO-FRAG] #{frame_count} cnt={} jack={:?} raw={:#04x} start={} len={} non_zero={} hex={}",
                                frame.packet_counter,
                                frame.jack_state,
                                frame.raw_jack_byte,
                                frame.is_frame_start,
                                frame.payload.len(),
                                non_zero,
                                hex::encode(&frame.payload),
                            );
                        }
                    }
                    Ok(AudioEvent::OpusPacketReceived(pkt)) => {
                        opus_count += 1;
                        if opts.record_opus_path.is_some()
                            && pkt.jack_state == HeadsetJackState::HeadsetWithMic
                        {
                            recorded_opus_packets.push(pkt.data.clone());
                        }
                        if opts.verbose_frames || !pkt.is_silence || opus_count % 25 == 1 {
                            println!(
                                "[AUDIO-OPUS] #{opus_count} jack={:?} silence={} len={} hex={}",
                                pkt.jack_state,
                                pkt.is_silence,
                                pkt.data.len(),
                                hex::encode(&pkt.data),
                            );
                        }
                    }
                    Ok(_) => {}
                    Err(tokio::sync::broadcast::error::RecvError::Lagged(skipped)) => {
                        eprintln!("[AUDIO-WARN] dropped {skipped} frame(s)");
                    }
                    Err(tokio::sync::broadcast::error::RecvError::Closed) => break,
                }
            }
        }
    }

    if let Some(mut w) = writer {
        w.flush()
            .map_err(|e| Joy2Error::Transport(format!("failed to flush capture file: {e}")))?;
    }
    if let Some(opus_path) = opts.record_opus_path.as_deref() {
        if let Some(parent) = opus_path.parent()
            && !parent.as_os_str().is_empty()
        {
            fs::create_dir_all(parent).map_err(|e| {
                Joy2Error::Transport(format!("failed to create {}: {e}", parent.display()))
            })?;
        }
        let packet_refs: Vec<&[u8]> = recorded_opus_packets.iter().map(Vec::as_slice).collect();
        let ogg = encode_ogg_opus_mono_48khz(&packet_refs);
        fs::write(opus_path, &ogg).map_err(|e| {
            Joy2Error::Transport(format!("failed to write {}: {e}", opus_path.display()))
        })?;
        let secs = recorded_opus_packets.len() as f64 * 0.02;
        println!(
            "Saved {} Opus mic packet(s) ({secs:.2}s @ 48kHz mono, {} bytes) to {}",
            recorded_opus_packets.len(),
            ogg.len(),
            opus_path.display()
        );
    }
    println!("Captured {frame_count} raw fragment(s), {opus_count} assembled Opus packet(s).");
    controller.sleep_and_disconnect().await?;
    Ok(())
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

fn write_tx_record(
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

fn write_capture_record(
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

fn open_capture_writer(
    path: Option<&std::path::Path>,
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

fn id_query_matches(dev: &DiscoveredDevice, query: Option<&str>) -> bool {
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

fn format_advertisement_mode(dev: &DiscoveredDevice) -> String {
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

async fn resolve_host_mac(override_mac: Option<&str>) -> Result<BtAddress, Joy2Error> {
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

fn print_bond_result(label: &str, res: &BondResult) {
    let ctrl_str = res
        .controller_address
        .map_or_else(|| "unknown".to_owned(), |a| a.to_string());
    println!(
        "Bonded {label} to host {} (controller MAC: {ctrl_str}).",
        res.host_address
    );
}

async fn bond_single_if_needed(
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

async fn cmd_bond(
    id: Option<String>,
    pair: bool,
    host_mac: Option<String>,
    scan_timeout_secs: u64,
) -> Result<(), Joy2Error> {
    let host = resolve_host_mac(host_mac.as_deref()).await?;
    println!("Target host Bluetooth MAC: {host}");
    println!(
        "Note: Switch 2 controllers remember 1 primary host at a time. Bonding replaces your Switch 2 console pairing until re-synced to the console."
    );

    let manager = Joy2Manager::new().await?;
    if pair {
        println!("Hold SYNC on Joy-Con 2 (L) and (R) (scanning up to {scan_timeout_secs}s)...");
        let (paired, _) = PairedJoyCon2::scan_and_connect_filtered(
            &manager,
            id.as_deref(),
            None,
            Duration::from_secs(scan_timeout_secs),
            ControllerConfig::default(),
            PairedConfig::default(),
        )
        .await?;
        let (res_l, res_r) = paired.bond_to_host(host).await?;
        print_bond_result("Joy-Con 2 (L)", &res_l);
        print_bond_result("Joy-Con 2 (R)", &res_r);
        let _ = paired.set_player_leds(PlayerLedMask::LED_1.bits()).await;
        let _ = paired
            .play_haptic_pattern(HapticPattern::Single(HapticPreset::Connect))
            .await;
        tokio::time::sleep(Duration::from_millis(200)).await;
        paired.sleep_and_disconnect().await?;
    } else {
        println!("Hold SYNC on your Switch 2 controller (scanning up to {scan_timeout_secs}s)...");
        let filter = ScanFilter::new().with_include_all_ble(id.is_some());
        let requested = id.clone();
        let (target, controller, _) = manager
            .connect_first_matching(
                filter,
                Duration::from_secs(scan_timeout_secs),
                move |d| id_query_matches(d, requested.as_deref()),
                ControllerConfig::default(),
            )
            .await?;
        println!(
            "Connected to {} [{}] (adv={}). Writing 0x15 host bond...",
            target.id,
            target.kind,
            format_advertisement_mode(&target)
        );
        let res = controller.bond_to_host(host).await?;
        print_bond_result(&controller.kind().to_string(), &res);
        let _ = controller.set_player_led_mask(PlayerLedMask::LED_1).await;
        let _ = controller.play_haptic(HapticPreset::Connect).await;
        tokio::time::sleep(Duration::from_millis(200)).await;
        controller.sleep_and_disconnect().await?;
    }

    println!(
        "\nDone! Controller placed into standby. Next time, press ANY button (no SYNC needed) while scanning to reconnect!"
    );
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

fn format_vendor_response(frame: &VendorResponseFrame) -> String {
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

fn parse_hex_bytes(raw: &str) -> Result<Vec<u8>, String> {
    let clean: String = strip_hex_prefix(raw)
        .chars()
        .filter(|c| !c.is_ascii_whitespace() && *c != '_')
        .collect();
    if clean.is_empty() {
        return Err(format!("empty hex payload `{raw}`"));
    }
    hex::decode(&clean).map_err(|e| format!("invalid hex payload `{raw}`: {e}"))
}

fn parse_nfc_cmd_spec(raw: &str) -> Result<(u8, u8, Vec<u8>), String> {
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
