mod commands;
mod util;

use clap::{Parser, Subcommand, ValueEnum};
use commands::accessories::{AudioOptions, NfcOptions, cmd_audio, cmd_nfc};
use commands::bond::cmd_bond;
use commands::info::cmd_info;
use commands::monitor::{MonitorOptions, PairOptions, cmd_monitor, cmd_pair};
use commands::scan_probe::{ProbeOptions, cmd_probe, cmd_scan};
use libjoy2::{Joy2Error, Orientation};
use std::path::PathBuf;
use tracing_subscriber::EnvFilter;
use util::print_error_hints;
use uuid::Uuid;

#[derive(Debug, Parser)]
#[command(
    name = "joy2-cli",
    version,
    about = "Nintendo Switch 2 Joy-Con 2 (JoyCon2) & Pro Controller 2 BLE probe & diagnostic CLI"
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
