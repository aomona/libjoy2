use crate::util::id_query_matches;
use libjoy2::{ControllerConfig, Joy2Error, Joy2Manager, ScanFilter};
use std::fs;
use std::path::PathBuf;
use std::time::Duration;

pub(crate) async fn cmd_info(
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
