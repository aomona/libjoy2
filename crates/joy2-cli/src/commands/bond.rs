use crate::util::{
    format_advertisement_mode, id_query_matches, print_bond_result, resolve_host_mac,
};
use libjoy2::{
    ControllerConfig, HapticPattern, HapticPreset, Joy2Error, Joy2Manager, PairedConfig,
    PairedJoyCon2, PlayerLedMask, ScanFilter,
};
use std::time::Duration;

pub(crate) async fn cmd_bond(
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
