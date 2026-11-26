//! Virtual dual Joy-Con 2 (L + R) pair example over BLE.
//!
//! Scans for one Joy-Con 2 (L) and one Joy-Con 2 (R), merges both halves into a unified
//! Pro-style virtual controller with cross-half chords (`ZL + X`), sets LEDs, and puts both
//! halves to sleep cleanly on Ctrl-C.
//!
//! Run with: `cargo run -p libjoy2 --example paired_joycon`

use libjoy2::{
    Button, Buttons, ChordMode, ChordRule, ControllerConfig, DeviceKind, InputEvent, Joy2Error,
    Joy2Manager, PairConnectionState, PairedConfig, PairedEvent, PairedJoyCon2, PlayerLedMask,
};
use std::time::Duration;

#[tokio::main]
async fn main() -> Result<(), Joy2Error> {
    let manager = Joy2Manager::new().await?;
    println!("Put both Joy-Con 2 (L) and (R) into SYNC mode...");
    let devices = manager.scan(Duration::from_secs(6)).await?;

    let Some(left_dev) = devices.iter().find(|d| d.kind == DeviceKind::JoyCon2Left) else {
        println!("Joy-Con 2 (L) not found.");
        return Ok(());
    };
    let Some(right_dev) = devices.iter().find(|d| d.kind == DeviceKind::JoyCon2Right) else {
        println!("Joy-Con 2 (R) not found.");
        return Ok(());
    };

    let pair_cfg = PairedConfig::default().with_chord_rule(ChordRule {
        id: 1,
        modifiers: Buttons::ZL,
        trigger: Button::X,
        mode: ChordMode::DelayedOnRelease,
    });

    let (pair, mut events) = PairedJoyCon2::connect(
        &manager,
        &left_dev.id,
        &right_dev.id,
        ControllerConfig::default(),
        pair_cfg,
    )
    .await?;

    let _ = pair.apply_factory_stick_calibrations().await;
    pair.set_player_leds(PlayerLedMask::LED_1.bits()).await?;
    println!("Paired! Try pressing ZL + X across halves (Ctrl-C to exit)...");

    loop {
        tokio::select! {
            _ = tokio::signal::ctrl_c() => {
                println!("\nPutting both halves to sleep...");
                break;
            }
            res = events.recv() => {
                match res {
                    Ok(PairedEvent::ConnectionStateChanged { to, .. }) => {
                        println!("[PAIR]   state={to:?}");
                        if to == PairConnectionState::Disconnected {
                            break;
                        }
                    }
                    Ok(PairedEvent::Input(ev)) => match ev {
                        InputEvent::ButtonGesture(g) => {
                            println!("[BTN]    {:?} -> {:?}", g.button, g.gesture);
                        }
                        InputEvent::ChordTriggered(c) => {
                            println!("[CHORD]  cross-half rule#{} {:?} + {:?}", c.rule_id, c.modifiers, c.trigger);
                        }
                        _ => {}
                    },
                    Ok(PairedEvent::HalfFailsafeReset { side, released_buttons, .. }) => {
                        println!("[SAFE]   {side:?} released_buttons={released_buttons:?}");
                    }
                    Ok(_) => {}
                    Err(tokio::sync::broadcast::error::RecvError::Lagged(n)) => {
                        eprintln!("Warning: dropped {n} lagged event(s)");
                    }
                    Err(tokio::sync::broadcast::error::RecvError::Closed) => break,
                }
            }
        }
    }

    pair.sleep_and_disconnect().await
}
