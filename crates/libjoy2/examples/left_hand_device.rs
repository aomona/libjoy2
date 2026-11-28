//! Left-hand drawing tool example using Joy-Con 2 (L/R) or Pro Controller 2 over BLE.
//!
//! Demonstrates modifier chords, stick dial rotation, 1D optical mouse sliders,
//! factory stick calibration, LED/haptic feedback, and disconnect failsafe handling.
//!
//! Run with: `cargo run -p libjoy2 --example left_hand_device`

use libjoy2::{
    Button, Buttons, ChordMode, ChordRule, ConnectionState, ControllerConfig, ControllerEvent,
    HapticPattern, InputEvent, Joy2Error, Joy2Manager, MouseAxisLock, MouseConfig, Orientation,
    PlayerLedMask,
};
use std::time::Duration;

#[tokio::main]
async fn main() -> Result<(), Joy2Error> {
    let manager = Joy2Manager::new().await?;
    println!("Hold the SYNC button on a Switch 2 controller (do NOT pre-pair in OS settings)...");
    println!("Connecting immediately upon detection (up to 10s)...");

    let config = ControllerConfig::default()
        .with_orientation(Orientation::Vertical)
        .with_all_sensors()
        // Set player LED 1 and refresh periodically so idle controllers do not enter sleep.
        .with_keepalive(PlayerLedMask::LED_1, Duration::from_secs(30))
        .with_mouse_config(MouseConfig {
            enable_slider: true,
            axis_lock: MouseAxisLock::AutoDominant,
            slider_step_units: 24.0,
            ..MouseConfig::default()
        })
        .with_chord_rule(ChordRule {
            id: 1,
            modifiers: Buttons::ZL,
            trigger: Button::DpadUp,
            mode: ChordMode::DelayedOnRelease,
        })
        .with_chord_rule(ChordRule {
            id: 2,
            modifiers: Buttons::SL,
            trigger: Button::L,
            mode: ChordMode::DelayedOnRelease,
        });

    let (target, controller, mut events) = manager
        .connect_first(
            libjoy2::ScanFilter::default(),
            Duration::from_secs(10),
            config,
        )
        .await?;
    println!(
        "Connected immediately to {} ({}, mouse={}, imu={})",
        target.id,
        controller.kind(),
        controller.capabilities().has_mouse_sensor,
        controller.capabilities().has_imu,
    );

    if let Err(err) = controller.apply_factory_stick_calibration().await {
        eprintln!("Warning: could not apply SPI factory stick calibration: {err}");
    }
    controller
        .play_haptic_pattern(HapticPattern::double_tap())
        .await?;

    println!("Listening for gestures, chords, dials, and 1D sliders (Ctrl-C to sleep & exit)...");
    loop {
        tokio::select! {
            _ = tokio::signal::ctrl_c() => {
                println!("\nShutting down cleanly...");
                break;
            }
            res = events.recv() => {
                match res {
                    Ok(ControllerEvent::Input(ev)) => match ev {
                        InputEvent::ButtonGesture(g) => {
                            println!("[BTN]    {:?} -> {:?}", g.button, g.gesture);
                        }
                        InputEvent::ChordTriggered(c) => {
                            println!("[CHORD]  rule#{} {:?} + {:?}", c.rule_id, c.modifiers, c.trigger);
                        }
                        InputEvent::StickDial { event, .. } if event.notch_steps != 0 => {
                            println!("[DIAL]   {:?}: steps={:+}", event.stick, event.notch_steps);
                        }
                        InputEvent::MouseSlider(s) if s.steps != 0 => {
                            println!("[SLIDER] {:?}: steps={:+} (delta={:+.1})", s.axis, s.steps, s.delta);
                        }
                        InputEvent::ImuGesture(g) => {
                            println!("[IMU]    {:?}", g.kind);
                        }
                        InputEvent::FailsafeReset { released_buttons, .. } => {
                            println!("[SAFE]   released_buttons={released_buttons:?}");
                        }
                        _ => {}
                    },
                    Ok(ControllerEvent::ConnectionStateChanged { from, to }) => {
                        println!("[CONN]   {from:?} -> {to:?}");
                        if to == ConnectionState::Disconnected {
                            break;
                        }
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

    controller.sleep_and_disconnect().await
}
