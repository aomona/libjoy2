//! Offline replay example demonstrating modifiers, chords, and disconnect failsafe without BLE hardware.
//!
//! Run with: `cargo run -p libjoy2 --no-default-features --features mock --example offline_replay`

use libjoy2::joy2_protocol::uuid::INPUT_JOYCON2_L;
use libjoy2::joy2_protocol::{CaptureDirection, CaptureRecord};
use libjoy2::transport::mock::ReplayTransport;
use libjoy2::{
    Button, Buttons, ChordMode, ChordRule, ConnectionState, ControllerConfig, ControllerEvent,
    DeviceKind, InputEvent, Joy2Error, Joy2Manager,
};
use std::time::Duration;

fn synthetic_jc2l_packet(cnt: u8, buttons_left_byte: u8) -> Vec<u8> {
    let mut pkt = vec![0u8; 63];
    pkt[0] = cnt;
    pkt[1] = 0x0C; // battery level 3/9
    pkt[2] = buttons_left_byte;
    pkt[4] = 0x07;
    // Center neutral left stick (2048, 2048) packed as 12-bit little-endian pair
    pkt[5..8].copy_from_slice(&[0x00, 0x08, 0x80]);
    pkt
}

#[tokio::main]
async fn main() -> Result<(), Joy2Error> {
    // Byte 0x02 bits on Joy-Con 2 (L): 0x20 = ZL, 0x08 = DpadUp.
    let records = vec![
        CaptureRecord::new(
            1_000,
            DeviceKind::JoyCon2Left,
            CaptureDirection::Rx,
            INPUT_JOYCON2_L,
            &synthetic_jc2l_packet(1, 0x00),
            Some("idle".to_owned()),
        ),
        CaptureRecord::new(
            20_000,
            DeviceKind::JoyCon2Left,
            CaptureDirection::Rx,
            INPUT_JOYCON2_L,
            &synthetic_jc2l_packet(2, 0x20),
            Some("hold ZL".to_owned()),
        ),
        CaptureRecord::new(
            40_000,
            DeviceKind::JoyCon2Left,
            CaptureDirection::Rx,
            INPUT_JOYCON2_L,
            &synthetic_jc2l_packet(3, 0x28),
            Some("press ZL + DpadUp before unexpected disconnect".to_owned()),
        ),
    ];

    let transport = ReplayTransport::from_records("offline-jc2l", records);
    let manager = Joy2Manager::with_transport(transport);
    let devices = manager.scan(Duration::from_secs(1)).await?;

    let config = ControllerConfig::default().with_chord_rule(ChordRule {
        id: 1,
        modifiers: Buttons::ZL,
        trigger: Button::DpadUp,
        mode: ChordMode::DelayedOnRelease,
    });

    let (controller, mut events) = manager.connect_with_events(&devices[0].id, config).await?;
    println!("Replaying trace for {}...", controller.kind());

    loop {
        match events.recv().await {
            Ok(ControllerEvent::Input(ev)) => match ev {
                InputEvent::ButtonGesture(g) => {
                    println!("[BTN]   {:?} -> {:?}", g.button, g.gesture);
                }
                InputEvent::ChordTriggered(c) => {
                    println!(
                        "[CHORD] rule#{} {:?} + {:?}",
                        c.rule_id, c.modifiers, c.trigger
                    );
                }
                InputEvent::FailsafeReset {
                    released_buttons, ..
                } => {
                    println!("[SAFE]  auto-released on disconnect: {released_buttons:?}");
                }
                _ => {}
            },
            Ok(ControllerEvent::ConnectionStateChanged { from, to }) => {
                println!("[CONN]  {from:?} -> {to:?}");
                if to == ConnectionState::Disconnected {
                    break;
                }
            }
            Ok(_) => {}
            Err(tokio::sync::broadcast::error::RecvError::Closed) => break,
            Err(tokio::sync::broadcast::error::RecvError::Lagged(n)) => {
                eprintln!("Skipped {n} lagged event(s)");
            }
        }
    }

    Ok(())
}
