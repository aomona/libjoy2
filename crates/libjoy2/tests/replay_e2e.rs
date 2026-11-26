use joy2_protocol::uuid::INPUT_JOYCON2_L;
use joy2_protocol::{CaptureDirection, CaptureRecord};
use libjoy2::transport::mock::ReplayTransport;
use libjoy2::{
    Button, ButtonGestureKind, Buttons, ChordMode, ChordRule, ConnectionState, ControllerConfig,
    ControllerEvent, DeviceKind, Direction8, InputEvent, Joy2Manager, Orientation, StickSide,
};
use std::time::Duration;

#[tokio::test]
async fn replays_procon2_fixture_with_chords_and_two_sticks() {
    let jsonl = include_str!("../../../fixtures/procon2_sample.jsonl");
    let transport = ReplayTransport::from_jsonl("procon2-e2e", jsonl).unwrap();
    let manager = Joy2Manager::with_transport(transport).with_min_connect_cooldown(Duration::ZERO);

    let devices = manager.scan(Duration::from_secs(1)).await.unwrap();
    assert_eq!(devices[0].kind, DeviceKind::ProController2);

    let config = ControllerConfig::default().with_orientation(Orientation::Vertical);
    let (controller, mut rx) = manager
        .connect_with_events(&devices[0].id, config)
        .await
        .unwrap();

    let mut seen_buttons = Buttons::empty();
    let mut left_dirs = Vec::new();
    let mut right_dirs = Vec::new();
    let mut saw_dial = false;

    loop {
        match rx.recv().await {
            Ok(ControllerEvent::Input(InputEvent::ButtonGesture(g)))
                if g.gesture == ButtonGestureKind::Pressed =>
            {
                seen_buttons |= g.button.as_flag();
            }
            Ok(ControllerEvent::Input(InputEvent::StickDirection8Changed {
                side: StickSide::Left,
                current,
                ..
            })) => {
                left_dirs.push(current);
            }
            Ok(ControllerEvent::Input(InputEvent::StickDirection8Changed {
                side: StickSide::Right,
                current,
                ..
            })) => {
                right_dirs.push(current);
            }
            Ok(ControllerEvent::Input(InputEvent::StickDial { .. })) => {
                saw_dial = true;
            }
            Ok(ControllerEvent::ConnectionStateChanged {
                to: ConnectionState::Disconnected,
                ..
            }) => break,
            Ok(_) => {}
            Err(tokio::sync::broadcast::error::RecvError::Lagged(n)) => {
                panic!("event receiver lagged by {n} events");
            }
            Err(tokio::sync::broadcast::error::RecvError::Closed) => break,
        }
    }

    assert!(seen_buttons.contains(Buttons::GL | Buttons::GR | Buttons::A | Buttons::ZL));
    assert!(!left_dirs.is_empty());
    assert!(!right_dirs.is_empty());
    assert!(saw_dial);
    assert_eq!(controller.kind(), DeviceKind::ProController2);
}

#[tokio::test]
async fn mid_press_disconnect_emits_failsafe_release_and_resets_snapshot() {
    let mut pressed = [0u8; 63];
    pressed[0] = 1;
    pressed[1] = 0x0c;
    pressed[2] = 0x28; // ZL + DpadUp
    pressed[5..8].copy_from_slice(&[0x00, 0x08, 0xd0]); // stick up

    let records = vec![CaptureRecord::new(
        1_000,
        DeviceKind::JoyCon2Left,
        CaptureDirection::Rx,
        INPUT_JOYCON2_L,
        &pressed,
        Some("held during drop".into()),
    )];

    let transport = ReplayTransport::from_records("jc2l-drop", records);
    let manager = Joy2Manager::with_transport(transport).with_min_connect_cooldown(Duration::ZERO);
    let devices = manager.scan(Duration::from_secs(1)).await.unwrap();

    let cfg = ControllerConfig::default().with_chord_rule(ChordRule {
        id: 7,
        modifiers: Buttons::ZL,
        trigger: Button::DpadUp,
        mode: ChordMode::DelayedOnRelease,
    });
    let (controller, mut rx) = manager.connect_with_events(&devices[0].id, cfg).await.unwrap();

    let mut saw_failsafe = false;
    let mut released_zl = false;
    loop {
        match rx.recv().await {
            Ok(ControllerEvent::Input(InputEvent::ButtonGesture(g)))
                if g.button == Button::ZL && g.gesture == ButtonGestureKind::Released =>
            {
                released_zl = true;
            }
            Ok(ControllerEvent::Input(InputEvent::FailsafeReset {
                released_buttons, ..
            })) => {
                assert_eq!(released_buttons, Buttons::ZL | Buttons::DPAD_UP);
                saw_failsafe = true;
            }
            Ok(ControllerEvent::ConnectionStateChanged {
                to: ConnectionState::Disconnected,
                ..
            }) => break,
            Ok(_) => {}
            Err(tokio::sync::broadcast::error::RecvError::Lagged(n)) => {
                panic!("event receiver lagged by {n} events");
            }
            Err(tokio::sync::broadcast::error::RecvError::Closed) => break,
        }
    }

    assert!(released_zl);
    assert!(saw_failsafe);
    let snap = controller.snapshot();
    assert_eq!(snap.input.buttons, Buttons::empty());
    assert_eq!(snap.input.left_dir8, Some(Direction8::Neutral));
}
