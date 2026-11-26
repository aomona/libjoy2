use joy2_protocol::MotionBlockRaw;
use joy2_protocol::uuid::{COMMAND_WRITE, INPUT_JOYCON2_L, INPUT_JOYCON2_R};
use joy2_protocol::{CaptureDirection, CaptureRecord};
use libjoy2::transport::mock::ReplayTransport;
use libjoy2::{
    Button, ButtonGestureKind, Buttons, ChordMode, ChordRule, ConnectionState, ControllerConfig,
    ControllerEvent, DeviceKind, Direction8, FeatureMask, InputEvent, Joy2Manager, MouseAxisLock,
    MouseConfig, MouseSliderAxis, Orientation, StickSide,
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

#[tokio::test]
async fn replays_procon2_sensors_fixture_with_feature_enable_and_imu() {
    let jsonl = include_str!("../../../fixtures/procon2_sensors_sample.jsonl");
    let transport = ReplayTransport::from_jsonl("procon2-sensors-e2e", jsonl).unwrap();
    let manager =
        Joy2Manager::with_transport(transport.clone()).with_min_connect_cooldown(Duration::ZERO);

    let devices = manager.scan(Duration::from_secs(1)).await.unwrap();
    assert_eq!(devices[0].kind, DeviceKind::ProController2);

    let config = ControllerConfig::default()
        .with_all_sensors()
        .with_feature_activation_delay(Duration::ZERO);
    let (controller, mut rx) = manager
        .connect_with_events(&devices[0].id, config)
        .await
        .unwrap();

    let writes = transport.recorded_writes();
    assert_eq!(writes.len(), 2);
    assert_eq!(writes[0].characteristic, COMMAND_WRITE);
    assert_eq!(
        writes[0].data,
        joy2_protocol::build_set_feature_mask(FeatureMask::ALL)
    );
    assert_eq!(writes[1].characteristic, COMMAND_WRITE);
    assert_eq!(
        writes[1].data,
        joy2_protocol::build_activate_features(FeatureMask::ALL)
    );

    let mut imu_count = 0usize;
    let mut saw_normal_dt = false;
    let mut saw_dropped_dt = false;
    let mut last_snapshot_imu_seen = false;

    loop {
        match rx.recv().await {
            Ok(ControllerEvent::Input(InputEvent::ImuUpdated(imu))) => {
                imu_count += 1;
                last_snapshot_imu_seen = true;
                if (28..=30).contains(&imu.delta_ms) {
                    saw_normal_dt = true;
                }
                if (57..=58).contains(&imu.delta_ms) {
                    saw_dropped_dt = true;
                }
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

    assert!(imu_count >= 35);
    assert!(saw_normal_dt);
    assert!(saw_dropped_dt);
    assert!(last_snapshot_imu_seen);
    assert_eq!(
        controller.snapshot().connection_state,
        ConnectionState::Disconnected
    );
}

fn decode_hex(s: &str) -> Vec<u8> {
    assert_eq!(s.len() % 2, 0);
    s.as_bytes()
        .chunks_exact(2)
        .map(|pair| {
            let text = std::str::from_utf8(pair).unwrap();
            u8::from_str_radix(text, 16).unwrap()
        })
        .collect()
}

#[tokio::test]
async fn joycon2_mouse_slider_and_disconnect_surface_failsafe() {
    let jc2r_blocks = [
        "5cd4010f63852e2aa04568d1ec297411170eb680667fe53f50701117875860a5bff09f4da822861c",
        "78c4010f83b3302690c5c4ceac253811548e74c099bfa9bf48401133272c60ee3fc8bf43a022f61c",
    ];
    let deltas = [(20i16, 2i16), (20i16, 2i16)];

    let mut records = Vec::new();
    for (idx, (motion_hex, (dx, dy))) in jc2r_blocks.iter().zip(deltas.iter()).enumerate() {
        let block = decode_hex(motion_hex);
        let mut pkt = [0u8; 63];
        pkt[0] = (idx + 1) as u8;
        pkt[1] = 0x0c;
        pkt[5..8].copy_from_slice(&[0x00, 0x08, 0x80]);
        pkt[8] = 0x38;
        pkt[0x09..0x0B].copy_from_slice(&dx.to_le_bytes());
        pkt[0x0B..0x0D].copy_from_slice(&dy.to_le_bytes());
        pkt[0x0D] = 0x10; // on surface (< 0x60)
        pkt[0x0E] = 0x00; // NFC status
        pkt[0x0F] = MotionBlockRaw::parse(&block).map_or(0, |_| 0x28);
        pkt[0x10..0x38].copy_from_slice(&block);

        records.push(CaptureRecord::new(
            ((idx + 1) * 29_000) as u64,
            DeviceKind::JoyCon2Right,
            CaptureDirection::Rx,
            INPUT_JOYCON2_R,
            &pkt,
            None,
        ));
    }

    let transport = ReplayTransport::from_records("jc2r-mouse-e2e", records);
    let manager = Joy2Manager::with_transport(transport).with_min_connect_cooldown(Duration::ZERO);
    let devices = manager.scan(Duration::from_secs(1)).await.unwrap();

    let cfg = ControllerConfig::default().with_mouse_config(MouseConfig {
        axis_lock: MouseAxisLock::AutoDominant,
        auto_lock_threshold: 10.0,
        enable_slider: true,
        slider_step_units: 25.0,
        ..Default::default()
    });
    let (controller, mut rx) = manager.connect_with_events(&devices[0].id, cfg).await.unwrap();

    let mut surface_events = Vec::new();
    let mut mouse_moves = 0usize;
    let mut slider_steps = 0i32;
    let mut imu_updates = 0usize;

    loop {
        match rx.recv().await {
            Ok(ControllerEvent::Input(InputEvent::MouseSurfaceChanged { on_surface, .. })) => {
                surface_events.push(on_surface);
            }
            Ok(ControllerEvent::Input(InputEvent::MouseMoved(_))) => {
                mouse_moves += 1;
            }
            Ok(ControllerEvent::Input(InputEvent::MouseSlider(s))) => {
                assert_eq!(s.axis, MouseSliderAxis::Horizontal);
                slider_steps += s.steps;
            }
            Ok(ControllerEvent::Input(InputEvent::ImuUpdated(_))) => {
                imu_updates += 1;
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

    // Entered surface contact on packet 1, forced false before Disconnected on abrupt drop.
    assert_eq!(surface_events, vec![true, false]);
    assert_eq!(mouse_moves, 2);
    assert_eq!(slider_steps, 1);
    assert_eq!(imu_updates, 2);
    assert!(!controller.snapshot().input.mouse.unwrap().on_surface);
    assert!(controller.snapshot().input.imu.is_none());
}

#[tokio::test]
async fn replays_real_jc2l_and_jc2r_mouse_fixtures_end_to_end() {
    let cases = [
        (
            "jc2l-mouse-e2e",
            DeviceKind::JoyCon2Left,
            include_str!("../../../fixtures/jc2l_mouse_sample.jsonl"),
        ),
        (
            "jc2r-mouse-e2e",
            DeviceKind::JoyCon2Right,
            include_str!("../../../fixtures/jc2r_mouse_sample.jsonl"),
        ),
    ];

    for (id, expected_kind, jsonl) in cases {
        let transport = ReplayTransport::from_jsonl(id, jsonl).unwrap();
        let manager = Joy2Manager::with_transport(transport.clone())
            .with_min_connect_cooldown(Duration::ZERO);
        let devices = manager.scan(Duration::from_secs(1)).await.unwrap();
        assert_eq!(devices[0].kind, expected_kind);

        let config = ControllerConfig::default()
            .with_all_sensors()
            .with_feature_activation_delay(Duration::ZERO)
            .with_mouse_config(MouseConfig {
                axis_lock: MouseAxisLock::AutoDominant,
                enable_slider: true,
                slider_step_units: 40.0,
                ..Default::default()
            });

        let (_controller, mut rx) = manager
            .connect_with_events(&devices[0].id, config)
            .await
            .unwrap();

        let writes = transport.recorded_writes();
        assert_eq!(writes.len(), 2, "{id}: expected 2 feature activation writes");
        assert_eq!(writes[0].characteristic, COMMAND_WRITE);
        assert_eq!(writes[1].characteristic, COMMAND_WRITE);

        let mut saw_surface_true = false;
        let mut saw_surface_false = false;
        let mut saw_mouse_move = false;
        let mut saw_slider_step = false;
        let mut imu_count = 0usize;
        let mut saw_normal_dt = false;
        let mut saw_dropped_dt = false;

        loop {
            match rx.recv().await {
                Ok(ControllerEvent::Input(InputEvent::MouseSurfaceChanged {
                    on_surface: true,
                    ..
                })) => saw_surface_true = true,
                Ok(ControllerEvent::Input(InputEvent::MouseSurfaceChanged {
                    on_surface: false,
                    ..
                })) => saw_surface_false = true,
                Ok(ControllerEvent::Input(InputEvent::MouseMoved(ev))) => {
                    if ev.dx != 0.0 || ev.dy != 0.0 {
                        saw_mouse_move = true;
                    }
                }
                Ok(ControllerEvent::Input(InputEvent::MouseSlider(s))) => {
                    if s.steps != 0 {
                        saw_slider_step = true;
                    }
                }
                Ok(ControllerEvent::Input(InputEvent::ImuUpdated(imu))) => {
                    imu_count += 1;
                    if (28..=30).contains(&imu.delta_ms) {
                        saw_normal_dt = true;
                    }
                    if (57..=58).contains(&imu.delta_ms) {
                        saw_dropped_dt = true;
                    }
                }
                Ok(ControllerEvent::ConnectionStateChanged {
                    to: ConnectionState::Disconnected,
                    ..
                }) => break,
                Ok(_) => {}
                Err(tokio::sync::broadcast::error::RecvError::Lagged(n)) => {
                    panic!("{id}: event receiver lagged by {n} events");
                }
                Err(tokio::sync::broadcast::error::RecvError::Closed) => break,
            }
        }

        assert!(saw_surface_true, "{id}: expected surface touchdown");
        assert!(saw_surface_false, "{id}: expected surface lift-off");
        assert!(saw_mouse_move, "{id}: expected mouse movement");
        assert!(saw_slider_step, "{id}: expected non-zero slider step");
        assert!(imu_count >= 30, "{id}: imu_count={imu_count}");
        assert!(saw_normal_dt, "{id}: expected normal 28-30ms delta");
        assert!(saw_dropped_dt, "{id}: expected dropped 57-58ms delta");
    }
}
