use joy2_protocol::MotionBlockRaw;
use joy2_protocol::uuid::{COMMAND_WRITE, INPUT_JOYCON2_L, INPUT_JOYCON2_R, OUTPUT_JOYCON2_L};
use joy2_protocol::{
    CaptureDirection, CaptureRecord, SPI_ADDR_FACTORY_DEVICE_INFO, SPI_ADDR_PRIMARY_STICK_CAL,
};
use libjoy2::transport::mock::ReplayTransport;
use libjoy2::{
    Button, ButtonGestureKind, Buttons, ChordMode, ChordRule, ConnectionState, ControllerConfig,
    ControllerEvent, ControllerProfile, DeviceKind, Direction8, FeatureMask, HapticPattern,
    HapticPreset, HapticSafetyConfig, InputEvent, InputPipelineConfig, Joy2Manager, MouseAxisLock,
    MouseConfig, MouseSliderAxis, Orientation, PlayerLedMask, PlayerLedPattern, StickCalibration,
    StickSide,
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
    let (controller, mut rx) = manager
        .connect_with_events(&devices[0].id, cfg)
        .await
        .unwrap();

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
        .as_chunks::<2>()
        .0
        .iter()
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
    let (controller, mut rx) = manager
        .connect_with_events(&devices[0].id, cfg)
        .await
        .unwrap();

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
        assert_eq!(
            writes.len(),
            2,
            "{id}: expected 2 feature activation writes"
        );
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

#[tokio::test]
async fn reads_spi_flash_factory_info_and_applies_stick_calibration() {
    let mut idle_jc2l = [0u8; 63];
    idle_jc2l[0] = 5;
    idle_jc2l[1] = 0x0c;
    // Matches live idle reading (1957, 2136) near factory center (1958, 2127).
    idle_jc2l[5..8].copy_from_slice(&[0xa5, 0x87, 0x85]);

    let records = vec![CaptureRecord::new(
        1_000,
        DeviceKind::JoyCon2Left,
        CaptureDirection::Rx,
        INPUT_JOYCON2_L,
        &idle_jc2l,
        None,
    )];

    // Anonymized JC2(L) 0x13000 block (serial = HBW00000000001) + real stick cal a6f784fef44b88044c.
    let info_page =
        decode_hex("0100484257303030303030303030303100007e056720010802323232aaaaaa9be1e6323232");
    let stick_cal_page = decode_hex("a6f784fef44b88044c");

    let transport = ReplayTransport::from_records("jc2l-spi-e2e", records).with_spi_flash_pages([
        (SPI_ADDR_FACTORY_DEVICE_INFO, info_page),
        (SPI_ADDR_PRIMARY_STICK_CAL, stick_cal_page),
    ]);
    let manager =
        Joy2Manager::with_transport(transport.clone()).with_min_connect_cooldown(Duration::ZERO);
    let devices = manager.scan(Duration::from_secs(1)).await.unwrap();
    let controller = manager
        .connect(&devices[0].id, ControllerConfig::default())
        .await
        .unwrap();

    let info = controller.read_factory_info().await.unwrap();
    assert_eq!(info.serial_number, "HBW00000000001");
    assert_eq!(info.vendor_id, 0x057E);
    assert_eq!(info.product_id, 0x2067);
    assert_eq!(info.body_color.unwrap().to_string(), "#323232");
    assert_eq!(info.button_color.unwrap().to_string(), "#AAAAAA");
    assert_eq!(info.accent_color.unwrap().to_string(), "#9BE1E6");

    let applied = controller.apply_factory_stick_calibration().await.unwrap();
    assert_eq!(
        applied.left,
        Some(StickCalibration {
            center_x: 1958,
            center_y: 2127,
            min_x: 798,
            max_x: 3236,
            min_y: 911,
            max_y: 3342,
        })
    );
    assert_eq!(applied.right, None);

    // Send a 17-byte output report to verify Joy-Con 2 (L) Output UUID routing.
    controller.send_output_report(vec![0x00; 17]).await.unwrap();
    let writes = transport.recorded_writes();
    assert_eq!(writes.last().unwrap().characteristic, OUTPUT_JOYCON2_L);

    controller.disconnect().await.unwrap();
}

#[tokio::test]
async fn haptic_pattern_led_blink_profile_and_sleep_disconnect_work_end_to_end() {
    let mut idle_jc2l = [0u8; 63];
    idle_jc2l[0] = 5;
    idle_jc2l[1] = 0x0c;
    idle_jc2l[5..8].copy_from_slice(&[0xa5, 0x87, 0x85]);

    let records = vec![CaptureRecord::new(
        1_000,
        DeviceKind::JoyCon2Left,
        CaptureDirection::Rx,
        INPUT_JOYCON2_L,
        &idle_jc2l,
        None,
    )];

    let info_page =
        decode_hex("0100484257303030303030303030303100007e056720010802323232aaaaaa9be1e6323232");
    let stick_cal_page = decode_hex("a6f784fef44b88044c");

    let transport = ReplayTransport::from_records("jc2l-phase2-e2e", records)
        .with_spi_flash_pages([
            (SPI_ADDR_FACTORY_DEVICE_INFO, info_page),
            (SPI_ADDR_PRIMARY_STICK_CAL, stick_cal_page),
        ])
        .with_keep_open(true);
    let manager =
        Joy2Manager::with_transport(transport.clone()).with_min_connect_cooldown(Duration::ZERO);
    let devices = manager.scan(Duration::from_secs(1)).await.unwrap();

    let cfg = ControllerConfig::default()
        .with_command_write_pacing(Duration::ZERO)
        .with_haptic_safety(HapticSafetyConfig {
            max_pulses: 4,
            min_pulse_interval: Duration::from_millis(20),
            max_sequence_duration: Duration::from_secs(1),
        });
    let controller = manager.connect(&devices[0].id, cfg).await.unwrap();

    // DoubleTap schedules two Connect (0x03) preset writes separated by 30ms.
    controller
        .play_haptic_pattern(HapticPattern::DoubleTap {
            preset: HapticPreset::Connect,
            gap: Duration::from_millis(30),
        })
        .await
        .unwrap();
    tokio::time::sleep(Duration::from_millis(80)).await;
    let haptic_count_after_double = transport
        .recorded_writes()
        .iter()
        .filter(|w| w.characteristic == COMMAND_WRITE && w.data.starts_with(&[0x0A, 0x91]))
        .count();
    assert_eq!(haptic_count_after_double, 2);

    // Burst followed immediately by stop_haptics() fires only pulse #0 and cancels remaining pulses.
    controller
        .play_haptic_pattern(HapticPattern::Burst {
            preset: HapticPreset::Connect,
            count: 4,
            interval: Duration::from_millis(40),
        })
        .await
        .unwrap();
    controller.stop_haptics().await.unwrap();
    tokio::time::sleep(Duration::from_millis(120)).await;
    let haptic_count_after_stop = transport
        .recorded_writes()
        .iter()
        .filter(|w| w.characteristic == COMMAND_WRITE && w.data.starts_with(&[0x0A, 0x91]))
        .count();
    assert_eq!(haptic_count_after_stop, 3);

    // Blink LED pattern toggles between LED_1 (0x01) and empty (0x00).
    controller
        .set_player_led_pattern(PlayerLedPattern::Blink {
            mask: PlayerLedMask::LED_1,
            off_mask: PlayerLedMask::empty(),
            interval: Duration::from_millis(100),
        })
        .await
        .unwrap();
    tokio::time::sleep(Duration::from_millis(160)).await;
    let led_masks: Vec<u8> = transport
        .recorded_writes()
        .iter()
        .filter(|w| {
            w.characteristic == COMMAND_WRITE
                && w.data.starts_with(&[0x09, 0x91])
                && w.data.len() >= 9
        })
        .map(|w| w.data[8])
        .collect();
    assert!(led_masks.contains(&0x01));
    assert!(led_masks.contains(&0x00));

    // Apply factory calibration, export profile, round-trip JSON, and reconstruct ControllerConfig.
    let _ = controller.apply_factory_stick_calibration().await.unwrap();
    let profile = controller.export_profile(true).await.unwrap();
    assert_eq!(
        profile.factory_info.as_ref().unwrap().serial_number,
        "HBW00000000001"
    );
    assert_eq!(
        profile.left_calibration,
        Some(StickCalibration {
            center_x: 1958,
            center_y: 2127,
            min_x: 798,
            max_x: 3236,
            min_y: 911,
            max_y: 3342,
        })
    );
    let json = profile.to_json_pretty().unwrap();
    let decoded = ControllerProfile::from_json(&json).unwrap();
    assert_eq!(decoded, profile);
    assert_eq!(
        decoded.to_controller_config().input.left_calibration,
        profile.left_calibration.unwrap()
    );

    // sleep_and_disconnect() clears LEDs (0x00) and transitions controller to Disconnected.
    controller.sleep_and_disconnect().await.unwrap();
    assert_eq!(
        controller.snapshot().connection_state,
        ConnectionState::Disconnected
    );
    assert_eq!(
        transport.recorded_writes().last().unwrap().data,
        joy2_protocol::build_set_player_leds(0x00)
    );
}

#[tokio::test]
async fn command_write_pacing_spaces_back_to_back_writes() {
    let jsonl = include_str!("../../../fixtures/jc2l_sample.jsonl");
    let transport = ReplayTransport::from_jsonl("jc2l-pace", jsonl)
        .unwrap()
        .with_keep_open(true);
    let manager =
        Joy2Manager::with_transport(transport.clone()).with_min_connect_cooldown(Duration::ZERO);
    let devices = manager.scan(Duration::from_secs(1)).await.unwrap();

    let cfg = ControllerConfig::default().with_command_write_pacing(Duration::from_millis(50));
    let controller = manager.connect(&devices[0].id, cfg).await.unwrap();

    let t0 = std::time::Instant::now();
    controller.set_player_leds(0x03).await.unwrap();
    controller
        .play_haptic_pattern(HapticPattern::click())
        .await
        .unwrap();
    let elapsed = t0.elapsed();
    assert!(
        elapsed >= Duration::from_millis(40),
        "expected >= 40ms pacing gap between back-to-back COMMAND_WRITE calls, got {elapsed:?}"
    );

    let writes = transport.recorded_writes();
    assert!(
        writes
            .iter()
            .any(|w| w.data == joy2_protocol::build_set_player_leds(0x03))
    );
    assert!(writes.iter().any(|w| w.data.starts_with(&[0x0A, 0x91])));
    controller.disconnect().await.unwrap();
}

#[tokio::test]
async fn update_input_config_updates_live_pipeline_preserves_calibration_and_updates_profile() {
    let mut idle_jc2l = [0u8; 63];
    idle_jc2l[0] = 1;
    idle_jc2l[1] = 0x0c;
    // Matches live idle reading (1957, 2136) near factory center (1958, 2127).
    idle_jc2l[5..8].copy_from_slice(&[0xa5, 0x87, 0x85]);

    let records = vec![CaptureRecord::new(
        1_000,
        DeviceKind::JoyCon2Left,
        CaptureDirection::Rx,
        INPUT_JOYCON2_L,
        &idle_jc2l,
        None,
    )];

    // Real stick cal a6f784fef44b88044c -> center (1958, 2127), min (798, 911), max (3236, 3342).
    let stick_cal_page = decode_hex("a6f784fef44b88044c");
    let transport = ReplayTransport::from_records("jc2l-live-update-e2e", records)
        .with_spi_flash_pages([(SPI_ADDR_PRIMARY_STICK_CAL, stick_cal_page)])
        .with_keep_open(true);
    let manager =
        Joy2Manager::with_transport(transport.clone()).with_min_connect_cooldown(Duration::ZERO);
    let devices = manager.scan(Duration::from_secs(1)).await.unwrap();

    let cfg = ControllerConfig::default()
        .with_orientation(Orientation::Vertical)
        .with_command_write_pacing(Duration::ZERO);
    let (controller, mut rx) = manager
        .connect_with_events(&devices[0].id, cfg)
        .await
        .unwrap();

    let applied = controller.apply_factory_stick_calibration().await.unwrap();
    let expected_cal = StickCalibration {
        center_x: 1958,
        center_y: 2127,
        min_x: 798,
        max_x: 3236,
        min_y: 911,
        max_y: 3342,
    };
    assert_eq!(applied.left, Some(expected_cal));

    let updated_input = InputPipelineConfig {
        orientation: Orientation::Horizontal,
        chord_rules: vec![ChordRule {
            id: 42,
            modifiers: Buttons::ZL,
            trigger: Button::DpadUp,
            mode: ChordMode::DelayedOnRelease,
        }],
        mouse: MouseConfig {
            sensitivity_x: 2.0,
            axis_lock: MouseAxisLock::Horizontal,
            enable_slider: true,
            slider_step_units: 10.0,
            ..Default::default()
        },
        ..Default::default()
    };
    controller
        .update_input_config(updated_input.clone())
        .await
        .unwrap();

    // Packet 1: ZL held, stick pushed physically Left (798, 2127) -> Up in Horizontal orientation,
    // and optical mouse dx=10, dy=4 -> dx=20.0, dy=0.0, 2 slider steps.
    let mut pkt1 = [0u8; 63];
    pkt1[0] = 2;
    pkt1[1] = 0x0c;
    pkt1[2] = 0x20; // ZL
    pkt1[5..8].copy_from_slice(&[0x1E, 0xF3, 0x84]); // x=798, y=2127
    pkt1[8] = 0x38;
    pkt1[0x09..0x0B].copy_from_slice(&10i16.to_le_bytes());
    pkt1[0x0B..0x0D].copy_from_slice(&4i16.to_le_bytes());
    pkt1[0x0D] = 0x20;
    assert_eq!(transport.push_notification(INPUT_JOYCON2_L, &pkt1), 1);

    // Packet 2: ZL + DpadUp -> triggers ChordRule #42 added via update_input_config.
    let mut pkt2 = pkt1;
    pkt2[0] = 3;
    pkt2[2] = 0x28; // ZL | DPAD_UP
    pkt2[0x09..0x0D].fill(0);
    assert_eq!(transport.push_notification(INPUT_JOYCON2_L, &pkt2), 1);

    let mut saw_up_dir = false;
    let mut saw_mouse_move = false;
    let mut saw_mouse_slider = false;
    let mut saw_chord = false;

    while !(saw_up_dir && saw_mouse_move && saw_mouse_slider && saw_chord) {
        let ev = tokio::time::timeout(Duration::from_secs(2), rx.recv())
            .await
            .expect("timed out waiting for post-update input events")
            .expect("event channel closed unexpectedly");
        match ev {
            ControllerEvent::Input(InputEvent::StickDirection8Changed {
                side: StickSide::Left,
                current: Direction8::Up,
                ..
            }) => {
                saw_up_dir = true;
            }
            ControllerEvent::Input(InputEvent::MouseMoved(m))
                if (m.dx - 20.0).abs() < 1e-4 && m.dy == 0.0 =>
            {
                saw_mouse_move = true;
            }
            ControllerEvent::Input(InputEvent::MouseSlider(s))
                if s.axis == MouseSliderAxis::Horizontal && s.steps == 2 =>
            {
                saw_mouse_slider = true;
            }
            ControllerEvent::Input(InputEvent::ChordTriggered(c)) if c.rule_id == 42 => {
                saw_chord = true;
            }
            _ => {}
        }
    }

    let profile = controller.export_profile(false).await.unwrap();
    assert_eq!(profile.orientation, Orientation::Horizontal);
    assert_eq!(profile.mouse, updated_input.mouse);
    assert_eq!(profile.left_calibration, Some(expected_cal));

    controller.disconnect().await.unwrap();
}
