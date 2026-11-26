use joy2_protocol::uuid::{COMMAND_WRITE, INPUT_JOYCON2_L, INPUT_JOYCON2_R};
use joy2_protocol::{
    CaptureDirection, CaptureRecord, SPI_ADDR_FACTORY_DEVICE_INFO, SPI_ADDR_PRIMARY_STICK_CAL,
};
use libjoy2::transport::mock::{MultiReplayTransport, ReplayTransport};
use libjoy2::{
    Button, Buttons, ChordMode, ChordRule, ConnectionState, ControllerConfig, ControllerEvent,
    ControllerHub, DeviceId, DeviceKind, Direction8, HapticPattern, HapticPreset, HubEvent,
    InputEvent, Joy2Manager, PairConnectionState, PairSide, PairedConfig, PairedEvent,
    PairedJoyCon2, StickCalibration, StickSide,
};
use std::collections::HashSet;
use std::time::Duration;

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

fn jc2l_packet(cnt: u8, buttons_byte2: u8, stick: [u8; 3]) -> Vec<u8> {
    let mut pkt = vec![0u8; 63];
    pkt[0] = cnt;
    pkt[1] = 0x0c;
    pkt[2] = buttons_byte2;
    pkt[4] = 0x07;
    pkt[5..8].copy_from_slice(&stick);
    pkt
}

fn jc2r_packet(cnt: u8, buttons_byte2: u8, stick: [u8; 3]) -> Vec<u8> {
    let mut pkt = vec![0u8; 63];
    pkt[0] = cnt;
    pkt[1] = 0x0c;
    pkt[2] = buttons_byte2;
    pkt[4] = 0x07;
    pkt[5..8].copy_from_slice(&stick);
    pkt
}

#[tokio::test]
async fn controller_hub_streams_three_controllers_simultaneously_and_sleeps_all() {
    let jc2l = ReplayTransport::from_jsonl(
        "jc2l-hub",
        include_str!("../../../fixtures/jc2l_sample.jsonl"),
    )
    .unwrap()
    .with_keep_open(true);
    let jc2r = ReplayTransport::from_jsonl(
        "jc2r-hub",
        include_str!("../../../fixtures/jc2r_sample.jsonl"),
    )
    .unwrap()
    .with_keep_open(true);
    let pro = ReplayTransport::from_jsonl(
        "pro-hub",
        include_str!("../../../fixtures/procon2_sample.jsonl"),
    )
    .unwrap()
    .with_keep_open(true);

    let multi = MultiReplayTransport::new([jc2l.clone(), jc2r.clone(), pro.clone()]);
    let manager = Joy2Manager::with_transport(multi).with_min_connect_cooldown(Duration::ZERO);
    let devices = manager.scan(Duration::from_secs(1)).await.unwrap();
    assert_eq!(devices.len(), 3);

    let mut hub = ControllerHub::new();
    let mut hub_rx = hub.subscribe_events();
    for dev in &devices {
        hub.connect(&manager, &dev.id, ControllerConfig::default())
            .await
            .unwrap();
    }
    assert_eq!(hub.len(), 3);

    let mut input_sources: HashSet<DeviceId> = HashSet::new();
    let mut input_kinds: HashSet<DeviceKind> = HashSet::new();
    tokio::time::timeout(Duration::from_secs(2), async {
        while input_sources.len() < 3 {
            match hub_rx.recv().await {
                Ok(HubEvent {
                    device_id,
                    kind,
                    event: ControllerEvent::Input(_),
                }) => {
                    input_sources.insert(device_id);
                    input_kinds.insert(kind);
                }
                Ok(_) => {}
                Err(tokio::sync::broadcast::error::RecvError::Lagged(_)) => {}
                Err(tokio::sync::broadcast::error::RecvError::Closed) => break,
            }
        }
    })
    .await
    .expect("timed out waiting for events from all 3 controllers");

    assert_eq!(input_sources.len(), 3);
    assert!(input_kinds.contains(&DeviceKind::JoyCon2Left));
    assert!(input_kinds.contains(&DeviceKind::JoyCon2Right));
    assert!(input_kinds.contains(&DeviceKind::ProController2));

    hub.sleep_all().await;
    assert!(hub.is_empty());

    let mut disconnected_ids: HashSet<DeviceId> = HashSet::new();
    tokio::time::timeout(Duration::from_secs(2), async {
        while disconnected_ids.len() < 3 {
            match hub_rx.recv().await {
                Ok(HubEvent {
                    device_id,
                    event:
                        ControllerEvent::ConnectionStateChanged {
                            to: ConnectionState::Disconnected,
                            ..
                        },
                    ..
                }) => {
                    disconnected_ids.insert(device_id);
                }
                Ok(_) => {}
                Err(tokio::sync::broadcast::error::RecvError::Lagged(_)) => {}
                Err(tokio::sync::broadcast::error::RecvError::Closed) => break,
            }
        }
    })
    .await
    .expect("timed out waiting for hub disconnect events");

    assert_eq!(disconnected_ids.len(), 3);
    for dev in [&jc2l, &jc2r, &pro] {
        assert_eq!(
            dev.recorded_writes().last().unwrap().data,
            joy2_protocol::build_set_player_leds(0x00)
        );
    }
}

#[tokio::test]
async fn paired_joycon2_merges_buttons_cross_half_chords_sticks_and_outputs() {
    // Anonymized JC2(L) + JC2(R) SPI flash pages (`HBW00000000001` / `HCW00000000001`).
    let info_l =
        decode_hex("0100484257303030303030303030303100007e056720010802323232aaaaaa9be1e6323232");
    let cal_l = decode_hex("a6f784fef44b88044c");
    let info_r =
        decode_hex("0100484357303030303030303030303100007e056620010802323232aaaaaaff8c5f323232");
    // JC2(R) real calibration: center=(2150, 1989) X=[941..=3310] Y=[826..=3217]
    let cal_r = decode_hex("66587c88c44cb9b448");

    let idle_l = jc2l_packet(1, 0x00, [0xa6, 0xf7, 0x84]);
    let idle_r = jc2r_packet(1, 0x00, [0x66, 0x58, 0x7c]);

    let left_transport = ReplayTransport::from_records(
        "jc2l-pair",
        vec![CaptureRecord::new(
            1_000,
            DeviceKind::JoyCon2Left,
            CaptureDirection::Rx,
            INPUT_JOYCON2_L,
            &idle_l,
            None,
        )],
    )
    .with_spi_flash_pages([
        (SPI_ADDR_FACTORY_DEVICE_INFO, info_l),
        (SPI_ADDR_PRIMARY_STICK_CAL, cal_l),
    ])
    .with_keep_open(true);

    let right_transport = ReplayTransport::from_records(
        "jc2r-pair",
        vec![CaptureRecord::new(
            1_000,
            DeviceKind::JoyCon2Right,
            CaptureDirection::Rx,
            INPUT_JOYCON2_R,
            &idle_r,
            None,
        )],
    )
    .with_spi_flash_pages([
        (SPI_ADDR_FACTORY_DEVICE_INFO, info_r),
        (SPI_ADDR_PRIMARY_STICK_CAL, cal_r),
    ])
    .with_keep_open(true);

    let multi = MultiReplayTransport::new([left_transport.clone(), right_transport.clone()]);
    let manager = Joy2Manager::with_transport(multi).with_min_connect_cooldown(Duration::ZERO);

    let pair_cfg = PairedConfig::default()
        .with_charging_grip(true)
        .with_chord_rule(ChordRule {
            id: 42,
            modifiers: Buttons::ZL,
            trigger: Button::A,
            mode: ChordMode::Immediate,
        });

    let (pair, mut events) = PairedJoyCon2::connect(
        &manager,
        &DeviceId("jc2l-pair".into()),
        &DeviceId("jc2r-pair".into()),
        ControllerConfig::default(),
        pair_cfg,
    )
    .await
    .unwrap();

    assert!(
        pair.capabilities()
            .buttons
            .contains(Buttons::GL | Buttons::GR)
    );
    assert!(pair.capabilities().has_left_stick && pair.capabilities().has_right_stick);
    assert!(pair.capabilities().has_mouse_sensor);

    let cals = pair.apply_factory_stick_calibrations().await.unwrap();
    assert_eq!(
        cals.left,
        Some(StickCalibration {
            center_x: 1958,
            center_y: 2127,
            min_x: 798,
            max_x: 3236,
            min_y: 911,
            max_y: 3342,
        })
    );
    assert_eq!(
        cals.right,
        Some(StickCalibration {
            center_x: 2150,
            center_y: 1989,
            min_x: 941,
            max_x: 3310,
            min_y: 826,
            max_y: 3217,
        })
    );

    // Step 1: Left holds ZL + tilts Left stick Up (x=1958=0x7a6, y=3342=0xd0e -> a6 e7 d0).
    let left_zl_up = jc2l_packet(2, 0x20, [0xa6, 0xe7, 0xd0]);
    assert_eq!(
        left_transport.push_notification(INPUT_JOYCON2_L, &left_zl_up),
        1
    );
    tokio::time::timeout(Duration::from_secs(2), async {
        loop {
            let snap = pair.snapshot();
            if snap.input.buttons.contains(Buttons::ZL)
                && snap.input.left_dir8 == Some(Direction8::Up)
            {
                break;
            }
            let _ = events.recv().await;
        }
    })
    .await
    .expect("timed out waiting for Left ZL + Up");

    // Step 2: Right presses A (0x02) + tilts Right stick Right (x=3310=0xcee, y=1989=0x7c5 -> ee 5c 7c).
    let right_a_right = jc2r_packet(2, 0x02, [0xee, 0x5c, 0x7c]);
    assert_eq!(
        right_transport.push_notification(INPUT_JOYCON2_R, &right_a_right),
        1
    );

    let mut saw_cross_half_chord = false;
    let mut saw_right_dir = false;
    tokio::time::timeout(Duration::from_secs(2), async {
        while !(saw_cross_half_chord && saw_right_dir) {
            if let Ok(ev) = events.recv().await {
                match ev {
                    PairedEvent::Input(InputEvent::ChordTriggered(c)) if c.rule_id == 42 => {
                        assert_eq!(c.modifiers, Buttons::ZL);
                        assert_eq!(c.trigger, Button::A);
                        saw_cross_half_chord = true;
                    }
                    PairedEvent::Input(InputEvent::StickDirection8Changed {
                        side: StickSide::Right,
                        current: Direction8::Right,
                        ..
                    }) => {
                        saw_right_dir = true;
                    }
                    _ => {}
                }
            }
        }
    })
    .await
    .expect("timed out waiting for cross-half chord + right stick dir");

    let snap = pair.snapshot();
    assert_eq!(snap.input.buttons, Buttons::ZL | Buttons::A);
    assert_eq!(snap.input.left_dir8, Some(Direction8::Up));
    assert_eq!(snap.input.right_dir8, Some(Direction8::Right));

    // LEDs and haptics mirror to both halves.
    pair.set_player_leds(0x03).await.unwrap();
    pair.play_haptic_pattern(HapticPattern::click())
        .await
        .unwrap();
    pair.sleep_and_disconnect().await.unwrap();

    for writes in [
        left_transport.recorded_writes(),
        right_transport.recorded_writes(),
    ] {
        assert!(writes.iter().any(|w| {
            w.characteristic == COMMAND_WRITE
                && w.data == joy2_protocol::build_set_player_leds(0x03)
        }));
        assert!(writes.iter().any(|w| {
            w.characteristic == COMMAND_WRITE
                && w.data
                    == joy2_protocol::build_play_haptic_preset(HapticPreset::Connect.sample_id())
        }));
        assert_eq!(
            writes.last().unwrap().data,
            joy2_protocol::build_set_player_leds(0x00)
        );
    }
}

#[tokio::test]
async fn paired_joycon2_partial_disconnect_resets_only_lost_half_preserving_other_half() {
    // Left emits ZL + stick Up then immediately terminates its stream (abrupt drop).
    let left_zl_up = jc2l_packet(1, 0x20, [0x00, 0x08, 0xd0]);
    let left_transport = ReplayTransport::from_records(
        "jc2l-drop",
        vec![CaptureRecord::new(
            1_000,
            DeviceKind::JoyCon2Left,
            CaptureDirection::Rx,
            INPUT_JOYCON2_L,
            &left_zl_up,
            None,
        )],
    );

    // Right holds A + stick Right and stays connected.
    let right_a_right = jc2r_packet(1, 0x02, [0xff, 0x0f, 0x80]);
    let right_transport = ReplayTransport::from_records(
        "jc2r-stay",
        vec![CaptureRecord::new(
            1_000,
            DeviceKind::JoyCon2Right,
            CaptureDirection::Rx,
            INPUT_JOYCON2_R,
            &right_a_right,
            None,
        )],
    )
    .with_keep_open(true);

    let multi = MultiReplayTransport::new([left_transport, right_transport]);
    let manager = Joy2Manager::with_transport(multi).with_min_connect_cooldown(Duration::ZERO);
    let (pair, mut events) = PairedJoyCon2::connect(
        &manager,
        &DeviceId("jc2l-drop".into()),
        &DeviceId("jc2r-stay".into()),
        ControllerConfig::default(),
        PairedConfig::default(),
    )
    .await
    .unwrap();

    let mut saw_left_half_disconnect = false;
    let mut saw_partial_pair_state = false;
    let mut saw_left_half_failsafe = false;

    tokio::time::timeout(Duration::from_secs(2), async {
        loop {
            let snap = pair.snapshot();
            if saw_left_half_disconnect
                && saw_partial_pair_state
                && saw_left_half_failsafe
                && snap.input.right_dir8 == Some(Direction8::Right)
                && snap.input.buttons == Buttons::A
            {
                break;
            }
            match events.recv().await {
                Ok(PairedEvent::HalfConnectionStateChanged {
                    side: PairSide::Left,
                    to: ConnectionState::Disconnected,
                    ..
                }) => saw_left_half_disconnect = true,
                Ok(PairedEvent::ConnectionStateChanged {
                    to:
                        PairConnectionState::Partial {
                            left: ConnectionState::Disconnected,
                            right: ConnectionState::Connected,
                        },
                    ..
                }) => saw_partial_pair_state = true,
                Ok(PairedEvent::HalfFailsafeReset {
                    side: PairSide::Left,
                    released_buttons,
                    ..
                }) if released_buttons == Buttons::ZL => {
                    saw_left_half_failsafe = true;
                }
                Ok(_) => {}
                Err(tokio::sync::broadcast::error::RecvError::Lagged(_)) => {}
                Err(tokio::sync::broadcast::error::RecvError::Closed) => break,
            }
        }
    })
    .await
    .expect("timed out waiting for partial disconnect failsafe");

    let snap = pair.snapshot();
    assert_eq!(
        snap.connection_state,
        PairConnectionState::Partial {
            left: ConnectionState::Disconnected,
            right: ConnectionState::Connected,
        }
    );
    assert_eq!(snap.input.buttons, Buttons::A);
    assert_eq!(snap.input.left_dir8, Some(Direction8::Neutral));
    assert_eq!(snap.input.right_dir8, Some(Direction8::Right));

    pair.sleep_and_disconnect().await.unwrap();
    tokio::time::timeout(Duration::from_secs(2), async {
        while pair.snapshot().connection_state != PairConnectionState::Disconnected {
            if events.recv().await.is_err() {
                break;
            }
        }
    })
    .await
    .expect("timed out waiting for full pair disconnect");
    assert_eq!(
        pair.snapshot().connection_state,
        PairConnectionState::Disconnected
    );
}
