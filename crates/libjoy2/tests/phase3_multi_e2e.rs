use joy2_protocol::uuid::{
    COMMAND_WRITE, INPUT_JOYCON2_L, INPUT_JOYCON2_R, PRIMARY_SERVICE, RUMBLE_JOYCON2_L,
};
use joy2_protocol::{
    AdvertisementInfo, AdvertisementMode, BtAddress, CaptureDirection, CaptureRecord,
    HdRumble2Actuator, NINTENDO_BLE_COMPANY_ID, SPI_ADDR_FACTORY_DEVICE_INFO,
    SPI_ADDR_PRIMARY_STICK_CAL,
};
use libjoy2::transport::mock::{MultiReplayTransport, ReplayTransport};
use libjoy2::{
    Button, Buttons, ChordMode, ChordRule, ConnectionState, ControllerConfig, ControllerEvent,
    ControllerHub, DeviceId, DeviceKind, Direction8, HapticPattern, HapticPreset, HotplugConfig,
    HotplugEvent, HubEvent, InputEvent, Joy2Error, Joy2Manager, PairConnectionState, PairSide,
    PairedConfig, PairedEvent, PairedJoyCon2, PlayerLedMask, PlayerLedPattern, ReconnectPolicy,
    ScanFilter, StickCalibration, StickSide,
};
use std::collections::HashSet;
use std::sync::Arc;
use std::time::Duration;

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

#[tokio::test]
async fn paired_joycon2_scan_and_connect_connects_staggered_halves_immediately() {
    let idle_l = jc2l_packet(1, 0x00, [0x00, 0x08, 0x80]);
    let idle_r = jc2r_packet(1, 0x00, [0x00, 0x08, 0x80]);

    let left_transport = ReplayTransport::from_records(
        "jc2l-staggered",
        vec![CaptureRecord::new(
            1_000,
            DeviceKind::JoyCon2Left,
            CaptureDirection::Rx,
            INPUT_JOYCON2_L,
            &idle_l,
            None,
        )],
    )
    .with_discover_delay(Duration::from_millis(20))
    .with_keep_open(true);

    let right_transport = ReplayTransport::from_records(
        "jc2r-staggered",
        vec![CaptureRecord::new(
            1_000,
            DeviceKind::JoyCon2Right,
            CaptureDirection::Rx,
            INPUT_JOYCON2_R,
            &idle_r,
            None,
        )],
    )
    .with_discover_delay(Duration::from_millis(80))
    .with_keep_open(true);

    let multi = MultiReplayTransport::new([left_transport.clone(), right_transport.clone()]);
    let manager = Joy2Manager::with_transport(multi).with_min_connect_cooldown(Duration::ZERO);

    let started = tokio::time::Instant::now();
    let (pair, mut events) = PairedJoyCon2::scan_and_connect(
        &manager,
        Duration::from_secs(5),
        ControllerConfig::default(),
        PairedConfig::default(),
    )
    .await
    .unwrap();
    let elapsed = started.elapsed();

    assert!(
        elapsed < Duration::from_secs(1),
        "expected staggered L+R pair to connect immediately, took {elapsed:?}"
    );
    assert_eq!(pair.left().kind(), DeviceKind::JoyCon2Left);
    assert_eq!(pair.right().kind(), DeviceKind::JoyCon2Right);

    // Synchronize with both spawned controller actors after `conn.notifications().await`.
    let _ = pair.left().export_profile(false).await.unwrap();
    let _ = pair.right().export_profile(false).await.unwrap();

    assert_eq!(
        left_transport
            .push_notification(INPUT_JOYCON2_L, &jc2l_packet(2, 0x20, [0x00, 0x08, 0x80])),
        1
    );
    assert_eq!(
        right_transport
            .push_notification(INPUT_JOYCON2_R, &jc2r_packet(2, 0x02, [0x00, 0x08, 0x80])),
        1
    );

    tokio::time::timeout(Duration::from_secs(2), async {
        while pair.snapshot().input.buttons != (Buttons::ZL | Buttons::A) {
            if events.recv().await.is_err() {
                break;
            }
        }
    })
    .await
    .expect("timed out waiting for merged buttons after scan_and_connect");

    assert_eq!(pair.snapshot().input.buttons, Buttons::ZL | Buttons::A);
    pair.sleep_and_disconnect().await.unwrap();
}

#[tokio::test]
async fn paired_joycon2_scan_and_connect_cleans_up_first_half_on_second_timeout() {
    let idle_l = jc2l_packet(1, 0x00, [0x00, 0x08, 0x80]);
    let left_transport = ReplayTransport::from_records(
        "jc2l-only",
        vec![CaptureRecord::new(
            1_000,
            DeviceKind::JoyCon2Left,
            CaptureDirection::Rx,
            INPUT_JOYCON2_L,
            &idle_l,
            None,
        )],
    )
    .with_discover_delay(Duration::from_millis(10))
    .with_keep_open(true);

    let multi = MultiReplayTransport::new([left_transport]);
    let manager = Joy2Manager::with_transport(multi).with_min_connect_cooldown(Duration::ZERO);

    let err = match PairedJoyCon2::scan_and_connect(
        &manager,
        Duration::from_millis(120),
        ControllerConfig::default(),
        PairedConfig::default(),
    )
    .await
    {
        Ok(_) => panic!("expected DeviceNotFound when opposite Joy-Con is missing"),
        Err(e) => e,
    };

    assert!(matches!(err, libjoy2::Joy2Error::DeviceNotFound(_)));
}

#[tokio::test]
async fn controller_bond_to_host_executes_4_step_0x15_sequence_and_parses_controller_mac() {
    let host_addr = BtAddress::parse("48:F1:EB:85:11:5F").unwrap();
    let ctrl_addr = BtAddress::parse("11:22:33:44:55:66").unwrap();
    let idle_l = jc2l_packet(1, 0x00, [0x00, 0x08, 0x80]);

    let transport = ReplayTransport::from_records(
        "jc2l-bond",
        vec![CaptureRecord::new(
            1_000,
            DeviceKind::JoyCon2Left,
            CaptureDirection::Rx,
            INPUT_JOYCON2_L,
            &idle_l,
            None,
        )],
    )
    .with_keep_open(true)
    .with_bond_responder(ctrl_addr);

    let manager = Joy2Manager::with_transport(transport.clone());
    let (_, controller, _) = manager
        .connect_first(
            ScanFilter::default(),
            Duration::from_secs(1),
            ControllerConfig::default().with_command_write_pacing(Duration::ZERO),
        )
        .await
        .unwrap();

    // All-zero host address must be rejected before issuing flash writes.
    assert!(controller.bond_to_host(BtAddress::ZERO).await.is_err());

    let key1 = [0x12u8; 16];
    let key2 = [0x34u8; 16];
    let res = controller
        .bond_to_host_with_keys(host_addr, key1, key2)
        .await
        .unwrap();
    assert_eq!(res.host_address, host_addr);
    assert_eq!(res.controller_address, Some(ctrl_addr));

    let bond_writes: Vec<Vec<u8>> = transport
        .recorded_writes()
        .into_iter()
        .filter(|w| w.characteristic == COMMAND_WRITE && w.data.first() == Some(&0x15))
        .map(|w| w.data)
        .collect();
    assert_eq!(bond_writes.len(), 4);
    assert_eq!(
        bond_writes[0],
        libjoy2::build_bond_exchange_addresses(host_addr)
    );
    assert_eq!(bond_writes[1], libjoy2::build_bond_exchange_keys(key1));
    assert_eq!(bond_writes[2], libjoy2::build_bond_confirm_ltk(key2));
    assert_eq!(bond_writes[3], libjoy2::build_bond_finalise());

    controller.sleep_and_disconnect().await.unwrap();
}

#[tokio::test]
async fn paired_joycon2_bond_to_host_bonds_both_halves_and_parses_wake_advertisement() {
    let host_addr = BtAddress::parse("48:F1:EB:85:11:5F").unwrap();
    let ctrl_l_addr = BtAddress::parse("AA:BB:CC:DD:EE:01").unwrap();
    let ctrl_r_addr = BtAddress::parse("AA:BB:CC:DD:EE:02").unwrap();

    let sync_l = decode_hex("0100037e0567200001000000000000000f00000000000000");
    let wake_r = decode_hex("0100037e0566200001005f1185ebf1480f00000000000000");

    let left_transport = ReplayTransport::from_records(
        "jc2l-pair-bond",
        vec![CaptureRecord::new(
            1_000,
            DeviceKind::JoyCon2Left,
            CaptureDirection::Rx,
            INPUT_JOYCON2_L,
            &jc2l_packet(1, 0x00, [0x00, 0x08, 0x80]),
            None,
        )],
    )
    .with_advertisement(AdvertisementInfo {
        local_name: Some("Joy-Con 2 (L)".into()),
        rssi: Some(-40),
        manufacturer_data: vec![(NINTENDO_BLE_COMPANY_ID, sync_l)],
        service_uuids: vec![PRIMARY_SERVICE],
    })
    .with_keep_open(true)
    .with_bond_responder(ctrl_l_addr);

    let right_transport = ReplayTransport::from_records(
        "jc2r-pair-bond",
        vec![CaptureRecord::new(
            1_000,
            DeviceKind::JoyCon2Right,
            CaptureDirection::Rx,
            INPUT_JOYCON2_R,
            &jc2r_packet(1, 0x00, [0x00, 0x08, 0x80]),
            None,
        )],
    )
    .with_advertisement(AdvertisementInfo {
        local_name: Some("Joy-Con 2 (R)".into()),
        rssi: Some(-41),
        manufacturer_data: vec![(NINTENDO_BLE_COMPANY_ID, wake_r)],
        service_uuids: vec![PRIMARY_SERVICE],
    })
    .with_keep_open(true)
    .with_bond_responder(ctrl_r_addr);

    let multi = MultiReplayTransport::new([left_transport, right_transport]);
    let manager = Joy2Manager::with_transport(multi).with_min_connect_cooldown(Duration::ZERO);

    let discovered = manager.scan(Duration::from_secs(1)).await.unwrap();
    assert_eq!(discovered.len(), 2);
    let dev_l = discovered
        .iter()
        .find(|d| d.kind == DeviceKind::JoyCon2Left)
        .unwrap();
    let dev_r = discovered
        .iter()
        .find(|d| d.kind == DeviceKind::JoyCon2Right)
        .unwrap();
    assert_eq!(dev_l.advertisement_mode(), AdvertisementMode::Pairing);
    assert_eq!(
        dev_r.advertisement_mode(),
        AdvertisementMode::Reconnect {
            target_host: host_addr,
            wake_console: false,
        }
    );

    let (pair, _) = PairedJoyCon2::scan_and_connect(
        &manager,
        Duration::from_secs(1),
        ControllerConfig::default().with_command_write_pacing(Duration::ZERO),
        PairedConfig::default(),
    )
    .await
    .unwrap();

    let (res_l, res_r) = pair.bond_to_host(host_addr).await.unwrap();
    assert_eq!(res_l.host_address, host_addr);
    assert_eq!(res_l.controller_address, Some(ctrl_l_addr));
    assert_eq!(res_r.host_address, host_addr);
    assert_eq!(res_r.controller_address, Some(ctrl_r_addr));

    pair.sleep_and_disconnect().await.unwrap();
}

#[tokio::test]
async fn wait_for_wake_reconnects_after_button_wake_and_applies_keepalive_leds() {
    let idle_l = jc2l_packet(1, 0x00, [0x00, 0x08, 0x80]);
    let transport = ReplayTransport::from_records(
        "jc2l-wake",
        vec![CaptureRecord::new(
            1_000,
            DeviceKind::JoyCon2Left,
            CaptureDirection::Rx,
            INPUT_JOYCON2_L,
            &idle_l,
            None,
        )],
    )
    .with_keep_open(true);

    let manager =
        Joy2Manager::with_transport(transport.clone()).with_min_connect_cooldown(Duration::ZERO);

    let mut cfg = ControllerConfig::default()
        .with_wait_for_wake_reconnect()
        .with_keepalive(PlayerLedMask::LED_1, Duration::from_secs(1))
        .with_command_write_pacing(Duration::ZERO);
    cfg.reconnect.initial_delay = Duration::from_millis(30);
    cfg.reconnect.max_delay = Duration::from_millis(60);
    cfg.reconnect.min_cooldown = Duration::from_millis(30);
    cfg.reconnect.scan_window = Duration::from_millis(150);

    let (_, controller, mut events) = manager
        .connect_first(ScanFilter::default(), Duration::from_secs(1), cfg)
        .await
        .unwrap();

    // Sync actor startup and initial LED write.
    let _ = controller.export_profile(false).await.unwrap();
    let initial_leds = transport
        .recorded_writes()
        .iter()
        .filter(|w| w.characteristic == COMMAND_WRITE && w.data.first() == Some(&0x09))
        .count();
    assert_eq!(initial_leds, 1);

    // Controller goes to sleep and link drops: stays offline while not advertising.
    transport.set_advertising(false);
    transport.drop_live_connections();

    tokio::time::timeout(Duration::from_secs(2), async {
        loop {
            match events.recv().await {
                Ok(ControllerEvent::ConnectionStateChanged {
                    to: ConnectionState::Reconnecting | ConnectionState::CooldownWait,
                    ..
                }) => break,
                Ok(_) => {}
                Err(_) => break,
            }
        }
    })
    .await
    .expect("timed out waiting for reconnect loop");

    // User presses a button: controller advertises again and auto-reconnects + restores LEDs.
    transport.set_advertising(true);

    tokio::time::timeout(Duration::from_secs(3), async {
        loop {
            match events.recv().await {
                Ok(ControllerEvent::ConnectionStateChanged {
                    to: ConnectionState::Connected,
                    ..
                }) => break,
                Ok(_) => {}
                Err(_) => break,
            }
        }
    })
    .await
    .expect("timed out waiting for wake reconnection");

    let leds_after_reconnect = transport
        .recorded_writes()
        .iter()
        .filter(|w| w.characteristic == COMMAND_WRITE && w.data.first() == Some(&0x09))
        .count();
    assert!(
        leds_after_reconnect >= 2,
        "expected keepalive/initial LED to be re-sent on reconnect"
    );

    // Clean disconnect cancels unbounded wake wait immediately.
    transport.set_advertising(false);
    transport.drop_live_connections();
    tokio::time::sleep(Duration::from_millis(60)).await;
    let started = tokio::time::Instant::now();
    controller.disconnect().await.unwrap();
    assert!(started.elapsed() < Duration::from_millis(500));
    assert_eq!(
        controller.snapshot().connection_state,
        ConnectionState::Disconnected
    );
}

#[tokio::test]
async fn controller_hd_rumble_tone_auto_inits_and_auto_stops_on_lease_expiry() {
    let idle_l = jc2l_packet(1, 0x00, [0x00, 0x08, 0x80]);
    let transport = ReplayTransport::from_records(
        "jc2l-rumble-lease",
        vec![CaptureRecord::new(
            1_000,
            DeviceKind::JoyCon2Left,
            CaptureDirection::Rx,
            INPUT_JOYCON2_L,
            &idle_l,
            None,
        )],
    )
    .with_keep_open(true);

    let manager = Joy2Manager::with_transport(transport.clone());
    let (_, controller, _) = manager
        .connect_first(
            ScanFilter::default(),
            Duration::from_secs(1),
            ControllerConfig::default().with_command_write_pacing(Duration::ZERO),
        )
        .await
        .unwrap();

    controller
        .play_hd_rumble_tone(
            HdRumble2Actuator::single(440.0, 0.5),
            Duration::from_millis(65),
        )
        .await
        .unwrap();

    tokio::time::sleep(Duration::from_millis(120)).await;

    let writes = transport.recorded_writes();
    let cmd_writes: Vec<Vec<u8>> = writes
        .iter()
        .filter(|w| w.characteristic == COMMAND_WRITE)
        .map(|w| w.data.clone())
        .collect();
    assert_eq!(
        cmd_writes[0],
        libjoy2::build_vendor_91_command(0x07, 0x01, &[])
    );
    assert_eq!(cmd_writes[1], libjoy2::build_enable_hd_rumble());

    let rumble_writes: Vec<Vec<u8>> = writes
        .iter()
        .filter(|w| w.characteristic == RUMBLE_JOYCON2_L)
        .map(|w| w.data.clone())
        .collect();
    assert!(
        rumble_writes.len() >= 2,
        "expected at least one active packet plus automatic stop packet, got {}",
        rumble_writes.len()
    );
    assert_eq!(rumble_writes[0][1], libjoy2::HD_RUMBLE2_OPCODE_ACTIVE);
    assert_eq!(rumble_writes[1][1] & 0x0F, 1);
    let last = rumble_writes.last().unwrap();
    assert_eq!(last[1] & 0xF0, libjoy2::HD_RUMBLE2_OPCODE_STOP);

    let before = rumble_writes.len();
    controller
        .play_hd_rumble_tone(
            HdRumble2Actuator::single(523.25, 0.4),
            Duration::from_secs(1),
        )
        .await
        .unwrap();
    controller.sleep_and_disconnect().await.unwrap();

    let after_writes: Vec<Vec<u8>> = transport
        .recorded_writes()
        .into_iter()
        .filter(|w| w.characteristic == RUMBLE_JOYCON2_L)
        .map(|w| w.data)
        .collect();
    assert!(after_writes.len() > before);
    assert_eq!(
        after_writes.last().unwrap()[1] & 0xF0,
        libjoy2::HD_RUMBLE2_OPCODE_STOP
    );
}

#[tokio::test]
async fn hotplug_watcher_auto_connects_deduplicates_and_rejoins_after_disconnect() {
    let left_transport = ReplayTransport::from_records(
        "jc2l-hotplug",
        vec![CaptureRecord::new(
            1_000,
            DeviceKind::JoyCon2Left,
            CaptureDirection::Rx,
            INPUT_JOYCON2_L,
            &jc2l_packet(1, 0x00, [0x00, 0x08, 0x80]),
            None,
        )],
    )
    .with_discover_delay(Duration::from_millis(10))
    .with_keep_open(true);

    let right_transport = ReplayTransport::from_records(
        "jc2r-hotplug",
        vec![CaptureRecord::new(
            1_000,
            DeviceKind::JoyCon2Right,
            CaptureDirection::Rx,
            INPUT_JOYCON2_R,
            &jc2r_packet(1, 0x00, [0x00, 0x08, 0x80]),
            None,
        )],
    )
    .with_discover_delay(Duration::from_millis(40))
    .with_keep_open(true);

    let multi = MultiReplayTransport::new([left_transport, right_transport]);
    let manager =
        Arc::new(Joy2Manager::with_transport(multi).with_min_connect_cooldown(Duration::ZERO));

    let (watcher, mut hotplug_rx) = manager.watch_hotplug(
        HotplugConfig::new()
            .with_scan_window(Duration::from_millis(120))
            .with_idle_pause(Duration::from_millis(25)),
    );

    let mut hub = ControllerHub::new();
    let mut joined: Vec<DeviceId> = Vec::new();
    tokio::time::timeout(Duration::from_secs(2), async {
        while joined.len() < 2 {
            let ev = hotplug_rx.recv().await.expect("hotplug stream open");
            if let Some(id) = hub.attach_hotplug(ev) {
                joined.push(id);
            }
        }
    })
    .await
    .expect("timed out waiting for two controllers to hotplug");
    assert_eq!(hub.len(), 2);

    // Must not emit duplicate connection events while both remain connected.
    tokio::time::sleep(Duration::from_millis(120)).await;
    assert!(hotplug_rx.try_recv().is_err());

    // Disconnect left controller and verify it automatically rejoins on next scan tick.
    let left_id = DeviceId("jc2l-hotplug".into());
    hub.sleep_and_disconnect(&left_id).await.unwrap();
    assert_eq!(hub.len(), 1);

    let rejoined_ev = tokio::time::timeout(Duration::from_secs(2), async {
        loop {
            match hotplug_rx.recv().await {
                Some(ev @ HotplugEvent::Connected { .. }) => break ev,
                Some(_) => continue,
                None => panic!("hotplug channel closed unexpectedly"),
            }
        }
    })
    .await
    .expect("timed out waiting for controller to rejoin after disconnect");
    let attached_id = hub.attach_hotplug(rejoined_ev).unwrap();
    assert_eq!(attached_id, left_id);
    assert_eq!(hub.len(), 2);

    hub.sleep_all().await;
    watcher.stop().await;
}

fn held_zl_transport(id: &str) -> ReplayTransport {
    let held_zl = jc2l_packet(1, 0x20, [0x00, 0x08, 0xd0]);
    ReplayTransport::from_records(
        id,
        vec![CaptureRecord::new(
            1_000,
            DeviceKind::JoyCon2Left,
            CaptureDirection::Rx,
            INPUT_JOYCON2_L,
            &held_zl,
            None,
        )],
    )
    .with_keep_open(true)
}

async fn wait_for_zl_pressed(
    controller: &libjoy2::Controller,
    events: &mut tokio::sync::broadcast::Receiver<ControllerEvent>,
) {
    tokio::time::timeout(Duration::from_secs(2), async {
        while !controller.snapshot().input.buttons.contains(Buttons::ZL) {
            let _ = events.recv().await;
        }
    })
    .await
    .expect("timed out waiting for ZL press in snapshot");
}

async fn wait_for_failsafe_and_disconnected(
    controller: &libjoy2::Controller,
    events: &mut tokio::sync::broadcast::Receiver<ControllerEvent>,
    timeout: Duration,
) {
    let mut saw_failsafe = false;
    let mut saw_disconnected = false;
    tokio::time::timeout(timeout, async {
        while !(saw_failsafe && saw_disconnected) {
            match events.recv().await {
                Ok(ControllerEvent::Input(InputEvent::FailsafeReset {
                    released_buttons, ..
                })) if released_buttons == Buttons::ZL => {
                    saw_failsafe = true;
                }
                Ok(ControllerEvent::ConnectionStateChanged {
                    to: ConnectionState::Disconnected,
                    ..
                }) => {
                    saw_disconnected = true;
                }
                Ok(_) => {}
                Err(tokio::sync::broadcast::error::RecvError::Lagged(_)) => {}
                Err(tokio::sync::broadcast::error::RecvError::Closed) => break,
            }
        }
    })
    .await
    .expect("timed out waiting for FailsafeReset + Disconnected");

    assert!(saw_failsafe, "expected FailsafeReset with ZL");
    assert!(saw_disconnected, "expected Disconnected state transition");
    let snap = controller.snapshot();
    assert_eq!(snap.connection_state, ConnectionState::Disconnected);
    assert_eq!(snap.input.buttons, Buttons::empty());
}

#[tokio::test]
async fn keepalive_led_write_disconnect_emits_failsafe_and_disconnects() {
    let transport = held_zl_transport("jc2l-keepalive-drop");
    let manager = Joy2Manager::with_transport(transport.clone());

    let cfg = ControllerConfig::default()
        .with_keepalive(PlayerLedMask::LED_1, Duration::from_secs(1))
        .with_command_write_pacing(Duration::ZERO);

    let (_, controller, mut events) = manager
        .connect_first(ScanFilter::default(), Duration::from_secs(1), cfg)
        .await
        .unwrap();

    // Do not issue a GATT write here so `last_cmd_write_at` stays at startup
    // and the 1s keepalive timer is not skipped.
    wait_for_zl_pressed(&controller, &mut events).await;
    transport.set_write_disconnected(true);

    wait_for_failsafe_and_disconnected(&controller, &mut events, Duration::from_secs(3)).await;
}

#[tokio::test]
async fn keepalive_led_write_disconnect_triggers_failsafe_and_reconnect() {
    let transport = held_zl_transport("jc2l-keepalive-reconnect");
    let manager =
        Joy2Manager::with_transport(transport.clone()).with_min_connect_cooldown(Duration::ZERO);

    let mut policy = ReconnectPolicy::auto();
    policy.initial_delay = Duration::from_millis(20);
    policy.max_delay = Duration::from_millis(40);
    policy.min_cooldown = Duration::from_millis(20);
    policy.scan_before_connect = false;

    let cfg = ControllerConfig::default()
        .with_reconnect_policy(policy)
        .with_keepalive(PlayerLedMask::LED_1, Duration::from_secs(1))
        .with_command_write_pacing(Duration::ZERO);

    let (_, controller, mut events) = manager
        .connect_first(ScanFilter::default(), Duration::from_secs(1), cfg)
        .await
        .unwrap();

    wait_for_zl_pressed(&controller, &mut events).await;
    let initial_led_writes = transport
        .recorded_writes()
        .iter()
        .filter(|w| w.characteristic == COMMAND_WRITE && w.data.first() == Some(&0x09))
        .count();
    assert_eq!(initial_led_writes, 1);

    transport.set_write_disconnected(true);

    let mut saw_failsafe = false;
    let mut saw_reconnecting = false;
    tokio::time::timeout(Duration::from_secs(3), async {
        while !(saw_failsafe && saw_reconnecting) {
            match events.recv().await {
                Ok(ControllerEvent::Input(InputEvent::FailsafeReset {
                    released_buttons, ..
                })) if released_buttons == Buttons::ZL => {
                    saw_failsafe = true;
                }
                Ok(ControllerEvent::ConnectionStateChanged {
                    to: ConnectionState::CooldownWait | ConnectionState::Reconnecting,
                    ..
                }) => {
                    saw_reconnecting = true;
                }
                Ok(_) => {}
                Err(tokio::sync::broadcast::error::RecvError::Lagged(_)) => {}
                Err(tokio::sync::broadcast::error::RecvError::Closed) => break,
            }
        }
    })
    .await
    .expect("timed out waiting for FailsafeReset + Reconnecting");

    transport.set_write_disconnected(false);

    tokio::time::timeout(Duration::from_secs(3), async {
        loop {
            match events.recv().await {
                Ok(ControllerEvent::ConnectionStateChanged {
                    to: ConnectionState::Connected,
                    ..
                }) => break,
                Ok(_) => {}
                Err(tokio::sync::broadcast::error::RecvError::Lagged(_)) => {}
                Err(tokio::sync::broadcast::error::RecvError::Closed) => {
                    panic!("event channel closed unexpectedly")
                }
            }
        }
    })
    .await
    .expect("timed out waiting for reconnect after keepalive write disconnect");

    let total_led_writes = transport
        .recorded_writes()
        .iter()
        .filter(|w| w.characteristic == COMMAND_WRITE && w.data.first() == Some(&0x09))
        .count();
    assert!(
        total_led_writes >= 2,
        "expected LED write to be re-applied after reconnect, got {total_led_writes}"
    );

    controller.disconnect().await.unwrap();
}

#[tokio::test]
async fn scheduled_haptic_write_disconnect_emits_failsafe_and_disconnects() {
    let transport = held_zl_transport("jc2l-haptic-drop");
    let manager = Joy2Manager::with_transport(transport.clone());

    let cfg = ControllerConfig::default().with_command_write_pacing(Duration::ZERO);
    let (_, controller, mut events) = manager
        .connect_first(ScanFilter::default(), Duration::from_secs(1), cfg)
        .await
        .unwrap();

    wait_for_zl_pressed(&controller, &mut events).await;

    controller
        .play_haptic_pattern(HapticPattern::DoubleTap {
            preset: HapticPreset::Connect,
            gap: Duration::from_millis(60),
        })
        .await
        .unwrap();
    transport.set_write_disconnected(true);

    wait_for_failsafe_and_disconnected(&controller, &mut events, Duration::from_secs(2)).await;
}

#[tokio::test]
async fn scheduled_hd_rumble_tick_disconnect_emits_failsafe_and_disconnects() {
    let transport = held_zl_transport("jc2l-rumble-drop");
    let manager = Joy2Manager::with_transport(transport.clone());

    let cfg = ControllerConfig::default().with_command_write_pacing(Duration::ZERO);
    let (_, controller, mut events) = manager
        .connect_first(ScanFilter::default(), Duration::from_secs(1), cfg)
        .await
        .unwrap();

    wait_for_zl_pressed(&controller, &mut events).await;

    controller
        .play_hd_rumble_tone(
            HdRumble2Actuator::single(440.0, 0.5),
            Duration::from_millis(200),
        )
        .await
        .unwrap();
    transport.set_write_disconnected(true);

    wait_for_failsafe_and_disconnected(&controller, &mut events, Duration::from_secs(2)).await;
}

#[tokio::test]
async fn user_command_write_disconnect_returns_err_and_triggers_failsafe() {
    let transport = held_zl_transport("jc2l-cmd-drop");
    let manager = Joy2Manager::with_transport(transport.clone());

    let cfg = ControllerConfig::default().with_command_write_pacing(Duration::ZERO);
    let (_, controller, mut events) = manager
        .connect_first(ScanFilter::default(), Duration::from_secs(1), cfg)
        .await
        .unwrap();

    wait_for_zl_pressed(&controller, &mut events).await;
    transport.set_write_disconnected(true);

    let err = controller.set_player_leds(0x01).await.unwrap_err();
    assert!(
        matches!(&err, Joy2Error::Disconnected(msg) if msg.contains("replay connection closed")),
        "expected Disconnected error from caller reply, got {err:?}"
    );

    wait_for_failsafe_and_disconnected(&controller, &mut events, Duration::from_secs(2)).await;
}

#[tokio::test]
async fn initial_led_write_disconnect_transitions_immediately_to_disconnected() {
    let transport = held_zl_transport("jc2l-initial-led-drop");
    transport.set_write_disconnected(true);

    let manager = Joy2Manager::with_transport(transport);
    let cfg = ControllerConfig::default()
        .with_initial_led_pattern(Some(PlayerLedPattern::Solid(PlayerLedMask::LED_1)))
        .with_command_write_pacing(Duration::ZERO);

    let (_, controller, mut events) = manager
        .connect_first(ScanFilter::default(), Duration::from_secs(1), cfg)
        .await
        .unwrap();

    tokio::time::timeout(Duration::from_secs(2), async {
        loop {
            if controller.snapshot().connection_state == ConnectionState::Disconnected {
                break;
            }
            match events.recv().await {
                Ok(ControllerEvent::ConnectionStateChanged {
                    to: ConnectionState::Disconnected,
                    ..
                }) => break,
                Ok(_) => {}
                Err(tokio::sync::broadcast::error::RecvError::Lagged(_)) => {}
                Err(tokio::sync::broadcast::error::RecvError::Closed) => break,
            }
        }
    })
    .await
    .expect("timed out waiting for immediate disconnect after initial LED write failure");

    assert_eq!(
        controller.snapshot().connection_state,
        ConnectionState::Disconnected
    );
}
