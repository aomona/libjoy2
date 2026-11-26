use joy2_protocol::{Buttons, DeviceKind, decode_input_report};
use serde::Deserialize;
use uuid::Uuid;

#[derive(Deserialize)]
struct FixtureLine {
    characteristic: Uuid,
    payload_hex: String,
}

fn load_fixture(raw: &str) -> Vec<(Uuid, Vec<u8>)> {
    raw.lines()
        .filter(|l| !l.trim().is_empty())
        .map(|line| {
            let parsed: FixtureLine = serde_json::from_str(line).expect("valid fixture json line");
            let bytes = hex::decode(&parsed.payload_hex).expect("valid hex payload");
            (parsed.characteristic, bytes)
        })
        .collect()
}

#[test]
fn jc2l_fixture_covers_all_11_buttons_and_stick_range() {
    let entries = load_fixture(include_str!("../../../fixtures/jc2l_sample.jsonl"));
    assert!(!entries.is_empty());

    let mut seen_buttons = Buttons::empty();
    let (mut min_x, mut max_x, mut min_y, mut max_y) = (u16::MAX, 0u16, u16::MAX, 0u16);

    for (uuid, payload) in entries {
        let report = decode_input_report(uuid, DeviceKind::Unknown, &payload).unwrap();
        assert_eq!(report.kind, DeviceKind::JoyCon2Left);
        assert_eq!(report.power.battery_level, 3);
        seen_buttons |= report.buttons;
        let stick = report.left_stick.expect("left stick present");
        min_x = min_x.min(stick.x);
        max_x = max_x.max(stick.x);
        min_y = min_y.min(stick.y);
        max_y = max_y.max(stick.y);
        assert!(report.right_stick.is_none());
    }

    let expected = Buttons::DPAD_UP
        | Buttons::DPAD_DOWN
        | Buttons::DPAD_LEFT
        | Buttons::DPAD_RIGHT
        | Buttons::L
        | Buttons::ZL
        | Buttons::SL
        | Buttons::SR
        | Buttons::MINUS
        | Buttons::CAPTURE
        | Buttons::L3;
    assert_eq!(seen_buttons, expected);
    assert!(min_x < 1000 && max_x > 3000);
    assert!(min_y < 1000 && max_y > 3000);
}

#[test]
fn jc2r_fixture_covers_all_12_buttons_and_stick_range() {
    let entries = load_fixture(include_str!("../../../fixtures/jc2r_sample.jsonl"));
    assert!(!entries.is_empty());

    let mut seen_buttons = Buttons::empty();
    let (mut min_x, mut max_x, mut min_y, mut max_y) = (u16::MAX, 0u16, u16::MAX, 0u16);

    for (uuid, payload) in entries {
        let report = decode_input_report(uuid, DeviceKind::Unknown, &payload).unwrap();
        assert_eq!(report.kind, DeviceKind::JoyCon2Right);
        assert_eq!(report.power.battery_level, 3);
        seen_buttons |= report.buttons;
        let stick = report.right_stick.expect("right stick present");
        min_x = min_x.min(stick.x);
        max_x = max_x.max(stick.x);
        min_y = min_y.min(stick.y);
        max_y = max_y.max(stick.y);
        assert!(report.left_stick.is_none());
    }

    let expected = Buttons::A
        | Buttons::B
        | Buttons::X
        | Buttons::Y
        | Buttons::R
        | Buttons::ZR
        | Buttons::SL
        | Buttons::SR
        | Buttons::PLUS
        | Buttons::HOME
        | Buttons::C
        | Buttons::R3;
    assert_eq!(seen_buttons, expected);
    assert!(min_x < 1000 && max_x > 3000);
    assert!(min_y < 1000 && max_y > 3000);
}

#[test]
fn procon2_fixture_covers_20_captured_buttons_and_both_sticks() {
    let entries = load_fixture(include_str!("../../../fixtures/procon2_sample.jsonl"));
    assert!(!entries.is_empty());

    let mut seen_buttons = Buttons::empty();
    let (mut l_min_x, mut l_max_x, mut l_min_y, mut l_max_y) = (u16::MAX, 0u16, u16::MAX, 0u16);
    let (mut r_min_x, mut r_max_x, mut r_min_y, mut r_max_y) = (u16::MAX, 0u16, u16::MAX, 0u16);

    for (uuid, payload) in entries {
        let report = decode_input_report(uuid, DeviceKind::Unknown, &payload).unwrap();
        assert_eq!(report.kind, DeviceKind::ProController2);
        assert_eq!(report.power.battery_level, 6);
        seen_buttons |= report.buttons;
        let ls = report.left_stick.expect("left stick present");
        let rs = report.right_stick.expect("right stick present");
        l_min_x = l_min_x.min(ls.x);
        l_max_x = l_max_x.max(ls.x);
        l_min_y = l_min_y.min(ls.y);
        l_max_y = l_max_y.max(ls.y);
        r_min_x = r_min_x.min(rs.x);
        r_max_x = r_max_x.max(rs.x);
        r_min_y = r_min_y.min(rs.y);
        r_max_y = r_max_y.max(rs.y);
    }

    let expected_captured = Buttons::DPAD_UP
        | Buttons::DPAD_DOWN
        | Buttons::DPAD_LEFT
        | Buttons::DPAD_RIGHT
        | Buttons::A
        | Buttons::B
        | Buttons::X
        | Buttons::Y
        | Buttons::L
        | Buttons::ZL
        | Buttons::R
        | Buttons::ZR
        | Buttons::MINUS
        | Buttons::PLUS
        | Buttons::HOME
        | Buttons::CAPTURE
        | Buttons::L3
        | Buttons::R3
        | Buttons::GL
        | Buttons::GR;
    assert_eq!(seen_buttons, expected_captured);
    assert!(l_min_x < 800 && l_max_x > 3400);
    assert!(l_min_y < 800 && l_max_y > 3400);
    assert!(r_min_x < 800 && r_max_x > 3400);
    assert!(r_min_y < 800 && r_max_y > 3400);
}
