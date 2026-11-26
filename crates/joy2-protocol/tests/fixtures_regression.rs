use joy2_protocol::{Buttons, DeviceKind, decode_input_report};
use serde::Deserialize;
use uuid::Uuid;

#[derive(Deserialize)]
struct FixtureLine {
    direction: String,
    characteristic: Uuid,
    payload_hex: String,
}

fn load_fixture(raw: &str) -> Vec<(Uuid, Vec<u8>)> {
    raw.lines()
        .filter(|l| !l.trim().is_empty())
        .filter_map(|line| {
            let parsed: FixtureLine = serde_json::from_str(line).expect("valid fixture json line");
            if parsed.direction != "rx" {
                return None;
            }
            let bytes = hex::decode(&parsed.payload_hex).expect("valid hex payload");
            Some((parsed.characteristic, bytes))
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

#[test]
fn procon2_sensors_fixture_decodes_motion_blocks_and_delta_ms() {
    let entries = load_fixture(include_str!(
        "../../../fixtures/procon2_sensors_sample.jsonl"
    ));
    assert!(!entries.is_empty());

    let mut pre_active_count = 0usize;
    let mut active_count = 0usize;
    let mut saw_normal_dt = false;
    let mut saw_dropped_dt = false;
    let mut accel_mags = Vec::new();
    let mut prev_ts: Option<u16> = None;

    for (uuid, payload) in entries {
        let report = decode_input_report(uuid, DeviceKind::Unknown, &payload).unwrap();
        assert_eq!(report.kind, DeviceKind::ProController2);
        assert!(report.mouse.is_none());

        if report.sensor_flags == 0x30 {
            pre_active_count += 1;
            assert!(report.motion.is_none());
            prev_ts = None;
        } else {
            assert_eq!(report.sensor_flags, 0x38);
            let motion = report.motion.expect("active motion block");
            assert_eq!(motion.format, 0x0F);
            active_count += 1;

            let a0 = motion.samples[0].accel;
            let mag =
                ((a0[0] as f64).powi(2) + (a0[1] as f64).powi(2) + (a0[2] as f64).powi(2)).sqrt();
            accel_mags.push(mag);

            if let Some(pts) = prev_ts {
                let actual_dt = motion.timestamp_ms.wrapping_sub(pts) & 0x0FFF;
                if actual_dt <= 60 {
                    assert_eq!(motion.delta_ms, actual_dt);
                    if (28..=30).contains(&motion.delta_ms) {
                        saw_normal_dt = true;
                    }
                    if (57..=58).contains(&motion.delta_ms) {
                        saw_dropped_dt = true;
                    }
                }
            }
            prev_ts = Some(motion.timestamp_ms);
        }
    }

    assert!(pre_active_count >= 2);
    assert!(active_count >= 35);
    assert!(saw_normal_dt);
    assert!(saw_dropped_dt);

    accel_mags.sort_by(f64::total_cmp);
    let median_mag = accel_mags[accel_mags.len() / 2];
    assert!(
        (3500.0..=4700.0).contains(&median_mag),
        "unexpected median |a0|: {median_mag}"
    );
}

#[test]
fn jc2l_mouse_and_motion_fixture_decodes_at_0x0e_offset() {
    let entries = load_fixture(include_str!("../../../fixtures/jc2l_mouse_sample.jsonl"));
    assert!(!entries.is_empty());

    let mut idle_count = 0usize;
    let mut active_count = 0usize;
    let mut saw_on_desk_motion = false;
    let mut saw_lifted = false;
    let mut saw_normal_dt = false;
    let mut saw_dropped_dt = false;
    let mut accel_mags = Vec::new();
    let mut prev_ts: Option<u16> = None;

    for (uuid, payload) in entries {
        let report = decode_input_report(uuid, DeviceKind::Unknown, &payload).unwrap();
        assert_eq!(report.kind, DeviceKind::JoyCon2Left);
        assert!(report.nfc_status.is_none());

        if report.sensor_flags == 0x30 {
            idle_count += 1;
            assert!(report.mouse.is_none());
            assert!(report.motion.is_none());
            prev_ts = None;
        } else {
            assert_eq!(report.sensor_flags, 0x38);
            active_count += 1;
            let mouse = report.mouse.expect("active JC2L mouse");
            if mouse.is_on_surface() && (mouse.dx != 0 || mouse.dy != 0) {
                saw_on_desk_motion = true;
            }
            if !mouse.is_on_surface() {
                saw_lifted = true;
            }

            let motion = report.motion.expect("JC2L motion block at 0x0E/0x0F");
            assert_eq!(motion.format, 0x0F);
            let a0 = motion.samples[0].accel;
            accel_mags.push(
                ((a0[0] as f64).powi(2) + (a0[1] as f64).powi(2) + (a0[2] as f64).powi(2)).sqrt(),
            );

            if let Some(pts) = prev_ts {
                let actual_dt = motion.timestamp_ms.wrapping_sub(pts) & 0x0FFF;
                if actual_dt <= 60 {
                    assert_eq!(motion.delta_ms, actual_dt);
                    if (28..=30).contains(&motion.delta_ms) {
                        saw_normal_dt = true;
                    }
                    if (57..=58).contains(&motion.delta_ms) {
                        saw_dropped_dt = true;
                    }
                }
            }
            prev_ts = Some(motion.timestamp_ms);
        }
    }

    assert!(idle_count >= 2);
    assert!(active_count >= 30);
    assert!(saw_on_desk_motion);
    assert!(saw_lifted);
    assert!(saw_normal_dt);
    assert!(saw_dropped_dt);

    accel_mags.sort_by(f64::total_cmp);
    let median_mag = accel_mags[accel_mags.len() / 2];
    assert!(
        (3500.0..=4700.0).contains(&median_mag),
        "unexpected JC2L median |a0|: {median_mag}"
    );
}

#[test]
fn jc2r_mouse_and_motion_fixture_decodes_at_0x0f_offset() {
    let entries = load_fixture(include_str!("../../../fixtures/jc2r_mouse_sample.jsonl"));
    assert!(!entries.is_empty());

    let mut idle_count = 0usize;
    let mut active_count = 0usize;
    let mut saw_on_desk_motion = false;
    let mut saw_lifted = false;
    let mut saw_normal_dt = false;
    let mut saw_dropped_dt = false;
    let mut accel_mags = Vec::new();
    let mut prev_ts: Option<u16> = None;

    for (uuid, payload) in entries {
        let report = decode_input_report(uuid, DeviceKind::Unknown, &payload).unwrap();
        assert_eq!(report.kind, DeviceKind::JoyCon2Right);
        assert_eq!(report.nfc_status, Some(0x00));

        if report.sensor_flags == 0x30 {
            idle_count += 1;
            assert!(report.mouse.is_none());
            assert!(report.motion.is_none());
            prev_ts = None;
        } else {
            assert_eq!(report.sensor_flags, 0x38);
            active_count += 1;
            let mouse = report.mouse.expect("active JC2R mouse");
            if mouse.is_on_surface() && (mouse.dx != 0 || mouse.dy != 0) {
                saw_on_desk_motion = true;
            }
            if !mouse.is_on_surface() {
                saw_lifted = true;
            }

            let motion = report.motion.expect("JC2R motion block at 0x0F/0x10");
            assert_eq!(motion.format, 0x0F);
            let a0 = motion.samples[0].accel;
            accel_mags.push(
                ((a0[0] as f64).powi(2) + (a0[1] as f64).powi(2) + (a0[2] as f64).powi(2)).sqrt(),
            );

            if let Some(pts) = prev_ts {
                let actual_dt = motion.timestamp_ms.wrapping_sub(pts) & 0x0FFF;
                if actual_dt <= 60 {
                    assert_eq!(motion.delta_ms, actual_dt);
                    if (28..=30).contains(&motion.delta_ms) {
                        saw_normal_dt = true;
                    }
                    if (57..=58).contains(&motion.delta_ms) {
                        saw_dropped_dt = true;
                    }
                }
            }
            prev_ts = Some(motion.timestamp_ms);
        }
    }

    assert!(idle_count >= 2);
    assert!(active_count >= 30);
    assert!(saw_on_desk_motion);
    assert!(saw_lifted);
    assert!(saw_normal_dt);
    assert!(saw_dropped_dt);

    accel_mags.sort_by(f64::total_cmp);
    let median_mag = accel_mags[accel_mags.len() / 2];
    assert!(
        (3500.0..=4700.0).contains(&median_mag),
        "unexpected JC2R median |a0|: {median_mag}"
    );
}
