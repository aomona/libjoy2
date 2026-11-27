use crate::util::{
    bond_single_if_needed, format_advertisement_mode, id_query_matches, parse_hex_u8,
    print_bond_result, resolve_host_mac, resolve_optional_host_filter,
};
use libjoy2::{
    Button, Buttons, ChordMode, ChordRule, ConnectionState, ControllerConfig, ControllerEvent,
    FeatureMask, GestureConfig, HapticPattern, HdRumble2Actuator, ImuConfig, InputEvent, Joy2Error,
    Joy2Manager, MouseAxisLock, MouseConfig, Orientation, PairConnectionState, PairSide,
    PairedConfig, PairedEvent, PairedJoyCon2, PlayerLedMask, PlayerLedPattern, ScanFilter,
};
use std::time::{Duration, Instant};

pub(crate) struct MonitorOptions {
    pub id: Option<String>,
    pub scan_timeout_secs: u64,
    pub orientation: Orientation,
    pub show_sticks: bool,
    pub enable_double_tap: bool,
    pub auto_reconnect: bool,
    pub wait_wake: bool,
    pub keepalive_secs: Option<u64>,
    pub host_only: bool,
    pub sensors: bool,
    pub imu: bool,
    pub mouse: bool,
    pub mouse_slider: bool,
    pub feature_mask: Option<String>,
    pub leds: Option<String>,
    pub blink_leds: bool,
    pub rumble_preset: Option<String>,
    pub double_tap_rumble: bool,
    pub rumble_tone: Option<f32>,
    pub twist_dial: bool,
    pub imu_interval_ms: u64,
    pub factory_cal: bool,
    pub bond: bool,
    pub host_mac: Option<String>,
}

pub(crate) struct PairOptions {
    pub left_id: Option<String>,
    pub right_id: Option<String>,
    pub scan_timeout_secs: u64,
    pub sensors: bool,
    pub mouse_slider: bool,
    pub factory_cal: bool,
    pub leds: Option<String>,
    pub blink_leds: bool,
    pub double_tap_rumble: bool,
    pub charging_grip: bool,
    pub show_sticks: bool,
    pub imu_interval_ms: u64,
    pub bond: bool,
    pub host_mac: Option<String>,
    pub host_only: bool,
}

struct MonitorDisplay {
    show_sticks: bool,
    show_mouse: bool,
    show_imu: bool,
    imu_interval: Duration,
    last_imu_print: Option<Instant>,
}

struct PairDisplay {
    show_sticks: bool,
    show_mouse: bool,
    show_imu: bool,
    imu_interval: Duration,
    last_left_imu: Option<Instant>,
    last_right_imu: Option<Instant>,
}

pub(crate) async fn cmd_monitor(opts: MonitorOptions) -> Result<(), Joy2Error> {
    let parsed_mask = opts
        .feature_mask
        .as_deref()
        .map(parse_hex_u8)
        .transpose()
        .map_err(Joy2Error::Transport)?
        .map(FeatureMask::from_bits_retain);
    let parsed_leds = opts
        .leds
        .as_deref()
        .map(parse_hex_u8)
        .transpose()
        .map_err(Joy2Error::Transport)?;
    let parsed_rumble = opts
        .rumble_preset
        .as_deref()
        .map(parse_hex_u8)
        .transpose()
        .map_err(Joy2Error::Transport)?;

    let show_imu = opts.sensors || opts.imu || opts.twist_dial || opts.feature_mask.is_some();
    let show_mouse = opts.sensors || opts.mouse || opts.mouse_slider || opts.feature_mask.is_some();
    let active_mask = parsed_mask.or_else(|| (show_imu || show_mouse).then_some(FeatureMask::ALL));
    let bond_host = if opts.bond {
        Some(resolve_host_mac(opts.host_mac.as_deref()).await?)
    } else {
        None
    };
    let allowed_host =
        resolve_optional_host_filter(opts.host_only, bond_host, opts.host_mac.as_deref()).await?;

    let manager = Joy2Manager::new().await?;
    let filter = ScanFilter {
        include_all_ble: opts.id.is_some(),
        target_kinds: None,
        allowed_host,
    };

    println!(
        "Scanning for Switch 2 controller (connecting on detection, up to {}s)...",
        opts.scan_timeout_secs
    );

    let mut cfg = ControllerConfig::default()
        .with_orientation(opts.orientation)
        .with_gesture_config(GestureConfig {
            enable_double_tap: opts.enable_double_tap,
            ..GestureConfig::default()
        });
    if opts.wait_wake {
        cfg = cfg.with_wait_for_wake_reconnect();
    } else if opts.auto_reconnect {
        cfg = cfg.with_auto_reconnect(true);
    }
    if let Some(secs) = opts.keepalive_secs {
        let mask =
            PlayerLedMask::from_bits_retain(parsed_leds.unwrap_or(PlayerLedMask::LED_1.bits()));
        cfg = cfg.with_keepalive(mask, Duration::from_secs(secs.max(1)));
    }

    if opts.twist_dial {
        cfg = cfg.with_imu_config(ImuConfig {
            enable_twist_dial: true,
            ..ImuConfig::default()
        });
    }
    if opts.mouse_slider {
        cfg = cfg.with_mouse_config(MouseConfig {
            axis_lock: MouseAxisLock::AutoDominant,
            enable_slider: true,
            ..MouseConfig::default()
        });
    }
    if let Some(mask) = active_mask {
        cfg = cfg.with_feature_mask(mask);
    }

    // Sample left-hand device chords for all 3 models.
    cfg = cfg
        .with_chord_rule(ChordRule {
            id: 1,
            modifiers: Buttons::ZL,
            trigger: Button::DpadUp,
            mode: ChordMode::DelayedOnRelease,
        })
        .with_chord_rule(ChordRule {
            id: 2,
            modifiers: Buttons::ZL,
            trigger: Button::DpadDown,
            mode: ChordMode::DelayedOnRelease,
        })
        .with_chord_rule(ChordRule {
            id: 3,
            modifiers: Buttons::SL,
            trigger: Button::L,
            mode: ChordMode::DelayedOnRelease,
        })
        .with_chord_rule(ChordRule {
            id: 4,
            modifiers: Buttons::ZR,
            trigger: Button::X,
            mode: ChordMode::DelayedOnRelease,
        })
        .with_chord_rule(ChordRule {
            id: 5,
            modifiers: Buttons::GL,
            trigger: Button::X,
            mode: ChordMode::DelayedOnRelease,
        });

    let requested_id = opts.id.clone();
    let (target, controller, mut events) = manager
        .connect_first_matching(
            filter,
            Duration::from_secs(opts.scan_timeout_secs),
            move |d| id_query_matches(d, requested_id.as_deref()),
            cfg,
        )
        .await?;
    println!(
        "Connecting/connected {} [{}] (adv={})...",
        target.id,
        target.kind,
        format_advertisement_mode(&target)
    );
    if let Some(host) = bond_host {
        bond_single_if_needed(&controller, &target, host).await?;
    }
    let caps = controller.capabilities();
    println!(
        "Connected: {} | orientation={:?} | sticks=({},{}) | leds={} | mouse={} | imu={} | nfc={}",
        controller.kind(),
        opts.orientation,
        caps.has_left_stick,
        caps.has_right_stick,
        caps.player_led_count,
        caps.has_mouse_sensor,
        caps.has_imu,
        caps.has_nfc,
    );
    if let Some(mask) = active_mask {
        println!("Activated feature mask: {:#04x}", mask.bits());
    }
    if opts.blink_leds {
        let mask =
            PlayerLedMask::from_bits_retain(parsed_leds.unwrap_or(PlayerLedMask::LED_1.bits()));
        println!("Blinking player LEDs (mask={:#04x}, 400ms)...", mask.bits());
        controller
            .set_player_led_pattern(PlayerLedPattern::Blink {
                mask,
                off_mask: PlayerLedMask::empty(),
                interval: Duration::from_millis(400),
            })
            .await?;
    } else if let Some(led_mask) = parsed_leds {
        println!("Setting player LEDs (mask={led_mask:#04x})...");
        controller.set_player_leds(led_mask).await?;
    }
    if opts.double_tap_rumble {
        println!("Playing double-tap haptic pattern...");
        controller
            .play_haptic_pattern(HapticPattern::double_tap())
            .await?;
    } else if let Some(sample_id) = parsed_rumble {
        println!("Playing haptic preset (id={sample_id:#04x})...");
        controller.play_haptic_preset(sample_id).await?;
    } else if let Some(hz) = opts.rumble_tone {
        println!("Playing 250ms HD Rumble 2 tone ({hz:.1} Hz)...");
        controller
            .play_hd_rumble_tone(
                HdRumble2Actuator::single(hz, 0.5),
                Duration::from_millis(250),
            )
            .await?;
    }
    if opts.factory_cal {
        let applied = controller.apply_factory_stick_calibration().await?;
        if let Some(left) = applied.left {
            println!(
                "Applied Left factory calibration: center=({}, {}) X=[{}..={}] Y=[{}..={}]",
                left.center_x, left.center_y, left.min_x, left.max_x, left.min_y, left.max_y
            );
        }
        if let Some(right) = applied.right {
            println!(
                "Applied Right factory calibration: center=({}, {}) X=[{}..={}] Y=[{}..={}]",
                right.center_x, right.center_y, right.min_x, right.max_x, right.min_y, right.max_y
            );
        }
    }

    println!("Sample chords active: [1]=ZL+DpadUp [2]=ZL+DpadDown [3]=SL+L [4]=ZR+X [5]=GL+X");
    println!("Monitoring live events... (press Ctrl-C to disconnect)\n");

    let mut display = MonitorDisplay {
        show_sticks: opts.show_sticks,
        show_mouse,
        show_imu,
        imu_interval: Duration::from_millis(opts.imu_interval_ms),
        last_imu_print: None,
    };

    loop {
        tokio::select! {
            _ = tokio::signal::ctrl_c() => {
                println!("\nCtrl-C received; disconnecting cleanly...");
                break;
            }
            res = events.recv() => {
                match res {
                    Ok(ev) => {
                        let is_final = matches!(
                            ev,
                            ControllerEvent::ConnectionStateChanged {
                                to: ConnectionState::Disconnected,
                                ..
                            }
                        ) && !opts.auto_reconnect
                            && !opts.wait_wake;
                        print_monitor_event(&ev, &mut display);
                        if is_final {
                            break;
                        }
                    }
                    Err(tokio::sync::broadcast::error::RecvError::Lagged(n)) => {
                        eprintln!("Warning: event stream lagged by {n} event(s)");
                    }
                    Err(tokio::sync::broadcast::error::RecvError::Closed) => break,
                }
            }
        }
    }

    controller.sleep_and_disconnect().await?;
    println!("Disconnected.");
    Ok(())
}

pub(crate) async fn cmd_pair(opts: PairOptions) -> Result<(), Joy2Error> {
    let parsed_leds = opts
        .leds
        .as_deref()
        .map(parse_hex_u8)
        .transpose()
        .map_err(Joy2Error::Transport)?;
    let bond_host = if opts.bond {
        Some(resolve_host_mac(opts.host_mac.as_deref()).await?)
    } else {
        None
    };
    let allowed_host =
        resolve_optional_host_filter(opts.host_only, bond_host, opts.host_mac.as_deref()).await?;

    let show_sensors = opts.sensors || opts.mouse_slider;
    let manager = Joy2Manager::new().await?;

    let mut half_cfg = ControllerConfig::default();
    if show_sensors {
        half_cfg = half_cfg.with_all_sensors();
    }
    if opts.mouse_slider {
        half_cfg = half_cfg.with_mouse_config(MouseConfig {
            axis_lock: MouseAxisLock::AutoDominant,
            enable_slider: true,
            ..MouseConfig::default()
        });
    }

    let pair_cfg = PairedConfig::default()
        .with_charging_grip(opts.charging_grip)
        .with_chord_rule(ChordRule {
            id: 1,
            modifiers: Buttons::ZL,
            trigger: Button::A,
            mode: ChordMode::DelayedOnRelease,
        })
        .with_chord_rule(ChordRule {
            id: 2,
            modifiers: Buttons::ZL,
            trigger: Button::DpadUp,
            mode: ChordMode::DelayedOnRelease,
        })
        .with_chord_rule(ChordRule {
            id: 3,
            modifiers: Buttons::ZR,
            trigger: Button::X,
            mode: ChordMode::DelayedOnRelease,
        })
        .with_chord_rule(ChordRule {
            id: 4,
            modifiers: Buttons::L,
            trigger: Button::R,
            mode: ChordMode::Immediate,
        });

    println!(
        "Scanning for Joy-Con 2 (L) & (R) (connecting immediately as each appears, up to {}s)...",
        opts.scan_timeout_secs
    );
    let (pair, mut events) = PairedJoyCon2::scan_and_connect_with_host_filter(
        &manager,
        opts.left_id.as_deref(),
        opts.right_id.as_deref(),
        allowed_host,
        Duration::from_secs(opts.scan_timeout_secs),
        half_cfg,
        pair_cfg,
    )
    .await?;

    let caps = pair.capabilities();
    println!(
        "Paired Joy-Con 2 ready | sticks=({},{}) | mouse={} | imu={} | gl_gr={} | nfc={}",
        caps.has_left_stick,
        caps.has_right_stick,
        caps.has_mouse_sensor,
        caps.has_imu,
        caps.buttons.contains(Buttons::GL | Buttons::GR),
        caps.has_nfc,
    );
    if let Some(host) = bond_host {
        let (res_l, res_r) = pair.bond_to_host(host).await?;
        print_bond_result("Left", &res_l);
        print_bond_result("Right", &res_r);
    }

    if opts.blink_leds {
        let mask =
            PlayerLedMask::from_bits_retain(parsed_leds.unwrap_or(PlayerLedMask::LED_1.bits()));
        println!(
            "Blinking player LEDs on both halves (mask={:#04x}, 400ms)...",
            mask.bits()
        );
        pair.set_player_led_pattern(PlayerLedPattern::Blink {
            mask,
            off_mask: PlayerLedMask::empty(),
            interval: Duration::from_millis(400),
        })
        .await?;
    } else if let Some(led_mask) = parsed_leds {
        println!("Setting player LEDs on both halves (mask={led_mask:#04x})...");
        pair.set_player_leds(led_mask).await?;
    }
    if opts.double_tap_rumble {
        println!("Playing double-tap haptic pattern on both halves...");
        pair.play_haptic_pattern(HapticPattern::double_tap())
            .await?;
    }
    if opts.factory_cal {
        let applied = pair.apply_factory_stick_calibrations().await?;
        if let Some(left) = applied.left {
            println!(
                "Applied Left factory calibration: center=({}, {}) X=[{}..={}] Y=[{}..={}]",
                left.center_x, left.center_y, left.min_x, left.max_x, left.min_y, left.max_y
            );
        }
        if let Some(right) = applied.right {
            println!(
                "Applied Right factory calibration: center=({}, {}) X=[{}..={}] Y=[{}..={}]",
                right.center_x, right.center_y, right.min_x, right.max_x, right.min_y, right.max_y
            );
        }
    }

    println!("Cross-half chords active: [1]=ZL+A [2]=ZL+DpadUp [3]=ZR+X [4]=L+R");
    println!("Monitoring paired L+R events... (press Ctrl-C to sleep & disconnect)\n");

    let mut display = PairDisplay {
        show_sticks: opts.show_sticks,
        show_mouse: show_sensors,
        show_imu: show_sensors,
        imu_interval: Duration::from_millis(opts.imu_interval_ms),
        last_left_imu: None,
        last_right_imu: None,
    };

    loop {
        tokio::select! {
            _ = tokio::signal::ctrl_c() => {
                println!("\nCtrl-C received; putting both halves to sleep cleanly...");
                break;
            }
            res = events.recv() => {
                match res {
                    Ok(ev) => {
                        let is_final = matches!(
                            ev,
                            PairedEvent::ConnectionStateChanged {
                                to: PairConnectionState::Disconnected,
                                ..
                            }
                        );
                        print_pair_event(&ev, &mut display);
                        if is_final {
                            break;
                        }
                    }
                    Err(tokio::sync::broadcast::error::RecvError::Lagged(n)) => {
                        eprintln!("Warning: pair event stream lagged by {n} event(s)");
                    }
                    Err(tokio::sync::broadcast::error::RecvError::Closed) => break,
                }
            }
        }
    }

    pair.sleep_and_disconnect().await?;
    println!("Paired session disconnected.");
    Ok(())
}

fn print_monitor_event(ev: &ControllerEvent, display: &mut MonitorDisplay) {
    match ev {
        ControllerEvent::ConnectionStateChanged { from, to } => {
            println!("[STATE] {from:?} -> {to:?}");
        }
        ControllerEvent::PowerUpdated(p) => {
            println!(
                "[POWER] level={}/9 charging={} external_power={} (raw={:#04x})",
                p.battery_level, p.charging, p.external_power, p.raw
            );
        }
        ControllerEvent::Input(input_ev) => print_input_event(
            input_ev,
            "",
            display.show_sticks,
            display.show_mouse,
            display.show_imu,
            display.imu_interval,
            &mut display.last_imu_print,
        ),
        _ => {}
    }
}

fn print_pair_event(ev: &PairedEvent, display: &mut PairDisplay) {
    match ev {
        PairedEvent::ConnectionStateChanged { from, to } => {
            println!("[PAIR-STATE] {from:?} -> {to:?}");
        }
        PairedEvent::HalfConnectionStateChanged { side, from, to } => {
            println!("[HALF-STATE] {side:?}: {from:?} -> {to:?}");
        }
        PairedEvent::HalfPowerUpdated { side, power } => {
            println!(
                "[HALF-POWER] {side:?}: level={}/9 charging={} external_power={} (raw={:#04x})",
                power.battery_level, power.charging, power.external_power, power.raw
            );
        }
        PairedEvent::HalfFailsafeReset {
            side,
            released_buttons,
            ..
        } => {
            println!("[HALF-FAILSAFE] {side:?}: released={released_buttons:?}");
        }
        PairedEvent::Input(input_ev) => {
            let mut dummy = None;
            print_input_event(
                input_ev,
                "",
                display.show_sticks,
                false,
                false,
                display.imu_interval,
                &mut dummy,
            );
        }
        PairedEvent::SideSensor { side, event } => {
            let (prefix, last_imu) = match side {
                PairSide::Left => ("L-", &mut display.last_left_imu),
                PairSide::Right => ("R-", &mut display.last_right_imu),
            };
            print_input_event(
                event,
                prefix,
                display.show_sticks,
                display.show_mouse,
                display.show_imu,
                display.imu_interval,
                last_imu,
            );
        }
        _ => {}
    }
}

fn print_input_event(
    input_ev: &InputEvent,
    prefix: &str,
    show_sticks: bool,
    show_mouse: bool,
    show_imu: bool,
    imu_interval: Duration,
    last_imu_print: &mut Option<Instant>,
) {
    match input_ev {
        InputEvent::ButtonGesture(g) => {
            println!(
                "[{prefix}BTN]   {:?} -> {:?} (modifiers={:?})",
                g.button, g.gesture, g.active_modifiers
            );
        }
        InputEvent::ChordTriggered(c) => {
            println!(
                "[{prefix}CHORD] rule#{} {:?} + {:?}",
                c.rule_id, c.modifiers, c.trigger
            );
        }
        InputEvent::StickDirection8Changed {
            side,
            previous,
            current,
        } => {
            println!("[{prefix}DIR8]  {side:?}: {previous:?} -> {current:?}");
        }
        InputEvent::StickDial { event, .. } => {
            if event.notch_steps != 0 || show_sticks {
                println!(
                    "[{prefix}DIAL]  {:?}: notches={:+} delta={:+.3}rad",
                    event.stick, event.notch_steps, event.delta_rad
                );
            }
        }
        InputEvent::StickMoved { side, state } if show_sticks => {
            println!(
                "[{prefix}STICK] {side:?}: norm=({:+.2},{:+.2}) mag={:.2} raw=({},{})",
                state.normalized.x,
                state.normalized.y,
                state.polar.magnitude,
                state.raw.x,
                state.raw.y
            );
        }
        InputEvent::MouseSurfaceChanged { on_surface, .. } if show_mouse => {
            println!("[{prefix}SURF]  on_surface={on_surface}");
        }
        InputEvent::MouseMoved(m) if show_mouse => {
            println!(
                "[{prefix}MOUSE] dx={:+.1} dy={:+.1} raw=({:+},{:+}) surf={:#04x}",
                m.dx, m.dy, m.raw_dx, m.raw_dy, m.surface_quality
            );
        }
        InputEvent::MouseSlider(s) if show_mouse => {
            println!(
                "[{prefix}SLIDER] {:?}: delta={:+.1} steps={:+}",
                s.axis, s.delta, s.steps
            );
        }
        InputEvent::ImuUpdated(imu)
            if show_imu && last_imu_print.is_none_or(|t| t.elapsed() >= imu_interval) =>
        {
            *last_imu_print = Some(Instant::now());
            println!(
                "[{prefix}IMU]   dt={}ms rpy=({:+6.1},{:+6.1},{:+6.1})deg acc=({:+.2},{:+.2},{:+.2})g gyro=({:+6.1},{:+6.1},{:+6.1})dps tilt={:?}",
                imu.delta_ms,
                imu.euler.roll_deg,
                imu.euler.pitch_deg,
                imu.euler.yaw_deg,
                imu.accel_g.x,
                imu.accel_g.y,
                imu.accel_g.z,
                imu.gyro_dps.x,
                imu.gyro_dps.y,
                imu.gyro_dps.z,
                imu.tilt,
            );
        }
        InputEvent::ImuGesture(g) if show_imu => {
            println!("[{prefix}IMU-G] {:?}", g.kind);
        }
        InputEvent::FailsafeReset {
            released_buttons, ..
        } => {
            println!("[{prefix}FAILSAFE] released_buttons={released_buttons:?}");
        }
        _ => {}
    }
}
