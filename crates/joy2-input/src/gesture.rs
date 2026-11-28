//! Virtual-clock button gesture state machine (debounce, short/long press, double-tap, auto-repeat).

use joy2_protocol::{Button, Buttons};

/// Timing parameters for button gesture recognition.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct GestureConfig {
    /// Contact debounce duration (`0` disables debouncing).
    pub debounce_ms: u32,
    /// Duration required to emit [`ButtonGestureKind::LongPressed`].
    pub long_press_ms: u32,
    /// Window after short release in which a second press counts as [`ButtonGestureKind::DoubleTapped`].
    pub double_tap_window_ms: u32,
    /// Enables double-tap detection (adds `double_tap_window_ms` latency to `ShortPressed`).
    pub enable_double_tap: bool,
    /// Delay after press before [`ButtonGestureKind::Repeated`] starts firing (`0` disables auto-repeat).
    pub repeat_initial_delay_ms: u32,
    /// Interval between consecutive [`ButtonGestureKind::Repeated`] events.
    pub repeat_interval_ms: u32,
}

impl Default for GestureConfig {
    fn default() -> Self {
        Self {
            debounce_ms: 0,
            long_press_ms: 500,
            double_tap_window_ms: 280,
            enable_double_tap: false,
            repeat_initial_delay_ms: 450,
            repeat_interval_ms: 80,
        }
    }
}

/// High-level gesture classification emitted for physical button interactions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[non_exhaustive]
pub enum ButtonGestureKind {
    Pressed,
    Released,
    ShortPressed,
    LongPressed,
    DoubleTapped,
    Repeated { count: u32 },
}

/// Gesture event emitted by [`ButtonGestureEngine`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ButtonGestureEvent {
    pub button: Button,
    pub gesture: ButtonGestureKind,
    pub active_modifiers: Buttons,
    pub timestamp_us: u64,
}

#[derive(Debug, Clone, Copy, Default)]
struct PerButtonState {
    raw_pressed: bool,
    debounced_pressed: bool,
    pending_raw_deadline_us: Option<u64>,
    pressed_at_us: Option<u64>,
    long_fired: bool,
    repeat_count: u32,
    next_repeat_us: Option<u64>,
    pending_single_tap_deadline_us: Option<u64>,
    skip_short_on_release: bool,
}

/// Virtual-clock gesture engine tracking all 23 physical [`Button`]s.
#[derive(Debug, Clone)]
pub struct ButtonGestureEngine {
    config: GestureConfig,
    states: [PerButtonState; 23],
}

impl ButtonGestureEngine {
    #[must_use]
    pub fn new(config: GestureConfig) -> Self {
        Self {
            config,
            states: [PerButtonState::default(); 23],
        }
    }

    /// Updates gesture timing configuration while preserving active button states.
    pub fn update_config(&mut self, config: GestureConfig) {
        self.config = config;
        let repeat_disabled =
            self.config.repeat_initial_delay_ms == 0 || self.config.repeat_interval_ms == 0;
        let double_tap_disabled =
            !self.config.enable_double_tap || self.config.double_tap_window_ms == 0;
        let debounce_disabled = self.config.debounce_ms == 0;
        for st in &mut self.states {
            if repeat_disabled {
                st.next_repeat_us = None;
            }
            if double_tap_disabled {
                st.pending_single_tap_deadline_us = None;
            }
            if debounce_disabled {
                st.pending_raw_deadline_us = None;
            }
        }
    }

    /// Returns bitmask of all buttons currently in the debounced-pressed state.
    #[must_use]
    pub fn debounced_buttons(&self) -> Buttons {
        let mut out = Buttons::empty();
        for (idx, &btn) in Button::ALL.iter().enumerate() {
            if self.states[idx].debounced_pressed {
                out |= btn.as_flag();
            }
        }
        out
    }

    /// Advances time-based timers up to `now_us` and applies new button state `buttons`.
    pub fn update(
        &mut self,
        now_us: u64,
        buttons: Buttons,
        suppressed_short: Buttons,
    ) -> Vec<ButtonGestureEvent> {
        let prev_buttons = self.debounced_buttons();
        let mut events = self.tick(now_us, prev_buttons);

        for (idx, &btn) in Button::ALL.iter().enumerate() {
            let flag = btn.as_flag();
            let raw_now = buttons.contains(flag);
            let suppress_this = suppressed_short.contains(flag);
            let st = &mut self.states[idx];

            if self.config.debounce_ms == 0 {
                st.raw_pressed = raw_now;
                st.pending_raw_deadline_us = None;
                if raw_now != st.debounced_pressed {
                    Self::apply_debounced_transition(
                        &self.config,
                        btn,
                        st,
                        now_us,
                        raw_now,
                        buttons,
                        suppress_this,
                        &mut events,
                    );
                }
            } else if raw_now != st.raw_pressed {
                st.raw_pressed = raw_now;
                if raw_now != st.debounced_pressed {
                    st.pending_raw_deadline_us =
                        Some(now_us.saturating_add(u64::from(self.config.debounce_ms) * 1_000));
                } else {
                    st.pending_raw_deadline_us = None;
                }
            }
        }

        events
    }

    /// Evaluates expired timers (debounce settle, long press, auto-repeat, double-tap window) at `now_us`.
    pub fn tick(&mut self, now_us: u64, active_buttons: Buttons) -> Vec<ButtonGestureEvent> {
        let mut events = Vec::new();
        for (idx, &btn) in Button::ALL.iter().enumerate() {
            let st = &mut self.states[idx];

            if let Some(deadline) = st.pending_raw_deadline_us
                && now_us >= deadline
            {
                st.pending_raw_deadline_us = None;
                let target = st.raw_pressed;
                if target != st.debounced_pressed {
                    Self::apply_debounced_transition(
                        &self.config,
                        btn,
                        st,
                        deadline,
                        target,
                        active_buttons,
                        false,
                        &mut events,
                    );
                }
            }

            if let Some(tap_deadline) = st.pending_single_tap_deadline_us
                && now_us >= tap_deadline
            {
                st.pending_single_tap_deadline_us = None;
                events.push(ButtonGestureEvent {
                    button: btn,
                    gesture: ButtonGestureKind::ShortPressed,
                    active_modifiers: active_buttons,
                    timestamp_us: tap_deadline,
                });
            }

            if st.debounced_pressed
                && !st.long_fired
                && self.config.long_press_ms > 0
                && let Some(pressed_at) = st.pressed_at_us
            {
                let long_at =
                    pressed_at.saturating_add(u64::from(self.config.long_press_ms) * 1_000);
                if now_us >= long_at {
                    st.long_fired = true;
                    events.push(ButtonGestureEvent {
                        button: btn,
                        gesture: ButtonGestureKind::LongPressed,
                        active_modifiers: active_buttons.difference(btn.as_flag()),
                        timestamp_us: long_at,
                    });
                }
            }

            while st.debounced_pressed
                && self.config.repeat_initial_delay_ms > 0
                && self.config.repeat_interval_ms > 0
                && let Some(repeat_at) = st.next_repeat_us
                && now_us >= repeat_at
            {
                st.repeat_count += 1;
                events.push(ButtonGestureEvent {
                    button: btn,
                    gesture: ButtonGestureKind::Repeated {
                        count: st.repeat_count,
                    },
                    active_modifiers: active_buttons.difference(btn.as_flag()),
                    timestamp_us: repeat_at,
                });
                st.next_repeat_us = Some(
                    repeat_at.saturating_add(u64::from(self.config.repeat_interval_ms) * 1_000),
                );
            }
        }
        events
    }

    /// Returns the earliest upcoming timer deadline (`timestamp_us`) across all buttons.
    #[must_use]
    pub fn next_deadline_us(&self) -> Option<u64> {
        let mut min_deadline: Option<u64> = None;
        let mut consider = |candidate: Option<u64>| {
            if let Some(ts) = candidate {
                min_deadline = Some(min_deadline.map_or(ts, |cur| cur.min(ts)));
            }
        };

        for st in &self.states {
            consider(st.pending_raw_deadline_us);
            consider(st.pending_single_tap_deadline_us);
            if st.debounced_pressed {
                if !st.long_fired
                    && self.config.long_press_ms > 0
                    && let Some(pressed_at) = st.pressed_at_us
                {
                    consider(Some(
                        pressed_at.saturating_add(u64::from(self.config.long_press_ms) * 1_000),
                    ));
                }
                if self.config.repeat_initial_delay_ms > 0 && self.config.repeat_interval_ms > 0 {
                    consider(st.next_repeat_us);
                }
            }
        }
        min_deadline
    }

    /// Forces all currently pressed buttons to release cleanly on disconnect failsafe.
    pub fn force_release_all(&mut self, now_us: u64) -> Vec<ButtonGestureEvent> {
        let mut events = Vec::new();
        for (idx, &btn) in Button::ALL.iter().enumerate() {
            let st = &mut self.states[idx];
            let was_pressed = st.debounced_pressed;
            *st = PerButtonState::default();
            if was_pressed {
                events.push(ButtonGestureEvent {
                    button: btn,
                    gesture: ButtonGestureKind::Released,
                    active_modifiers: Buttons::empty(),
                    timestamp_us: now_us,
                });
            }
        }
        events
    }

    #[allow(clippy::too_many_arguments)]
    fn apply_debounced_transition(
        cfg: &GestureConfig,
        btn: Button,
        st: &mut PerButtonState,
        now_us: u64,
        pressed: bool,
        active_buttons: Buttons,
        suppress_short: bool,
        events: &mut Vec<ButtonGestureEvent>,
    ) {
        st.debounced_pressed = pressed;
        let modifiers = active_buttons.difference(btn.as_flag());

        if pressed {
            st.pressed_at_us = Some(now_us);
            st.long_fired = false;
            st.repeat_count = 0;
            st.next_repeat_us = if cfg.repeat_initial_delay_ms > 0 && cfg.repeat_interval_ms > 0 {
                Some(now_us.saturating_add(u64::from(cfg.repeat_initial_delay_ms) * 1_000))
            } else {
                None
            };

            events.push(ButtonGestureEvent {
                button: btn,
                gesture: ButtonGestureKind::Pressed,
                active_modifiers: modifiers,
                timestamp_us: now_us,
            });

            if cfg.enable_double_tap && st.pending_single_tap_deadline_us.take().is_some() {
                st.skip_short_on_release = true;
                events.push(ButtonGestureEvent {
                    button: btn,
                    gesture: ButtonGestureKind::DoubleTapped,
                    active_modifiers: modifiers,
                    timestamp_us: now_us,
                });
            } else {
                st.skip_short_on_release = false;
            }
        } else {
            let should_short = !st.long_fired && !st.skip_short_on_release && !suppress_short;
            st.pressed_at_us = None;
            st.next_repeat_us = None;
            st.long_fired = false;
            st.repeat_count = 0;
            st.skip_short_on_release = false;

            events.push(ButtonGestureEvent {
                button: btn,
                gesture: ButtonGestureKind::Released,
                active_modifiers: modifiers,
                timestamp_us: now_us,
            });

            if should_short {
                if cfg.enable_double_tap && cfg.double_tap_window_ms > 0 {
                    st.pending_single_tap_deadline_us =
                        Some(now_us.saturating_add(u64::from(cfg.double_tap_window_ms) * 1_000));
                } else {
                    events.push(ButtonGestureEvent {
                        button: btn,
                        gesture: ButtonGestureKind::ShortPressed,
                        active_modifiers: modifiers,
                        timestamp_us: now_us,
                    });
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn short_press_long_press_and_auto_repeat_fire_deterministically() {
        let mut engine = ButtonGestureEngine::new(GestureConfig {
            debounce_ms: 0,
            long_press_ms: 500,
            double_tap_window_ms: 250,
            enable_double_tap: false,
            repeat_initial_delay_ms: 400,
            repeat_interval_ms: 100,
        });

        // Short tap (100ms) -> Pressed, Released, ShortPressed
        let ev1 = engine.update(0, Buttons::A, Buttons::empty());
        assert_eq!(ev1.len(), 1);
        assert_eq!(ev1[0].gesture, ButtonGestureKind::Pressed);

        let ev2 = engine.update(100_000, Buttons::empty(), Buttons::empty());
        assert_eq!(
            ev2.iter().map(|e| e.gesture).collect::<Vec<_>>(),
            vec![ButtonGestureKind::Released, ButtonGestureKind::ShortPressed]
        );

        // Long hold (650ms) -> Pressed, Repeated(1) at 400ms, LongPressed at 500ms, Repeated(2) at 500ms, Repeated(3) at 600ms
        let _ = engine.update(1_000_000, Buttons::L, Buttons::empty());
        assert_eq!(engine.next_deadline_us(), Some(1_400_000));
        let ticked = engine.tick(1_650_000, Buttons::L);
        let kinds: Vec<ButtonGestureKind> = ticked.iter().map(|e| e.gesture).collect();
        assert_eq!(
            kinds,
            vec![
                ButtonGestureKind::LongPressed,
                ButtonGestureKind::Repeated { count: 1 },
                ButtonGestureKind::Repeated { count: 2 },
                ButtonGestureKind::Repeated { count: 3 },
            ]
        );

        // Release at 1_680_000 (after long press & 3 repeats, before 4th at 1_700_000) -> Released only
        let rel = engine.update(1_680_000, Buttons::empty(), Buttons::empty());
        assert_eq!(
            rel.iter().map(|e| e.gesture).collect::<Vec<_>>(),
            vec![ButtonGestureKind::Released]
        );
    }

    #[test]
    fn double_tap_and_debounce_work() {
        let mut engine = ButtonGestureEngine::new(GestureConfig {
            debounce_ms: 20,
            long_press_ms: 500,
            double_tap_window_ms: 250,
            enable_double_tap: true,
            repeat_initial_delay_ms: 0,
            repeat_interval_ms: 0,
        });

        // 5ms bounce ignored
        assert!(engine.update(0, Buttons::B, Buttons::empty()).is_empty());
        assert!(
            engine
                .update(5_000, Buttons::empty(), Buttons::empty())
                .is_empty()
        );

        // Stable press (25ms -> settles at 20ms after 25ms = 45ms)
        assert!(
            engine
                .update(25_000, Buttons::B, Buttons::empty())
                .is_empty()
        );
        let settled = engine.tick(45_000, Buttons::B);
        assert_eq!(settled[0].gesture, ButtonGestureKind::Pressed);

        // Release at 80ms -> settles at 100ms
        assert!(
            engine
                .update(80_000, Buttons::empty(), Buttons::empty())
                .is_empty()
        );
        let rel1 = engine.tick(100_000, Buttons::empty());
        assert_eq!(rel1[0].gesture, ButtonGestureKind::Released);

        // Second tap within 250ms window -> DoubleTapped
        assert!(
            engine
                .update(180_000, Buttons::B, Buttons::empty())
                .is_empty()
        );
        let tap2 = engine.tick(200_000, Buttons::B);
        assert_eq!(
            tap2.iter().map(|e| e.gesture).collect::<Vec<_>>(),
            vec![ButtonGestureKind::Pressed, ButtonGestureKind::DoubleTapped]
        );
    }
}
