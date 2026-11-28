//! Modifier and multi-button chord detection (`ChordEngine`).

use joy2_protocol::{Button, Buttons};

/// Controls whether modifier release short-presses are suppressed when combined in a chord.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum ChordMode {
    /// Fires chord immediately on trigger press without consuming modifier short-presses.
    Immediate,
    /// Suppresses standalone `ShortPressed` on modifiers (and trigger) once a chord fires.
    #[default]
    DelayedOnRelease,
}

/// Declarative chord combination rule (`modifiers + trigger`).
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ChordRule {
    pub id: u32,
    pub modifiers: Buttons,
    pub trigger: Button,
    pub mode: ChordMode,
}

/// Event emitted when a [`ChordRule`] matches a newly pressed trigger button.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ChordEvent {
    pub rule_id: u32,
    pub modifiers: Buttons,
    pub trigger: Button,
    pub timestamp_us: u64,
}

/// Evaluates [`ChordRule`]s against transitions of [`Buttons`].
#[derive(Debug, Clone, Default)]
pub struct ChordEngine {
    rules: Vec<ChordRule>,
    prev_buttons: Buttons,
    consumed_short: Buttons,
}

impl ChordEngine {
    #[must_use]
    pub fn new(rules: Vec<ChordRule>) -> Self {
        Self {
            rules,
            prev_buttons: Buttons::empty(),
            consumed_short: Buttons::empty(),
        }
    }

    /// Replaces chord detection rules while preserving tracked button and suppression state.
    pub fn update_rules(&mut self, rules: Vec<ChordRule>) {
        self.rules = rules;
    }

    /// Evaluates button transitions and returns matched chord events plus buttons
    /// whose standalone `ShortPressed` should be suppressed on this release.
    pub fn update(&mut self, now_us: u64, curr_buttons: Buttons) -> (Vec<ChordEvent>, Buttons) {
        let newly_pressed = curr_buttons.difference(self.prev_buttons);
        let newly_released = self.prev_buttons.difference(curr_buttons);
        self.prev_buttons = curr_buttons;

        let mut events = Vec::new();
        for rule in &self.rules {
            let trigger_flag = rule.trigger.as_flag();
            if rule.modifiers.is_empty() || rule.modifiers.contains(trigger_flag) {
                continue;
            }
            if newly_pressed.contains(trigger_flag) && curr_buttons.contains(rule.modifiers) {
                events.push(ChordEvent {
                    rule_id: rule.id,
                    modifiers: rule.modifiers,
                    trigger: rule.trigger,
                    timestamp_us: now_us,
                });
                self.consumed_short |= trigger_flag;
                if rule.mode == ChordMode::DelayedOnRelease {
                    self.consumed_short |= rule.modifiers;
                }
            }
        }

        let suppress_now = self.consumed_short & newly_released;
        self.consumed_short.remove(newly_released);
        (events, suppress_now)
    }

    /// Resets chord tracking on disconnect.
    pub fn reset(&mut self) {
        self.prev_buttons = Buttons::empty();
        self.consumed_short = Buttons::empty();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn chord_fires_and_suppresses_modifier_short_press_in_delayed_mode() {
        let mut engine = ChordEngine::new(vec![ChordRule {
            id: 42,
            modifiers: Buttons::ZL,
            trigger: Button::DpadUp,
            mode: ChordMode::DelayedOnRelease,
        }]);

        let (ev1, sup1) = engine.update(0, Buttons::ZL);
        assert!(ev1.is_empty() && sup1.is_empty());

        let (ev2, _) = engine.update(50_000, Buttons::ZL | Buttons::DPAD_UP);
        assert_eq!(ev2.len(), 1);
        assert_eq!(ev2[0].rule_id, 42);

        let (_, sup3) = engine.update(100_000, Buttons::ZL);
        assert!(sup3.contains(Buttons::DPAD_UP));

        let (_, sup4) = engine.update(150_000, Buttons::empty());
        assert!(sup4.contains(Buttons::ZL));
    }
}
