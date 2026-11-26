//! Disconnect failsafe state tracking (`FailsafeTracker`).

use joy2_protocol::Buttons;

/// Tracks active inputs so a sudden disconnect can guarantee clean release events.
#[derive(Debug, Clone, Default)]
pub struct FailsafeTracker {
    active_buttons: Buttons,
    left_stick_active: bool,
    right_stick_active: bool,
}

/// Summary of inputs forcibly cleared by [`FailsafeTracker::reset`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FailsafeSummary {
    pub released_buttons: Buttons,
    pub left_stick_reset: bool,
    pub right_stick_reset: bool,
}

impl FailsafeTracker {
    #[must_use]
    pub const fn new() -> Self {
        Self {
            active_buttons: Buttons::empty(),
            left_stick_active: false,
            right_stick_active: false,
        }
    }

    /// Records the latest active buttons and non-neutral stick flags.
    pub fn observe(&mut self, buttons: Buttons, left_non_neutral: bool, right_non_neutral: bool) {
        self.active_buttons = buttons;
        self.left_stick_active = left_non_neutral;
        self.right_stick_active = right_non_neutral;
    }

    /// Clears all tracked active inputs and returns what had to be released.
    pub fn reset(&mut self) -> FailsafeSummary {
        let summary = FailsafeSummary {
            released_buttons: self.active_buttons,
            left_stick_reset: self.left_stick_active,
            right_stick_reset: self.right_stick_active,
        };
        self.active_buttons = Buttons::empty();
        self.left_stick_active = false;
        self.right_stick_active = false;
        summary
    }
}
