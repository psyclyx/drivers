//! EUD status translation. linux: eud.c usb_attach_detach,
//! chgr_enable_disable and eud_event_notifier.
use crate::regs::{Control, Interrupt};

/// Current requested by the mux. It has no authority to raise any
/// other voter's limit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Input {
    /// Install a zero-current input limit.
    Suspend,
    /// Withdraw the EUD limit.
    Release,
}
/// Firmware route cable state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Cable {
    /// EXTCON_USB level.
    pub attached: bool,
    /// Current charger vote.
    pub input: Input,
}
impl Cable {
    /// Bootloader handoff reports an attached downstream port.
    pub const HANDOFF: Self = Self {
        attached: true,
        input: Input::Release,
    };
    /// Merge a partial report with an earlier sample.
    #[must_use]
    pub const fn apply(self, c: Change) -> Self {
        Self {
            attached: match c.attached {
                Some(v) => v,
                None => self.attached,
            },
            input: match c.input {
                Some(v) => v,
                None => self.input,
            },
        }
    }
}

/// Independent updates. VBUS and charger interrupts can arrive in the
/// same sample, including during recovery.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Change {
    /// New level if VBUS changed.
    pub attached: Option<bool>,
    /// New charger request if the input gate changed.
    pub input: Option<Input>,
    /// Attachment recovery is required.
    pub recovery: bool,
}
impl Change {
    /// Decode only owned, enabled causes. Check for removal before
    /// passing raw hardware reads here.
    pub fn decode(status: u32, enabled: u32, control: u32) -> Self {
        let flags = status & enabled;
        Self {
            attached: if flags & Interrupt::VBUS.mask() != 0 {
                Some(control & Control::ATTACHED.mask() != 0)
            } else {
                None
            },
            input: if flags & Interrupt::CHGR.mask() == 0 {
                None
            } else if control & Control::CHARGER.mask() == 0 {
                Some(Input::Suspend)
            } else {
                Some(Input::Release)
            },
            recovery: flags & Interrupt::SAFE_MODE.mask() != 0,
        }
    }
    /// Whether there is any listener work.
    pub const fn pending(self) -> bool {
        self.recovery || self.attached.is_some() || self.input.is_some()
    }
}
