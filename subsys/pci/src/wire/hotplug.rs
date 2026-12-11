//! Native PCIe hotplug as a pure event state machine
//! (`hotplug/pciehp_ctrl.c` + the event half of `pciehp_hpc.c`).
//!
//! Linux's `struct controller` has a `state` (`OFF_STATE` ... `ON_STATE`),
//! a pending-events word filled by the interrupt handler and a 5-second
//! button timer. The decisions the IRQ thread makes from those are pure:
//! given the state and an event, which register writes, timers and
//! slot operations follow. [`Slot`] holds the state; its methods return
//! the [`Action`]s to perform, in order. The register half (writing
//! `SLTCTL` with the command-completed wait, powering the slot, checking
//! the link) is [`crate::hotplug::SlotPort`].

use crate::regs::{
    PCI_EXP_SLTCAP_ABP, PCI_EXP_SLTCAP_AIP, PCI_EXP_SLTCAP_HPC, PCI_EXP_SLTCAP_HPS,
    PCI_EXP_SLTCAP_MRLSP, PCI_EXP_SLTCAP_NCCS, PCI_EXP_SLTCAP_PCP, PCI_EXP_SLTCAP_PIP,
    PCI_EXP_SLTCTL_ATTN_IND_BLINK, PCI_EXP_SLTCTL_ATTN_IND_OFF, PCI_EXP_SLTCTL_ATTN_IND_ON,
    PCI_EXP_SLTCTL_PWR_IND_BLINK, PCI_EXP_SLTCTL_PWR_IND_OFF, PCI_EXP_SLTCTL_PWR_IND_ON,
    PCI_EXP_SLTSTA_ABP, PCI_EXP_SLTSTA_CC, PCI_EXP_SLTSTA_DLLSC, PCI_EXP_SLTSTA_PDC,
    PCI_EXP_SLTSTA_PFD, SltCap,
};

/// `PCI_EXP_SLTCAP` decoded (the `ATTN_BUTTN()`, `POWER_CTRL()`,
/// `MRL_SENS()`, `ATTN_LED()`, `PWR_LED()`, `NO_CMD_CMPL()`, `PSN()` tests
/// of `pciehp.h`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SlotCaps {
    /// `PCI_EXP_SLTCAP_ABP`.
    pub attention_button: bool,
    /// `PCI_EXP_SLTCAP_PCP`.
    pub power_controller: bool,
    /// `PCI_EXP_SLTCAP_MRLSP`.
    pub mrl_sensor: bool,
    /// `PCI_EXP_SLTCAP_AIP`.
    pub attention_indicator: bool,
    /// `PCI_EXP_SLTCAP_PIP`.
    pub power_indicator: bool,
    /// `PCI_EXP_SLTCAP_HPS`.
    pub surprise: bool,
    /// `PCI_EXP_SLTCAP_HPC`.
    pub hotplug_capable: bool,
    /// `PCI_EXP_SLTCAP_NCCS`.
    pub no_command_completed: bool,
    /// `PCI_EXP_SLTCAP_PSN`.
    pub physical_slot_number: u16,
}

impl SlotCaps {
    /// Decode `PCI_EXP_SLTCAP`.
    #[must_use]
    pub fn decode(cap: u32) -> Self {
        let c = SltCap(cap);
        Self {
            attention_button: cap & PCI_EXP_SLTCAP_ABP != 0,
            power_controller: cap & PCI_EXP_SLTCAP_PCP != 0,
            mrl_sensor: cap & PCI_EXP_SLTCAP_MRLSP != 0,
            attention_indicator: cap & PCI_EXP_SLTCAP_AIP != 0,
            power_indicator: cap & PCI_EXP_SLTCAP_PIP != 0,
            surprise: cap & PCI_EXP_SLTCAP_HPS != 0,
            hotplug_capable: cap & PCI_EXP_SLTCAP_HPC != 0,
            no_command_completed: cap & PCI_EXP_SLTCAP_NCCS != 0,
            physical_slot_number: c.get(SltCap::PSN) as u16,
        }
    }
}

/// An indicator setting (`PCI_EXP_SLTCTL_*_IND_*`; the 2-bit encodings
/// are the same for both indicators).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Indicator {
    /// On (1).
    On = 1,
    /// Blinking (2).
    Blink = 2,
    /// Off (3).
    Off = 3,
}

impl Indicator {
    /// `PCI_EXP_SLTCTL_PIC` bits for the power indicator.
    #[must_use]
    pub const fn power_bits(self) -> u16 {
        match self {
            Indicator::On => PCI_EXP_SLTCTL_PWR_IND_ON,
            Indicator::Blink => PCI_EXP_SLTCTL_PWR_IND_BLINK,
            Indicator::Off => PCI_EXP_SLTCTL_PWR_IND_OFF,
        }
    }
    /// `PCI_EXP_SLTCTL_AIC` bits for the attention indicator.
    #[must_use]
    pub const fn attention_bits(self) -> u16 {
        match self {
            Indicator::On => PCI_EXP_SLTCTL_ATTN_IND_ON,
            Indicator::Blink => PCI_EXP_SLTCTL_ATTN_IND_BLINK,
            Indicator::Off => PCI_EXP_SLTCTL_ATTN_IND_OFF,
        }
    }
    /// From a 2-bit field (0 is reserved: `None`).
    #[must_use]
    pub const fn from_bits(v: u16) -> Option<Self> {
        match v & 3 {
            1 => Some(Indicator::On),
            2 => Some(Indicator::Blink),
            3 => Some(Indicator::Off),
            _ => None,
        }
    }
}

/// `pciehp_isr()`'s filtering of `PCI_EXP_SLTSTA`: which event bits to
/// act on and which to acknowledge. A power fault already reported is
/// not reported again until handled (`ctrl->power_fault_detected`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct IsrOutcome {
    /// The events to hand to the state machine (`pending_events`), with
    /// `CC` removed (it only wakes a command wait).
    pub events: u16,
    /// Bits to write back to `SLTSTA` to acknowledge (RW1C).
    pub ack: u16,
    /// A command completed (`PCI_EXP_SLTSTA_CC`): the pending `SLTCTL`
    /// write has taken effect.
    pub command_completed: bool,
}

/// `pciehp_isr()`'s pure part over one `SLTSTA` read. `power_fault_detected`
/// is the controller's sticky flag, updated here.
#[must_use]
pub const fn isr(status: u16, power_fault_detected: &mut bool) -> IsrOutcome {
    let mut events = status
        & (PCI_EXP_SLTSTA_ABP
            | PCI_EXP_SLTSTA_PFD
            | PCI_EXP_SLTSTA_PDC
            | PCI_EXP_SLTSTA_CC
            | PCI_EXP_SLTSTA_DLLSC);
    if *power_fault_detected {
        events &= !PCI_EXP_SLTSTA_PFD;
    } else if events & PCI_EXP_SLTSTA_PFD != 0 {
        *power_fault_detected = true;
    }
    let ack = events;
    let cc = events & PCI_EXP_SLTSTA_CC != 0;
    IsrOutcome {
        events: events & !PCI_EXP_SLTSTA_CC,
        ack,
        command_completed: cc,
    }
}

/// `ctrl->state`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SlotState {
    /// `OFF_STATE`.
    #[default]
    Off,
    /// `BLINKINGON_STATE`: button pressed, powering on in 5 s.
    BlinkingOn,
    /// `BLINKINGOFF_STATE`: button pressed, powering off in 5 s.
    BlinkingOff,
    /// `POWERON_STATE`: enabling.
    PowerOn,
    /// `POWEROFF_STATE`: disabling.
    PowerOff,
    /// `ON_STATE`.
    On,
}

// The slot's states on the shared lifecycle stages (for `hw::Event::Entered`
// observers; [`Slot`]'s transitions are pure and report nothing themselves).
hw::staged! {
    SlotState {
        Off => Stopped,
        BlinkingOn => Stopped,
        PowerOn => Configured,
        On => Running,
        BlinkingOff => Running,
        PowerOff => Stopped,
    }
}

/// What the state machine asks its caller to do, in order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Action {
    /// `pciehp_set_indicators()`: `None` leaves an indicator unchanged
    /// (`INDICATOR_NOOP`); the caller skips indicators the slot lacks.
    SetIndicators {
        /// Power indicator.
        power: Option<Indicator>,
        /// Attention indicator.
        attention: Option<Indicator>,
    },
    /// `schedule_delayed_work(&ctrl->button_work, 5 * HZ)`: arm the
    /// button timer for [`BUTTON_DELAY_MS`].
    ArmButtonTimer,
    /// `cancel_delayed_work(&ctrl->button_work)`.
    CancelButtonTimer,
    /// `pciehp_enable_slot()`: power on, wait for the link, configure the
    /// devices; report the result with [`Slot::enable_done`].
    EnableSlot,
    /// `pciehp_disable_slot(ctrl, surprise)`: unconfigure, power off (then
    /// wait [`POWER_OFF_SETTLE_MS`]); report with [`Slot::disable_done`].
    DisableSlot {
        /// `SURPRISE_REMOVAL` (the card is already gone) vs `SAFE_REMOVAL`.
        surprise: bool,
    },
    /// Linux logs these; a caller may too.
    Log(&'static str),
}

/// `5 * HZ`: the attention-button grace period.
pub const BUTTON_DELAY_MS: u32 = 5000;
/// `remove_board()`: "After turning power off, we must wait for at least 1
/// second before taking any action that relies on power having been
/// removed".
pub const POWER_OFF_SETTLE_MS: u32 = 1000;

/// Up to this many actions result from one event (the longest is a link
/// flap on a slot that was blinking off: cancel, two logs, disable, two
/// logs, enable; the Kani harness `hotplug_actions_fit` bounds it).
pub const MAX_ACTIONS: usize = 8;

/// A fixed-capacity list of [`Action`]s.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Actions {
    items: [Option<Action>; MAX_ACTIONS],
    len: u8,
}

impl Actions {
    const fn new() -> Self {
        Self {
            items: [None; MAX_ACTIONS],
            len: 0,
        }
    }
    const fn push(mut self, a: Action) -> Self {
        if (self.len as usize) < MAX_ACTIONS {
            self.items[self.len as usize] = Some(a);
            self.len += 1;
        }
        self
    }
    /// The actions, in order.
    pub fn iter(&self) -> impl Iterator<Item = Action> + '_ {
        self.items[..self.len as usize].iter().flatten().copied()
    }
    /// How many.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.len as usize
    }
    /// None?
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }
    /// The `n`th action.
    #[must_use]
    pub const fn get(&self, n: usize) -> Option<Action> {
        if n < self.len as usize {
            self.items[n]
        } else {
            None
        }
    }
}

/// The slot state machine (`struct controller`'s `state` and
/// `power_fault_detected`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Slot {
    /// Current state.
    pub state: SlotState,
    /// Slot capabilities.
    pub caps: SlotCaps,
    /// `ctrl->power_fault_detected`.
    pub power_fault_detected: bool,
}

impl Slot {
    /// `pcie_init()`: a slot whose bus is `occupied` starts `ON_STATE`,
    /// else `OFF_STATE`.
    #[must_use]
    pub const fn new(caps: SlotCaps, occupied: bool) -> Self {
        Self {
            state: if occupied {
                SlotState::On
            } else {
                SlotState::Off
            },
            caps,
            power_fault_detected: false,
        }
    }

    /// `pciehp_handle_button_press()`.
    #[must_use]
    pub const fn button_press(&mut self) -> Actions {
        match self.state {
            SlotState::Off | SlotState::On => {
                let (next, msg) = if matches!(self.state, SlotState::On) {
                    (
                        SlotState::BlinkingOff,
                        "Button press: will power off in 5 sec",
                    )
                } else {
                    (
                        SlotState::BlinkingOn,
                        "Button press: will power on in 5 sec",
                    )
                };
                self.state = next;
                Actions::new()
                    .push(Action::Log(msg))
                    .push(Action::SetIndicators {
                        power: Some(Indicator::Blink),
                        attention: Some(Indicator::Off),
                    })
                    .push(Action::ArmButtonTimer)
            }
            SlotState::BlinkingOff | SlotState::BlinkingOn => {
                let a = Actions::new().push(Action::CancelButtonTimer);
                if matches!(self.state, SlotState::BlinkingOff) {
                    self.state = SlotState::On;
                    a.push(Action::SetIndicators {
                        power: Some(Indicator::On),
                        attention: Some(Indicator::Off),
                    })
                    .push(Action::Log("Button press: canceling request to power off"))
                } else {
                    self.state = SlotState::Off;
                    a.push(Action::SetIndicators {
                        power: Some(Indicator::Off),
                        attention: Some(Indicator::Off),
                    })
                    .push(Action::Log("Button press: canceling request to power on"))
                }
            }
            SlotState::PowerOn | SlotState::PowerOff => {
                Actions::new().push(Action::Log("Button press: ignoring invalid state"))
            }
        }
    }

    /// `pciehp_queue_pushbutton_work()`: the 5 s timer fired.
    #[must_use]
    pub const fn button_timer_fired(&mut self) -> Actions {
        match self.state {
            SlotState::BlinkingOff => {
                self.state = SlotState::PowerOff;
                Actions::new().push(Action::DisableSlot { surprise: false })
            }
            SlotState::BlinkingOn => {
                self.state = SlotState::PowerOn;
                Actions::new().push(Action::EnableSlot)
            }
            _ => Actions::new(),
        }
    }

    /// `pciehp_handle_disable_request()`: a sysfs/caller "power off".
    #[must_use]
    pub const fn disable_request(&mut self) -> Actions {
        let mut a = Actions::new();
        if matches!(self.state, SlotState::BlinkingOn | SlotState::BlinkingOff) {
            a = a.push(Action::CancelButtonTimer);
        }
        self.state = SlotState::PowerOff;
        a.push(Action::DisableSlot { surprise: false })
    }

    /// `pciehp_handle_presence_or_link_change()`: `events` has `PDC`
    /// and/or `DLLSC`; `present` and `link_active` are the current
    /// `SLTSTA.PDS` and `LNKSTA.DLLLA` (both `false` for an inaccessible
    /// port).
    #[must_use]
    pub const fn presence_or_link_change(
        &mut self,
        events: u16,
        present: bool,
        link_active: bool,
    ) -> Actions {
        let mut a = Actions::new();
        // If the slot is on and presence or link has changed, turn it off.
        match self.state {
            SlotState::BlinkingOff | SlotState::On => {
                if matches!(self.state, SlotState::BlinkingOff) {
                    a = a.push(Action::CancelButtonTimer);
                }
                self.state = SlotState::PowerOff;
                if events & PCI_EXP_SLTSTA_DLLSC != 0 {
                    a = a.push(Action::Log("Link Down"));
                }
                if events & PCI_EXP_SLTSTA_PDC != 0 {
                    a = a.push(Action::Log("Card not present"));
                }
                a = a.push(Action::DisableSlot { surprise: true });
                // `pciehp_disable_slot` leaves OFF_STATE before the second half.
                self.state = SlotState::Off;
            }
            _ => {}
        }
        // Turn the slot on if it's occupied or link is up.
        if !present && !link_active {
            if matches!(self.state, SlotState::BlinkingOn) {
                self.state = SlotState::Off;
                return a
                    .push(Action::CancelButtonTimer)
                    .push(Action::SetIndicators {
                        power: Some(Indicator::Off),
                        attention: None,
                    })
                    .push(Action::Log("Card not present"));
            }
            return a;
        }
        match self.state {
            SlotState::BlinkingOn | SlotState::Off => {
                if matches!(self.state, SlotState::BlinkingOn) {
                    a = a.push(Action::CancelButtonTimer);
                }
                self.state = SlotState::PowerOn;
                if present {
                    a = a.push(Action::Log("Card present"));
                }
                if link_active {
                    a = a.push(Action::Log("Link Up"));
                }
                a.push(Action::EnableSlot)
            }
            _ => a,
        }
    }

    /// `pciehp_ist()`'s power-fault branch: indicators for a fault.
    #[must_use]
    pub const fn power_fault() -> Actions {
        Actions::new()
            .push(Action::Log("Power fault"))
            .push(Action::SetIndicators {
                power: Some(Indicator::Off),
                attention: Some(Indicator::On),
            })
    }

    /// `pciehp_enable_slot()` finished: `ok` makes the slot `ON_STATE`,
    /// failure `OFF_STATE` (with the power indicator off when there is a
    /// button, since it may be blinking).
    #[must_use]
    pub const fn enable_done(&mut self, ok: bool) -> Actions {
        self.state = if ok { SlotState::On } else { SlotState::Off };
        if !ok && self.caps.attention_button {
            Actions::new().push(Action::SetIndicators {
                power: Some(Indicator::Off),
                attention: None,
            })
        } else {
            Actions::new()
        }
    }

    /// `pciehp_disable_slot()` finished: `OFF_STATE`, power indicator off.
    #[must_use]
    pub const fn disable_done(&mut self) -> Actions {
        self.state = SlotState::Off;
        Actions::new().push(Action::SetIndicators {
            power: Some(Indicator::Off),
            attention: None,
        })
    }

    /// `board_added()`'s indicator sequence: blink while enabling, then on
    /// with attention off when the device configured.
    #[must_use]
    pub const fn board_added_indicators(success: bool) -> Action {
        if success {
            Action::SetIndicators {
                power: Some(Indicator::On),
                attention: Some(Indicator::Off),
            }
        } else {
            Action::SetIndicators {
                power: Some(Indicator::Blink),
                attention: None,
            }
        }
    }
}

/// `pcie_enable_notification()`'s `SLTCTL` command and mask: link events
/// always; presence detect only without an attention button (else the
/// button); the hot-plug interrupt enable unless polling.
///
/// Unlike Linux, the command-completed interrupt (`CCIE`) is never
/// enabled: [`SlotPort::wait_command`](crate::hotplug::SlotPort::wait_command)
/// polls `SLTSTA.CC` from the control context, and the interrupt context
/// ([`SlotPort::take_irq`](crate::hotplug::SlotPort::take_irq)) leaves `CC`
/// alone, so the two never race over that RW1C bit. Linux needs the
/// interrupt because its waiter sleeps on a wait queue the ISR wakes.
#[must_use]
pub const fn notification_cmd(caps: SlotCaps, poll_mode: bool) -> (u16, u16) {
    use crate::regs::{
        PCI_EXP_SLTCTL_ABPE, PCI_EXP_SLTCTL_CCIE, PCI_EXP_SLTCTL_DLLSCE, PCI_EXP_SLTCTL_HPIE,
        PCI_EXP_SLTCTL_PDCE, PCI_EXP_SLTCTL_PFDE,
    };
    let mut cmd = PCI_EXP_SLTCTL_DLLSCE;
    if caps.attention_button {
        cmd |= PCI_EXP_SLTCTL_ABPE;
    } else {
        cmd |= PCI_EXP_SLTCTL_PDCE;
    }
    if !poll_mode {
        cmd |= PCI_EXP_SLTCTL_HPIE;
    }
    let mask = PCI_EXP_SLTCTL_PDCE
        | PCI_EXP_SLTCTL_ABPE
        | PCI_EXP_SLTCTL_PFDE
        | PCI_EXP_SLTCTL_HPIE
        | PCI_EXP_SLTCTL_CCIE
        | PCI_EXP_SLTCTL_DLLSCE;
    (cmd, mask)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn caps() -> SlotCaps {
        SlotCaps::decode(0x0000_007f) // every control and indicator, CC reported, slot 0
    }

    #[test]
    fn caps_decode() {
        let c = SlotCaps::decode(0x0008_006b);
        assert!(c.attention_button && c.power_controller && !c.mrl_sensor);
        assert!(c.attention_indicator && !c.power_indicator && c.surprise && c.hotplug_capable);
        assert!(!c.no_command_completed);
        assert_eq!(c.physical_slot_number, 1);
        assert_eq!(Indicator::Blink.power_bits(), 0x200);
        assert_eq!(Indicator::Off.attention_bits(), 0xc0);
        assert_eq!(Indicator::from_bits(0), None);
        assert_eq!(Indicator::from_bits(1), Some(Indicator::On));
    }

    #[test]
    fn isr_filters_and_acks() {
        let mut pf = false;
        let o = isr(PCI_EXP_SLTSTA_PDC | PCI_EXP_SLTSTA_CC | 0x40, &mut pf);
        assert_eq!(o.events, PCI_EXP_SLTSTA_PDC);
        assert_eq!(o.ack, PCI_EXP_SLTSTA_PDC | PCI_EXP_SLTSTA_CC);
        assert!(o.command_completed);
        // Power fault reported once.
        let o = isr(PCI_EXP_SLTSTA_PFD, &mut pf);
        assert_eq!(o.events, PCI_EXP_SLTSTA_PFD);
        assert!(pf);
        let o = isr(PCI_EXP_SLTSTA_PFD, &mut pf);
        assert_eq!(o.events, 0);
        assert_eq!(o.ack, 0);
        assert!(!o.command_completed);
    }

    #[test]
    fn button_press_cycle() {
        let mut s = Slot::new(caps(), false);
        let a = s.button_press();
        assert_eq!(s.state, SlotState::BlinkingOn);
        assert_eq!(a.len(), 3);
        assert_eq!(
            a.get(1),
            Some(Action::SetIndicators {
                power: Some(Indicator::Blink),
                attention: Some(Indicator::Off)
            })
        );
        assert_eq!(a.get(2), Some(Action::ArmButtonTimer));
        // Press again within 5 s: cancel.
        let a = s.button_press();
        assert_eq!(s.state, SlotState::Off);
        assert_eq!(a.get(0), Some(Action::CancelButtonTimer));
        // Press, let the timer fire: enable.
        let _ = s.button_press();
        let a = s.button_timer_fired();
        assert_eq!(s.state, SlotState::PowerOn);
        assert_eq!(a.get(0), Some(Action::EnableSlot));
        // Press during power-on: ignored.
        let a = s.button_press();
        assert_eq!(s.state, SlotState::PowerOn);
        assert_eq!(a.len(), 1);
        let _ = s.enable_done(true);
        assert_eq!(s.state, SlotState::On);
        // Press while on: blinking off, timer, disable.
        let _ = s.button_press();
        assert_eq!(s.state, SlotState::BlinkingOff);
        let a = s.button_timer_fired();
        assert_eq!(a.get(0), Some(Action::DisableSlot { surprise: false }));
        assert_eq!(s.state, SlotState::PowerOff);
        let _ = s.disable_done();
        assert_eq!(s.state, SlotState::Off);
    }

    #[test]
    fn surprise_removal_and_insertion() {
        let mut s = Slot::new(caps(), true);
        // Link down + presence gone while on: disable as surprise removal.
        let a = s.presence_or_link_change(PCI_EXP_SLTSTA_DLLSC | PCI_EXP_SLTSTA_PDC, false, false);
        assert_eq!(s.state, SlotState::Off);
        let acts: std::vec::Vec<_> = a.iter().collect();
        assert_eq!(
            acts,
            [
                Action::Log("Link Down"),
                Action::Log("Card not present"),
                Action::DisableSlot { surprise: true },
            ]
        );
        // Card inserted: enable.
        let a = s.presence_or_link_change(PCI_EXP_SLTSTA_PDC, true, false);
        assert_eq!(s.state, SlotState::PowerOn);
        assert_eq!(a.get(0), Some(Action::Log("Card present")));
        assert_eq!(a.get(1), Some(Action::EnableSlot));
        let a = s.enable_done(false);
        assert_eq!(s.state, SlotState::Off);
        assert_eq!(a.len(), 1); // button present: indicator off
        // Blinking-on then the card goes away: back to off.
        let _ = s.button_press();
        let a = s.presence_or_link_change(PCI_EXP_SLTSTA_PDC, false, false);
        assert_eq!(s.state, SlotState::Off);
        assert_eq!(a.get(0), Some(Action::CancelButtonTimer));
        // A link flap on a card that is still there: off then on again.
        let mut s = Slot::new(caps(), true);
        let a = s.presence_or_link_change(PCI_EXP_SLTSTA_DLLSC, true, true);
        assert_eq!(s.state, SlotState::PowerOn);
        assert!(
            a.iter()
                .any(|x| x == Action::DisableSlot { surprise: true })
        );
        assert!(a.iter().any(|x| x == Action::EnableSlot));
        // Disable request from the caller while blinking.
        let mut s = Slot::new(caps(), true);
        let _ = s.button_press();
        let a = s.disable_request();
        assert_eq!(a.get(0), Some(Action::CancelButtonTimer));
        assert_eq!(a.get(1), Some(Action::DisableSlot { surprise: false }));
        assert_eq!(s.state, SlotState::PowerOff);
        assert_eq!(Slot::power_fault().len(), 2);
        assert_eq!(
            Slot::board_added_indicators(true),
            Action::SetIndicators {
                power: Some(Indicator::On),
                attention: Some(Indicator::Off)
            }
        );
    }

    #[test]
    fn notification_bits() {
        let (cmd, mask) = notification_cmd(caps(), false);
        assert_eq!(cmd, 0x1000 | 0x0001 | 0x0020);
        assert_eq!(mask, 0x103f & !0x0004);
        let no_btn = SlotCaps {
            attention_button: false,
            no_command_completed: true,
            ..caps()
        };
        let (cmd, _) = notification_cmd(no_btn, true);
        assert_eq!(cmd, 0x1000 | 0x0008);
    }
}
