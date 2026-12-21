//! Role, link and wake decisions. Linux `dwc3_otg_sm_work`,
//! `dwc3_msm_suspend` and `configure_usb_wakeup_interrupts`.
use crate::regs::{self as r, Power};

hw::flags! {
    /// Must agree with the corresponding core properties.
    pub struct Quirks(u8) {
        /// Request PIPE suspend explicitly before gating.
        DIS_U3_SUSPHY = 0, "snps,dis_u3_susphy_quirk";
        /// Leave host sleep mode disabled.
        DIS_ENBLSLPM = 1, "snps,dis_enblslpm_quirk";
    }
}

/// Selects the link debug register and U3 exit workaround.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Revision {
    /// DWC USB 3.0.
    Usb3,
    /// DWC USB 3.1.
    Usb31,
    /// DWC USB 3.1 1.70a, with short LFPS response timing.
    Usb31A170,
}

/// Data role. Power role is negotiated separately.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Role {
    /// Operate the xHCI child.
    Host,
    /// Operate the gadget child.
    Device,
}

/// Type-C orientation for PHY and redriver.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Orientation {
    /// CC1.
    Normal,
    /// CC2.
    Reverse,
}

/// SuperSpeed lane assignment.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Route {
    /// Only UTMI. The DP client may have both high-speed lane pairs.
    Usb2,
    /// One PIPE, both pairs assigned to USB.
    Usb3(Orientation),
    /// One PIPE with the opposite pair assigned to DisplayPort.
    Split(Orientation),
}
impl Route {
    /// Is there a PIPE consumer?
    #[must_use]
    pub const fn super_speed(self) -> bool {
        !matches!(self, Self::Usb2)
    }
}

/// Stable negotiated state for one cold start.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Session {
    /// Data role.
    pub role: Role,
    /// Type-C mux setting.
    pub route: Route,
}

/// Inputs for legacy ID and charger signals. Type-C role swaps may
/// instead supply a negotiated [`Session`] directly.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Inputs {
    /// Grounded ID selects the host.
    pub id_grounded: bool,
    /// Valid incoming VBUS.
    pub vbus: bool,
    /// Charger detection or PD permits a data connection.
    pub data_capable: bool,
    /// Current lane assignment.
    pub route: Route,
}
impl Inputs {
    /// Resolve to host, peripheral or disconnected.
    #[must_use]
    pub const fn session(self) -> Option<Session> {
        let role = if self.id_grounded {
            Role::Host
        } else if self.vbus && self.data_capable {
            Role::Device
        } else {
            return None;
        };
        Some(Session {
            role,
            route: self.route,
        })
    }
}

/// Active root port or connected peripheral speed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Link {
    /// Host with an empty port.
    Empty,
    /// Low-speed device.
    Low,
    /// Full-speed device.
    Full,
    /// High-speed device.
    High,
    /// SuperSpeed or SuperSpeedPlus.
    Super,
}

/// Core clock and interconnect vote.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Bandwidth {
    /// Normal operating point.
    Nominal,
    /// Lower vote for a high-speed root-port device.
    Svs,
}
impl Link {
    /// linux: `dwc3_msm_resume`, high-speed root port only.
    #[must_use]
    pub const fn bandwidth(self, role: Role) -> Bandwidth {
        if matches!((role, self), (Role::Host, Self::High)) {
            Bandwidth::Svs
        } else {
            Bandwidth::Nominal
        }
    }
    /// linux: `configure_usb_wakeup_interrupts`. For platforms with
    /// separate PDC lines, use falling edges for a connected USB 2
    /// device and rising edges on both lines while waiting for attach.
    #[must_use]
    pub const fn lines(self) -> WakeLines {
        match self {
            Self::Low => WakeLines::DmFalling,
            Self::High | Self::Full => WakeLines::DpFalling,
            Self::Empty | Self::Super => WakeLines::BothRising,
        }
    }
}

/// PDC edge selection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WakeLines {
    /// Both lines rising.
    BothRising,
    /// High- or full-speed disconnect or resume.
    DpFalling,
    /// Low-speed disconnect or resume.
    DmFalling,
}

/// Wake interrupt routing. Use [`Wake::Phy`] for non-PDC combined
/// HS/SS PHY IRQs or for separate D+, D− and SS PDC IRQs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wake {
    /// No wake source.
    None,
    /// External PHY IRQ.
    Phy,
    /// Wrapper power-event IRQ.
    Power,
}

/// Link details for one retained suspend. A gadget must be configured
/// with no outstanding events when the quiesce request succeeds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Suspend {
    /// Connected speed.
    pub link: Link,
    /// USB 2 wake source.
    pub usb2: Wake,
    /// USB 3 wake source.
    pub usb3: Wake,
}
impl Suspend {
    /// Reject impossible states before touching the providers.
    #[must_use]
    pub const fn valid(self, session: Session) -> bool {
        if matches!(session.role, Role::Device) && matches!(self.link, Link::Empty | Link::Low) {
            return false;
        }
        session.route.super_speed()
            || (!matches!(self.link, Link::Super) && matches!(self.usb3, Wake::None))
    }
    /// Whether the SS PHY may enter autonomous mode.
    #[must_use]
    pub const fn suspend_ss(self, session: Session) -> bool {
        session.route.super_speed()
            && !(matches!(session.role, Role::Host)
                && matches!(self.usb3, Wake::Power)
                && matches!(self.link, Link::Super | Link::Empty))
    }
    /// Sources which must stay enabled with clocks gated.
    #[must_use]
    pub fn power_mask(self, session: Session) -> u32 {
        let mut mask = if self.usb2 == Wake::Power {
            Power::OUT_L2.mask()
        } else {
            0
        };
        if session.route.super_speed() && self.usb3 == Wake::Power && !self.suspend_ss(session) {
            mask |= Power::OUT_P3.mask() | Power::OUT_RX_ELECIDLE.mask();
        }
        mask
    }
}

/// Deferred effects of power events.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Notice {
    /// P3 state changed. A simultaneous pair is resolved from LTSSM.
    pub p3: Option<bool>,
    /// Request gadget wakeup after L1.
    pub wake_gadget: bool,
    /// USB 2 or USB 3 activity while the bus was sleeping.
    pub activity: bool,
}
impl Notice {
    /// Decode acknowledged events and the U3 indication sampled in
    /// case both P3 edges accumulated before the handler.
    #[must_use]
    pub fn decode(events: u32, u3: bool) -> Self {
        let p3 = match (
            events & Power::IN_P3.mask() != 0,
            events & Power::OUT_P3.mask() != 0,
        ) {
            (true, true) => Some(u3),
            (true, false) => Some(true),
            (false, true) => Some(false),
            (false, false) => None,
        };
        Self {
            p3,
            wake_gadget: events & Power::OUT_L1.mask() != 0,
            activity: events & r::WAKE != 0,
        }
    }
}
