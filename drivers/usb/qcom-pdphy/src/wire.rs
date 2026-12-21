//! QPNP PD wire format and arbiter line assignments.
//! linux: drivers/usb/pd/qpnp-pdphy.c and usbpd.h.
use crate::{Error, Result, Unsupported};
use usb_pd::{Completion, Frame, Reset, Roles, Sop};

/// Permitted receive frames.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Filter {
    /// SOP messages to the partner.
    pub partner: bool,
    /// SOP' to a near cable plug.
    pub cable: bool,
    /// Hard resets.
    pub reset: bool,
}
impl Filter {
    /// Port traffic before cable discovery.
    pub const PORT: Self = Self {
        partner: true,
        cable: false,
        reset: true,
    };
    /// FRAME_FILTER bits.
    pub const fn bits(self) -> u8 {
        self.partner as u8 | (self.cable as u8) << 1 | (self.reset as u8) << 5
    }
}
/// Low nibble of MSG_CONFIG.
pub const fn config(r: Roles) -> u8 {
    (r.host as u8) << 3 | (r.source as u8) << 2 | r.revision as u8
}
/// Target supported by the PMIC.
pub const fn target(value: u8) -> Result<Sop> {
    match value {
        0 => Ok(Sop::Partner),
        1 => Ok(Sop::Prime),
        _ => Err(Error::Unsupported(Unsupported::Target(value))),
    }
}
/// Signal or packet transmission.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tx {
    /// Complete packet including the header.
    Message(Frame),
    /// Hard or cable reset.
    Signal(Reset),
}
impl Tx {
    /// TX_CONTROL for one operation. linux: pd_phy_signal, pd_phy_write.
    pub fn control(self) -> Result<u8> {
        Ok(match self {
            Self::Signal(Reset::Hard) => 2,
            Self::Signal(Reset::Cable) => 6,
            Self::Message(f) => {
                let sop = target(f.target as u8)?;
                1 | (sop as u8) << 2 | f.message.header().roles.revision.retries() << 5
            }
        })
    }
}
/// Bit set of PMIC interrupt lines 0 through 7.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Irq(pub u8);
impl Irq {
    /// A signal arrived. Read RX_STATUS before restoring filters.
    pub const fn signal(self) -> bool {
        self.0 & 2 != 0
    }
    /// New message latched.
    pub const fn message(self) -> bool {
        self.0 & 8 != 0
    }
    /// A second incoming packet was dropped.
    pub const fn overflow(self) -> bool {
        self.0 & 0x40 != 0
    }
    /// Fast role swap indication.
    pub const fn fast_swap(self) -> bool {
        self.0 & 0x80 != 0
    }
    /// Resolve terminal causes for a pending signal or packet.
    /// A received reset preempts both engines.
    pub const fn completion(self, signal: bool) -> Option<Completion> {
        if self.signal() {
            Some(Completion::Discarded)
        } else if signal {
            if self.0 & 1 != 0 {
                Some(Completion::Sent)
            } else {
                None
            }
        } else if self.0 & 0x10 != 0 {
            Some(Completion::Failed)
        } else if self.0 & 0x20 != 0 {
            Some(Completion::Discarded)
        } else if self.0 & 4 != 0 {
            Some(Completion::Sent)
        } else {
            None
        }
    }
}
/// Worker output. Call receive for a message unless reset intervened.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Report {
    /// Accumulated causes.
    pub irq: Irq,
    /// Terminal outcome, if there was a pending transmission.
    pub completion: Option<Completion>,
    /// Filters were shut off by a sent or received hard reset.
    pub hard_reset: bool,
}
