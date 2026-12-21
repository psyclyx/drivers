//! Sideband lines. A logical true always asserts the named signal.
//!
//! linux: modem_ctrl_s5100.c s5100_get_pdata and modem_utils.c
//! mif_gpio_set_value. The driver writes duplicates but delays only
//! on a change.
use crate::{Fault, Invalid, Result, Unsupported, error::adapter};
use gpio::{Direction, Gpio, Line};
use hw::error::BusError;

/// Signals, named from the application processor's perspective.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Signal {
    /// AP2CP_NRESET, usually active low.
    Reset,
    /// AP2CP_CP_PWR.
    Power,
    /// AP2CP_WAKEUP.
    Wake,
    /// AP2CP_DUMP_NOTI.
    Dump,
    /// AP2CP_AP_ACTIVE.
    Active,
    /// AP2CP_PARTIAL_RST_N, usually active low.
    Partial,
    /// AP2CP_CP_WRST_N, usually active low.
    Warm,
    /// AP2CP_PM_WRST_N, usually active low.
    Pmic,
    /// CP2AP_CP_WRST_N, usually active low.
    WarmAck,
    /// CP2AP_PS_HOLD.
    Hold,
    /// CP2AP_WAKEUP.
    PeerWake,
    /// CP2AP_CP_ACTIVE.
    PeerActive,
}
impl Signal {
    /// Configuration order, with reset asserted first.
    pub const ALL: [Self; 12] = [
        Self::Reset,
        Self::Power,
        Self::Wake,
        Self::Dump,
        Self::Active,
        Self::Partial,
        Self::Warm,
        Self::Pmic,
        Self::WarmAck,
        Self::Hold,
        Self::PeerWake,
        Self::PeerActive,
    ];
    /// Initial logical assertion or `None` for input.
    pub const fn initial(self) -> Option<bool> {
        match self {
            Self::Reset | Self::Partial | Self::Warm | Self::Pmic => Some(true),
            Self::Power | Self::Wake | Self::Dump | Self::Active => Some(false),
            Self::WarmAck | Self::Hold | Self::PeerWake | Self::PeerActive => None,
        }
    }
}
/// Three-line warm reset handshake.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Warm<P> {
    /// Modem warm-reset request.
    pub request: Line<P>,
    /// PMIC warm-reset request.
    pub pmic: Line<P>,
    /// Modem warm-reset acknowledgement.
    pub ack: Line<P>,
}
/// Host-selected lines. Configure the pads and electrical properties
/// before lending them. For a simple reset use `warm: None`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Pins<P> {
    /// Modem power enable.
    pub power: Line<P>,
    /// Modem reset.
    pub reset: Line<P>,
    /// AP wakes the modem.
    pub wake: Line<P>,
    /// Dump indication.
    pub dump: Line<P>,
    /// AP active indication.
    pub active: Line<P>,
    /// Modem power hold.
    pub hold: Line<P>,
    /// Modem wakes the AP.
    pub peer_wake: Line<P>,
    /// Modem active indication.
    pub peer_active: Line<P>,
    /// Partial reset for a retained dump.
    pub partial: Option<Line<P>>,
    /// Warm reset. Absence selects the short two-GPIO sequence.
    pub warm: Option<Warm<P>>,
}
impl<P: Copy> Pins<P> {
    /// Resolve one logical line.
    pub fn line(&self, p: Signal) -> Option<Line<P>> {
        Some(match p {
            Signal::Power => self.power,
            Signal::Reset => self.reset,
            Signal::Wake => self.wake,
            Signal::Active => self.active,
            Signal::Dump => self.dump,
            Signal::Hold => self.hold,
            Signal::PeerWake => self.peer_wake,
            Signal::PeerActive => self.peer_active,
            Signal::Partial => self.partial?,
            Signal::Warm => self.warm?.request,
            Signal::Pmic => self.warm?.pmic,
            Signal::WarmAck => self.warm?.ack,
        })
    }
    pub(crate) fn validate(&self) -> Result<()>
    where
        P: Eq,
    {
        for (i, s) in Signal::ALL.into_iter().enumerate() {
            let Some(line) = self.line(s) else { continue };
            if Signal::ALL[..i]
                .iter()
                .any(|&prev| self.line(prev).is_some_and(|l| l.pin == line.pin))
            {
                return Err(Invalid::Pin(s).into());
            }
        }
        Ok(())
    }
    pub(crate) fn configure<G: Direction<Pin = P> + ?Sized>(&self, g: &mut G) -> Result<()>
    where
        G::Error: BusError,
    {
        for p in Signal::ALL {
            if let Some(line) = self.line(p) {
                line.set_direction(g, p.initial())
                    .map_err(|e| adapter(e, |k| Fault::Pin(p, k)))?;
                if let Some(initial) = p.initial()
                    && self.read(g, p)? != initial
                {
                    return Err(Fault::Readback(p).into());
                }
            }
        }
        Ok(())
    }
    /// Sample a line in logical polarity, including the power hold.
    pub fn read<G: Gpio<Pin = P> + ?Sized>(&self, g: &G, p: Signal) -> Result<bool>
    where
        G::Error: BusError,
    {
        self.line(p)
            .ok_or(Unsupported::Signal(p))?
            .read(g)
            .map_err(|e| adapter(e, |k| Fault::Pin(p, k)))
    }
    pub(crate) fn set<G: Gpio<Pin = P> + ?Sized>(
        &self,
        g: &mut G,
        p: Signal,
        on: bool,
    ) -> Result<bool>
    where
        G::Error: BusError,
    {
        let changed = self.read(g, p)? != on;
        self.line(p)
            .ok_or(Unsupported::Signal(p))?
            .write(g, on)
            .map_err(|e| adapter(e, |k| Fault::Pin(p, k)))?;
        if self.read(g, p)? != on {
            return Err(Fault::Readback(p).into());
        }
        Ok(changed)
    }
}
