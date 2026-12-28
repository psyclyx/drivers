//! External interrupt selection for retained USB suspend.
//! linux: dwc3-msm.c configure_usb_wakeup_interrupts and
//! configure_nonpdc_usb_interrupt.
use crate::{Invalid, Request, Resource, Result, Role, Session, Suspend, Wake, WakeLines};
use hw::irq::Trigger;

/// Comparator output topology.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Utmi<P> {
    /// One active-high interrupt for D+ and D− together.
    Combined(P),
    /// Separate PDC inputs for the two lines.
    Separate {
        /// D+ input.
        dp: P,
        /// D− input.
        dm: P,
    },
    /// Separate PDC inputs behind an eUSB2 PHY. Both eD+ and eD− idle low,
    /// so resume and disconnect raise them at any speed.
    Embedded {
        /// eD+ input.
        dp: P,
        /// eD− input.
        dm: P,
    },
}

/// External wake interrupt bindings. Supply one ID per logical IRQ.
/// The parent handles any group of physical inputs feeding that IRQ.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Pins<P> {
    /// Combined USB2 comparator or individual line interrupts.
    pub utmi: Option<Utmi<P>>,
    /// SuperSpeed LFPS and receiver termination.
    pub pipe: Option<P>,
}

impl<P: Copy + Eq> Pins<P> {
    /// Select external sources. Preflight the bindings before requesting
    /// suspend. Sources routed through QSCRATCH have no entry here.
    pub fn plan(
        self,
        session: Session,
        sleep: Suspend,
    ) -> Result<impl DoubleEndedIterator<Item = (P, Trigger)>> {
        if !sleep.valid(session) {
            return Err(Invalid::Link.into());
        }
        let aliases = match self.utmi {
            Some(Utmi::Combined(hs)) => self.pipe == Some(hs),
            Some(Utmi::Separate { dp, dm } | Utmi::Embedded { dp, dm }) => {
                dp == dm || self.pipe == Some(dp) || self.pipe == Some(dm)
            }
            None => false,
        };
        if aliases {
            return Err(Invalid::Wake.into());
        }
        let mut result = [None; 3];
        if sleep.usb2 == Wake::Phy {
            match self.utmi.ok_or(Invalid::Wake)? {
                Utmi::Combined(hs) => result[0] = Some((hs, Trigger::High)),
                Utmi::Embedded { dp, dm } => {
                    // An empty host port uses levels: a device may have
                    // raised its line before the edge detector was armed.
                    let trigger = if session.role == Role::Host
                        && matches!(sleep.link.lines(), WakeLines::BothRising)
                    {
                        Trigger::High
                    } else {
                        Trigger::Rising
                    };
                    result[0] = Some((dp, trigger));
                    result[1] = Some((dm, trigger));
                }
                Utmi::Separate { dp, dm } => match sleep.link.lines() {
                    WakeLines::BothRising => {
                        result[0] = Some((dp, Trigger::Rising));
                        result[1] = Some((dm, Trigger::Rising));
                    }
                    WakeLines::DpFalling => result[0] = Some((dp, Trigger::Falling)),
                    WakeLines::DmFalling => result[1] = Some((dm, Trigger::Falling)),
                },
            }
        }
        if sleep.usb3 == Wake::Phy {
            let ss = self.pipe.ok_or(Invalid::Wake)?;
            result[2] = Some((ss, Trigger::High));
        }
        Ok(result.into_iter().flatten())
    }
    /// Resolve one [`Resource::WakeRouting`] request. Apply or withdraw
    /// each returned IRQ according to [`Request::enable`]. Mask and drain
    /// the parent before withdrawing, restore the functional clocks
    /// before PHY MMIO, then acknowledge the physical causes before
    /// permitting level delivery again.
    pub fn for_request(
        self,
        request: Request,
    ) -> Result<impl DoubleEndedIterator<Item = (P, Trigger)>> {
        if request.resource != Resource::WakeRouting {
            return Err(Invalid::State.into());
        }
        self.plan(request.session, request.sleep.ok_or(Invalid::State)?)
    }
}
