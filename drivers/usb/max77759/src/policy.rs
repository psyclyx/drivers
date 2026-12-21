//! USB PD PHY for a running, oriented TCPCI controller.
//! linux: `google_tcpci_shim.c`, google_tcpci_shim_set_cc,
//! google_tcpci_shim_set_roles and google_tcpci_shim_pd_transmit.
use crate::{
    Cc, Controller, Error, Invalid, Irq, Orientation, Result, Rp, Tx,
    regs::{CC_STATUS, ROLE_CTRL},
    wire,
};
use charger::pd::{Arbitration, Interrupt, Phy, Report, Tx as Operation};
use hw::{Diag, Sleep};
use i2c::I2c;
use usb_pd::{Completion, Roles, Sop};

/// Exclusive PD worker. `notify` observes every nonempty first-level
/// interrupt, including BC, power, fault and CC changes latched at TX
/// completion. The port owner performs physical debounce and detach.
pub struct Link<'a, F> {
    /// Running TCPCI controller.
    pub controller: &'a mut Controller,
    /// Active CC contact.
    pub line: Orientation,
    /// Listen for marked cable traffic as well as partner traffic.
    pub cable: bool,
    /// Forward alerts to the physical port owner.
    pub notify: F,
}
/// Translate one complete IRQ snapshot. Prioritize hard reset and FRS
/// over an expected VBUS transition. Preserve the complete interrupt
/// separately for the physical path worker.
pub fn report(irq: Irq) -> Report {
    let interrupt = if irq.hard_reset() {
        Some(Interrupt::Hard)
    } else if irq.fast_swap() {
        Some(Interrupt::Fast)
    } else if irq.disconnect() {
        Some(Interrupt::Detach)
    } else if irq.fault != 0 || irq.overflow() || matches!(irq.rx, Some(Err(_))) {
        Some(Interrupt::Loss)
    } else {
        None
    };
    Report {
        interrupt,
        tx: irq.tx,
        rx: irq.rx.and_then(core::result::Result::ok),
    }
}
impl<F: FnMut(Irq)> Link<'_, F> {
    fn consume(&mut self, irq: Irq) -> Report {
        if irq.bits != 0 {
            (self.notify)(irq);
        }
        let mut r = report(irq);
        if r.interrupt.is_none()
            && self
                .controller
                .boost_state()
                .is_some_and(crate::boost::State::blocked)
        {
            r.interrupt = Some(Interrupt::Loss);
        }
        r
    }
}
impl<B: I2c + ?Sized, F: FnMut(Irq)> charger::pd::Lines<B> for Link<'_, F> {
    type Error = Error;
    async fn threshold<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        setting: charger::pd::Threshold,
    ) -> Result<()> {
        use crate::regs::{POWER_CTRL, VBUS_SINK_DISCONNECT_THRESH};
        use charger::pd::Threshold;
        use usb_pd::power::{Draw, Offer};
        let c = &*self.controller;
        c.idle()?;
        if !c.detected().is_some_and(crate::Detected::extended_power) {
            return Ok(());
        }
        let mv = match setting {
            Threshold::Transition(_) => 0,
            Threshold::Implicit => wire::disconnect(None, false, false)?,
            Threshold::Explicit(contract) => {
                let mv = match contract.request.draw {
                    Draw::Pps(mv, _) => mv,
                    _ => match contract.offer {
                        Offer::Fixed { mv, .. } => mv,
                        Offer::Battery { min, .. } | Offer::Variable { min, .. } => min,
                        Offer::Pps { .. } => return Err(Invalid::Threshold.into()),
                    },
                };
                let frs = c.read(b, h, POWER_CTRL).await? & 0x80 != 0;
                wire::disconnect(
                    Some(u16::try_from(mv).map_err(|_| Invalid::Threshold)?),
                    contract.pps(),
                    frs,
                )?
            }
        };
        c.write_word(b, h, VBUS_SINK_DISCONNECT_THRESH, wire::threshold(mv)?)
            .await
    }
    async fn arbitrate<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        op: Arbitration,
    ) -> Result<bool> {
        let c = &*self.controller;
        c.idle()?;
        let role = c.read(b, h, ROLE_CTRL).await?;
        match op {
            Arbitration::Sink => {
                let cc = c.read(b, h, CC_STATUS).await?;
                Ok(wire::cc(role, cc, self.line) == Cc::Rp(Rp::A3))
            }
            Arbitration::Block | Arbitration::Release => {
                // Keep the inactive contact open when sourcing VCONN.
                let local = match self.line {
                    Orientation::Cc1 => role,
                    Orientation::Cc2 => role >> 2,
                };
                if role & 0x40 != 0 || local & 3 != 1 {
                    return Err(Invalid::Orientation.into());
                }
                let rp = if op == Arbitration::Block {
                    Rp::A1_5
                } else {
                    Rp::A3
                };
                c.write(b, h, ROLE_CTRL, (role & !0x30) | ((rp as u8) << 4))
                    .await?;
                Ok(true)
            }
        }
    }
}
impl<B: I2c + ?Sized, F: FnMut(Irq)> Phy<B> for Link<'_, F> {
    async fn configure<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        roles: Roles,
    ) -> Result<()> {
        let detect = 0x20
            | Sop::Partner.bit()
            | if self.cable {
                Sop::Prime.bit() | Sop::DoublePrime.bit()
            } else {
                0
            };
        self.controller.configure(b, h, roles, detect).await
    }
    async fn poll<H: Sleep + Diag + ?Sized>(&mut self, b: &mut B, h: &H) -> Result<Report> {
        let irq = self.controller.take_irq(b, h).await?;
        Ok(self.consume(irq))
    }
    async fn transmit<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        tx: Operation,
    ) -> Result<Report> {
        let op = match tx {
            Operation::Message(f) => Tx::Message(f),
            Operation::Signal(reset, rev) => Tx::Signal(reset, rev),
        };
        match self.controller.send(b, h, op).await {
            Ok(irq) => Ok(self.consume(irq)),
            Err(Error::Invalid(Invalid::Receive)) => {
                let irq = self.controller.take_irq(b, h).await?;
                let mut r = self.consume(irq);
                r.tx = Some(Completion::Discarded);
                Ok(r)
            }
            Err(e) => Err(e),
        }
    }
}
