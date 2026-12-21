//! Split PMIC port for the USB PD worker. The CC and adapter controls
//! live in a [`Lines`] provider. The parent SPMI arbiter latches, masks
//! and acknowledges IRQ sources, then supplies one snapshot to `take`.
//! linux: `qpnp-pdphy.c` and `policy_engine.c`.
use crate::{Controller, Error, Fault, Filter, Invalid, Irq, Report, Result, Tx};
use charger::pd::{
    Arbitration, Interrupt, Lines, Phy, Report as Snapshot, Threshold, Tx as Operation,
};
use hw::{Diag, Kind, Sleep, error::BusError};
use spmi::Spmi;
use usb_pd::{Completion, Roles};

/// A shared arbiter's interrupt worker. A synchronous closure may
/// instead take already acknowledged lines from a queue.
pub trait Interrupts<B: ?Sized> {
    /// Drain pending causes once, under the parent's own bounds.
    fn take<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> impl Future<Output = core::result::Result<Irq, Kind>>;
}
impl<B: ?Sized, F: FnMut(&mut B) -> core::result::Result<Irq, Kind>> Interrupts<B> for F {
    fn take<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        _: &H,
    ) -> impl Future<Output = core::result::Result<Irq, Kind>> {
        core::future::ready(self(b))
    }
}
/// One policy link over a shared SPMI bus. `take` must promptly consume
/// the pending lines for this peripheral, including simultaneous causes.
/// The caller handles physical unplug from the separate CC controller.
pub struct Link<'a, C: ?Sized, F> {
    /// Active packet controller.
    pub controller: &'a mut Controller,
    /// PMIC CC and voltage control.
    pub lines: &'a mut C,
    /// Enable SOP' traffic when supplying VCONN.
    pub cable: bool,
    /// Async parent IRQ drain. Return an empty IRQ if none is pending.
    pub take: F,
}
pub(crate) fn interrupt(k: Kind) -> Error {
    if k == Kind::Gone {
        Error::Gone
    } else {
        Fault::Interrupt(k).into()
    }
}
fn line(e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        k => Fault::Lines(k).into(),
    }
}
impl<B: Spmi + ?Sized, C: Lines<B> + ?Sized, F> Lines<B> for Link<'_, C, F> {
    type Error = Error;
    async fn arbitrate<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        op: Arbitration,
    ) -> Result<bool> {
        self.lines.arbitrate(b, h, op).await.map_err(line)
    }
    async fn threshold<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        setting: Threshold,
    ) -> Result<()> {
        self.lines.threshold(b, h, setting).await.map_err(line)
    }
}
pub(crate) const fn signal(hard: bool, irq: Irq) -> Option<Interrupt> {
    if hard {
        Some(Interrupt::Hard)
    } else if irq.fast_swap() {
        Some(Interrupt::Fast)
    } else if irq.overflow() {
        Some(Interrupt::Loss)
    } else {
        None
    }
}
impl<C: ?Sized, F> Link<'_, C, F> {
    async fn consume<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        report: Report,
    ) -> Result<Snapshot>
    where
        C: Lines<B>,
    {
        let mut interrupt = signal(report.hard_reset, report.irq);
        let rx = if report.hard_reset || report.irq.fast_swap() {
            // Withdraw the old sink budget immediately on hard reset
            // or a physical fast swap, even without a new CC edge. Keep
            // RX pending until the worker has handled the power event.
            self.threshold(b, h, Threshold::Transition(None)).await?;
            None
        } else {
            match self.controller.receive(b, h).await {
                Ok(frame) => frame,
                Err(
                    Error::Device(Fault::Packet(_) | Fault::Size(_))
                    | Error::Unsupported(crate::Unsupported::Target(_)),
                ) => {
                    interrupt = Some(Interrupt::Loss);
                    None
                }
                Err(e) => return Err(e),
            }
        };
        Ok(Snapshot {
            interrupt,
            tx: report.completion,
            rx,
        })
    }
}
impl<B, C, F> Phy<B> for Link<'_, C, F>
where
    B: Spmi + ?Sized,
    C: Lines<B> + ?Sized,
    F: Interrupts<B>,
{
    async fn configure<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        roles: Roles,
    ) -> Result<()> {
        self.controller
            .configure(
                b,
                h,
                roles,
                Filter {
                    cable: self.cable,
                    ..Filter::PORT
                },
            )
            .await
    }
    async fn poll<H: Sleep + Diag + ?Sized>(&mut self, b: &mut B, h: &H) -> Result<Snapshot> {
        let irq = self.take.take(b, h).await.map_err(interrupt)?;
        let report = self.controller.on_irq(b, h, irq).await?;
        self.consume(b, h, report).await
    }
    async fn transmit<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        tx: Operation,
    ) -> Result<Snapshot> {
        let op = match tx {
            Operation::Message(f) => Tx::Message(f),
            Operation::Signal(reset, _) => Tx::Signal(reset),
        };
        let report = match self.controller.submit(b, h, op).await {
            Ok(()) => self.controller.finish(b, h, &mut self.take).await?,
            Err(Error::Invalid(Invalid::Pending)) => {
                let mut snapshot = self.poll(b, h).await?;
                snapshot.tx = Some(Completion::Discarded);
                return Ok(snapshot);
            }
            Err(e) => return Err(e),
        };
        self.consume(b, h, report).await
    }
}
