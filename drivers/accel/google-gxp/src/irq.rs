//! Independent top halves for Callisto mailbox and watchdog lines.
//! linux: gxp-mcu-platform.c gxp_mcu_wdg_irq_handler.
use crate::{Controller, Fault, Result, error::queue, power::read, regs, wire};
use gcip_mailbox as mailbox;
use hw::{Diag, DmaBuffer, Mmio};

/// Physical interrupt source selected by the caller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Line {
    /// Kernel control replies and reverse messages.
    Control,
    /// User replies.
    User,
    /// Dedicated MCU watchdog expiry.
    Watchdog,
}
/// One acknowledged interrupt.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Irq {
    /// Control response or auxiliary bits.
    Control(mailbox::Irq),
    /// UCI response or auxiliary bits.
    User(mailbox::Irq),
    /// Raw watchdog control before clearing.
    Watchdog(u32),
}
enum Source<M> {
    Control(mailbox::IrqHandle<M>),
    User(mailbox::IrqHandle<M>),
    Watchdog(M),
}
/// One MMIO-only IRQ endpoint. Bind the watchdog variant exclusively to
/// its dedicated interrupt. It always clears and disables that timer.
pub struct IrqHandle<M>(Source<M>);
impl<M: Mmio> IrqHandle<M> {
    /// Capture and acknowledge only this endpoint, without waiting.
    #[inline]
    pub fn take_irq(&self) -> Result<Option<Irq>> {
        match &self.0 {
            Source::Control(m) => Ok(m.take_irq().map_err(queue)?.map(Irq::Control)),
            Source::User(m) => Ok(m.take_irq().map_err(queue)?.map(Irq::User)),
            Source::Watchdog(m) => {
                m.write(regs::WDOG_KEY, wire::KEY);
                let word = read(m, regs::WDOG_CONTROL)?;
                m.write(
                    regs::WDOG_CONTROL,
                    (word | wire::WATCHDOG_CLEAR) & !wire::WATCHDOG_ENABLE,
                );
                Ok(Some(Irq::Watchdog(word)))
            }
        }
    }
}
impl<M: Mmio, D: DmaBuffer, const J: usize, const C: usize> Controller<M, D, J, C> {
    /// Independent top half for one enabled line.
    pub fn irq_handle(&self, line: Line) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle(match line {
            Line::Control => Source::Control(self.control.irq_handle()),
            Line::User => Source::User(self.user.irq_handle()),
            Line::Watchdog => Source::Watchdog(self.local.regs.clone()),
        })
    }
    /// Record the captured sources. A watchdog fault invalidates new
    /// submissions immediately. Returns whether response work is pending.
    #[inline]
    pub fn on_irq(&mut self, h: &(impl Diag + ?Sized), irq: Irq) -> Result<bool> {
        self.running()?;
        match irq {
            Irq::Control(i) => self.control.on_irq(i).map_err(queue),
            Irq::User(i) => self.user.on_irq(i).map_err(queue),
            Irq::Watchdog(_) => {
                self.signals.watchdog();
                Err(self.fail(h, Fault::Crash(0x100).into()))
            }
        }
    }
    /// Consume non-queue bits, ordered control then user.
    pub fn take_auxiliary(&mut self) -> [u32; 2] {
        [self.control.take_auxiliary(), self.user.take_auxiliary()]
    }
}
