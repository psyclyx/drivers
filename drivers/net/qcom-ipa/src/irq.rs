//! AP interrupt ownership. linux: ipa_interrupt_process,
//! ipa_interrupt_suspend_clear_all and ipa3_uc_response_hdlr.
use crate::{
    Controller, Fault, Invalid, Result,
    regs::{Causes, read, uc},
    regs::{
        HOLB_DROP_IRQ_CLR, HOLB_DROP_IRQ_EN, HOLB_DROP_IRQ_INFO, IPA_IRQ_CLR, IPA_IRQ_EN,
        IPA_IRQ_STTS, IPA_VERSION, IRQ_SUSPEND_CLR, IRQ_SUSPEND_EN, IRQ_SUSPEND_INFO,
    },
    uc::{Event, Response},
};
use hw::{Barrier, Fence, Mmio};
impl Causes {
    /// Fatal and fabric error sources.
    pub const ERRORS: Self = Self(
        Self::SNOC.0
            | Self::RX.0
            | Self::DEAGG.0
            | Self::TX.0
            | Self::PROCESS.0
            | Self::LENGTH.0
            | Self::SIZE.0
            | Self::SECTOR.0,
    );
}
/// Single AP interrupt snapshot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Irq {
    /// Active enabled sources.
    pub causes: Causes,
    /// Endpoints with wake activity.
    pub suspended: u32,
    /// Endpoints reporting HOLB drop.
    pub dropped: u32,
    /// Microcontroller event.
    pub event: Option<Event>,
    /// Microcontroller reply.
    pub response: Option<Response>,
}

/// Notifications received while servicing control operations.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Notifications {
    /// Latched wake endpoints.
    pub suspended: u32,
    /// Latched HOLB drop endpoints.
    pub dropped: u32,
    /// Last general microcontroller event.
    pub event: Option<Event>,
    /// Event ring requires service.
    pub ring: bool,
}

/// Register-only handle for interrupt context.
#[derive(Clone, Copy, Debug)]
pub struct IrqHandle<M, S> {
    registers: M,
    shared: S,
    offset: usize,
}
impl<M: Mmio, S: Mmio> IrqHandle<M, S> {
    /// Sample sources once. Acknowledge microcontroller messages before
    /// fetching their payloads and endpoint activity after reading its mask.
    pub fn take_irq(&self, b: &impl Barrier) -> Result<Irq> {
        let m = &self.registers;
        let causes = Causes(read(m, IPA_IRQ_STTS)? & read(m, IPA_IRQ_EN)?);
        let mut got = Irq {
            causes,
            suspended: 0,
            dropped: 0,
            event: None,
            response: None,
        };
        let uc_bits = causes.0 & (Causes::EVENT.0 | Causes::RESPONSE.0);
        if uc_bits != 0 {
            m.write(IPA_IRQ_CLR, uc_bits);
            b.fence(Fence::DmaRead);
            let area = self.shared.window(self.offset);
            if causes.contains(Causes::EVENT) {
                got.event = Some(Event {
                    opcode: area.read(uc::EVENT),
                    data: area.read(uc::DATA),
                });
            }
            if causes.contains(Causes::RESPONSE) {
                got.response = Some(Response {
                    opcode: area.read(uc::RESPONSE),
                    data: area.read(uc::REPLY),
                    version: area.read(uc::VERSION),
                });
            }
        }
        if causes.contains(Causes::SUSPEND) {
            got.suspended = read(m, IRQ_SUSPEND_INFO)?;
            m.write(IRQ_SUSPEND_CLR, got.suspended);
        }
        if causes.contains(Causes::DROP) {
            got.dropped = read(m, HOLB_DROP_IRQ_INFO)?;
            m.write(HOLB_DROP_IRQ_CLR, got.dropped);
        }
        let rest = causes.0 & !uc_bits;
        if rest != 0 {
            m.write(IPA_IRQ_CLR, rest);
        }
        if !causes.is_empty() {
            read(m, IPA_VERSION)?;
        }
        Ok(got)
    }
}
impl<M: Mmio, S: Mmio> Controller<'_, M, S> {
    /// Configure wake and HOLB drop notifications for assigned consumers.
    /// Microcontroller replies, events and faults remain enabled.
    pub fn interrupts(&self, wake: u32, drop: u32) -> Result<()> {
        self.hardware()?;
        if (wake | drop) & !self.config.consumers(false) != 0 {
            return Err(Invalid::Direction.into());
        }
        let mut mask = Causes::EVENT | Causes::RESPONSE | Causes::ERRORS;
        if wake != 0 {
            mask |= Causes::SUSPEND;
        }
        if drop != 0 {
            mask |= Causes::DROP;
        }
        self.m.write(IRQ_SUSPEND_EN, wake);
        self.m.write(HOLB_DROP_IRQ_EN, drop);
        self.m.write(IPA_IRQ_EN, mask.0);
        self.alive()
    }
    /// Clone both mappings for a separately serialized interrupt consumer.
    pub fn irq_handle(&self) -> Result<IrqHandle<M, S>>
    where
        M: Clone,
        S: Clone,
    {
        Ok(IrqHandle {
            registers: self.m.clone(),
            shared: self.sram.clone(),
            offset: self.control_base()?,
        })
    }
    /// Retain wake, drop and event notifications even if a fault shares an IRQ.
    pub fn on_irq(&mut self, irq: Irq) -> Result<()> {
        self.hardware()?;
        self.notifications.suspended |= irq.suspended;
        self.notifications.dropped |= irq.dropped;
        if let Some(e) = irq.event {
            self.notifications.event = Some(e);
            self.notifications.ring |= e.opcode == 3;
        }
        if let Some(r) = irq.response {
            self.control.receive(r)?;
        }
        if let Some(e) = irq.event
            && e.opcode == 1
        {
            return Err(Fault::Uc(e.data).into());
        }
        if irq.causes.0 & Causes::ERRORS.0 != 0 {
            return Err(Fault::Control(irq.causes.0).into());
        }
        Ok(())
    }
    /// Poll and process one snapshot while the external consumer is excluded.
    pub fn service(&mut self, b: &impl Barrier) -> Result<Irq> {
        let irq = IrqHandle {
            registers: &self.m,
            shared: &self.sram,
            offset: self.control_base()?,
        }
        .take_irq(b)?;
        self.on_irq(irq)?;
        Ok(irq)
    }
    /// Drain latched notifications. Emptying an event ring is a separate operation.
    pub fn notifications(&mut self) -> Notifications {
        core::mem::take(&mut self.notifications)
    }
}
