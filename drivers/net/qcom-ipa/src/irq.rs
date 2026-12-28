//! AP interrupt ownership. linux: ipa_interrupt_process,
//! ipa_interrupt_suspend_clear_all and ipa3_uc_response_hdlr.
use crate::{
    Controller, Fault, Invalid, Result,
    regs::{Causes, read, uc},
    row::{Row, Version},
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
    /// Error sources of IPA 5.5. It reports unit errors as one fatal cause.
    pub const ERRORS_V5: Self = Self(Self::SNOC.0 | Self::FATAL.0);
}
impl Version {
    const fn errors(self) -> Causes {
        match self {
            Self::V4_11 => Causes::ERRORS,
            Self::V5_5 => Causes::ERRORS_V5,
        }
    }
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
    /// Endpoints 32 and up with wake activity, only on IPA 5.x.
    pub suspended_high: u32,
    /// Endpoints 32 and up reporting HOLB drop, only on IPA 5.x.
    pub dropped_high: u32,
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
    /// Latched wake endpoints 32 and up, only on IPA 5.x.
    pub suspended_high: u32,
    /// Latched HOLB drop endpoints 32 and up, only on IPA 5.x.
    pub dropped_high: u32,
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
    row: &'static Row,
}
impl<M: Mmio, S: Mmio> IrqHandle<M, S> {
    /// Sample sources once. Acknowledge microcontroller messages before
    /// fetching their payloads and endpoint activity after reading its mask.
    pub fn take_irq(&self, b: &impl Barrier) -> Result<Irq> {
        let m = &self.registers;
        let row = self.row;
        let causes = Causes(read(m, row.IPA_IRQ_STTS)? & read(m, row.IPA_IRQ_EN)?);
        let mut got = Irq {
            causes,
            suspended: 0,
            dropped: 0,
            suspended_high: 0,
            dropped_high: 0,
            event: None,
            response: None,
        };
        let uc_bits = causes.0 & (Causes::EVENT.0 | Causes::RESPONSE.0);
        if uc_bits != 0 {
            m.write(row.IPA_IRQ_CLR, uc_bits);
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
            let mask = row.bitmap(m, row.IRQ_SUSPEND_INFO)?;
            row.set(m, row.IRQ_SUSPEND_CLR, mask);
            (got.suspended, got.suspended_high) = (mask as u32, (mask >> 32) as u32);
        }
        if causes.contains(Causes::DROP) {
            let mask = row.bitmap(m, row.HOLB_DROP_IRQ_INFO)?;
            row.set(m, row.HOLB_DROP_IRQ_CLR, mask);
            (got.dropped, got.dropped_high) = (mask as u32, (mask >> 32) as u32);
        }
        let rest = causes.0 & !uc_bits;
        if rest != 0 {
            m.write(row.IPA_IRQ_CLR, rest);
        }
        if !causes.is_empty() {
            read(m, row.IPA_VERSION)?;
        }
        Ok(got)
    }
}
impl<M: Mmio, S: Mmio> Controller<'_, M, S> {
    /// Configure wake and HOLB drop notifications for assigned consumers.
    /// Microcontroller replies, events and faults remain enabled.
    pub fn interrupts(&self, wake: u32, drop: u32) -> Result<()> {
        self.interrupts_wide(u64::from(wake), u64::from(drop))
    }
    /// [`Self::interrupts`] for every endpoint, including those from 32 up.
    pub fn interrupts_wide(&self, wake: u64, drop: u64) -> Result<()> {
        self.hardware()?;
        if (wake | drop) & !self.config.consumers_wide(false) != 0 {
            return Err(Invalid::Direction.into());
        }
        let mut mask = Causes::EVENT | Causes::RESPONSE | self.version.errors();
        if wake != 0 {
            mask |= Causes::SUSPEND;
        }
        if drop != 0 {
            mask |= Causes::DROP;
        }
        let row = self.row();
        row.set(&self.m, row.IRQ_SUSPEND_EN, wake);
        row.set(&self.m, row.HOLB_DROP_IRQ_EN, drop);
        self.m.write(row.IPA_IRQ_EN, mask.0);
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
            row: self.row(),
        })
    }
    /// Retain wake, drop and event notifications even if a fault shares an IRQ.
    pub fn on_irq(&mut self, irq: Irq) -> Result<()> {
        self.hardware()?;
        self.notifications.suspended |= irq.suspended;
        self.notifications.dropped |= irq.dropped;
        self.notifications.suspended_high |= irq.suspended_high;
        self.notifications.dropped_high |= irq.dropped_high;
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
        if irq.causes.0 & self.version.errors().0 != 0 {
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
            row: self.row(),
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
