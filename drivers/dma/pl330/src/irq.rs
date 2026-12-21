//! Event and fault handling. linux: `drivers/dma/pl330.c` pl330_update.
use crate::{
    Controller, Fault, Invalid, Phase, Result, State, Token, Wait,
    ctrl::{full, read},
    regs as r,
};
use hw::{Barrier, Diag, DmaBuffer, Fence, Hal, Mmio, lifecycle::enter, wait};

/// Identity within a controller. Zero issue denotes a shared line.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Source {
    power: u64,
    issue: u64,
}

/// Acknowledged event bits and sticky faults.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    source: Source,
    /// Interrupt events acknowledged on behalf of this owner.
    pub events: u32,
    /// Manager fault type.
    pub manager: Option<u32>,
    /// Faulted physical channels.
    pub channels: u8,
    /// Captured FTC values, valid where `channels` has a bit set.
    pub faults: [u32; r::CHANNELS],
}
impl Irq {
    /// Whether the handler found any work.
    #[must_use]
    pub const fn pending(&self) -> bool {
        self.events != 0 || self.manager.is_some() || self.channels != 0
    }
}
/// Deferred effects indexed by physical channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Notice {
    /// Finite transfers ready for stop and reclamation.
    pub completed: u8,
    /// Cyclic channels with at least one new period.
    pub periods: u8,
    /// Channels with faults. Stop these before reuse.
    pub failed: u8,
    /// The manager needs recovery.
    pub manager: bool,
}
/// Split IRQ-side handle for an active power epoch.
#[derive(Clone)]
pub struct IrqHandle<M> {
    source: Source,
    mmio: M,
    channels: u8,
    events: u32,
}
fn snapshot(m: &impl Mmio, channels: u8, events: u32, source: Source) -> Result<Irq> {
    let manager = if read(m, r::FSM)? & 1 != 0 {
        Some(full(m, r::FTM)?)
    } else {
        None
    };
    let channels = (read(m, r::FSC)? as u8) & channels;
    let mut faults = [0; r::CHANNELS];
    for (i, kind) in faults.iter_mut().enumerate() {
        if channels & (1 << i) != 0 {
            *kind = full(m, r::FTC.at(i, 4))?;
        }
    }
    let events = full(m, r::INTSTATUS)? & events;
    if events != 0 {
        m.write(r::INTCLR, events);
        // Flush W1C before parent EOI. An event reasserting meanwhile
        // remains pending for the next capture.
        read(m, r::FSM)?;
    }
    Ok(Irq {
        source,
        events,
        manager,
        channels,
        faults,
    })
}
impl<M: Mmio> IrqHandle<M> {
    /// Read sticky faults and acknowledge enabled, owned events only.
    /// No sleeping, DMA access or modification of the debug port.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        snapshot(&self.mmio, self.channels, self.events, self.source)
    }
}
impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// Split a shared IRQ handle while the controller is powered.
    /// Recreate after resume. Drain it before reusing events or use
    /// [`Self::channel_irq`] to tie capture to one program.
    pub fn irq_handle(&self) -> Result<IrqHandle<M>>
    where
        M: Clone,
    {
        self.running()?;
        Ok(IrqHandle {
            mmio: self.mmio.clone(),
            source: Source {
                power: self.power,
                issue: 0,
            },
            channels: self.channels,
            events: self.events,
        })
    }
    /// Isolate a single running transfer for a peripheral IRQ owner.
    /// The handle consumes only that channel's event, leaving siblings
    /// pending. Unroute it before stopping or releasing this program.
    /// Late snapshots are rejected even if the lease itself is reused.
    pub fn channel_irq(&self, token: Token) -> Result<IrqHandle<M>>
    where
        M: Clone,
    {
        self.running()?;
        let slot = self.slot(token)?;
        if slot.phase != Phase::Running {
            return Err(Invalid::State.into());
        }
        Ok(IrqHandle {
            mmio: self.mmio.clone(),
            source: Source {
                power: self.power,
                issue: slot.issue,
            },
            channels: 1 << token.index(),
            events: token.event(),
        })
    }

    pub(crate) fn check_fault(&self, token: Token) -> Result<()> {
        let m = &self.mmio;
        if read(m, r::FSM)? & 1 != 0 {
            return Err(Fault::Manager(full(m, r::FTM)?).into());
        }
        if read(m, r::FSC)? & (1 << token.index()) != 0 {
            return Err(Fault::Channel {
                id: token.binding().channel,
                kind: full(m, r::FTC.at(token.index(), 4))?,
            }
            .into());
        }
        Ok(())
    }
    /// Deliver a captured snapshot once. Faults preempt completion.
    /// Cyclic periods may have coalesced. Inspect the memory-side cursor
    /// and synchronize the completed ranges before consuming them.
    pub fn on_irq(&mut self, h: &(impl Barrier + Diag + ?Sized), irq: Irq) -> Result<Notice> {
        self.running()?;
        if irq.source.power != self.power
            || (irq.source.issue != 0
                && irq.manager.is_none()
                && !self
                    .slots
                    .iter()
                    .flatten()
                    .any(|slot| slot.phase == Phase::Running && slot.issue == irq.source.issue))
        {
            return Err(Invalid::Stale.into());
        }
        if irq.pending() {
            h.fence(Fence::DmaRead);
        }
        let mut notice = Notice {
            manager: irq.manager.is_some(),
            ..Notice::default()
        };
        for slot in self.slots.iter_mut().flatten() {
            let bit = 1 << slot.token.index();
            if notice.manager || irq.channels & bit != 0 {
                slot.phase = Phase::Failed;
                notice.failed |= bit;
            } else if slot.phase == Phase::Running && irq.events & slot.token.event() != 0 {
                if slot.program.is_some_and(|p| p.ring.is_some()) {
                    notice.periods |= bit;
                } else {
                    slot.phase = Phase::Complete;
                    notice.completed |= bit;
                }
            }
        }
        if notice.manager {
            enter(h, &mut self.state, State::Failed);
        }
        Ok(notice)
    }
    /// Nonblocking version of [Self::wait]. Acknowledge this lease's
    /// event only. The caller serializes against interrupt service.
    #[inline]
    pub fn poll_event(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        token: Token,
    ) -> Result<Option<Notice>> {
        self.running()?;
        if self.phase(token)? != Phase::Running {
            return Err(Invalid::State.into());
        }
        let bit = 1 << token.index();
        let irq = snapshot(
            &self.mmio,
            bit,
            token.event(),
            Source {
                power: self.power,
                issue: 0,
            },
        )?;
        if !irq.pending() {
            return Ok(None);
        }
        let notice = self.on_irq(h, irq)?;
        if let Some(kind) = irq.manager {
            return Err(Fault::Manager(kind).into());
        }
        if irq.channels & bit != 0 {
            return Err(Fault::Channel {
                id: token.binding().channel,
                kind: irq.faults[token.index()],
            }
            .into());
        }
        Ok(Some(notice))
    }
    /// Poll a single reserved channel for a finite completion or a
    /// cyclic period. Do not service that event through a separate IRQ
    /// handler at the same time. Leaves unrelated events pending.
    pub async fn wait(&mut self, h: &(impl Hal + ?Sized), token: Token) -> Result<Notice> {
        let bound = self.cfg.timeouts.event;
        wait::until(h, Wait::Event, bound, || {
            self.poll_event(h, token).transpose()
        })
        .await?
    }
}
