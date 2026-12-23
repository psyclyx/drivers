//! Fault records, worker acknowledgement and explicit stall resolution.
use crate::{
    Caps, Controller, Fault, Invalid, Result,
    regs::{
        CBFRSYNRA, CONTEXTIDR, FAR, FSR, FSYNR0, FSYNR1, GFSR, GFSYNR0, GFSYNR1, GFSYNR2, MULTI,
        RESUME, RESUME_TERMINATE, SS, TTBR0,
    },
    regs::{faults, read},
};
use hw::{Barrier, Fence, Mmio};
use iommu::{Access, Reason};

/// Global fault status from [`IrqHandle::take_global`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Global {
    /// GFSR.
    pub status: u32,
    /// GFSYNR0 to GFSYNR2.
    pub syndrome: [u32; 3],
    routes: u64,
}

/// One context fault from [`IrqHandle::take_irq`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Event {
    /// Context index.
    pub bank: u8,
    /// FSR, including stall and multiple fault flags.
    pub status: u32,
    /// Fault address.
    pub address: u64,
    /// FSYNR0 and FSYNR1.
    pub syndrome: [u32; 2],
    /// CBFRSYNRA.
    pub master: u32,
    /// TTBR0 when the record was read. An external writer that did not
    /// stall may have switched tables since the fault.
    pub ttbr0: u64,
    /// CONTEXTIDR when the record was read.
    pub contextidr: u32,
    routes: u64,
}

impl Event {
    /// The offending transaction is still held by hardware.
    #[must_use]
    pub const fn stalled(&self) -> bool {
        self.status & SS != 0
    }
    /// A second transaction faulted before service.
    #[must_use]
    pub const fn multiple(&self) -> bool {
        self.status & MULTI != 0
    }
    /// Stream ID.
    #[must_use]
    pub const fn sid(&self) -> u16 {
        self.master as u16
    }
    /// Address space of the table in [`ttbr0`](Self::ttbr0).
    #[must_use]
    pub const fn asid(&self) -> u16 {
        (self.ttbr0 >> 48) as u16
    }
    /// The same fault, whichever table is live by now.
    fn same(self, other: Self) -> bool {
        let tables = |e| Self {
            ttbr0: 0,
            contextidr: 0,
            ..e
        };
        tables(self) == tables(other)
    }
}
impl From<Event> for iommu::Fault {
    fn from(e: Event) -> Self {
        let reason = if e.status & 8 != 0 {
            Reason::Permission
        } else if e.status & 0x82 != 0 {
            Reason::Unmapped
        } else if e.status & 0x10 != 0 {
            Reason::Fetch
        } else {
            Reason::Other
        };
        Self {
            device: u32::from(e.sid()),
            access: if e.syndrome[0] & 16 != 0 {
                Access::Write
            } else {
                Access::Read
            },
            reason,
            iova: e.address,
            pasid: None,
            code: e.status.trailing_zeros() as u8,
        }
    }
}
/// Resolution of a stalled request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Resume {
    /// Retry after repairing and synchronizing the mapping.
    Retry,
    /// Return an abort to the master.
    Terminate,
}

/// Clear the fault cause before issuing RESUME. The stall and multiple
/// indicators qualify the record, so check the original cause bits.
/// linux: arm_smmu_context_fault.
pub(crate) fn resolve(
    h: &(impl Barrier + ?Sized),
    cb: &impl Mmio,
    status: u32,
    resume: Resume,
) -> Result<()> {
    cb.write(FSR, status);
    if faults(cb)? & status & !(SS | MULTI) != 0 {
        return Err(Fault::Readback(FSR.offset).into());
    }
    if status & SS != 0 {
        h.fence(Fence::Full);
        cb.write(
            RESUME,
            if resume == Resume::Retry {
                0
            } else {
                RESUME_TERMINATE
            },
        );
        // RESUME is a command. Flush it before unmasking the line,
        // allowing a new fault from a retried request.
        read(cb, FSR)?;
    }
    Ok(())
}

/// Read-only top half. Mask the line externally until service.
#[derive(Debug, Clone, Copy)]
pub struct IrqHandle<M> {
    m: M,
    caps: Caps,
    banks: u128,
    routes: u64,
}
impl<M: Mmio> IrqHandle<M> {
    /// Capture the global fault line without clearing it.
    pub fn take_global(&self) -> Result<Option<Global>> {
        let status = read(&self.m, GFSR)?;
        if status == 0 {
            return Ok(None);
        }
        let syndrome = [
            self.m.read(GFSYNR0),
            self.m.read(GFSYNR1),
            self.m.read(GFSYNR2),
        ];
        read(&self.m, GFSR)?;
        Ok(Some(Global {
            status,
            syndrome,
            routes: self.routes,
        }))
    }
    /// Capture an owned context's syndrome before the W1C.
    pub fn take_irq(&self, bank: u8) -> Result<Option<Event>> {
        if bank >= self.caps.banks || self.banks & (1 << bank) == 0 {
            return Err(Invalid::Bank.into());
        }
        let cb = self.m.window(self.caps.bank(bank));
        let status = faults(&cb)?;
        if status == 0 {
            return Ok(None);
        }
        let address = cb.read(FAR);
        let syndrome = [cb.read(FSYNR0), cb.read(FSYNR1)];
        let master = self
            .m
            .window(self.caps.page)
            .read(CBFRSYNRA.at(usize::from(bank), 4));
        let (ttbr0, contextidr) = (cb.read(TTBR0), cb.read(CONTEXTIDR));
        faults(&cb)?;
        Ok(Some(Event {
            bank,
            status,
            address,
            syndrome,
            master,
            ttbr0,
            contextidr,
            routes: self.routes,
        }))
    }
}
impl<M: Mmio> Controller<M> {
    /// Snapshot the owned banks. Recreate after attach or detach.
    pub fn irq_handle(&self) -> Result<IrqHandle<&M>> {
        Ok(IrqHandle {
            m: &self.m,
            caps: self.ready()?,
            banks: self.active,
            routes: self.routes,
        })
    }
    /// Independent IRQ view for a cloneable mapping. Retire before any
    /// routing change or shutdown and reacquire afterwards.
    pub fn split_irq(&self) -> Result<IrqHandle<M>>
    where
        M: Clone,
    {
        Ok(IrqHandle {
            m: self.m.clone(),
            caps: self.ready()?,
            banks: self.active,
            routes: self.routes,
        })
    }
    /// Acknowledge only the captured global bits.
    pub fn on_global(&mut self, e: Global) -> Result<()> {
        let Some(now) = self.irq_handle()?.take_global()? else {
            return Err(Invalid::Stale.into());
        };
        if now.routes != e.routes || now.syndrome != e.syndrome || now.status & e.status != e.status
        {
            return Err(Invalid::Stale.into());
        }
        self.m.write(GFSR, e.status);
        read(&self.m, GFSR)?;
        Ok(())
    }
    /// Clear the fault before retry or termination. A changed record must
    /// be captured again rather than releasing the wrong transaction.
    pub fn on_irq(&mut self, h: &impl Barrier, e: Event, resume: Resume) -> Result<()> {
        let caps = self.owned_bank(e.bank)?;
        let now = self.irq_handle()?.take_irq(e.bank)?;
        if !now.is_some_and(|now| now.same(e)) {
            return Err(Invalid::Stale.into());
        }
        let cb = self.m.window(caps.bank(e.bank));
        resolve(h, &cb, e.status, resume)
    }
}
