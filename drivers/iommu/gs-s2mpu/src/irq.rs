//! Fault reports. linux: pkvm-s2mpu-faults-v9.c.
use crate::{
    Controller, Fault, Invalid, Result,
    regs::read,
    regs::{
        FAULT_INFO, FAULT_INFO1, FAULT_INFO2, FAULT_PA_HIGH, FAULT_PA_LOW, FAULT_STATUS,
        INTERRUPT_CLEAR,
    },
};
use hw::Mmio;
use iommu::{Access, Reason};
/// One captured S2MPU violation. Obtain it via [`IrqHandle::take_irq`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Event {
    /// Virtual ID.
    pub vid: u8,
    /// Physical address.
    pub address: u64,
    /// Access type and fault class.
    pub info: u32,
    /// AXI ID.
    pub axi: u32,
    /// PMMU and stream ID.
    pub stream: u32,
    binding: (u64, u8),
}

impl Event {
    /// PMMU selector.
    pub const fn pmmu(&self) -> u8 {
        (self.stream >> 24) as u8
    }
    /// Stream number.
    pub const fn sid(&self) -> u32 {
        self.stream & 0x00ff_ffff
    }
    /// Raw AXI burst length.
    pub const fn length(&self) -> u8 {
        ((self.info >> 16) & 15) as u8
    }
    /// Protection fault type.
    pub const fn code(&self) -> u8 {
        ((self.info >> 21) & 7) as u8
    }
}
impl From<Event> for iommu::Fault {
    fn from(e: Event) -> Self {
        Self {
            device: e.stream,
            iova: e.address,
            pasid: Some(u32::from(e.vid)),
            reason: match e.code() {
                1 => Reason::Fetch,
                2 => Reason::Permission,
                4 => Reason::Config,
                _ => Reason::Other,
            },
            code: e.code(),
            access: if e.info & 1 << 20 != 0 {
                Access::Write
            } else {
                Access::Read
            },
        }
    }
}
/// Top half. Only the owning platform should read and clear these records.
#[derive(Clone, Copy, Debug)]
pub struct IrqHandle<M> {
    m: M,
    vids: u8,
    epochs: [u64; 8],
}
impl<M: Mmio> IrqHandle<M> {
    /// Snapshot and acknowledge a single fault. Repeat until the shared
    /// line is empty, applying the platform's interrupt budget.
    pub fn take_irq(&self) -> Result<Option<Event>> {
        let mask = read(&self.m, FAULT_STATUS)? as u8 & self.vids;
        if mask == 0 {
            return Ok(None);
        }
        let vid = mask.trailing_zeros() as u8;
        let i = usize::from(vid);
        let hi = read(&self.m, FAULT_PA_HIGH.at(i, 32))?;
        let low = self.m.read(FAULT_PA_LOW.at(i, 32));
        let info = read(&self.m, FAULT_INFO.at(i, 32))?;
        if ((info >> 24) & 7) as u8 != vid {
            return Err(Fault::Syndrome.into());
        }
        let address = (u64::from(hi) << 32) | u64::from(low);
        let axi = self.m.read(FAULT_INFO1.at(i, 32));
        let stream = self.m.read(FAULT_INFO2.at(i, 32));
        if read(&self.m, FAULT_STATUS)? & (1 << vid) == 0 {
            return Err(Fault::Syndrome.into());
        }
        self.m.write(INTERRUPT_CLEAR, 1 << vid);
        // Drain the posted acknowledgement. Other faults can already
        // be pending, including a new violation on the same VID.
        read(&self.m, FAULT_STATUS)?;
        Ok(Some(Event {
            vid,
            address,
            info,
            axi,
            stream,
            binding: (self.epochs[i], vid),
        }))
    }
}
impl<M: Mmio> Controller<'_, M> {
    /// Borrow a fault reader.
    pub fn irq_handle(&self) -> Result<IrqHandle<&M>> {
        Ok(IrqHandle {
            m: &self.m,
            vids: self.ready()?.vids,
            epochs: self.epochs,
        })
    }
    /// Clone the register handle for the top half. Retire before changing
    /// VID bindings, suspend or shutdown. A new binding needs a new handle.
    pub fn split_irq(&self) -> Result<IrqHandle<M>>
    where
        M: Clone,
    {
        Ok(IrqHandle {
            m: self.m.clone(),
            vids: self.ready()?.vids,
            epochs: self.epochs,
        })
    }
    /// Resolve the fault to a current domain ID and portable record.
    /// Reject [`IrqHandle::take_irq`] records queued before rebinding.
    pub fn on_irq(&self, e: Event) -> Result<(Option<u64>, iommu::Fault)> {
        let domain = self.bound(e.vid)?;
        if e.binding != (self.epochs[usize::from(e.vid)], e.vid) {
            return Err(Invalid::Stale.into());
        }
        Ok((domain, e.into()))
    }
}
