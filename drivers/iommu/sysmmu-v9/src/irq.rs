//! Fault snapshots for ordinary MMIO and secure SFRs.
//! linux: samsung-iommu-fault-v9.c, sysmmu_get_interrupt_info,
//! sysmmu_clear_interrupt and clear_sec_fault.
use crate::{
    Controller, Error, Fault, Invalid, Result,
    ctrl::single,
    regs::{
        FAULT_CLEAR_VM, FAULT_INFO0_VM, FAULT_INFO1_VM, FAULT_INFO2_VM, FAULT_STATUS_VM,
        FAULT_VA_VM,
    },
    regs::{read, vm},
};
use hw::{DmaBuffer, Kind, Mmio, error::BusError};
use iommu::{Access, Reason};
use smccc::{Function, Monitor};

/// First pending fault in one VM.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Event {
    /// Faulting VM.
    pub vid: u8,
    /// Pending causes at capture.
    pub status: u32,
    /// Low VA bits.
    pub low: u32,
    /// Address extension, access and burst.
    pub info0: u32,
    /// Non-secure AXI transaction ID.
    pub axi: Option<u32>,
    /// Non-secure PMMU and stream IDs.
    pub stream: Option<u32>,
    /// Originated in secure firmware.
    pub secure: bool,
}

impl Event {
    /// Address bits 35 through 32 are present when INFO0.VA_36 is set.
    #[must_use]
    pub const fn address(self) -> u64 {
        let hi = if self.info0 & (1 << 21) != 0 {
            ((self.info0 as u64) & 0x03c0_0000) << 10
        } else {
            0
        };
        hi | self.low as u64
    }
    /// Address space ID.
    #[must_use]
    pub const fn asid(self) -> u16 {
        self.info0 as u16
    }
    /// Raw burst LEN field.
    #[must_use]
    pub const fn burst(self) -> u8 {
        ((self.info0 >> 16) & 15) as u8
    }
    /// Private MMU.
    #[must_use]
    pub fn pmmu(self) -> Option<u8> {
        self.stream.map(|v| (v >> 24) as u8)
    }
    /// Faulting master within the private MMU.
    #[must_use]
    pub fn sid(self) -> Option<u32> {
        self.stream.map(|v| v & 0x00ff_ffff)
    }
}
impl From<Event> for iommu::Fault {
    fn from(e: Event) -> Self {
        let code = e.status.trailing_zeros() as u8;
        Self {
            device: e.stream.unwrap_or(u32::MAX),
            iova: e.address(),
            code,
            access: if e.info0 & 1 << 20 == 0 {
                Access::Read
            } else {
                Access::Write
            },
            reason: match code {
                0 => Reason::Fetch,
                1 => Reason::Unmapped,
                2 => Reason::Permission,
                3 => Reason::Config,
                _ => Reason::Other,
            },
            pasid: Some(u32::from(e.vid)),
        }
    }
}
/// Read-only top half. Keep the platform line masked until on_irq.
#[derive(Debug, Clone, Copy)]
pub struct IrqHandle<M> {
    m: M,
    vids: u8,
}
impl<M: Mmio> IrqHandle<M> {
    fn event(&self, vid: u8) -> Result<Option<Event>> {
        let m = &self.m;
        let status = read(m, vm(FAULT_STATUS_VM, vid))? & 31;
        if status == 0 {
            return Ok(None);
        }
        let low = m.read(vm(FAULT_VA_VM, vid));
        let info0 = m.read(vm(FAULT_INFO0_VM, vid));
        let axi = Some(m.read(vm(FAULT_INFO1_VM, vid)));
        let stream = Some(m.read(vm(FAULT_INFO2_VM, vid)));
        read(m, vm(FAULT_STATUS_VM, vid))?;
        Ok(Some(Event {
            vid,
            status,
            low,
            info0,
            axi,
            stream,
            secure: false,
        }))
    }
    /// First pending VM. Repeat after servicing a shared line.
    pub fn take_irq(&self) -> Result<Option<Event>> {
        for vid in 0..8 {
            if self.vids & (1 << vid) != 0
                && let Some(e) = self.event(vid)?
            {
                return Ok(Some(e));
            }
        }
        Ok(None)
    }
}
impl<M: Mmio, D: DmaBuffer> Controller<'_, M, D> {
    /// A borrowed non-secure IRQ view.
    pub fn irq_handle(&self) -> Result<IrqHandle<&M>> {
        self.ready()?;
        Ok(IrqHandle {
            m: &self.m,
            vids: self.cfg.vids,
        })
    }
    /// Independent IRQ view. Retire it before suspend or teardown.
    pub fn split_irq(&self) -> Result<IrqHandle<M>>
    where
        M: Clone,
    {
        self.ready()?;
        Ok(IrqHandle {
            m: self.m.clone(),
            vids: self.cfg.vids,
        })
    }
    /// Acknowledge a captured record after resolution, including any
    /// required IOTLB synchronization. Refuse a changed record.
    pub fn on_irq(&mut self, e: Event) -> Result<()> {
        if e.secure
            || self.cfg.vids & single(e.vid)? == 0
            || self.irq_handle()?.event(e.vid)? != Some(e)
        {
            return Err(Invalid::Stale.into());
        }
        self.m.write(vm(FAULT_CLEAR_VM, e.vid), e.status);
        // Drain the W1C before the parent interrupt can be unmasked.
        // A new fault may already be pending.
        read(&self.m, vm(FAULT_STATUS_VM, e.vid))?;
        Ok(())
    }
}
/// Secure register service, separate from ordinary MMIO.
#[derive(Clone, Copy, Debug)]
pub struct Secure {
    base: u32,
    vids: u8,
}
impl Secure {
    /// Use the physical base of the secure aperture and authorized VM mask.
    pub fn new(base: u32, vids: u8) -> Result<Self> {
        if !base.is_multiple_of(4096) || base.checked_add(0xffff).is_none() {
            return Err(Invalid::Window.into());
        }
        if vids == 0 {
            return Err(Invalid::Vid.into());
        }
        Ok(Self { base, vids })
    }
    fn invoke(m: &mut impl Monitor, function: u32, addr: u32, value: u32) -> Result<u32> {
        let f = Function::parse(function).ok_or(Error::Invalid(Invalid::Window))?;
        let r = m
            .invoke(f.frame([u64::from(addr), u64::from(value), 0, 0, 0, 0, 0]))
            .map_err(|e| match e.bus_kind() {
                Kind::Gone => Error::Gone,
                k => Error::Device(Fault::Conduit(k)),
            })?;
        let code = r[0] as u32;
        if code >> 16 == 0xdead || code == u32::MAX {
            return Err(Fault::Secure(code).into());
        }
        Ok(code)
    }
    fn read(self, m: &mut impl Monitor, vid: u8, reg: hw::Reg<u32>) -> Result<u32> {
        Self::invoke(m, 0x8200_20d0, self.base + vm(reg, vid).offset as u32, 0)
    }
    /// Secure fault information contains only the address and INFO0.
    pub fn take_irq(self, m: &mut impl Monitor) -> Result<Option<Event>> {
        for vid in 0..8 {
            if self.vids & (1 << vid) == 0 {
                continue;
            }
            let status = self.read(m, vid, FAULT_STATUS_VM)? & 31;
            if status != 0 {
                return Ok(Some(Event {
                    vid,
                    status,
                    low: self.read(m, vid, FAULT_VA_VM)?,
                    info0: self.read(m, vid, FAULT_INFO0_VM)?,
                    axi: None,
                    stream: None,
                    secure: true,
                }));
            }
        }
        Ok(None)
    }
    /// Firmware adds FAULT_CLEAR_VM itself. Only PTW, page and access
    /// faults can be cleared through this ABI.
    pub fn acknowledge(self, m: &mut impl Monitor, e: Event) -> Result<()> {
        if !e.secure
            || self.vids & single(e.vid)? == 0
            || e.status.trailing_zeros() >= 3
            || self.take_irq(m)? != Some(e)
        {
            return Err(Invalid::Stale.into());
        }
        let status = Self::invoke(
            m,
            0x8200_20d7,
            self.base + 4096 * u32::from(e.vid),
            e.status & 7,
        )?;
        if status != 0 {
            return Err(Fault::Secure(status).into());
        }
        Ok(())
    }
}
