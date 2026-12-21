//! Two CPU-bound interfaces with one logical TRC register layout.
//! linux: etm4_init_csdev_access, etm4x_sysreg_read, ete_sysreg_write.
use crate::{
    Caps, Error, Invalid, Result, Unsupported,
    error::{access, bus},
    regs::{OSLK, TRCIDR0, TRCIDR1, TRCIDR2, TRCIDR3, TRCIDR4, TRCIDR5, TRCOSLSR, system},
};
use arm_sysreg::{Access, ID_AA64DFR0_EL1, TraceSync};
use coresight::{
    Claim, ClaimPort, Component,
    regs::{AUTHSTATUS, CLAIMCLR, CLAIMSET, DEVARCH, SELF_HOSTED},
};
use hw::{Barrier, Mmio, Reg, error::BusError};

/// CPU-owned MMIO page with the corresponding processor-local port.
pub struct Memory<M, S> {
    page: Component<M>,
    cpu: S,
}
impl<M: Mmio, S: TraceSync> Memory<M, S> {
    /// Use an exclusive register page and the associated pinned CPU.
    pub const fn new(m: M, cpu: S) -> Self {
        Self {
            page: Component::new(m),
            cpu,
        }
    }
}
/// CPU trace registers accessed through MRS/MSR (ETMv4 or ETE).
pub struct System<S> {
    cpu: S,
    claim: Claim,
}
impl<S: TraceSync> System<S> {
    /// Use an exclusive processor-local trace interface.
    pub const fn new(cpu: S) -> Self {
        Self {
            cpu,
            claim: Claim::new(),
        }
    }
}

/// Supported access transports, [`System`] and [`Memory`].
pub trait Interface: Bank {}
impl<M: Mmio, S: TraceSync> Interface for Memory<M, S> {}
impl<S: TraceSync> Interface for System<S> {}

pub trait Window {
    fn write(&self, reg: Reg<u32>, value: u32) -> Result<()>;
    fn wide(&self, reg: Reg<u64>, value: u64) -> Result<()>;
    fn verify(&self) -> Result<()>;
}
pub trait Bank {
    const SYSTEM: bool;
    type Cpu: TraceSync;
    fn cpu(&self) -> &Self::Cpu;
    fn read(&self, r: Reg<u32>) -> Result<u32>;
    fn read_wide(&self, r: Reg<u64>) -> Result<u64>;
    fn claim(&mut self, h: &(impl Barrier + ?Sized)) -> Result<()>;
    fn release(&mut self, h: &(impl Barrier + ?Sized)) -> Result<()>;
    fn verify(&self) -> Result<()>;
    fn window<'a, B: Barrier + ?Sized>(&'a mut self, h: &'a B) -> Result<impl Window + 'a>;

    fn control(&self, r: Reg<u32>) -> Result<u32> {
        match self.read(r)? {
            u32::MAX => Err(Error::Gone),
            v => Ok(v),
        }
    }
    fn identify(&self) -> Result<Caps> {
        let dfr = self.cpu().read(ID_AA64DFR0_EL1).map_err(bus)?;
        if Self::SYSTEM && dfr >> 4 & 15 != 1 {
            return Err(Unsupported::Architecture.into());
        }
        let devarch = self.control(DEVARCH)?;
        // Require non-secure non-invasive tracing permission.
        if self.control(AUTHSTATUS)? & 0xc != 0xc {
            return Err(Unsupported::Access.into());
        }
        // Context locks are coordinated by the host with the CPU PM path.
        if self.control(TRCOSLSR)? & OSLK != 0 {
            return Err(Unsupported::Lock.into());
        }
        let mut id = [0; 6];
        for (word, reg) in id
            .iter_mut()
            .zip([TRCIDR0, TRCIDR1, TRCIDR2, TRCIDR3, TRCIDR4, TRCIDR5])
        {
            *word = self.control(reg)?;
        }
        Caps::decode(devarch, id, dfr, Self::SYSTEM)
    }
}
impl<M: Mmio, S: TraceSync> Bank for Memory<M, S> {
    const SYSTEM: bool = false;
    type Cpu = S;
    fn cpu(&self) -> &S {
        &self.cpu
    }
    fn read(&self, r: Reg<u32>) -> Result<u32> {
        Ok(self.page.regs().read(r))
    }
    fn read_wide(&self, r: Reg<u64>) -> Result<u64> {
        Ok(self.page.regs().read(r))
    }
    fn claim(&mut self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        self.page.claim(h).map_err(access)
    }
    fn release(&mut self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        self.page.release(h).map_err(access)
    }
    fn verify(&self) -> Result<()> {
        self.page.verify().map_err(access)
    }
    fn window<'a, B: Barrier + ?Sized>(&'a mut self, h: &'a B) -> Result<impl Window + 'a> {
        self.page.access(h).map_err(access)
    }
}
impl<M: Mmio, B: Barrier + ?Sized> Window for coresight::Access<'_, M, B> {
    fn write(&self, r: Reg<u32>, v: u32) -> Result<()> {
        self.regs().write(r, v);
        Ok(())
    }
    fn wide(&self, r: Reg<u64>, v: u64) -> Result<()> {
        self.regs().write(r, v);
        Ok(())
    }
    fn verify(&self) -> Result<()> {
        coresight::Access::verify(self).map_err(access)
    }
}
fn claim_error(e: impl BusError) -> coresight::Error {
    match e.bus_kind() {
        hw::Kind::Gone => coresight::Error::Gone,
        k => coresight::Fault::Transport(k).into(),
    }
}
struct Tags<'a, S>(&'a S);
impl<S: TraceSync> ClaimPort for Tags<'_, S> {
    fn tags(&mut self) -> coresight::Result<u32> {
        let reg = system(CLAIMCLR.offset).unwrap();
        let v = self.0.read(reg).map_err(claim_error)? as u32;
        if v == u32::MAX {
            return Err(coresight::Error::Gone);
        }
        Ok(v)
    }
    fn change(&mut self, set: bool) -> coresight::Result<()> {
        let r = if set { CLAIMSET } else { CLAIMCLR };
        self.0
            .write(system(r.offset).unwrap(), u64::from(SELF_HOSTED))
            .map_err(claim_error)?;
        self.0.isb().map_err(claim_error)
    }
}
impl<S: TraceSync> Bank for System<S> {
    const SYSTEM: bool = true;
    type Cpu = S;
    fn cpu(&self) -> &S {
        &self.cpu
    }
    fn read(&self, r: Reg<u32>) -> Result<u32> {
        let reg = system(r.offset).ok_or(Invalid::Encoding(r.offset))?;
        Ok(self.cpu.read(reg).map_err(bus)? as u32)
    }
    fn read_wide(&self, r: Reg<u64>) -> Result<u64> {
        let reg = system(r.offset).ok_or(Invalid::Encoding(r.offset))?;
        self.cpu.read(reg).map_err(bus)
    }
    fn claim(&mut self, _: &(impl Barrier + ?Sized)) -> Result<()> {
        self.claim.acquire(&mut Tags(&self.cpu)).map_err(access)
    }
    fn release(&mut self, _: &(impl Barrier + ?Sized)) -> Result<()> {
        self.claim.release(&mut Tags(&self.cpu)).map_err(access)
    }
    fn verify(&self) -> Result<()> {
        self.claim.verify(self.control(CLAIMCLR)?).map_err(access)
    }
    fn window<'a, B: Barrier + ?Sized>(&'a mut self, _: &'a B) -> Result<impl Window + 'a> {
        self.verify()?;
        Ok(&*self)
    }
}
impl<S: TraceSync> Window for &System<S> {
    fn write(&self, r: Reg<u32>, v: u32) -> Result<()> {
        self.cpu
            .write(
                system(r.offset).ok_or(Invalid::Encoding(r.offset))?,
                u64::from(v),
            )
            .map_err(bus)
    }
    fn wide(&self, r: Reg<u64>, v: u64) -> Result<()> {
        self.cpu
            .write(system(r.offset).ok_or(Invalid::Encoding(r.offset))?, v)
            .map_err(bus)
    }
    fn verify(&self) -> Result<()> {
        Bank::verify(*self)
    }
}
