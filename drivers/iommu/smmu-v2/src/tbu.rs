//! Qualcomm v500 hardware translation through one TBU.
//! linux: qsmmuv500_tbu_halt, qsmmuv500_ecats_lock,
//! qsmmuv500_iova_to_phys, qsmmuv500_tbu_resume.
use crate::{
    Controller, Error, Fault, Invalid, Result, Route, Wait,
    regs::read,
    regs::{
        AXUSER, CFCFG, CFIE, ECATS, FSR, HALT, HALT_ACK, HW_VERSION, SCTLR, SID_HALT, TBU_PAR,
        TXN_TRIGGER, VA_ADDR,
    },
    wire,
};
use hw::{Barrier, Fence, Field, Hal, Mmio, wait};
use iommu::Access;

/// Attributes of a non-secure translation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Query {
    /// Incoming StreamID.
    pub sid: u16,
    /// Input address.
    pub iova: u64,
    /// Data direction.
    pub access: Access,
    /// Privileged access.
    pub privileged: bool,
    /// Instruction fetch.
    pub instruction: bool,
}

impl Query {
    /// AXI transaction trigger with AXCACHE set, non-secure AXPROT.
    #[must_use]
    pub const fn trigger(self) -> u64 {
        let prot = 2 | self.privileged as u64 | ((self.instruction as u64) << 2);
        (prot << 6) | (15 << 2) | ((matches!(self.access, Access::Write) as u64) << 1) | 1
    }
}
/// One translation buffer and its TCU ownership register.
#[derive(Debug)]
pub struct Tbu<T, L> {
    m: T,
    lock: L,
    first: u16,
    count: u16,
    version: u32,
}
impl<T: Mmio, L: Mmio> Tbu<T, L> {
    /// Supply the TBU, lock and TCU mappings and the wired ID range.
    pub fn probe(m: T, lock: L, tcu: &impl Mmio, first: u16, count: u16) -> Result<Self> {
        if count == 0 || count > 1024 || (first & 1023) + count > 1024 {
            return Err(Invalid::Stream.into());
        }
        let version = read(tcu, HW_VERSION)?;
        Ok(Self {
            m,
            lock,
            first,
            count,
            version,
        })
    }
    /// Version 1 does not require the ECATS semaphore.
    #[must_use]
    pub const fn version(&self) -> u32 {
        self.version
    }
    /// This stream reaches the unit.
    #[must_use]
    pub const fn contains(&self, sid: u16) -> bool {
        sid >= self.first && sid - self.first < self.count
    }
}

// Restore the fault mode, semaphore and halt state even when an
// executor drops the future at a polling point.
struct Session<'a, T: Mmio, L: Mmio, C: Mmio, H: Barrier + ?Sized> {
    tbu: &'a mut Tbu<T, L>,
    cb: C,
    h: &'a H,
    locked: bool,
    halt: u32,
    control: Option<u32>,
}
impl<T: Mmio, L: Mmio, C: Mmio, H: Barrier + ?Sized> Drop for Session<'_, T, L, C, H> {
    fn drop(&mut self) {
        let m = &self.tbu.m;
        if self.locked {
            m.write(TXN_TRIGGER, 0);
            m.write(VA_ADDR, 0);
            m.write(SID_HALT, self.halt | HALT);
            self.h.fence(Fence::Full);
            if self.tbu.version != 0x0100_0000 {
                self.tbu.lock.write(ECATS, 0);
            }
        }
        if let Some(orig) = self.control {
            self.cb.write(SCTLR, orig);
        }
        self.h.fence(Fence::Full);
        m.write(SID_HALT, self.halt);
    }
}
impl<M: Mmio> Controller<M> {
    /// Verify a managed translation through the hardware. Quiesce
    /// initiators and serialize ECATS access across all TBUs. Service
    /// any pre-existing context fault first.
    pub async fn ecats<H: Hal + ?Sized, T: Mmio, L: Mmio>(
        &mut self,
        h: &H,
        tbu: &mut Tbu<T, L>,
        query: Query,
    ) -> Result<u64> {
        if !tbu.contains(query.sid) {
            return Err(Invalid::Stream.into());
        }
        let (_, mapping) = self
            .lookup(query.sid)?
            .ok_or(Error::Invalid(Invalid::Missing))?;
        if mapping.firmware {
            return Err(Invalid::Firmware.into());
        }
        let Route::Translate(bank) = mapping.route else {
            return Err(Invalid::Bank.into());
        };
        let caps = self.owned_bank(bank)?;
        if query.iova >> caps.ias != 0 {
            return Err(Invalid::Address.into());
        }
        let cb = self.m.window(caps.bank(bank));
        if read(&cb, FSR)? != 0 {
            return Err(Invalid::Pending.into());
        }
        let halt = read(&tbu.m, SID_HALT)?;
        if halt & HALT != 0 {
            return Err(Fault::Active.into());
        }
        let bound = self.cfg.timeouts.address;
        let mut session = Session {
            tbu,
            cb,
            h,
            halt,
            locked: false,
            control: None,
        };
        let m = &session.tbu.m;
        m.write(SID_HALT, halt | HALT);
        wait::bit(
            h,
            Wait::Halt,
            m,
            HALT_ACK,
            Field::<u32>::bit(1),
            true,
            bound,
        )
        .await?;
        let control = read(&session.cb, SCTLR)?;
        session.control = Some(control);
        crate::regs::write_check(&session.cb, SCTLR, control & !(CFIE | CFCFG))?;
        if read(&session.cb, FSR)? != 0 {
            return Err(Invalid::Pending.into());
        }
        if session.tbu.version != 0x0100_0000 {
            wait::until(h, Wait::Lock, bound, || {
                match read(&session.tbu.lock, ECATS) {
                    Ok(1) => Some(Ok(())),
                    Err(e) => Some(Err(e)),
                    Ok(_) => None,
                }
            })
            .await??;
        }
        session.locked = true;

        // The first good query following a translation fault may still
        // carry the preceding fault indication. Linux allows two retries.
        let mut par = 1;
        for _ in 0..=self.cfg.retries.ecats {
            m.write(
                SID_HALT,
                (halt & !1023) | HALT | u32::from(query.sid & 1023),
            );
            m.write(VA_ADDR, query.iova);
            m.write(AXUSER, 255 << 36);
            h.fence(Fence::Full);
            m.write(TXN_TRIGGER, query.trigger());
            wait::until(h, Wait::Ecats, bound, || match read(m, HALT_ACK) {
                Ok(v) if v & 1 == 0 => Some(Ok(())),
                Ok(_) => match read(&session.cb, FSR) {
                    Ok(0) => None,
                    r => Some(r.map(|_| ())),
                },
                Err(e) => Some(Err(e)),
            })
            .await??;
            par = m.read(TBU_PAR);
            let status = read(&session.cb, FSR)?;
            if status != 0 {
                crate::irq::resolve(h, &session.cb, status, crate::Resume::Terminate)?;
                par |= 1;
            }
            if par & 1 == 0 {
                break;
            }
            m.write(TXN_TRIGGER, 0);
            m.write(VA_ADDR, 0);
            m.write(SID_HALT, halt | HALT);
        }
        drop(session);
        read(&tbu.m, HALT_ACK)?;
        wire::translated(par, query.iova)
    }
}
