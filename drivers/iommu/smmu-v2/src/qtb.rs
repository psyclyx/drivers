//! Qualcomm QTB500 translation buffers, the TBUs of the SM8850.
//!
//! They belong to the same translation control unit and context banks as
//! the [older units](crate::tbu), but have another register file: 64-bit
//! registers, a fence in place of the halt and no lock.
//! linux: qtb500_tbu_halt_req, qtb500_trigger_atos, qsmmuv500_iova_to_phys
use crate::{
    Controller, Error, Fault, Invalid, Query, Result, Route, Wait,
    regs::{
        CFCFG, CFIE, FENCE, FENCE_ACK, INFLD0, INFLD1, INFLD2, OUTFLD0, SCTLR, SNAPSHOT, STATUS,
        SWID, TRIGGER, faults, read, write_check,
    },
    wire,
};
use hw::{Barrier, Fence, Field, Hal, Mmio, Reg, wait};
use iommu::Access;

/// Request, acknowledgement and completion are all bit 0.
const ON: u64 = 1;
/// Most ports of any unit.
const PORTS: u8 = 2;

/// What a translation request does to the traffic of the unit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Halt {
    /// Fence off the masters for the duration.
    Fence,
    /// Translate next to live traffic (`qcom,no-qtb-atos-halt`).
    Skip,
    /// Never touch the unit (`qcom,opt-out-tbu-halting`). Requests fail.
    Forbidden,
}

/// The wiring of one unit, from its device tree node.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Unit {
    /// First stream ID.
    pub first: u16,
    /// Number of stream IDs.
    pub count: u16,
    /// Input address bits.
    pub width: u8,
    /// Ports with an outstanding transaction snapshot.
    pub ports: u8,
    /// Treatment of live traffic.
    pub halt: Halt,
}

const fn unit(first: u16, width: u8, ports: u8) -> Unit {
    Unit {
        first,
        count: 0x400,
        width,
        ports,
        halt: Halt::Fence,
    }
}

impl Unit {
    /// `anoc_1_qtb` of the SM8850.
    pub const CANOE_ANOC_1: Self = unit(0, 36, 2);
    /// `anoc_2_qtb` of the SM8850.
    pub const CANOE_ANOC_2: Self = unit(0x400, 36, 1);
    /// `mdp_hf_qtb` of the SM8850.
    pub const CANOE_MDP_HF: Self = unit(0x800, 32, 2);
    /// `nsp_qtb` of the SM8850.
    pub const CANOE_NSP: Self = unit(0xc00, 40, 2);
    /// `lpass_qtb` of the SM8850.
    pub const CANOE_LPASS: Self = unit(0x1000, 32, 2);
    /// `pcie_qtb` of the SM8850, which must not be halted.
    pub const CANOE_PCIE: Self = Self {
        halt: Halt::Forbidden,
        ..unit(0x1400, 36, 2)
    };
    /// `sf_qtb` of the SM8850.
    pub const CANOE_SF: Self = unit(0x1800, 36, 1);
    /// `cam_hf_qtb` of the SM8850.
    pub const CANOE_CAM_HF: Self = unit(0x1c00, 36, 2);
    /// `qpace_qtb` of the SM8850.
    pub const CANOE_QPACE: Self = unit(0x2000, 36, 1);
    /// All units of the application SMMU of the SM8850.
    pub const CANOE: [Self; 9] = [
        Self::CANOE_ANOC_1,
        Self::CANOE_ANOC_2,
        Self::CANOE_MDP_HF,
        Self::CANOE_NSP,
        Self::CANOE_LPASS,
        Self::CANOE_PCIE,
        Self::CANOE_SF,
        Self::CANOE_CAM_HF,
        Self::CANOE_QPACE,
    ];

    /// This stream reaches the unit.
    #[must_use]
    pub const fn contains(&self, sid: u16) -> bool {
        sid >= self.first && sid - self.first < self.count
    }
}

impl Query {
    /// The three input fields of a non-secure translation: stream, kind
    /// of access and address. Cacheable shareable memory, no allocation.
    #[must_use]
    pub const fn fields(self) -> [u64; 3] {
        let kind = (matches!(self.access, Access::Write) as u64)
            | 1 << 3
            | 4 << 8
            | (self.instruction as u64) << 12
            | (self.privileged as u64) << 13;
        [(self.sid & 1023) as u64, kind, self.iova]
    }
}

/// One QTB500.
#[derive(Debug)]
pub struct Qtb<T> {
    m: T,
    unit: Unit,
}

fn wide(m: &impl Mmio, r: Reg<u64>) -> Result<u64> {
    match m.read(r) {
        u64::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

impl<T: Mmio> Qtb<T> {
    /// Supply the powered register window of the unit. No I/O.
    pub fn new(m: T, unit: Unit) -> Result<Self> {
        if unit.count == 0 || unit.count > 1024 || (unit.first & 1023) + unit.count > 1024 {
            return Err(Invalid::Stream.into());
        }
        if !(12..=48).contains(&unit.width) {
            return Err(Invalid::Address.into());
        }
        if unit.ports > PORTS {
            return Err(Invalid::Index.into());
        }
        Ok(Self { m, unit })
    }
    /// Wiring.
    #[must_use]
    pub const fn unit(&self) -> Unit {
        self.unit
    }
    /// Transactions of a port that wait for an answer, one bit each. Tells
    /// which master blocks a TLB synchronization that timed out.
    /// linux: qtb500_log_outstanding_transactions
    pub fn outstanding(&self, port: u8) -> Result<u64> {
        if port >= self.unit.ports {
            return Err(Invalid::Index.into());
        }
        // A port with everything in flight reads like a missing device.
        let v = self.m.read(SNAPSHOT.at(port.into(), 0x10));
        if v == u64::MAX {
            wide(&self.m, SWID)?;
        }
        Ok(v)
    }
}

/// Puts the bank and the unit back, also when the future is dropped.
struct Session<'a, T: Mmio, C: Mmio, H: Barrier + ?Sized> {
    m: &'a T,
    cb: C,
    h: &'a H,
    fence: Option<u64>,
    control: Option<u32>,
    armed: bool,
}

impl<T: Mmio, C: Mmio, H: Barrier + ?Sized> Drop for Session<'_, T, C, H> {
    fn drop(&mut self) {
        if self.armed {
            self.m.write(TRIGGER, 0);
        }
        if let Some(orig) = self.control {
            self.cb.write(SCTLR, orig);
        }
        self.h.fence(Fence::Full);
        if let Some(orig) = self.fence {
            self.m.write(FENCE, orig);
        }
    }
}

impl<M: Mmio> Controller<M> {
    /// Verify a managed translation through the hardware. Unless the unit
    /// skips the halt, its masters wait for the duration. Service any
    /// context fault first: a stalled transaction holds up the fence.
    pub async fn ecats_qtb<H: Hal + ?Sized, T: Mmio>(
        &mut self,
        h: &H,
        qtb: &mut Qtb<T>,
        query: Query,
    ) -> Result<u64> {
        let unit = qtb.unit;
        if !unit.contains(query.sid) {
            return Err(Invalid::Stream.into());
        }
        if unit.halt == Halt::Forbidden {
            return Err(crate::Unsupported::Halt.into());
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
        if query.iova >> caps.ias.min(unit.width) != 0 {
            return Err(Invalid::Address.into());
        }
        let cb = self.m.window(caps.bank(bank));
        if faults(&cb)? != 0 {
            return Err(Invalid::Pending.into());
        }
        let m = &qtb.m;
        let bound = self.cfg.timeouts.address;
        let mut session = Session {
            m,
            cb,
            h,
            fence: None,
            control: None,
            armed: false,
        };
        if unit.halt == Halt::Fence {
            let orig = wide(m, FENCE)?;
            if orig & ON != 0 {
                return Err(Fault::Active.into());
            }
            session.fence = Some(orig);
            m.write(FENCE, orig | ON);
            let ack = Field::<u64>::bit(0);
            wait::bit(h, Wait::Halt, m, FENCE_ACK, ack, true, bound).await?;
        }
        // The request can fault like any other access. Look for that here
        // and keep the interrupt handler out of it.
        let control = read(&session.cb, SCTLR)?;
        session.control = Some(control);
        write_check(&session.cb, SCTLR, control & !(CFIE | CFCFG))?;
        if faults(&session.cb)? != 0 {
            return Err(Invalid::Pending.into());
        }
        let [stream, kind, iova] = query.fields();
        let mut out = 1;
        // The first good answer after a fault still reports a fault.
        for _ in 0..=self.cfg.retries.ecats {
            m.write(INFLD0, stream);
            m.write(INFLD1, kind);
            m.write(INFLD2, iova);
            h.fence(Fence::Full);
            session.armed = true;
            m.write(TRIGGER, ON);
            wait::until(h, Wait::Ecats, bound, || {
                let look = |r| wide(m, r).map(|v| v & 1 != 0);
                match look(STATUS).and_then(|done| Ok(done || look(OUTFLD0)?)) {
                    Ok(false) => None,
                    r => Some(r.map(|_| ())),
                }
            })
            .await??;
            out = wide(m, OUTFLD0)?;
            m.write(TRIGGER, 0);
            session.armed = false;
            let status = faults(&session.cb)?;
            if status != 0 {
                crate::irq::resolve(h, &session.cb, status, crate::Resume::Terminate)?;
                out |= 1;
            }
            if out & 1 == 0 {
                break;
            }
        }
        drop(session);
        // The unit may lose its power next, so the writes have to land.
        wide(m, SWID)?;
        wire::translated(out, query.iova)
    }
}
