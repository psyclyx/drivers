//! Banks whose table base another bus master switches.
//!
//! The Adreno command processor writes `TTBR0` and `CONTEXTIDR` of its
//! bank between address spaces. The driver programs a first root and
//! from then on neither compares, remembers nor rewrites the two
//! registers. Only a fresh attach programs them again.
use crate::{
    Controller, Fault, Invalid, Policy, Result, State, Stream,
    ctrl::Image,
    regs::{CFCFG, CFIE, CONTEXTIDR, FSR, HUPCF, RESUME, RESUME_TERMINATE, SCTLR, SS, TTBR0, read},
    wire::Tlbi,
};
use hw::{Barrier, Diag, Fence, Hal, Mmio, lifecycle::enter};
use iommu::arm::{
    DomainConfig, Flush, MAIR, Request, Tcr,
    pte::{GRANULE, MIN_IAS},
};

/// What the bank translates with until the external writer switches it.
/// Every later table has to share this geometry, as the writer changes
/// neither TCR nor MAIR.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Root {
    /// Table address, with the ASID in the top 16 bits.
    pub ttbr0: u64,
    /// Software tag, reported with each fault.
    pub contextidr: u32,
    /// Translation control from the page tables.
    pub tcr: Tcr,
    /// Memory attributes the page tables index.
    pub mair: u64,
}

impl Root {
    /// The table at `table` with the attributes of [`iommu::arm`].
    #[must_use]
    pub const fn new(table: u64, asid: u16, tcr: Tcr) -> Self {
        Self {
            ttbr0: table | (asid as u64) << 48,
            contextidr: 0,
            tcr,
            mair: MAIR,
        }
    }
    /// Address space identifier.
    #[must_use]
    pub const fn asid(&self) -> u16 {
        (self.ttbr0 >> 48) as u16
    }
    /// The bank can walk this table.
    pub(crate) fn fits(&self, bank: DomainConfig) -> bool {
        let Some(want) = Tcr::s1_4k(bank.ias, bank.oas, bank.coherent_walk) else {
            return false;
        };
        let t = self.tcr;
        (want.tsz..=64 - MIN_IAS).contains(&t.tsz)
            && t.ips <= want.ips
            && (t.tg, t.sh, t.irgn, t.orgn) == (want.tg, want.sh, want.irgn, want.orgn)
            && self.ttbr0.is_multiple_of(GRANULE)
            && (self.ttbr0 << 16 >> 16) >> bank.oas == 0
    }
}

/// An attachment that outlives the register state. Plain data, so the
/// owner can keep it for [`Controller::restart`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct External {
    /// Stream match key.
    pub stream: Stream,
    /// The one bank the external writer can reach.
    pub bank: u8,
    /// First table.
    pub root: Root,
    /// Bank attributes and the initial fault behaviour.
    pub policy: Policy,
    /// Address of a zeroed page that lives as long as the attachment: the
    /// table of the upper half of the address space, where nothing is
    /// mapped.
    ///
    /// The driver disables walks for that half (`EPD1`), but the Adreno
    /// microcode clears the bit whenever it switches tables. With `TTBR1`
    /// left empty, as Linux leaves it, an address up there would then be
    /// looked up in a table at physical address 0.
    pub upper: u64,
}

/// `TCR` with the lower half's walk repeated for the upper one: size,
/// cacheability, shareability and a 4 KiB granule.
pub(crate) const fn mirrored(tcr: u32) -> u32 {
    tcr | (tcr & 0x3f3f) << 16 | 2 << 30
}

/// What a live bank does with a transaction it cannot translate.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Faults {
    /// Hold the transaction until it is resumed. CFCFG.
    pub stall: bool,
    /// Keep translating while a fault is outstanding. HUPCF.
    pub hit_under_fault: bool,
    /// Raise the context interrupt. CFIE.
    pub interrupt: bool,
}

impl Faults {
    /// Terminate the transaction and carry on.
    /// linux: `kgsl_iommu_set_pf_policy` without `GPUHALT_ENABLE`.
    pub const TERMINATE: Self = Self {
        stall: false,
        hit_under_fault: true,
        interrupt: true,
    };
    /// Hold the transaction and everything behind it.
    /// linux: `kgsl_iommu_set_pf_policy` with `GPUHALT_ENABLE`.
    pub const STALL: Self = Self {
        stall: true,
        hit_under_fault: false,
        interrupt: true,
    };
    /// The same without the interrupt, for a fault left outstanding.
    #[must_use]
    pub const fn masked(self) -> Self {
        Self {
            interrupt: false,
            ..self
        }
    }
    /// The behaviour a control register asks for.
    #[must_use]
    pub const fn of(control: u32) -> Self {
        Self {
            stall: control & CFCFG != 0,
            hit_under_fault: control & HUPCF != 0,
            interrupt: control & CFIE != 0,
        }
    }
    const fn apply(self, control: u32) -> u32 {
        let mut v = control & !(CFCFG | HUPCF | CFIE);
        if self.stall {
            v |= CFCFG;
        }
        if self.hit_under_fault {
            v |= HUPCF;
        }
        if self.interrupt {
            v |= CFIE;
        }
        v
    }
}

/// What [`Controller::terminate_stall`] found.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stall {
    /// No transaction was held.
    None,
    /// The held transaction was terminated.
    Ended,
    /// One is still held after the resume. Try again or reset the master.
    Remains,
}

impl<M: Mmio> Controller<M> {
    pub(crate) const fn is_external(&self, bank: u8) -> bool {
        self.external & (1 << bank) != 0
    }

    /// Route `ext.stream` to exactly `ext.bank` and hand its table base
    /// to the external writer. Fails without touching the unit if the
    /// bank or the stream already has a user. Keep the writer and the
    /// stream idle until this returns.
    /// linux: `qcom_adreno_smmu_alloc_context_bank`, `kgsl_iommu_set_pt`.
    pub async fn attach_external<H: Hal + ?Sized>(&mut self, h: &H, ext: &External) -> Result<()> {
        let caps = self.ready()?;
        let bank = ext.bank;
        let stream = ext.stream.check(caps)?;
        ext.policy.validate()?;
        let geometry = self.domain(bank)?;
        let upper = ext.upper.is_multiple_of(GRANULE) && ext.upper >> geometry.oas == 0;
        if !ext.root.fits(geometry) || !upper || ext.upper == 0 {
            return Err(Invalid::Geometry.into());
        }
        if !caps.asid_free(bank, ext.root.asid(), self.cfg.asid_bits) {
            return Err(Invalid::Asid.into());
        }
        if self.active & (1 << bank) != 0 {
            return Err(Invalid::InUse.into());
        }
        let (slot, None) = self.choose(caps, stream, bank)? else {
            return Err(Invalid::Overlap.into());
        };
        let [tcr, tcr2] = ext.policy.control_words(ext.root.tcr);
        let image = Image {
            ttbr: ext.root.ttbr0,
            upper: ext.upper,
            tag: Some(ext.root.contextidr),
            tcr: [mirrored(tcr), tcr2],
            mair: ext.root.mair,
            sctlr: ext.policy.control(),
            actlr: ext.policy.actlr,
        };
        enter(h, &mut self.state, State::Editing);
        self.claim(slot, true);
        self.external |= 1 << bank;
        self.active |= 1 << bank;
        // Publish the root before the walker can reach it.
        h.fence(Fence::DmaWrite);
        let r = async {
            self.configure(h, caps, bank, &image).await?;
            h.fence(Fence::Full);
            self.route(caps, slot, stream, bank)?;
            h.fence(Fence::Full);
            Ok(())
        }
        .await;
        self.finish(h, r)
    }

    /// Give a live external bank its next table, for an owner that does the
    /// switching itself and keeps the master from it. The master must be
    /// idle: what it has in flight may be translated with either table.
    /// Everything the bank has cached is invalidated. The stream stays
    /// routed throughout, so there is no moment without translation.
    ///
    /// On failure treat the bank as if it had the new table.
    pub async fn switch<H: Hal + ?Sized>(&mut self, h: &H, bank: u8, root: &Root) -> Result<()> {
        let caps = self.owned_bank(bank)?;
        if !self.is_external(bank) {
            return Err(Invalid::External.into());
        }
        if !root.fits(self.domain(bank)?) {
            return Err(Invalid::Geometry.into());
        }
        if !caps.asid_free(bank, root.asid(), self.cfg.asid_bits) {
            return Err(Invalid::Asid.into());
        }
        let cb = self.m.window(caps.bank(bank));
        // Publish the tables before the walker can reach them.
        h.fence(Fence::DmaWrite);
        cb.write(TTBR0, root.ttbr0);
        cb.write(CONTEXTIDR, root.contextidr);
        h.fence(Fence::Full);
        self.flush(h, caps, bank, Tlbi::All).await?;
        if (self.current(bank)?.0 ^ root.ttbr0) & !(GRANULE - 1) != 0 {
            return Err(Fault::Readback(TTBR0.offset).into());
        }
        Ok(())
    }

    /// The table base and tag in the registers of a bank now, whoever wrote
    /// them and whether or not this driver uses the bank. An owner who keeps
    /// the master from switching finds out here whether that worked.
    pub fn current(&self, bank: u8) -> Result<(u64, u32)> {
        let caps = self.ready()?;
        if bank >= caps.banks {
            return Err(Invalid::Bank.into());
        }
        let cb = self.m.window(caps.bank(bank));
        // The narrow register answers for the wide one: a unit that is gone
        // reads as ones.
        let tag = read(&cb, CONTEXTIDR)?;
        Ok((cb.read(TTBR0), tag))
    }

    /// The unit lost power, and with it every register. Forgets all
    /// attachments without an access. The next [`start`](Self::start)
    /// initializes every bank and stream entry even if the configuration
    /// preserves firmware routes, as those are gone as well.
    ///
    /// Retire interrupt handles first. Fault records from before are
    /// stale afterwards.
    pub fn power_lost<H: Diag + ?Sized>(&mut self, h: &H) {
        if self.state == State::New {
            return;
        }
        self.forget();
        self.routes = self.routes.wrapping_add(1);
        self.lost = true;
        enter(h, &mut self.state, State::Stopped);
    }

    /// Bring the unit back after a power collapse: declare the state
    /// lost, start and attach again. The tables in memory stay as they
    /// are, and no invalidation from before the collapse is still owed.
    /// Allowed in any state, so a cancelled restart is simply repeated.
    /// Attach other banks again afterwards.
    pub async fn restart<H: Hal + ?Sized>(&mut self, h: &H, ext: &External) -> Result<()> {
        self.power_lost(h);
        self.start(h).await?;
        self.attach_external(h, ext).await
    }

    /// Change the fault behaviour of a live bank. The setting lasts
    /// until the bank is attached again. Returns what the bank reports
    /// now, since an implementation may lack any of the three.
    /// linux: `kgsl_iommu_set_pf_policy`, `qcom_adreno_smmu_set_stall`.
    pub fn set_faults<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        bank: u8,
        f: Faults,
    ) -> Result<Faults> {
        let cb = self.m.window(self.owned_bank(bank)?.bank(bank));
        cb.write(SCTLR, f.apply(read(&cb, SCTLR)?));
        b.fence(Fence::Full);
        Ok(Faults::of(read(&cb, SCTLR)?))
    }

    /// Terminate a stalled transaction so that the master can drain, and
    /// report whether there was one. Do this before halting the master's
    /// bus: a stalled transaction never completes.
    ///
    /// Stalling is switched off first, so later faults of the same
    /// master terminate as well. Restore it with
    /// [`set_faults`](Self::set_faults). Works in every state in which
    /// the bank may be live, also after a cancelled or failed command.
    /// Collect the fault record first, as this clears it.
    /// linux: `kgsl_iommu_pagefault_resume`.
    pub fn terminate_stall<B: Barrier + ?Sized>(&mut self, b: &B, bank: u8) -> Result<Stall> {
        let caps = self.caps().ok_or(Invalid::State)?;
        if bank >= caps.banks || self.active & (1 << bank) == 0 {
            return Err(Invalid::Bank.into());
        }
        let cb = self.m.window(caps.bank(bank));
        cb.write(SCTLR, read(&cb, SCTLR)? & !(CFCFG | HUPCF));
        b.fence(Fence::Full);
        // With stalling off the answer cannot change any more.
        let stalled = read(&cb, FSR)? & SS != 0;
        cb.write(FSR, u32::MAX);
        b.fence(Fence::Full);
        if stalled {
            cb.write(RESUME, RESUME_TERMINATE);
            b.fence(Fence::Full);
        }
        Ok(match (stalled, read(&cb, FSR)? & SS != 0) {
            (_, true) => Stall::Remains,
            (true, false) => Stall::Ended,
            (false, false) => Stall::None,
        })
    }

    /// Invalidate by ASID through one attached bank.
    pub fn bank(&mut self, bank: u8) -> Result<Bank<'_, M>> {
        self.owned_bank(bank)?;
        Ok(Bank { c: self, bank })
    }
}

/// The invalidation channel of one attached bank.
///
/// Unlike the controller's own channel it names the ASID in the request
/// rather than deriving the bank from it. A cancelled or timed out
/// invalidation leaves the unit usable. The request is then still owed:
/// repeat it, or restart the unit, before reusing any memory. While the
/// unit is without power there is nothing to invalidate, as a restart
/// begins with an empty TLB.
#[derive(Debug)]
pub struct Bank<'a, M> {
    c: &'a mut Controller<M>,
    bank: u8,
}

impl<M: Mmio> iommu::Invalidate<Request> for Bank<'_, M> {
    type Error = crate::Error;
    async fn invalidate<H: Hal + ?Sized>(&mut self, h: &H, r: &Request) -> Result<()> {
        let (c, bank) = (&*self.c, self.bank);
        let caps = c.owned_bank(bank)?;
        let known = if c.is_external(bank) {
            caps.asid_free(bank, r.asid, c.cfg.asid_bits)
        } else {
            r.asid == u16::from(bank) + 1
        };
        if !known {
            return Err(Invalid::Asid.into());
        }
        c.flush(h, caps, bank, Tlbi::plan(r, caps.ias)).await
    }
}

impl<M: Mmio> iommu::Invalidate<Flush> for Bank<'_, M> {
    type Error = crate::Error;
    async fn invalidate<H: Hal + ?Sized>(&mut self, h: &H, flush: &Flush) -> Result<()> {
        self.invalidate(h, &flush.request).await
    }
}
