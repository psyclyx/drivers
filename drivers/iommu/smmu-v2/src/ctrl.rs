//! Global protection, stream ownership and invalidation.
use crate::{
    Caps, Error, Fault, Ids, Invalid, Mapping, Policy, Result, Route, Setup, Stream, Unsupported,
    Wait,
    regs::{
        ACR, ACTLR, ATS1PR, ATSR, BYPASS, CACHE_LOCK, CBA2R, CBAR, CLIENTPD, CONTEXTIDR, DUMMY,
        EXIDENABLE, EXIDVALID, FAULT, GFSR, ID0, ID1, ID2, MAIR0, MAIR1, NSH, PAR, S2CR, SCR0,
        SCTLR, SMR, SMR_VALID, TCR, TCR2, TLBGSTATUS, TLBGSYNC, TLBIALL, TLBIALLH, TLBIALLNSNH,
        TLBIASID, TLBIVAL, TLBSTATUS, TLBSYNC, TTBR0, TTBR1, TYPE, USFCFG,
    },
    regs::{EPD1_A1_TG0_T0SZ, SCTLR_CHECK, TCR2_CHECK, faults, read, write_check, write_need},
    wire::{self, Tlbi},
};
use hw::{
    Bound, DmaBuffer, Fence, Field, Hal, Mmio, Reg,
    lifecycle::enter,
    time::{ms, us},
    wait,
};
use iommu::arm::{Domain, DomainConfig, Flush, MAIR};

/// Completion deadlines.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Global and context TLBI.
    pub sync: Bound,
    /// Translation operations and TBU halt.
    pub address: Bound,
}

impl Timeouts {
    /// linux: __arm_smmu_tlb_sync and TBU_DBG_TIMEOUT_US.
    pub const LINUX: Self = Self {
        sync: Bound::new(ms(500), us(1)),
        address: Bound::new(us(100), us(1)),
    };
}
/// Retry policy for v500.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Retries {
    /// Extra attempts for a stale ECATS failure.
    pub ecats: u8,
}
impl Retries {
    /// linux: qsmmuv500_iova_to_phys, needs_redo.
    pub const LINUX: Self = Self { ecats: 2 };
}
/// Integration settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Mapped register span.
    pub bytes: usize,
    /// Retain live firmware stream entries and context banks at handoff.
    pub preserve: bool,
    /// Clamp input width to 39 bits.
    pub three_levels: bool,
    /// Firmware override for table-walk coherency.
    pub coherent: Option<bool>,
    /// ASIDs retained across transactions.
    pub retention: bool,
    /// Permit standard ATS1PR operations.
    pub atos: bool,
    /// Width of an ASID in the table base of an externally switched bank.
    pub asid_bits: u8,
    /// Allow writes to ACTLR of the banks, which an MMU-500 can lock.
    pub unlock: bool,
    /// Implementation defined writes of every start.
    pub setup: Setup,
    /// Default context policy for Attach.
    pub policy: Policy,
    /// ECATS retry policy.
    pub retries: Retries,
    /// Deadlines.
    pub timeouts: Timeouts,
}

impl Config {
    /// An SMMUv2 with quiesced masters and no outstanding firmware claims.
    #[must_use]
    pub const fn cold(bytes: usize) -> Self {
        Self {
            bytes,
            preserve: false,
            three_levels: false,
            coherent: None,
            retention: true,
            atos: true,
            asid_bits: 16,
            unlock: false,
            setup: Setup::NONE,
            policy: Policy::DEFAULT,
            retries: Retries::LINUX,
            timeouts: Timeouts::LINUX,
        }
    }
    /// Qualcomm v500 with firmware handoff, three walk levels and ECATS.
    #[must_use]
    pub const fn v500(bytes: usize) -> Self {
        Self {
            preserve: true,
            three_levels: true,
            coherent: Some(false),
            atos: false,
            policy: Policy {
                walk: wire::Walk::Outer,
                ..Policy::DEFAULT
            },
            ..Self::cold(bytes)
        }
    }
    /// The application SMMU of the SM8850. Like [`Config::v500`], but its
    /// walks are coherent (`dma-coherent`), and the lock on the auxiliary
    /// control registers is lifted.
    /// linux: qsmmuv500_cfg_probe
    #[must_use]
    pub const fn canoe(bytes: usize) -> Self {
        Self {
            coherent: Some(true),
            policy: Policy::DEFAULT,
            unlock: true,
            ..Self::v500(bytes)
        }
    }
    /// The private SMMUv2 of the Adreno 619 on SM4350. Everything in it
    /// belongs to the GPU, so nothing of the firmware is preserved. Its
    /// policy terminates faults and is meant for
    /// [`External`](crate::External). Walks are not coherent, since the
    /// device tree has no `dma-coherent`.
    /// linux: `qsmmuv2_init_cb`, `kgsl_iommu_start`, `MAX_ASID`.
    #[must_use]
    pub const fn holi_gpu(bytes: usize) -> Self {
        Self {
            three_levels: true,
            coherent: Some(false),
            atos: false,
            asid_bits: 8,
            setup: Setup::HOLI_GPU,
            policy: Policy {
                actlr: Some(7 << 28),
                hit_under_fault: true,
                ..Policy::DEFAULT
            },
            ..Self::cold(bytes)
        }
    }
    /// The SMMU-500 of the Adreno 840 on SM8850. Only the GPU and its GMU
    /// are behind it, so nothing of the firmware is preserved. Every stream
    /// has the same `ACTLR`. Its policy terminates faults and is meant for
    /// [`External`](crate::External). Walks are coherent, as the device tree
    /// has `dma-coherent`. The caller holds the clocks and `gpu_cc_cx_gdsc`.
    /// linux: `qsmmuv500_adreno_impl`, `kgsl_iommu_configure_gpu_sctlr`,
    /// `qsmmuv500_cfg_probe`, `qcom,actlr` of `kgsl-smmu@3da0000`.
    #[must_use]
    pub const fn canoe_gpu(bytes: usize) -> Self {
        Self {
            three_levels: true,
            coherent: Some(true),
            atos: false,
            unlock: true,
            policy: Policy {
                actlr: Some(0x32b),
                hit_under_fault: true,
                ..Policy::DEFAULT
            },
            ..Self::cold(bytes)
        }
    }
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No writes yet.
    New,
    /// Configuring global fault policy.
    Starting,
    /// Stream and TLB commands available.
    Ready,
    /// Incomplete table or bank update.
    Editing,
    /// Blocking managed streams.
    Stopping,
    /// Managed masters isolated.
    Stopped,
    /// Stop and reinitialize before reusing DMA memory.
    Failed,
}
hw::staged! {
    State {
        New => Attached,
        Starting => Handoff,
        Ready => Running,
        Editing => Configured,
        Stopping => Stopped,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Owns GR0, GR1 and the context register pages. The bitmap separates
/// firmware entries from ours without shadowing the hardware tables.
#[derive(Debug)]
pub struct Controller<M> {
    pub(crate) m: M,
    pub(crate) cfg: Config,
    pub(crate) state: State,
    caps: Option<Caps>,
    managed: [u64; 4],
    pub(crate) active: u128,
    /// Active banks whose table base has another writer.
    pub(crate) external: u128,
    pub(crate) routes: u64,
    /// The hypervisor ignores S2CR writes that ask for a fault and turns
    /// a bypass into one.
    trapped: bool,
    /// Registers were lost, so there is no firmware state to preserve.
    pub(crate) lost: bool,
}
impl<M: Mmio> Controller<M> {
    /// Construct without touching MMIO.
    pub const fn new(m: M, cfg: Config) -> Self {
        Self {
            m,
            cfg,
            state: State::New,
            caps: None,
            managed: [0; 4],
            active: 0,
            external: 0,
            routes: 0,
            trapped: false,
            lost: false,
        }
    }
    /// Current lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Probed layout if known.
    #[must_use]
    pub const fn caps(&self) -> Option<Caps> {
        self.caps
    }
    /// Ready for a control command.
    pub(crate) fn ready(&self) -> Result<Caps> {
        if self.state != State::Ready {
            return Err(Invalid::State.into());
        }
        self.caps.ok_or(Error::Invalid(Invalid::State))
    }
    pub(crate) fn owned(&self, slot: u8) -> bool {
        self.managed[usize::from(slot) / 64] & (1 << (slot % 64)) != 0
    }
    pub(crate) fn claim(&mut self, slot: u8, enable: bool) {
        self.routes = self.routes.wrapping_add(1);
        let w = &mut self.managed[usize::from(slot) / 64];
        let b = 1 << (slot % 64);
        if enable {
            *w |= b;
        } else {
            *w &= !b;
        }
    }
    /// Drop all ownership without touching the unit.
    pub(crate) const fn forget(&mut self) {
        self.managed = [0; 4];
        self.active = 0;
        self.external = 0;
    }
    pub(crate) fn owned_bank(&self, bank: u8) -> Result<Caps> {
        let caps = self.ready()?;
        if bank >= caps.banks || self.active & (1 << bank) == 0 {
            return Err(Invalid::Bank.into());
        }
        Ok(caps)
    }
    /// Read geometry and ensure all pages fall within the supplied span.
    pub fn identify(&self) -> Result<Caps> {
        if self.cfg.bytes < 4096 {
            return Err(Unsupported::Window.into());
        }
        Ids {
            id0: read(&self.m, ID0)?,
            id1: read(&self.m, ID1)?,
            id2: read(&self.m, ID2)?,
        }
        .decode(self.cfg.bytes)
    }
    /// Configure a static ASID and compatible table geometry.
    pub fn domain(&self, bank: u8) -> Result<DomainConfig> {
        let caps = self.ready()?;
        caps.domain(
            bank,
            self.cfg.three_levels,
            self.cfg.coherent.unwrap_or(caps.coherent),
        )
    }
    /// Adopt firmware mappings or reset the non-secure banks. Fault
    /// unmatched streams in both cases.
    pub async fn start<H: Hal + ?Sized>(&mut self, h: &H) -> Result<Caps> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        let caps = self.identify()?;
        self.cfg.setup.check(caps)?;
        self.caps = Some(caps);
        self.routes = self.routes.wrapping_add(1);
        if !self.preserving() {
            // Cold initialization assumes exclusive control. A partial
            // handoff must leave all implemented banks and slots in the
            // shutdown set until the entire reset has been observed.
            self.managed = [u64::MAX; 4];
            self.active = u128::MAX;
        }
        enter(h, &mut self.state, State::Starting);
        let r = self.init(h, caps).await;
        if r.is_ok() {
            self.forget();
            self.lost = false;
        }
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                State::Ready
            } else {
                State::Failed
            },
        );
        r.map(|()| caps)
    }
    const fn preserving(&self) -> bool {
        self.cfg.preserve && !self.lost
    }
    pub(crate) fn finish<H: Hal + ?Sized>(&mut self, h: &H, r: Result<()>) -> Result<()> {
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                State::Ready
            } else {
                State::Failed
            },
        );
        r
    }
    /// Whether S2CR writes go through a Qualcomm hypervisor that rewrites
    /// them. Tried on the last unused entry, where the route is moot.
    ///
    /// linux: arm-smmu-qcom.c, qcom_smmu_cfg_probe.
    fn trapped(&self, caps: Caps) -> Result<bool> {
        for i in (0..usize::from(caps.slots)).rev() {
            let s2cr = S2CR.at(i, 4);
            let valid = if caps.extended {
                read(&self.m, s2cr)? & EXIDVALID != 0
            } else {
                self.m.read(SMR.at(i, 4)) & SMR_VALID != 0
            };
            if !valid {
                self.m.write(s2cr, BYPASS | 0xff);
                return Ok(read(&self.m, s2cr)? & TYPE != BYPASS);
            }
        }
        Ok(false)
    }
    async fn init<H: Hal + ?Sized>(&mut self, h: &H, caps: Caps) -> Result<()> {
        self.trapped = self.trapped(caps)?;
        let m = &self.m;
        let prev = read(m, SCR0)?;
        if self.preserving() {
            if caps.extended != (prev & EXIDENABLE != 0) {
                return Err(Unsupported::Format.into());
            }
            for i in 0..caps.slots {
                self.entry(caps, i)?;
            }
        } else {
            for i in 0..caps.slots {
                self.clear(i)?;
            }
            for i in 0..caps.banks {
                self.disable(h, caps, i)?;
            }
        }
        let fault = read(m, GFSR)?;
        if fault != 0 {
            m.write(GFSR, fault);
        }
        if self.cfg.unlock {
            // Without the consent of the secure copy the write is dropped.
            // linux: qsmmuv500_cfg_probe() warns and goes on.
            let acr = read(m, ACR)?;
            if acr & CACHE_LOCK != 0 {
                let r = write_need(m, ACR, acr & !CACHE_LOCK, CACHE_LOCK);
                if r == Err(Error::Gone) {
                    return r;
                }
                hw::ignore(h, Wait::Unlock, r);
            }
        }
        let mut control = (prev & !((7 << 13) | (3 << 22) | CLIENTPD | EXIDENABLE))
            | 3 << 22
            | 1 << 12
            | 1 << 11
            | USFCFG
            | 0x36;
        if caps.extended {
            control |= EXIDENABLE;
        }
        if caps.vmid16 {
            control |= 1 << 31;
        }
        self.cfg.setup.while_halted(h, m, caps).await?;
        self.global_sync(h).await?;
        h.fence(Fence::Full);
        // Isolation depends on these: translation on, unmatched streams
        // faulting and the format of the stream entries. Linux checks none of
        // it, and the rest is fault reporting and hints that may be missing:
        // SM4350 drops GCFGFRE and GCFGFIE.
        write_need(m, SCR0, control, CLIENTPD | USFCFG | EXIDENABLE)?;
        self.cfg.setup.after_start(h, m)
    }

    async fn synchronize<H: Hal + ?Sized>(
        &self,
        h: &H,
        m: &impl Mmio,
        what: Wait,
        start: Reg<u32>,
        status: Reg<u32>,
    ) -> Result<()> {
        m.write(start, DUMMY);
        wait::backoff(
            h,
            what,
            self.cfg.timeouts.sync.backoff(ms(1)),
            || match read(m, status) {
                Ok(v) if v & 1 != 0 => None,
                other => Some(other),
            },
        )
        .await??;
        h.fence(Fence::Full);
        Ok(())
    }
    async fn global_sync<H: Hal + ?Sized>(&self, h: &H) -> Result<()> {
        h.fence(Fence::DmaWrite);
        self.m.write(TLBIALLH, DUMMY);
        self.m.write(TLBIALLNSNH, DUMMY);
        self.synchronize(h, &self.m, Wait::Global, TLBGSYNC, TLBGSTATUS)
            .await
    }
    pub(crate) async fn flush<H: Hal + ?Sized>(
        &self,
        h: &H,
        caps: Caps,
        bank: u8,
        op: Tlbi,
    ) -> Result<()> {
        let cb = self.m.window(caps.bank(bank));
        h.fence(Fence::DmaWrite);
        match op {
            _ if !self.cfg.retention => cb.write(TLBIALL, 0),
            Tlbi::All => cb.write(TLBIALL, 0),
            Tlbi::Asid(asid) => cb.write(TLBIASID, asid.into()),
            Tlbi::Leaves {
                asid,
                iova,
                step,
                count,
            } => {
                for i in 0..u64::from(count) {
                    cb.write(TLBIVAL, wire::invalidate_va(asid, iova + i * step));
                }
            }
        }
        self.synchronize(h, &cb, Wait::Context(bank), TLBSYNC, TLBSTATUS)
            .await
    }
    /// Everything the bank may have cached. An external writer can have
    /// used any ASID.
    const fn all_of(&self, bank: u8) -> Tlbi {
        if self.is_external(bank) {
            Tlbi::All
        } else {
            Tlbi::Asid(bank as u16 + 1)
        }
    }
    /// Invalidate every translation for a managed context.
    pub async fn flush_bank<H: Hal + ?Sized>(&mut self, h: &H, bank: u8) -> Result<()> {
        let caps = self.owned_bank(bank)?;
        enter(h, &mut self.state, State::Editing);
        let r = self.flush(h, caps, bank, self.all_of(bank)).await;
        self.finish(h, r)
    }
    fn disable<H: Hal + ?Sized>(&self, h: &H, caps: Caps, bank: u8) -> Result<()> {
        let cb = self.m.window(caps.bank(bank));
        // The other bits mean nothing once translation is off.
        write_need(&cb, SCTLR, 0, 1)?;
        let fsr = faults(&cb)?;
        if fsr != 0 {
            crate::irq::resolve(h, &cb, fsr, crate::Resume::Terminate)?;
        }
        Ok(())
    }
    /// Return a slot even when firmware owns it.
    pub fn mapping(&self, slot: u8) -> Result<Option<Mapping>> {
        self.entry(self.ready()?, slot)
    }
    fn entry(&self, caps: Caps, slot: u8) -> Result<Option<Mapping>> {
        if slot >= caps.slots {
            return Err(Invalid::Index.into());
        }
        let i = usize::from(slot);
        let smr = self.m.read(SMR.at(i, 4));
        let s2cr = read(&self.m, S2CR.at(i, 4))?;
        Mapping::decode(smr, s2cr, caps, !self.owned(slot))
    }
    /// Find a single requester's match, including wildcard entries.
    pub fn lookup(&self, sid: u16) -> Result<Option<(u8, Mapping)>> {
        let caps = self.ready()?;
        let stream = Stream::exact(sid).check(caps)?;
        for slot in 0..caps.slots {
            if let Some(mapping) = self.entry(caps, slot)?
                && stream.overlaps(mapping.stream)
            {
                return Ok(Some((slot, mapping)));
            }
        }
        Ok(None)
    }
    /// Only the fault type and the two valid bits keep a stream out. The
    /// shareability, ID and mask of a dead entry may read as anything.
    fn clear(&self, slot: u8) -> Result<()> {
        let i = usize::from(slot);
        let dead = 3 << 16 | EXIDVALID;
        if self.trapped {
            // linux: arm-smmu-qcom.c, qcom_smmu_write_s2cr.
            self.m.write(S2CR.at(i, 4), BYPASS | NSH);
            if read(&self.m, S2CR.at(i, 4))? & dead != FAULT {
                return Err(Fault::Readback(S2CR.at(i, 4).offset).into());
            }
        } else {
            write_need(&self.m, S2CR.at(i, 4), FAULT | NSH, dead)?;
        }
        write_need(&self.m, SMR.at(i, 4), 0, 1 << 31)
    }
    pub(crate) fn route(&self, caps: Caps, slot: u8, stream: Stream, bank: u8) -> Result<()> {
        let i = usize::from(slot);
        let s2cr = S2CR.at(i, 4);
        let smr = SMR.at(i, 4);
        let target = NSH | u32::from(bank);
        let need = self.need(
            bank,
            3 << 16 | 0xff | if caps.extended { EXIDVALID } else { 0 },
        );
        // Set validity last. With EXIDS it lives in the destination.
        if caps.extended {
            write_check(&self.m, smr, stream.encode(true))?;
            write_need(&self.m, s2cr, target | EXIDVALID, need)
        } else {
            write_need(&self.m, s2cr, target, need)?;
            write_check(&self.m, smr, stream.encode(false))
        }
    }

    pub(crate) fn choose(&self, caps: Caps, stream: Stream, bank: u8) -> Result<(u8, Option<u8>)> {
        let mut first = None;
        let mut current = None;
        for slot in 0..caps.slots {
            let Some(mapping) = self.entry(caps, slot)? else {
                first.get_or_insert(slot);
                continue;
            };
            if mapping.firmware && mapping.route == Route::Translate(bank) {
                return Err(Invalid::Firmware.into());
            }
            if stream.overlaps(mapping.stream) {
                if mapping.firmware {
                    return Err(Invalid::Firmware.into());
                }
                if mapping.stream != stream || current.is_some() {
                    return Err(Invalid::Overlap.into());
                }
                let Route::Translate(old) = mapping.route else {
                    return Err(Fault::Mapping.into());
                };
                current = Some((slot, Some(old)));
            }
        }
        current
            .or_else(|| first.map(|i| (i, None)))
            .ok_or(Error::Invalid(Invalid::Full))
    }
    fn in_use(&self, caps: Caps, bank: u8, except: u8) -> Result<bool> {
        for slot in 0..caps.slots {
            if slot != except
                && self
                    .entry(caps, slot)?
                    .is_some_and(|m| m.route == Route::Translate(bank))
            {
                return Ok(true);
            }
        }
        Ok(false)
    }
    fn shared(&self, caps: Caps, bank: u8, image: &Image) -> Result<()> {
        let cb = self.m.window(caps.bank(bank));
        let ttbr = cb.read(TTBR0);
        let control = read(&cb, SCTLR)?;
        if ttbr != image.ttbr
            || (control ^ image.sctlr) & SCTLR_CHECK != 0
            || read(&cb, TCR)? != image.tcr[0]
            || (read(&cb, TCR2)? ^ image.tcr[1]) & TCR2_CHECK != 0
            || (if let Some(a) = image.actlr {
                read(&cb, ACTLR)? != a
            } else {
                false
            })
        {
            return Err(Invalid::Policy.into());
        }
        Ok(())
    }
    /// The bits that have to read back as written. Linux verifies none of
    /// them, and an implementation may leave out hints and attributes. So
    /// an external bank insists only on `bits`, without which it would
    /// translate with the wrong table or not at all.
    const fn need(&self, bank: u8, bits: u32) -> u32 {
        if self.is_external(bank) {
            bits
        } else {
            u32::MAX
        }
    }
    pub(crate) async fn configure<H: Hal + ?Sized>(
        &self,
        h: &H,
        caps: Caps,
        bank: u8,
        image: &Image,
    ) -> Result<()> {
        let gr1 = self.m.window(caps.page);
        let cb = self.m.window(caps.bank(bank));
        let i = usize::from(bank);
        self.disable(h, caps, bank)?;
        write_need(&gr1, CBA2R.at(i, 4), 1, self.need(bank, 1))?;
        let cbar = 1 << 16 | 15 << 12 | NSH;
        write_need(&gr1, CBAR.at(i, 4), cbar, self.need(bank, 3 << 16))?;
        // TCR2 first. On v2 its contents determine the interpretation of TCR.
        let wide = if self.cfg.asid_bits > 8 { 1 << 4 } else { 0 };
        let tcr2 = self.need(bank, 7 | wide) & TCR2_CHECK;
        write_need(&cb, TCR2, image.tcr[1], tcr2)?;
        let tcr = self.need(bank, EPD1_A1_TG0_T0SZ);
        write_need(&cb, TCR, image.tcr[0], tcr)?;
        let low = if self.is_external(bank) { 4095 } else { 0 };
        cb.write(TTBR0, image.ttbr);
        cb.write(TTBR1, image.ttbr & 0xffff_0000_0000_0000 | image.upper);
        if (cb.read(TTBR0) ^ image.ttbr) & !low != 0 {
            read(&cb, TCR)?;
            return Err(Fault::Readback(TTBR0.offset).into());
        }
        if let Some(tag) = image.tag {
            // Any value is a tag, and nothing depends on it.
            cb.write(CONTEXTIDR, tag);
        }
        write_need(&cb, MAIR0, image.mair as u32, self.need(bank, 0))?;
        write_need(&cb, MAIR1, (image.mair >> 32) as u32, self.need(bank, 0))?;
        if let Some(value) = image.actlr {
            write_need(&cb, ACTLR, value, self.need(bank, 0))?;
        }
        self.flush(h, caps, bank, self.all_of(bank)).await?;
        h.fence(Fence::DmaWrite);
        write_need(&cb, SCTLR, image.sctlr, self.need(bank, 1) & SCTLR_CHECK)
    }
    /// Route one match key with explicit per-context attributes.
    /// A bank can serve several keys with the same domain and attributes.
    /// Quiesce the affected masters before replacing their mapping.
    pub async fn attach<H: Hal + ?Sized, D: DmaBuffer, const N: usize>(
        &mut self,
        h: &H,
        stream: Stream,
        dom: &Domain<D, N>,
        policy: Policy,
    ) -> Result<()> {
        let caps = self.ready()?;
        let stream = stream.check(caps)?;
        let (bank, image) = self.image(dom, policy)?;
        let (slot, old) = self.choose(caps, stream, bank)?;
        let shared = self.active & (1 << bank) != 0;
        if shared {
            self.shared(caps, bank, &image)?;
            if old == Some(bank) {
                return Ok(());
            }
        }
        let retire = if let Some(prev) = old {
            !self.in_use(caps, prev, slot)?
        } else {
            false
        };
        enter(h, &mut self.state, State::Editing);
        self.claim(slot, true);
        // Domain::new synchronizes the empty root without a barrier.
        // Publish it before context programming even when the caller
        // has not installed the first mapping yet.
        h.fence(Fence::DmaWrite);
        let r = async {
            if !shared {
                self.active |= 1 << bank;
                self.configure(h, caps, bank, &image).await?;
            }
            if let Some(previous) = old {
                self.clear(slot)?;
                if retire {
                    self.retire(h, caps, previous).await?;
                }
            }
            h.fence(Fence::Full);
            let routed = self.route(caps, slot, stream, bank);
            h.fence(Fence::Full);
            let e = match routed {
                // A hypervisor may keep a stream for others and drop its
                // entry. All else is as before, so go back to that.
                Err(e) if old.is_none() && self.entry(caps, slot)?.is_none() => e,
                other => return other.map(|()| None),
            };
            self.clear(slot)?;
            self.claim(slot, false);
            if !shared {
                self.retire(h, caps, bank).await?;
            }
            Ok(Some(e))
        }
        .await;
        match r {
            Ok(refused) => {
                self.finish(h, Ok(()))?;
                refused.map_or(Ok(()), Err)
            }
            Err(e) => self.finish(h, Err(e)),
        }
    }
    /// What a managed context gets for this domain.
    fn image<D: DmaBuffer, const N: usize>(
        &self,
        dom: &Domain<D, N>,
        policy: Policy,
    ) -> Result<(u8, Image)> {
        policy.validate()?;
        let cfg = dom.config();
        let bank = bank_of(cfg.asid)?;
        if self.is_external(bank) {
            return Err(Invalid::External.into());
        }
        let permitted = self.domain(bank)?;
        if cfg.ias > permitted.ias
            || cfg.oas > permitted.oas
            || cfg.coherent_walk != permitted.coherent_walk
        {
            return Err(Invalid::Geometry.into());
        }
        let image = Image {
            ttbr: dom.ttbr() | u64::from(cfg.asid) << 48,
            upper: 0,
            tag: None,
            mair: MAIR,
            tcr: policy.control_words(dom.tcr()),
            sctlr: policy.control(),
            actlr: policy.actlr,
        };
        Ok((bank, image))
    }
    /// Move a firmware route into a domain while its masters keep running,
    /// like a display that shows the firmware's picture.
    ///
    /// One write changes the context, so no transaction meets a stream
    /// without a route. The domain needs a context of its own, and must
    /// already map all that the masters may touch. The firmware's context
    /// is turned off if nothing else leads to it.
    pub async fn take_over<H: Hal + ?Sized, D: DmaBuffer, const N: usize>(
        &mut self,
        h: &H,
        slot: u8,
        dom: &Domain<D, N>,
        policy: Policy,
    ) -> Result<()> {
        let caps = self.ready()?;
        let m = self
            .entry(caps, slot)?
            .ok_or(Error::Invalid(Invalid::Missing))?;
        if !m.firmware {
            return Err(Invalid::Firmware.into());
        }
        let (bank, image) = self.image(dom, policy)?;
        if self.active & (1 << bank) != 0 || self.in_use(caps, bank, caps.slots)? {
            return Err(Invalid::Overlap.into());
        }
        let retiring = match m.route {
            Route::Translate(old) if !self.in_use(caps, old, slot)? => Some(old),
            _ => None,
        };
        enter(h, &mut self.state, State::Editing);
        h.fence(Fence::DmaWrite);
        let r = async {
            self.active |= 1 << bank;
            self.configure(h, caps, bank, &image).await?;
            h.fence(Fence::Full);
            self.claim(slot, true);
            if let Some(old) = retiring {
                self.active |= 1 << old;
            }
            // The entry stays valid all the time, with the same match.
            self.route(caps, slot, m.stream, bank)?;
            self.global_sync(h).await?;
            if let Some(old) = retiring {
                self.disable(h, caps, old)?;
                self.global_sync(h).await?;
                self.active &= !(1 << old);
            }
            Ok(())
        }
        .await;
        self.finish(h, r)
    }
    /// The opposite of [`Self::take_over`], for whoever comes next: move the
    /// route back into the firmware's context while the masters keep running.
    ///
    /// `control` is what that context had in SCTLR. If it translates, the
    /// tables of the firmware must still be there. From now on the entry is
    /// the firmware's again, and [`Self::stop`] leaves it alone.
    pub async fn give_back<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        slot: u8,
        old: u8,
        control: u32,
    ) -> Result<()> {
        let caps = self.ready()?;
        let m = self
            .entry(caps, slot)?
            .ok_or(Error::Invalid(Invalid::Missing))?;
        if m.firmware || old >= caps.banks {
            return Err(Invalid::Firmware.into());
        }
        let Route::Translate(bank) = m.route else {
            return Err(Fault::Mapping.into());
        };
        if self.active & (1 << old) != 0 {
            return Err(Invalid::Overlap.into());
        }
        let last = !self.in_use(caps, bank, slot)?;
        enter(h, &mut self.state, State::Editing);
        let r = async {
            write_need(&self.m.window(caps.bank(old)), SCTLR, control, 1)?;
            h.fence(Fence::Full);
            // The entry stays valid all the time, with the same match.
            self.route(caps, slot, m.stream, old)?;
            self.global_sync(h).await?;
            self.claim(slot, false);
            if last {
                self.retire(h, caps, bank).await?;
            }
            Ok(())
        }
        .await;
        self.finish(h, r)
    }
    async fn retire<H: Hal + ?Sized>(&mut self, h: &H, caps: Caps, bank: u8) -> Result<()> {
        self.disable(h, caps, bank)?;
        self.flush(h, caps, bank, self.all_of(bank)).await?;
        self.active &= !(1 << bank);
        self.external &= !(1 << bank);
        Ok(())
    }
    /// Reclaim a specific firmware route after draining its initiators.
    /// Flush globally since the old translation may have used another ASID.
    pub async fn release_firmware<H: Hal + ?Sized>(&mut self, h: &H, slot: u8) -> Result<()> {
        let caps = self.ready()?;
        let m = self
            .entry(caps, slot)?
            .ok_or(Error::Invalid(Invalid::Missing))?;
        if !m.firmware {
            return Err(Invalid::Firmware.into());
        }
        let retiring = match m.route {
            Route::Translate(bank) if !self.in_use(caps, bank, slot)? => Some(bank),
            _ => None,
        };
        enter(h, &mut self.state, State::Editing);
        self.claim(slot, true);
        if let Some(bank) = retiring {
            // Clearing the route destroys the only hardware link to the
            // old bank. Keep its identity for shutdown until global sync.
            self.active |= 1 << bank;
        }
        let r = async {
            self.clear(slot)?;
            if let Some(bank) = retiring {
                self.disable(h, caps, bank)?;
            }
            self.global_sync(h).await?;
            if let Some(bank) = retiring {
                self.active &= !(1 << bank);
            }
            self.claim(slot, false);
            Ok(())
        }
        .await;
        self.finish(h, r)
    }

    /// Block this exact key and retire its bank when the last user leaves.
    pub async fn detach<H: Hal + ?Sized>(&mut self, h: &H, stream: Stream) -> Result<()> {
        let caps = self.ready()?;
        let stream = stream.check(caps)?;
        let (slot, mapping) = self
            .lookup(stream.id)?
            .ok_or(Error::Invalid(Invalid::Missing))?;
        if mapping.firmware {
            return Err(Invalid::Firmware.into());
        }
        if mapping.stream != stream {
            return Err(Invalid::Overlap.into());
        }
        let Route::Translate(bank) = mapping.route else {
            return Err(Fault::Mapping.into());
        };
        let shared = self.in_use(caps, bank, slot)?;
        enter(h, &mut self.state, State::Editing);
        let r = async {
            self.clear(slot)?;
            h.fence(Fence::Full);
            if shared {
                self.flush(h, caps, bank, self.all_of(bank)).await?;
            } else {
                self.retire(h, caps, bank).await?;
            }
            self.claim(slot, false);
            Ok(())
        }
        .await;
        self.finish(h, r)
    }
    /// Disable every managed stream and bank. Also the recovery entry
    /// point after a cancelled operation or synchronization error.
    pub async fn stop<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        let caps = self.caps.ok_or(Error::Invalid(Invalid::State))?;
        enter(h, &mut self.state, State::Stopping);
        let r = async {
            for i in 0..caps.slots {
                if self.owned(i) {
                    self.clear(i)?;
                }
            }
            h.fence(Fence::Full);
            for i in 0..caps.banks {
                if self.active & (1 << i) != 0 {
                    self.disable(h, caps, i)?;
                }
            }
            self.global_sync(h).await
        }
        .await;
        if r.is_ok() {
            self.forget();
            enter(h, &mut self.state, State::Stopped);
        } else {
            enter(h, &mut self.state, State::Failed);
        }
        r
    }
    /// Query the standard address translation port as a privileged reader.
    pub async fn translate<H: Hal + ?Sized>(&mut self, h: &H, bank: u8, addr: u64) -> Result<u64> {
        let caps = self.owned_bank(bank)?;
        if !self.cfg.atos || !caps.atos {
            return Err(Unsupported::Atos.into());
        }
        let cb = self.m.window(caps.bank(bank));
        if addr >> caps.ias != 0 {
            return Err(Invalid::Address.into());
        }
        if read(&cb, ATSR)? & 1 != 0 {
            return Err(Fault::Active.into());
        }
        enter(h, &mut self.state, State::Editing);
        h.fence(Fence::DmaWrite);
        cb.write(ATS1PR, addr & !4095);
        let r = wait::bit(
            h,
            Wait::Translate,
            &cb,
            ATSR,
            Field::<u32>::bit(0),
            false,
            self.cfg.timeouts.address,
        )
        .await;
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                State::Ready
            } else {
                State::Failed
            },
        );
        r?;
        wire::translated(cb.read(PAR), addr)
    }
}
/// Register values of one bank.
pub(crate) struct Image {
    pub(crate) ttbr: u64,
    /// Table of the upper half, if anyone could enable it.
    pub(crate) upper: u64,
    /// CONTEXTIDR, for a bank whose user looks at it.
    pub(crate) tag: Option<u32>,
    pub(crate) tcr: [u32; 2],
    pub(crate) mair: u64,
    pub(crate) sctlr: u32,
    pub(crate) actlr: Option<u32>,
}
fn bank_of(asid: u16) -> Result<u8> {
    match asid {
        1..=128 => Ok((asid - 1) as u8),
        _ => Err(Invalid::Geometry.into()),
    }
}
impl<M: Mmio> iommu::Invalidate<Flush> for Controller<M> {
    type Error = Error;
    async fn invalidate<H: Hal + ?Sized>(&mut self, h: &H, flush: &Flush) -> Result<()> {
        let bank = bank_of(flush.request.asid)?;
        let caps = self.owned_bank(bank)?;
        enter(h, &mut self.state, State::Editing);
        let r = self
            .flush(h, caps, bank, Tlbi::plan(&flush.request, caps.ias))
            .await;
        self.finish(h, r)
    }
}
impl<M: Mmio, D: DmaBuffer, const N: usize> iommu::Attach<Domain<D, N>, ()> for Controller<M> {
    type Device = Stream;
    type Error = Error;
    async fn attach_device<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        (): &mut (),
        dev: Stream,
        dom: &Domain<D, N>,
    ) -> Result<()> {
        self.attach(h, dev, dom, self.cfg.policy).await
    }
    async fn detach_device<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        (): &mut (),
        dev: Stream,
    ) -> Result<()> {
        self.detach(h, dev).await
    }
}
