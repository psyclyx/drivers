//! `Firmware`: the program that runs the command streams.
//!
//! An Arm core inside the GPU, the MCU, runs it out of ordinary memory
//! through address space slot 0. The driver loads the image, starts the
//! core, and from then on talks to it through request and acknowledge words
//! in a shared section, with doorbell 0 to say "look" and the job interrupt
//! for the way back.
//!
//! The upper part of the shared address range is for the driver to map what
//! the firmware needs of each queue group. It is divided into equal
//! *places*, one per group.

pub(crate) mod layout;
pub(crate) mod shared;
pub use layout::{Blocks, Broken, Layout};

use crate::config::Config;
use crate::error::{Error, Fault, Invalid, Result, Wait};
use crate::iface::{self, GlbReq, GlbTimer, GlbTimerConfig};
use crate::mmu::{self, Attributes, MemoryType, Mmu, Space};
use crate::power::{Gpu, Power};
use crate::regs::{self, JobIrq, McuControl, McuStatus};
use crate::request::Toggle;
use crate::wire::image::{Image, Section, SectionFlags};
use crate::wire::timer;
use hw::{Barrier, Diag, DmaBuffer, Fence, Hal, Mmio, Reg, Sleep, wait};
use iommu::arm::tree::Extent;

const PAGE: u64 = 0x1000;
/// Bytes of a queue's input and output pages together.
pub(crate) const QUEUE_PAGES: u64 = 2 * PAGE;
/// Most places, and so most groups that exist at once.
const PLACES: usize = 256;

const PING: Toggle = Toggle::of(GlbReq::PING);
const IDLE_EVENT: Toggle = Toggle::of(GlbReq::IDLE_EVENT);
/// What `init_global` asks the firmware to take over.
const CONFIGURE: Toggle = Toggle::of(GlbReq::CFG_PROGRESS_TIMER)
    .and(Toggle::of(GlbReq::CFG_ALLOC_EN))
    .and(Toggle::of(GlbReq::CFG_PWROFF_TIMER))
    .and(Toggle::of(GlbReq::CFG_EVICTION_TIMER));

/// How the driver wants a range mapped for the firmware.
const STATE: Attributes = Attributes {
    memory: MemoryType::Cached,
    write: true,
    execute: false,
    pbha: 0,
};
const PAGES: Attributes = Attributes {
    memory: MemoryType::Uncached,
    ..STATE
};

/// The image that is loaded, and where its shared section lies in memory.
#[derive(Debug, Clone, Copy)]
struct Loaded {
    hash: u32,
    footprint: u64,
    shared: usize,
    shared_len: u32,
}

/// The MCU, its memory and its interface.
///
/// `N` group slots and `Q` queues per group are the most the driver keeps
/// track of. Fewer than the firmware offers is fine.
#[derive(Debug)]
pub(crate) struct Firmware<M, D, const N: usize, const Q: usize> {
    regs: M,
    cfg: Config,
    memory: D,
    /// Becomes `space` once the chip is known.
    tables: Option<D>,
    space: Option<Space<D, 4>>,
    loaded: Option<Loaded>,
    layout: Option<Layout<N, Q>>,
    taken: [u64; PLACES / 64],
}

impl<M: Mmio, D: DmaBuffer, const N: usize, const Q: usize> Firmware<M, D, N, Q> {
    pub(crate) const fn new(regs: M, cfg: &Config, memory: D, tables: D) -> Self {
        Self {
            regs,
            cfg: *cfg,
            memory,
            tables: Some(tables),
            space: None,
            loaded: None,
            layout: None,
            taken: [0; PLACES / 64],
        }
    }

    /// The interface, once the firmware has come up.
    #[must_use]
    pub(crate) const fn layout(&self) -> Option<&Layout<N, Q>> {
        self.layout.as_ref()
    }
    pub(crate) fn iface(&self) -> Result<&Layout<N, Q>> {
        self.layout.as_ref().ok_or_else(|| Invalid::State.into())
    }

    /// Donate table pages for the firmware's address space. Before the chip
    /// is known, and for an unsuitable chunk, it comes back.
    pub(crate) fn give_tables(&mut self, chunk: D) -> core::result::Result<(), D> {
        match &mut self.space {
            Some(space) => space.give(chunk),
            None => Err(chunk),
        }
    }

    // ---- the image -----------------------------------------------------------

    /// Put the image in memory, whole, and map it. The MCU must be off.
    ///
    /// A section marked read-only is written again too: after a failure
    /// nothing says it is still intact. Protected sections hold nothing and
    /// are used in a mode this driver does not enter, so they are left out.
    ///
    /// linux: `panthor_fw_load()`, `panthor_reload_fw_sections()`
    pub(crate) async fn load<H: Hal>(
        &mut self,
        hal: &H,
        gpu: &mut Gpu<M>,
        mmu: &mut Mmu<M>,
        image: &Image<'_>,
    ) -> Result<()> {
        let footprint = image.footprint();
        if let Some(l) = &self.loaded
            && (l.hash, l.footprint) != (image.version_hash, footprint)
        {
            return Err(Invalid::OtherImage.into());
        }
        let base = self.memory.bus_addr();
        if footprint > self.memory.len() as u64 || !base.is_aligned(PAGE) {
            return Err(Invalid::Memory {
                need: footprint,
                have: self.memory.len() as u64,
            }
            .into());
        }
        if self.loaded.is_none() {
            self.map_image(hal, gpu, mmu, image, footprint).await?;
        }
        self.fill(image);
        hal.fence(Fence::DmaWrite);
        Ok(())
    }

    /// Where each section to load goes in the donated memory.
    fn places<'a>(
        image: &Image<'a>,
    ) -> impl Iterator<Item = (usize, Section<'a>)> + Clone + use<'a, M, D, N, Q> {
        let mut at = 0;
        image
            .sections()
            .filter(|s| !s.is_protected())
            .map(move |s| {
                let here = at;
                at += s.len as usize;
                (here, s)
            })
    }

    async fn map_image<H: Hal>(
        &mut self,
        hal: &H,
        gpu: &mut Gpu<M>,
        mmu: &mut Mmu<M>,
        image: &Image<'_>,
        footprint: u64,
    ) -> Result<()> {
        if let Some(chunk) = self.tables.take() {
            let chip = gpu.chip().ok_or(Invalid::State);
            match chip
                .map_err(Error::from)
                .map(|chip| Mmu::<M>::create_mcu(chunk, chip))
            {
                Ok(Ok(space)) => self.space = Some(space),
                Ok(Err((e, chunk))) => {
                    self.tables = Some(chunk);
                    return Err(e);
                }
                Err(e) => return Err(e),
            }
        }
        let space = self.space.as_mut().ok_or(Invalid::State)?;
        // An earlier attempt may have run out of table pages midway.
        mmu.unmap(hal, gpu, space, 0, 1 << 32).await?;
        let mut loaded = Loaded {
            hash: image.version_hash,
            footprint,
            shared: 0,
            shared_len: 0,
        };
        for (at, s) in Self::places(image) {
            if s.is_interface() {
                (loaded.shared, loaded.shared_len) = (at, s.len);
            }
            let attributes = Attributes {
                memory: if s.cached {
                    MemoryType::Cached
                } else {
                    MemoryType::Uncached
                },
                write: s.flags.contains(SectionFlags::WRITE),
                execute: s.flags.contains(SectionFlags::EXECUTE),
                pbha: 0,
            };
            let backing = Extent {
                pa: self.memory.bus_addr_at(at).0,
                len: s.len.into(),
            };
            let va = s.va.into();
            mmu.map(hal, gpu, space, va, core::iter::once(backing), attributes)
                .await?;
        }
        self.loaded = Some(loaded);
        Ok(())
    }

    fn fill(&mut self, image: &Image<'_>) {
        for (at, s) in Self::places(image) {
            self.memory.write_bytes(at, s.data);
            let rest = s.len as usize - s.data.len();
            self.memory.zero(at + s.data.len(), rest);
            self.memory.sync_for_device(at, s.len as usize);
        }
    }

    // ---- running it ------------------------------------------------------------

    /// Is the MCU there and well?
    fn alive(&self) -> Result<()> {
        let status = self.regs.read(regs::MCU_STATUS);
        if status.is_all_ones() {
            return Err(Error::Gone);
        }
        if status.get(McuStatus::VALUE) == McuStatus::FATAL {
            return Err(Fault::Firmware(self.fatal_status()).into());
        }
        Ok(())
    }
    fn fatal_status(&self) -> u32 {
        match &self.layout {
            Some(l) => self.get(l.glb.output, iface::GLB_FATAL_STATUS),
            None => 0,
        }
    }

    /// Wait for the firmware, noticing when it cannot answer any more.
    pub(crate) async fn answered<H: Sleep + Diag>(
        &self,
        hal: &H,
        what: Wait,
        bound: hw::Bound,
        done: impl Fn(&Self) -> bool,
    ) -> Result<()> {
        wait::until(hal, what, bound, || {
            if done(self) {
                return Some(Ok(()));
            }
            self.alive().err().map(Err)
        })
        .await?
    }

    /// Start the MCU and read the interface it presents.
    ///
    /// Slot 0 must translate before the core runs, and must cover address 0,
    /// where it starts. AUTO rather than ENABLE, as Linux does: the core then
    /// comes back by itself after a protected mode reset.
    ///
    /// linux: `panthor_fw_start()`, `panthor_fw_init_ifaces()`
    pub(crate) async fn boot<H: Hal>(
        &mut self,
        hal: &H,
        gpu: &mut Gpu<M>,
        mmu: &mut Mmu<M>,
    ) -> Result<()> {
        gpu.need(Power::L2)?;
        let loaded = self.loaded.ok_or(Invalid::State)?;
        let root = self.space.as_mut().ok_or(Invalid::State)?.key().root;
        gpu.engage();
        mmu.enable(hal, mmu::MCU, root).await?;
        let up = JobIrq(0).with(JobIrq::GLOBAL_IF, 1);
        self.regs.write(regs::JOB_IRQ_CLEAR, up);
        hal.fence(Fence::DmaWrite);
        self.regs.write(
            regs::MCU_CONTROL,
            McuControl(0).with(McuControl::REQ, McuControl::AUTO),
        );
        // The first GLOBAL_IF after a start means "up", not "answered".
        self.answered(hal, Wait::Boot, self.cfg.timeouts.boot, |fw| {
            let raw = fw.regs.read(regs::JOB_IRQ_RAWSTAT);
            raw.is_set(JobIrq::GLOBAL_IF) && !raw.is_all_ones()
        })
        .await?;
        self.regs.write(regs::JOB_IRQ_CLEAR, up);
        hal.fence(Fence::Full);

        let memory = &self.memory;
        let found = layout::discover(loaded.shared_len, |at| {
            <u32 as shared::Word>::load(memory, loaded.shared + at as usize)
        })
        .map_err(Fault::Interface)?;
        if let Some(old) = &self.layout
            && old.suspend_size != found.suspend_size
        {
            // Saved groups would no longer fit.
            return Err(Fault::Interface(Broken::SuspendSize(found.suspend_size)).into());
        }
        // Interface 4 moves the state and endpoint requests elsewhere.
        // Architecture 11 never had it.
        let major = found.version.get(iface::GlbVersion::MAJOR);
        if major >= 4 {
            return Err(crate::Unsupported::Interface(found.version.raw()).into());
        }
        self.layout = Some(found);
        Ok(())
    }

    /// Tell the firmware how to run. Needed after every start.
    ///
    /// linux: `panthor_fw_init_global_iface()`
    pub(crate) async fn init_global<H: Hal>(&mut self, hal: &H, cores: u64) -> Result<()> {
        let glb = self.iface()?.glb;
        let cfg = self.cfg;
        let units = |d| GlbTimer(timer::units(d, cfg.timer));
        // Timer counts are in units of 1024 ticks: NO_MODIFIER stays clear.
        // So does SLEEP_ON_IDLE, because this driver does not use GPU sleep.
        let unit = GlbTimerConfig(0);
        self.set(glb.input, iface::GLB_ALLOC_EN, cores);
        self.set(glb.input, iface::GLB_PWROFF_TIMER_CONFIG, unit);
        self.set(glb.input, iface::GLB_PWROFF_TIMER, units(cfg.core_off));
        self.set(glb.input, iface::GLB_PROGRESS_TIMER, cfg.progress);
        // linux: kbase set_csg_suspend_timeout()
        self.set(glb.input, iface::GLB_EVICTION_TIMER_CONFIG, unit);
        self.set(glb.input, iface::GLB_EVICTION_TIMER, units(cfg.eviction));
        self.set(glb.input, iface::GLB_IDLE_TIMER_CONFIG, unit);
        self.set(glb.input, iface::GLB_IDLE_TIMER, units(cfg.idle));
        let levels = GlbReq(0)
            .with(GlbReq::IDLE_ENABLE, 1)
            .with(GlbReq::COUNTER_ENABLE, 1)
            .raw();
        let mask = CONFIGURE.and(PING).and(IDLE_EVENT).mask() | levels;
        self.set(glb.input, iface::GLB_ACK_IRQ_MASK, GlbReq(mask));
        let (req, ack) = self.global();
        self.set(
            glb.input,
            iface::GLB_REQ,
            GlbReq(CONFIGURE.ask(req, ack) | levels),
        );
        self.ring(hal);
        self.answered(hal, Wait::GlobalInit, cfg.timeouts.global, |fw| {
            let (req, ack) = fw.global();
            CONFIGURE.pending(req, ack) == 0
        })
        .await
    }

    /// Ask for a sign of life. linux: `panthor_fw_ping_work()`
    pub(crate) async fn ping<H: Hal>(&mut self, hal: &H) -> Result<()> {
        let glb = self.iface()?.glb;
        let (req, ack) = self.global();
        // One left unanswered by a dropped future is as good as a new one.
        self.set(glb.input, iface::GLB_REQ, GlbReq(PING.ask(req, ack)));
        self.ring(hal);
        self.answered(hal, Wait::Ping, self.cfg.timeouts.global, |fw| {
            let (req, ack) = fw.global();
            PING.pending(req, ack) == 0
        })
        .await
    }

    /// Stop the core at a point it can continue from. No group may be on a
    /// slot. HALT is never acknowledged: the status register tells.
    ///
    /// linux: `panthor_fw_halt_mcu()`, `panthor_fw_wait_mcu_halted()`
    pub(crate) async fn halt<H: Hal>(&mut self, hal: &H) -> Result<()> {
        self.set_halt(true)?;
        self.ring(hal);
        self.answered(hal, Wait::Halt, self.cfg.timeouts.halt, |fw| {
            let status = fw.regs.read(regs::MCU_STATUS);
            !status.is_all_ones() && status.get(McuStatus::VALUE) == McuStatus::HALT
        })
        .await
    }
    /// HALT is a level: it stays asked until taken back. A core that starts
    /// with it still set stops again at once.
    pub(crate) fn set_halt(&mut self, on: bool) -> Result<()> {
        let glb = self.iface()?.glb;
        let (req, _) = self.global();
        let req = GlbReq(req).with(GlbReq::HALT, on.into());
        self.set(glb.input, iface::GLB_REQ, req);
        Ok(())
    }

    /// Switch the core off. L2 must be off already (TITANHW_2922).
    ///
    /// linux: `panthor_fw_stop()`
    pub(crate) async fn stop<H: Sleep + Barrier + Diag>(&self, hal: &H) -> Result<()> {
        hal.fence(Fence::DmaWrite);
        self.regs.write(
            regs::MCU_CONTROL,
            McuControl(0).with(McuControl::REQ, McuControl::DISABLE),
        );
        wait::field(
            hal,
            Wait::McuOff,
            &self.regs,
            regs::MCU_STATUS,
            McuStatus::VALUE,
            McuStatus::DISABLED,
            self.cfg.timeouts.mcu_off,
        )
        .await?;
        Ok(())
    }

    // ---- the interface -----------------------------------------------------------

    pub(crate) fn get<T: hw::bits::Register<Raw: shared::Word>>(
        &self,
        block: u32,
        reg: Reg<T>,
    ) -> T {
        let base = self.loaded.map_or(0, |l| l.shared);
        shared::get(&self.memory, base + block as usize, reg)
    }
    pub(crate) fn set<T: hw::bits::Register<Raw: shared::Word>>(
        &mut self,
        block: u32,
        reg: Reg<T>,
        value: T,
    ) {
        let base = self.loaded.map_or(0, |l| l.shared);
        shared::set(&mut self.memory, base + block as usize, reg, value);
    }

    fn global(&self) -> (u32, u32) {
        let glb = self.layout.map_or(Blocks::default(), |l| l.glb);
        (
            self.get(glb.input, iface::GLB_REQ).raw(),
            self.get(glb.output, iface::GLB_ACK).raw(),
        )
    }

    /// Look at the global interface after an interrupt. `Ok(true)` when the
    /// firmware says that every group on a slot is idle.
    pub(crate) fn global_events(&mut self) -> Result<bool> {
        let glb = self.iface()?.glb;
        let (req, ack) = self.global();
        if GlbReq(ack).is_set(GlbReq::FATAL) {
            return Err(Fault::Firmware(self.fatal_status()).into());
        }
        let idle = IDLE_EVENT.pending(req, ack) != 0;
        if idle {
            let req = GlbReq(IDLE_EVENT.acknowledge(req, ack));
            self.set(glb.input, iface::GLB_REQ, req);
        }
        Ok(idle)
    }

    /// Doorbell 0: the firmware looks at every request.
    pub(crate) fn ring<B: Barrier>(&self, b: &B) {
        self.ring_page(b, regs::CSF_GLB_DOORBELL_ID);
    }
    /// The doorbell of a queue group: new work in its rings.
    #[inline]
    pub(crate) fn ring_page<B: Barrier>(&self, b: &B, n: usize) {
        b.fence(Fence::DmaWrite);
        self.regs
            .write(regs::CSF_DOORBELL.at(n, regs::CSF_DOORBELL_STRIDE), 1);
    }
    /// Point the firmware at groups whose requests changed.
    ///
    /// linux: `panthor_fw_ring_csg_doorbells()`
    pub(crate) fn ring_groups<B: Barrier>(&mut self, b: &B, groups: u32) {
        let Some(glb) = self.layout.map(|l| l.glb) else {
            return;
        };
        b.fence(Fence::DmaWrite);
        let req = self.get(glb.input, iface::GLB_DB_REQ);
        let ack = self.get(glb.output, iface::GLB_DB_ACK);
        self.set(glb.input, iface::GLB_DB_REQ, Toggle(groups).ask(req, ack));
        self.ring(b);
    }

    // ---- places --------------------------------------------------------------------

    /// Bytes of address space per group. A gap follows the suspend buffer,
    /// so that a firmware that writes too much faults.
    fn place_size(&self) -> Result<u64> {
        let l = self.iface()?;
        Ok(u64::from(l.suspend_size).next_multiple_of(PAGE) + PAGE + Q as u64 * QUEUE_PAGES)
    }
    fn place_va(&self, place: u16) -> Result<u64> {
        let l = self.loaded.ok_or(Invalid::State)?;
        let first = u64::from(iface::CSF_MCU_SHARED_REGION_START) + u64::from(l.shared_len);
        Ok(first + u64::from(place) * self.place_size()?)
    }
    /// Reserve address space for a group.
    pub(crate) fn take_place(&mut self) -> Result<u16> {
        let end = u64::from(iface::CSF_MCU_SHARED_REGION_START)
            + u64::from(iface::CSF_MCU_SHARED_REGION_SIZE);
        let size = self.place_size()?;
        for n in 0..PLACES as u16 {
            let (word, bit) = (usize::from(n) / 64, 1u64 << (n % 64));
            if self.taken[word] & bit == 0 && self.place_va(n)? + size <= end {
                self.taken[word] |= bit;
                return Ok(n);
            }
        }
        Err(Invalid::Groups.into())
    }
    /// The suspend buffer's address for the firmware.
    pub(crate) fn state_va(&self, place: u16) -> Result<u64> {
        self.place_va(place)
    }
    /// Queue `q`'s input page. The output page follows it.
    pub(crate) fn pages_va(&self, place: u16, q: usize) -> Result<u64> {
        let tail = (Q - q) as u64 * QUEUE_PAGES;
        Ok(self.place_va(place)? + self.place_size()? - tail)
    }
    /// Map a group's memory at its place, whatever a dropped attempt left
    /// there.
    ///
    /// linux: `panthor_fw_alloc_suspend_buf_mem()`,
    /// `panthor_fw_alloc_queue_iface_mem()`
    pub(crate) async fn map_place<H: Hal>(
        &mut self,
        hal: &H,
        gpu: &mut Gpu<M>,
        mmu: &mut Mmu<M>,
        place: u16,
        state: Extent,
        pages: [Option<Extent>; Q],
    ) -> Result<()> {
        self.clear_place(hal, gpu, mmu, place).await?;
        let va = self.state_va(place)?;
        self.map_one(hal, gpu, mmu, va, state, STATE).await?;
        for (q, pages) in pages.into_iter().enumerate() {
            if let Some(pages) = pages {
                let va = self.pages_va(place, q)?;
                self.map_one(hal, gpu, mmu, va, pages, PAGES).await?;
            }
        }
        Ok(())
    }
    async fn map_one<H: Hal>(
        &mut self,
        hal: &H,
        gpu: &mut Gpu<M>,
        mmu: &mut Mmu<M>,
        va: u64,
        backing: Extent,
        attributes: Attributes,
    ) -> Result<()> {
        let space = self.space.as_mut().ok_or(Invalid::State)?;
        mmu.map(hal, gpu, space, va, core::iter::once(backing), attributes)
            .await
    }
    async fn clear_place<H: Hal>(
        &mut self,
        hal: &H,
        gpu: &mut Gpu<M>,
        mmu: &mut Mmu<M>,
        place: u16,
    ) -> Result<()> {
        let (va, len) = (self.place_va(place)?, self.place_size()?);
        let space = self.space.as_mut().ok_or(Invalid::State)?;
        mmu.unmap(hal, gpu, space, va, len).await
    }
    /// Take a group's memory away from the firmware and free its place.
    pub(crate) async fn free_place<H: Hal>(
        &mut self,
        hal: &H,
        gpu: &mut Gpu<M>,
        mmu: &mut Mmu<M>,
        place: u16,
    ) -> Result<()> {
        self.clear_place(hal, gpu, mmu, place).await?;
        self.taken[usize::from(place) / 64] &= !(1 << (place % 64));
        Ok(())
    }

    /// Everything the driver was given for the firmware. The MCU must be
    /// off.
    pub(crate) fn into_buffers(self) -> (D, [Option<D>; 4]) {
        let mut tables = [const { None }; 4];
        if let Some(space) = self.space {
            tables = space.dismantle();
        } else {
            tables[0] = self.tables;
        }
        (self.memory, tables)
    }
}
