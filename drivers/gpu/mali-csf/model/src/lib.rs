//! Model of the Mali-G715 (tTUx, CSF architecture 11) of Zuma Pro: caches
//! that are not coherent with the CPU, MMU, power, and an MCU whose
//! firmware speaks interface 2.8 and runs command streams.
//!
//! It is built from the hardware notes, not from the driver, and shares
//! only the register and interface layout with it. Where the hardware may
//! do several things, the model does the one that hurts: cached lines
//! never leave by themselves, and translations, failed ones included, stay
//! until they are invalidated.
//!
//! [`sim()`] builds the usual test world, with a CPU cache that is not
//! coherent either. A mistake of the driver shows twice: as a [`Violation`]
//! and as what the chip would do.
//!
//! # Hazards
//!
//! | Hazard | Shows as |
//! |---|---|
//! | Memory not cleaned for the GPU | [`Violation::Unclean`], [`Violation::UncleanPageTable`], [`SectionFault::Unclean`]; the GPU sees old contents |
//! | GPU caches not invalidated or mixed attributes | [`Violation::StaleLine`], [`Violation::MixedCacheability`], [`Violation::CachedSyncObject`] |
//! | MCU address 0 or slot 0 missing | [`Violation::FirmwareSection`], [`Violation::McuStartWithoutAs0`]; the boot interrupt never comes |
//! | Firmware not reloaded after a crash | [`SectionFault::Content`]; the same |
//! | Suspend without a cache clean | [`Violation::LostWrites`] when L2 goes off, [`Violation::ResumeState`] and `CS_FATAL` on `RESUME` |
//! | `JOB_IRQ_CLEAR` after reading memory | [`Injection::EventAtIrqClear`]: the event is lost |
//! | `CSG_IRQ_ACK` not updated | later queue events do not interrupt |
//! | `FLUSH_MEM` | [`Violation::FlushMem`]; nothing is flushed |
//! | MCU and L2 power order | [`Violation::McuDisabledBeforeL2Off`], [`Violation::L2OffWhileMcuRuns`], [`Violation::McuStartWithoutL2`] |
//! | L2 hash | [`Violation::L2Hash`], [`Violation::L2ConfigWhileOn`]; lost on reset |
//! | Lock region | [`Violation::LockRegion`], [`Violation::UnlockElsewhere`], [`Violation::StaleTranslation`], [`Violation::NestedLock`], [`Violation::UpdateWhileLocked`] |
//! | Address space commands at the wrong time | [`Violation::MmuWhileL2Off`], [`Violation::AsCommandWhileBusy`], [`Violation::UnlockDuringCoreTransition`], [`Violation::MmuDuringCoreMaskChange`], [`Violation::As0WhileMcuRuns`], [`Violation::AsReusedOnSlot`] |
//! | Stale flush number | `FLUSH_CACHE2` is skipped, then [`Violation::StaleLine`] |
//! | Flushes overlap or finish unseen | [`Violation::OverlappingFlush`], [`Violation::StaleFlushCompletion`], [`Violation::FlushWhileL2Off`] |
//! | Timer unit, power-off timer 0 | [`Violation::TimerUnit`], [`Violation::ZeroPoweroffTimer`]; [`Model::global`] has the times |
//! | Host switches cores | [`Violation::HostCorePower`] |
//! | Toggle set to 1 twice, or a doorbell step missing | nothing happens, no acknowledgement |
//! | `IDLE_TIMER` changed while enabled | [`Violation::IdleTimerWhileEnabled`]; ignored |
//! | Wrapped ring offsets, wrong `EXTRACT_INIT` | [`Violation::Insert`], [`Violation::ExtractInit`]; replayed or ignored |
//! | Register access with the rails off | [`Violation::AccessWhileOff`]; reads as all ones |
//! | Memory freed or reused before the flush | [`Violation::FreedBeforeFlush`], [`Violation::FreedWhileMapped`] from [`Model::release`]; [`Violation::WritebackOverCpu`], [`Violation::SuspendBufferReuse`] |
//! | Equal priorities | [`Violation::DuplicatePriority`] |
//! | OOM acknowledged too early | [`Violation::StaleHeapChunk`] |
//! | Reset interrupt masked | [`Violation::ResetIrqMasked`]; the line stays low |
//! | Wake while slot 0 is busy inside | [`Violation::WakeWhileAsActive`] |
//! | 2 MiB blocks | [`Violation::BlockMapping`]; they work |
//! | Left-over PBHA bits | [`Violation::StalePbha`] against [`ModelConfig::pbha_allowed`] |
//! | Stage-2 denial | [`sim::Bus::set_dma_route`]: a GPU bus fault with the slot |
//! | Illegal group state change | [`Violation::GroupState`], [`Violation::HaltWithGroups`], [`Violation::StartBeforeGlobalInit`], [`Violation::GroupWithoutAs`] |
//!
//! # Not modelled
//!
//! Protected mode beyond the request for it, performance counters, trace
//! buffers, firmware configuration entries, real shaders unless a test
//! [installs](Model::install) something that runs them. An empty answer
//! to `TILER_OOM` calls the stream's own handler or fails the job at once,
//! where the firmware may wait for render passes in flight. A missing memory barrier is `probe`'s to find.
#![forbid(unsafe_code)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

pub mod asm;
mod cache;
mod chip;
mod config;
mod cores;
pub mod image;
mod irq;
mod mcu;
mod mmu;
mod stream;
mod violation;

pub use config::{Latency, ModelConfig};
pub use cores::{Cores, Memory};
pub use irq::Line;
pub use mcu::Global;
pub use violation::{SectionFault, Timer, Violation};

use chip::Chip;
use core::time::Duration;
use hw::time::Instant;
use mali_csf::regs::{CSF_DOORBELL, JOB_IRQ_CLEAR, MCU_CONTROL, MCU_STATUS, WINDOW};
use mcu::Mcu;
use sim::{Ctx, DMA_BASE, Device, Presence, Sim, Width, regfile::DwordRegs};

/// Something going wrong that is not the driver's fault.
///
/// Those that hang something, and those that ignore requests, last until
/// [`Model::heal`]. The others happen once.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Soft resets never finish. Hard ones do.
    HangSoftReset,
    /// No reset finishes.
    HangReset,
    /// L2 does not change its power state.
    HangL2,
    /// `GPU_CMD` flushes never finish.
    HangFlush,
    /// The next command of this address space slot never finishes. A reset
    /// frees the slot.
    StickAs(u8),
    /// The firmware boots, but never says so.
    SilentBoot,
    /// `HALT` is ignored.
    HangHalt,
    /// The firmware panics.
    FirmwareFatal,
    /// Requests in these bits of `GLB_REQ` are not acknowledged.
    IgnoreGlobal(u32),
    /// Requests in these bits of a group's `CSG_REQ` are not acted on.
    IgnoreGroup {
        /// CSG slot.
        group: u8,
        /// Bits of `CSG_REQ`.
        bits: u32,
    },
    /// This many interrupts of a line get lost.
    LoseInterrupts(Line, u32),
    /// Interrupts of a line show this much later, merged into one.
    DelayInterrupts(Line, Duration),
    /// Hold the next group or queue event back until the host is about to
    /// write `JOB_IRQ_CLEAR`. A driver that reads the shared memory before
    /// it clears never sees it.
    EventAtIrqClear,
    /// A bus error, by this address space slot if it is known.
    BusFault(Option<u8>),
    /// `GPU_IRQ` bits out of nowhere, `PROTM_FAULT` for one.
    GpuIrq(u32),
    /// `CS_FAULT` of this exception type.
    QueueFault {
        /// CSG slot.
        group: u8,
        /// CS slot.
        queue: u8,
        /// Exception type.
        kind: u8,
    },
    /// `CS_FATAL` of this exception type.
    QueueFatal {
        /// CSG slot.
        group: u8,
        /// CS slot.
        queue: u8,
        /// Exception type.
        kind: u8,
    },
}

/// A group on a slot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OnSlot {
    /// Address space slot.
    pub space: u8,
    /// `CSG_EP_REQ.PRIORITY`.
    pub priority: u32,
}

/// The GPU.
pub struct Model {
    presence: Presence,
    chip: Chip,
    mcu: Mcu,
    injected: Vec<Injection>,
}

/// The usual world: a GPU with power, and memory that is not coherent.
#[must_use]
pub fn sim(cfg: ModelConfig) -> Sim<Model> {
    let sim = Sim::new(Model::new(cfg), DMA_BASE);
    sim.with_bus(|bus| bus.set_cpu_cache(cache::LINE as usize));
    sim
}

impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}

impl Model {
    /// A GPU fresh from power-on, rails up.
    ///
    /// Panics if the firmware image in `cfg` does not parse.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        if let Err(why) = image::Image::parse(&cfg.firmware) {
            panic!("firmware image: {why}");
        }
        Self {
            presence: Presence::new(WINDOW),
            chip: Chip::new(cfg),
            mcu: Mcu::default(),
            injected: Vec::new(),
        }
    }

    /// What was built.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.chip.cfg
    }

    /// Let a PBHA value appear in leaf entries, or no longer.
    pub fn allow_pbha(&mut self, pbha: u8, allowed: bool) {
        let bit = 1 << (pbha & 0xf);
        if allowed {
            self.chip.cfg.pbha_allowed |= bit;
        } else {
            self.chip.cfg.pbha_allowed &= !bit;
        }
    }

    /// Hazards run into so far, each once.
    #[must_use]
    pub fn violations(&self) -> &[Violation] {
        &self.chip.mmu.caches.log
    }

    /// The same, and forget them.
    pub fn take_violations(&mut self) -> Vec<Violation> {
        core::mem::take(&mut self.chip.mmu.caches.log)
    }

    /// Make something go wrong.
    pub fn inject(&mut self, injection: Injection) {
        self.injected.push(injection);
    }

    /// Take back all injections that last.
    pub fn heal(&mut self) {
        self.injected.clear();
        self.chip.injections.clear();
        for line in [Line::Job, Line::Mmu, Line::Gpu] {
            let block = self.block(line);
            (block.lose, block.delay) = (0, Duration::ZERO);
        }
    }

    /// Have `cores` do what `RUN_IDVS` and `RUN_FRAGMENT` say. The operands of
    /// [`asm::run_idvs`] mean nothing then, and no heap chunk is used up.
    pub fn install(&mut self, cores: Box<dyn Cores>) {
        self.chip.cores = Some(cores);
    }

    /// Leave the bus.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }

    /// Cut the rails. Everything the GPU holds is lost unless they come
    /// back with [`rails_on`](Self::rails_on)`(true)`.
    pub fn rails_off(&mut self) {
        self.chip.rails = false;
    }

    /// Raise the rails. `kept`: they were never really off.
    pub fn rails_on(&mut self, cx: &mut Ctx, kept: bool) {
        self.chip.rails = true;
        if !kept {
            self.chip.clear(false);
            self.after_reset(cx.now());
        }
    }

    /// The test takes back memory it gave to the driver: say so if the GPU
    /// can still write to it.
    ///
    /// With L2 and the MCU off nothing can, whatever the slots say. They are
    /// looked at again when the MCU starts.
    /// linux: kbase does not touch them then, `mmu_register_updateable()`
    pub fn release(&mut self, cx: &mut Ctx, pa: hw::BusAddr, len: usize) {
        if let Some(line) = self.chip.mmu.caches.dirty(pa.0, len) {
            self.chip.note(Violation::FreedBeforeFlush(line));
        }
        if self.chip.l2.off() && !self.chip.mcu_runs {
            self.chip.freed.push((pa.0, len));
        } else if let Some((slot, pa)) = self.chip.mmu.reaches(cx, pa.0, len) {
            self.chip.note(Violation::FreedWhileMapped { slot, pa });
        }
    }

    /// Is this interrupt line up? The model's vectors are 0 for
    /// [`Line::Job`], 1 for [`Line::Mmu`] and 2 for [`Line::Gpu`].
    #[must_use]
    pub fn line(&self, line: Line) -> bool {
        let block = match line {
            Line::Job => &self.chip.job,
            Line::Mmu => &self.chip.mmu.irq,
            Line::Gpu => &self.chip.gpu,
        };
        self.presence.is_present() && self.chip.rails && block.asserted()
    }

    /// Successful firmware boots.
    #[must_use]
    pub fn boots(&self) -> usize {
        self.mcu.boots
    }

    /// The global configuration in force.
    #[must_use]
    pub fn global(&self) -> Global {
        self.mcu.global
    }

    /// The group on a CSG slot.
    #[must_use]
    pub fn group(&self, slot: usize) -> Option<OnSlot> {
        let (_, space, priority) = self.mcu.state_of(slot)?;
        Some(OnSlot { space, priority })
    }

    /// Shader cores with power.
    #[must_use]
    pub fn shaders_ready(&self) -> u64 {
        self.chip.shader.ready
    }

    /// PBHA bits of the leaf last used for a page.
    #[must_use]
    pub fn pbha(&self, slot: u8, va: u64) -> Option<u8> {
        self.chip.mmu.pbha.get(&(slot, va & !0xfff)).copied()
    }

    /// Physical address and cacheability of an address, from the tables in
    /// memory.
    #[must_use]
    pub fn translate(&self, cx: &Ctx, slot: u8, va: u64) -> Option<(hw::BusAddr, bool)> {
        let t = self.chip.mmu.look(cx, &self.chip.cfg, slot, va)?;
        Some((hw::BusAddr(t.pa), t.cached))
    }

    fn block(&mut self, line: Line) -> &mut irq::Block {
        match line {
            Line::Job => &mut self.chip.job,
            Line::Mmu => &mut self.chip.mmu.irq,
            Line::Gpu => &mut self.chip.gpu,
        }
    }

    fn after_reset(&mut self, now: Instant) {
        self.chip.was_reset = false;
        self.mcu.reset(&mut self.chip, now);
    }

    fn apply_injections(&mut self, now: Instant) {
        for i in core::mem::take(&mut self.injected) {
            match i {
                Injection::LoseInterrupts(line, n) => self.block(line).lose += n,
                Injection::DelayInterrupts(line, d) => self.block(line).delay = d,
                Injection::BusFault(slot) => self.chip.bus_fault(now, slot, 0xdead_0000, 2),
                Injection::GpuIrq(bits) => self.chip.gpu.raise(now, bits),
                lasting => self.chip.injections.push(lasting),
            }
        }
    }

    /// Bits of the dword at `offset` that this silicon has.
    fn implemented(&self, offset: usize) -> u32 {
        let lacks = self.chip.cfg.unimplemented.iter();
        lacks
            .filter(|(at, _)| *at == offset)
            .fold(!0, |bits, (_, lacking)| bits & !lacking)
    }

    /// May this access go through? Notes why not.
    fn reachable(&mut self, offset: usize) -> bool {
        if !self.chip.rails {
            self.chip.note(Violation::AccessWhileOff(offset));
        } else if chip::find(offset).is_none() {
            self.chip.note(Violation::UnknownRegister(offset));
        }
        self.chip.rails
    }
}

impl DwordRegs for Model {
    fn read_dword(&mut self, cx: &mut Ctx, offset: usize) -> u32 {
        let v = match offset {
            o if o == MCU_STATUS.offset => self.mcu.status(),
            _ => self
                .chip
                .read_register(cx.now(), offset)
                .unwrap_or_default(),
        };
        v & self.implemented(offset)
    }

    fn write_dword(&mut self, cx: &mut Ctx, offset: usize, value: u32) {
        let v = value & self.implemented(offset);
        let bells = CSF_DOORBELL.offset;
        if offset >= bells {
            if v & 1 == 1 && (offset - bells).is_multiple_of(0x1_0000) {
                let n = (offset - bells) / 0x1_0000;
                self.mcu.doorbell(&mut self.chip, cx, n);
            }
            return;
        }
        if offset == JOB_IRQ_CLEAR.offset {
            self.mcu.before_irq_clear(&mut self.chip, cx);
        }
        let old = self.chip.stored(offset);
        self.chip.write_register(cx, offset, v);
        if offset == MCU_CONTROL.offset {
            self.mcu.control(&mut self.chip, cx.now(), old, v);
        }
    }
}

impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(gone) = self.presence.guard(offset, width) {
            return gone;
        }
        sim::catch_up(self, cx);
        if !self.reachable(offset) {
            return width.mask();
        }
        self.read_dwords(cx, offset, width)
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        sim::catch_up(self, cx);
        if self.reachable(offset) {
            self.write_dwords(cx, offset, width, value);
        }
        // Whatever the write set going wants to be ticked.
        sim::catch_up(self, cx);
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if !self.presence.is_present() || !self.chip.rails {
            return None;
        }
        let now = cx.now();
        self.apply_injections(now);
        loop {
            let chip = self.chip.tick(cx);
            if self.chip.was_reset {
                self.after_reset(now);
            }
            let mcu = self.mcu.tick(&mut self.chip, cx);
            let next = chip.into_iter().chain(mcu).min();
            // The firmware may have set the chip going.
            let late = self.chip.tick(cx);
            let next = next.into_iter().chain(late).min();
            if next.is_none_or(|at| at > now) {
                return next;
            }
        }
    }

    fn irq_asserted(&self) -> bool {
        !self.asserted_vectors().is_empty()
    }

    fn asserted_vectors(&self) -> Vec<u16> {
        (0..)
            .zip([Line::Job, Line::Mmu, Line::Gpu])
            .filter(|(_, line)| self.line(*line))
            .map(|(n, _)| n)
            .collect()
    }
}
