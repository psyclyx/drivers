//! Everything but the firmware: rails, reset, power, flushes, registers.

use crate::{
    Injection, ModelConfig, Violation,
    cache::{LINE, Unit},
    irq::Block,
    mmu::{Mmu, Stop},
};
use core::time::Duration;
use hw::{
    regmap::{Hit, lookup},
    time::{Instant, us},
};
use mali_csf::regs::{
    AS_COMMAND, AS_FAULTADDRESS, AS_FAULTSTATUS, AS_LOCKADDR, AS_MEMATTR, AS_STATUS, AS_TRANSCFG,
    AS_TRANSTAB, CSF_GPU_LATEST_FLUSH_ID, CSF_USER, GPU_AS_PRESENT, GPU_ASN_HASH, GPU_CMD,
    GPU_COHERENCY_PROTOCOL, GPU_CONTROL, GPU_CYCLE_COUNT, GPU_FAULT_ADDR, GPU_FAULT_STATUS, GPU_ID,
    GPU_IRQ_RAWSTAT, GPU_L2_CONFIG, GPU_L2_FEATURES, GPU_L2_PRESENT, GPU_MEM_FEATURES,
    GPU_MMU_FEATURES, GPU_SHADER_PRESENT, GPU_STATUS, GPU_TILER_PRESENT, GPU_TIMESTAMP,
    GpuFaultStatus, GpuIrq, GpuStatus, IPA_CONTROL, IPA_CONTROL_COMMAND, IPA_CONTROL_SELECT_CSHW,
    IPA_CONTROL_STATUS, IPA_CONTROL_TIMER, IPA_CONTROL_VALUE_CSHW, IPA_GPU_ACTIVE,
    IPA_GPU_ITER_ACTIVE, IPA_MCU_ACTIVE, IpaStatus, JOB_CONTROL, JOB_IRQ_RAWSTAT, L2_PWROFF,
    L2_PWRON, L2_PWRTRANS, L2_READY, L2Config, MMU_AS_STRIDE, MMU_CONTROL, MMU_IRQ_RAWSTAT,
    SHADER_PWROFF, SHADER_PWRON, SHADER_PWRTRANS, SHADER_READY, TILER_PWROFF, TILER_PWRON,
    TILER_PWRTRANS, TILER_READY, access_type, as_command, coherency, command, exception,
    ipa_command,
};
use sim::{Bus, Ctx};
use std::collections::BTreeMap;

/// Time the slots are busy inside after L2 comes on.
const WAKE_ACTIVE: Duration = us(20);

/// Power of the cores of one kind.
#[derive(Default)]
pub(crate) struct Domain {
    pub(crate) ready: u64,
    target: Option<(u64, Instant)>,
}

impl Domain {
    fn trans(&self) -> u64 {
        self.target.map_or(0, |(t, _)| t ^ self.ready)
    }

    pub(crate) fn off(&self) -> bool {
        self.ready | self.trans() == 0
    }

    /// Where it is heading.
    pub(crate) fn goal(&self) -> u64 {
        self.target.map_or(self.ready, |(t, _)| t)
    }

    pub(crate) fn go(&mut self, to: u64, at: Instant) {
        if to != self.goal() {
            self.target = Some((to, at));
        }
    }

    /// Finished a transition just now?
    fn tick(&mut self, now: Instant) -> bool {
        let Some((to, _)) = self.target.filter(|(_, at)| *at <= now) else {
            return false;
        };
        (self.ready, self.target) = (to, None);
        true
    }
}

pub(crate) struct Chip {
    pub(crate) cfg: ModelConfig,
    pub(crate) rails: bool,
    pub(crate) mmu: Mmu,
    pub(crate) gpu: Block,
    pub(crate) job: Block,
    pub(crate) l2: Domain,
    pub(crate) shader: Domain,
    pub(crate) tiler: Domain,
    /// Registers that only store.
    regs: BTreeMap<usize, u32>,
    reset: Option<Instant>,
    /// Set once a reset has finished: tells the firmware.
    pub(crate) was_reset: bool,
    flush: Option<(Instant, u32)>,
    pub(crate) latest_flush: u32,
    fault: (u32, u64),
    /// Running since then, and cycles before.
    cycles: (Option<Instant>, u64),
    pub(crate) injections: Vec<Injection>,
    /// Memory the test took back while L2 was off.
    pub(crate) freed: Vec<(u64, usize)>,
    /// The MCU's state as far as power sequencing cares.
    pub(crate) mcu_runs: bool,
    /// A changed `GLB_ALLOC_EN` awaits its acknowledgement.
    pub(crate) core_mask_change: bool,
    /// Slots of groups on CSG slots.
    pub(crate) as_in_use: u32,
    /// Time the iterators had work, and the MCU ran.
    pub(crate) busy: Duration,
    pub(crate) mcu_time: Duration,
    ipa: Ipa,
    /// What a test has instead of tiler and shader cores.
    pub(crate) cores: Option<Box<dyn crate::Cores>>,
}

/// Utilisation counters.
#[derive(Default)]
struct Ipa {
    /// Counter numbers in force, and whether the timer samples.
    select: [u8; 8],
    running: bool,
    was_reset: bool,
}

/// The register at `offset`.
pub(crate) fn find(offset: usize) -> Option<Hit> {
    [GPU_CONTROL, JOB_CONTROL, MMU_CONTROL, CSF_USER, IPA_CONTROL]
        .iter()
        .find_map(|map| lookup(map, offset))
}

/// Replace the half of `reg` that a dword write reaches.
fn merge(reg: u64, byte: usize, v: u32) -> u64 {
    let shift = byte * 8;
    reg & !(0xffff_ffff << shift) | u64::from(v) << shift
}

impl Chip {
    pub(crate) fn new(cfg: ModelConfig) -> Self {
        assert_eq!(1 << (cfg.l2_features.raw() & 0xff), LINE, "line size");
        let mut chip = Self {
            cfg,
            rails: true,
            mmu: Mmu::new(),
            freed: Vec::new(),
            gpu: Block::default(),
            job: Block::default(),
            l2: Domain::default(),
            shader: Domain::default(),
            tiler: Domain::default(),
            regs: BTreeMap::new(),
            reset: None,
            was_reset: false,
            flush: None,
            latest_flush: 1,
            fault: (0, 0),
            cycles: (None, 0),
            injections: Vec::new(),
            mcu_runs: false,
            core_mask_change: false,
            as_in_use: 0,
            busy: Duration::ZERO,
            mcu_time: Duration::ZERO,
            ipa: Ipa::default(),
            cores: None,
        };
        chip.reset_registers();
        chip
    }

    pub(crate) fn note(&mut self, v: Violation) {
        self.mmu.note(v);
    }

    /// Is this fault injected?
    pub(crate) fn has(&self, i: Injection) -> bool {
        self.injections.contains(&i)
    }

    /// Consume an injected fault.
    pub(crate) fn take(&mut self, i: Injection) -> bool {
        let at = self.injections.iter().position(|x| *x == i);
        at.map(|at| self.injections.remove(at)).is_some()
    }

    fn reset_registers(&mut self) {
        self.regs = self.cfg.reset_values.iter().copied().collect();
    }

    /// Everything a reset does. Unflushed data goes without a complaint:
    /// a reset is how work is given up.
    pub(crate) fn clear(&mut self, keep_gpu_mask: bool) {
        self.reset_registers();
        self.mmu.reset();
        self.mmu.caches.power_off();
        self.gpu.reset(keep_gpu_mask);
        self.job.reset(false);
        self.l2 = Domain::default();
        self.shader = Domain::default();
        self.tiler = Domain::default();
        self.reset = None;
        self.flush = None;
        self.fault = (0, 0);
        self.cycles = (None, 0);
        self.latest_flush = 1;
        self.core_mask_change = false;
        self.was_reset = true;
        self.ipa = Ipa {
            was_reset: true,
            ..Ipa::default()
        };
    }

    /// Finish what is due. The time of the next event, if any.
    pub(crate) fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let now = cx.now();
        if self.reset.is_some_and(|at| at <= now) {
            self.clear(true);
            self.gpu.raise(now, GpuIrq::RESET_COMPLETED.mask());
        }
        if let Some((_, payload)) = self.flush.filter(|(at, _)| *at <= now) {
            self.flush = None;
            self.mmu.caches.flush(cx.bus(), payload);
            self.gpu.raise(now, GpuIrq::CLEAN_CACHES_COMPLETED.mask());
        }
        let l2_was = self.l2.ready;
        let changed = [
            self.l2.tick(now),
            self.shader.tick(now),
            self.tiler.tick(now),
        ];
        if l2_was == 0 && self.l2.ready != 0 {
            // The slots look at their tables again.
            self.mmu.busy_inside(now + WAKE_ACTIVE);
        }
        if l2_was != 0
            && self.l2.ready == 0
            && let Some((pa, lines)) = self.mmu.caches.power_off()
        {
            self.note(Violation::LostWrites { pa, lines });
        }
        if changed.contains(&true) {
            let bits = GpuIrq::POWER_CHANGED.mask() | GpuIrq::POWER_CHANGED_ALL.mask();
            self.gpu.raise(now, bits);
        }
        let mmu = self.mmu.tick(cx.bus(), now);
        if let Some((slot, va, access)) = self.mmu.bus_fault.take() {
            self.bus_fault(now, Some(slot), va, access);
        }
        let domains = [&self.l2, &self.shader, &self.tiler].map(|d| d.target.map(|(_, at)| at));
        [
            self.reset,
            self.flush.map(|(at, _)| at),
            mmu,
            self.gpu.tick(now),
            self.job.tick(now),
        ]
        .into_iter()
        .chain(domains)
        .flatten()
        .min()
    }

    pub(crate) fn bus_fault(&mut self, now: Instant, slot: Option<u8>, addr: u64, access: u32) {
        let status = GpuFaultStatus(0)
            .with(
                GpuFaultStatus::EXCEPTION_TYPE,
                exception::GPU_BUS_FAULT.into(),
            )
            .with(GpuFaultStatus::ACCESS_TYPE, access)
            .with(GpuFaultStatus::ADDRESS_VALID, 1)
            .with(GpuFaultStatus::JASID_VALID, slot.is_some().into())
            .with(GpuFaultStatus::JASID, slot.unwrap_or(0).into());
        self.fault = (status.raw(), addr);
        self.gpu.raise(now, GpuIrq::FAULT.mask());
    }

    // --- Memory through an address space -------------------------------

    /// Pieces of a virtual range by page.
    fn pages(va: u64, len: usize) -> impl Iterator<Item = (u64, usize, usize)> {
        let mut done = 0;
        core::iter::from_fn(move || {
            (done < len).then(|| {
                let at = va + done as u64;
                let n = (len - done).min((0x1000 - at % 0x1000) as usize);
                done += n;
                (at, done - n, n)
            })
        })
    }

    pub(crate) fn read(
        &mut self,
        cx: &mut Ctx,
        slot: u8,
        unit: Unit,
        va: u64,
        dst: &mut [u8],
    ) -> Result<(), Stop> {
        self.get(cx, slot, unit, va, dst, access_type::READ)
    }

    /// The same for what a shader core runs.
    pub(crate) fn fetch(
        &mut self,
        cx: &mut Ctx,
        slot: u8,
        va: u64,
        dst: &mut [u8],
    ) -> Result<(), Stop> {
        self.get(cx, slot, Unit::Core, va, dst, access_type::EXECUTE)
    }

    fn get(
        &mut self,
        cx: &mut Ctx,
        slot: u8,
        unit: Unit,
        va: u64,
        dst: &mut [u8],
        access: u32,
    ) -> Result<(), Stop> {
        self.powered()?;
        let now = cx.now();
        for (at, done, n) in Self::pages(va, dst.len()) {
            let bus = cx.bus();
            let mmu = &mut self.mmu;
            let t = mmu.translate(bus, &self.cfg, now, slot, unit, at, access)?;
            let dst = &mut dst[done..done + n];
            if mmu.caches.read(bus, unit, t.cached, t.pa, dst).is_err() {
                self.bus_fault(now, Some(slot), at, access);
                return Err(Stop::Terminated);
            }
        }
        Ok(())
    }

    /// Returns whether the write went to a cache.
    pub(crate) fn write(
        &mut self,
        cx: &mut Ctx,
        slot: u8,
        unit: Unit,
        va: u64,
        src: &[u8],
    ) -> Result<bool, Stop> {
        self.powered()?;
        let now = cx.now();
        let mut cached = false;
        for (at, done, n) in Self::pages(va, src.len()) {
            let bus = cx.bus();
            let mmu = &mut self.mmu;
            let t = mmu.translate(bus, &self.cfg, now, slot, unit, at, 3)?;
            cached |= t.cached;
            let src = &src[done..done + n];
            if mmu.caches.write(bus, unit, t.cached, t.pa, src).is_err() {
                self.bus_fault(now, Some(slot), at, 3);
                return Err(Stop::Terminated);
            }
        }
        Ok(cached)
    }

    fn powered(&self) -> Result<(), Stop> {
        if self.l2.ready == 0 {
            Err(Stop::Terminated)
        } else {
            Ok(())
        }
    }

    // --- Registers -----------------------------------------------------

    pub(crate) fn time_ticks(d: Duration, hz: u64) -> u64 {
        (d.as_nanos() * u128::from(hz) / 1_000_000_000) as u64
    }

    fn cycle_count(&self, now: Instant) -> u64 {
        let run = self.cycles.0.map_or(Duration::ZERO, |since| now - since);
        self.cycles.1 + Self::time_ticks(run, self.cfg.gpu_hz)
    }

    fn status(&self) -> GpuStatus {
        let moving = self.l2.trans() | self.shader.trans() | self.tiler.trans();
        GpuStatus(0)
            .with(GpuStatus::ACTIVE, (self.as_in_use != 0).into())
            .with(GpuStatus::PWR_ACTIVE, (moving != 0).into())
    }

    /// The dword at `offset`. `None`: not here.
    pub(crate) fn read_register(&self, now: Instant, offset: usize) -> Option<u32> {
        let hit = find(offset)?;
        let at = hit.reg.offset;
        let half = |v: u64| (v >> (8 * hit.byte)) as u32;
        if (GPU_IRQ_RAWSTAT.offset..GPU_CMD.offset).contains(&at) {
            return Some(self.gpu.read(at - GPU_IRQ_RAWSTAT.offset));
        }
        if (JOB_IRQ_RAWSTAT.offset..JOB_IRQ_RAWSTAT.offset + 16).contains(&at) {
            return Some(self.job.read(at - JOB_IRQ_RAWSTAT.offset));
        }
        if (MMU_IRQ_RAWSTAT.offset..MMU_IRQ_RAWSTAT.offset + 16).contains(&at) {
            return Some(self.mmu.irq.read(at - MMU_IRQ_RAWSTAT.offset));
        }
        if (AS_TRANSTAB.offset..AS_TRANSTAB.offset + MMU_AS_STRIDE).contains(&at) {
            let slot = &self.mmu.slots[hit.index];
            return Some(match at {
                o if o == AS_TRANSTAB.offset => half(slot.transtab),
                o if o == AS_MEMATTR.offset => half(slot.memattr),
                o if o == AS_LOCKADDR.offset => half(slot.lockaddr),
                o if o == AS_TRANSCFG.offset => half(slot.transcfg),
                o if o == AS_FAULTSTATUS.offset => slot.fault_status,
                o if o == AS_FAULTADDRESS.offset => half(slot.fault_address),
                o if o == AS_STATUS.offset => self.mmu.status(hit.index as u8, now).raw(),
                _ => 0,
            });
        }
        let cfg = &self.cfg;
        Some(match at {
            o if o == GPU_ID.offset => cfg.gpu_id.raw(),
            o if o == GPU_L2_FEATURES.offset => cfg.l2_features.raw(),
            o if o == GPU_MEM_FEATURES.offset => cfg.mem_features.raw(),
            o if o == GPU_MMU_FEATURES.offset => cfg.mmu_features.raw(),
            o if o == GPU_AS_PRESENT.offset => cfg.as_present,
            o if o == GPU_SHADER_PRESENT.offset => half(cfg.shader_present),
            o if o == GPU_TILER_PRESENT.offset => half(cfg.tiler_present),
            o if o == GPU_L2_PRESENT.offset => half(cfg.l2_present),
            o if o == GPU_STATUS.offset => self.status().raw(),
            o if o == GPU_FAULT_STATUS.offset => self.fault.0,
            o if o == GPU_FAULT_ADDR.offset => half(self.fault.1),
            o if o == GPU_CYCLE_COUNT.offset => half(self.cycle_count(now)),
            o if o == GPU_TIMESTAMP.offset => {
                half(Self::time_ticks(now - Instant::ZERO, cfg.timestamp_hz))
            }
            o if o == L2_READY.offset => half(self.l2.ready),
            o if o == L2_PWRTRANS.offset => half(self.l2.trans()),
            o if o == SHADER_READY.offset => half(self.shader.ready),
            o if o == SHADER_PWRTRANS.offset => half(self.shader.trans()),
            o if o == TILER_READY.offset => half(self.tiler.ready),
            o if o == TILER_PWRTRANS.offset => half(self.tiler.trans()),
            o if o == CSF_GPU_LATEST_FLUSH_ID.offset => self.latest_flush,
            o if o == IPA_CONTROL_STATUS.offset => IpaStatus(0)
                .with(IpaStatus::RESET, self.ipa.was_reset.into())
                .with(IpaStatus::TIMER_ENABLED, self.ipa.running.into())
                .raw(),
            o if o == IPA_CONTROL_VALUE_CSHW.offset => half(self.ipa_count(hit.index)),
            _ => *self.regs.get(&offset).unwrap_or(&0),
        })
    }

    fn ipa_count(&self, index: usize) -> u64 {
        if !self.ipa.running {
            return 0;
        }
        let cycles = |d| Self::time_ticks(d, self.cfg.gpu_hz);
        match self.ipa.select[index] {
            IPA_GPU_ITER_ACTIVE => cycles(self.busy),
            IPA_MCU_ACTIVE => cycles(self.mcu_time),
            // The erratum: it misses part of the work.
            IPA_GPU_ACTIVE => cycles(self.busy) / 2,
            _ => 0,
        }
    }

    fn ipa_command(&mut self, v: u32) {
        match v {
            ipa_command::APPLY => {
                let select = IPA_CONTROL_SELECT_CSHW.offset;
                let [lo, hi] = [select, select + 4].map(|o| u64::from(self.stored(o)));
                self.ipa.select = (lo | hi << 32).to_le_bytes();
                self.ipa.running = self.stored(IPA_CONTROL_TIMER.offset) != 0;
            }
            ipa_command::RESET_ACK => self.ipa.was_reset = false,
            _ => {}
        }
    }

    pub(crate) fn stored(&self, offset: usize) -> u32 {
        *self.regs.get(&offset).unwrap_or(&0)
    }

    pub(crate) fn store(&mut self, offset: usize, v: u32) {
        self.regs.insert(offset, v);
    }

    /// Write the dword at `offset`, which [`find`] knows.
    pub(crate) fn write_register(&mut self, cx: &mut Ctx, offset: usize, v: u32) {
        let Some(hit) = find(offset) else { return };
        let (at, now) = (hit.reg.offset, cx.now());
        let set = u64::from(v) << (8 * hit.byte);
        if (GPU_IRQ_RAWSTAT.offset..GPU_CMD.offset).contains(&at) {
            self.gpu.write(at - GPU_IRQ_RAWSTAT.offset, v);
            return;
        }
        if (JOB_IRQ_RAWSTAT.offset..JOB_IRQ_RAWSTAT.offset + 16).contains(&at) {
            self.job.write(at - JOB_IRQ_RAWSTAT.offset, v);
            return;
        }
        if (MMU_IRQ_RAWSTAT.offset..MMU_IRQ_RAWSTAT.offset + 16).contains(&at) {
            self.mmu.irq.write(at - MMU_IRQ_RAWSTAT.offset, v);
            return;
        }
        if (AS_TRANSTAB.offset..AS_TRANSTAB.offset + MMU_AS_STRIDE).contains(&at) {
            self.write_slot(now, hit.index as u8, at, hit.byte, v);
            return;
        }
        let power = self.cfg.latency.power;
        match at {
            o if o == GPU_CMD.offset => self.gpu_command(now, v),
            o if o == IPA_CONTROL_COMMAND.offset => self.ipa_command(v),
            o if o == L2_PWRON.offset => self.l2_on(now, set & self.cfg.l2_present),
            o if o == L2_PWROFF.offset => {
                let to = self.l2.goal() & !set;
                if self.mcu_runs && to == 0 && self.l2.goal() != 0 {
                    self.note(Violation::L2OffWhileMcuRuns);
                }
                if !self.has(Injection::HangL2) {
                    self.l2.go(to, now + power);
                }
            }
            o if [
                SHADER_PWRON.offset,
                SHADER_PWROFF.offset,
                TILER_PWRON.offset,
                TILER_PWROFF.offset,
            ]
            .contains(&o) =>
            {
                if set != 0 {
                    self.note(Violation::HostCorePower);
                }
            }
            o if o == GPU_L2_CONFIG.offset || o == GPU_ASN_HASH.offset => {
                if self.l2.off() {
                    self.store(offset, v);
                } else if self.stored(offset) != v {
                    self.note(Violation::L2ConfigWhileOn);
                }
            }
            _ => self.store(offset, v),
        }
    }

    fn l2_on(&mut self, now: Instant, cores: u64) {
        if self.has(Injection::HangL2) || cores & !self.l2.goal() == 0 {
            return;
        }
        if let Some(want) = self.cfg.l2_hash {
            let hash = [0, 1, 2].map(|i| self.stored(GPU_ASN_HASH.offset + 4 * i));
            let enabled =
                L2Config(self.stored(GPU_L2_CONFIG.offset)).is_set(L2Config::ASN_HASH_ENABLE);
            if hash != want || !enabled {
                self.note(Violation::L2Hash);
            }
        }
        if self.stored(GPU_COHERENCY_PROTOCOL.offset) != coherency::NONE {
            self.note(Violation::CoherencyProtocol);
        }
        self.l2
            .go(self.l2.goal() | cores, now + self.cfg.latency.power);
    }

    fn gpu_command(&mut self, now: Instant, v: u32) {
        let latency = self.cfg.latency;
        let (code, payload) = (v & 0xff, v >> 8);
        match code {
            1 if payload == 1 || payload == 2 => {
                if self.gpu.mask & GpuIrq::RESET_COMPLETED.mask() == 0 {
                    self.note(Violation::ResetIrqMasked);
                }
                let soft = payload == 1 && self.has(Injection::HangSoftReset);
                if !soft && !self.has(Injection::HangReset) {
                    self.reset = Some(now + latency.reset);
                }
            }
            3 if payload & 1 == 1 => {
                if self.cycles.0.is_none() {
                    self.cycles.0 = Some(now);
                }
            }
            3 => self.cycles = (None, self.cycle_count(now)),
            4 => {
                if self.l2.ready == 0 {
                    self.note(Violation::FlushWhileL2Off);
                    return;
                }
                if self.flush.is_some() {
                    self.note(Violation::OverlappingFlush);
                    return;
                }
                if self.gpu.raw & GpuIrq::CLEAN_CACHES_COMPLETED.mask() != 0 {
                    self.note(Violation::StaleFlushCompletion);
                }
                let at = if self.has(Injection::HangFlush) {
                    // Far enough that only a reset ends it.
                    now + Duration::from_secs(1 << 20)
                } else {
                    now + latency.flush
                };
                self.flush = Some((at, payload));
                self.count_flush(payload);
            }
            7 => self.fault = (0, 0),
            _ => {}
        }
    }

    /// Advance `LATEST_FLUSH` if the flush drops everything a stream could
    /// read stale.
    pub(crate) fn count_flush(&mut self, payload: u32) {
        let both = command::CACHE_INV | command::CACHE_INV << 4;
        if payload & both == both {
            // 24 bits, and never zero.
            self.latest_flush = self.latest_flush % 0xff_ffff + 1;
        }
    }

    fn write_slot(&mut self, now: Instant, n: u8, at: usize, byte: usize, v: u32) {
        if self.cfg.as_present & 1 << n == 0 {
            return;
        }
        let slot = &mut self.mmu.slots[usize::from(n)];
        match at {
            o if o == AS_TRANSTAB.offset => slot.transtab = merge(slot.transtab, byte, v),
            o if o == AS_MEMATTR.offset => slot.memattr = merge(slot.memattr, byte, v),
            o if o == AS_LOCKADDR.offset => slot.lockaddr = merge(slot.lockaddr, byte, v),
            o if o == AS_TRANSCFG.offset => slot.transcfg = merge(slot.transcfg, byte, v),
            o if o == AS_COMMAND.offset => self.as_command(now, n, v),
            _ => {}
        }
    }

    fn as_command(&mut self, now: Instant, n: u8, command: u32) {
        if self.l2.ready == 0 || self.l2.trans() != 0 {
            self.note(Violation::MmuWhileL2Off(n));
            return;
        }
        if self.core_mask_change {
            self.note(Violation::MmuDuringCoreMaskChange(n));
        }
        let slot = &self.mmu.slots[usize::from(n)];
        let releases = [as_command::UNLOCK, as_command::FLUSH_PT].contains(&command);
        if releases && slot.locked() && self.shader.trans() != 0 {
            self.note(Violation::UnlockDuringCoreTransition(n));
        }
        if command == as_command::UPDATE {
            let slot = &self.mmu.slots[usize::from(n)];
            if n == 0 && self.mcu_runs {
                self.note(Violation::As0WhileMcuRuns);
            } else if self.as_in_use & 1 << n != 0 && slot.retargeted() {
                self.note(Violation::AsReusedOnSlot(n));
            }
        }
        if self.take(Injection::StickAs(n)) {
            self.mmu.slots[usize::from(n)].stuck = true;
        }
        let at = now + self.cfg.latency.mmu;
        self.mmu.command(n, command, at);
    }

    /// Bytes of a virtual range in memory and in the GPU's caches are the
    /// same.
    pub(crate) fn flushed(&self, bus: &Bus, slot: u8, va: u64, len: usize) -> bool {
        Self::pages(va, len).all(|(at, _, n)| {
            self.mmu
                .look(bus, &self.cfg, slot, at)
                .is_none_or(|t| self.mmu.caches.dirty(t.pa, n).is_none())
        })
    }
}
