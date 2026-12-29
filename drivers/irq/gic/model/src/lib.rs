//! # halos-gic-model
//!
//! A software Arm GIC implementing [`sim::Device`], derived from the
//! GICv3/v4 architecture specification (IHI 0069) and the GICv2
//! specification (IHI 0048), and checked against QEMU's `hw/intc/arm_gicv3*`
//! and `hw/intc/arm_gic.c`:
//!
//! * **GICv3**: the distributor at offset 0 (`GICD_*`, affinity routing
//!   through `GICD_IROUTER`), one redistributor per PE from
//!   [`REDIST_BASE`] (`RD_base` with `GICR_WAKER`/`GICR_TYPER`/`RWP`,
//!   `SGI_base` with the PE's SGI/PPI banks), and the system-register CPU
//!   interface reached through [`ModelCpuIf`], which implements
//!   [`gic::CpuIf`];
//! * **GICv2**: the distributor at offset 0 with the SGI/PPI banks banked
//!   per CPU (select with [`GicModel::set_current_cpu`]), `ITARGETSR`
//!   routing, `GICD_SGIR`, and the CPU interface at [`CPU_IF_BASE`];
//! * delivery: the highest-priority (lowest value, then lowest INTID)
//!   pending, enabled, inactive Group 1 interrupt below the priority mask
//!   and the running priority is signalled to its PE; acknowledge makes it
//!   active, EOI drops priority, deactivation (EOI mode 0 or `DIR`) ends it;
//!   level interrupts stay pending while their line is high;
//! * the non-secure priority views: with two security states the CPU sees
//!   a distributor priority `p` as `0x80 | p >> 1`, and with Group 0 owned
//!   by EL3 the `PMR` reads and writes are shifted the same way;
//! * `RWP` and `GICR_WAKER.ChildrenAsleep` settle after a configurable
//!   delay of virtual time, so the driver's bounded waits are exercised;
//! * fault injection ([`Fault`]): `RWP` stuck, a redistributor that never
//!   wakes, `ICC_SRE_EL1.SRE` locked off, a secure PPI whose `ICFGR` is
//!   read-only; [`GicModel::vanish`].
//!
//! Simplifications: one security state seen from non-secure EL1 (Group 0
//! interrupts are never signalled), no binary-point preemption grouping
//! (a higher priority always preempts), no LPIs/ITS, no extended ranges.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::time::Duration;

use gic::regs::bank::{
    ICACTIVER, ICENABLER, ICFGR, ICPENDR, IGROUPR, IPRIORITYR, ISACTIVER, ISENABLER, ISPENDR,
    ITARGETSR,
};
use gic::regs::{IccCtlr, IccSre, Sgi1r, gicc, gicd, gicr, gicv2};
use hw::regmap::{RegMap, lookup};

/// Where an access lands in one of the driver's maps: the row's offset (a
/// `regs::bank` constant for the interrupt banks, a `Reg` offset
/// otherwise), the array element and the byte within it. The model
/// decodes every banked range this way, so the bank sizes and strides are
/// the driver's `array(count, stride)` rows, not its own arithmetic.
#[derive(Debug, Clone, Copy)]
struct At {
    row: usize,
    index: usize,
    byte: usize,
}

fn at(map: RegMap, off: usize) -> Option<At> {
    lookup(map, off).map(|h| At {
        row: h.reg.offset,
        index: h.index,
        byte: h.byte,
    })
}

/// An offset in the interrupt banks the distributor and the
/// redistributor's `SGI_base` frame share, decoded with the `GICD` map
/// (`GICV2_DIST` has the same bank rows).
fn bank_at(off: usize) -> Option<At> {
    at(gicd::GICD, off)
}

/// `GIC_DIST_TARGET` on GICv2: the INTID of the first byte at `off`.
fn itargets_at(off: usize) -> Option<usize> {
    at(gicv2::GICV2_DIST, off)
        .filter(|a| a.row == ITARGETSR)
        .map(|a| a.index * 4 + a.byte)
}

/// `GICD_ICLAR<n>`: the register.
fn iclar_at(off: usize) -> Option<usize> {
    at(gicd::GICD, off)
        .filter(|a| a.row == gicd::ICLAR.offset)
        .map(|a| a.index)
}

/// `GICD_IROUTER<n>`: the INTID and whether `off` is the upper word.
fn irouter_at(off: usize) -> Option<(usize, bool)> {
    at(gicd::GICD, off)
        .filter(|a| a.row == gicd::IROUTER.offset)
        .map(|a| (a.index, a.byte >= 4))
}
use gic::partition::Cpu as Affinity;
use gic::wire::affinity::sgi1r_targets;
use hw::Instant;
use sim::regfile::DwordRegs;
use sim::{Ctx, Device, Presence, Sim, Width};

/// Offset of the first redistributor frame (QEMU virt: `0x080a0000` for a
/// distributor at `0x08000000`).
pub const REDIST_BASE: usize = 0xa_0000;
/// Bytes per GICv3 redistributor (`RD_base` + `SGI_base`).
pub const REDIST_STRIDE: usize = 0x2_0000;
/// Offset of the GICv2 CPU interface (QEMU virt: `0x08010000`).
pub const CPU_IF_BASE: usize = 0x1_0000;
/// Size of the GICv2 CPU interface region.
pub const CPU_IF_LEN: usize = 0x2000;

/// The model's register window: the distributor, then the GICv2 CPU
/// interface or the GICv3 redistributors.
fn window(cfg: &ModelConfig) -> usize {
    (REDIST_BASE + cfg.cpus * REDIST_STRIDE).max(CPU_IF_BASE + CPU_IF_LEN)
}

/// Which architecture.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Version {
    /// GICv2: memory-mapped CPU interface, `ITARGETSR`.
    V2,
    /// GICv3: redistributors, system-register CPU interface, `IROUTER`.
    V3,
}

/// What the model is built as.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// Architecture.
    pub version: Version,
    /// Processing elements (1..=8). PE `n` defaults to affinity `n`
    /// (Aff0). See [`GicModel::with_affinities`] for clustered CPUs.
    pub cpus: usize,
    /// `GICD_TYPER.ITLinesNumber`: `32 × (n + 1)` interrupt lines.
    pub it_lines: u32,
    /// `GICD_IIDR`.
    pub iidr: u32,
    /// Implemented priority bits (4..=8).
    pub pribits: u32,
    /// `GICD_CTLR.DS` reads as one (no security extension, as on QEMU's
    /// virt without EL3). When `false` the GIC has two security states.
    pub security_disabled: bool,
    /// Whether `GICD_CTLR.DS` can be written to one (an RK3399-style
    /// insecure integration).
    pub ds_writable: bool,
    /// Group 0 is visible to non-secure EL1 (no EL3, or `SCR_EL3.FIQ`
    /// clear). When `false`, `PMR` accesses use the shifted non-secure view.
    pub group0_owned: bool,
    /// `ICC_CTLR_EL1.RSS` and `GICD_TYPER.RSS`.
    pub rss: bool,
    /// `GICD_TYPER2.nASSGIcap`.
    pub nassgi_cap: bool,
    /// Virtual time a register write takes to settle (`RWP` stays set).
    pub rwp_delay: Duration,
    /// Virtual time `ChildrenAsleep` takes to follow `ProcessorSleep`.
    pub waker_delay: Duration,
}

impl Default for ModelConfig {
    /// QEMU virt with `gic-version=3` (`GICD_IIDR` 0x0000043b), one PE,
    /// 288 lines, five priority bits, no EL3.
    fn default() -> Self {
        Self {
            version: Version::V3,
            cpus: 1,
            it_lines: 8,
            iidr: 0x0000_043b,
            pribits: 5,
            security_disabled: true,
            ds_writable: false,
            group0_owned: true,
            rss: false,
            nassgi_cap: false,
            rwp_delay: Duration::from_micros(3),
            waker_delay: Duration::from_micros(5),
        }
    }
}

impl ModelConfig {
    /// QEMU virt's default GICv2 (`cortex-a15-gic`).
    #[must_use]
    pub fn gicv2() -> Self {
        Self {
            version: Version::V2,
            iidr: 0x0200_043b,
            ..Self::default()
        }
    }
}

/// A fault to inject.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// `GICD_CTLR.RWP` and every `GICR_CTLR.RWP` never clear.
    RwpStuck,
    /// The redistributor of this PE never wakes (`ChildrenAsleep` stays set).
    WakerStuck(usize),
    /// Ignore writes to ProcessorSleep without interrupting an ongoing
    /// power transition. A powered PE then reports no writable PM control.
    WakerReadOnly(usize),
    /// `ICC_SRE_EL1.SRE` cannot be set (disabled at EL2).
    SreLocked,
    /// This PPI's trigger is fixed (a secure or hard-wired interrupt).
    FixedPpiConfig(u32),
}

#[derive(Debug, Clone, Copy, Default)]
struct Irq {
    enabled: bool,
    latch: bool,
    line: bool,
    active: bool,
    group1: bool,
    edge: bool,
    prio: u8,
    /// GICv2 SGI source (`GICC_IAR.CPUID`).
    source: u8,
}

impl Irq {
    fn pending(self) -> bool {
        self.latch || (!self.edge && self.line)
    }
}

#[derive(Debug, Clone, Default)]
struct Cpu {
    private: [Irq; 32],
    // GICv3 redistributor.
    // `GICR_CTLR.DPG1NS`, and the class firmware gave the PE.
    not_shared: bool,
    class: u32,
    waker_sleep: bool,
    waker_read_only: bool,
    waker_settle: Option<Instant>,
    rd_rwp_until: Instant,
    // CPU interface.
    sre: bool,
    pmr: u8,
    bpr1: u32,
    eoimode: bool,
    igrpen1: bool,
    /// Priorities of acknowledged, not yet priority-dropped interrupts.
    running: Vec<u8>,
    ap0r: [u32; 4],
    ap1r: [u32; 4],
    // GICv2 CPU interface.
    gicc_ctlr: u32,
}

/// The GIC.
#[derive(Debug, Clone)]
pub struct GicModel {
    cfg: ModelConfig,
    now: Instant,
    gicd_ctlr: u32,
    rwp_until: Instant,
    spis: Vec<Irq>,
    irouter: Vec<u64>,
    // `GICD_ICLAR<n>`, also for the virtual form.
    iclar: [u32; 64],
    itargets: Vec<u8>,
    cpus: Vec<Cpu>,
    affinities: Vec<Affinity>,
    current: usize,
    rwp_stuck: bool,
    waker_stuck: Vec<bool>,
    sre_locked: bool,
    fixed_ppi: Vec<u32>,
    bus: Presence,
    /// Every system-register write: (register name, value).
    sysreg_writes: Vec<(&'static str, u64)>,
    acks: u32,
}

impl GicModel {
    /// A GIC out of reset: everything disabled, Group 0, priority 0;
    /// redistributors asleep.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        assert!((1..=8).contains(&cfg.cpus), "1..=8 PEs");
        assert!((4..=8).contains(&cfg.pribits), "4..=8 priority bits");
        let lines = ((cfg.it_lines + 1) * 32).min(1020) as usize;
        let mut cpus = vec![
            Cpu {
                waker_sleep: true,
                waker_read_only: false,
                ..Cpu::default()
            };
            cfg.cpus
        ];
        for c in &mut cpus {
            for (i, irq) in c.private.iter_mut().enumerate() {
                irq.edge = i < 16;
            }
        }
        Self {
            cfg,
            now: Instant::ZERO,
            gicd_ctlr: 0,
            rwp_until: Instant::ZERO,
            spis: vec![Irq::default(); lines - 32],
            irouter: vec![0; lines - 32],
            iclar: [0; 64],
            itargets: vec![0; lines - 32],
            cpus,
            affinities: (0..cfg.cpus)
                .map(|cpu| Affinity::from_mpidr(cpu as u64))
                .collect(),
            current: 0,
            rwp_stuck: false,
            waker_stuck: vec![false; cfg.cpus],
            sre_locked: false,
            fixed_ppi: Vec::new(),
            bus: Presence::new(window(&cfg)),
            sysreg_writes: Vec::new(),
            acks: 0,
        }
    }
    /// Build a GICv3 with one routing affinity per PE in redistributor order.
    /// PE numbers still index the model's line and CPU-interface methods.
    /// Reject missing, extra or duplicated identities.
    #[must_use]
    pub fn with_affinities(cfg: ModelConfig, cpus: &[Affinity]) -> Option<Self> {
        if cfg.version != Version::V3
            || cpus.len() != cfg.cpus
            || !(1..=8).contains(&cfg.cpus)
            || cpus.iter().enumerate().any(|(i, a)| cpus[..i].contains(a))
        {
            return None;
        }
        let mut model = Self::new(cfg);
        model.affinities.copy_from_slice(cpus);
        Some(model)
    }

    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Inject a fault.
    pub fn inject(&mut self, fault: Fault) {
        match fault {
            Fault::RwpStuck => self.rwp_stuck = true,
            Fault::WakerStuck(c) => self.waker_stuck[c] = true,
            Fault::WakerReadOnly(c) => self.cpus[c].waker_read_only = true,
            Fault::SreLocked => self.sre_locked = true,
            Fault::FixedPpiConfig(i) => self.fixed_ppi.push(i),
        }
    }
    /// Remove the GIC from the bus: every read returns all ones.
    pub fn vanish(&mut self) {
        self.bus.vanish();
    }
    /// GICv2: which CPU's banked registers MMIO accesses see.
    pub fn set_current_cpu(&mut self, cpu: usize) {
        self.current = cpu;
    }
    /// Drive interrupt line `intid` (a PPI of `cpu`, or an SPI; `cpu` is
    /// ignored for SPIs). A rising edge latches an edge-triggered interrupt.
    pub fn set_line(&mut self, cpu: usize, intid: u32, level: bool) {
        if let Some(irq) = self.irq_mut(cpu, intid) {
            if level && !irq.line && irq.edge {
                irq.latch = true;
            }
            irq.line = level;
        }
    }
    /// A rising then falling edge on `intid`.
    pub fn pulse(&mut self, cpu: usize, intid: u32) {
        self.set_line(cpu, intid, true);
        self.set_line(cpu, intid, false);
    }
    /// Is `intid` pending for `cpu`?
    #[must_use]
    pub fn is_pending(&self, cpu: usize, intid: u32) -> bool {
        self.irq(cpu, intid).is_some_and(|i| i.pending())
    }
    /// Is `intid` active for `cpu`?
    #[must_use]
    pub fn is_active(&self, cpu: usize, intid: u32) -> bool {
        self.irq(cpu, intid).is_some_and(|i| i.active)
    }
    /// Is `intid` enabled for `cpu`?
    #[must_use]
    pub fn is_enabled(&self, cpu: usize, intid: u32) -> bool {
        self.irq(cpu, intid).is_some_and(|i| i.enabled)
    }
    /// The priority byte programmed for `intid`.
    #[must_use]
    pub fn priority(&self, cpu: usize, intid: u32) -> u8 {
        self.irq(cpu, intid).map_or(0, |i| i.prio)
    }
    /// Is `intid` Group 1?
    #[must_use]
    pub fn is_group1(&self, cpu: usize, intid: u32) -> bool {
        self.irq(cpu, intid).is_some_and(|i| i.group1)
    }
    /// The PE's IRQ line: something is deliverable to it.
    #[must_use]
    pub fn irq_line(&self, cpu: usize) -> bool {
        self.highest_pending(cpu).is_some()
    }
    /// Every system-register write so far, in order.
    #[must_use]
    pub fn sysreg_writes(&self) -> &[(&'static str, u64)] {
        &self.sysreg_writes
    }
    /// Forget the recorded system-register writes.
    pub fn clear_sysreg_writes(&mut self) {
        self.sysreg_writes.clear();
    }
    /// Interrupts acknowledged so far.
    #[must_use]
    pub fn acks(&self) -> u32 {
        self.acks
    }
    /// `GICD_CTLR` as stored.
    #[must_use]
    pub fn gicd_ctlr(&self) -> u32 {
        self.gicd_ctlr
    }
    /// Secure firmware puts a PE in class 0 or 1.
    pub fn set_cpu_class(&mut self, cpu: usize, class: u32) {
        self.cpus[cpu].class = class;
    }
    /// The routing of SPI `intid` (`GICD_IROUTER`).
    #[must_use]
    pub fn irouter(&self, intid: u32) -> u64 {
        self.irouter[(intid - 32) as usize]
    }
    /// The PE's running priority (`0xff` when idle).
    #[must_use]
    pub fn running_priority(&self, cpu: usize) -> u8 {
        self.cpus[cpu].running.iter().copied().min().unwrap_or(0xff)
    }

    fn lines(&self) -> u32 {
        self.spis.len() as u32 + 32
    }
    fn irq(&self, cpu: usize, intid: u32) -> Option<&Irq> {
        match intid {
            0..=31 => self.cpus.get(cpu).map(|c| &c.private[intid as usize]),
            _ => self.spis.get((intid - 32) as usize),
        }
    }
    fn irq_mut(&mut self, cpu: usize, intid: u32) -> Option<&mut Irq> {
        match intid {
            0..=31 => self
                .cpus
                .get_mut(cpu)
                .map(|c| &mut c.private[intid as usize]),
            _ => self.spis.get_mut((intid - 32) as usize),
        }
    }
    fn prio_mask(&self) -> u8 {
        (0xffu32 << (8 - self.cfg.pribits)) as u8
    }
    /// The priority the CPU interface compares for a Group 1 interrupt
    /// programmed with `p` (the non-secure view with two security states).
    fn cpu_prio(&self, p: u8) -> u8 {
        let p = p & self.prio_mask();
        if self.security_disabled() {
            p
        } else {
            0x80 | (p >> 1)
        }
    }
    fn security_disabled(&self) -> bool {
        self.cfg.security_disabled || self.gicd_ctlr & (1 << 6) != 0
    }
    fn v3(&self) -> bool {
        self.cfg.version == Version::V3
    }
    fn group1_enabled(&self, cpu: usize) -> bool {
        let c = &self.cpus[cpu];
        if self.v3() {
            // ARE_NS and EnableGrp1NS (bit 1; bit 0 with DS).
            self.gicd_ctlr & (1 << 4) != 0 && self.gicd_ctlr & 0b11 != 0 && c.igrpen1
        } else {
            self.gicd_ctlr & 1 != 0 && c.gicc_ctlr & 1 != 0
        }
    }
    fn targets(&self, cpu: usize, spi: usize) -> bool {
        if self.v3() {
            let r = self.irouter[spi];
            if r & (1 << 31) != 0 {
                // 1-of-N: the lowest-numbered PE that may take it.
                let intid = spi + 32;
                let out = self.iclar[intid / 16] >> (intid % 16 * 2);
                let may = |c: &Cpu| c.igrpen1 && !c.not_shared && out >> c.class & 1 == 0;
                self.cpus.iter().position(may) == Some(cpu)
            } else {
                r & 0xff_00ff_ffff == self.affinities[cpu].affinity()
            }
        } else {
            self.itargets[spi] & (1 << cpu) != 0
        }
    }
    fn pmr(&self, cpu: usize) -> u8 {
        self.cpus[cpu].pmr
    }
    /// The INTID and CPU-view priority to signal to `cpu`, if any.
    fn highest_pending(&self, cpu: usize) -> Option<(u32, u8)> {
        if !self.bus.is_present() || !self.group1_enabled(cpu) {
            return None;
        }
        let limit = self.pmr(cpu).min(self.running_priority(cpu));
        let v3 = self.v3();
        let mut best: Option<(u32, u8)> = None;
        let mut consider = |intid: u32, irq: &Irq| {
            // GICv2 without security extensions signals both groups as IRQ.
            if irq.enabled && (irq.group1 || !v3) && !irq.active && irq.pending() {
                let p = self.cpu_prio(irq.prio);
                if p < limit && best.is_none_or(|(_, bp)| p < bp) {
                    best = Some((intid, p));
                }
            }
        };
        for (i, irq) in self.cpus[cpu].private.iter().enumerate() {
            consider(i as u32, irq);
        }
        for (i, irq) in self.spis.iter().enumerate() {
            if self.targets(cpu, i) {
                consider(i as u32 + 32, irq);
            }
        }
        best
    }

    fn acknowledge(&mut self, cpu: usize) -> u32 {
        let Some((intid, p)) = self.highest_pending(cpu) else {
            return 1023;
        };
        self.acks += 1;
        let irq = self.irq_mut(cpu, intid).expect("pending irq exists");
        irq.latch = false;
        irq.active = true;
        let source = u32::from(irq.source);
        self.cpus[cpu].running.push(p);
        if !self.v3() && intid < 16 {
            intid | (source << 10)
        } else {
            intid
        }
    }
    fn priority_drop(&mut self, cpu: usize) {
        let r = &mut self.cpus[cpu].running;
        if let Some((i, _)) = r.iter().enumerate().min_by_key(|&(_, p)| *p) {
            r.remove(i);
        }
    }
    fn deactivate(&mut self, cpu: usize, intid: u32) {
        if let Some(irq) = self.irq_mut(cpu, intid & 0x3ff) {
            irq.active = false;
        }
    }
    fn end_of_interrupt(&mut self, cpu: usize, intid: u32, split: bool) {
        self.priority_drop(cpu);
        if !split {
            self.deactivate(cpu, intid);
        }
    }
    fn raise_sgi(&mut self, target: usize, intid: u32, source: usize) {
        if let Some(irq) = self
            .cpus
            .get_mut(target)
            .map(|c| &mut c.private[intid as usize & 0xf])
        {
            irq.latch = true;
            irq.source = source as u8;
        }
    }

    fn set_rwp(&mut self) {
        self.rwp_until = self.now + self.cfg.rwp_delay;
    }
    fn rwp(&self, until: Instant) -> bool {
        self.rwp_stuck || self.now < until
    }

    // --- one-bit-per-interrupt banks shared by GICD and GICR SGI_base ---
    // Decoded with the driver's `regs::bank` offsets (the `GICD` / `GICR`
    // / `GICV2_DIST` map rows); the model's behaviour is its own.

    /// Read word `n` of the bank at `base` for interrupts `32n..32n+32`
    /// (privates of `cpu` for n == 0).
    fn bank_read(&self, cpu: usize, base: usize, n: usize) -> u32 {
        let mut v = 0u32;
        for b in 0..32u32 {
            let intid = n as u32 * 32 + b;
            let Some(irq) = self.irq(cpu, intid) else {
                continue;
            };
            let bit = match base {
                IGROUPR => irq.group1,
                ISENABLER | ICENABLER => irq.enabled,
                ISPENDR | ICPENDR => irq.pending(),
                ISACTIVER | ICACTIVER => irq.active,
                _ => false,
            };
            v |= u32::from(bit) << b;
        }
        v
    }
    fn bank_write(&mut self, cpu: usize, base: usize, n: usize, value: u32) {
        let edge_line = |irq: &mut Irq| {
            // ICPENDR on a level interrupt with its line high leaves it pending.
            irq.latch = false;
        };
        for b in 0..32u32 {
            let set = value & (1 << b) != 0;
            let intid = n as u32 * 32 + b;
            let Some(irq) = self.irq_mut(cpu, intid) else {
                continue;
            };
            match base {
                IGROUPR => irq.group1 = set,
                ISENABLER if set => irq.enabled = true,
                ICENABLER if set => irq.enabled = false,
                ISPENDR if set => irq.latch = true,
                ICPENDR if set => edge_line(irq),
                ISACTIVER if set => irq.active = true,
                ICACTIVER if set => irq.active = false,
                _ => {}
            }
        }
        if base == ICENABLER {
            self.set_rwp();
        }
    }
    fn prio_read(&self, cpu: usize, off: usize) -> u32 {
        let first = off as u32;
        let mut v = 0;
        for k in 0..4 {
            let p = self.irq(cpu, first + k).map_or(0, |i| i.prio);
            v |= u32::from(p) << (8 * k);
        }
        v
    }
    fn prio_write(&mut self, cpu: usize, off: usize, value: u32) {
        let mask = self.prio_mask();
        for k in 0..4 {
            if let Some(irq) = self.irq_mut(cpu, off as u32 + k) {
                irq.prio = (value >> (8 * k)) as u8 & mask;
            }
        }
    }
    fn cfg_read(&self, cpu: usize, n: usize) -> u32 {
        let mut v = 0;
        for k in 0..16u32 {
            if self.irq(cpu, n as u32 * 16 + k).is_some_and(|i| i.edge) {
                v |= 2 << (2 * k);
            }
        }
        v
    }
    fn cfg_write(&mut self, cpu: usize, n: usize, value: u32) {
        for k in 0..16u32 {
            let intid = n as u32 * 16 + k;
            if intid < 16 || self.fixed_ppi.contains(&intid) {
                continue; // SGIs are edge; a fixed PPI ignores the write.
            }
            if let Some(irq) = self.irq_mut(cpu, intid) {
                irq.edge = value & (2 << (2 * k)) != 0;
            }
        }
    }

    /// The GICD/GICR-SGI_base bank registers at `off` (relative to the
    /// frame), for `cpu`'s private interrupts and, when `spis`, the SPIs.
    fn banks_read(&self, cpu: usize, off: usize, spis: bool) -> Option<u32> {
        let limit = if spis { self.lines() as usize } else { 32 };
        let At { row, index, byte } = bank_at(off)?;
        match row {
            IGROUPR | ISENABLER | ICENABLER | ISPENDR | ICPENDR | ISACTIVER | ICACTIVER => {
                (index * 32 < limit && (spis || index == 0))
                    .then(|| self.bank_read(cpu, row, index))
            }
            IPRIORITYR => {
                let first = index * 4 + byte;
                (first < limit).then(|| self.prio_read(cpu, first))
            }
            ICFGR => (index * 16 < limit).then(|| self.cfg_read(cpu, index)),
            _ => None,
        }
    }
    fn banks_write(
        &mut self,
        cpu: usize,
        off: usize,
        value: u32,
        spis: bool,
        privates: bool,
    ) -> bool {
        let limit = if spis { self.lines() as usize } else { 32 };
        let Some(At { row, index, byte }) = bank_at(off) else {
            return false;
        };
        match row {
            IGROUPR | ISENABLER | ICENABLER | ISPENDR | ICPENDR | ISACTIVER | ICACTIVER => {
                if index * 32 < limit && (index > 0 || privates) {
                    self.bank_write(cpu, row, index, value);
                }
                true
            }
            IPRIORITYR => {
                let i = index * 4 + byte;
                if i < limit && (i >= 32 || privates) {
                    self.prio_write(cpu, i, value);
                }
                true
            }
            ICFGR => {
                if index * 16 < limit && (index >= 2 || privates) {
                    self.cfg_write(cpu, index, value);
                }
                true
            }
            _ => false,
        }
    }

    // --- GICv3 ---

    fn gicd_read(&self, off: usize) -> u32 {
        let v3 = self.v3();
        match off {
            o if o == gicd::CTLR.offset => {
                let mut v = self.gicd_ctlr;
                if self.cfg.security_disabled {
                    v |= 1 << 6;
                }
                if self.rwp(self.rwp_until) && v3 {
                    v |= 1 << 31;
                }
                v
            }
            o if o == gicd::TYPER.offset => {
                let mut t = self.cfg.it_lines | ((self.cfg.cpus as u32 - 1) << 5);
                if v3 {
                    t |= 15 << 19;
                    if self.cfg.rss {
                        t |= 1 << 26;
                    }
                }
                t
            }
            o if o == gicd::IIDR.offset => self.cfg.iidr,
            o if o == gicd::TYPER2.offset && v3 => u32::from(self.cfg.nassgi_cap) << 8,
            _ if !v3 && itargets_at(off).is_some() => {
                let i = itargets_at(off).unwrap_or(0);
                if i < 32 {
                    // ITARGETSR0..7: this CPU's bit, read-only.
                    u32::from_ne_bytes([1 << self.current; 4])
                } else if i < self.lines() as usize {
                    u32::from_le_bytes(
                        [0, 1, 2, 3].map(|k| self.itargets.get(i - 32 + k).copied().unwrap_or(0)),
                    )
                } else {
                    0
                }
            }
            _ if v3 && irouter_at(off).is_some() => {
                let (i, high) = irouter_at(off).unwrap_or((0, false));
                if i < 32 || i >= self.lines() as usize {
                    return 0;
                }
                let r = self.irouter[i - 32];
                if high { (r >> 32) as u32 } else { r as u32 }
            }
            _ if v3 && iclar_at(off).is_some() => iclar_at(off).map_or(0, |i| self.iclar[i]),
            o if o == gicd::PIDR2.offset && v3 => 0x3b,
            o if o == gicv2::PIDR2.offset && !v3 => 0x2b,
            // With ARE the SGI/PPI words live in the redistributor: RAZ/WI here.
            _ if v3 && Self::is_private_word(off) => 0,
            _ => self.banks_read(self.current, off, true).unwrap_or(0),
        }
    }
    /// Word 0 of the one-bit banks, words 0..7 of IPRIORITYR, words 0..1 of
    /// ICFGR: what GICv3 with `ARE` moves to the redistributor.
    fn is_private_word(off: usize) -> bool {
        match bank_at(off) {
            Some(At { row, index, .. }) => match row {
                IGROUPR | ISENABLER | ICENABLER | ISPENDR | ICPENDR | ISACTIVER | ICACTIVER => {
                    index == 0
                }
                IPRIORITYR => index < 32 / 4,
                ICFGR => index < 32 / 16,
                _ => false,
            },
            None => false,
        }
    }
    fn gicd_write(&mut self, off: usize, value: u32) {
        let v3 = self.v3();
        match off {
            o if o == gicd::CTLR.offset => {
                let mut keep = 0b1_0101_0011;
                if self.cfg.ds_writable && v3 {
                    keep |= 1 << 6;
                }
                if !v3 {
                    keep = 1;
                }
                // DS is sticky once set.
                let ds = self.gicd_ctlr & (1 << 6);
                self.gicd_ctlr = (value & keep) | ds;
                self.set_rwp();
            }
            _ if !v3 && itargets_at(off).is_some() => {
                let i = itargets_at(off).unwrap_or(0);
                for k in 0..4 {
                    if i + k >= 32 && i + k < self.lines() as usize {
                        self.itargets[i + k - 32] = (value >> (8 * k)) as u8;
                    }
                }
            }
            o if o == gicv2::SOFTINT.offset && !v3 => {
                let intid = value & 0xf;
                let src = self.current;
                match (value >> 24) & 3 {
                    0 => {
                        for c in 0..self.cfg.cpus {
                            if value & (1 << (16 + c)) != 0 {
                                self.raise_sgi(c, intid, src);
                            }
                        }
                    }
                    1 => {
                        for c in (0..self.cfg.cpus).filter(|&c| c != src) {
                            self.raise_sgi(c, intid, src);
                        }
                    }
                    2 => self.raise_sgi(src, intid, src),
                    _ => {}
                }
            }
            _ if v3 && iclar_at(off).is_some() => {
                if let Some(i) = iclar_at(off) {
                    self.iclar[i] = value;
                }
            }
            o if o == gicd::SETCLASSR.offset && v3 => {
                let intid = (value & 0x1fff) as usize;
                let keep_out = match value >> 30 {
                    1 => 0b10,
                    2 => 0b01,
                    _ => 0,
                };
                let shift = intid % 16 * 2;
                let word = &mut self.iclar[intid / 16 % 64];
                *word = *word & !(0b11 << shift) | keep_out << shift;
            }
            _ if v3 && irouter_at(off).is_some() => {
                let (i, high) = irouter_at(off).unwrap_or((0, false));
                if i >= 32 && i < self.lines() as usize {
                    let r = &mut self.irouter[i - 32];
                    *r = if high {
                        (*r & 0xffff_ffff) | (u64::from(value & 0xff) << 32)
                    } else {
                        (*r & !0xffff_ffff) | u64::from(value & 0x80ff_ffff)
                    };
                }
            }
            _ => {
                let cpu = self.current;
                let privates = !v3;
                if !(v3 && Self::is_private_word(off)) {
                    self.banks_write(cpu, off, value, true, privates);
                }
            }
        }
    }

    fn gicr_read(&self, cpu: usize, off: usize) -> u32 {
        let c = &self.cpus[cpu];
        match off {
            o if o == gicr::CTLR.offset => {
                u32::from(self.rwp(c.rd_rwp_until)) << 3 | u32::from(c.not_shared) << 25
            }
            o if o == gicr::IIDR.offset => self.cfg.iidr,
            o if o == gicr::TYPER.offset => {
                let last = cpu + 1 == self.cfg.cpus;
                ((cpu as u32) << 8) | (u32::from(last) << 4)
            }
            o if o == gicr::TYPER.offset + 4 => self.affinities[cpu].packed(),
            o if o == gicr::WAKER.offset => {
                let asleep = self.children_asleep(cpu);
                (u32::from(c.waker_sleep) << 1) | (u32::from(asleep) << 2)
            }
            o if o == gicr::PIDR2.offset => 0x3b,
            o if o >= gicr::SGI_BASE => {
                self.banks_read(cpu, o - gicr::SGI_BASE, false).unwrap_or(0)
            }
            _ => 0,
        }
    }
    fn children_asleep(&self, cpu: usize) -> bool {
        let c = &self.cpus[cpu];
        if self.waker_stuck[cpu] {
            return true;
        }
        match c.waker_settle {
            Some(t) if self.now < t => !c.waker_sleep,
            _ => c.waker_sleep,
        }
    }
    fn gicr_write(&mut self, cpu: usize, off: usize, value: u32) {
        match off {
            o if o == gicr::CTLR.offset => self.cpus[cpu].not_shared = value >> 25 & 1 != 0,
            o if o == gicr::WAKER.offset => {
                let sleep = value & (1 << 1) != 0;
                let c = &mut self.cpus[cpu];
                if !c.waker_read_only && sleep != c.waker_sleep {
                    c.waker_sleep = sleep;
                    c.waker_settle = Some(self.now + self.cfg.waker_delay);
                }
            }
            o if o >= gicr::SGI_BASE => {
                self.banks_write(cpu, o - gicr::SGI_BASE, value, false, true);
                if o - gicr::SGI_BASE == ICENABLER {
                    self.cpus[cpu].rd_rwp_until = self.now + self.cfg.rwp_delay;
                }
            }
            _ => {}
        }
    }

    // --- GICv3 system registers ---

    fn log(&mut self, name: &'static str, v: u64) {
        self.sysreg_writes.push((name, v));
    }
    fn pmr_view(&self, stored: u8) -> u8 {
        if self.cfg.group0_owned {
            stored
        } else {
            stored << 1
        }
    }
    /// `ICC_SRE_EL1`.
    pub fn icc_sre(&self, cpu: usize) -> IccSre {
        IccSre(u32::from(self.cpus[cpu].sre) * 0b111)
    }
    /// Write `ICC_SRE_EL1`.
    pub fn set_icc_sre(&mut self, cpu: usize, v: IccSre) {
        self.log("ICC_SRE_EL1", u64::from(v.0));
        if !self.sre_locked {
            self.cpus[cpu].sre = v.is_set(IccSre::SRE);
        }
    }
    /// `ICC_CTLR_EL1`.
    pub fn icc_ctlr(&self, cpu: usize) -> IccCtlr {
        IccCtlr(0)
            .with(IccCtlr::EOIMODE, u32::from(self.cpus[cpu].eoimode))
            .with(IccCtlr::PRI_BITS, self.cfg.pribits - 1)
            .with(IccCtlr::RSS, u32::from(self.cfg.rss))
    }
    /// Write `ICC_CTLR_EL1`.
    pub fn set_icc_ctlr(&mut self, cpu: usize, v: IccCtlr) {
        self.log("ICC_CTLR_EL1", u64::from(v.0));
        self.cpus[cpu].eoimode = v.is_set(IccCtlr::EOIMODE);
    }
    /// `ICC_PMR_EL1`.
    pub fn icc_pmr(&self, cpu: usize) -> u8 {
        self.pmr_view(self.cpus[cpu].pmr)
    }
    /// Write `ICC_PMR_EL1`.
    pub fn set_icc_pmr(&mut self, cpu: usize, v: u8) {
        self.log("ICC_PMR_EL1", u64::from(v));
        let v = if self.cfg.group0_owned {
            v
        } else {
            0x80 | (v >> 1)
        };
        self.cpus[cpu].pmr = v & self.prio_mask();
    }
    /// Write `ICC_BPR1_EL1`.
    pub fn set_icc_bpr1(&mut self, cpu: usize, v: u32) {
        self.log("ICC_BPR1_EL1", u64::from(v));
        self.cpus[cpu].bpr1 = v & 7;
    }
    /// Write `ICC_AP0R<n>_EL1`.
    pub fn set_icc_ap0r(&mut self, cpu: usize, n: u32, v: u32) {
        self.log(
            [
                "ICC_AP0R0_EL1",
                "ICC_AP0R1_EL1",
                "ICC_AP0R2_EL1",
                "ICC_AP0R3_EL1",
            ][n as usize & 3],
            u64::from(v),
        );
        self.cpus[cpu].ap0r[n as usize & 3] = v;
    }
    /// Write `ICC_AP1R<n>_EL1`.
    pub fn set_icc_ap1r(&mut self, cpu: usize, n: u32, v: u32) {
        self.log(
            [
                "ICC_AP1R0_EL1",
                "ICC_AP1R1_EL1",
                "ICC_AP1R2_EL1",
                "ICC_AP1R3_EL1",
            ][n as usize & 3],
            u64::from(v),
        );
        self.cpus[cpu].ap1r[n as usize & 3] = v;
        if v == 0 && n == 0 {
            self.cpus[cpu].running.clear();
        }
    }
    /// Write `ICC_IGRPEN1_EL1`.
    pub fn set_icc_igrpen1(&mut self, cpu: usize, on: bool) {
        self.log("ICC_IGRPEN1_EL1", u64::from(on));
        self.cpus[cpu].igrpen1 = on;
    }
    /// Read `ICC_IAR1_EL1` (acknowledges).
    pub fn icc_iar1(&mut self, cpu: usize) -> u32 {
        self.acknowledge(cpu)
    }
    /// Write `ICC_EOIR1_EL1`.
    pub fn set_icc_eoir1(&mut self, cpu: usize, intid: u32) {
        self.log("ICC_EOIR1_EL1", u64::from(intid));
        let split = self.cpus[cpu].eoimode;
        self.end_of_interrupt(cpu, intid, split);
    }
    /// Write `ICC_DIR_EL1`.
    pub fn set_icc_dir(&mut self, cpu: usize, intid: u32) {
        self.log("ICC_DIR_EL1", u64::from(intid));
        self.deactivate(cpu, intid);
    }
    /// `ICC_RPR_EL1`.
    pub fn icc_rpr(&self, cpu: usize) -> u8 {
        self.running_priority(cpu)
    }
    /// `ICC_HPPIR1_EL1`.
    pub fn icc_hppir1(&self, cpu: usize) -> u32 {
        self.highest_pending(cpu).map_or(1023, |(i, _)| i)
    }
    /// Write `ICC_SGI1R_EL1`.
    pub fn set_icc_sgi1r(&mut self, cpu: usize, v: Sgi1r) {
        self.log("ICC_SGI1R_EL1", v.0);
        let intid = v.get(Sgi1r::INTID) as u32;
        if v.is_set(Sgi1r::IRM) {
            for c in (0..self.cfg.cpus).filter(|&c| c != cpu) {
                self.raise_sgi(c, intid, cpu);
            }
            return;
        }
        let mut targets = Vec::new();
        sgi1r_targets(v, |aff| targets.push(aff));
        for aff in targets {
            if let Some(c) = self.affinities.iter().position(|a| a.affinity() == aff) {
                self.raise_sgi(c, intid, cpu);
            }
        }
    }

    // --- GICv2 CPU interface ---

    fn gicc_read(&mut self, off: usize) -> u32 {
        let cpu = self.current;
        match off {
            o if o == gicc::CTRL.offset => self.cpus[cpu].gicc_ctlr,
            o if o == gicc::PRIMASK.offset => u32::from(self.cpus[cpu].pmr),
            o if o == gicc::BINPOINT.offset => self.cpus[cpu].bpr1,
            o if o == gicc::INTACK.offset => self.acknowledge(cpu),
            o if o == gicc::RUNNINGPRI.offset => u32::from(self.running_priority(cpu)),
            o if o == gicc::HIGHPRI.offset => self.highest_pending(cpu).map_or(1023, |(i, _)| i),
            o if (gicc::ACTIVEPRIO.offset..=gicc::ACTIVEPRIO.at(3, 4).offset).contains(&o) => {
                self.cpus[cpu].ap1r[(off - gicc::ACTIVEPRIO.offset) / 4]
            }
            o if o == gicc::IDENT.offset => 0x0202_043b,
            _ => 0,
        }
    }
    fn gicc_write(&mut self, off: usize, value: u32) {
        let cpu = self.current;
        match off {
            o if o == gicc::CTRL.offset => self.cpus[cpu].gicc_ctlr = value & 0x3ff,
            o if o == gicc::PRIMASK.offset => self.cpus[cpu].pmr = value as u8 & self.prio_mask(),
            o if o == gicc::BINPOINT.offset => self.cpus[cpu].bpr1 = value & 7,
            o if o == gicc::EOI.offset => {
                let split = self.cpus[cpu].gicc_ctlr & (1 << 9) != 0;
                self.end_of_interrupt(cpu, value, split);
            }
            o if (gicc::ACTIVEPRIO.offset..=gicc::ACTIVEPRIO.at(3, 4).offset).contains(&o) => {
                self.cpus[cpu].ap1r[(off - gicc::ACTIVEPRIO.offset) / 4] = value;
                if value == 0 && off == gicc::ACTIVEPRIO.offset {
                    self.cpus[cpu].running.clear();
                }
            }
            o if o == gicc::DEACTIVATE.offset => self.deactivate(cpu, value),
            _ => {}
        }
    }
}

impl DwordRegs for GicModel {
    fn read_dword(&mut self, _cx: &mut Ctx, offset: usize) -> u32 {
        let v3 = self.v3();
        if v3 && offset >= REDIST_BASE {
            let rel = offset - REDIST_BASE;
            let cpu = rel / REDIST_STRIDE;
            if cpu < self.cfg.cpus {
                return self.gicr_read(cpu, rel % REDIST_STRIDE);
            }
            return 0;
        }
        if !v3 && (CPU_IF_BASE..CPU_IF_BASE + CPU_IF_LEN).contains(&offset) {
            return self.gicc_read(offset - CPU_IF_BASE);
        }
        if offset < 0x1_0000 {
            return self.gicd_read(offset);
        }
        0
    }
    fn write_dword(&mut self, _cx: &mut Ctx, offset: usize, value: u32) {
        let v3 = self.v3();
        if v3 && offset >= REDIST_BASE {
            let rel = offset - REDIST_BASE;
            let cpu = rel / REDIST_STRIDE;
            if cpu < self.cfg.cpus {
                self.gicr_write(cpu, rel % REDIST_STRIDE, value);
            }
            return;
        }
        if !v3 && (CPU_IF_BASE..CPU_IF_BASE + CPU_IF_LEN).contains(&offset) {
            self.gicc_write(offset - CPU_IF_BASE, value);
            return;
        }
        if offset < 0x1_0000 {
            self.gicd_write(offset, value);
        }
    }
}

impl Device for GicModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.bus.guard(offset, width) {
            return v;
        }
        // RWP and GICR_WAKER settle with time: catch up to the access time first.
        sim::catch_up(self, cx);
        self.read_dwords(cx, offset, width)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.bus.accepts(offset, width) {
            return;
        }
        sim::catch_up(self, cx);
        // A narrow write to a byte-per-interrupt register must not
        // read-modify-write through IAR-like side effects; the banks have
        // none, so the DwordRegs merge is faithful.
        self.write_dwords(cx, offset, width, value);
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let now = cx.now();
        self.now = self.now.max(now);
        None
    }
    /// PE 0's IRQ line.
    fn irq_asserted(&self) -> bool {
        self.irq_line(0)
    }
    /// Vector `n` is PE `n`'s IRQ line.
    fn asserted_vectors(&self) -> Vec<u16> {
        (0..self.cfg.cpus)
            .filter(|&c| self.irq_line(c))
            .map(|c| c as u16)
            .collect()
    }
}

/// PE `cpu`'s GICv3 CPU interface on a simulated GIC: the
/// [`gic::CpuIf`] a test hands the driver.
#[derive(Clone)]
pub struct ModelCpuIf {
    sim: Sim<GicModel>,
    cpu: usize,
}

impl ModelCpuIf {
    /// PE `cpu` of `sim`.
    #[must_use]
    pub fn new(sim: &Sim<GicModel>, cpu: usize) -> Self {
        Self {
            sim: sim.clone(),
            cpu,
        }
    }
    fn with<R>(&self, f: impl FnOnce(&mut GicModel, usize) -> R) -> R {
        self.sim.with_device(|m, _| f(m, self.cpu))
    }
}

impl core::fmt::Debug for ModelCpuIf {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "ModelCpuIf({})", self.cpu)
    }
}

impl gic::CpuIf for ModelCpuIf {
    fn sre(&self) -> IccSre {
        self.with(|m, c| m.icc_sre(c))
    }
    fn set_sre(&self, v: IccSre) {
        self.with(|m, c| m.set_icc_sre(c, v));
    }
    fn ctlr(&self) -> IccCtlr {
        self.with(|m, c| m.icc_ctlr(c))
    }
    fn set_ctlr(&self, v: IccCtlr) {
        self.with(|m, c| m.set_icc_ctlr(c, v));
    }
    fn pmr(&self) -> u8 {
        self.with(|m, c| m.icc_pmr(c))
    }
    fn set_pmr(&self, v: u8) {
        self.with(|m, c| m.set_icc_pmr(c, v));
    }
    fn set_bpr1(&self, v: u32) {
        self.with(|m, c| m.set_icc_bpr1(c, v));
    }
    fn set_ap0r(&self, n: u32, v: u32) {
        self.with(|m, c| m.set_icc_ap0r(c, n, v));
    }
    fn set_ap1r(&self, n: u32, v: u32) {
        self.with(|m, c| m.set_icc_ap1r(c, n, v));
    }
    fn set_igrpen1(&self, enable: bool) {
        self.with(|m, c| m.set_icc_igrpen1(c, enable));
    }
    fn iar1(&self) -> u32 {
        self.with(GicModel::icc_iar1)
    }
    fn set_eoir1(&self, intid: u32) {
        self.with(|m, c| m.set_icc_eoir1(c, intid));
    }
    fn set_dir(&self, intid: u32) {
        self.with(|m, c| m.set_icc_dir(c, intid));
    }
    fn rpr(&self) -> u8 {
        self.with(|m, c| m.icc_rpr(c))
    }
    fn hppir1(&self) -> u32 {
        self.with(|m, c| m.icc_hppir1(c))
    }
    fn set_sgi1r(&self, v: Sgi1r) {
        self.with(|m, c| m.set_icc_sgi1r(c, v));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::BusAddr;

    fn rd(m: &mut GicModel, off: usize) -> u32 {
        let mut bus = Ctx::new(BusAddr(0));
        m.mmio_read(&mut bus, off, Width::W32) as u32
    }
    fn wr(m: &mut GicModel, off: usize, v: u32) {
        let mut bus = Ctx::new(BusAddr(0));
        m.mmio_write(&mut bus, off, Width::W32, u64::from(v));
    }

    #[test]
    fn v3_ids_and_reset_state() {
        let mut m = GicModel::new(ModelConfig {
            cpus: 2,
            ..ModelConfig::default()
        });
        assert_eq!(rd(&mut m, 0xffe8) & 0xf0, 0x30);
        assert_eq!(rd(&mut m, 0x4) & 0x1f, 8);
        assert_eq!(rd(&mut m, 0x0) & (1 << 6), 1 << 6, "DS reads as one");
        // Redistributor 1 is the last; both asleep.
        assert_eq!(rd(&mut m, REDIST_BASE + 0x8) & (1 << 4), 0);
        assert_eq!(
            rd(&mut m, REDIST_BASE + REDIST_STRIDE + 0x8) & (1 << 4),
            1 << 4
        );
        assert_eq!(rd(&mut m, REDIST_BASE + REDIST_STRIDE + 0xc), 1);
        assert_eq!(rd(&mut m, REDIST_BASE + 0x14), 0b110);
        assert_eq!(
            rd(&mut m, 0x1_0000 + 0xffe8),
            0,
            "nothing between the frames"
        );
        assert!(!m.irq_line(0));
    }

    #[test]
    fn rwp_and_waker_settle_with_time() {
        let mut m = GicModel::new(ModelConfig::default());
        wr(&mut m, 0x0, 0x12);
        assert_ne!(rd(&mut m, 0x0) & (1 << 31), 0);
        m.now = m.now + Duration::from_micros(3);
        assert_eq!(rd(&mut m, 0x0) & (1 << 31), 0);
        wr(&mut m, REDIST_BASE + 0x14, 0);
        assert_eq!(
            rd(&mut m, REDIST_BASE + 0x14),
            0b100,
            "children still asleep"
        );
        m.now = m.now + Duration::from_micros(5);
        assert_eq!(rd(&mut m, REDIST_BASE + 0x14), 0);
        m.inject(Fault::RwpStuck);
        assert_ne!(rd(&mut m, 0x0) & (1 << 31), 0);
        m.vanish();
        assert_eq!(rd(&mut m, 0x0), u32::MAX);
    }

    #[test]
    fn v3_delivery_priority_and_eoi_modes() {
        let mut m = GicModel::new(ModelConfig::default());
        wr(&mut m, 0x0, 0x13); // ARE_NS | G1A | G1
        // SPIs 40 and 41 group 1, enabled, routed to PE 0; 41 at higher priority.
        wr(&mut m, 0x84, 0xffff_ffff);
        wr(&mut m, 0x104, (1 << 8) | (1 << 9));
        wr(&mut m, 0x428, 0x0000_80c0);
        m.set_icc_pmr(0, 0xf0);
        m.set_icc_igrpen1(0, true);
        m.set_line(0, 40, true);
        m.set_line(0, 41, true);
        assert!(m.irq_line(0));
        assert_eq!(m.icc_hppir1(0), 41);
        assert_eq!(m.icc_iar1(0), 41);
        assert_eq!(m.icc_rpr(0), 0x80);
        // 40 (0xc0) cannot preempt 41 (0x80).
        assert_eq!(m.icc_iar1(0), 1023);
        m.set_icc_eoir1(0, 41); // mode 0: drop + deactivate
        assert!(!m.is_active(0, 41));
        assert!(m.is_pending(0, 41), "level line still high");
        m.set_line(0, 41, false);
        assert_eq!(m.icc_iar1(0), 40);
        // Split mode: EOIR drops, DIR deactivates.
        m.set_icc_ctlr(0, IccCtlr(0).with(IccCtlr::EOIMODE, 1));
        m.set_icc_eoir1(0, 40);
        assert!(m.is_active(0, 40));
        assert_eq!(m.icc_rpr(0), 0xff);
        m.set_icc_dir(0, 40);
        assert!(!m.is_active(0, 40));
        assert_eq!(m.acks(), 2);
        assert_eq!(m.sysreg_writes()[0], ("ICC_PMR_EL1", 0xf0));
        m.clear_sysreg_writes();
        assert_eq!(m.sysreg_writes(), []);
    }

    #[test]
    fn nonsecure_views() {
        let mut m = GicModel::new(ModelConfig {
            security_disabled: false,
            group0_owned: false,
            ..ModelConfig::default()
        });
        // PMR: the probe value of gic_has_group0 reads back as zero.
        m.set_icc_pmr(0, 0x08);
        assert_eq!(m.icc_pmr(0), 0);
        m.set_icc_pmr(0, 0xf0);
        assert_eq!(m.icc_pmr(0), 0xf0);
        assert_eq!(m.cpu_prio(0xc0), 0xe0);
        assert_eq!(rd(&mut m, 0) & (1 << 6), 0);
    }

    #[test]
    fn v2_banking_targets_and_sgis() {
        let mut m = GicModel::new(ModelConfig {
            cpus: 2,
            ..ModelConfig::gicv2()
        });
        assert_eq!(rd(&mut m, 0xfe8) & 0xf0, 0x20);
        assert_eq!(rd(&mut m, 0x800), 0x0101_0101);
        m.set_current_cpu(1);
        assert_eq!(rd(&mut m, 0x800), 0x0202_0202);
        wr(&mut m, 0x100, 1 << 3); // CPU 1's SGI 3
        assert!(m.is_enabled(1, 3) && !m.is_enabled(0, 3));
        m.set_current_cpu(0);
        wr(&mut m, 0x820, 0x0000_0200); // SPI 33 → CPU 1
        assert_eq!(rd(&mut m, 0x820), 0x0000_0200);
        wr(&mut m, 0x0, 1);
        wr(&mut m, 0x80, !0);
        m.set_current_cpu(1);
        wr(&mut m, 0x80, !0);
        wr(&mut m, CPU_IF_BASE, 1);
        wr(&mut m, CPU_IF_BASE + 4, 0xf0);
        m.set_current_cpu(0);
        wr(&mut m, 0xf00, (1 << 17) | 3); // SGI 3 to CPU 1 from CPU 0
        m.set_current_cpu(1);
        let iar = rd(&mut m, CPU_IF_BASE + 0xc);
        assert_eq!(iar, 3, "source CPU 0");
        wr(&mut m, CPU_IF_BASE + 0x10, iar);
        assert!(!m.is_active(1, 3));
        assert_eq!(rd(&mut m, CPU_IF_BASE + 0xfc), 0x0202_043b);
        assert_eq!(rd(&mut m, CPU_IF_BASE + 0xc), 1023);
    }
}
