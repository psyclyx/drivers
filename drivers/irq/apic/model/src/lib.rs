//! # halos-apic-model
//!
//! Software x86 APICs implementing [`sim::Device`], written from the
//! Intel SDM vol. 3A chapter 11 and the 82093AA I/O APIC datasheet and
//! checked against QEMU's `hw/intc/apic.c`, `apic_common.c` and
//! `ioapic.c`:
//!
//! * up to eight **local APICs** sharing one xAPIC page at
//!   [`LAPIC_BASE`] (the register file of the CPU chosen with
//!   [`ApicModel::set_current_cpu`], as every CPU sees its own APIC at the
//!   same address) and reachable as x2APIC MSRs through [`ModelMsr`],
//!   which implements [`apic::Msr`]. `MSR_IA32_APICBASE` follows the
//!   SDM's state machine (disabled → xAPIC → x2APIC, back only through
//!   disabled; illegal transitions and accesses are counted as #GP
//!   faults, [`ApicModel::gp_faults`]);
//! * IRR/ISR/TMR, task and processor priority, EOI (with the broadcast
//!   to the I/O APIC for level-triggered vectors, suppressed by
//!   `SPIV.DIRECTED_EOI`), the CPU's acceptance of the highest deliverable
//!   vector ([`ApicModel::accept`], what `INTA` does when `IF` is set);
//! * the error status register with its write-to-latch protocol;
//! * IPIs: fixed, lowest priority, NMI, INIT (assert/de-assert),
//!   STARTUP, physical and logical (flat, cluster and x2APIC cluster)
//!   destinations, the three shorthands, `SELF_IPI`, the xAPIC busy bit
//!   held for [`ModelConfig::icr_delay`];
//! * the timer: one-shot and periodic counting the bus clock through the
//!   divider, TSC-deadline against a TSC running at
//!   [`ModelConfig::tsc_hz`]; it catches up to the access time (`sim::catch_up`), so `TMCCT` and the
//!   TSC are current at every access;
//! * one **I/O APIC** at [`IOAPIC_BASE`]: index/data/EOI registers, IDs,
//!   version (an 0x11 part without the EOI register can be modelled),
//!   redirection entries, edge and level inputs with polarity, remote
//!   IRR, mask, delivery to the local APICs, the edge-rewrite trick that
//!   clears remote IRR on old parts;
//! * fault injection ([`Fault`]): the ICR stuck busy, a remote IRR that
//!   never clears, a level interrupt delivered as edge (82093AA
//!   erratum), a CPU that ignores IPIs; [`ApicModel::vanish`].
//!
//! Simplifications: no APIC bus arbitration, lowest-priority delivery
//! picks the first matching APIC, no thermal/performance/CMCI sources, no
//! interrupt remapping.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::time::Duration;

use apic::regs::{
    APIC_BASE_MSR, APIC_DFR, APIC_EOI, APIC_ESR, APIC_ICR, APIC_ICR2, APIC_ID, APIC_IRR, APIC_ISR,
    APIC_ISR_NR, APIC_LDR, APIC_LVR, APIC_LVT0, APIC_LVT1, APIC_LVTCMCI, APIC_LVTERR, APIC_LVTPC,
    APIC_LVTT, APIC_LVTTHMR, APIC_PAGE_LEN, APIC_PROCPRI, APIC_SELF_IPI, APIC_SPIV, APIC_TASKPRI,
    APIC_TDCR, APIC_TMCCT, APIC_TMICT, APIC_TMR, ARCH_CAP_XAPIC_DISABLE, ApicBase, Esr,
    IO_APIC_DATA, IO_APIC_EOI, IO_APIC_INDEX, IO_APIC_REG_ARB, IO_APIC_REG_ID, IO_APIC_REG_VERSION,
    Icr, LEGACY_XAPIC_DISABLED, LVT_TIMER_PERIODIC, LVT_TIMER_TSCDEADLINE, Lvt, MSR_IA32_APICBASE,
    MSR_IA32_ARCH_CAPABILITIES, MSR_IA32_TSC, MSR_IA32_TSC_DEADLINE, MSR_IA32_XAPIC_DISABLE_STATUS,
    Rte, Spiv, Tdcr,
};
use apic::wire::cluster::{x2apic_logical_id, x2apic_logical_match};
use apic::wire::icr::{Dest, Ipi};
use apic::wire::timer::Divide;
use apic::wire::vector::{highest_vector, processor_priority};
use apic::wire::{DeliveryMode, Trigger};
use hw::Instant;
use sim::regfile::DwordRegs;
use sim::{Ctx, Device, Presence, Sim, Width};

/// Offset of the xAPIC page in the model's register space.
pub const LAPIC_BASE: usize = 0;
/// Offset of the I/O APIC window (the real addresses are `0xfee00000` and
/// `0xfec00000`; the model keeps both in one region).
pub const IOAPIC_BASE: usize = 0x1_0000;
/// Length of the I/O APIC window.
pub const IOAPIC_LEN: usize = 0x100;

/// What the model is built as.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// CPUs (1..=8). CPU `n` has APIC ID `n * id_stride`; CPU 0 is the BSP.
    pub cpus: usize,
    /// Spacing of APIC IDs (16 puts every CPU in its own x2APIC cluster).
    pub id_stride: u32,
    /// `APIC_LVR` version (QEMU: `0x14`).
    pub version: u8,
    /// `APIC_LVR` max LVT entry (QEMU: 5, `APIC_LVT_NB - 1`).
    pub maxlvt: u8,
    /// `APIC_LVR_DIRECTED_EOI`.
    pub directed_eoi: bool,
    /// The CPU has an x2APIC.
    pub x2apic: bool,
    /// Firmware switched x2APIC mode on before handing over.
    pub start_x2apic: bool,
    /// Firmware locked x2APIC mode on (`LEGACY_XAPIC_DISABLED`).
    pub x2apic_locked: bool,
    /// The CPU has the TSC-deadline timer.
    pub tsc_deadline: bool,
    /// Timer input clock (QEMU: 1 GHz).
    pub bus_hz: u64,
    /// TSC frequency.
    pub tsc_hz: u64,
    /// How long the xAPIC `ICR` busy bit stays set after a send.
    pub icr_delay: Duration,
    /// I/O APIC version (QEMU: `0x20`; `0x11` has no EOI register).
    pub ioapic_version: u8,
    /// I/O APIC redirection entries (QEMU: 24).
    pub ioapic_entries: u8,
    /// I/O APIC ID at reset.
    pub ioapic_id: u8,
}

impl Default for ModelConfig {
    /// QEMU's q35 with one CPU.
    fn default() -> Self {
        Self {
            cpus: 1,
            id_stride: 1,
            version: 0x14,
            maxlvt: 5,
            directed_eoi: false,
            x2apic: true,
            start_x2apic: false,
            x2apic_locked: false,
            tsc_deadline: true,
            bus_hz: 1_000_000_000,
            tsc_hz: 2_000_000_000,
            icr_delay: Duration::ZERO,
            ioapic_version: 0x20,
            ioapic_entries: 24,
            ioapic_id: 0,
        }
    }
}

/// A fault to inject.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// The xAPIC `ICR` busy bit never clears (nothing is delivered).
    IcrStuck,
    /// This pin's remote IRR never clears.
    RemoteIrrStuck(u8),
    /// This level-triggered pin is delivered as edge (TMR clear at the
    /// local APIC), so the local EOI is not broadcast: the 82093AA
    /// erratum `ioapic_ack_level` works around.
    LevelAsEdge(u8),
    /// The CPU with this index accepts no IPI (the sender sees
    /// `ESR.SEND_ACC`).
    DeadCpu(usize),
}

// Register offsets, from the driver's map (`apic::regs::LAPIC`, `IOAPIC`)
// so the model and the driver cannot disagree on where a register is.
const ID: usize = APIC_ID.offset;
const LVR: usize = APIC_LVR.offset;
const TASKPRI: usize = APIC_TASKPRI.offset;
const PROCPRI: usize = APIC_PROCPRI.offset;
const EOI: usize = APIC_EOI.offset;
const LDR: usize = APIC_LDR.offset;
const DFR: usize = APIC_DFR.offset;
const SPIV: usize = APIC_SPIV.offset;
const ISR: usize = APIC_ISR.offset;
const ISR_LAST: usize = ISR + 0x10 * (APIC_ISR_NR - 1);
const TMR: usize = APIC_TMR.offset;
const TMR_LAST: usize = TMR + 0x10 * (APIC_ISR_NR - 1);
const IRR: usize = APIC_IRR.offset;
const IRR_LAST: usize = IRR + 0x10 * (APIC_ISR_NR - 1);
const ESR: usize = APIC_ESR.offset;
const ICR: usize = APIC_ICR.offset;
const ICR2: usize = APIC_ICR2.offset;
const TMICT: usize = APIC_TMICT.offset;
const TMCCT: usize = APIC_TMCCT.offset;
const TDCR: usize = APIC_TDCR.offset;
const SELF_IPI: usize = APIC_SELF_IPI.offset;
const IOREGSEL: usize = IO_APIC_INDEX.offset;
const IOWIN: usize = IO_APIC_DATA.offset;
const IOEOI: usize = IO_APIC_EOI.offset;

/// LVT slots, by register offset.
const LVT_OFFSETS: [usize; 7] = [
    APIC_LVTCMCI.offset,
    APIC_LVTT.offset,
    APIC_LVTTHMR.offset,
    APIC_LVTPC.offset,
    APIC_LVT0.offset,
    APIC_LVT1.offset,
    APIC_LVTERR.offset,
];
const LVTT: usize = 1;
const LVTERR: usize = 6;

#[derive(Debug, Clone)]
struct Lapic {
    id: u32,
    apic_base: ApicBase,
    tpr: u32,
    ldr: u32,
    dfr: u32,
    spiv: Spiv,
    isr: [u32; 8],
    tmr: [u32; 8],
    irr: [u32; 8],
    esr: u32,
    esr_pending: u32,
    lvt: [Lvt; 7],
    icr_lo: u32,
    icr_hi: u32,
    icr_busy_until: Option<Instant>,
    tmict: u32,
    tdcr: Tdcr,
    timer_start: Instant,
    oneshot_fired: bool,
    periods_done: u64,
    deadline: u64,
    // Observations.
    nmis: u32,
    smis: u32,
    inits: u32,
    init_deasserts: u32,
    sipis: Vec<u8>,
    extints: u32,
    eois: u32,
    accepted: u32,
    gp_faults: u32,
    wrmsr_fences: u32,
}

impl Lapic {
    fn new(id: u32, bsp: bool) -> Self {
        let masked = Lvt(0).with(Lvt::MASKED, 1);
        Self {
            id,
            apic_base: ApicBase(0xfee0_0000)
                .with(ApicBase::ENABLE, 1)
                .with(ApicBase::BSP, u64::from(bsp)),
            tpr: 0,
            ldr: 0,
            dfr: u32::MAX,
            spiv: Spiv(0xff),
            isr: [0; 8],
            tmr: [0; 8],
            irr: [0; 8],
            esr: 0,
            esr_pending: 0,
            lvt: [masked; 7],
            icr_lo: 0,
            icr_hi: 0,
            icr_busy_until: None,
            tmict: 0,
            tdcr: Tdcr(0),
            timer_start: Instant::ZERO,
            oneshot_fired: false,
            periods_done: 0,
            deadline: 0,
            nmis: 0,
            smis: 0,
            inits: 0,
            init_deasserts: 0,
            sipis: Vec::new(),
            extints: 0,
            eois: 0,
            accepted: 0,
            gp_faults: 0,
            wrmsr_fences: 0,
        }
    }

    /// Back to the power-up register state (`EN` cleared, INIT), keeping
    /// the ID, `APIC_BASE` and the observation counters.
    fn reset_regs(&mut self) {
        let fresh = Self::new(self.id, false);
        self.tpr = 0;
        self.ldr = 0;
        self.dfr = u32::MAX;
        self.spiv = fresh.spiv;
        self.isr = [0; 8];
        self.tmr = [0; 8];
        self.irr = [0; 8];
        self.esr = 0;
        self.esr_pending = 0;
        self.lvt = fresh.lvt;
        self.icr_lo = 0;
        self.icr_hi = 0;
        self.tmict = 0;
        self.tdcr = Tdcr(0);
        self.deadline = 0;
    }

    fn x2apic(&self) -> bool {
        self.apic_base.is_set(ApicBase::X2APIC_ENABLE)
    }
    fn hw_enabled(&self) -> bool {
        self.apic_base.is_set(ApicBase::ENABLE)
    }
    fn sw_enabled(&self) -> bool {
        self.hw_enabled() && self.spiv.is_set(Spiv::APIC_ENABLED)
    }
    fn ppr(&self) -> u8 {
        processor_priority(self.tpr as u8, highest_vector(&self.isr))
    }
    /// The vector the CPU would take if `IF` were set.
    fn deliverable(&self) -> Option<u8> {
        if !self.sw_enabled() {
            return None;
        }
        let v = highest_vector(&self.irr)?;
        (v >> 4 > self.ppr() >> 4).then_some(v)
    }
    fn logical_id(&self) -> u32 {
        if self.x2apic() {
            x2apic_logical_id(self.id)
        } else {
            self.ldr
        }
    }
    fn timer_mode(&self) -> u32 {
        self.lvt[LVTT].get(Lvt::TIMER_MODE)
    }
    fn divisor(&self) -> u64 {
        u64::from(Divide::from_tdcr(self.tdcr).value())
    }
}

fn set_bit(bits: &mut [u32; 8], v: u8, on: bool) {
    let (w, b) = (usize::from(v / 32), 1u32 << (v % 32));
    if on {
        bits[w] |= b;
    } else {
        bits[w] &= !b;
    }
}
fn test_bit(bits: &[u32; 8], v: u8) -> bool {
    bits[usize::from(v / 32)] & (1 << (v % 32)) != 0
}

#[derive(Debug, Clone)]
struct IoApicModel {
    index: u32,
    id: u8,
    rte: Vec<Rte>,
    /// Electrical level of each input.
    high: Vec<bool>,
    /// Asserted state last seen by the edge detector.
    was_asserted: Vec<bool>,
    eoi_writes: u32,
}

impl IoApicModel {
    fn asserted(&self, pin: usize) -> bool {
        self.high[pin] ^ self.rte[pin].is_set(Rte::ACTIVE_LOW)
    }
}

/// The local APICs and the I/O APIC.
#[derive(Debug, Clone)]
pub struct ApicModel {
    cfg: ModelConfig,
    now: Instant,
    cpus: Vec<Lapic>,
    current: usize,
    io: IoApicModel,
    icr_stuck: bool,
    irr_stuck: Vec<u8>,
    level_as_edge: Vec<u8>,
    dead: Vec<usize>,
    presence: Presence,
}

impl ApicModel {
    /// A model built as `cfg` says, in its reset state (every LVT and
    /// redirection entry masked, `SPIV` 0xff, APIC software-disabled).
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        assert!((1..=8).contains(&cfg.cpus));
        let cpus = (0..cfg.cpus)
            .map(|n| {
                let mut l = Lapic::new(n as u32 * cfg.id_stride, n == 0);
                if cfg.start_x2apic {
                    l.apic_base = l.apic_base.with(ApicBase::X2APIC_ENABLE, 1);
                }
                l
            })
            .collect();
        let n = usize::from(cfg.ioapic_entries);
        Self {
            cfg,
            now: Instant::ZERO,
            cpus,
            current: 0,
            io: IoApicModel {
                index: 0,
                id: cfg.ioapic_id,
                rte: vec![Rte(0).with(Rte::MASKED, 1); n],
                high: vec![false; n],
                was_asserted: vec![false; n],
                eoi_writes: 0,
            },
            icr_stuck: false,
            irr_stuck: Vec::new(),
            level_as_edge: Vec::new(),
            dead: Vec::new(),
            presence: Presence::new(IOAPIC_BASE + IOAPIC_LEN),
        }
    }

    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Inject a fault.
    pub fn inject(&mut self, fault: Fault) {
        match fault {
            Fault::IcrStuck => self.icr_stuck = true,
            Fault::RemoteIrrStuck(p) => self.irr_stuck.push(p),
            Fault::LevelAsEdge(p) => self.level_as_edge.push(p),
            Fault::DeadCpu(c) => self.dead.push(c),
        }
    }
    /// Leave the bus: every MMIO read returns all ones.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Make MMIO to the xAPIC page reach CPU `cpu`'s APIC.
    pub fn set_current_cpu(&mut self, cpu: usize) {
        assert!(cpu < self.cpus.len());
        self.current = cpu;
    }
    /// CPU `cpu`'s APIC ID.
    #[must_use]
    pub fn apic_id(&self, cpu: usize) -> u32 {
        self.cpus[cpu].id
    }

    // --- observations --------------------------------------------------------

    /// Is `vector` requested at CPU `cpu`?
    #[must_use]
    pub fn irr(&self, cpu: usize, vector: u8) -> bool {
        test_bit(&self.cpus[cpu].irr, vector)
    }
    /// Is `vector` in service at CPU `cpu`?
    #[must_use]
    pub fn isr(&self, cpu: usize, vector: u8) -> bool {
        test_bit(&self.cpus[cpu].isr, vector)
    }
    /// Was `vector` accepted as level-triggered at CPU `cpu`?
    #[must_use]
    pub fn tmr(&self, cpu: usize, vector: u8) -> bool {
        test_bit(&self.cpus[cpu].tmr, vector)
    }
    /// NMIs CPU `cpu` received.
    #[must_use]
    pub fn nmis(&self, cpu: usize) -> u32 {
        self.cpus[cpu].nmis
    }
    /// SMIs CPU `cpu` received.
    #[must_use]
    pub fn smis(&self, cpu: usize) -> u32 {
        self.cpus[cpu].smis
    }
    /// INIT asserts (or edge INITs) CPU `cpu` received.
    #[must_use]
    pub fn inits(&self, cpu: usize) -> u32 {
        self.cpus[cpu].inits
    }
    /// Level INIT de-asserts CPU `cpu` received.
    #[must_use]
    pub fn init_deasserts(&self, cpu: usize) -> u32 {
        self.cpus[cpu].init_deasserts
    }
    /// STARTUP vectors CPU `cpu` received, in order.
    #[must_use]
    pub fn sipis(&self, cpu: usize) -> &[u8] {
        &self.cpus[cpu].sipis
    }
    /// ExtINT messages CPU `cpu` received.
    #[must_use]
    pub fn extints(&self, cpu: usize) -> u32 {
        self.cpus[cpu].extints
    }
    /// EOIs CPU `cpu` wrote.
    #[must_use]
    pub fn eois(&self, cpu: usize) -> u32 {
        self.cpus[cpu].eois
    }
    /// Interrupts CPU `cpu` accepted.
    #[must_use]
    pub fn accepted(&self, cpu: usize) -> u32 {
        self.cpus[cpu].accepted
    }
    /// General-protection faults CPU `cpu` would have taken (bad MSR
    /// accesses, illegal `APIC_BASE` transitions).
    #[must_use]
    pub fn gp_faults(&self, cpu: usize) -> u32 {
        self.cpus[cpu].gp_faults
    }
    /// `weak_wrmsr_fence()`s CPU `cpu` issued.
    #[must_use]
    pub fn wrmsr_fences(&self, cpu: usize) -> u32 {
        self.cpus[cpu].wrmsr_fences
    }
    /// CPU `cpu`'s `MSR_IA32_APICBASE`.
    #[must_use]
    pub fn apic_base(&self, cpu: usize) -> ApicBase {
        self.cpus[cpu].apic_base
    }
    /// CPU `cpu`'s `APIC_LVTT`.
    #[must_use]
    pub fn lvtt(&self, cpu: usize) -> Lvt {
        self.cpus[cpu].lvt[LVTT]
    }
    /// CPU `cpu`'s armed TSC deadline (0: none).
    #[must_use]
    pub fn tsc_deadline(&self, cpu: usize) -> u64 {
        self.cpus[cpu].deadline
    }
    /// The TSC now.
    #[must_use]
    pub fn tsc(&self) -> u64 {
        (u128::from(self.now.as_nanos()) * u128::from(self.cfg.tsc_hz) / 1_000_000_000) as u64
    }
    /// Redirection entry `pin`.
    #[must_use]
    pub fn rte(&self, pin: u8) -> Rte {
        self.io.rte[usize::from(pin)]
    }
    /// Remote IRR of `pin`.
    #[must_use]
    pub fn remote_irr(&self, pin: u8) -> bool {
        self.rte(pin).is_set(Rte::IRR)
    }
    /// Writes to the I/O APIC EOI register.
    #[must_use]
    pub fn ioapic_eois(&self) -> u32 {
        self.io.eoi_writes
    }
    /// The I/O APIC's ID.
    #[must_use]
    pub fn ioapic_id(&self) -> u8 {
        self.io.id
    }
    /// The vector CPU `cpu` would take now with interrupts enabled.
    #[must_use]
    pub fn deliverable(&self, cpu: usize) -> Option<u8> {
        self.cpus[cpu].deliverable()
    }

    // --- inputs ------------------------------------------------------------------

    /// Drive I/O APIC input `pin` electrically high or low.
    pub fn set_line(&mut self, pin: u8, high: bool) {
        let p = usize::from(pin);
        self.io.high[p] = high;
        self.evaluate(pin);
    }

    /// The CPU takes an interrupt (`INTA`): the highest requested vector
    /// above the processor priority moves from IRR to ISR. `None` when
    /// nothing is deliverable.
    pub fn accept(&mut self, cpu: usize) -> Option<u8> {
        let l = &mut self.cpus[cpu];
        let v = l.deliverable()?;
        set_bit(&mut l.irr, v, false);
        set_bit(&mut l.isr, v, true);
        l.accepted += 1;
        Some(v)
    }

    // --- delivery ---------------------------------------------------------------

    /// Raise `vector` at CPU `cpu` as a fixed interrupt.
    fn raise(&mut self, cpu: usize, vector: u8, level: bool) {
        let l = &mut self.cpus[cpu];
        if !l.hw_enabled() {
            return;
        }
        if vector < 16 {
            l.esr_pending |= Esr::RECVILL.mask();
            self.error_interrupt(cpu);
            return;
        }
        if !l.spiv.is_set(Spiv::APIC_ENABLED) {
            return;
        }
        set_bit(&mut l.irr, vector, true);
        set_bit(&mut l.tmr, vector, level);
    }

    fn error_interrupt(&mut self, cpu: usize) {
        let lvt = self.cpus[cpu].lvt[LVTERR];
        if !lvt.is_set(Lvt::MASKED) {
            let v = lvt.get(Lvt::VECTOR) as u8;
            if v >= 16 {
                self.raise(cpu, v, false);
            }
        }
    }

    /// CPUs a destination selects (`from` is the sender for shorthands).
    fn targets(&self, from: Option<usize>, dest: Dest) -> Vec<usize> {
        let n = self.cpus.len();
        match dest {
            Dest::SelfOnly => from.into_iter().collect(),
            Dest::All => (0..n).collect(),
            Dest::AllButSelf => (0..n).filter(|&c| Some(c) != from).collect(),
            Dest::Physical(id) => (0..n)
                .filter(|&c| {
                    let l = &self.cpus[c];
                    let bcast = if l.x2apic() { u32::MAX } else { 0xff };
                    id == bcast || l.id == id
                })
                .collect(),
            Dest::Logical(d) => (0..n)
                .filter(|&c| {
                    let l = &self.cpus[c];
                    if l.x2apic() {
                        d == u32::MAX || x2apic_logical_match(d, l.logical_id())
                    } else {
                        let ldr = l.ldr >> 24;
                        if l.dfr >> 28 == 0xf {
                            ldr & d != 0
                        } else {
                            // Cluster model: high nibble cluster, low nibble bits.
                            (d >> 4 == 0xf || d >> 4 == ldr >> 4) && d & ldr & 0xf != 0
                        }
                    }
                })
                .collect(),
        }
    }

    fn deliver(&mut self, from: Option<usize>, ipi: Ipi, level: bool) -> bool {
        let targets: Vec<usize> = self
            .targets(from, ipi.dest)
            .into_iter()
            .filter(|c| !self.dead.contains(c))
            .collect();
        let targets = if ipi.mode == DeliveryMode::LowestPrio {
            targets.into_iter().take(1).collect()
        } else {
            targets
        };
        for &c in &targets {
            match ipi.mode {
                DeliveryMode::Fixed | DeliveryMode::LowestPrio => self.raise(c, ipi.vector, level),
                DeliveryMode::Nmi => self.cpus[c].nmis += 1,
                DeliveryMode::Smi => self.cpus[c].smis += 1,
                DeliveryMode::ExtInt => self.cpus[c].extints += 1,
                DeliveryMode::Init => {
                    if ipi.trigger == Trigger::Level && !ipi.assert {
                        self.cpus[c].init_deasserts += 1;
                    } else {
                        self.cpus[c].inits += 1;
                        if !self.cpus[c].apic_base.is_set(ApicBase::BSP) {
                            self.cpus[c].reset_regs();
                        }
                    }
                }
                DeliveryMode::StartUp => {
                    if self.cpus[c].inits > 0 {
                        self.cpus[c].sipis.push(ipi.vector);
                    }
                }
                DeliveryMode::RemoteRead => {}
            }
        }
        !targets.is_empty()
    }

    fn send_ipi(&mut self, from: usize, ipi: Ipi) {
        let l = &self.cpus[from];
        if !l.sw_enabled() && !matches!(ipi.mode, DeliveryMode::Init | DeliveryMode::StartUp) {
            // A software-disabled APIC still sends INIT/STARTUP (the BSP
            // can start APs before enabling itself) but nothing else.
            return;
        }
        if matches!(ipi.mode, DeliveryMode::Fixed | DeliveryMode::LowestPrio) && ipi.vector < 16 {
            self.cpus[from].esr_pending |= Esr::SENDILL.mask();
            self.error_interrupt(from);
            return;
        }
        let level = ipi.trigger == Trigger::Level;
        if !self.deliver(Some(from), ipi, level)
            && matches!(ipi.dest, Dest::Physical(_) | Dest::Logical(_))
        {
            self.cpus[from].esr_pending |= Esr::SEND_ACC.mask();
            self.error_interrupt(from);
        }
    }

    fn do_eoi(&mut self, cpu: usize) {
        let l = &mut self.cpus[cpu];
        l.eois += 1;
        let Some(v) = highest_vector(&l.isr) else {
            return;
        };
        set_bit(&mut l.isr, v, false);
        let level = test_bit(&l.tmr, v);
        let suppress = self.cfg.directed_eoi && l.spiv.is_set(Spiv::DIRECTED_EOI);
        if level && !suppress {
            self.ioapic_eoi(v);
        }
    }

    /// An EOI message for `vector` reaches the I/O APIC (broadcast or the
    /// EOI register).
    fn ioapic_eoi(&mut self, vector: u8) {
        for pin in 0..self.io.rte.len() {
            let e = self.io.rte[pin];
            if e.get(Rte::VECTOR) as u8 == vector && e.is_set(Rte::IRR) {
                if self.irr_stuck.contains(&(pin as u8)) {
                    continue;
                }
                self.io.rte[pin] = e.without(Rte::IRR);
                self.evaluate(pin as u8);
            }
        }
    }

    /// Re-examine input `pin` after its level, entry or remote IRR changed.
    fn evaluate(&mut self, pin: u8) {
        let p = usize::from(pin);
        let e = self.io.rte[p];
        let asserted = self.io.asserted(p);
        let rising = asserted && !self.io.was_asserted[p];
        self.io.was_asserted[p] = asserted;
        if e.is_set(Rte::MASKED) {
            return;
        }
        if e.is_set(Rte::IS_LEVEL) {
            if asserted && !e.is_set(Rte::IRR) {
                self.io.rte[p] = e.with(Rte::IRR, 1);
                let as_edge = self.level_as_edge.contains(&pin);
                self.send_rte(e, !as_edge);
            }
        } else if rising {
            self.send_rte(e, false);
        }
    }

    fn send_rte(&mut self, e: Rte, level: bool) {
        let route = apic::Route::decode(e);
        let dest = if route.logical {
            Dest::Logical(route.dest)
        } else {
            Dest::Physical(route.dest)
        };
        let ipi = Ipi {
            vector: route.vector,
            mode: route.mode,
            dest,
            trigger: route.trigger,
            assert: true,
        };
        self.deliver(None, ipi, level);
    }

    // --- timer ----------------------------------------------------------------------

    fn timer_counts(&self, cpu: usize) -> u64 {
        let l = &self.cpus[cpu];
        let ns = self.now.since(l.timer_start).as_nanos();
        (ns * u128::from(self.cfg.bus_hz) / (1_000_000_000 * u128::from(l.divisor()))) as u64
    }

    fn tmcct(&self, cpu: usize) -> u32 {
        let l = &self.cpus[cpu];
        if l.tmict == 0 || l.timer_mode() == LVT_TIMER_TSCDEADLINE {
            return 0;
        }
        let c = self.timer_counts(cpu);
        let t = u64::from(l.tmict);
        if l.timer_mode() == LVT_TIMER_PERIODIC {
            (t - c % t) as u32
        } else {
            t.saturating_sub(c) as u32
        }
    }

    /// When the timer of `cpu` next expires.
    fn timer_due(&self, cpu: usize) -> Option<Instant> {
        let l = &self.cpus[cpu];
        let count_ns = |counts: u64| -> u64 {
            (u128::from(counts) * u128::from(l.divisor()) * 1_000_000_000)
                .div_ceil(u128::from(self.cfg.bus_hz)) as u64
        };
        match l.timer_mode() {
            LVT_TIMER_TSCDEADLINE => {
                if l.deadline == 0 {
                    return None;
                }
                let ns = (u128::from(l.deadline) * 1_000_000_000)
                    .div_ceil(u128::from(self.cfg.tsc_hz)) as u64;
                Some(Instant::from_nanos(ns))
            }
            LVT_TIMER_PERIODIC if l.tmict != 0 => Some(Instant::from_nanos(
                l.timer_start.as_nanos() + count_ns(u64::from(l.tmict) * (l.periods_done + 1)),
            )),
            0 if l.tmict != 0 && !l.oneshot_fired => Some(Instant::from_nanos(
                l.timer_start.as_nanos() + count_ns(u64::from(l.tmict)),
            )),
            _ => None,
        }
    }

    fn run_timers(&mut self) -> Option<Instant> {
        let mut next: Option<Instant> = None;
        for cpu in 0..self.cpus.len() {
            while let Some(due) = self.timer_due(cpu) {
                if due > self.now {
                    next = Some(next.map_or(due, |n| n.min(due)));
                    break;
                }
                let l = &mut self.cpus[cpu];
                match l.timer_mode() {
                    LVT_TIMER_TSCDEADLINE => l.deadline = 0,
                    LVT_TIMER_PERIODIC => {
                        // Coalesce: one IRR bit however many periods passed.
                        let periods = self.timer_counts(cpu) / u64::from(self.cpus[cpu].tmict);
                        self.cpus[cpu].periods_done = periods;
                    }
                    _ => l.oneshot_fired = true,
                }
                let lvtt = self.cpus[cpu].lvt[LVTT];
                if !lvtt.is_set(Lvt::MASKED) {
                    self.raise(cpu, lvtt.get(Lvt::VECTOR) as u8, false);
                }
            }
        }
        next
    }

    fn start_timer(&mut self, cpu: usize, tmict: u32) {
        let now = self.now;
        let l = &mut self.cpus[cpu];
        if l.timer_mode() == LVT_TIMER_TSCDEADLINE {
            return;
        }
        l.tmict = tmict;
        l.timer_start = now;
        l.oneshot_fired = false;
        l.periods_done = 0;
    }

    // --- register file (xAPIC offsets) ------------------------------------------------

    fn lapic_read(&mut self, cpu: usize, off: usize, x2: bool) -> u32 {
        let l = &self.cpus[cpu];
        match off {
            ID => {
                if x2 {
                    l.id
                } else {
                    l.id << 24
                }
            }
            LVR => {
                u32::from(self.cfg.version)
                    | u32::from(self.cfg.maxlvt) << 16
                    | u32::from(self.cfg.directed_eoi) << 24
            }
            TASKPRI => l.tpr,
            PROCPRI => u32::from(l.ppr()),
            LDR => l.logical_id(),
            DFR => l.dfr,
            SPIV => l.spiv.0,
            ISR..=ISR_LAST => l.isr[(off - ISR) / 0x10],
            TMR..=TMR_LAST => l.tmr[(off - TMR) / 0x10],
            IRR..=IRR_LAST => l.irr[(off - IRR) / 0x10],
            ESR => l.esr,
            ICR => {
                let busy =
                    !x2 && (self.icr_stuck || l.icr_busy_until.is_some_and(|t| self.now < t));
                Icr(l.icr_lo).with(Icr::BUSY, u32::from(busy)).0
            }
            ICR2 => l.icr_hi,
            TMICT => l.tmict,
            TMCCT => self.tmcct(cpu),
            TDCR => l.tdcr.0,
            o if LVT_OFFSETS.contains(&o) => {
                let i = LVT_OFFSETS.iter().position(|&x| x == o).unwrap();
                l.lvt[i].0
            }
            _ => 0,
        }
    }

    fn lapic_write(&mut self, cpu: usize, off: usize, v: u32, x2: bool) {
        match off {
            ID if !x2 => self.cpus[cpu].id = v >> 24,
            TASKPRI => self.cpus[cpu].tpr = v & 0xff,
            EOI => self.do_eoi(cpu),
            LDR if !x2 => self.cpus[cpu].ldr = v & 0xff00_0000,
            DFR if !x2 => self.cpus[cpu].dfr = v | 0x0fff_ffff,
            SPIV => {
                let mask = 0x3ff | if self.cfg.directed_eoi { 1 << 12 } else { 0 };
                let l = &mut self.cpus[cpu];
                l.spiv = Spiv(v & mask);
                if !l.spiv.is_set(Spiv::APIC_ENABLED) {
                    for e in &mut l.lvt {
                        *e = e.with(Lvt::MASKED, 1);
                    }
                }
            }
            ESR => {
                let l = &mut self.cpus[cpu];
                l.esr = l.esr_pending;
                l.esr_pending = 0;
            }
            ICR => {
                let now = self.now;
                let l = &mut self.cpus[cpu];
                l.icr_lo = v & !Icr::BUSY.mask();
                if self.icr_stuck && !x2 {
                    return;
                }
                if !x2 && !self.cfg.icr_delay.is_zero() {
                    l.icr_busy_until = Some(now + self.cfg.icr_delay);
                }
                let dest = if x2 { l.icr_hi } else { l.icr_hi >> 24 };
                let ipi = Ipi::decode(Icr(v), dest);
                self.send_ipi(cpu, ipi);
            }
            ICR2 if !x2 => self.cpus[cpu].icr_hi = v & 0xff00_0000,
            TMICT => self.start_timer(cpu, v),
            TDCR => self.cpus[cpu].tdcr = Tdcr(v & 0xb),
            SELF_IPI if x2 => self.raise(cpu, v as u8, false),
            o if LVT_OFFSETS.contains(&o) => {
                let i = LVT_OFFSETS.iter().position(|&x| x == o).unwrap();
                if i == 0 && self.cfg.maxlvt < 6 {
                    return;
                }
                let l = &mut self.cpus[cpu];
                // Writable: vector, mode, polarity, level, mask, timer mode.
                let mut new = Lvt(v & 0x7_a7ff);
                if !l.spiv.is_set(Spiv::APIC_ENABLED) {
                    new = new.with(Lvt::MASKED, 1);
                }
                if i == LVTT {
                    let old_mode = l.timer_mode();
                    let mut mode = new.get(Lvt::TIMER_MODE);
                    if mode == LVT_TIMER_TSCDEADLINE && !self.cfg.tsc_deadline {
                        mode = 0;
                        new = new.with(Lvt::TIMER_MODE, 0);
                    }
                    if mode != old_mode {
                        // SDM 11.5.4.1: changing mode disarms the timer.
                        l.tmict = 0;
                        l.deadline = 0;
                    }
                }
                l.lvt[i] = new;
            }
            _ => {
                if !x2 && !(0x20..0x400).contains(&off) {
                    self.cpus[cpu].esr_pending |= Esr::ILLREGA.mask();
                }
            }
        }
    }

    // --- MSRs --------------------------------------------------------------------------

    fn gp(&mut self, cpu: usize) {
        self.cpus[cpu].gp_faults += 1;
    }

    /// `rdmsr` on CPU `cpu`.
    pub fn rdmsr(&mut self, cpu: usize, msr: u32) -> u64 {
        match msr {
            MSR_IA32_APICBASE => self.cpus[cpu].apic_base.0,
            MSR_IA32_TSC => self.tsc(),
            MSR_IA32_TSC_DEADLINE if self.cfg.tsc_deadline => {
                let l = &self.cpus[cpu];
                if l.timer_mode() == LVT_TIMER_TSCDEADLINE {
                    l.deadline
                } else {
                    0
                }
            }
            MSR_IA32_ARCH_CAPABILITIES => {
                if self.cfg.x2apic_locked {
                    ARCH_CAP_XAPIC_DISABLE
                } else {
                    0
                }
            }
            MSR_IA32_XAPIC_DISABLE_STATUS if self.cfg.x2apic_locked => LEGACY_XAPIC_DISABLED,
            0x800..=0x8ff => {
                let off = ((msr - APIC_BASE_MSR) as usize) << 4;
                let readable = matches!(
                    off,
                    ID | LVR | TASKPRI | PROCPRI | LDR | SPIV | ISR
                        ..=IRR_LAST | ESR | ICR | TMICT | TMCCT | TDCR
                ) || LVT_OFFSETS.contains(&off);
                if !self.cpus[cpu].x2apic() || !readable {
                    self.gp(cpu);
                    return 0;
                }
                if off == ICR {
                    let l = &self.cpus[cpu];
                    return u64::from(l.icr_hi) << 32 | u64::from(l.icr_lo);
                }
                u64::from(self.lapic_read(cpu, off, true))
            }
            _ => {
                self.gp(cpu);
                0
            }
        }
    }

    /// `wrmsr` on CPU `cpu`.
    pub fn wrmsr(&mut self, cpu: usize, msr: u32, v: u64) {
        match msr {
            MSR_IA32_APICBASE => self.write_apic_base(cpu, ApicBase(v)),
            MSR_IA32_TSC_DEADLINE if self.cfg.tsc_deadline => {
                let l = &mut self.cpus[cpu];
                if l.timer_mode() == LVT_TIMER_TSCDEADLINE {
                    l.deadline = v;
                }
            }
            0x800..=0x8ff => {
                let off = ((msr - APIC_BASE_MSR) as usize) << 4;
                let writable = matches!(
                    off,
                    TASKPRI | EOI | SPIV | ESR | ICR | TMICT | TDCR | SELF_IPI
                ) || LVT_OFFSETS.contains(&off);
                let reserved_eoi = off == EOI && v != 0;
                if !self.cpus[cpu].x2apic() || !writable || reserved_eoi {
                    self.gp(cpu);
                    return;
                }
                if off == ICR {
                    self.cpus[cpu].icr_hi = (v >> 32) as u32;
                }
                self.lapic_write(cpu, off, v as u32, true);
            }
            _ => self.gp(cpu),
        }
    }

    fn write_apic_base(&mut self, cpu: usize, new: ApicBase) {
        use apic::Mode;
        let old = self.cpus[cpu].apic_base;
        let (from, to) = (Mode::of(old), Mode::of(new));
        let legal = match (from, to) {
            (_, Mode::Invalid) => false,
            (a, b) if a == b => true,
            (Mode::X2Apic, Mode::XApic) | (Mode::Disabled, Mode::X2Apic) => false,
            (Mode::X2Apic, _) if self.cfg.x2apic_locked => false,
            (_, Mode::X2Apic) => self.cfg.x2apic,
            _ => true,
        };
        if !legal {
            self.gp(cpu);
            return;
        }
        let l = &mut self.cpus[cpu];
        // BSP is read-only.
        l.apic_base = ApicBase(new.0 & !ApicBase::BSP.mask() | old.0 & ApicBase::BSP.mask());
        if to == Mode::Disabled && from != Mode::Disabled {
            l.reset_regs();
        }
    }
}

impl DwordRegs for ApicModel {
    fn read_dword(&mut self, _cx: &mut Ctx, offset: usize) -> u32 {
        if !self.presence.is_present() {
            return u32::MAX;
        }
        if (IOAPIC_BASE..IOAPIC_BASE + IOAPIC_LEN).contains(&offset) {
            return self.ioapic_read(offset - IOAPIC_BASE);
        }
        if offset < LAPIC_BASE + APIC_PAGE_LEN {
            let cpu = self.current;
            let l = &self.cpus[cpu];
            if l.x2apic() || !l.hw_enabled() {
                return u32::MAX;
            }
            return self.lapic_read(cpu, offset - LAPIC_BASE, false);
        }
        0
    }
    fn write_dword(&mut self, _cx: &mut Ctx, offset: usize, value: u32) {
        if !self.presence.is_present() {
            return;
        }
        if (IOAPIC_BASE..IOAPIC_BASE + IOAPIC_LEN).contains(&offset) {
            self.ioapic_write(offset - IOAPIC_BASE, value);
            return;
        }
        if offset < LAPIC_BASE + APIC_PAGE_LEN {
            let cpu = self.current;
            let l = &self.cpus[cpu];
            if l.x2apic() || !l.hw_enabled() {
                return;
            }
            self.lapic_write(cpu, offset - LAPIC_BASE, value, false);
        }
    }
}

impl ApicModel {
    fn ioapic_read(&mut self, off: usize) -> u32 {
        match off {
            IOREGSEL => self.io.index,
            IOWIN => {
                let n = self.io.rte.len();
                match self.io.index {
                    IO_APIC_REG_ID | IO_APIC_REG_ARB => u32::from(self.io.id) << 24,
                    IO_APIC_REG_VERSION => {
                        u32::from(self.cfg.ioapic_version) | ((n as u32 - 1) << 16)
                    }
                    i @ 0x10.. if ((i - 0x10) / 2) < n as u32 => {
                        let e = self.io.rte[((i - 0x10) / 2) as usize];
                        if i % 2 == 0 { e.w1() } else { e.w2() }
                    }
                    _ => 0,
                }
            }
            _ => 0,
        }
    }

    fn ioapic_write(&mut self, off: usize, v: u32) {
        match off {
            IOREGSEL => self.io.index = v & 0xff,
            IOWIN => {
                let n = self.io.rte.len() as u32;
                match self.io.index {
                    IO_APIC_REG_ID => self.io.id = (v >> 24) as u8 & 0xf,
                    i @ 0x10.. if (i - 0x10) / 2 < n => {
                        let pin = ((i - 0x10) / 2) as usize;
                        let old = self.io.rte[pin];
                        let ro = Rte::IRR.mask() | Rte::DELIVERY_STATUS.mask();
                        let mut new = if i % 2 == 0 {
                            Rte::from_words(v, old.w2())
                        } else {
                            Rte::from_words(old.w1(), v)
                        };
                        new = Rte(new.0 & !ro | old.0 & ro);
                        // The 82093AA trick: switching to edge clears remote IRR.
                        if !new.is_set(Rte::IS_LEVEL) && !self.irr_stuck.contains(&(pin as u8)) {
                            new = new.without(Rte::IRR);
                        }
                        self.io.rte[pin] = new;
                        self.evaluate(pin as u8);
                    }
                    _ => {}
                }
            }
            IOEOI if self.cfg.ioapic_version >= 0x20 => {
                self.io.eoi_writes += 1;
                self.ioapic_eoi(v as u8);
            }
            _ => {}
        }
    }
}

impl Device for ApicModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        // TMCCT, the TSC and the busy bit depend on the current time.
        sim::catch_up(self, cx);
        self.read_dwords(cx, offset, width)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        sim::catch_up(self, cx);
        self.write_dwords(cx, offset, width, value);
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let now = cx.now();
        self.now = self.now.max(now);
        self.run_timers()
    }
    /// CPU 0 has a deliverable interrupt.
    fn irq_asserted(&self) -> bool {
        self.cpus[0].deliverable().is_some()
    }
    /// Vector `n` is CPU `n`'s interrupt line.
    fn asserted_vectors(&self) -> Vec<u16> {
        (0..self.cpus.len())
            .filter(|&c| self.cpus[c].deliverable().is_some())
            .map(|c| c as u16)
            .collect()
    }
}

/// CPU `cpu`'s MSRs on a simulated APIC: the [`apic::Msr`] a test
/// hands the driver.
#[derive(Clone)]
pub struct ModelMsr {
    sim: Sim<ApicModel>,
    cpu: usize,
}

impl ModelMsr {
    /// CPU `cpu` of `sim`.
    #[must_use]
    pub fn new(sim: &Sim<ApicModel>, cpu: usize) -> Self {
        Self {
            sim: sim.clone(),
            cpu,
        }
    }
    fn with<R>(&self, f: impl FnOnce(&mut ApicModel, usize) -> R) -> R {
        // Bring the model to the current time first (the TSC, timers).
        self.sim.tick();
        self.sim.with_device(|m, _| f(m, self.cpu))
    }
}

impl core::fmt::Debug for ModelMsr {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "ModelMsr({})", self.cpu)
    }
}

impl apic::Msr for ModelMsr {
    fn rdmsr(&self, msr: u32) -> u64 {
        self.with(|m, c| m.rdmsr(c, msr))
    }
    fn wrmsr(&self, msr: u32, value: u64) {
        self.with(|m, c| m.wrmsr(c, msr, value));
    }
    fn wrmsr_fence(&self) {
        self.with(|m, c| m.cpus[c].wrmsr_fences += 1);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::BusAddr;

    fn rd(m: &mut ApicModel, off: usize) -> u32 {
        let mut bus = Ctx::new(BusAddr(0));
        m.read_dwords(&mut bus, off, Width::W32) as u32
    }
    fn wr(m: &mut ApicModel, off: usize, v: u32) {
        let mut bus = Ctx::new(BusAddr(0));
        m.write_dwords(&mut bus, off, Width::W32, u64::from(v));
    }

    #[test]
    fn reset_state_matches_qemu() {
        let mut m = ApicModel::new(ModelConfig::default());
        assert_eq!(rd(&mut m, 0x30), 0x0005_0014);
        assert_eq!(rd(&mut m, 0xf0), 0xff);
        assert_eq!(rd(&mut m, 0x320), 0x1_0000);
        assert_eq!(m.apic_base(0).0, 0xfee0_0900);
        wr(&mut m, IOAPIC_BASE, 1);
        assert_eq!(rd(&mut m, IOAPIC_BASE + 0x10), 0x0017_0020);
        wr(&mut m, IOAPIC_BASE, 0x10);
        assert_eq!(rd(&mut m, IOAPIC_BASE + 0x10), 0x1_0000);
        m.vanish();
        assert_eq!(rd(&mut m, 0x30), u32::MAX);
    }

    #[test]
    fn level_pin_delivers_once_until_eoi() {
        let mut m = ApicModel::new(ModelConfig::default());
        wr(&mut m, 0xf0, 0x1ff);
        // Pin 3 → vector 0x41, level, active high, unmasked.
        wr(&mut m, IOAPIC_BASE, 0x17);
        wr(&mut m, IOAPIC_BASE + 0x10, 0);
        wr(&mut m, IOAPIC_BASE, 0x16);
        wr(&mut m, IOAPIC_BASE + 0x10, 0x8041);
        m.set_line(3, true);
        assert!(m.irr(0, 0x41) && m.tmr(0, 0x41) && m.remote_irr(3));
        assert_eq!(m.accept(0), Some(0x41));
        assert!(m.isr(0, 0x41));
        // Still high: no second delivery while remote IRR is set.
        m.set_line(3, true);
        assert!(!m.irr(0, 0x41));
        wr(&mut m, 0xb0, 0);
        // EOI broadcast clears remote IRR and the still-high line refires.
        assert!(m.irr(0, 0x41));
        m.set_line(3, false);
        assert_eq!(m.accept(0), Some(0x41));
        wr(&mut m, 0xb0, 0);
        assert!(!m.remote_irr(3) && !m.irr(0, 0x41));
    }

    #[test]
    fn timer_one_shot_and_periodic() {
        let mut m = ApicModel::new(ModelConfig::default());
        wr(&mut m, 0xf0, 0x1ff);
        wr(&mut m, 0x3e0, 3); // /16
        wr(&mut m, 0x320, 0x30);
        wr(&mut m, 0x380, 1000); // 16 µs at 1 GHz / 16
        assert_eq!(m.run_timers(), Some(Instant::from_nanos(16_000)));
        m.now = Instant::from_nanos(8_000);
        assert_eq!(rd(&mut m, 0x390), 500);
        m.now = Instant::from_nanos(16_000);
        assert_eq!(m.run_timers(), None);
        assert!(m.irr(0, 0x30));
        assert_eq!(rd(&mut m, 0x390), 0);
        m.accept(0);
        wr(&mut m, 0xb0, 0);
        wr(&mut m, 0x320, 0x2_0031);
        wr(&mut m, 0x380, 1000);
        m.now = Instant::from_nanos(16_000 + 40_000);
        m.run_timers();
        assert!(m.irr(0, 0x31));
        assert_eq!(rd(&mut m, 0x390), 500);
    }

    #[test]
    fn apic_base_state_machine() {
        let mut m = ApicModel::new(ModelConfig::default());
        m.wrmsr(0, 0x802, 0);
        assert_eq!(m.gp_faults(0), 1, "x2APIC MSR in xAPIC mode");
        m.wrmsr(0, MSR_IA32_APICBASE, 0xfee0_0d00);
        assert_eq!(m.rdmsr(0, 0x802), 0);
        assert_eq!(rd(&mut m, 0x30), u32::MAX, "MMIO off in x2APIC mode");
        m.wrmsr(0, MSR_IA32_APICBASE, 0xfee0_0900);
        assert_eq!(m.gp_faults(0), 2, "x2APIC → xAPIC directly");
        m.wrmsr(0, MSR_IA32_APICBASE, 0xfee0_0100);
        m.wrmsr(0, MSR_IA32_APICBASE, 0xfee0_0900);
        assert_eq!(m.gp_faults(0), 2);
        assert_eq!(rd(&mut m, 0x20), 0);
    }
}
