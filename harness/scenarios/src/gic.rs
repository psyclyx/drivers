//! The interrupt controller through `halos-gic`, with real interrupts.
//!
//! QEMU virt's GIC is a GICv3 with `-M virt,gic-version=3` (distributor
//! `0x08000000`, redistributors from `0x080a0000`) and a GICv2 otherwise
//! (CPU interface `0x08010000`); the scenario reads `PIDR2` and drives
//! whichever is there.
//!
//! * `gic_timer_irq`: Linux's bring-up (`gic_init_bases` → `gic_dist_init`,
//!   `gic_populate_rdist`, `gic_enable_redist`, `gic_cpu_init`), then three
//!   interrupts delivered end to end and acknowledged through the CPU
//!   interface: the virtual timer's PPI (INTID 27, level) raised by
//!   `halos-arm-timer` 1 ms after arming it, an SGI this PE sends itself,
//!   and an SPI made pending through the distributor. Each is EOId, and
//!   the timer's line must drop once its handler masks it.
//!
//! `PSTATE.I` stays set throughout (the harness has no IRQ vector), which
//! does not stop the GIC signalling the PE: `ICC_IAR1_EL1`/`GICC_IAR`
//! acknowledge regardless, and `ISR_EL1.I` shows the line.

use core::arch::asm;
use core::time::Duration;
use halos::pure::drivers::{gic, hw};

use halos::pure::drivers::gic::regs::{IccCtlr, IccSre, Sgi1r};
use halos::pure::drivers::gic::{
    Config, CpuIf, CpuInterface, Distributor, Firmware, Priorities, Redistributor, Trigger, rdist,
    v2,
};
use halos::pure::drivers::hw::Mmio;
use halos::pure::drivers::hw::hal::block_on;
use halos::pure::drivers::hw::wait::{self, Bound};

use crate::arm_timer;
use crate::ctx::Ctx;
use crate::mmio::{Mapped, map};
use crate::runner::Result;
use crate::{ensure, fail, println, skip};

/// `VIRT_GIC_DIST`.
const GICD: usize = 0x0800_0000;
/// `VIRT_GIC_REDIST`, and its size with `highmem=off`.
const GICR: usize = 0x080a_0000;
const GICR_LEN: usize = 0x00f6_0000;
/// `VIRT_GIC_CPU` (GICv2).
const GICC: usize = 0x0801_0000;
const GICC_LEN: usize = 0x1_0000;
/// The virtual timer's PPI (DT `<1 11 4>`).
const TIMER_PPI: u32 = 27;
/// An SPI nothing on `virt` drives (SPIs 0..15 and the PCIe INTx are used).
const SOFT_SPI: u32 = 32 + 60;
/// The SGI this PE sends itself.
const SGI: u32 = 3;

/// `ICC_*_EL1` of the PE running this code.
pub struct Icc;

macro_rules! mrs {
    ($reg:literal) => {{
        let v: u64;
        // SAFETY: reading a GICv3 CPU-interface register at EL1 with
        // ICC_SRE_EL1.SRE set; the only side effect (IAR acknowledging)
        // is the one the caller asked for.
        unsafe { asm!(concat!("mrs {}, ", $reg), out(reg) v, options(nostack, preserves_flags)) };
        v
    }};
}
macro_rules! msr {
    ($reg:literal, $v:expr) => {{
        let v: u64 = $v;
        // SAFETY: writing a GICv3 CPU-interface register at EL1; it changes
        // only the interrupt state this harness owns.
        unsafe { asm!(concat!("msr ", $reg, ", {}"), in(reg) v, options(nostack, preserves_flags)) };
    }};
}

impl CpuIf for Icc {
    fn sre(&self) -> IccSre {
        IccSre(mrs!("icc_sre_el1") as u32)
    }
    fn set_sre(&self, v: IccSre) {
        msr!("icc_sre_el1", u64::from(v.0));
        self.isb();
    }
    fn ctlr(&self) -> IccCtlr {
        IccCtlr(mrs!("icc_ctlr_el1") as u32)
    }
    fn set_ctlr(&self, v: IccCtlr) {
        msr!("icc_ctlr_el1", u64::from(v.0));
        self.isb();
    }
    fn pmr(&self) -> u8 {
        mrs!("icc_pmr_el1") as u8
    }
    fn set_pmr(&self, v: u8) {
        msr!("icc_pmr_el1", u64::from(v));
    }
    fn set_bpr1(&self, v: u32) {
        msr!("icc_bpr1_el1", u64::from(v));
    }
    fn set_ap0r(&self, n: u32, v: u32) {
        let v = u64::from(v);
        match n {
            0 => msr!("icc_ap0r0_el1", v),
            1 => msr!("icc_ap0r1_el1", v),
            2 => msr!("icc_ap0r2_el1", v),
            _ => msr!("icc_ap0r3_el1", v),
        }
    }
    fn set_ap1r(&self, n: u32, v: u32) {
        let v = u64::from(v);
        match n {
            0 => msr!("icc_ap1r0_el1", v),
            1 => msr!("icc_ap1r1_el1", v),
            2 => msr!("icc_ap1r2_el1", v),
            _ => msr!("icc_ap1r3_el1", v),
        }
    }
    fn set_igrpen1(&self, enable: bool) {
        msr!("icc_igrpen1_el1", u64::from(enable));
        self.isb();
    }
    fn iar1(&self) -> u32 {
        mrs!("icc_iar1_el1") as u32
    }
    fn set_eoir1(&self, intid: u32) {
        msr!("icc_eoir1_el1", u64::from(intid));
    }
    fn set_dir(&self, intid: u32) {
        msr!("icc_dir_el1", u64::from(intid));
        self.isb();
    }
    fn rpr(&self) -> u8 {
        mrs!("icc_rpr_el1") as u8
    }
    fn hppir1(&self) -> u32 {
        mrs!("icc_hppir1_el1") as u32
    }
    fn set_sgi1r(&self, v: Sgi1r) {
        msr!("icc_sgi1r_el1", v.0);
    }
    fn isb(&self) {
        // SAFETY: a context synchronisation barrier has no other effect.
        unsafe { asm!("isb", options(nomem, nostack, preserves_flags)) };
    }
}

fn mpidr() -> u64 {
    let v: u64;
    // SAFETY: reading MPIDR_EL1 has no side effects.
    unsafe { asm!("mrs {}, mpidr_el1", out(reg) v, options(nomem, nostack, preserves_flags)) };
    v
}

/// `ISR_EL1.I`: the GIC is signalling an IRQ to this PE.
fn isr_irq() -> bool {
    let v: u64;
    // SAFETY: reading ISR_EL1 has no side effects.
    unsafe { asm!("mrs {}, isr_el1", out(reg) v, options(nomem, nostack, preserves_flags)) };
    v & (1 << 7) != 0
}

/// Poll `ack` for up to 1 s: generous, so a loaded host that deschedules
/// the vCPU cannot fail a delivery that is only late. Early delivery is
/// judged against the guest counter, from before the timer is armed.
fn wait_ack<T>(ctx: &Ctx, mut ack: impl FnMut() -> Option<T>) -> Option<T> {
    let bound = Bound::new(Duration::from_secs(1), Duration::from_micros(10));
    block_on(wait::until(&ctx.hal, Delivered, bound, &mut ack), || {}).ok()
}

/// Bring the GIC up and take three interrupts.
pub fn timer_irq(ctx: &mut Ctx) -> Result {
    // SAFETY: the distributor on `-M virt` (64 KiB on GICv3, 4 KiB on
    // GICv2), device memory, used only by this scenario.
    let gicd = unsafe { map("gic-dist", GICD as *mut u8, 0x1_0000) };
    // GICv2's ICPIDR2 first: its distributor is one 4 KiB page, so GICv3's
    // GICD_PIDR2 at 0xffe8 would abort there, while 0xfe8 is a reserved
    // RAZ word on GICv3.
    if gicd.read32(0xfe8) & 0xf0 == 0x20 {
        return gicv2(ctx, gicd);
    }
    let v3 = gicd.read32(0xffe8) & 0xf0;
    if v3 == 0x30 || v3 == 0x40 {
        return gicv3(ctx, gicd);
    }
    skip!("no GIC at {GICD:#x}")
}

fn gicv3(ctx: &mut Ctx, gicd: Mapped) -> Result {
    let hal = &ctx.hal;
    // EL1 without EL2: Linux runs EOI mode 0 (`!is_hyp_mode_available()`).
    let cfg = Config::for_regs(&gicd, &Firmware::default(), false);
    let dist = match Distributor::new(gicd, cfg) {
        Ok(d) => d,
        Err(e) => fail!("distributor: {e}"),
    };
    let mut cpu = CpuInterface::new(Icc, &cfg);
    if let Err(e) = cpu.enable_sre() {
        fail!("{e}");
    }
    let prio = Priorities::new(cpu.has_group0(), dist.security_disabled());
    let aff = gic::cpu_to_affinity(mpidr(), false);
    println!(
        "  GICv{} IIDR {:#010x}: {} SPIs, {} priority bits, quirks {:?}, {prio:?}",
        dist.arch(),
        dist.iidr().0,
        dist.line_nr() - 32,
        cpu.pribits(),
        cfg.quirks
    );
    if let Err(e) = block_on(dist.init(hal, &prio, aff), || {}) {
        fail!("gic_dist_init: {e}");
    }
    // SAFETY: the redistributor region on `-M virt,highmem=off`.
    let region = unsafe { map("gic-redist", GICR as *mut u8, GICR_LEN) };
    let off = match rdist::find(&region, GICR_LEN, None, false, aff) {
        Ok(o) => o,
        Err(e) => fail!("gic_populate_rdist: {e}"),
    };
    // SAFETY: this PE's RD_base + SGI_base frames inside that region.
    let rd_regs = unsafe { map("gic-redist", (GICR + off) as *mut u8, 0x2_0000) };
    let rd = match Redistributor::new(rd_regs, cfg) {
        Ok(r) => r,
        Err(e) => fail!("redistributor: {e}"),
    };
    if let Err(e) = block_on(rd.wake(hal), || {}) {
        fail!("gic_enable_redist: {e}");
    }
    if let Err(e) = block_on(rd.init(hal, &prio), || {}) {
        fail!("gic_cpu_init: {e}");
    }
    cpu.init(prio.group0);
    println!(
        "  redistributor {} at +{off:#x} (aff {aff:#x}), {} PPIs, RSS {}",
        rd.processor_number(),
        rd.nr_ppis(),
        cpu.has_rss()
    );

    // 1. The virtual timer's PPI.
    let Ok(timer) = arm_timer::attach() else {
        fail!("arch timer attach");
    };
    ensure!(
        rd.set_trigger(TIMER_PPI, Trigger::Level) == Ok(true),
        "PPI 27 trigger"
    );
    ensure!(rd.enable(TIMER_PPI).is_ok(), "PPI 27 enable");
    ensure!(cpu.ack().is_none(), "something already pending");
    let t0 = hal.now();
    if let Err(e) = timer.set_next_event_ns(1_000_000) {
        fail!("timer: {e}");
    }
    let Some(intid) = wait_ack(ctx, || cpu.ack()) else {
        fail!(
            "no interrupt within 1 s (timer pending {}, HPPIR {:?})",
            timer.is_pending(),
            cpu.pending()
        );
    };
    let dt = hal.now() - t0;
    ensure!(
        intid == TIMER_PPI,
        "acknowledged INTID {intid}, wanted {TIMER_PPI}"
    );
    ensure!(dt >= Duration::from_millis(1), "delivered early: {dt:?}");
    ensure!(rd.is_active(TIMER_PPI) == Ok(true), "not active after IAR");
    ensure!(timer.take_irq(), "timer handler: not ours");
    cpu.eoi(intid);
    ensure!(
        rd.is_active(TIMER_PPI) == Ok(false),
        "still active after EOI"
    );
    ensure!(
        cpu.pending().is_none(),
        "line did not drop after IMASK: {:?}",
        cpu.pending()
    );
    timer.shutdown();
    println!(
        "  INTID {intid} (virtual timer) delivered after {dt:?}, running priority now {:#x}",
        cpu.running_priority()
    );

    // 2. An SGI to this PE.
    ensure!(rd.enable(SGI).is_ok(), "SGI enable");
    if let Err(e) = cpu.send_sgi(hal, &[aff], SGI) {
        fail!("send_sgi: {e}");
    }
    let irq_line = isr_irq();
    let Some(intid) = wait_ack(ctx, || cpu.ack()) else {
        fail!("SGI {SGI} not delivered");
    };
    ensure!(intid == SGI, "acknowledged INTID {intid}, wanted SGI {SGI}");
    cpu.eoi(intid);
    println!("  INTID {intid} (SGI to self) delivered; ISR_EL1.I was {irq_line}");

    // 3. An SPI, pending by software, routed here at init.
    ensure!(
        dist.routing(SOFT_SPI) == Ok(aff),
        "SPI routing {:?}",
        dist.routing(SOFT_SPI)
    );
    ensure!(dist.enable(SOFT_SPI).is_ok(), "SPI enable");
    ensure!(dist.set_pending(SOFT_SPI, true).is_ok(), "SPI pend");
    let Some(intid) = wait_ack(ctx, || cpu.ack()) else {
        fail!("SPI {SOFT_SPI} not delivered");
    };
    ensure!(
        intid == SOFT_SPI,
        "acknowledged INTID {intid}, wanted SPI {SOFT_SPI}"
    );
    cpu.eoi(intid);
    println!("  INTID {intid} (software-pended SPI) delivered");

    // Quiesce: everything this scenario enabled goes back off.
    if let Err(e) = block_on(dist.mask(hal, SOFT_SPI), || {}) {
        fail!("mask SPI: {e}");
    }
    if let Err(e) = block_on(rd.mask(hal, TIMER_PPI), || {}) {
        fail!("mask PPI: {e}");
    }
    // The sync half alone: the SGI is masked once RWP clears, which this
    // scenario does not need to wait for.
    ensure!(rd.mask_nowait(SGI).map(drop).is_ok(), "SGI mask");
    ensure!(cpu.pending().is_none(), "left something pending");
    Ok(())
}

fn gicv2(ctx: &mut Ctx, gicd: Mapped) -> Result {
    let hal = &ctx.hal;
    let cfg = Config::for_gicv2(&Firmware::default(), false, GICC_LEN);
    let dist = match v2::Distributor::new(gicd, cfg) {
        Ok(d) => d,
        Err(e) => fail!("distributor: {e}"),
    };
    // SAFETY: the GICv2 CPU interface on `-M virt`, banked per CPU.
    let cpu = v2::CpuInterface::new(unsafe { map("gic-cpu", GICC as *mut u8, GICC_LEN) }, &cfg);
    if let Err(e) = dist.init() {
        fail!("distributor init: {e}");
    }
    let mask = match cpu.init(&dist) {
        Ok(m) => m,
        Err(e) => fail!("CPU interface init: {e}"),
    };
    println!(
        "  GICv2: {} lines, {} CPU interface(s), this CPU's mask {mask:#x}",
        dist.gic_irqs(),
        dist.cpus()
    );

    let Ok(timer) = arm_timer::attach() else {
        fail!("arch timer attach");
    };
    ensure!(
        dist.set_trigger(TIMER_PPI, Trigger::Level).is_ok(),
        "PPI trigger"
    );
    ensure!(dist.enable(TIMER_PPI).is_ok(), "PPI enable");
    let t0 = hal.now();
    if let Err(e) = timer.set_next_event_ns(1_000_000) {
        fail!("timer: {e}");
    }
    let Some(a) = wait_ack(ctx, || cpu.ack()) else {
        fail!("no interrupt within 1 s");
    };
    ensure!(a.intid == TIMER_PPI, "acknowledged INTID {}", a.intid);
    ensure!(timer.take_irq(), "timer handler: not ours");
    cpu.eoi(a);
    timer.shutdown();
    println!(
        "  INTID {} (virtual timer) delivered after {:?}",
        a.intid,
        hal.now() - t0
    );

    ensure!(dist.enable(SGI).is_ok(), "SGI enable");
    ensure!(dist.send_sgi_self(SGI).is_ok(), "SGI");
    let Some(a) = wait_ack(ctx, || cpu.ack()) else {
        fail!("SGI not delivered");
    };
    ensure!(a.intid == SGI, "acknowledged INTID {}", a.intid);
    cpu.eoi(a);

    ensure!(dist.enable(SOFT_SPI).is_ok(), "SPI enable");
    ensure!(dist.set_pending(SOFT_SPI, true).is_ok(), "SPI pend");
    let Some(a) = wait_ack(ctx, || cpu.ack()) else {
        fail!("SPI not delivered");
    };
    ensure!(a.intid == SOFT_SPI, "acknowledged INTID {}", a.intid);
    cpu.eoi(a);
    println!("  SGI {SGI} and SPI {SOFT_SPI} delivered");
    for i in [TIMER_PPI, SGI, SOFT_SPI] {
        let _ = dist.mask(i);
    }
    Ok(())
}

/// What the scenario waits for: an interrupt to reach the CPU interface.
#[derive(Clone, Copy)]
struct Delivered;
impl hw::Label for Delivered {
    const DEVICE: &'static str = gic::DEVICE;
    fn name(&self) -> &'static str {
        "Delivered"
    }
}
