//! The local APIC and the I/O APIC through `halos-apic` against QEMU's
//! `apic` (xAPIC page at `0xfee0_0000`, and x2APIC MSRs when the CPU
//! model offers them) and `ioapic` at `0xfec0_0000`.
//!
//! Interrupts stay masked at the CPU (`IF` = 0) and delivery is observed
//! where it lands: the HPET's timer 2, level-triggered, routed through an
//! I/O APIC pin, shows up in the local APIC's IRR with its TMR bit and the
//! pin's remote IRR set; then for one instruction the scenario loads its
//! own IDT and executes `sti; nop; cli`, so the CPU takes the interrupt
//! (IRR → ISR) into a stub that records the vector, and the driver's EOI
//! (broadcast to the I/O APIC) ends it. The same for the LAPIC timer in
//! one-shot mode (calibrated against the TSC-backed `Hal::now`), a self
//! IPI, the TSC-deadline timer and the x2APIC mode where QEMU's CPU model
//! has them. The harness's IDT, the I/O APIC entries, the HPET timer and
//! the local APIC's virtual-wire state are restored at the end (Linux's
//! `disconnect_bsp_APIC`).

use core::arch::{asm, global_asm};
use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicU32, Ordering};
use core::time::Duration;
use halos::pure::drivers::{apic, hpet};

use halos::pure::drivers::apic::regs::Rte;
use halos::pure::drivers::apic::wire::cpuid::{CpuId, Features, Vendor};
use halos::pure::drivers::apic::{
    Config, Dest, IoApic, Ipi, LocalApic, Msr, Polarity, Timer, Transport, Trigger, X2Apic, XApic,
    mode,
};
use halos::pure::drivers::hpet::{Route as HpetRoute, Trigger as HpetTrigger};
use halos::pure::drivers::hw::{Hal, hal::block_on};

use crate::board::q35::{IOAPIC_BASE, LAPIC_BASE};
use crate::clock::HPET_BASE;
use crate::ctx::Ctx;
use crate::mmio::{Mapped, map};
use crate::runner::{Failure, Result};
use crate::{ensure, println, skip};

/// Vectors this scenario uses (the I/O APIC route, the IPI).
const V_IOAPIC: u8 = 0x40;
const V_IPI: u8 = 0x41;
const V_X2: u8 = 0x42;

fn err(what: &str, e: impl core::fmt::Display) -> Failure {
    Failure::new(false, format_args!("{what}: {e}"))
}

// --- caller side: MSRs and CPUID ------------------------------------------------

/// This CPU's MSRs (`rdmsr`/`wrmsr`/`rdtsc`).
struct CpuMsr;

impl Msr for CpuMsr {
    #[inline]
    fn rdmsr(&self, msr: u32) -> u64 {
        let (lo, hi): (u32, u32);
        // SAFETY: ring 0; every MSR this scenario hands the driver exists on
        // the CPU (the x2APIC range only after CPUID says x2APIC and the
        // driver has switched to it).
        unsafe {
            asm!("rdmsr", in("ecx") msr, out("eax") lo, out("edx") hi, options(nomem, nostack, preserves_flags));
        }
        u64::from(hi) << 32 | u64::from(lo)
    }
    #[inline]
    fn wrmsr(&self, msr: u32, value: u64) {
        // SAFETY: as for `rdmsr`; the driver writes only APIC MSRs and the
        // TSC deadline, which have no memory-safety consequences.
        unsafe {
            asm!("wrmsr", in("ecx") msr, in("eax") value as u32, in("edx") (value >> 32) as u32, options(nostack, preserves_flags));
        }
    }
    #[inline]
    fn wrmsr_fence(&self) {
        // SAFETY: `weak_wrmsr_fence()`: fences only.
        unsafe { asm!("mfence", "lfence", options(nostack, preserves_flags)) };
    }
    #[inline]
    fn rdtsc(&self) -> u64 {
        crate::clock::ticks()
    }
}

fn cpuid(leaf: u32) -> (u32, u32, u32, u32) {
    // SAFETY: `cpuid` is available on every x86_64 CPU and has no side
    // effects beyond its outputs.
    #[allow(unused_unsafe)]
    let r = unsafe { core::arch::x86_64::__cpuid(leaf) };
    (r.eax, r.ebx, r.ecx, r.edx)
}

// --- a temporary IDT so the CPU can take one interrupt -----------------------------

static HITS: AtomicU32 = AtomicU32::new(0);
static LAST: AtomicU32 = AtomicU32::new(0);
static STRAY: AtomicU32 = AtomicU32::new(0);

global_asm!(
    r#"
    .section .text
    .balign 16
apic_scn_stub_40:
    movl $0x40, {last}(%rip)
    lock incl {hits}(%rip)
    iretq
    .balign 16
apic_scn_stub_41:
    movl $0x41, {last}(%rip)
    lock incl {hits}(%rip)
    iretq
    .balign 16
apic_scn_stub_42:
    movl $0x42, {last}(%rip)
    lock incl {hits}(%rip)
    iretq
    .balign 16
apic_scn_stub_ec:
    movl $0xec, {last}(%rip)
    lock incl {hits}(%rip)
    iretq
    .balign 16
apic_scn_stub_stray:
    lock incl {stray}(%rip)
    iretq

    .section .rodata
    .balign 8
apic_scn_stubs:
    .quad apic_scn_stub_40, apic_scn_stub_41, apic_scn_stub_42, apic_scn_stub_ec, apic_scn_stub_stray
    "#,
    last = sym LAST,
    hits = sym HITS,
    stray = sym STRAY,
    options(att_syntax),
);

unsafe extern "C" {
    /// The stubs above: 0x40, 0x41, 0x42, 0xec, everything else.
    static apic_scn_stubs: [u64; 5];
}

#[repr(C, align(16))]
struct Idt([[u64; 2]; 256]);
struct IdtCell(UnsafeCell<Idt>);
// SAFETY: built and loaded only by this scenario on the one running CPU,
// with interrupts disabled except for the `sti; nop; cli` windows.
unsafe impl Sync for IdtCell {}
static IDT: IdtCell = IdtCell(UnsafeCell::new(Idt([[0; 2]; 256])));

#[repr(C, packed)]
#[derive(Clone, Copy)]
struct Idtr {
    limit: u16,
    base: u64,
}

fn gate(handler: u64, cs: u16) -> [u64; 2] {
    // 64-bit interrupt gate, present, DPL 0 (SDM vol. 3A §6.14.1).
    let lo =
        (handler & 0xffff) | u64::from(cs) << 16 | 0x8e << 40 | ((handler >> 16) & 0xffff) << 48;
    [lo, handler >> 32]
}

/// Build the scenario IDT: the harness's 32 exception gates, then our
/// stubs for 32..=255. Returns the harness's IDTR to restore.
fn build_idt() -> Idtr {
    let mut old = Idtr { limit: 0, base: 0 };
    // SAFETY: `sidt` stores the IDTR into `old`.
    unsafe { asm!("sidt [{}]", in(reg) &raw mut old, options(nostack, preserves_flags)) };
    let cs: u16;
    // SAFETY: reads CS.
    unsafe { asm!("mov {0:x}, cs", out(reg) cs, options(nomem, nostack, preserves_flags)) };
    // SAFETY: interrupts are disabled and nothing else touches `IDT`; the
    // harness IDT has at least 32 gates (`boot::install_idt`) at `old.base`.
    let idt = unsafe { &mut *IDT.0.get() };
    // SAFETY: the static stub table above has five entries.
    let stubs = unsafe { apic_scn_stubs };
    let base = old.base as *const [u64; 2];
    for (v, g) in idt.0.iter_mut().enumerate() {
        *g = if v < 32 {
            // SAFETY: `v < 32` gates exist in the harness IDT.
            unsafe { base.add(v).read() }
        } else {
            let s = match v {
                0x40 => stubs[0],
                0x41 => stubs[1],
                0x42 => stubs[2],
                0xec => stubs[3],
                _ => stubs[4],
            };
            gate(s, cs)
        };
    }
    old
}

/// Load the scenario IDT, let the CPU take pending interrupts for one
/// instruction, restore the harness IDT. Returns how many interrupts were
/// taken and the last vector.
fn take_interrupts(old: Idtr) -> (u32, u32) {
    HITS.store(0, Ordering::SeqCst);
    LAST.store(0, Ordering::SeqCst);
    let ours = Idtr {
        limit: (size_of::<Idt>() - 1) as u16,
        base: IDT.0.get() as u64,
    };
    // SAFETY: `ours` describes the fully initialised static IDT whose
    // external gates point at stubs that only bump statics and `iretq`;
    // interrupts are enabled for exactly the `nop` after `sti` and the
    // harness IDT is reloaded before anything else can fault.
    unsafe {
        asm!(
            "lidt [{ours}]",
            "sti",
            "nop",
            "nop",
            "cli",
            "lidt [{old}]",
            ours = in(reg) &raw const ours,
            old = in(reg) &raw const old,
            options(nostack)
        );
    }
    (HITS.load(Ordering::SeqCst), LAST.load(Ordering::SeqCst))
}

/// Poll `cond` for up to `bound`; returns how long it took.
fn poll_until(hal: &impl Hal, bound: Duration, mut cond: impl FnMut() -> bool) -> Option<Duration> {
    let t0 = hal.now();
    loop {
        if cond() {
            return Some(hal.now().since(t0));
        }
        if hal.now().since(t0) > bound {
            return None;
        }
        core::hint::spin_loop();
    }
}

/// Route the HPET through the I/O APIC and the local APIC timer and an
/// IPI to this CPU; take each; EOI; then the same in x2APIC mode.
pub fn delivery(ctx: &mut Ctx) -> Result {
    let hal = &ctx.hal;
    let (_, b, c, d) = cpuid(0);
    let vendor = Vendor::from_cpuid(b, d, c);
    let (sig, _, ecx1, edx1) = cpuid(1);
    let leaf6 = if cpuid(0).0 >= 6 { cpuid(6).0 } else { 0 };
    let features = Features::from_cpuid(ecx1, edx1, leaf6);
    let cpu = CpuId::from_signature(vendor, sig, 0);
    if !features.apic {
        skip!("no local APIC (CPUID.1:EDX[9])");
    }
    let msr = CpuMsr;
    let base = mode::read_base(&msr);
    println!(
        "  {vendor:?} family {:#x} model {:#x}: {features:?}; APIC_BASE {:#x} ({:?})",
        cpu.family,
        cpu.model,
        base.0,
        mode::mode(&msr)
    );
    ensure!(
        mode::mode(&msr) == apic::Mode::XApic,
        "firmware left the APIC in {:?}",
        mode::mode(&msr)
    );
    ensure!(
        mode::base_address(&msr) == LAPIC_BASE as u64,
        "APIC base moved"
    );

    // SAFETY: the xAPIC page of the boot CPU, mapped uncached by the boot
    // page tables, touched only by this scenario.
    let page = unsafe { map("apic", LAPIC_BASE as *mut u8, 0x1000) };
    let regs = XApic(page);
    let cfg = Config::for_regs(&regs, &cpu, features, true);
    let apic = LocalApic::new(regs, cfg).map_err(|e| err("attach", e))?;
    println!(
        "  local APIC id {} version {:#x} maxlvt {} quirks {:?}; SPIV {:#x} LVT0 {:#x} (firmware)",
        apic.id(),
        apic.version(),
        apic.maxlvt(),
        cfg.quirks,
        apic.spiv().0,
        apic.regs().read32(0x350)
    );
    let clean = apic.setup(hal).map_err(|e| err("setup", e))?;
    ensure!(apic.is_enabled() && apic.task_priority() == 0x10, "setup");
    println!(
        "  setup_local_APIC: SPIV {:#x} TPR {:#x} PPR {:#x} stale ISR cleared {clean}",
        apic.spiv().0,
        apic.task_priority(),
        apic.processor_priority()
    );

    // SAFETY: the I/O APIC window of every q35, mapped uncached; the PICs
    // and every entry are masked, nothing else programs it.
    let window = unsafe { map("ioapic", IOAPIC_BASE as *mut u8, 0x100) };
    let io = IoApic::new(window, 0, false).map_err(|e| err("I/O APIC", e))?;
    let mut saved = [Rte(0); 64];
    io.save(&mut saved).map_err(|e| err("save", e))?;
    println!(
        "  I/O APIC id {} version {:#x}, {} pins, EOI register {}",
        io.id(),
        io.version(),
        io.entries(),
        io.has_eoi_register()
    );
    io.clear_all(hal).map_err(|e| err("clear_IO_APIC", e))?;

    let old_idt = build_idt();
    let r = run(ctx, &apic, &io, &msr, &cfg, features, old_idt);

    // Hand back as Linux does before kexec/reboot: I/O APIC entries as
    // found, the local APIC in virtual-wire mode.
    io.restore(&saved).map_err(|e| err("restore", e))?;
    apic.disconnect(false);
    ensure!(
        STRAY.load(Ordering::SeqCst) == 0,
        "unexpected interrupts taken"
    );
    r
}

fn run(
    ctx: &Ctx,
    apic: &LocalApic<XApic<Mapped>>,
    io: &IoApic<Mapped>,
    msr: &CpuMsr,
    cfg: &Config,
    features: Features,
    old_idt: Idtr,
) -> Result {
    let hal = &ctx.hal;

    // --- HPET timer 2 → I/O APIC pin → local APIC ---------------------------------
    // SAFETY: the HPET block, uncached; the hpet scenario is done with it.
    let hmmio = unsafe { map("hpet", HPET_BASE as *mut u8, 0x400) };
    let mut hpet =
        hpet::Controller::new(hmmio, hpet::Config::LINUX).map_err(|e| err("hpet attach", e))?;
    block_on(hpet.enable(hal), || {}).map_err(|e| err("hpet enable", e))?;
    let mut t = hpet.timer_ref(2).map_err(|e| err("hpet timer 2", e))?;
    let cap = t.caps().route_cap;
    let Some(pin) = (16..24).chain([8, 2]).find(|&p| t.caps().can_route(p)) else {
        skip!("HPET timer 2 cannot route to an I/O APIC pin (cap {cap:#x})");
    };
    io.route_gsi(
        u32::from(pin),
        V_IOAPIC,
        apic.id(),
        Trigger::Level,
        Polarity::High,
    )
    .map_err(|e| err("route", e))?;
    io.unmask(pin).map_err(|e| err("unmask", e))?;
    t.set_trigger(HpetTrigger::Level);
    t.set_route(HpetRoute::IoApic(pin))
        .map_err(|e| err("hpet route", e))?;
    // Early or late is judged in the HPET's own ticks, not on the TSC: a
    // host that descheduled the vCPU between arming and the first poll
    // would otherwise make an on-time interrupt look early.
    // The comparator is written before the timer is enabled (and any
    // status from the old comparator cleared in between): enabled first,
    // a stale comparator the counter has passed fires at once, which a
    // loaded host turns into an "early" interrupt.
    let ticks = hpet.ns_to_ticks(1_000_000) as u32;
    let c0 = t.read_counter();
    t.set_next_event(ticks).map_err(|e| err("hpet arm", e))?;
    t.take_irq();
    ensure!(
        !apic.irr(V_IOAPIC),
        "vector {V_IOAPIC:#x} pending before the timer was enabled"
    );
    t.set_state_oneshot();
    let took = poll_until(hal, Duration::from_secs(2), || apic.irr(V_IOAPIC))
        .ok_or_else(|| Failure::new(false, format_args!("HPET → pin {pin} never reached IRR")))?;
    let counted = t.read_counter().wrapping_sub(c0);
    let tmr = apic.tmr(V_IOAPIC);
    let remote = io.is_active(pin).map_err(|e| err("is_active", e))?;
    println!(
        "  HPET timer 2 (route cap {cap:#x}) → I/O APIC pin {pin} → vector {V_IOAPIC:#x}: IRR after {took:?} ({counted} of {ticks} HPET ticks), TMR {tmr}, remote IRR {remote}"
    );
    ensure!(
        counted >= ticks,
        "fired early: {counted} of {ticks} HPET ticks"
    );
    ensure!(
        tmr && remote,
        "level delivery: TMR {tmr} remote IRR {remote}"
    );
    let (hits, last) = take_interrupts(old_idt);
    ensure!(
        hits == 1 && last == u32::from(V_IOAPIC),
        "took {hits} interrupts, last {last:#x}"
    );
    ensure!(apic.isr(V_IOAPIC) && !apic.irr(V_IOAPIC), "IRR → ISR");
    t.take_irq(); // the handler quiets the source
    let ioapic_eoi = apic.eoi_level(V_IOAPIC);
    if ioapic_eoi {
        io.eoi(pin, V_IOAPIC).map_err(|e| err("ioapic eoi", e))?;
    }
    let remote = io.is_active(pin).map_err(|e| err("is_active", e))?;
    println!(
        "  taken (IRR → ISR) in one sti window; EOI: ISR {}, remote IRR {remote}, explicit I/O APIC EOI needed {ioapic_eoi}",
        apic.isr(V_IOAPIC)
    );
    ensure!(!apic.isr(V_IOAPIC) && !remote, "EOI did not end it");
    t.shutdown();
    io.mask(pin).map_err(|e| err("mask", e))?;
    t.take_irq();

    // --- self IPI ---------------------------------------------------------------------
    apic.try_send(hal, Ipi::to(Dest::SelfOnly, V_IPI))
        .map_err(|e| err("self IPI", e))?;
    ensure!(apic.irr(V_IPI), "self IPI not in IRR");
    let (hits, last) = take_interrupts(old_idt);
    ensure!(
        hits == 1 && last == u32::from(V_IPI),
        "IPI: {hits} taken, last {last:#x}"
    );
    apic.eoi();
    ensure!(!apic.isr(V_IPI), "IPI EOI");
    println!("  self IPI {V_IPI:#x}: IRR, taken, EOI");

    // --- LAPIC timer, one-shot ---------------------------------------------------
    let tcfg = Config {
        tsc_deadline: false,
        ..*cfg
    };
    let mut timer = Timer::new(apic.regs(), apic::NoMsr, &tcfg, apic.is_integrated());
    let hz = block_on(timer.calibrate(hal, Duration::from_millis(20)), || {})
        .map_err(|e| err("calibrate", e))?;
    timer.set_state_oneshot(hal);
    ensure!(
        !timer.is_pending(),
        "LAPIC timer pending before it was armed"
    );
    let delta = timer.ns_to_delta(1_000_000).unwrap_or(0);
    timer.set_next_event(delta);
    let vt = cfg.timer_vector;
    let took = poll_until(hal, Duration::from_secs(2), || timer.is_pending())
        .ok_or_else(|| Failure::new(false, format_args!("LAPIC timer never fired")))?;
    println!(
        "  LAPIC timer: {} MHz input (calibrated over 20 ms), one-shot {delta} counts fired after {took:?}",
        hz / 1_000_000
    );
    // On time is judged by the timer itself: it fires when TMCCT reaches
    // zero. A wall-clock bound would depend on a calibration the host
    // may have stalled in the middle of.
    let left = timer.current_count();
    ensure!(
        left == 0,
        "timer pending with {left} of {delta} counts left"
    );
    let (hits, last) = take_interrupts(old_idt);
    ensure!(
        hits == 1 && last == u32::from(vt),
        "timer: {hits} taken, last {last:#x}"
    );
    apic.eoi();
    timer.shutdown(hal);

    // --- TSC deadline -----------------------------------------------------------------
    if cfg.tsc_deadline {
        let mut dl = Timer::new(apic.regs(), msr, cfg, true);
        dl.set_state_oneshot(hal);
        // 1 ms of TSC in TSC_DIVISOR units.
        dl.set_next_deadline(crate::clock::frequency_hz() / 1000 / 8);
        let took = poll_until(hal, Duration::from_secs(2), || dl.is_pending())
            .ok_or_else(|| Failure::new(false, format_args!("deadline never fired")))?;
        println!("  TSC-deadline timer fired after {took:?}");
        let (hits, _) = take_interrupts(old_idt);
        ensure!(hits == 1, "deadline: {hits} taken");
        apic.eoi();
        dl.shutdown(hal);
    } else {
        println!("  TSC-deadline timer: not offered by this CPU model");
    }

    // --- x2APIC ------------------------------------------------------------------
    if !features.x2apic {
        println!("  x2APIC: not offered by this CPU model");
        return Ok(());
    }
    mode::enable_x2apic(msr, &features).map_err(|e| err("x2apic on", e))?;
    let x2 = LocalApic::new(X2Apic(msr), *cfg).map_err(|e| err("x2apic attach", e))?;
    let r = (|| {
        x2.setup(hal).map_err(|e| err("x2 setup", e))?;
        x2.try_send(hal, Ipi::to(Dest::SelfOnly, V_X2))
            .map_err(|e| err("x2 self IPI", e))?;
        ensure!(x2.irr(V_X2), "x2APIC self IPI not in IRR");
        let (hits, last) = take_interrupts(old_idt);
        ensure!(
            hits == 1 && last == u32::from(V_X2),
            "x2: {hits} taken, last {last:#x}"
        );
        x2.eoi();
        ensure!(!x2.isr(V_X2), "x2APIC EOI");
        println!(
            "  x2APIC: id {} logical {:#x}; SELF_IPI {V_X2:#x} taken and EOId over MSRs",
            x2.id(),
            x2.logical_id()
        );
        Ok(())
    })();
    let locked = mode::x2apic_hw_locked(msr, false);
    mode::disable_x2apic(msr, x2.id(), locked).map_err(|e| err("x2apic off", e))?;
    ensure!(
        mode::mode(msr) == apic::Mode::XApic,
        "back to xAPIC: {:?}",
        mode::mode(msr)
    );
    apic.setup(hal).map_err(|e| err("setup after x2APIC", e))?;
    r
}
