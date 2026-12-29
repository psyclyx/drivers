//! The HPET through `halos-hpet` against QEMU's `hpet` at `0xfed0_0000`,
//! polled. The PICs are masked and the IOAPIC's entries are masked, so
//! routed timer interrupts go nowhere; level-triggered timers latch
//! `HPET_STATUS`, which is what this scenario watches.
//!
//! The harness calibrated the TSC against this HPET at boot and has not
//! touched it since; the main counter is left running at the end.
//!
//! The crate's "wiring it into a kernel" sequence: attach (capabilities,
//! boot configuration), `hpet_enable()` (config check, counting check,
//! legacy routing), the clocksource read, then timer 0 as a clockevent in
//! one-shot and periodic mode.

use core::time::Duration;

use halos::pure::drivers::hpet::regs::TnCfg;
use halos::pure::drivers::hpet::{Config, Controller, Elapsed, Trigger};
use halos::pure::drivers::hw::{Hal, hal::block_on};

use crate::clock::HPET_BASE;
use crate::ctx::Ctx;
use crate::mmio::map;
use crate::runner::{Failure, Result};
use crate::{ensure, println};

/// The register block (timers up to 32 at `0x100 + 0x20 n`).
const HPET_LEN: usize = 0x400;

fn err(what: &str, e: impl core::fmt::Display) -> Failure {
    Failure::new(false, format_args!("{what}: {e}"))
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

/// Enable, read the counter against the TSC, fire timer 0 once and then
/// periodically, and shut it down.
pub fn clockevent(ctx: &mut Ctx) -> Result {
    let hal = &ctx.hal;
    // SAFETY: the HPET block of every q35, mapped uncached by the boot page
    // tables; the boot-time calibration is done with it and nothing else
    // touches it while this scenario runs.
    let mmio = unsafe { map("hpet", HPET_BASE as *mut u8, HPET_LEN) };
    let mut hpet = Controller::new(mmio, Config::LINUX).map_err(|e| err("attach", e))?;
    let caps = *hpet.caps();
    println!(
        "  {caps:?}: {} Hz; boot cfg {:?}",
        hpet.frequency_hz(),
        hpet.boot_cfg()
    );
    ensure!(caps.timers >= 3 && caps.counter_64bit, "caps {caps:?}");
    ensure!(
        hpet.frequency_hz() == 100_000_000,
        "QEMU's HPET runs at 100 MHz"
    );

    block_on(hpet.enable(hal), || {}).map_err(|e| err("enable", e))?;
    ensure!(hpet.is_enabled(), "not enabled after enable()");
    println!("  enabled; legacy routing {}", hpet.legacy_routing());

    // Clocksource: 1 ms of TSC is 1 ms of HPET, within 10 %. Each counter
    // read is bracketed by two TSC reads, so a vCPU descheduled between a
    // TSC read and the counter read (the host is busy) widens the bracket
    // instead of failing the check: the HPET interval lies between the
    // inner and outer TSC intervals.
    let bracket = || {
        let a = hal.now();
        let c = hpet.read_counter64();
        (a, c, hal.now())
    };
    let (a0, c0, b0) = bracket();
    while hal.now().since(b0) < Duration::from_millis(1) {
        core::hint::spin_loop();
    }
    let (a1, c1, b1) = bracket();
    let ns = hpet.ticks_to_ns(c1 - c0);
    let inner = a1.since(b0).as_nanos() as u64;
    let outer = b1.since(a0).as_nanos() as u64;
    println!(
        "  1 ms of TSC ({inner}..={outer} ns) = {} ticks = {ns} ns of HPET",
        c1 - c0
    );
    ensure!(
        ns >= inner - inner / 10 && ns <= outer + outer / 10,
        "HPET {ns} ns outside TSC {inner}..={outer} ns ±10 %"
    );

    let mut t = hpet.timer_ref(0).map_err(|e| err("timer 0", e))?;
    println!("  timer 0: {:?}, route {:?}", t.caps(), t.route());
    t.set_trigger(Trigger::Level);
    t.take_irq();

    // One-shot 1 ms out. The comparator is written before the timer is
    // enabled (stale status cleared in between): enabled first, a stale
    // comparator the counter has passed fires at once. Early is judged in
    // HPET ticks, not on the TSC, which a descheduled vCPU skews.
    let delta = hpet.ns_to_ticks(1_000_000) as u32;
    let c0 = t.read_counter();
    t.set_next_event(delta)
        .map_err(|e| err("set_next_event", e))?;
    t.take_irq();
    t.set_state_oneshot();
    let took = poll_until(hal, Duration::from_millis(100), || t.irq_status())
        .ok_or_else(|| Failure::new(false, format_args!("one-shot never fired")))?;
    let counted = t.read_counter().wrapping_sub(c0);
    t.take_irq();
    println!(
        "  one-shot {delta} ticks fired after {took:?}; acked, pending {}",
        t.irq_status()
    );
    ensure!(!t.irq_status(), "status did not clear on ack");
    ensure!(
        counted >= delta,
        "fired early: {counted} of {delta} HPET ticks ({took:?})"
    );

    // A comparator already in the past: clockevents' -ETIME.
    match t.set_next_event(0) {
        Err(Elapsed) => {}
        r => ensure!(false, "set_next_event(0) -> {r:?}, expected Elapsed"),
    }
    t.take_irq();

    // Periodic at 1 kHz: count ten periods. Each observed status bit is a
    // distinct period, so ten take at least nine periods of the HPET's own
    // counter; a busy host only adds (coalesced periods are not counted),
    // so the upper bound is a liveness bound, not a timing check.
    let period =
        block_on(t.set_state_periodic(hal, 1_000_000), || {}).map_err(|e| err("periodic", e))?;
    let c0 = hpet.read_counter64();
    let t0 = hal.now();
    for i in 0..10 {
        poll_until(hal, Duration::from_millis(100), || t.irq_status())
            .ok_or_else(|| Failure::new(false, format_args!("period {i} never fired")))?;
        t.take_irq();
    }
    let ticks = hpet.read_counter64() - c0;
    let ten = hal.now().since(t0);
    println!(
        "  periodic {period} ticks: 10 periods in {ticks} ticks ({ten:?}), comparator {:#x}",
        t.comparator()
    );
    ensure!(
        ticks >= 9 * u64::from(period),
        "10 periods of {period} ticks in {ticks} ticks"
    );
    ensure!(
        ten <= Duration::from_secs(1),
        "10 periods of 1 ms took {ten:?}"
    );

    t.shutdown();
    t.take_irq();
    ensure!(
        !t.cfg().is_set(TnCfg::ENABLE),
        "timer 0 still enabled: {:?}",
        t.cfg()
    );
    println!("  timer 0 shut down; counter {:#x}", hpet.read_counter64());
    Ok(())
}
