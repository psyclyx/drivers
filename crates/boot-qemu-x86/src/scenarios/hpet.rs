//! The HPET through `pure-hpet` against QEMU's `hpet` at `0xfed0_0000`,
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

use hal_baremetal::VolatileMmio;
use pure_hpet::regs::TnCfg;
use pure_hpet::{Config, Controller, Error, Trigger};
use pure_hw::{Hal, hal::block_on};

use crate::clock::HPET_BASE;
use crate::ctx::Ctx;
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
    let mmio = unsafe { VolatileMmio::new(HPET_BASE as *mut u8, HPET_LEN) };
    let mut hpet = Controller::new(mmio, Config::default_x86()).map_err(|e| err("attach", e))?;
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

    // Clocksource: 1 ms of TSC is 1 ms of HPET, within 10 %.
    let c0 = hpet.read_counter64();
    let t0 = hal.now();
    while hal.now().since(t0) < Duration::from_millis(1) {
        core::hint::spin_loop();
    }
    let c1 = hpet.read_counter64();
    let ns = hpet.ticks_to_ns(c1 - c0);
    println!("  1 ms of TSC = {} ticks = {ns} ns of HPET", c1 - c0);
    ensure!(
        ns.abs_diff(1_000_000) < 100_000,
        "HPET {ns} ns for 1 ms of TSC"
    );

    let mut t = hpet.timer_ref(0).map_err(|e| err("timer 0", e))?;
    println!("  timer 0: {:?}, route {:?}", t.caps(), t.route());
    t.set_trigger(Trigger::Level);
    if t.is_pending() {
        t.ack();
    }

    // One-shot 1 ms out.
    t.set_state_oneshot();
    let delta = hpet.ns_to_ticks(1_000_000) as u32;
    t.set_next_event(delta)
        .map_err(|e| err("set_next_event", e))?;
    let took = poll_until(hal, Duration::from_millis(100), || t.is_pending())
        .ok_or_else(|| Failure::new(false, format_args!("one-shot never fired")))?;
    t.ack();
    println!(
        "  one-shot {delta} ticks fired after {took:?}; acked, pending {}",
        t.is_pending()
    );
    ensure!(!t.is_pending(), "status did not clear on ack");
    ensure!(took >= Duration::from_micros(900), "fired early: {took:?}");

    // A comparator already in the past: clockevents' -ETIME.
    match t.set_next_event(0) {
        Err(Error::Elapsed) => {}
        r => ensure!(false, "set_next_event(0) -> {r:?}, expected Elapsed"),
    }
    if t.is_pending() {
        t.ack();
    }

    // Periodic at 1 kHz: count ten periods.
    let period =
        block_on(t.set_state_periodic(hal, 1_000_000), || {}).map_err(|e| err("periodic", e))?;
    let t0 = hal.now();
    for i in 0..10 {
        poll_until(hal, Duration::from_millis(100), || t.is_pending())
            .ok_or_else(|| Failure::new(false, format_args!("period {i} never fired")))?;
        t.ack();
    }
    let ten = hal.now().since(t0);
    println!(
        "  periodic {period} ticks: 10 periods in {ten:?}, comparator {:#x}",
        t.comparator()
    );
    ensure!(
        ten >= Duration::from_millis(8) && ten <= Duration::from_millis(40),
        "10 periods of 1 ms took {ten:?}"
    );

    t.shutdown();
    if t.is_pending() {
        t.ack();
    }
    ensure!(
        !t.cfg().is_set(TnCfg::ENABLE),
        "timer 0 still enabled: {:?}",
        t.cfg()
    );
    println!("  timer 0 shut down; counter {:#x}", hpet.read_counter64());
    Ok(())
}
