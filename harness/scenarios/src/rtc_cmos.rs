//! The MC146818 RTC through `halos-rtc-cmos` against QEMU's `mc146818rtc`
//! at ports `0x70..=0x73`, polled (IRQ 8 is masked; the flags in register
//! C latch regardless and `handle_irq` reads them).
//!
//! The crate's "wiring it into a kernel" sequence: attach, the
//! `mc146818_does_rtc_work` check, `mc146818_get_time`, a
//! `mc146818_set_time` round trip (restored afterwards), a wake alarm two
//! seconds out, the periodic interrupt flag at 1024 Hz, and one NVRAM byte
//! written and restored.

use core::time::Duration;

use halos::pure::drivers::hw::{PortWindow, hal::block_on};
use halos::pure::drivers::rtc_cmos::{Config, Controller, RtcTime};

use crate::ctx::Ctx;
use crate::runner::{Failure, Result};
use crate::{ensure, println};

/// The RTC's index/data pairs on a PC.
const RTC_PORT: u16 = 0x70;

/// Seconds of host-clock slack: the CMOS clock runs on host time, so a
/// loaded host can stretch any wall-clock step; checks are on order, with
/// generous upper bounds.
const SLACK_SECS: i64 = 30;

fn err(what: &str, e: impl core::fmt::Display) -> Failure {
    Failure::new(false, format_args!("{what}: {e}"))
}

fn show(t: &RtcTime) -> impl core::fmt::Display {
    struct S(RtcTime);
    impl core::fmt::Display for S {
        fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
            let t = &self.0;
            write!(
                f,
                "{:04}-{:02}-{:02} {:02}:{:02}:{:02}",
                t.year, t.month, t.day, t.hour, t.min, t.sec
            )
        }
    }
    S(*t)
}

/// Read the clock, set and restore it, take one alarm and one periodic
/// flag, round-trip an NVRAM byte.
pub fn clock_alarm_nvram(ctx: &mut Ctx) -> Result {
    let hal = &ctx.hal;
    let mut rtc = Controller::new(
        PortWindow::new(ctx.ports_for("rtc-cmos"), RTC_PORT),
        Config::pc(),
    )
    .map_err(|e| err("attach", e))?;
    println!(
        "  valid {} encoding {:?}, alarm range {:?}, nvram {} B",
        rtc.is_valid(),
        rtc.encoding(),
        rtc.config().alarm_range(),
        rtc.config().nvram_size()
    );
    ensure!(rtc.is_valid(), "RTC_VALID clear");
    block_on(rtc.does_rtc_work(hal), || {}).map_err(|e| err("does_rtc_work", e))?;

    let now = block_on(rtc.read_time(hal), || {}).map_err(|e| err("read_time", e))?;
    println!("  time {}", show(&now));
    ensure!(
        now.is_valid() && now.year >= 2024,
        "implausible time {:?}",
        now
    );

    // mc146818_set_time with a known value, read back, restore.
    let t0 = hal.now();
    let known = RtcTime::new(2038, 1, 19, 3, 14, 7);
    rtc.set_time(&known).map_err(|e| err("set_time", e))?;
    let back = block_on(rtc.read_time(hal), || {}).map_err(|e| err("read_time", e))?;
    let drift = back.to_secs() - known.to_secs();
    println!(
        "  set {} -> read {} (+{drift} s)",
        show(&known),
        show(&back)
    );
    // Wall-clock seconds can pass between the write and the read on a
    // loaded host (the CMOS clock runs on host time): never behind, and
    // a generous bound ahead.
    ensure!(
        (0..=SLACK_SECS).contains(&drift),
        "set_time round trip drifted {drift} s"
    );
    let restore = RtcTime::from_secs(now.to_secs() + hal.now().since(t0).as_secs().cast_signed());
    rtc.set_time(&restore).map_err(|e| err("restore", e))?;

    // A wake alarm two seconds out, polled through cmos_interrupt.
    let now = block_on(rtc.read_time(hal), || {}).map_err(|e| err("read_time", e))?;
    let at = RtcTime::from_secs(now.to_secs() + 2);
    block_on(rtc.set_alarm(hal, &at, true), || {}).map_err(|e| err("set_alarm", e))?;
    let alarm = block_on(rtc.read_alarm(hal), || {}).map_err(|e| err("read_alarm", e))?;
    println!("  alarm at {} armed: {alarm:?}", show(&at));
    ensure!(alarm.enabled, "RTC_AIE not set");
    let t0 = hal.now();
    let st = loop {
        let st = rtc.take_irq();
        if st.alarm {
            break st;
        }
        ensure!(
            hal.now().since(t0) < Duration::from_secs(SLACK_SECS as u64),
            "alarm did not fire within {SLACK_SECS} s"
        );
        block_on(hal.sleep(Duration::from_millis(5)), || {});
    };
    let fired = block_on(rtc.read_time(hal), || {}).map_err(|e| err("read_time", e))?;
    println!(
        "  alarm fired after {:?} at {} ({st:?}); AIE now {}",
        hal.now().since(t0),
        show(&fired),
        block_on(rtc.read_alarm(hal), || {}).map_or(true, |a| a.enabled)
    );
    ensure!(fired.to_secs() >= at.to_secs(), "alarm fired early");

    // Periodic flag at 1024 Hz.
    let a = rtc
        .set_periodic_rate(Some(1024))
        .map_err(|e| err("set_periodic_rate", e))?;
    rtc.periodic_irq_enable(true);
    let _ = rtc.check_intr();
    let t0 = hal.now();
    let mut seen = 0;
    while seen < 4 {
        if rtc.check_intr().periodic {
            seen += 1;
        }
        ensure!(
            hal.now().since(t0) < Duration::from_secs(2),
            "only {seen} periodic flags in 2 s"
        );
    }
    let took = hal.now().since(t0);
    rtc.periodic_irq_enable(false);
    rtc.set_periodic_rate(None)
        .map_err(|e| err("rate off", e))?;
    println!("  periodic: register A {a:?}, 4 flags in {took:?}");
    ensure!(
        took >= Duration::from_micros(2500),
        "4 periods at 1024 Hz in {took:?}"
    );

    // One NVRAM byte at the end of the bank: write, read back, restore.
    let off = rtc.config().nvram_size() - 1;
    let old = rtc.nvram_read(off).map_err(|e| err("nvram_read", e))?;
    rtc.nvram_write(off, !old)
        .map_err(|e| err("nvram_write", e))?;
    let new = rtc.nvram_read(off).map_err(|e| err("nvram_read", e))?;
    rtc.nvram_write(off, old)
        .map_err(|e| err("nvram_write", e))?;
    println!("  nvram[{off}] {old:#04x} -> {new:#04x} -> restored");
    ensure!(new == !old, "nvram byte did not stick");
    Ok(())
}
