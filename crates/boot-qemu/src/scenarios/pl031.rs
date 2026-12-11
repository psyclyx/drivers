//! The PL031 RTC through `pure-pl031` (QEMU virt `pl031@9010000`, which
//! starts the counter at the host's time).
//!
//! * `pl031_rtc`: identify the cell by its PrimeCell id, `pl031_probe`,
//!   read the time (it must be this century), load the counter an hour
//!   ahead and read it back, restore it, then arm the alarm two seconds out
//!   and poll the raw interrupt status until it fires; the handler clears it.

use core::time::Duration;

use hal_baremetal::VolatileMmio;
use pure_hw::Hal;
use pure_hw::hal::block_on;
use pure_hw::wait::wait_for;
use pure_pl031::{Config, DateTime, Rtc};

use crate::ctx::Ctx;
use crate::runner::Result;
use crate::{ensure, fail, println, skip};

/// `VIRT_PL031` (QEMU `hw/arm/virt.c`).
const BASE: usize = 0x0901_0000;

struct Show(DateTime);

impl core::fmt::Display for Show {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let t = &self.0;
        write!(
            f,
            "{:04}-{:02}-{:02} {:02}:{:02}:{:02}",
            t.year, t.month, t.day, t.hour, t.min, t.sec
        )
    }
}

fn show(t: &DateTime) -> Show {
    Show(*t)
}

/// Probe, read, set, alarm.
pub fn rtc(ctx: &mut Ctx) -> Result {
    // SAFETY: the PL031's 4 KiB register page on every `-M virt`, device
    // memory, touched only through this value for the scenario's duration.
    let regs = unsafe { VolatileMmio::new(BASE as *mut u8, 0x1000) };
    let Some(cfg) = Config::for_regs(&regs) else {
        skip!("no PL031 at {BASE:#x}");
    };
    let rtc = match Rtc::new(regs, cfg) {
        Ok(r) => r,
        Err(e) => fail!("attach: {e}"),
    };
    let fixed = rtc.probe();
    println!(
        "  PL031 id {:#010x} {:?}, weekday fix {fixed}, enabled {}",
        cfg.id.0,
        rtc.variant(),
        rtc.is_enabled()
    );
    ensure!(rtc.is_enabled(), "probe left the counter off");
    let now = rtc.read_time();
    println!("  time {}", show(&now));
    ensure!(
        now.year >= 2024 && now.year < 2100,
        "implausible year {}",
        now.year
    );

    let secs = now.to_secs();
    let ahead = DateTime::from_secs(secs + 3600);
    if let Err(e) = rtc.set_time(&ahead) {
        fail!("set_time: {e}");
    }
    let back = rtc.read_time().to_secs();
    ensure!(
        (secs + 3600..=secs + 3602).contains(&back),
        "read {back}, wrote {}",
        secs + 3600
    );
    if let Err(e) = rtc.set_time(&DateTime::from_secs(back - 3600)) {
        fail!("restore: {e}");
    }

    let at = DateTime::from_secs(i64::from(rtc.read_counter()) + 2);
    if let Err(e) = rtc.set_alarm(&at, true) {
        fail!("set_alarm: {e}");
    }
    let a = rtc.read_alarm();
    ensure!(
        a.enabled && !a.pending && a.time == at,
        "alarm read back {a:?}"
    );
    let t0 = ctx.hal.now();
    let fired = block_on(
        wait_for(
            &ctx.hal,
            Duration::from_secs(4),
            Duration::from_millis(5),
            || rtc.irq_pending().then_some(()),
        ),
        || {},
    );
    if fired.is_err() {
        fail!(
            "alarm did not fire within 4 s (counter {}, MR {})",
            rtc.read_counter(),
            at.to_secs()
        );
    }
    println!(
        "  alarm fired after {:?} at {}",
        ctx.hal.now() - t0,
        show(&rtc.read_time())
    );
    ensure!(rtc.handle_irq(), "handler did not claim the alarm");
    ensure!(!rtc.irq_pending(), "alarm still pending");
    if let Err(e) = rtc.alarm_irq_enable(false) {
        fail!("alarm off: {e}");
    }
    Ok(())
}
