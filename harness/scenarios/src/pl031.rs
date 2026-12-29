//! The PL031 RTC through `halos-pl031` (QEMU virt `pl031@9010000`, which
//! starts the counter at the host's time).
//!
//! * `pl031_rtc`: identify the cell by its PrimeCell id, enable it (`pl031_probe`),
//!   read the time (it must be this century), load the counter an hour
//!   ahead and read it back, restore it, then arm the alarm two seconds out
//!   and poll the interrupt status until it fires; `take_irq` on the
//!   interrupt handle clears it.

use core::time::Duration;
use halos::pure::drivers::{hw, pl031};

use halos::pure::drivers::hw::hal::block_on;
use halos::pure::drivers::hw::{Bound, wait};
use halos::pure::drivers::pl031::{AmbaId, Config, Controller, RtcTime};

use crate::ctx::Ctx;
use crate::mmio::map;
use crate::runner::Result;
use crate::{ensure, fail, println, skip};

/// `VIRT_PL031` (QEMU `hw/arm/virt.c`).
const BASE: usize = 0x0901_0000;

/// Seconds of host-clock slack for the set-time read-back and the alarm.
const SLACK_SECS: i64 = 30;

struct Show(RtcTime);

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

fn show(t: &RtcTime) -> Show {
    Show(*t)
}

/// Probe, read, set, alarm.
pub fn rtc(ctx: &mut Ctx) -> Result {
    // SAFETY: the PL031's 4 KiB register page on every `-M virt`, device
    // memory, touched only through this value for the scenario's duration.
    let regs = unsafe { map("pl031", BASE as *mut u8, 0x1000) };
    let id = AmbaId::identify(&regs).map_err(pl031::Error::from);
    let cfg = match id.and_then(Config::for_amba_checked) {
        Ok(c) => c,
        Err(e) => skip!("no PL031 at {BASE:#x}: {e}"),
    };
    let rtc = match Controller::new(regs, cfg) {
        Ok(r) => r,
        Err(e) => fail!("attach: {e}"),
    };
    let fixed = match rtc.enable() {
        Ok(f) => f,
        Err(e) => fail!("enable: {e}"),
    };
    let enabled = matches!(rtc.is_enabled(), Ok(true));
    println!(
        "  PL031 id {:#010x} {:?}, weekday fix {fixed}, enabled {enabled}",
        cfg.id.0,
        rtc.variant(),
    );
    ensure!(enabled, "probe left the counter off");
    let now = match rtc.read_time() {
        Ok(t) => t,
        Err(e) => fail!("read_time: {e}"),
    };
    println!("  time {}", show(&now));
    ensure!(
        now.year >= 2024 && now.year < 2100,
        "implausible year {}",
        now.year
    );

    let secs = now.to_secs();
    let ahead = RtcTime::from_secs(secs + 3600);
    if let Err(e) = rtc.set_time(&ahead) {
        fail!("set_time: {e}");
    }
    let back = match rtc.read_time() {
        Ok(t) => t.to_secs(),
        Err(e) => fail!("read_time: {e}"),
    };
    // The counter runs on the host's clock: under host load seconds can
    // pass between the write and the read, so the bound is generous and
    // the order (never behind what was written) is the real check.
    ensure!(
        (secs + 3600..=secs + 3600 + SLACK_SECS).contains(&back),
        "read {back}, wrote {}",
        secs + 3600
    );
    if let Err(e) = rtc.set_time(&RtcTime::from_secs(back - 3600)) {
        fail!("restore: {e}");
    }

    let at = RtcTime::from_secs(i64::from(rtc.read_counter()) + 2);
    if let Err(e) = rtc.set_alarm(&at, true) {
        fail!("set_alarm: {e}");
    }
    let a = match rtc.read_alarm() {
        Ok(a) => a,
        Err(e) => fail!("read_alarm: {e}"),
    };
    ensure!(
        a.enabled && !a.pending && a.time == at,
        "alarm read back {a:?}"
    );
    let t0 = ctx.hal.now();
    // The interrupt context's value: `take_irq` reads and acknowledges MIS.
    let irq = rtc.irq_handle();
    // Two seconds of the RTC's (host) clock; the bound is generous so a
    // loaded host cannot fail it, and the check below is on the RTC's own
    // counter, not on how long the guest waited.
    let bound = Bound::new(
        Duration::from_secs(SLACK_SECS as u64),
        Duration::from_millis(5),
    );
    let fired = block_on(
        wait::until(&ctx.hal, AlarmPending, bound, || {
            irq.irq_status().alarm().then_some(())
        }),
        || {},
    );
    if fired.is_err() {
        fail!(
            "alarm did not fire within {SLACK_SECS} s (counter {}, MR {})",
            rtc.read_counter(),
            at.to_secs()
        );
    }
    let fired_at = rtc.read_counter();
    println!(
        "  alarm fired after {:?} at counter {fired_at}",
        ctx.hal.now() - t0,
    );
    ensure!(
        i64::from(fired_at) >= at.to_secs(),
        "alarm fired at {fired_at}, before MR {}",
        at.to_secs()
    );
    ensure!(irq.take_irq().alarm(), "handler did not claim the alarm");
    ensure!(!rtc.irq_status().alarm(), "alarm still pending");
    if let Err(e) = rtc.alarm_irq_enable(false) {
        fail!("alarm off: {e}");
    }
    Ok(())
}

/// What the scenario waits for (the driver itself never waits).
#[derive(Clone, Copy)]
struct AlarmPending;
impl hw::Label for AlarmPending {
    const DEVICE: &'static str = pl031::DEVICE;
    fn name(&self) -> &'static str {
        "AlarmPending"
    }
}
