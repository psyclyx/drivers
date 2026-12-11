//! `probe`'s audits over the driver: the fence and sync auditors over
//! bring-up, the alarm and NVRAM paths, and a surprise-removal sweep that
//! takes the chip away after every access of bring-up.

mod common;

use core::future::Future;
use core::pin::pin;
use core::time::Duration;

use common::*;
use hw::error::Kind;
use probe::fault::{Faulty, GoneAfter, Plan};
use rtc_cmos::ctrl::{Alarm, Controller};
use rtc_cmos::{Result, RtcTime};
use rtc_cmos_model::{ModelConfig, RtcModel};
use sim::{DMA_BASE, Sim, SimMmio};

/// Run `fut` under `sim`, failing if it is still pending after `limit` of
/// virtual time: a wait that never sees the device gone would spin here.
fn run_within<F: Future>(sim: &S, limit: Duration, fut: F) -> F::Output {
    let t0 = sim.now();
    let mut fut = pin!(fut);
    sim.run(core::future::poll_fn(|cx| {
        assert!(
            sim.now().since(t0) <= limit,
            "still pending after {limit:?}"
        );
        fut.as_mut().poll(cx)
    }))
}

/// What bring-up returns: the time, the alarm, NVRAM byte 0.
type Up = (RtcTime, Alarm, u8);

/// `cmos_do_probe` and the RTC core's registration over any register
/// block: attach, `mc146818_does_rtc_work`, a time read, the alarm read,
/// an alarm set one minute ahead, an NVRAM byte, the periodic rate and
/// the clock.
fn up<M: hw::Mmio>(sim: &S, m: M) -> Result<Up> {
    let mut c = Controller::new(m, fast_cfg())?;
    let limit = ms(500);
    run_within(sim, limit, c.does_rtc_work(sim))?;
    let t = run_within(sim, limit, c.read_time(sim))?;
    let alarm = run_within(sim, limit, c.read_alarm(sim))?;
    let at = RtcTime::from_secs(t.to_secs() + 60);
    run_within(sim, limit, c.set_alarm(sim, &at, true))?;
    let b = c.nvram_read(0)?;
    c.set_periodic_rate(Some(1024))?;
    c.set_time(&RtcTime::from_secs(t.to_secs() + 3600))?;
    Ok((t, alarm, b))
}

fn faulty(plan: impl Plan) -> (S, Faulty<SimMmio<RtcModel>, impl Plan>) {
    let sim = Sim::new(RtcModel::new(ModelConfig::default()), DMA_BASE);
    let m = Faulty::new(sim.mmio(), plan);
    (sim, m)
}

#[test]
fn bring_up_alarm_and_nvram_pass_the_fence_and_sync_audits() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let t = bring_up(&sim, &ctrl);
    sim.run(ctrl.set_alarm(&sim, &RtcTime::from_secs(t.to_secs() + 60), true))
        .unwrap();
    ctrl.set_time(&RtcTime::from_secs(START + 3600)).unwrap();
    ctrl.set_periodic_rate(Some(1024)).unwrap();
    ctrl.nvram_write(4, 0x5a).unwrap();
    let _ = ctrl.take_irq();
    let t = sim.records();
    let map = rtc_cmos::regs::CMOS;
    assert_eq!(probe::audit::fences(&t, map).collect::<Vec<_>>(), []);
    assert_eq!(probe::audit::sync(&t, map).collect::<Vec<_>>(), []);
}

/// The chip leaves after `k` accesses, for every `k` bring-up makes:
/// bring-up fails with `Gone` (never a timeout, a panic or a decoded
/// all-ones time) or, when only trailing writes were lost, returns what
/// the intact chip returned.
#[test]
fn gone_after_every_access_of_bring_up_is_gone() {
    let (sim, m) = faulty(());
    let clean = up(&sim, &m).unwrap();
    let n = m.accesses();
    assert!(n > 20, "{n}");
    for k in 0..=n {
        let (sim, m) = faulty(GoneAfter { accesses: k });
        match up(&sim, &m) {
            Ok(v) => assert_eq!(v, clean, "k = {k}: Ok with a different result"),
            Err(e) => assert_eq!(e.kind(), Kind::Gone, "k = {k}: {e:?}"),
        }
    }
}
