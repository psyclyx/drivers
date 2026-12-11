//! `probe`'s audits over the driver: the fence and sync auditors over
//! probe, the time and alarm paths, and a surprise-removal sweep that takes
//! the cell away after every access of bring-up, for each variant.

mod common;

use common::*;
use hw::error::Kind;
use pl031::ctrl::Alarm;
use pl031::quirks::Variant;
use pl031::{AmbaId, Config, Controller, Error, Result, RtcTime};
use pl031_model::{ModelConfig, RtcModel};
use probe::fault::{Faulty, GoneAfter, Plan};
use sim::{DMA_BASE, Sim, SimMmio};

const VARIANTS: [Variant; 3] = [Variant::Arm, Variant::StV1, Variant::StV2];

/// What bring-up returns: the weekday fix, the time, the alarm read back.
type Up = (bool, RtcTime, Alarm);

/// `pl031_probe` and a first use over any register block: the PeriphID
/// (all ones or a torn read is no PrimeCell, which is how a departed cell
/// answers before attach), attach, enable, read the time, set it, arm the
/// alarm and read it back, take the interrupt.
fn up<M: hw::Mmio>(m: M) -> Result<Up> {
    let cfg = AmbaId::read_from(&m)
        .and_then(Config::for_amba)
        .ok_or(Error::Gone)?;
    let rtc = Controller::new(m, cfg)?;
    let fixed = rtc.enable()?;
    let t = rtc.read_time()?;
    rtc.set_time(&NOW)?;
    rtc.set_alarm(&RtcTime::from_secs(NOW.to_secs() + 60), true)?;
    let a = rtc.read_alarm()?;
    let _ = rtc.take_irq();
    Ok((fixed, t, a))
}

fn faulty(v: Variant, plan: impl Plan) -> (S, Faulty<SimMmio<RtcModel>, impl Plan>) {
    let sim = Sim::new(
        RtcModel::new(ModelConfig {
            variant: v,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let m = Faulty::new(sim.mmio(), plan);
    (sim, m)
}

#[test]
fn bring_up_time_and_alarm_pass_the_fence_and_sync_audits() {
    for v in VARIANTS {
        let (sim, m) = faulty(v, ());
        up(&m).unwrap();
        let t = sim.records();
        let map = pl031::regs::PL031;
        assert_eq!(
            probe::audit::fences(&t, map).collect::<Vec<_>>(),
            [],
            "{v:?}"
        );
        assert_eq!(probe::audit::sync(&t, map).collect::<Vec<_>>(), [], "{v:?}");
    }
}

/// The cell leaves after `k` accesses, for every `k` bring-up makes:
/// bring-up fails with `Gone` (never a panic or an all-ones time or
/// alarm) or, when only trailing writes were lost, returns what the intact
/// cell returned.
#[test]
fn gone_after_every_access_of_bring_up_is_gone() {
    for v in VARIANTS {
        let (_sim, m) = faulty(v, ());
        let clean = up(&m).unwrap();
        let n = m.accesses();
        assert!(n > 10, "{v:?}: {n}");
        for k in 0..=n {
            let (_sim, m) = faulty(v, GoneAfter { accesses: k });
            match up(&m) {
                Ok(r) => assert_eq!(r, clean, "{v:?}, k = {k}: Ok with a different result"),
                Err(e) => assert_eq!(e.kind(), Kind::Gone, "{v:?}, k = {k}: {e:?}"),
            }
        }
    }
}
