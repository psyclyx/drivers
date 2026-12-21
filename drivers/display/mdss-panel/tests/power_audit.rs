//! GPIO reset and coupled supply on one PMIC arbiter. Sweep every MMIO access.
mod common;
use common::{ARB, PAD, model, power};
use hw::error::BusError;
use mdss_panel::{Controller, Error, power::Retention};
use probe::{Faulty, Removal, audit};
use qcom_lcdb::Controller as Bias;
use qcom_spmi_model::{ArbModel, map, windows};
use qpnp::{Pin, pins::Mode};
use sim::{DMA_BASE, Sim};

fn gone(e: impl BusError) -> Error {
    assert_eq!(e.bus_kind(), hw::Kind::Gone);
    Error::Gone
}
fn run(plan: &Removal) -> (Sim<ArbModel>, Result<(), Error>) {
    let s = Sim::new(model(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let r = s
        .run_within(hw::time::ms(500), async {
            let mut b = qcom_spmi::Controller::new(windows(&m), ARB);
            b.start(&s).map_err(gone)?;
            let mut pin = Pin::probe(&mut b, &s, qpnp_model::BANK, 2)
                .await
                .map_err(gone)?;
            pin.configure(&mut b, &s, Mode::Output(false), PAD)
                .await
                .map_err(gone)?;
            let mut rails = [Bias::new(qcom_lcdb_model::CONFIG).unwrap()];
            rails[0].start(&mut b, &s).await.map_err(gone)?;
            let mut supplies = power();
            let cfg = mdss_panel_model::config();
            let mut panel = Controller::new(&cfg)?;
            for keep in [Retention::Keep, Retention::Off] {
                supplies
                    .pre_prepare(&mut rails, &mut pin, &mut b, &s)
                    .await?;
                supplies.prepare(&mut panel, &mut pin, &mut b, &s).await?;
                supplies.unprepare(keep, &mut pin, &mut b, &s).await?;
            }
            supplies.off(&mut rails, &mut b, &s).await?;
            rails[0].stop(&mut b, &s).await.map_err(gone)?;
            Ok(())
        })
        .expect("timed out");
    (s, r)
}
#[test]
fn power_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, map()).count(), 0);
    assert_eq!(audit::sync(&trace, map()).count(), 0);
    assert!(plan.accesses() > 100);
    println!("{} power accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
