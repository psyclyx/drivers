//! Register ordering and surprise removal on every access boundary.
use dsi_model::LINK;
use mdss_panel::{Cabc, Controller, Error};
use mdss_panel_model::{Chip, bus, config};
use probe::{Faulty, Removal, audit};
use qcom_dsi::{Config, Controller as Dsi, regs::DSI};
use qcom_dsi_model::Host;
use sim::{DMA_BASE, Sim};
fn host(e: qcom_dsi::Error) -> Error {
    match e {
        qcom_dsi::Error::Gone => Error::Gone,
        _ => panic!("{e:?}"),
    }
}

fn run(plan: &Removal) -> (Sim<Host>, Result<(), Error>) {
    let s = Sim::new(Host::new(bus(Chip::Nt36672c)), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut d = Dsi::new(m, Config::new(LINK, 10, 20)).map_err(host)?;
            d.stop(&s).await.map_err(host)?;
            d.start(&s).map_err(host)?;
            let cfg = config();
            let mut c = Controller::new(&cfg)?;
            c.prepared(&s);
            c.enable(&mut d, &s).await?;
            d.stream(&s, true).map_err(host)?;
            c.post_enable(&mut d, &s).await?;
            c.cabc(&mut d, &s, Cabc::Ui).await?;
            c.check(&mut d, &s).await?;
            c.disable(&mut d, &s).await?;
            d.stop(&s).await.map_err(host)?;
            Ok(())
        })
        .expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, DSI).count(), 0);
    assert_eq!(audit::sync(&trace, DSI).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
