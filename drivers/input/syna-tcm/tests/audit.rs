//! Trace the interrupt worker through the SPI controller and remove it at every access.
use exynos_usi::{Controller as Adapter, regs::SPI as MAP};
use exynos_usi_model::{ModelConfig, UsiModel as Model};
use hw::{error::Kind, time::ms};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
use syna_tcm::{Controller, Protocol};
use syna_tcm_model::{Panel, touch};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Kind>) {
    let cfg = exynos_usi_model::SPI_CONFIG;
    let mut chip = Model::new(ModelConfig {
        protocol: cfg.protocol,
    });
    let mut panel = Panel::new(Protocol::V2);
    panel.queue(0x11, &touch(2, 400, 367));
    chip.spi = spi_model::TargetBus::default().with(0, panel);
    let s = Sim::new(chip, DMA_BASE);
    let result = s
        .run_within(ms(400), async {
            let mut bus = Adapter::new(Faulty::new(s.mmio(), plan), cfg).map_err(|e| e.kind())?;
            bus.start(&s).await.map_err(|e| e.kind())?;
            let mut c = Controller::new(syna_tcm_model::CLIENT, 19);
            let mut buf = [0; 2048];
            c.start(&mut bus, &s, &mut buf)
                .await
                .map_err(|e| e.kind())?;
            c.report(&mut bus, &s, &mut buf)
                .await
                .map_err(|e| e.kind())?;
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
    let records = s.records();
    assert_eq!(audit::fences(&records, MAP).count(), 0);
    assert_eq!(audit::sync(&records, MAP).count(), 0);
    assert!(plan.accesses() > 30);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Kind::Gone, "k={k}"),
        }
    }
}
