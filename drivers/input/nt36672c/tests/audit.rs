//! Trace the interrupt worker through the SPI controller and remove it at every access.
use hw::{error::Kind, time::ms};
use nt36672c::Controller;
use nt36672c_model::{Panel, packet};
use probe::{Faulty, Removal, audit};
use qcom_geni::{Config, Controller as Adapter, Protocol, regs::GENI as MAP};
use qcom_geni_model::{GeniModel as Model, ModelConfig};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Kind>) {
    let cfg = Config::holi(Protocol::Spi, 24_000_000);
    let mut chip = Model::new(ModelConfig::new(1));
    let mut panel = Panel::new(9);
    panel.queue(packet(&[9, 22, 12, 1]));
    chip.spi = spi_model::TargetBus::default().with(0, panel);
    let s = Sim::new(chip, DMA_BASE);
    let result = s
        .run_within(ms(400), async {
            let mut bus = Adapter::new(Faulty::new(s.mmio(), plan), cfg).map_err(|e| e.kind())?;
            bus.start(&s).await.map_err(|e| e.kind())?;
            let mut ctl = Controller::new(nt36672c_model::CLIENT);
            ctl.adopt(&mut bus, &s).await.map_err(|e| e.kind())?;
            ctl.report(&mut bus, &s).await.map_err(|e| e.kind())?;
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
