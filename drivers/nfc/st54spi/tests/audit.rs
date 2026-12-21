//! SPI through the USI FIFO with removal at every register access.
use sim::{DMA_BASE, Sim};
use spi::Transfer;
use spi_model::TargetBus;
use st54spi::{Config, Controller, Power, Release};
use st54spi_model::{CLIENT, Control, Model, ModelConfig};
fn device() -> exynos_usi_model::UsiModel {
    let mut target = Model::new(ModelConfig::default());
    target.reply(&[0xff, 0xff, 0x90, 0]);
    let mut m = exynos_usi_model::UsiModel::new(exynos_usi_model::ModelConfig {
        protocol: adapter().protocol,
    });
    m.spi = TargetBus::default().with(CLIENT.cs, target);
    m
}
fn adapter() -> exynos_usi::Config {
    exynos_usi::Config {
        input_hz: CLIENT.max_hz * 4,
        ..exynos_usi_model::SPI_CONFIG
    }
}
fn run(s: &Sim<exynos_usi_model::UsiModel>, mmio: impl hw::Mmio) -> Result<(), hw::Kind> {
    s.run_within(hw::time::ms(200), async {
        let mut pins = Control::default();
        let mut bus = exynos_usi::Controller::new(mmio, adapter()).map_err(|e| e.kind())?;
        bus.start(s).await.map_err(|e| e.kind())?;
        let mut c = Controller::new(Config::new(CLIENT, Power::St54LEnable)).unwrap();
        c.start(&mut pins, s).await.unwrap();
        let mut answer = [0; 2];
        c.message(
            &mut bus,
            &mut pins,
            s,
            &mut [
                Transfer::Write(&[0x22, 0x34]),
                Transfer::Read(&mut answer, 0),
            ],
        )
        .await
        .map_err(|e| e.kind())?;
        assert_eq!(answer, [0x90, 0]);
        assert!(!pins.routed);
        c.stop(&mut pins, s, Release::Idle).unwrap();
        Ok(())
    })
    .expect("bounded transfer")
}
use probe::{Faulty, Removal, audit};
#[test]
fn audit_and_removal() {
    let s = Sim::new(device(), DMA_BASE);
    let plan = Removal::after(u64::MAX);
    run(&s, Faulty::new(s.mmio(), &plan)).unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, exynos_usi::regs::SPI).count(), 0);
    assert_eq!(audit::sync(&trace, exynos_usi::regs::SPI).count(), 0);
    println!("{} accesses", plan.accesses());
    assert!(plan.accesses() > 10);
    for k in 0..=plan.accesses() {
        let s = Sim::new(device(), DMA_BASE);
        let one = Removal::after(k);
        match run(&s, Faulty::new(s.mmio(), &one)) {
            Ok(()) => assert_eq!(one.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, hw::Kind::Gone, "k={k}"),
        }
    }
}
