//! Synthetic authorized v3 flow on the GENI I²C controller, including
//! three physical reset cycles and two transfer acknowledgments.
mod firmware;
use firmware::{RESET, VERSION, normal_install, v3};
use probe::{Faulty, Removal, audit};
use qcom_geni::{Controller as Host, Protocol, regs::GENI};
use qcom_geni_model::{GeniModel, ModelConfig};
use sim::{DMA_BASE, Sim};
use st21nfc::{ADDRESS, Config, Controller, Port};
use st21nfc_model::{St21, pins::Pads};
fn run(plan: &Removal) -> (Sim<GeniModel>, Result<(), hw::Kind>) {
    let mut dev = GeniModel::new(ModelConfig::new(3));
    let mut target = St21::new(st21nfc_model::ModelConfig::default());
    normal_install(&mut target);
    dev.i2c = i2c_model::TargetBus::new().with(ADDRESS, target);
    let h = Sim::new(dev, DMA_BASE);
    let cfg = qcom_geni::Config::holi(Protocol::I2c { hz: 400_000 }, 19_200_000);
    let r = h
        .run_within(hw::time::ms(1000), async {
            let mut bus = Host::new(Faulty::new(h.mmio(), plan), cfg).map_err(|e| e.kind())?;
            bus.start(&h).await.map_err(|e| e.kind())?;
            let mut pins = Pads::default();
            let mut ctrl = Controller::new(Config::new(ADDRESS));
            let mut maintenance = ctrl.maintenance(&mut pins, RESET);
            let mut scratch = [0; 258];
            let mut port = Port::new(&mut bus, &h, &mut scratch);
            maintenance
                .inspect(&mut port, |_| {})
                .await
                .map_err(|e| e.kind())?;
            let after = maintenance
                .install(&mut port, v3(), |_| {})
                .await
                .map_err(|e| e.kind())?;
            assert_eq!(after.firmware, VERSION);
            assert_eq!(maintenance.progress().confirmed, 2);
            ctrl.stop(&h);
            bus.stop(&h).await.map_err(|e| e.kind())?;
            Ok(())
        })
        .expect("bounded maintenance");
    (h, r)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (h, r) = run(&plan);
    r.unwrap();
    h.with_device(|dev, _| {
        let peer = dev.i2c.target_mut::<St21>(ADDRESS).unwrap();
        assert_eq!(peer.invalid, 0);
        assert_eq!(peer.remaining(), 0);
    });
    let trace = h.records();
    assert_eq!(audit::fences(&trace, GENI).count(), 0);
    assert_eq!(audit::sync(&trace, GENI).count(), 0);
    assert!(plan.accesses() > 250);
    println!("Loader {} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let one = Removal::after(k);
        match run(&one).1 {
            Ok(()) => assert_eq!(one.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, hw::Kind::Gone, "k={k}"),
        }
    }
}
