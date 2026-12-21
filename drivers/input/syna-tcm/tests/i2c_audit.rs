//! Register ordering and surprise removal on every access boundary.
use adapter::regs::GENI;
use probe::{Faulty, Removal, audit};
use qcom_geni as adapter;
use qcom_geni_model::{GeniModel, ModelConfig};
use sim::{DMA_BASE, Sim};
use syna_tcm::{Controller, Error, Event, Protocol};
use syna_tcm_model::{
    ModelConfig as PanelConfig,
    legacy::{CLIENT, I2cPanel},
    touch,
};
const CFG: adapter::Config =
    adapter::Config::holi(adapter::Protocol::I2c { hz: 400_000 }, 19_200_000);
fn model() -> GeniModel {
    let mut dev = GeniModel::new(ModelConfig::new(3));
    let mut panel = I2cPanel::new(PanelConfig::new(Protocol::V1));
    panel.panel.queue(0x11, &touch(2, 450, 670));
    dev.i2c = i2c_model::TargetBus::new().with(CLIENT.addr, panel);
    dev
}
fn transport(e: adapter::Error) -> Error {
    assert_eq!(e, adapter::Error::Gone);
    Error::Gone
}

fn run(plan: &Removal) -> (Sim<GeniModel>, Result<(), Error>) {
    let s = Sim::new(model(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut b = adapter::Controller::new(m, CFG).map_err(transport)?;
            b.start(&s).await.map_err(transport)?;
            let mut packet = [0; 32];
            let mut scratch = [0; 2048];
            let mut c = Controller::i2c(CLIENT, &mut packet, 15)?;
            c.start(&mut b, &s, &mut scratch).await?;
            let event = c.report(&mut b, &s, &mut scratch).await?;
            let Event::Touch(touch, None) = event else {
                panic!("missing contact");
            };
            let contact = touch.frame.get(2).unwrap();
            assert_eq!((contact.x, contact.y), (450, 670));
            b.stop(&s).await.map_err(transport)?;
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
    assert_eq!(audit::fences(&trace, GENI).count(), 0);
    assert_eq!(audit::sync(&trace, GENI).count(), 0);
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
