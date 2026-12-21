//! Register ordering and surprise removal on every access boundary.
use adapter::regs::GENI;
use probe::{Faulty, Removal, audit};
use qcom_geni as adapter;
use qcom_geni_model::{GeniModel, ModelConfig};
use qcom_i2c_pmic::{Controller, Error, Interrupts, Trigger};
use qcom_i2c_pmic_model::{CONFIG, DOMAIN, LINE, bus};
use sim::{DMA_BASE, Sim};
const CFG: adapter::Config =
    adapter::Config::holi(adapter::Protocol::I2c { hz: 400_000 }, 19_200_000);
fn model() -> GeniModel {
    let mut dev = GeniModel::new(ModelConfig::new(3));
    dev.i2c = bus();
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
            {
                let mut c = Controller::new(&mut b, CONFIG)?;
                let mut irq = Interrupts::new(DOMAIN)?;
                irq.start(&mut c, &s).await?;
                irq.configure(&mut c, &s, LINE, Trigger::Rising, true)
                    .await?;
                let page = spmi::Peripheral::new(0, LINE.page).unwrap();
                page.write(&mut c, &s, 0x40, &[0x78, 0x23]).await?;
                let mut pair = [0; 2];
                page.read(&mut c, &s, 0x40, &mut pair).await?;
                assert_eq!(pair, [0x78, 0x23]);
                irq.pending(&mut c, &s).await?;
                irq.ack(&mut c, &s, LINE).await?;
                irq.stop(&mut c, &s).await?;
            }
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
