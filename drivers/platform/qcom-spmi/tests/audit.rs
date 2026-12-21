//! Register ordering and surprise removal on every access boundary.
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
mod common;
use common::{PON, SOURCE, config, world};
use gpio::Trigger;
use qcom_spmi::{Controller, Error};
use qcom_spmi_model::{ArbModel, map, windows};

fn run(plan: &Removal) -> (Sim<ArbModel>, Result<(), Error>) {
    let s = Sim::new(world(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut c = Controller::new(windows(&m), config());
            c.start(&s)?;
            c.enable(&s, SOURCE, Trigger::Both).await?;
            let h = c.irq_handle(SOURCE)?;
            s.with_device(|d, _| {
                d.bus
                    .target::<qcom_spmi_model::Qpnp<spmi_model::Ram>>(PON)
                    .unwrap()
                    .input(2);
            });
            if let Some(event) = h.take_irq()? {
                c.on_irq(&s, event).await?;
            }
            PON.write(&mut c, &s, 0x40, &[255; 8]).await?;
            PON.read(&mut c, &s, 0x40, &mut [0; 8]).await?;
            c.disable(&s, SOURCE).await?;
            c.stop(&s)?;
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
    let regs = map();
    assert_eq!(audit::fences(&trace, regs).count(), 0);
    assert_eq!(audit::sync(&trace, regs).count(), 0);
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
