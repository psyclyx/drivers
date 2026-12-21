//! Register ordering and surprise removal on every access boundary.
use exynos_etr_miu::{Config, Controller, Error, Function, regs::MAP};
use exynos_etr_miu_model::{Model, resources};
use hw::{BusAddr, Segment};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
use usb::Speed;

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut c = Controller::new(
                m,
                Config::gs101(
                    Segment::new(BusAddr(0x000c_1000_0000), 0x1_0000),
                    Function {
                        interface: 3,
                        endpoint: 2,
                    },
                ),
            )?;
            let mut op = resources(&s);
            c.bind(&s, &mut op).await?;
            c.reprogram(&s)?;
            c.set_alt(&s, &mut op, 3, 1, Speed::Super).await?;
            c.set_alt(&s, &mut op, 3, 0, Speed::Super).await?;
            c.set_alt(&s, &mut op, 3, 1, Speed::High).await?;
            c.stop(&s, &mut op).await?;
            s.with_device(|m, _| assert!(m.released() && m.valid()));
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
    assert_eq!(audit::fences(&trace, MAP).count(), 0);
    assert_eq!(audit::sync(&trace, MAP).count(), 0);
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
