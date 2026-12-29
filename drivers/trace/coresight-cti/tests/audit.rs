//! Register ordering and surprise removal on every access boundary.
use coresight_cti::{
    Controller,
    Direction::{Input, Output},
    Drive, Error, Wiring,
    regs::{EXTENDED_MAP, MAP},
};
use coresight_cti_model::{Fault, Model, ModelConfig};
use hw::AmbaId;
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal, extended: bool) -> (Sim<Model>, Result<(), Error>) {
    let mut cfg = ModelConfig {
        extended,
        ..ModelConfig::default()
    };
    if extended {
        cfg.management.pid = AmbaId(0x000b_b922);
        cfg.management.devid[0] = 0x4_2800;
    }
    let s = Sim::new(Model::new(cfg), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = (|| {
        let wiring = Wiring {
            inputs: 8,
            outputs: 2,
            filtered: 0,
            channels: 15,
        };
        let mut c = if extended {
            Controller::extended(m, wiring, None)
        } else {
            Controller::new(m, wiring)
        };
        c.start(&s)?;
        c.connect(&s, Output, 1, 2)?;
        c.connect(&s, Input, 3, 2)?;
        c.gate(&s, 2, false)?;
        c.drive(&s, 2, Drive::Set)?;
        c.status()?;
        c.suspend(&s)?;
        s.with_device(|d, _| d.inject(Fault::PowerLoss));
        c.resume(&s)?;
        c.drive(&s, 2, Drive::Clear)?;
        c.drive(&s, 2, Drive::Pulse)?;
        c.acknowledge(&s, 1)?;
        c.disconnect(&s, Input, 3, 2)?;
        c.disconnect(&s, Output, 1, 2)?;
        c.stop(&s)?;
        Ok(())
    })();
    (s, result)
}
#[test]
fn audit_and_removal() {
    check(false, &MAP);
    check(true, &EXTENDED_MAP);
}
fn check(extended: bool, map: hw::regmap::RegMap) {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan, extended);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, map).count(), 0);
    assert_eq!(audit::sync(&trace, map).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal, extended).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
