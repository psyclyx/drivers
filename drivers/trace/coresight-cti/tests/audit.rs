//! Register ordering and surprise removal on every access boundary.
use coresight_cti::{
    Controller,
    Direction::{Input, Output},
    Drive, Error, Wiring,
    regs::MAP,
};
use coresight_cti_model::{Fault, Model};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = (|| {
        let mut c = Controller::new(
            m,
            Wiring {
                inputs: 8,
                outputs: 2,
                filtered: 0,
                channels: 15,
            },
        );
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
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, &MAP).count(), 0);
    assert_eq!(audit::sync(&trace, &MAP).count(), 0);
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
