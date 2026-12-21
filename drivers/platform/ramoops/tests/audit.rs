//! Register ordering and surprise removal on every access boundary.
use probe::{Faulty, Removal, audit};
use ramoops::{Config, Controller, Error, Stamp, regs::ZONE};
use ramoops_model::Model;
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = (|| {
        let mut log = Controller::new(
            m,
            Config {
                offset: 0,
                mapped: 128,
                bytes: 128,
                salt: 0,
            },
        )?;
        log.clear(&s)?;
        log.append(&s, &[0xff; 105])?;
        log.append(&s, &[0x24; 32])?;
        log.read(1, &mut [0; 40])?;
        log.stop(&s);
        log.start(&s)?;
        log.dump(
            &s,
            Stamp {
                seconds: -123,
                micros: 124,
                compressed: false,
            },
            b"old",
        )?;
        log.stamp()?;
        log.stop(&s);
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
    assert_eq!(audit::fences(&trace, ZONE).count(), 0);
    assert_eq!(audit::sync(&trace, ZONE).count(), 0);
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
