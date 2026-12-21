//! Register ordering and surprise removal on every access boundary.
use coresight::TraceId;
use exynos_bdu::{Config, Controller, Error, Filter, Format, Selector};
use exynos_bdu_model::{AUDIT, DEBUG, Fault, Model};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
use syscon::Direct;

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = (|| {
        let mut sys = Direct::new(&m, 0x44);
        let mut c = Controller::new(
            &m,
            Config {
                selector: Selector {
                    base: 0x50,
                    point: 3,
                    offset: DEBUG.offset,
                    mux: 0x23,
                },
                filter: Filter {
                    path: 0xa0,
                    ignore_path: 0xf,
                    rdwr: Some(true),
                    format: Format::Address {
                        value: 0x8_0380_0000,
                        ignore: 0x1fff,
                    },
                },
                id: TraceId::new(71).unwrap(),
            },
        )?;
        c.start(&s, &mut sys)?;
        c.status()?;
        c.suspend(&s, &mut sys)?;
        s.with_device(|d, _| d.inject(Fault::PowerLoss));
        c.resume(&s, &mut sys)?;
        c.stop(&s, &mut sys)?;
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
    assert_eq!(audit::fences(&trace, &AUDIT).count(), 0);
    assert_eq!(audit::sync(&trace, &AUDIT).count(), 0);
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
