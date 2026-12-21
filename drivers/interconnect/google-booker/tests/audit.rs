//! Register ordering and surprise removal on every access boundary.
use google_booker::{Controller, Domain, Domains, Error, Interrupt, Irq, Line};
use google_booker_model::{CONDUIT, CONFIG, Conduit, Model, RESOURCES};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = (|| {
        let mut monitor = Conduit::new(&s, m);
        let irq = Interrupt {
            domain: Domain::NonSecure,
            line: Line::Error,
        };
        let mut c = Controller::new(
            [RESOURCES[0], RESOURCES[3]],
            google_booker::Config {
                domains: Domains::One(irq.domain),
                ..CONFIG
            },
        )?;
        c.start(&s, &mut monitor)?;
        let handle = c.irq_handle()?;
        s.with_device(|d, _| assert!(d.signal(3, irq, 0xc400_0000, u64::MAX, u64::MAX)));
        let mut bits = handle.pending(&mut monitor, irq)?;
        let Some(Irq::Captured(record, result)) = handle.take_irq(&mut monitor, &mut bits)? else {
            panic!("missing source")
        };
        result?;
        assert_eq!(record.address, Some(u64::MAX));
        c.stop(&s, &mut monitor)?;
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
    assert_eq!(audit::fences(&trace, CONDUIT).count(), 0);
    assert_eq!(audit::sync(&trace, CONDUIT).count(), 0);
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
