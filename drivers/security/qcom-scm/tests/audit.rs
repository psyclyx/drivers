//! Register ordering and surprise removal on every access boundary.
use probe::{Faulty, Removal, audit};
use qcom_scm::{Config, Controller, Error, wire::EXT_BYTES};
use qcom_scm_model::{CONDUIT, Conduit, Injection, Model};
use scm::{Arg, Request, service};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut c = Controller::new(
                Conduit::new(&s, m),
                s.alloc(EXT_BYTES, 64),
                Config::probe(2),
            );
            c.start(&s)?;
            c.call(&s, &service::Pas(3).supported()).await?;
            s.with_device(|d, _| {
                d.inject(Injection::Busy);
                d.inject(Injection::Interrupt(123));
            });
            let r = Request::new(service::HDCP, [Arg::Value(7); 10]);
            c.call(&s, &r).await?;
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
