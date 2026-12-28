//! Ordering, cache ownership and removal at every register access.
mod common;
use common::{bell, boot};
use hw::time::ms;
use probe::{Faulty, Removal, audit};
use qcom_ipcc::regs::IPCC;
use qcom_tme::{Controller, Error, Timeouts};
use qcom_tme_model::{LEN, Model};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let memory = s.alloc(LEN, 4096);
    boot(&s);
    let m = Faulty::new(s.mmio(), plan);
    let r = s
        .run_within(ms(20_000), async {
            let bell = bell(&s, &m).map_err(|e| {
                assert_eq!(e, qcom_ipcc::Error::Gone);
                Error::Gone
            })?;
            let mut c = Controller::new(bell, memory, Timeouts::LINUX)?;
            c.start(&s).await?;
            let mut reply = [0; 8];
            assert_eq!(c.request(&s, b"ping", &mut reply).await?, 4);
            assert_eq!(&reply[..4], b"ping");
            c.stop(&s).await
        })
        .expect("driver hung");
    (s, r)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, IPCC).next(), None);
    assert_eq!(audit::sync(&trace, IPCC).next(), None);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
