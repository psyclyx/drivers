//! Register ordering and surprise removal on every access boundary.
use gs_mailbox::{Config, Error, Mailbox, regs::MBOX};
use gs_mailbox_model::Model;
use hw::{Bound, time::ms};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::new(Config::AOC), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut port = Mailbox::new(m, Config::AOC)?;
            port.enable(3)?;
            let bound = Bound::new(ms(1), ms(1));
            port.notify(&s, 2)?;
            port.outgoing()?;
            s.with_device(|d, _| {
                d.drain();
                d.echo = true;
            });
            port.send(&s, 1, &[0, 1, 2], bound).await?;
            port.receive(&s, 1, bound).await?;
            let saved = port.suspend(1)?;
            port.shared_word(&s, 0)?;
            port.enable(saved)?;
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
    assert_eq!(audit::fences(&trace, MBOX).count(), 0);
    assert_eq!(audit::sync(&trace, MBOX).count(), 0);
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
