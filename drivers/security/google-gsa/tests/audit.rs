//! Register ordering and surprise removal on every access boundary.
use google_gsa::{Config, Controller, Datagram, Error, Image};
use google_gsa_model::Gsa;
use gs_mailbox::regs::MBOX;
use gsa::kdn::{Operation, Service, Slot, Update, Wrapped};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Gsa>, Result<(), Error>) {
    let s = Sim::new(Gsa::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut c = Controller::new(m, s.alloc(4096, 4096), Config::LINUX)?;
            c.start(&s)?;
            c.sjtag_status(&s).await?;
            c.kdn(&s, Operation::Configure).await?;
            c.acquire(&s).await?;
            let slot = Slot::new(14).unwrap();
            let key = || Wrapped::new(&[2; 72]).unwrap();
            c.kdn(&s, Operation::Update(Update::Program(slot, key())))
                .await?;
            c.kdn(&s, Operation::Derive(key(), &mut [0; 32])).await?;
            c.kdn(&s, Operation::Restore).await?;
            c.kdn(&s, Operation::Update(Update::Evict(slot))).await?;
            c.load(&s, Image::Aoc, &[4; 4096], 0x3420_0000).await?;
            c.datagram(&s, 0x8000_0001, Datagram::Read(&mut [0; 8]))
                .await?;
            c.call(&s, 2, 0, &[1, 2], &mut [0; 16]).await?;
            c.release(&s).await?;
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
