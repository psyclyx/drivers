//! Register ordering and surprise removal on every access boundary.
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
use trusty::{Request, Transfer, Trusty};
use trusty_smc::{
    Config, Controller, Error,
    shared::{Cursor, Role, Shared},
    wire,
};
use trusty_smc_model::{CONDUIT, Conduit, Injection, Model};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut t = Controller::<_, _, 4>::new(
                Conduit::new(&s, m),
                s.alloc(4096, 4096),
                s.alloc(4096, 4096),
                Config::LINUX,
            );
            t.start(&s)?;
            let mut log = Shared::new(s.alloc(4096, 4096), Role::Log);
            let mut cpu = Shared::new(s.alloc(4096, 4096), Role::Scheduler(8));
            log.start(&mut t, &s).await?;
            cpu.start(&mut t, &s).await?;
            s.with_device(|d, cx| {
                d.append(cx, b"log\n");
                d.inject(Injection::Status(wire::FIQ_INTERRUPTED));
                d.inject(Injection::Status(wire::INTERRUPTED));
            });
            cpu.report(&s, 3, 10)?;
            t.call(&s, Request::kick(6, 1)).await?;
            assert_eq!(cpu.requested(&s, 3)?, 0);
            assert_eq!(log.read_line(&s, &mut Cursor::default(), &mut [0; 12])?, 4);
            let data = s.alloc(4096, 4096);
            let id = t.share(&s, &trusty::pages(&data).unwrap(), Transfer::SHARED)?;
            t.reclaim(&s, id)?;
            cpu.stop(&mut t, &s).await?;
            log.stop(&mut t, &s).await?;
            t.suspend(&s)?;
            t.resume(&s)?;
            t.stop(&s)?;
            s.with_device(|d, _| assert!(d.valid && d.grants.is_empty()));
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
