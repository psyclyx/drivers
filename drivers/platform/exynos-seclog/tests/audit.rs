//! Monitor handoff, data-path ordering and surprise removal.
use exynos_seclog::{
    Config, Controller, Error, State,
    wire::{BYTES, LIMIT},
};
use exynos_seclog_model::{CONDUIT, Conduit, Model};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut m = Conduit::new(&s, Faulty::new(s.mmio(), plan));
    let result = s
        .run_within(hw::time::ms(50), async {
            let mut c =
                Controller::new(s.alloc(BYTES, 4096), Config { hwirq: 60 }).map_err(|e| e.0)?;
            if let Err(e) = c.register(&s, &mut m) {
                assert_eq!(c.state(), State::Pending);
                assert!(c.into_buffer().is_err());
                return Err(e);
            }
            s.with_device(|d, cx| {
                assert!(d.append(cx, 4, 7, 1, b"Hello"));
                assert!(d.append(cx, 4, 7, 2, b"world"));
                assert!(d.take_irq());
            });
            assert_eq!(c.on_irq(&s)?, 16);
            let mut buf = [0; LIMIT];
            for expected in [b"Hello", b"world"] {
                let e = c.pop(&s, 4, &mut buf)?.unwrap();
                assert_eq!(&buf[..e.len], expected);
            }
            assert_eq!(c.on_irq(&s)?, 0);
            s.with_device(|d, cx| assert!(d.append(cx, 7, 1, 1, b"drop")));
            c.set_enabled(false);
            assert_eq!(c.on_irq(&s)?, 0);
            s.with_device(|d, _| d.reset());
            c.after_reset(&s);
            assert!(c.into_buffer().is_ok());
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
    assert_eq!(plan.accesses(), 2);
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        let (sim, r) = run(&removal);
        match r {
            Ok(()) => assert_eq!(removal.lost_reads(), 0),
            Err(e) => assert_eq!(e, Error::Gone),
        }
        if k == 1 {
            sim.with_device(|d, _| assert_eq!(d.registered(), Some(DMA_BASE)));
        }
    }
}
