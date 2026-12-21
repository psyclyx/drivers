//! Cancellation before and after each resource operation.
mod common;
use common::{DEVICE, HOST, WAKE, clean, world};
use dwc3_exynos::{Request, State};
use hw::time::ms;
use sim::Interruption;

fn exercise(nth: usize) -> usize {
    let (s, mut c) = world();
    let mut cut = Interruption::new(nth);
    let mut op = async |req: Request| {
        cut.around(|| {
            s.with_device(|m, _| m.held().contains(&req.resource) == req.enable || m.resource(req))
        })
        .await
    };
    let outcome = s.run_within(ms(25), async {
        c.start(&s, &mut op, HOST).await?;
        c.suspend(&s, &mut op, WAKE).await?;
        c.resume(&s, &mut op, false).await?;
        c.switch(&s, &mut op, Some(DEVICE)).await?;
        c.stop(&s, &mut op).await
    });
    if let Some(r) = outcome {
        assert_eq!(nth, 0);
        r.unwrap();
    } else {
        s.run(c.stop(&s, &mut op)).unwrap();
    }
    assert_eq!(cut.hit(), nth != 0);
    assert_eq!(c.state(), State::Stopped);
    clean(&s);
    cut.count()
}

#[test]
fn interrupted_provider_calls_reconcile_before_mmio() {
    let count = exercise(0);
    assert!(count >= 40);
    println!("resource boundaries {count}");
    for nth in 1..=count {
        exercise(nth);
    }
}
