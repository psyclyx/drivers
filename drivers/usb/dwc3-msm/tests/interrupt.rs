//! Cancellation before and after each resource operation.
mod common;
use common::{GADGET, HOST, SLEEP, world};
use dwc3_msm::{Request, State};
use dwc3_msm_model::resources;
use hw::time::ms;
use sim::Interruption;

fn exercise(nth: usize) -> usize {
    let (s, mut c) = world();
    let mut cut = Interruption::new(nth);
    let mut op = async |req: Request| {
        cut.around(|| {
            s.with_device(|m, cx| {
                m.held().contains(&req.resource) == req.enable || m.resource(cx.now(), req)
            })
        })
        .await
    };
    let outcome = s.run_within(ms(25), async {
        c.start(&s, &mut op, HOST).await?;
        c.suspend(&s, &mut op, SLEEP).await?;
        c.resume(&s, &mut op).await?;
        c.switch(&s, &mut op, Some(GADGET)).await?;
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
    s.with_device(|m, _| {
        assert_eq!(m.held(), [], "boundary {nth}");
        assert!(
            m.violations().is_empty(),
            "boundary {nth} {:?}",
            m.violations()
        );
    });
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

#[test]
fn reset_hold_and_suspended_surprise_removal() {
    let (s, mut c) = world();
    let mut op = resources(&s);
    assert!(
        s.run_within(hw::time::us(3), c.start(&s, &mut op, HOST))
            .is_none()
    );
    s.run(c.stop(&s, &mut op)).unwrap();
    s.run(c.start(&s, &mut op, HOST)).unwrap();
    s.run(c.suspend(&s, &mut op, SLEEP)).unwrap();
    s.with_device(|m, _| m.vanish());
    let mut expected = s.trace();
    expected.push(sim::Access::Fence(hw::Fence::Full));
    s.run(c.release_removed(&s, &mut op)).unwrap();
    assert_eq!(s.trace(), expected);
    s.with_device(|m, _| {
        assert_eq!(m.held(), []);
        assert!(m.violations().is_empty(), "{:?}", m.violations());
    });
}

#[test]
fn interrupted_dbm_block_reset_retains_the_clock_through_release() {
    use dwc3_msm::{Error, Fault, Resource, regs as r};
    use dwc3_msm_model::Fault as Inject;
    use hw::time::us;
    let (s, mut c) = world();
    let mut op = resources(&s);
    let begin = s.now();
    assert!(
        s.run_within(us(1_005), c.start(&s, &mut op, GADGET))
            .is_none()
    );
    assert!(s.run_within(us(500), c.stop(&s, &mut op)).is_none());
    s.with_device(|m, _| {
        assert_ne!(m.reg(r::SOFT_RESET.offset) & r::DBM_SFT_RST, 0);
        assert!(m.held().contains(&Resource::CoreClock));
        assert!(!m.held().contains(&Resource::Transport));
        m.inject(Inject::DropWrite(r::SOFT_RESET.offset));
    });
    assert!(matches!(s.run(c.stop(&s, &mut op)),
        Err(Error::Device(Fault::Readback{offset,..})) if offset == r::SOFT_RESET.offset));
    assert_eq!(s.now() - begin, ms(2));
    s.with_device(|m, _| assert!(m.held().contains(&Resource::CoreClock)));
    common::clean(&s, &mut c);
    assert_eq!(s.now() - begin, ms(2));
    s.with_device(|m, _| assert_eq!(m.reg(r::SOFT_RESET.offset), 0));
}

#[test]
fn isolated_dbm_reset_release_has_no_register_access() {
    let (s, mut c) = world();
    let mut op = resources(&s);
    assert!(
        s.run_within(hw::time::us(1_001), c.start(&s, &mut op, GADGET))
            .is_none()
    );
    s.with_device(|m, _| m.vanish());
    s.clear_trace();
    s.run(c.release_removed(&s, &mut op)).unwrap();
    assert_eq!(s.trace(), [sim::Access::Fence(hw::Fence::Full)]);
    s.with_device(|m, _| {
        assert_eq!(m.held(), []);
        assert!(m.violations().is_empty(), "{:?}", m.violations());
    });
}
