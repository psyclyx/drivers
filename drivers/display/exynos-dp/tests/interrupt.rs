//! Provider interruption and deferred LINK interrupts.
mod common;
use common::{bring_up, clean, mode, stream, world};
use exynos_dp::{Error, Events, Fault, Invalid, Request, Resource, State};
use exynos_dp_model::{Fault as Inject, resources};
use hw::time::ms;
use sim::Interruption;

fn exercise(nth: usize) -> usize {
    let (s, mut c) = world();
    s.with_device(|m, _| m.inject(Inject::ClockRate(dp::Rate::Hbr2)));
    let mut cut = Interruption::new(nth);
    let mut op = async |req| {
        cut.around(|| s.with_device(|m, cx| m.resource(cx.now(), req)))
            .await
    };
    let result = s.run_within(ms(100), async {
        c.start(&s, &mut op).await?;
        c.probe(&s).await?;
        c.train(&s, &mut op).await?;
        c.video(&s, mode(), None).await?;
        c.stop_video(&s)?;
        c.stop(&s, &mut op).await
    });
    assert_eq!(cut.hit(), nth != 0);
    if let Some(r) = result {
        assert_eq!(nth, 0);
        r.unwrap();
    } else {
        assert!(cut.hit());
    }
    clean(&s, &mut c);
    assert_eq!(c.state(), State::Stopped);
    for resource in [Resource::Lanes, Resource::Power] {
        assert_eq!(c.vote_status(resource), Some(false));
    }
    cut.count()
}

#[test]
fn interrupted_start_fallback_training_and_release() {
    let n = exercise(0);
    assert!(n >= 20);
    println!("provider boundaries {n}");
    for nth in 1..=n {
        exercise(nth);
    }
}

#[test]
fn interrupted_power_release_can_be_retried_after_refusal_and_loss() {
    let (s, mut c) = world();
    bring_up(&s, &mut c);
    let mut op = async |req| {
        let ok = s.with_device(|m, cx| m.resource(cx.now(), req));
        if req == Request::Power(false) {
            core::future::pending::<()>().await;
        }
        ok
    };
    assert_eq!(s.run_within(ms(10), c.stop(&s, &mut op)), None);
    assert_eq!(c.vote_status(Resource::Power), None);
    assert_eq!(c.vote_status(Resource::Lanes), Some(false));
    s.with_device(|m, _| {
        assert_eq!(m.held(), (false, None));
        m.inject(Inject::Refuse(Request::Power(false)));
        m.vanish();
    });
    let before = s.trace().len();
    assert_eq!(
        s.run(c.stop(&s, &mut resources(&s))),
        Err(Error::Device(Fault::Provider(Request::Power(false))))
    );
    assert_eq!(c.vote_status(Resource::Power), None);
    s.run(c.release_removed(&s, &mut resources(&s))).unwrap();
    assert_eq!(c.vote_status(Resource::Power), Some(false));
    assert_eq!(s.trace().len(), before);
}

#[test]
fn delayed_vsync_and_authentication_do_not_cross_modes_or_connections() {
    let (s, mut c) = world();
    assert_eq!(c.irq_handle().take_irq(), Err(Invalid::State.into()));
    assert_eq!(s.trace().len(), 0);
    stream(&s, &mut c);
    c.common_irqs(1 << 16).unwrap();
    s.with_device(|m, _| {
        m.raise(Events {
            common: 1 << 16,
            video: 128,
            ..Events::default()
        });
    });
    let captured = c.irq_handle().take_irq().unwrap();
    let notice = c.on_irq(captured).unwrap();
    assert!(notice.vsync);
    assert_ne!(notice.authentication, 0);
    assert!(!s.irq_asserted());
    c.stop_video(&s).unwrap();
    s.run(c.video(&s, mode(), None)).unwrap();
    assert_eq!(c.on_irq(captured), Err(Invalid::State.into()));
    let captured = c.irq_handle().take_irq().unwrap();
    clean(&s, &mut c);
    assert_eq!(c.irq_handle().take_irq(), Err(Invalid::State.into()));
    bring_up(&s, &mut c);
    assert_eq!(c.on_irq(captured), Err(Invalid::State.into()));
    clean(&s, &mut c);
}
