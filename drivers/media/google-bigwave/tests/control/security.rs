//! Monitor ordering, frame leases, IRQ draining and removal.
use super::*;
use google_bigwave_model::MONITOR;
use hw::Window;
use smccc::{
    Monitor,
    exynos::media::{Error as Denial, State as Ownership},
};
use smccc_model::{Conduit, media::Fault as Refusal};
use video::{Arena, Protected};

type Mapping = Protected<SimDma<Model>>;
type Secure<'a, M = SimMmio<Model>> = Controller<'a, M, Mapping, 2, 4>;

fn secure_world() -> Sim<Model> {
    Sim::new(
        Model::new(ModelConfig {
            protected: true,
            padding: Some(18),
            ..ModelConfig::default()
        }),
        DMA_BASE,
    )
}

fn monitor(s: &Sim<Model>) -> impl Monitor<Error = hw::Kind> + use<'_> {
    Conduit::new(s, Window::new(s.mmio(), MONITOR))
}

fn storage(s: &Sim<Model>) -> Mapping {
    let d = alloc(s);
    let window = Arena::of(&d).unwrap();
    Protected::new(d, window)
}

fn fixture<'a, M: Mmio>(
    s: &Sim<Model>,
    m: M,
    fields: &'a [Field],
    image: &'a mut [u32],
) -> (Secure<'a, M>, Ports) {
    let mut c = Secure::new(m, fast()).unwrap();
    let session = c
        .open(Profile::new(fields).unwrap(), image, stream())
        .unwrap();
    let source = c.map(session, storage(s), Access::Read).unwrap();
    let target = c.map(session, storage(s), Access::Write).unwrap();
    (
        c,
        Ports {
            session,
            source,
            target,
        },
    )
}

fn active<'a>(s: &Sim<Model>, fields: &'a [Field], image: &'a mut [u32]) -> (Secure<'a>, Ports) {
    let (mut c, ports) = fixture(s, s.mmio(), fields, image);
    s.run(c.start(s)).unwrap();
    (c, ports)
}

fn refusal(s: &Sim<Model>, n: u32) {
    fault(s, Fault::Protection(Refusal::Deny(n)));
}

#[test]
fn split_irq_cannot_release_mapping_or_demote_power_before_monitor() {
    let s = secure_world();
    let profile = fields();
    let mut bank = [0; WORDS];
    let (mut c, ports) = active(&s, &profile, &mut bank);
    let mut service = monitor(&s);
    s.with_device(|d, _| d.enqueue(script()));
    let token = push(&mut c, ports, Direction::Decode).unwrap();
    let plan = c.next_job().unwrap().unwrap();
    let irq = c.irq_handle();
    assert_eq!(c.launch_protected(&s, &mut service, plan), Ok(token));
    assert_eq!(c.protection(), Some((token, Ownership::Held)));
    assert_eq!(
        c.finish_protected(&s, &mut service, token),
        Err(Invalid::Busy.into())
    );
    s.advance(us(90));
    assert_eq!(c.on_irq(&s, irq.take_irq()), Ok(None));
    assert_eq!(c.state(), State::Draining);
    assert_eq!(
        c.finish_protected(&s, &mut service, token),
        Err(Invalid::Busy.into())
    );
    s.advance(us(10));
    let done = c.poll(&s).unwrap().unwrap();
    assert_eq!(done.token, token);
    assert!(done.successful());
    assert_eq!(c.release(token), Err(Invalid::Busy.into()));
    assert!(c.unmap(ports.target).is_err());
    assert_eq!(c.next_job(), Err(Invalid::Busy.into()));
    s.advance(ms(20));
    assert_eq!(c.expire(s.now()), Ok(false));
    assert_eq!(
        c.session(ports.session).unwrap().result().unwrap().1[12],
        0x1234_5678
    );
    c.finish_protected(&s, &mut service, token).unwrap();
    c.release(token).unwrap();
    assert_eq!(c.protection(), None);
    assert_eq!(c.expire(s.now()), Ok(true));
    s.run(c.stop_protected(&s, &mut service)).unwrap();
    assert!(c.into_protected_sessions().is_ok());
    s.with_device(|m, _| {
        assert_eq!(m.failure(), None);
        assert_eq!(m.requests().len(), 1);
        assert_eq!(
            m.monitor().calls(),
            [
                [0x8200_2010, 0, 13, 1, 0, 0, 0, 0],
                [0x8200_2010, 0, 13, 0, 0, 0, 0, 0]
            ]
        );
    });
}

#[test]
fn bounded_padding_request_rejects_stale_and_write_only_inputs() {
    let s = secure_world();
    let profile = fields();
    let mut bank = [0; WORDS];
    let (mut c, ports) = active(&s, &profile, &mut bank);
    let mut service = monitor(&s);
    let span = Span::new(32, 256);
    assert_eq!(
        c.padding(&s, &mut service, ports.target, span),
        Err(Invalid::Access.into())
    );
    for invalid in [Span::prefix(0), Span::new(8192, 1), Span::new(u32::MAX, 2)] {
        assert_eq!(
            c.padding(&s, &mut service, ports.source, invalid),
            Err(Invalid::Buffer.into())
        );
    }
    let base = c
        .session(ports.session)
        .unwrap()
        .mapping(ports.source)
        .unwrap()
        .0
        .base();
    assert_eq!(c.padding(&s, &mut service, ports.source, span), Ok(18));
    let mut reject = smccc_model::Model::default();
    reject.status(17);
    assert_eq!(
        c.padding(&s, &mut reject, ports.source, span),
        Err(DeviceFault::Protection(Denial::Status(17)).into())
    );
    let token = push(&mut c, ports, Direction::Decode).unwrap();
    assert_eq!(
        c.padding(&s, &mut service, ports.source, span),
        Err(Invalid::Busy.into())
    );
    c.cancel(token).unwrap();
    let d = c.unmap(ports.source).unwrap();
    let replacement = c.map(ports.session, d, Access::Read).unwrap();
    assert_ne!(replacement, ports.source);
    assert_eq!(
        c.padding(&s, &mut service, ports.source, span),
        Err(Invalid::Buffer.into())
    );
    s.with_device(|d, _| {
        assert_eq!(
            d.queries(),
            [[0x8200_211e, u64::from(base), 32, 256, 0, 0, 0, 0]]
        );
        assert_eq!(d.monitor().calls().len(), 0);
    });
}

#[test]
fn rejected_or_stale_dispatch_never_enables_the_hardware() {
    let s = secure_world();
    let profile = fields();
    let mut bank = [0; WORDS];
    let (mut c, ports) = active(&s, &profile, &mut bank);
    let mut service = monitor(&s);
    let token = push(&mut c, ports, Direction::Decode).unwrap();
    let plan = c.next_job().unwrap().unwrap();
    c.cancel(token).unwrap();
    assert_eq!(
        c.launch_protected(&s, &mut service, plan),
        Err(Invalid::Dispatch.into())
    );
    let token = push(&mut c, ports, Direction::Encode).unwrap();
    let plan = c.next_job().unwrap().unwrap();
    refusal(&s, 32);
    assert_eq!(
        c.launch_protected(&s, &mut service, plan),
        Err(DeviceFault::Protection(Denial::Status(32)).into())
    );
    assert_eq!(c.protection(), None);
    s.with_device(|m, _| {
        assert_eq!(m.monitor().calls().len(), 1);
        assert_eq!(m.requests().len(), 0);
    });
    let done = s.run(c.execute_protected(&s, &mut service, plan)).unwrap();
    assert_eq!(done.token, token);
    assert!(done.successful());
    c.release(token).unwrap();
}

#[test]
fn captured_result_survives_refusal_and_recovery() {
    let s = secure_world();
    let profile = fields();
    let mut bank = [0; WORDS];
    let (mut c, ports) = active(&s, &profile, &mut bank);
    let mut service = monitor(&s);
    let token = push(&mut c, ports, Direction::Encode).unwrap();
    let plan = c.next_job().unwrap().unwrap();
    c.launch_protected(&s, &mut service, plan).unwrap();
    let done = s.run(c.wait(&s)).unwrap();
    refusal(&s, 31);
    assert_eq!(
        c.finish_protected(&s, &mut service, token),
        Err(DeviceFault::Protection(Denial::Status(31)).into())
    );
    assert_eq!(c.state(), State::Failed);
    let mut c = c.into_protected_sessions().err().unwrap();
    assert_eq!(c.release(token), Err(Invalid::Busy.into()));
    assert_eq!(c.protection(), Some((token, Ownership::Held)));
    s.run(c.recover_protected(&s, &mut service)).unwrap();
    assert_eq!(c.session(ports.session).unwrap().result().unwrap().0, done);
    c.release(token).unwrap();
    s.with_device(|m, _| {
        assert!(!m.monitor().engine());
        assert_eq!(m.monitor().calls().len(), 3);
    });
}

#[test]
fn timeout_releases_only_after_disable_and_stuck_drain_can_retry() {
    let s = secure_world();
    let profile = fields();
    let mut bank = [0; WORDS];
    let (mut c, ports) = active(&s, &profile, &mut bank);
    let mut service = monitor(&s);
    let token = push(&mut c, ports, Direction::Decode).unwrap();
    let plan = c.next_job().unwrap().unwrap();
    fault(&s, Fault::Stall);
    timeout(
        s.run(c.execute_protected(&s, &mut service, plan)),
        Wait::Frame,
    );
    assert_eq!(c.protection(), None);
    c.release(token).unwrap();
    fault(&s, Fault::Clear);
    let token = push(&mut c, ports, Direction::Decode).unwrap();
    let plan = c.next_job().unwrap().unwrap();
    fault(&s, Fault::Pending);
    timeout(
        s.run(c.execute_protected(&s, &mut service, plan)),
        Wait::Idle,
    );
    assert_eq!(c.protection(), Some((token, Ownership::Held)));
    assert!(s.run(c.stop_protected(&s, &mut service)).is_err());
    s.with_device(|m, _| assert!(m.monitor().engine()));
    fault(&s, Fault::Clear);
    s.run(c.stop_protected(&s, &mut service)).unwrap();
    assert_eq!(c.protection(), None);
    assert!(c.into_protected_sessions().is_ok());
}

#[test]
fn cancelled_execution_and_lost_ack_hold_the_correct_token() {
    let s = secure_world();
    let profile = fields();
    let mut bank = [0; WORDS];
    let (mut c, ports) = active(&s, &profile, &mut bank);
    let mut service = monitor(&s);
    let token = push(&mut c, ports, Direction::Decode).unwrap();
    let plan = c.next_job().unwrap().unwrap();
    assert!(
        s.run_within(us(5), c.execute_protected(&s, &mut service, plan))
            .is_none()
    );
    assert_eq!(c.protection(), Some((token, Ownership::Held)));
    s.run(c.abort(&s, token)).unwrap();
    c.finish_protected(&s, &mut service, token).unwrap();
    c.release(token).unwrap();
    let token = push(&mut c, ports, Direction::Encode).unwrap();
    let plan = c.next_job().unwrap().unwrap();
    fault(&s, Fault::Protection(Refusal::LostAck));
    assert_eq!(c.launch_protected(&s, &mut service, plan), Err(Error::Gone));
    let mut c = c.into_protected_sessions().err().unwrap();
    assert_eq!(c.cancel(token), Err(Invalid::Busy.into()));
    assert_eq!(c.protection(), Some((token, Ownership::Uncertain)));
    s.with_device(|m, _| assert!(m.monitor().engine()));
    c.release_isolated(&s, &mut service).unwrap();
    assert_eq!(c.state(), State::Gone);
    s.with_device(|m, _| assert!(!m.monitor().engine()));
    assert!(c.into_protected_sessions().is_ok());
}

async fn path<M: Mmio>(s: &Sim<Model>, regs: M, service: &mut impl Monitor) -> Result<()> {
    let profile = fields();
    let mut image = [0; WORDS];
    let (mut c, ports) = fixture(s, regs, &profile, &mut image);
    c.start(s).await?;
    let padding = c.padding(s, service, ports.source, Span::new(16, 1024))?;
    assert_eq!(padding, 18);
    for direction in [Direction::Decode, Direction::Encode] {
        s.with_device(|d, _| d.enqueue(script()));
        let token = push(&mut c, ports, direction)?;
        let plan = c.next_job()?.unwrap();
        let done = c.execute_protected(s, service, plan).await?;
        assert_eq!(done.token, token);
        c.release(token)?;
    }
    c.stop_protected(s, service).await
}

fn run(after: u64) -> u64 {
    use probe::{Faulty, Removal, audit};
    let s = secure_world();
    let plan = Removal::after(after);
    let regs = Faulty::new(s.mmio(), &plan);
    let view = Window::new(Faulty::new(s.mmio(), &plan), MONITOR);
    let mut service = Conduit::new(&s, view);
    let result = s
        .run_within(ms(20), path(&s, regs, &mut service))
        .expect("bounded");
    if after == u64::MAX {
        result.unwrap();
        s.with_device(|m, _| {
            assert_eq!(m.failure(), None);
            assert!(!m.monitor().engine());
        });
        let trace = s.records();
        assert_eq!(audit::fences(&trace, r::BIGWAVE).count(), 0);
        assert_eq!(audit::sync(&trace, r::BIGWAVE).count(), 0);
    } else {
        match result {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "after {after}"),
            Err(e) => assert_eq!(e, Error::Gone, "after {after}"),
        }
    }
    plan.accesses()
}

#[test]
fn clean_path() {
    assert!(run(u64::MAX) > 100);
}

#[test]
fn surprise_removal() {
    let n = run(u64::MAX);
    eprintln!("Bigwave protected removal sweep over {n} accesses");
    for k in 0..=n {
        run(k);
    }
}

#[test]
fn futures_are_send_and_bounded() {
    use hw::{
        NopHal,
        testing::{ZeroMmio, assert_send},
    };
    fn measured(f: impl core::future::Future + Send) -> usize {
        assert_send(&f);
        let size = core::mem::size_of_val(&f);
        drop(f);
        size
    }
    let s = secure_world();
    let profile = fields();
    let mut bank = [0; WORDS];
    let (mut driver, ports) = active(&s, &profile, &mut bank);
    push(&mut driver, ports, Direction::Encode).unwrap();
    let plan = driver.next_job().unwrap().unwrap();
    let mut c = Controller::<_, Protected<()>, 1, 4>::new(ZeroMmio, fast()).unwrap();
    let mut service = smccc_model::Model::default();
    let sizes = [
        measured(c.execute_protected(&NopHal, &mut service, plan)),
        measured(c.recover_protected(&NopHal, &mut service)),
        measured(c.stop_protected(&NopHal, &mut service)),
    ];
    eprintln!("Bigwave protected future sizes {sizes:?}");
    assert!(sizes.iter().all(|n| *n < 4096));
}
