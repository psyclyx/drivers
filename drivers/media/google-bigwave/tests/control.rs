//! Serialized register dispatch, scheduling, fault and mapping behavior.
use google_bigwave::{
    Access, Binding, Config, Field, Job, Profile, Revision, Status, Stream, Token,
};
use google_bigwave::{
    Controller, Error, Fault as DeviceFault, Invalid, Outcome, Priority, Result, State, Timeouts,
    Unsupported, Wait, regs as r,
};
use google_bigwave_model::Fault;
use google_bigwave_model::{Frame, Model, ModelConfig, Read, Write};
use hw::{
    Bound, Mmio,
    time::{ms, us},
};
use sim::{DMA_BASE, SimDma};
use sim::{Sim, SimMmio};
use video::{Direction, Span, Tag};

mod common;
#[path = "control/performance.rs"]
mod performance;
#[path = "common/policy.rs"]
mod policy;
use common::*;

type Core<'a> = Controller<'a, SimMmio<Model>, SimDma<Model>, 4, 4>;
fn setup<'a>(s: &Sim<Model>, fields: &'a [Field], image: &'a mut [u32]) -> (Core<'a>, Ports) {
    let config = fast();
    let mut c = Controller::new(s.mmio(), config).unwrap();
    let ports = open(s, &mut c, fields, image, stream());
    s.run(c.start(s)).unwrap();
    (c, ports)
}
fn fast() -> Config {
    let mut config = cfg();
    config.timeouts = Timeouts {
        frame: Bound::new(ms(2), us(25)),
        disable: Bound::new(ms(1), us(10)),
        idle: ms(5),
    };
    config
}
fn open<'a>(
    s: &Sim<Model>,
    c: &mut Core<'a>,
    fields: &'a [Field],
    image: &'a mut [u32],
    settings: Stream,
) -> Ports {
    let session = c
        .open(Profile::new(fields).unwrap(), image, settings)
        .unwrap();
    let source = c.map(session, alloc(s), Access::Read).unwrap();
    let target = c.map(session, alloc(s), Access::Write).unwrap();
    Ports {
        session,
        source,
        target,
    }
}
fn fault(s: &Sim<Model>, f: Fault) {
    s.with_device(|m, _| m.inject(f));
}
fn launch(s: &Sim<Model>, c: &mut Core<'_>, p: Ports) -> Token {
    let t = push(c, p, Direction::Decode).unwrap();
    let plan = c.next_job().unwrap().unwrap();
    assert_eq!(c.launch(s, plan), Ok(t));
    t
}
fn timeout(r: Result<google_bigwave::Completion>, expected: Wait) {
    assert!(
        matches!(r,Err(Error::Timeout{waiting_for,..}) if waiting_for==expected),
        "{r:?}"
    );
}

#[test]
fn shared_irq_waits_for_bus_and_ignores_old_samples() {
    let s = world();
    let fields = fields();
    let mut image = [0; WORDS];
    let (mut c, p) = setup(&s, &fields, &mut image);
    s.with_device(|m, _| m.enqueue(script()));
    let irq = c.irq_handle();
    assert_eq!(irq.take_irq(), Ok(None));
    let token = launch(&s, &mut c, p);
    assert_eq!(c.current(), Some(token));
    assert_eq!(c.state(), State::Executing);
    assert_eq!(c.poll(&s), Ok(None));
    assert_eq!(
        c.read(&s, p.target, 128, &mut [0; 4]),
        Err(Invalid::Busy.into())
    );
    assert_eq!(c.write(p.source, 16, b"xx"), Err(Invalid::Busy.into()));
    assert_eq!(c.next_job(), Err(Invalid::Busy.into()));
    assert_eq!(c.cancel(token), Err(Invalid::Busy.into()));
    s.advance(us(90));
    assert!(s.irq_asserted());
    let stale = irq.take_irq();
    let event = irq.take_irq().unwrap().unwrap();
    assert!(
        event
            .status()
            .contains(Status::IRQ | Status::IRQ_FRAME_READY | Status::AXI_WR_PENDING)
    );
    assert_eq!(event.status().coding(), 1);
    assert_eq!(c.on_irq(&s, Ok(Some(event))), Ok(None));
    assert!(!s.irq_asserted());
    assert_eq!(c.state(), State::Draining);
    assert!(c.session(p.session).unwrap().result().is_none());
    let current = s.mmio().read(r::BIGO_REG_STAT);
    assert_eq!(
        current & (Status::CODING_MODE | Status::MODE.0 | Status::IRQ_MASK),
        0
    );
    s.advance(us(10));
    let done = c.poll(&s).unwrap().unwrap();
    assert_eq!(done.outcome, Outcome::Complete);
    assert!(done.status.contains(Status::AXI_WR_PENDING));
    assert_eq!(c.state(), State::Running);
    assert_eq!(c.close(p.session).err(), Some(Invalid::Busy.into()));
    assert_eq!(c.unmap(p.source).err(), Some(Invalid::Busy.into()));
    c.release(token).unwrap();
    let fresh = launch(&s, &mut c, p);
    assert_eq!(c.on_irq(&s, stale), Ok(None));
    assert_eq!(c.state(), State::Executing);
    assert_eq!(s.run(c.wait(&s)).unwrap().token, fresh);
    assert_eq!(c.release(token), Err(Invalid::Token.into()));
    c.release(fresh).unwrap();
    assert_eq!(s.with_device(|m, _| m.failure()), None);
}

#[test]
fn hardware_errors_retain_original_irq_and_readback() {
    let s = world();
    let fields = fields();
    let mut shadow = [0; WORDS];
    let (mut c, p) = setup(&s, &fields, &mut shadow);
    for status in [
        0,
        4,
        8,
        32,
        0x0200 | 0x5680_0000,
        0x0400 | 0x7200_0000,
        16 | 32,
    ] {
        s.with_device(|m, _| {
            m.enqueue(Frame {
                status,
                ..Frame::default()
            });
        });
        let token = launch(&s, &mut c, p);
        let done = s.run(c.wait(&s)).unwrap();
        assert_eq!(done.outcome, Outcome::Fault);
        assert_eq!(
            done.status.check(),
            Err(DeviceFault::Status(done.status.0).into())
        );
        assert_eq!(done.status.0 & status, status);
        let id = (status & 0x600 != 0).then_some((status >> 23) as u8);
        assert_eq!(done.status.overflow_id(), id);
        assert_eq!(
            c.session(p.session).unwrap().result().unwrap().1[2],
            done.status.0
        );
        c.release(token).unwrap();
    }
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn priority_fifo_invalidation_cancellation_and_expiration() {
    let s = world();
    let fields = fields();
    let mut first = [0; WORDS];
    let mut second = [0; WORDS];
    let mut third = [0; WORDS];
    let (mut c, one) = setup(&s, &fields, &mut first);
    let bg = Stream {
        priority: Priority::Background,
        ..stream()
    };
    c.configure(one.session, bg).unwrap();
    let two = open(&s, &mut c, &fields, &mut second, stream());
    let three = open(&s, &mut c, &fields, &mut third, stream());
    let background = push(&mut c, one, Direction::Encode).unwrap();
    let prior = c.next_job().unwrap().unwrap();
    assert_eq!(prior.token(), background);
    let high = push(&mut c, two, Direction::Encode).unwrap();
    let later = push(&mut c, three, Direction::Decode).unwrap();
    assert_eq!(c.launch(&s, prior), Err(Invalid::Dispatch.into()));
    assert_eq!(
        c.configure(one.session, stream()),
        Err(Invalid::Busy.into())
    );
    assert_eq!(
        push(&mut c, two, Direction::Decode),
        Err(Invalid::Busy.into())
    );
    assert!(!c.expire(s.now() + ms(6)).unwrap());
    c.cancel(later).unwrap();
    assert_eq!(c.cancel(later), Err(Invalid::Token.into()));
    let new = push(&mut c, three, Direction::Decode).unwrap();
    for (i, t) in [high, new, background].into_iter().enumerate() {
        let d = c.next_job().unwrap().unwrap();
        assert_eq!(d.token(), t);
        let base = stream().load().unwrap() * (i as u64 + 1);
        assert_eq!(d.demand().loads(), [base, base * 2]);
        let done = s.run(c.execute(&s, d)).unwrap();
        assert_eq!(done.token, t);
        c.release(t).unwrap();
    }
    assert_eq!(c.next_job(), Ok(None));
    assert!(!c.expire(s.now() + ms(4)).unwrap());
    s.advance(ms(5));
    assert!(c.expire(s.now()).unwrap());
    let token = push(&mut c, one, Direction::Decode).unwrap();
    assert_eq!(
        c.next_job().unwrap().unwrap().demand().loads(),
        [7200, 14400]
    );
    s.run(c.stop(&s)).unwrap();
    assert_eq!(c.state(), State::Stopped);
    assert!(c.session(one.session).unwrap().pending().is_none());
    assert_eq!(c.cancel(token), Err(Invalid::Token.into()));
    s.run(c.start(&s)).unwrap();
    assert_eq!(c.next_job(), Ok(None));
}

#[test]
fn bad_image_and_relocation_preflight_has_no_hardware_effects() {
    let s = world();
    let fields = fields();
    let mut shadow = [0; WORDS];
    let (mut c, p) = setup(&s, &fields, &mut shadow);
    let full = image(Direction::Decode);
    let good = bindings(p);
    s.clear_trace();
    let mut submit = |image: &[u32], bindings: &[Binding]| {
        c.enqueue(
            p.session,
            Job {
                image,
                bindings,
                tag: Tag::default(),
            },
        )
    };
    assert_eq!(submit(&full[..15], &good), Err(Invalid::Length.into()));
    for idx in [0, 1, 2, 4, 7, 8, 9, 10, 11, 13, 31] {
        let mut bad = full;
        bad[idx] = u32::MAX;
        assert_eq!(submit(&bad, &good), Err(Invalid::Value(idx as u16).into()));
    }
    let mut edit = good;
    edit[0].buffer = p.target;
    assert_eq!(submit(&full, &edit), Err(Invalid::Access.into()));
    edit = good;
    edit[1].buffer = p.source;
    assert_eq!(submit(&full, &edit), Err(Invalid::Access.into()));
    edit = good;
    for span in [
        Span::new(7, 1),
        Span::new(16, 0),
        Span::new(8192, 4),
        Span::new(0, u32::MAX),
    ] {
        edit[0].span = span;
        assert_eq!(submit(&full, &edit), Err(Invalid::Buffer.into()));
    }
    assert_eq!(submit(&full, &good[..1]), Err(Invalid::Binding(10).into()));
    assert_eq!(
        submit(&full, &[good[0], good[0], good[1]]),
        Err(Invalid::Binding(10).into())
    );
    assert_eq!(
        submit(&full, &[good[1], good[0]]),
        Err(Invalid::Binding(9).into())
    );
    assert_eq!(
        submit(&full, &[good[0], good[1], good[1]]),
        Err(Invalid::Binding(10).into())
    );
    assert_eq!(c.next_job(), Ok(None));
    assert_eq!(s.records(), []);
}

#[test]
fn optional_reference_generation_and_disjointness() {
    let s = world();
    let fields = fields();
    let mut shadow = [0; WORDS];
    let mut alt = [0; WORDS];
    let (mut c, p) = setup(&s, &fields, &mut shadow);
    let other = open(&s, &mut c, &fields, &mut alt, stream());
    let spare = alloc(&s);
    let remote = Sim::new(
        Model::new(ModelConfig::default()),
        hw::DmaBuffer::bus_addr(&spare),
    );
    let alias = c.map(p.session, spare, Access::Both).unwrap();
    assert_eq!(
        c.map(other.session, alloc(&remote), Access::Read),
        Err(Invalid::Alias.into())
    );
    let old = c.unmap(alias).unwrap();
    let current = c.map(p.session, old, Access::Both).unwrap();
    assert_eq!(current.index(), alias.index());
    assert!(current.generation() > alias.generation());
    assert_eq!(
        c.session(p.session).unwrap().mapping(alias),
        Err(Invalid::Buffer.into())
    );
    assert_eq!(
        c.write(p.target, 8000, &[1; 300]),
        Err(Invalid::Buffer.into())
    );
    assert_eq!(
        c.read(&s, p.target, u32::MAX, &mut [0; 4]),
        Err(Invalid::Buffer.into())
    );
    let extra = |key| {
        let [input, output] = bindings(p);
        [
            input,
            output,
            Binding {
                word: 11,
                buffer: key,
                span: Span::new(256, 1024),
            },
        ]
    };
    for foreign in [alias, other.source] {
        assert_eq!(
            c.enqueue(
                p.session,
                Job {
                    image: &image(Direction::Decode),
                    bindings: &extra(foreign),
                    tag: Tag::default()
                }
            ),
            Err(Invalid::Buffer.into())
        );
    }
    c.write(current, 256, &[9; 8]).unwrap();
    let token = c
        .enqueue(
            p.session,
            Job {
                image: &image(Direction::Decode),
                bindings: &extra(current),
                tag: Tag::default(),
            },
        )
        .unwrap();
    s.with_device(|m, _| {
        m.enqueue(Frame {
            reads: vec![Read {
                word: 11,
                offset: 0,
                bytes: 2,
            }],
            writes: vec![Write {
                word: 11,
                offset: 0,
                data: vec![21; 2],
            }],
            ..Frame::default()
        });
    });
    let ready = c.next_job().unwrap().unwrap();
    s.run(c.execute(&s, ready)).unwrap();
    let mut read = [0; 2];
    c.read(&s, current, 256, &mut read).unwrap();
    assert_eq!(read, [21, 21]);
    c.release(token).unwrap();
    let (storage, slots) = c.close(p.session).unwrap().into_buffers();
    assert_eq!(slots.iter().flatten().count(), 3);
    let next = c
        .open(Profile::new(&fields).unwrap(), storage, stream())
        .unwrap();
    assert_eq!(next.index(), p.session.index());
    assert_ne!(next, p.session);
    assert_eq!(c.session(p.session).err(), Some(Invalid::Session.into()));
    assert_eq!(c.unmap(current).err(), Some(Invalid::Session.into()));
}

#[test]
fn dropped_wait_preserves_deadline_and_software_timeout_snapshot() {
    for cause in [Fault::Stall, Fault::Mute] {
        let s = world();
        let fields = fields();
        let mut shadow = [0; WORDS];
        let (mut c, p) = setup(&s, &fields, &mut shadow);
        fault(&s, cause);
        let t = launch(&s, &mut c, p);
        let started = s.now();
        assert!(s.run_within(us(500), c.wait(&s)).is_none());
        assert_eq!(c.current(), Some(t));
        timeout(s.run(c.wait(&s)), Wait::Frame);
        assert!(s.now().since(started) <= us(2025));
        assert_eq!(c.state(), State::Running);
        assert_eq!(c.current(), None);
        let done = c.session(p.session).unwrap().result().unwrap().0;
        assert_eq!(done.outcome, Outcome::TimedOut);
        assert!(!done.successful());
        c.release(t).unwrap();
        fault(&s, Fault::Clear);
        launch(&s, &mut c, p);
        assert!(s.run(c.wait(&s)).unwrap().successful());
    }
}

#[test]
fn stuck_bus_or_disable_retains_dma_until_recovery() {
    for fault_kind in [Fault::Pending, Fault::Refuse] {
        let s = world();
        let fields = fields();
        let mut shadow = [0; WORDS];
        let (mut c, p) = setup(&s, &fields, &mut shadow);
        fault(&s, fault_kind);
        if matches!(fault_kind, Fault::Refuse) {
            fault(&s, Fault::Stall);
        }
        let tok = launch(&s, &mut c, p);
        timeout(s.run(c.wait(&s)), Wait::Idle);
        assert_eq!(c.current(), Some(tok));
        assert_eq!(c.state(), State::Failed);
        assert_eq!(c.unmap(p.target).err(), Some(Invalid::Busy.into()));
        assert_eq!(c.cancel(tok), Err(Invalid::Busy.into()));
        fault(&s, Fault::Clear);
        s.run(c.recover(&s)).unwrap();
        assert_eq!(c.state(), State::Running);
        let result = c.session(p.session).unwrap().result().unwrap();
        assert_eq!(result.0.outcome, Outcome::Aborted);
        c.release(tok).unwrap();
        assert_eq!(c.last_error(), None);
    }
}

#[test]
fn cancelled_abort_and_shutdown_remain_recoverable() {
    let s = world();
    let fields = fields();
    let mut shadow = [0; WORDS];
    let (mut c, p) = setup(&s, &fields, &mut shadow);
    for stop in [false, true] {
        fault(&s, Fault::Stall);
        fault(&s, Fault::Refuse);
        let token = launch(&s, &mut c, p);
        if stop {
            assert!(s.run_within(us(100), c.stop(&s)).is_none());
        } else {
            assert!(s.run_within(us(100), c.abort(&s, token)).is_none());
        }
        assert_eq!(c.state(), State::Aborting);
        fault(&s, Fault::Clear);
        s.run(c.recover(&s)).unwrap();
        c.release(token).unwrap();
    }
    s.run(c.stop(&s)).unwrap();
    assert_eq!(c.into_buffers().iter().flatten().count(), 1);
}

#[test]
fn start_validation_and_preexisting_work() {
    let s = world();
    let mut config = cfg();
    config.product = Some(4);
    let mut c = Core::new(s.mmio(), config).unwrap();
    assert_eq!(s.records(), []);
    let product = ModelConfig::default().product;
    assert_eq!(
        s.run(c.start(&s)),
        Err(Unsupported::Product(product).into())
    );
    assert_eq!(c.state(), State::Attached);
    config.product = Some(product);
    config.required = google_bigwave::Capabilities::VP9E;
    let mut c = Core::new(s.mmio(), config).unwrap();
    assert_eq!(s.run(c.start(&s)), Err(Unsupported::Capability(16).into()));
    config = cfg();
    config.timeouts.disable = Bound::new(us(10), us(0));
    assert_eq!(
        Core::new(s.mmio(), config).err(),
        Some(Invalid::Config.into())
    );
    let mut c = Core::new(s.mmio(), cfg()).unwrap();
    fault(&s, Fault::Status(0x60_0053));
    s.run(c.start(&s)).unwrap();
    assert_eq!(s.mmio().read(r::BIGO_REG_STAT) & (0x60_007f), 0);
    assert_eq!(s.run(c.start(&s)), Err(Invalid::State.into()));
    s.run(c.stop(&s)).unwrap();
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn control_readback_identity_and_loss() {
    let s = world();
    let fields = fields();
    let mut shadow = [0; WORDS];
    let (mut c, p) = setup(&s, &fields, &mut shadow);
    fault(&s, Fault::Control);
    let t = push(&mut c, p, Direction::Decode).unwrap();
    assert_eq!(
        c.launch(&s, c.next_job().unwrap().unwrap()),
        Err(DeviceFault::Control(0).into())
    );
    assert_eq!(c.current(), None);
    assert_eq!(c.session(p.session).unwrap().pending(), Some(t));
    fault(&s, Fault::Clear);
    s.run(c.recover(&s)).unwrap();
    c.launch(&s, c.next_job().unwrap().unwrap()).unwrap();
    fault(&s, Fault::Product(1));
    assert_eq!(s.run(c.wait(&s)), Err(DeviceFault::Identity.into()));
    assert_eq!(c.current(), Some(t));
    fault(&s, Fault::Clear);
    s.run(c.recover(&s)).unwrap();
    c.release(t).unwrap();
    launch(&s, &mut c, p);
    s.with_device(|m, _| m.vanish());
    let irq = c.irq_handle().take_irq();
    assert_eq!(c.on_irq(&s, irq), Err(Error::Gone));
    assert_eq!(c.state(), State::Gone);
    assert_eq!(s.run(c.stop(&s)), Err(Error::Gone));
    assert_eq!(s.run(c.recover(&s)), Err(Error::Gone));
    assert_eq!(c.unmap(p.source).err(), Some(Invalid::Busy.into()));
}

#[path = "control/cache.rs"]
mod cache;

#[path = "control/security.rs"]
mod security;

#[test]
fn bigocean_high_depth_and_bounded_aperture() {
    let config = ModelConfig {
        revision: Revision::Ocean,
        words: 512,
        ..ModelConfig::default()
    };
    let s = Sim::new(Model::new(config), DMA_BASE);
    let mut rules = [Field::Skip; 512];
    rules[..WORDS].copy_from_slice(&fields());
    rules[511] = Field::Value(255);
    let mut shadow = [0; 512];
    let mut core = Core::new(s.mmio(), Config::new(Revision::Ocean, 512)).unwrap();
    let ports = open(&s, &mut core, &rules, &mut shadow, stream());
    s.run(core.start(&s)).unwrap();
    let mut data = [0; 512];
    data[3] = 1 << 17;
    data[511] = 0xab;
    let token = core
        .enqueue(
            ports.session,
            Job {
                image: &data,
                bindings: &bindings(ports),
                tag: Tag::default(),
            },
        )
        .unwrap();
    let plan = core.next_job().unwrap().unwrap();
    assert_eq!(plan.work().direction, Direction::Decode);
    assert!(plan.work().high_depth);
    let frame = s.run(core.execute(&s, plan)).unwrap();
    assert!(frame.successful());
    assert_eq!(
        core.session(ports.session).unwrap().result().unwrap().1[511],
        0xab
    );
    s.with_device(|m, _| {
        assert_eq!(m.failure(), None);
        assert_eq!(m.requests()[0].words[511], 0xab);
        assert!(m.requests()[0].high_depth);
    });
    core.release(token).unwrap();
    s.run(core.stop(&s)).unwrap();
}

#[test]
fn power_loss_and_recovery_while_disabling_inherited_work() {
    let s = world();
    let mut c = Core::new(s.mmio(), cfg()).unwrap();
    fault(&s, Fault::Status(1));
    fault(&s, Fault::Refuse);
    assert!(s.run_within(us(500), c.start(&s)).is_none());
    assert_eq!(c.state(), State::Starting);
    fault(&s, Fault::Clear);
    s.run(c.recover(&s)).unwrap();
    assert_eq!(c.state(), State::Running);
    fault(&s, Fault::Status(1));
    fault(&s, Fault::Refuse);
    assert!(matches!(
        s.run(c.stop(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Idle,
            ..
        })
    ));
    assert_eq!(c.state(), State::Failed);
    s.with_device(|m, _| m.vanish());
    assert_eq!(s.run(c.stop(&s)), Err(Error::Gone));
}
