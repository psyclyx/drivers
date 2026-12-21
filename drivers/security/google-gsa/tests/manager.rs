//! Standard firmware load and matching trusted service, including late replies.
use core::num::NonZeroU8;
use google_gsa::{
    Config, Controller, Image,
    manager::{Channel, Command, Error, Fault, Invalid, Phase, Reply, Request, Status, Wait},
};
use google_gsa_model::{
    Gsa, ModelConfig,
    manager::{Endpoint, Fault as Injection},
};
use gsa::{Loader, Manager};
use hw::{Bound, Kind, NopHal, exec::step, time::ms};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};

type Mailbox = Controller<SimMmio<Gsa>, SimDma<Gsa>>;
const FAST: Bound = Bound::new(ms(3), ms(1));
const DSP: Image = Image::Dsp;
const TPU: Image = Image::Tpu;
fn world() -> (Sim<Gsa>, Mailbox) {
    let cfg = ModelConfig {
        dsp_images: NonZeroU8::new(4).unwrap(),
    };
    let g = Gsa::new(cfg);
    assert_eq!(g.config(), cfg);
    let s = Sim::new(g, DMA_BASE);
    let mut c = Controller::new(s.mmio(), s.alloc(4096, 4096), Config { reply: FAST }).unwrap();
    c.start(&s).unwrap();
    s.run(c.acquire(&s)).unwrap();
    (s, c)
}
fn channel(s: &Sim<Gsa>, image: Image) -> Channel<Endpoint<'_>> {
    Channel::new(Endpoint::new(s, image), image, FAST).unwrap()
}
fn cycle(s: &Sim<Gsa>, client: &mut impl Manager) {
    assert_eq!(s.run(client.command(s, Command::Get)), Ok(Status::Loaded));
    for (cmd, expect) in [
        (Command::Start, Status::Running),
        (Command::Suspend, Status::Suspended),
        (Command::Resume, Status::Running),
        (Command::Shutdown, Status::Loaded),
    ] {
        assert_eq!(s.run(client.command(s, cmd)), Ok(expect));
    }
    s.run(client.unload(s)).unwrap();
    assert_eq!(s.run(client.command(s, Command::Get)), Ok(Status::Inactive));
}
#[test]
fn dsp_set_and_single_tpu_firmware_are_isolated() {
    let (s, mut mailbox) = world();
    let mut dsp = channel(&s, DSP);
    let mut tpu = channel(&s, TPU);
    assert_eq!(Manager::image(&dsp), DSP);
    assert_eq!(Manager::image(&tpu), TPU);
    assert_eq!(s.run(dsp.command(&s, Command::Get)), Ok(Status::Inactive));
    let bodies = [0x1_2345_6000, 0x2_3456_7000, 0x3_4567_8000, 0x4_5678_9000];
    s.run(Loader::load(&mut mailbox, &s, TPU, &[5; 4096], 0x5678_9000))
        .unwrap();
    for (i, &body) in bodies.iter().enumerate() {
        let header = [i as u8; 4096];
        s.run(Loader::load(&mut mailbox, &s, DSP, &header, body))
            .unwrap();
        s.with_device(|d, _| {
            assert_eq!(d.header, header);
            assert_eq!(d.services.bodies(DSP), &bodies[..=i]);
            assert_eq!(d.services.bodies(TPU), [0x5678_9000]);
        });
        let expected = if i == 3 {
            Status::Loaded
        } else {
            Status::Loading
        };
        assert_eq!(s.run(dsp.command(&s, Command::Get)), Ok(expected));
        if i != 3 {
            assert_eq!(
                s.run(dsp.command(&s, Command::Start)),
                Err(Fault::Status(7).into())
            );
        }
    }
    cycle(&s, &mut dsp);
    assert_eq!(s.with_device(|g, _| g.services.state(TPU)), 1);
    cycle(&s, &mut tpu);
    s.with_device(|g, _| {
        assert_eq!(g.services.bodies(TPU), &[] as &[u64]);
        assert_eq!(g.services.bodies(DSP), &[] as &[u64]);
        assert_eq!(g.log[1].0, 50);
        assert!(g.log[2..].iter().all(|(cmd, _)| *cmd == 240));
    });
    s.run(mailbox.release(&s)).unwrap();
    mailbox.stop(&s).unwrap();
}
#[test]
fn always_on_service_supports_separate_reset() {
    let (s, mut c) = world();
    s.run(c.load(&s, Image::Aoc, &[0; 4096], 0x4400_0000))
        .unwrap();
    let mut aoc = channel(&s, Image::Aoc);
    assert_eq!(
        s.run(aoc.command(&s, Command::Suspend)),
        Err(Invalid::Command.into())
    );
    assert_eq!(
        s.run(aoc.command(&s, Command::ReleaseReset)),
        Ok(Status::Running)
    );
    assert_eq!(s.run(aoc.command(&s, Command::Reset)), Ok(Status::Loaded));
    s.run(aoc.unload(&s)).unwrap();
    s.with_device(|g, _| {
        assert_eq!(g.services.log.len(), 3);
        assert_eq!(g.services.log[0].1, [1, 0, 0, 0, 5, 0, 0, 0]);
        assert_eq!(g.services.log[1].1, [1, 0, 0, 0, 6, 0, 0, 0]);
        assert_eq!(g.services.log[2].1, [2, 0, 0, 0]);
    });
    s.run(c.release(&s)).unwrap();
    c.stop(&s).unwrap();
}
#[test]
fn failed_partial_set_keeps_prior_images_until_unload() {
    let (s, mut c) = world();
    let mut dsp = channel(&s, DSP);
    let body = 0x2000_0000;
    s.run(c.load(&s, DSP, &[0; 4096], body)).unwrap();
    s.with_device(|g, _| g.inject(google_gsa_model::Fault::Reject(42)));
    assert_eq!(
        s.run(c.load(&s, DSP, &[1; 4096], body + 4096)),
        Err(google_gsa::Fault::Remote(42).into())
    );
    assert_eq!(s.run(dsp.command(&s, Command::Get)), Ok(Status::Loading));
    s.with_device(|g, _| {
        assert_eq!(g.services.bodies(DSP), [body]);
        g.services.inject(DSP, Injection::Reject(0xdead_beef));
    });
    assert_eq!(
        s.run(dsp.unload(&s)),
        Err(Fault::Status(0xdead_beef).into())
    );
    assert_eq!(dsp.phase(), Phase::Ready);
    s.with_device(|g, _| assert_eq!(g.services.bodies(DSP), [body]));
    s.run(dsp.unload(&s)).unwrap();
    assert_eq!(s.run(dsp.command(&s, Command::Get)), Ok(Status::Inactive));
}
#[test]
fn interrupted_mailbox_loader_only_recovers_a_matching_image() {
    let (s, mut c) = world();
    s.with_device(|g, _| g.inject(google_gsa_model::Fault::Stall));
    let outcome = s.run(Loader::load(&mut c, &s, TPU, &[0; 4096], 0x1234_5000));
    assert!(matches!(outcome, Err(google_gsa::Error::Timeout { .. })));
    assert!(c.loading(TPU));
    assert!(!c.loading(DSP));
    assert_eq!(
        s.run(c.finish_load(&s, DSP)),
        Err(google_gsa::Invalid::State.into())
    );
    assert!(c.loading(TPU));
    s.with_device(|g, _| g.complete());
    s.run(c.finish_load(&s, TPU)).unwrap();
    assert!(!c.loading(TPU));
    assert_eq!(s.with_device(|g, _| g.log.len()), 2);
    cycle(&s, &mut channel(&s, TPU));
}
#[test]
fn send_deadline_and_unsent_cancellation() {
    let (s, _mailbox) = world();
    let mut c = channel(&s, DSP);
    s.with_device(|g, _| g.services.busy(DSP, 10));
    assert!(matches!(
        s.run(c.command(&s, Command::Get)),
        Err(Error::Timeout {
            waiting_for: Wait::Send,
            ..
        })
    ));
    assert_eq!(Manager::phase(&c), Phase::Queued);
    assert_eq!(Manager::pending(&c), Some(Request::State(Command::Get)));
    assert_eq!(c.cancel_unsent(&s), Ok(Request::State(Command::Get)));
    s.with_device(|g, _| {
        assert_eq!(g.services.log.len(), 0);
        g.services.busy(DSP, 1);
    });
    c.begin(&s, Request::State(Command::Get)).unwrap();
    assert_eq!(c.try_send(&s), Ok(false));
    assert_eq!(c.try_send(&s), Ok(true));
    assert_eq!(c.try_recv(&s), Ok(Some(Reply::State(Status::Inactive))));
    assert_eq!(c.phase(), Phase::Ready);
}
#[test]
fn cancellation_after_send_and_late_response_never_replay() {
    let (s, mut loader) = world();
    s.run(loader.load(&s, TPU, &[0; 4096], 0x4000_0000))
        .unwrap();
    let mut c = channel(&s, TPU);
    s.with_device(|g, _| g.services.inject(TPU, Injection::Delay(6)));
    {
        let mut f = core::pin::pin!(c.command(&s, Command::Start));
        assert!(step(f.as_mut()).is_pending());
    }
    assert_eq!(c.phase(), Phase::Waiting);
    assert!(matches!(
        s.run(c.finish(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Reply,
            ..
        })
    ));
    assert_eq!(c.pending(), Some(Request::State(Command::Start)));
    assert_eq!(
        s.run(c.command(&s, Command::Start)),
        Err(Invalid::State.into())
    );
    assert_eq!(
        s.run(Manager::finish(&mut c, &s)),
        Ok(Reply::State(Status::Running))
    );
    s.with_device(|g, _| assert_eq!(g.services.log.len(), 1));
    assert_eq!(s.run(c.command(&s, Command::Shutdown)), Ok(Status::Loaded));
    s.run(c.unload(&s)).unwrap();
}
#[test]
fn malformed_response_rebind_reconciles_state() {
    for injection in [Injection::Tag, Injection::Short, Injection::State(4)] {
        let (s, mut loader) = world();
        s.run(loader.load(&s, TPU, &[0; 4096], 0x4000_0000))
            .unwrap();
        let mut c = channel(&s, TPU);
        s.with_device(|g, _| g.services.inject(TPU, injection));
        assert_eq!(
            s.run(c.command(&s, Command::Start)),
            Err(Fault::Reply.into())
        );
        assert_eq!(c.phase(), Phase::Failed);
        assert_eq!(s.run(c.finish(&s)), Err(Invalid::State.into()));
        assert_eq!(s.run(c.unload(&s)), Err(Invalid::State.into()));
        drop(c.into_port());
        let mut fresh = channel(&s, TPU);
        assert_eq!(s.run(fresh.command(&s, Command::Get)), Ok(Status::Running));
        assert_eq!(
            s.run(fresh.command(&s, Command::Shutdown)),
            Ok(Status::Loaded)
        );
        s.run(fresh.unload(&s)).unwrap();
    }
}
#[test]
fn transport_and_removal_errors_poison_the_connection() {
    for kind in [Kind::Gone, Kind::Device, Kind::Unsupported] {
        let (s, _mailbox) = world();
        let mut c = channel(&s, DSP);
        s.with_device(|g, _| g.services.inject(DSP, Injection::Transport(kind)));
        let e = if kind == Kind::Gone {
            Error::Gone
        } else {
            Fault::Transport(kind).into()
        };
        assert_eq!(s.run(c.command(&s, Command::Get)), Err(e));
        assert_eq!(c.phase(), Phase::Failed);
    }
    let (s, _mailbox) = world();
    let mut c = channel(&s, DSP);
    c.begin(&s, Request::State(Command::Get)).unwrap();
    assert!(c.try_send(&s).unwrap());
    s.with_device(|g, _| g.vanish());
    assert_eq!(c.try_recv(&s), Err(Error::Gone));
    assert_eq!(c.phase(), Phase::Failed);
}
#[test]
fn transport_futures() {
    fn measure(f: impl Future + Send) -> usize {
        hw::testing::assert_send(&f);
        let bytes = core::mem::size_of_val(&f);
        drop(f);
        bytes
    }
    let h = NopHal::new();
    let mut c = Channel::new(ipc_model::Queue::new(2, 12), TPU, FAST).unwrap();
    let sizes = [
        measure(c.command(&h, Command::Start)),
        measure(c.unload(&h)),
        measure(c.finish(&h)),
    ];
    eprintln!("GSA manager futures {sizes:?}");
    assert!(sizes.iter().all(|&v| v < 2048));
}
