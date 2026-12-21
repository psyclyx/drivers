//! Image placement, cancellation, negotiation and crash recovery.
mod common;
use common::*;
use core::task::{Context, Poll, Waker};
use cpif::{Command, Interrupt, Mode};
use exynos_cpif::{
    Capabilities, Error, Event, Fault, Invalid, Signal, Source, State, Wait,
    boot::{self, Image, Rom},
};
use exynos_cpif_model::{Error as ModelError, Fault as Inject};
use hw::{Bound, DmaBuffer, Instant, time::ms};

#[test]
fn single_image_high_address_and_delayed_ack() {
    let (s, mut c) = standard();
    c.prepare(&s, Mode::Boot, 2).unwrap();
    let r = c.begin_image(Image::Single, 9).unwrap();
    assert_eq!(r.offset, 65536);
    assert_eq!(c.append_image(&[7; 4]), Ok(4));
    assert_eq!(c.append_image(&[9; 6]), Err(Invalid::Length(6).into()));
    assert_eq!(c.offer(&s), Err(Invalid::Length(4).into()));
    assert_eq!(c.start(&s), Err(Invalid::State.into()));
    assert_eq!(c.append_image(&[6; 5]), Ok(9));
    c.offer(&s).unwrap();
    assert_eq!(c.state(), State::Offered);
    assert_eq!(c.append_image(&[0]), Err(Invalid::State.into()));
    assert_eq!(s.run(c.finish_image(&s)), Err(Invalid::State.into()));
    let ticket = c.publish(&s).unwrap().unwrap();
    assert_eq!(ticket.signal(), Signal::Message);
    assert_eq!(ticket.message(), None);
    assert!(ticket.image());
    s.with_device(|m, cx| {
        m.inject(Inject::Asleep);
        assert_eq!(m.boot(cx, Image::Single), Err(ModelError::Asleep));
        m.boot(cx, Image::Single).unwrap();
        assert_eq!(m.images, [vec![7, 7, 7, 7, 6, 6, 6, 6, 6]]);
    });
    assert_eq!(c.publish(&s), Ok(Some(ticket)));
    c.notified(&s, ticket).unwrap();
    assert_eq!(c.notified(&s, ticket), Err(Invalid::Stale.into()));
    assert_eq!(c.progress(&s).unwrap().stage, 0);
    let p = s.run_within(ms(100), c.finish_image(&s)).unwrap().unwrap();
    assert_eq!(p.stage, 0xffff);
    assert_eq!(p.size, 9);
    assert_eq!(p.received, 1);
    assert_eq!(s.now().since(Instant::ZERO), ms(60));
    assert_eq!(c.state(), State::Relink);
    c.start(&s).unwrap();
    handshake(&s, &mut c);
    c.stop(&s);
    let mem = c.into_buffers();
    assert_eq!(mem.ipc.bus_addr(), BASE);
    assert_eq!(mem.msi.unwrap().bus_addr(), MSI);
    assert_eq!(mem.gnss.unwrap().len(), 1024);
}
#[test]
fn split_loader_quiet_time_and_readback() {
    let (s, mut c) = world(config(), ms(0));
    c.prepare(&s, Mode::Boot, 0).unwrap();
    assert!(c.begin_image(Image::Bootloader, 8).is_err());
    image(&s, &mut c, Image::First, &[8; 7]);
    assert_eq!(s.run(c.finish_image(&s)).unwrap().stage, 0x3fff);
    assert_eq!(s.now().since(Instant::ZERO), ms(30));
    assert_eq!(c.state(), State::First);
    assert!(c.start(&s).is_err());
    assert!(c.begin_image(Image::Single, 8).is_err());
    image(&s, &mut c, Image::Bootloader, &[3; 18]);
    assert_eq!(s.run(c.finish_image(&s)).unwrap().stage, 0xffff);
    assert_eq!(c.progress(&s).unwrap().stage, 0);
    assert_eq!(s.now().since(Instant::ZERO), ms(60));
    s.with_device(|m, _| assert_eq!(m.images, [vec![8; 7], vec![3; 18]]));
    c.start(&s).unwrap();
    handshake(&s, &mut c);
}
#[test]
fn interrupted_rom_settle_and_init_end_keep_deadline() {
    let mut cfg = config();
    cfg.rom = Some(Rom::S5300);
    let (s, mut c) = world(cfg, ms(0));
    c.prepare(&s, Mode::Boot, 0).unwrap();
    assert_eq!(c.begin_image(Image::First, 3), Err(Invalid::Missing.into()));
    image(&s, &mut c, Image::Single, &[1; 3]);
    {
        let mut wait = core::pin::pin!(c.finish_image(&s));
        assert_eq!(
            wait.as_mut().poll(&mut Context::from_waker(Waker::noop())),
            Poll::Pending
        );
    }
    s.advance(ms(14));
    assert_eq!(s.run(c.finish_image(&s)).unwrap().stage, 0x3fff);
    assert_eq!(s.now().since(Instant::ZERO), ms(20));
    c.start(&s).unwrap();
    command(&s, Command::InitStart);
    assert_eq!(msg(&s, &mut c), Event::Init);
    c.ack_init(&s).unwrap();
    assert_eq!(bell(&s, &mut c).signal(), Signal::Message);
    assert!(matches!(msg(&s, &mut c), Event::Phone(_)));
    c.activate(&s).unwrap();
    c.announce(&s).unwrap();
    assert_eq!(bell(&s, &mut c).signal(), Signal::Message);
    assert_eq!(c.state(), State::Holding);
    assert_eq!(c.send(&s, 245, b"blocked"), Err(Invalid::State.into()));
    {
        let mut wait = core::pin::pin!(c.wait_online(&s));
        assert_eq!(
            wait.as_mut().poll(&mut Context::from_waker(Waker::noop())),
            Poll::Pending
        );
    }
    s.advance(ms(45));
    s.run(c.wait_online(&s)).unwrap();
    assert_eq!(s.now().since(Instant::ZERO), ms(170));
}
#[test]
fn timeout_is_bounded_even_after_cancellation() {
    let mut cfg = config();
    cfg.timeouts.image = Bound::new(ms(32), ms(7));
    let (s, mut c) = world(cfg, ms(0));
    c.prepare(&s, Mode::Boot, 0).unwrap();
    s.with_device(|m, _| m.inject(Inject::Stage(0x411)));
    image(&s, &mut c, Image::Single, &[2; 20]);
    {
        let mut wait = core::pin::pin!(c.finish_image(&s));
        assert_eq!(
            wait.as_mut().poll(&mut Context::from_waker(Waker::noop())),
            Poll::Pending
        );
    }
    s.advance(ms(19));
    let e = s
        .run_within(ms(20), c.finish_image(&s))
        .unwrap()
        .unwrap_err();
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: Wait::Image,
            ..
        }
    ));
    assert_eq!(s.now().since(Instant::ZERO), ms(32));
    assert_eq!(c.progress(&s).unwrap().stage, 0x411);
    s.with_bus(|b| b.write_u32_le(MSI.offset(boot::STAGE as u64), u32::MAX));
    assert_eq!(s.run(c.finish_image(&s)), Err(Error::Gone));
}
#[test]
fn explicit_quiescence_clears_a_failed_boot() {
    let (s, mut c) = standard();
    c.prepare(&s, Mode::Boot, 0).unwrap();
    s.with_device(|m, _| m.inject(Inject::Stall));
    image(&s, &mut c, Image::Single, &[3]);
    assert!(s.run_within(ms(4100), c.finish_image(&s)).unwrap().is_err());
    assert_eq!(c.state(), State::Downloading);
    c.stop(&s);
    c.prepare(&s, Mode::Dump, 0).unwrap();
    image(&s, &mut c, Image::Single, &[4]);
    s.run(c.finish_image(&s)).unwrap();
    c.start(&s).unwrap();
    assert_eq!(c.state(), State::Dump);
}
#[test]
fn host_worker_services_ready_handshake_and_times_out() {
    let mut cfg = config();
    cfg.timeouts.init = Bound::new(ms(20), ms(3));
    cfg.caps = [Capabilities::EXTENDED.0, 8];
    let (s, mut c) = world(cfg, ms(0));
    c.prepare(&s, Mode::Boot, 0).unwrap();
    c.start(&s).unwrap();
    assert!(matches!(
        s.run(c.wait_ready(&s, |_| Ok(()))),
        Err(Error::Timeout {
            waiting_for: Wait::Init,
            ..
        })
    ));
    assert_eq!(s.now().since(Instant::ZERO), ms(20));
    command(&s, Command::InitStart);
    s.run(c.wait_ready(&s, |link| {
        match msg(&s, link) {
            Event::Init => {
                link.ack_init(&s)?;
                assert_eq!(bell(&s, link).signal(), Signal::Message);
            }
            Event::Phone(caps) => {
                assert_eq!(caps, cfg.caps);
                link.activate(&s)?;
            }
            e => panic!("unexpected {e:?}"),
        }
        Ok(())
    }))
    .unwrap();
    assert_eq!(c.peer_caps(), cfg.caps);
    assert_eq!(c.state(), State::Ready);
    assert_eq!(s.now().since(Instant::ZERO), ms(23));
}
#[test]
fn negotiated_caps_and_status_are_checked() {
    for (requested, missing, part) in [([3, 0], 2, 0), ([0, 11], 10, 1)] {
        let mut cfg = config();
        cfg.caps = requested;
        let (s, mut c) = world(cfg, ms(0));
        c.prepare(&s, Mode::Boot, 0).unwrap();
        c.start(&s).unwrap();
        command(&s, Command::InitStart);
        msg(&s, &mut c);
        c.ack_init(&s).unwrap();
        s.with_device(|m, _| m.inject(Inject::Capabilities([1, 1])));
        assert_eq!(bell(&s, &mut c).signal(), Signal::Message);
        assert_eq!(
            irq(&s, &mut c, Source::Message),
            Err(Fault::Capability(part, missing).into())
        );
        assert_eq!(c.state(), State::Failed);
        assert!(c.send(&s, 245, b"a").is_err());
    }
}
#[test]
fn duplicate_phone_start_and_fault_reporting() {
    let (s, mut c) = up();
    for i in 1..=9 {
        command(&s, Command::PhoneStart);
        let ack = if i <= 4 {
            Command::InitEnd
        } else {
            Command::try_from(i - 4).unwrap()
        };
        assert_eq!(msg(&s, &mut c), Event::Again(Some(ack)));
        assert_eq!(bell(&s, &mut c).message(), Some(Interrupt::Command(ack)));
        s.run(c.wait_online(&s)).unwrap();
    }
    command(&s, Command::PhoneStart);
    assert_eq!(
        irq(&s, &mut c, Source::Message),
        Err(Fault::Repeated.into())
    );
    assert_eq!(c.state(), State::Failed);
}
#[test]
fn crash_and_restart_reject_stale_work() {
    let (s, mut c) = up();
    let epoch = c.epoch();
    c.signal(Signal::Wake).unwrap();
    let ticket = c.publish(&s).unwrap().unwrap();
    command(&s, Command::CrashExit);
    let irq = c.take_irq(&s, Source::Message).unwrap();
    assert_eq!(c.on_irq(&s, irq), Ok(Event::Crash(Command::CrashExit)));
    assert!(!c.pending());
    assert_eq!(c.mode(), Mode::Crash);
    assert!(c.prepare(&s, Mode::Dump, 0).is_err());
    c.stop(&s);
    c.prepare(&s, Mode::Dump, 0).unwrap();
    c.start(&s).unwrap();
    assert_ne!(epoch, c.epoch());
    assert_eq!(c.on_irq(&s, irq), Err(Invalid::Stale.into()));
    assert_eq!(c.notified(&s, ticket), Err(Invalid::Stale.into()));
    command(&s, Command::CrashReset);
    assert_eq!(msg(&s, &mut c), Event::Crash(Command::CrashReset));
}
