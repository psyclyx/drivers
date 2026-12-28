//! Power, identification, NCI traffic and secure element rules.
mod common;
use common::*;
use hw::time::ms;
use i2c::ErrorKind;
use nci::{Packet, Tag, op};
use proptest::prelude::*;
use sn_nci::{
    Chip, Config, Controller, Error, Fault, Firmware, Invalid, Origin, State, Unsupported, Wait,
};
use sn_nci_model::{Fault as Inject, Image, ModelConfig, Pad};

#[test]
fn identifies_every_family() {
    for (cfg, line, chip) in [
        (ModelConfig::SN110, true, Chip::Sn1xx),
        (ModelConfig::SN220, false, Chip::Sn220),
        (ModelConfig::SN300, false, Chip::Sn300),
    ] {
        let mut w = World::new(cfg);
        let mut c = Controller::new(Config::new(pins(line)));
        w.go(async |io| c.power_on(io).await).unwrap();
        let id = w.go(async |io| c.identify(io).await).unwrap();
        assert_eq!((id.chip, id.firmware), (chip, Firmware::Nci));
        let v = id.version;
        assert_eq!([v.kind, v.rom, v.major, v.minor], cfg.version);
        assert_eq!(c.state(), State::Idle);
        let s = w.chip.state();
        assert_eq!((s.cycles, s.invalid), (2, 0));
        assert!(s.enabled() && !s.in_download());
    }
}
#[test]
fn broken_firmware_answers_in_download_mode() {
    for (image, expected) in [
        (Image::Loader, Firmware::Download),
        (Image::Torn, Firmware::Torn),
    ] {
        for (cfg, line) in [(ModelConfig::SN220, false), (ModelConfig::SN110, true)] {
            let mut w = World::new(ModelConfig { image, ..cfg });
            let mut c = Controller::new(Config::new(pins(line)));
            w.go(async |io| c.power_on(io).await).unwrap();
            let id = w.go(async |io| c.identify(io).await).unwrap();
            assert_eq!(id.firmware, expected);
            assert_eq!([id.version.rom, id.version.major], [1, cfg.version[2]]);
            assert!(!c.must_reset());
        }
    }
}
#[test]
fn missing_line_and_unknown_chips_are_refused() {
    let mut w = World::new(ModelConfig::SN110);
    let mut c = Controller::new(Config::new(pins(false)));
    w.go(async |io| c.power_on(io).await).unwrap();
    assert_eq!(
        w.go(async |io| c.identify(io).await),
        Err(Error::Unsupported(Unsupported::Download))
    );
    let mut w = World::new(ModelConfig {
        version: [1, 7, 9, 0],
        image: Image::Loader,
        ..ModelConfig::SN220
    });
    let mut c = Controller::new(Config::new(pins(false)));
    w.go(async |io| c.power_on(io).await).unwrap();
    assert_eq!(
        w.go(async |io| c.identify(io).await),
        Err(Error::Unsupported(Unsupported::Chip(7, 9)))
    );
    assert_eq!(c.state(), State::Idle);
}
#[test]
fn only_nci_two_starts() {
    let mut w = World::new(ModelConfig {
        nci: 0x10,
        ..ModelConfig::SN220
    });
    let mut c = Controller::new(Config::new(pins(false)));
    w.go(async |io| c.power_on(io).await).unwrap();
    assert_eq!(
        w.go(async |io| c.start(io).await),
        Err(Error::Unsupported(Unsupported::Version(0x10)))
    );
    assert_eq!(c.state(), State::Failed);
    w.go(async |io| c.reset(io).await).unwrap();
    assert_eq!(c.state(), State::Idle);
}
#[test]
fn enable_changes_settle_and_repeats_are_free() {
    let mut w = World::new(ModelConfig::SN220);
    let mut c = Controller::new(Config::new(pins(false)));
    let t = w.sim.now();
    w.go(async |io| c.power_on(io).await).unwrap();
    assert_eq!(w.sim.now().since(t), ms(10));
    w.go(async |io| c.power_on(io).await).unwrap();
    assert_eq!(w.sim.now().since(t), ms(10));
    w.go(async |io| c.reset(io).await).unwrap();
    assert_eq!(w.sim.now().since(t), ms(30));
}
#[test]
fn an_unsettled_enable_is_waited_for_again() {
    let mut w = World::new(ModelConfig::SN220);
    let mut c = Controller::new(Config::new(pins(false)));
    let mut io = sn_nci::Io {
        bus: &mut w.bus,
        gpio: &mut w.pads,
        hal: &w.sim,
        scratch: &mut w.scratch,
    };
    assert!(w.sim.run_within(ms(4), c.power_on(&mut io)).is_none());
    assert_eq!(c.state(), State::Switching);
    let t = w.sim.now();
    w.go(async |io| c.power_on(io).await).unwrap();
    assert_eq!(w.sim.now().since(t), ms(10));
}
#[test]
fn packets_flow_both_ways() {
    let (mut w, mut c) = started();
    assert_eq!(
        w.go(async |io| c.receive(io).await.map(|p| p.is_none())),
        Ok(true)
    );
    w.chip.state().queue(Tag::Notification(op::FIELD), &[1]);
    let mut seen = vec![];
    let reply = w
        .go(async |io| {
            c.command(io, op::DISCOVER_MAP, &[0], |p| seen.push(p.tag))
                .await
                .map(<[u8]>::to_vec)
        })
        .unwrap();
    assert_eq!(reply, [0]);
    assert_eq!(seen, [Tag::Notification(op::FIELD)]);
    let data = Packet {
        tag: Tag::Data(0),
        more: false,
        payload: &[1, 2, 3],
    };
    w.go(async |io| c.send(io, data).await).unwrap();
    assert_eq!(w.chip.state().data, [vec![1, 2, 3]]);
    w.chip.state().queue(Tag::Data(0), &[]);
    let empty = w.go(async |io| {
        let p = c.receive(io).await.unwrap().unwrap();
        (p.tag, p.payload.len())
    });
    assert_eq!(empty, (Tag::Data(0), 0));
    let back = Packet {
        tag: Tag::Response(3),
        ..data
    };
    assert_eq!(
        w.go(async |io| c.send(io, back).await),
        Err(Error::Invalid(Invalid::Packet))
    );
    assert_eq!(w.chip.state().invalid, 0);
}
#[test]
fn a_refusal_is_an_answer_and_silence_is_not() {
    let (mut w, mut c) = started();
    w.chip.inject(Inject::Reject(6));
    let cmd = |w: &mut World, c: &mut Controller<Pad>| {
        w.go(async |io| c.command(io, op::DISCOVER, &[0], |_| {}).await.map(|_| ()))
    };
    assert_eq!(cmd(&mut w, &mut c), Err(Error::Device(Fault::Status(6))));
    assert!(!c.must_reset());
    cmd(&mut w, &mut c).unwrap();
    w.chip.inject(Inject::Stall);
    assert!(matches!(
        cmd(&mut w, &mut c),
        Err(Error::Timeout {
            waiting_for: Wait::Response,
            ..
        })
    ));
    assert!(c.must_reset());
    assert_eq!(
        cmd(&mut w, &mut c),
        Err(Error::Invalid(Invalid::Interrupted))
    );
    w.go(async |io| c.reset(io).await).unwrap();
    w.go(async |io| c.start(io).await).unwrap();
    cmd(&mut w, &mut c).unwrap();
}
#[test]
fn standby_swallows_an_address() {
    let (mut w, mut c) = started();
    let data = Packet {
        tag: Tag::Data(0),
        more: false,
        payload: &[7],
    };
    w.chip.inject(Inject::Sleep(1));
    assert_eq!(
        w.go(async |io| c.send(io, data).await),
        Err(Error::Device(Fault::Bus(ErrorKind::NoAck)))
    );
    assert!(!c.must_reset());
    w.go(async |io| c.send(io, data).await).unwrap();
    // Commands wake the chip themselves, up to three attempts.
    w.chip.inject(Inject::Sleep(2));
    w.go(async |io| c.element_reset(io, Origin::Nfc, |_| {}).await)
        .unwrap();
    w.chip.inject(Inject::Sleep(3));
    assert_eq!(
        w.go(async |io| c.element_reset(io, Origin::Nfc, |_| {}).await),
        Err(Error::Device(Fault::Bus(ErrorKind::NoAck)))
    );
    assert!(!c.must_reset());
}
#[test]
fn a_spontaneous_reset_is_reported() {
    let (mut w, mut c) = started();
    w.chip
        .state()
        .queue(Tag::Notification(op::RESET), &[0, 0, 0x20, 4, 0]);
    assert_eq!(
        w.go(async |io| c.command(io, op::DISCOVER, &[0], |_| {}).await.map(|_| ())),
        Err(Error::Device(Fault::Reset))
    );
    w.go(async |io| c.start(io).await).unwrap();
}
#[test]
fn the_element_shares_the_enable_line() {
    let (mut w, mut c) = started();
    w.go(async |io| c.element_on(io).await).unwrap();
    for r in [
        w.go(async |io| c.reset(io).await),
        w.go(async |io| c.download(io).await),
        w.go(async |io| c.enter_secure(io).await),
    ] {
        assert_eq!(r, Err(Error::Invalid(Invalid::Element)));
    }
    w.go(async |io| c.power_off(io).await).unwrap();
    assert!(w.chip.state().enabled());
    // Still usable for a cold reset with NFC off.
    w.go(async |io| c.element_reset(io, Origin::Element, |_| {}).await)
        .unwrap();
    w.go(async |io| c.power_on(io).await).unwrap();
    w.go(async |io| c.element_off(io).await).unwrap();
    assert!(w.chip.state().enabled());
    w.go(async |io| c.power_off(io).await).unwrap();
    let s = w.chip.state();
    assert!(!s.enabled());
    assert_eq!((s.cycles, s.element_resets), (1, 1));
    drop(s);
    assert_eq!(
        w.go(async |io| c.element_reset(io, Origin::Element, |_| {}).await),
        Err(Error::Invalid(Invalid::State))
    );
}
#[test]
fn protection_belongs_to_its_origin() {
    let (mut w, mut c) = started();
    let protect = |w: &mut World, c: &mut Controller<Pad>, who, on| {
        w.go(async |io| c.element_protect(io, who, on, |_| {}).await)
    };
    // The record changes only on success.
    w.chip.inject(Inject::Reject(3));
    assert_eq!(
        protect(&mut w, &mut c, Origin::Nfc, true),
        Err(Error::Device(Fault::Status(3)))
    );
    assert_eq!(c.guard(), None);
    protect(&mut w, &mut c, Origin::Nfc, true).unwrap();
    let sent = w.chip.state().commands.len();
    protect(&mut w, &mut c, Origin::Nfc, true).unwrap();
    for who in [Origin::Element, Origin::Other] {
        for on in [false, true] {
            assert_eq!(
                protect(&mut w, &mut c, who, on),
                Err(Error::Invalid(Invalid::Protected))
            );
        }
        assert_eq!(
            w.go(async |io| c.element_reset(io, who, |_| {}).await),
            Err(Error::Invalid(Invalid::Protected))
        );
    }
    assert_eq!(w.chip.state().commands.len(), sent);
    assert!(w.chip.state().protected);
    protect(&mut w, &mut c, Origin::Nfc, false).unwrap();
    assert!(!w.chip.state().protected);
    assert_eq!(c.guard(), None);
}
#[test]
fn the_secure_zone_excludes_everything() {
    let (mut w, mut c) = started();
    assert_eq!(
        w.go(async |io| c.enter_secure(io).await),
        Err(Error::Invalid(Invalid::State))
    );
    w.go(async |io| c.power_off(io).await).unwrap();
    w.go(async |io| c.enter_secure(io).await).unwrap();
    let before = w.chip.state().cycles;
    for r in [
        w.go(async |io| c.power_on(io).await),
        w.go(async |io| c.power_off(io).await),
        w.go(async |io| c.reset(io).await),
        w.go(async |io| c.element_on(io).await),
        w.go(async |io| c.element_off(io).await),
        w.go(async |io| c.start(io).await.map(|_| ())),
        w.go(async |io| c.identify(io).await.map(|_| ())),
        w.go(async |io| c.element_reset(io, Origin::Nfc, |_| {}).await),
    ] {
        assert_eq!(r, Err(Error::Invalid(Invalid::Secure)));
    }
    assert_eq!(w.chip.state().cycles, before);
    c.leave_secure(&w.sim);
    w.go(async |io| c.power_on(io).await).unwrap();
    w.go(async |io| c.start(io).await).unwrap();
}
#[test]
fn raw_frames_only_in_download_mode() {
    let mut w = World::new(ModelConfig::SN110);
    let mut c = Controller::new(Config::new(pins(true)));
    w.go(async |io| c.power_on(io).await).unwrap();
    let state = Err(Error::Invalid(Invalid::State));
    assert_eq!(w.go(async |io| c.write_raw(io, &[1]).await), state);
    w.go(async |io| c.download(io).await).unwrap();
    assert!(w.chip.state().in_download());
    let packet = Err(Error::Invalid(Invalid::Packet));
    assert_eq!(w.go(async |io| c.write_raw(io, &[]).await), packet);
    let long = [0; 4101];
    assert_eq!(w.go(async |io| c.write_raw(io, &long).await), packet);
    w.go(async |io| c.write_raw(io, &long[..4100]).await)
        .unwrap();
    let mut out = [0xff; 8];
    w.go(async |io| c.read_raw(io, &mut out).await).unwrap();
    assert_eq!(out, [0, 4, 0, 0, 0, 0, 0, 0]);
    assert!(matches!(
        w.go(async |io| c.read_raw(io, &mut out).await),
        Err(Error::Timeout {
            waiting_for: Wait::Download,
            ..
        })
    ));
    assert_eq!(w.go(async |io| c.start(io).await.map(|_| ())), state);
    w.go(async |io| c.reset(io).await).unwrap();
    assert!(!w.chip.state().in_download());
    w.go(async |io| c.start(io).await).unwrap();
}
#[test]
fn removal_of_the_lines_is_reported() {
    let (mut w, mut c) = started();
    w.chip.vanish();
    assert_eq!(
        w.go(async |io| c.receive(io).await.map(|_| ())),
        Err(Error::Gone)
    );
    assert_eq!(w.go(async |io| c.power_off(io).await), Err(Error::Gone));
    let (mut w, mut c) = started();
    w.bus.vanish();
    assert_eq!(
        w.go(async |io| c.element_reset(io, Origin::Nfc, |_| {}).await),
        Err(Error::Gone)
    );
}

proptest! {
    /// Whatever the chip sends, the driver returns, and a reset recovers.
    #[test]
    fn arbitrary_input_is_contained(bytes in prop::collection::vec(any::<u8>(), 1..80)) {
        let (mut w, mut c) = started();
        w.chip.state().raw(&bytes);
        let _ = w.go(async |io| {
            c.command(io, op::DISCOVER, &[0], |_| {}).await.map(|_| ())
        });
        for _ in 0..40 {
            if !matches!(w.go(async |io| c.receive(io).await.map(|p| p.is_some())), Ok(true)) {
                break;
            }
        }
        w.go(async |io| c.reset(io).await).unwrap();
        w.go(async |io| c.start(io).await).unwrap();
        prop_assert_eq!(c.state(), State::Running);
    }
    /// The enable line is high exactly while someone holds it.
    #[test]
    fn enable_follows_both_users(ops in prop::collection::vec(0u8..5, 1..30)) {
        let mut w = World::new(ModelConfig::SN220);
        let mut c = Controller::new(Config::new(pins(false)));
        let (mut nfc, mut element) = (false, false);
        for op in ops {
            match op {
                0 => { w.go(async |io| c.power_on(io).await).unwrap(); nfc = true; }
                1 => { w.go(async |io| c.power_off(io).await).unwrap(); nfc = false; }
                2 => { w.go(async |io| c.element_on(io).await).unwrap(); element = true; }
                3 => { w.go(async |io| c.element_off(io).await).unwrap(); element = false; }
                _ => {
                    let r = w.go(async |io| c.reset(io).await);
                    prop_assert_eq!(r.is_ok(), nfc && !element);
                }
            }
            prop_assert_eq!(w.chip.state().enabled(), nfc || element);
            prop_assert_eq!(c.element_active(), element);
        }
    }
}
