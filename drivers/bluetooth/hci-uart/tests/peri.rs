//! The cores a WCN786x shares with UWB, from power-on to shutdown.
mod common;
use bt_hci::Transport;
use common::*;
use hci_uart::{
    Config, Controller, Error, Fault, Identity, Invalid, NoWake, Result, State, Unsupported, Wait,
    command_only,
    qca::{Chip, Image, Shared, Started},
    wire::{
        Decoder, Frame, Protocol,
        peri::{Event, Load, Request, Subsystem},
        qca::{Baud, Nvm, Patch},
    },
};
use hci_uart_model::{Fault as Inject, Model};
use hw::time::{ms, us};
use proptest::prelude::*;
use uart::{Flow, Line};

const LIMIT: core::time::Duration = ms(1000);
const EMPTY: Shared<'_> = Shared {
    baud: Baud::BOOT,
    files: None,
    security: None,
};

fn go<R>(s: &World, f: impl Future<Output = R>) -> R {
    s.run_within(LIMIT, f).expect("hung")
}
fn radio(loads: [u8; 2]) -> (World, Model) {
    let (s, _) = wcn(PEACH, 16);
    let mut cfg = profile(PEACH);
    (cfg.loads, cfg.board) = (loads, 0x12);
    (s, Model::new(cfg))
}
/// Opcode's low byte and request byte.
fn requests(u: &Model) -> Vec<(u8, u8)> {
    let all = u.serial.peer.requests.iter();
    all.map(|r| (r[0], r[3])).collect()
}

#[test]
fn the_whole_exchange_byte_by_byte() {
    for line in [BOOT, Line::new(115_200, Flow::Ready)] {
        let (s, mut u) = radio([0, 0]);
        let mut buffers = Buffers::new();
        let cfg = Config { line, ..fast() };
        let mut c = Controller::new(&mut buffers.rx, &mut buffers.tx, cfg).unwrap();
        let version = go(&s, c.probe_peripheral(&mut u, &s, PEACH)).unwrap();
        assert_eq!((version.product, version.soc), (0x1e, 0x4021_0200));
        assert_eq!((version.rom, version.suffix()), (0x200, 0x20));
        assert_eq!(c.identity(), Some(Identity::Peripheral(PEACH, version)));
        let (image, mut nvram, tme) = (patch(300, 3), nvm(), elf(486));
        let files = Shared {
            baud: speed(PEACH),
            files: Some(single(PEACH, &image, &mut nvram, true)),
            security: Some(Patch::parse(&tme).unwrap()),
        };
        let started = go(&s, c.load_peripheral(&mut u, &s, files)).unwrap();
        assert_eq!(started.board, Some(0x12));
        assert_eq!(started.label.unwrap().bytes(), b"PERI.2.0-1");
        assert_eq!(c.state(), State::Activated);
        let peer = &u.serial.peer;
        let segment = |core: u8, data: &[u8]| {
            let n = data.len() as u8;
            [&[0xf0, 0xff, n + 3, 6, core, n][..], data].concat()
        };
        let expected = [
            vec![0xf0, 0xff, 2, 5, 0],
            vec![0xf1, 0xff, 2, 2, 15],
            vec![0xf0, 0xff, 3, 8, 0, 0],
            segment(0, &image[..243]),
            segment(0, &image[243..]),
            vec![0xf0, 0xff, 1, 0x0a],
            segment(0, &nvram),
            vec![0xf0, 0xff, 2, 9, 0],
            vec![0xf1, 0xff, 1, 3],
            vec![0xf0, 0xff, 3, 8, 3, 0],
            vec![0xf0, 0xff, 2, 5, 3],
            segment(3, &tme[..243]),
            segment(3, &tme[243..]),
            vec![0xf1, 0xff, 3, 0, 1, 1],
        ];
        assert_eq!(peer.requests, expected);
        assert_eq!(peer.shared, [(0, image), (0, nvram), (3, tme)]);
        // One wake byte before the version, one before the security core.
        assert_eq!(peer.controls, [0xfd, 0xfd]);
        assert_eq!((peer.errors, peer.baud, peer.active), (0, 4_000_000, true));
        assert_eq!(peer.commands, Vec::<Vec<u8>>::new());
    }
}

fn load(loads: [u8; 2], own: [bool; 2], fault: Option<Inject>) -> (Result<Started>, Model) {
    let (s, mut u) = radio(loads);
    let mut buffers = Buffers::new();
    let mut c = buffers.controller();
    go(&s, c.probe_peripheral(&mut u, &s, PEACH)).unwrap();
    if let Some(f) = fault {
        u.inject(f);
    }
    let (image, mut nvram, tme) = (patch(300, 0), nvm(), elf(243));
    let files = single(PEACH, &image, &mut nvram, false);
    let shared = Shared {
        baud: speed(PEACH),
        files: own[0].then_some(files),
        security: own[1].then(|| Patch::parse(&tme).unwrap()),
    };
    let result = go(&s, c.load_peripheral(&mut u, &s, shared));
    let state = if result.is_ok() {
        State::Activated
    } else {
        State::Failed
    };
    assert_eq!(c.state(), state);
    (result, u)
}

#[test]
fn only_unpatched_cores_get_firmware() {
    let of = |code| match code {
        0 => Load::Unpatched,
        0x0b => Load::Busy,
        0x17 => Load::Patched,
        _ => Load::Absent,
    };
    for peripheral in [0, 0x0b, 0x17] {
        for security in [0, 0x0b, 0x17, 5, 6] {
            // Files for a core somebody else loaded are not missed.
            let own = [peripheral == 0, security == 0];
            let (result, u) = load([peripheral, security], own, None);
            let started = result.unwrap();
            assert_eq!(started.peripheral, of(peripheral));
            assert_eq!(started.security, of(security));
            assert_eq!(started.board.is_some(), own[0]);
            assert_eq!(started.label.is_some(), own[0]);
            let mut order = vec![(0xf0, 5), (0xf1, 2), (0xf0, 8)];
            if own[0] {
                let download = [6, 6, 0x0a, 6, 9].map(|code| (0xf0, code));
                order.extend(download);
                order.push((0xf1, 3));
            }
            order.push((0xf0, 8));
            if of(security) != Load::Absent {
                order.push((0xf0, 5));
            }
            if own[1] {
                order.push((0xf0, 6));
            }
            order.push((0xf1, 0));
            assert_eq!(requests(&u), order, "{peripheral:#x} {security:#x}");
            assert_eq!(u.serial.peer.errors, 0);
        }
    }
    for (own, core) in [
        ([false, true], Subsystem::Peripheral),
        ([true, false], Subsystem::Security),
    ] {
        let (result, _) = load([0, 0], own, None);
        assert_eq!(result, Err(Unsupported::Unpatched(core).into()));
    }
}

#[test]
fn every_refusal_and_silence_ends_the_setup() {
    let own = [true, true];
    // A bad speed status counts for nothing, as on the stock host. The
    // board ID falls back to the default file.
    for code in [5, 6, 8, 9, 0, 3] {
        let (result, _) = load([0, 0], own, Some(Inject::Refuse(code, 9)));
        assert_eq!(result, Err(Fault::Status(9).into()), "{code}");
    }
    let (result, _) = load([0, 0], own, Some(Inject::Refuse(0x0a, 9)));
    assert_eq!(result.unwrap().board, Some(0xffff));
    for (code, wait) in [
        (2, Wait::Speed),
        (5, Wait::Peripheral),
        (6, Wait::Peripheral),
        (8, Wait::Peripheral),
        (9, Wait::Peripheral),
        (0x0a, Wait::Peripheral),
        (3, Wait::Peripheral),
        (0, Wait::Activate),
    ] {
        let (result, _) = load([0, 0], own, Some(Inject::Ignore(code)));
        let Err(Error::Timeout { waiting_for, .. }) = result else {
            panic!("{code}: {result:?}");
        };
        assert_eq!(waiting_for, wait, "{code}");
    }
    // A firmware that does not start, loaded here or by UWB.
    for loads in [[0, 0], [0x0b, 0], [0x17, 0], [0x17, 0x0b]] {
        let (result, u) = load(loads, own, Some(Inject::Boot(4)));
        assert_eq!(result, Err(Fault::Status(4).into()), "{loads:?}");
        assert!(!u.serial.peer.active);
    }
}

#[test]
fn wake_bytes_go_both_ways() {
    // A deaf radio costs ten tries, then setup goes on.
    for (deaf, tries) in [(0, 1), (3, 4), (200, 10)] {
        let (s, mut u) = radio([0x17, 0x17]);
        let mut buffers = Buffers::new();
        let mut c = buffers.controller();
        u.inject(Inject::IgnoreWake(deaf));
        let begin = s.now();
        go(&s, c.probe_peripheral(&mut u, &s, PEACH)).unwrap();
        assert_eq!(u.serial.peer.controls, vec![0xfd; tries]);
        assert!(s.now().since(begin) >= ms(10) * (tries as u32 - 1));
    }
    // The radio's own is acknowledged during setup.
    let (result, u) = load([0, 0], [true, true], Some(Inject::Stir(0x0a)));
    result.unwrap();
    assert_eq!(u.serial.peer.controls, [0xfd, 0xfc, 0xfd]);
}

#[test]
fn stages_and_files_are_checked_first() {
    let (s, mut u) = radio([0, 0]);
    let mut buffers = Buffers::new();
    let mut c = buffers.controller();
    let state = Err(Error::Invalid(Invalid::State));
    assert_eq!(
        go(&s, c.probe_peripheral(&mut u, &s, Chip::Wcn7850)),
        Err(Invalid::Version.into())
    );
    // Bluetooth does not run yet.
    assert_eq!(go(&s, c.probe_wcn(&mut u, &s, PEACH)).map(|_| ()), state);
    let early = go(&s, c.load_peripheral(&mut u, &s, EMPTY));
    assert_eq!(early.map(|_| ()), state);
    assert_eq!(u.calls(), 0);
    go(&s, c.probe_peripheral(&mut u, &s, PEACH)).unwrap();
    assert_eq!(go(&s, c.probe_wcn(&mut u, &s, PEACH)).map(|_| ()), state);

    let calls = u.calls();
    let image = patch(64, 3);
    let (mut good, mut old) = (nvm(), nvm());
    let good = single(PEACH, &image, &mut good, false);
    let older = Nvm::prepare_wcn7850(&mut old, speed(PEACH), false).unwrap();
    for (baud, nvm, wrong) in [
        (Baud::BOOT, good.nvm, Invalid::Baud),
        (speed(PEACH), Some(older), Invalid::Version),
        (speed(PEACH), None, Invalid::Firmware),
    ] {
        let shared = Shared {
            baud,
            files: Some(hci_uart::qca::Files { nvm, ..good }),
            security: None,
        };
        let r = go(&s, c.load_peripheral(&mut u, &s, shared));
        assert_eq!(r, Err(wrong.into()));
    }
    assert_eq!((c.state(), u.calls()), (State::Identified, calls));

    // Interrupted in the middle.
    let shared = Shared {
        baud: speed(PEACH),
        files: Some(good),
        security: None,
    };
    let cut = s.run_within(ms(5), c.load_peripheral(&mut u, &s, shared));
    assert_eq!((cut, c.state()), (None, State::Loading));
    c.after_reset(&s);
    u.serial.peer.power_cycle();
    go(&s, c.probe_peripheral(&mut u, &s, PEACH)).unwrap();
    // The power-on speed needs no request.
    let mut cfg = profile(PEACH);
    cfg.loads = [0x17, 5];
    let mut u = Model::new(cfg);
    c.after_reset(&s);
    go(&s, c.probe_peripheral(&mut u, &s, PEACH)).unwrap();
    go(&s, c.load_peripheral(&mut u, &s, EMPTY)).unwrap();
    assert_eq!(requests(&u), [(0xf0, 5), (0xf0, 8), (0xf0, 8), (0xf1, 0)]);
    let version = go(&s, c.probe_wcn(&mut u, &s, PEACH)).unwrap();
    assert_eq!(version.soc, 0x4021_0200);
}

/// From power-on over an open port to the last sleep byte.
async fn session(c: &mut Controller<'_>, u: &mut Model, s: &World) -> Result<()> {
    identify(c, u, s, PEACH).await?;
    let (image, mut nvram) = (patch(300, 3), nvm());
    let files = Image::Files(single(PEACH, &image, &mut nvram, true));
    c.load_wcn(u, s, files, None).await?;
    let mut port = c.port(u, s, command_only, NoWake);
    port.open(s).await.map_err(|_| Error::Gone)?;
    port.shutdown(s).await
}

#[test]
fn bluetooth_stops_and_starts_beside_uwb() {
    let (s, mut u) = radio([0, 0]);
    let mut buffers = Buffers::new();
    let mut c = Controller::new(&mut buffers.rx, &mut buffers.tx, {
        let mut cfg = Config::wcn786x(BOOT);
        cfg.timeouts.rouse = us(500);
        cfg
    })
    .unwrap();
    for round in 0..3 {
        let first = u.serial.peer.requests.len();
        let begin = u.serial.peer.controls.len();
        go(&s, session(&mut c, &mut u, &s)).unwrap();
        let peer = &u.serial.peer;
        // The cores keep their firmware as long as UWB keeps the power.
        let sent = &requests(&u)[first..];
        assert_eq!(sent.contains(&(0xf0, 6)), round == 0);
        let last = [&[0xf1, 0xff, 3, 0, 1, 0][..], &[0xf1, 0xff, 2, 2, 0]];
        assert!(peer.requests.ends_with(&last.map(<[u8]>::to_vec)));
        assert_eq!(peer.commands[peer.commands.len() - 2], [3, 0x0c, 0]);
        assert_eq!(peer.commands.last().unwrap(), &[8, 0xfc, 0]);
        // Setup wakes twice, the commands once, and sleep ends it.
        assert_eq!(peer.controls[begin..], [0xfd, 0xfd, 0xfd, 0xfe]);
        assert_eq!((peer.active, peer.shutdown), (false, true));
        assert_eq!((peer.errors, peer.baud), (0, 115_200));
        assert_eq!(u.serial.changes.last(), Some(&BOOT));
        assert_eq!(c.state(), State::Loading);
        c.after_reset(&s);
    }
}

#[test]
fn a_failed_stop_is_reported() {
    for (fault, status) in [
        (Inject::Refuse(0, 7), Some(7)),
        (Inject::Ignore(0), None),
        (Inject::Ignore(2), None),
    ] {
        let (s, mut u) = radio([0x17, 0x17]);
        let mut buffers = Buffers::new();
        let mut c = buffers.controller();
        go(&s, identify(&mut c, &mut u, &s, PEACH)).unwrap();
        let mut raw = nvm();
        let image = patch(64, 3);
        let files = Image::Files(single(PEACH, &image, &mut raw, true));
        go(&s, c.load_wcn(&mut u, &s, files, None)).unwrap();
        go(&s, c.port(&mut u, &s, command_only, NoWake).open(&s)).unwrap();
        u.inject(fault);
        let mut port = c.port(&mut u, &s, command_only, NoWake);
        let r = go(&s, port.shutdown(&s));
        match status {
            Some(code) => assert_eq!(r, Err(Fault::Status(code).into())),
            None => assert!(matches!(r, Err(Error::Timeout { .. }))),
        }
    }
}

#[test]
fn removal_at_every_access() {
    let run = |limit| {
        let (s, mut u) = radio([0, 0]);
        u.vanish_after(limit);
        let mut buffers = Buffers::new();
        let mut c = buffers.controller();
        (go(&s, session(&mut c, &mut u, &s)), u.calls())
    };
    let (whole, calls) = run(u64::MAX);
    whole.unwrap();
    println!("{calls} accesses");
    assert!(calls > 200);
    for k in 0..calls {
        assert_eq!(run(k).0, Err(Error::Gone), "k={k}");
    }
    run(calls).0.unwrap();
}

#[test]
fn events_need_their_protocol() {
    let event = [0x34, 0, 0xff, 4, 0xf0, 2, 1, 1];
    let mut buf = [0; 257];
    let mut rx = Decoder::new(&mut buf, Protocol::Qca).unwrap();
    assert_eq!(rx.feed(&event).1, Err(Fault::Indicator(0x34).into()));
    rx.reset(Protocol::Peripheral);
    let (n, frame) = rx.feed(&event);
    assert_eq!((n, frame), (8, Ok(Some(Frame::Peripheral(7)))));
    let packet = rx.peripheral(Frame::Peripheral(7)).unwrap();
    assert_eq!(
        Event::parse(packet),
        Some(Event::Activated {
            subsystem: 1,
            on: true
        })
    );
    // The longest one is dropped whole.
    let long = [&[0x34, 0, 0xff, 255][..], &[0xfd; 255]].concat();
    assert_eq!(rx.feed(&long).1, Err(Fault::Length(258).into()));
    assert_eq!(rx.feed(&long[4..]), (255, Ok(None)));
    assert!(rx.idle());
    assert_eq!(
        rx.feed(&[0x34, 0, 0xff, 0]).1,
        Ok(Some(Frame::Peripheral(3)))
    );
}

proptest! {
    #[test]
    fn events_never_panic(packet in proptest::collection::vec(any::<u8>(), 0..32)) {
        if let Some(Event::Complete { data, .. }) = Event::parse(&packet) {
            prop_assert_eq!(data.len() + 10, packet.len());
        }
    }
    #[test]
    fn segments_fit_the_command_slot(data in proptest::collection::vec(any::<u8>(), 0..300)) {
        let mut out = [0; Request::MAX];
        let n = Request::Segment(Subsystem::Security, &data).encode(&mut out);
        prop_assert_eq!(n, (data.len() <= 243).then_some(8 + data.len()));
        if let Some(n) = n {
            prop_assert_eq!(&out[8..n], &data[..]);
            prop_assert_eq!(usize::from(out[4]), n - 5);
        }
    }
}
