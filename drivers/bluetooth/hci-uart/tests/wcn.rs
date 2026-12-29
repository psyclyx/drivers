//! Bluetooth setup of WCN7850 as in mainline and of WCN786x as in the
//! stock library, once its peripheral core runs.
mod common;
use bt_hci::{Opcode, Quirks, Transport};
use common::*;
use hci_uart::{
    Config, Controller, Error, Fault, Identity, Invalid, NoWake, State, Unsupported, Wait,
    command_only,
    qca::{Board, Carried, Chip, Files, Firmware, Image, Versions, WCN786X},
    wire::qca::{Baud, Nvm, Patch, Version},
};
use hci_uart_model::{Fault as Inject, Model, Profile};
use hw::time::ms;
use proptest::prelude::*;
use uart::{Flow, Line};

const TWO_WIRE: Line = Line::new(115_200, Flow::Ready);
const LIMIT: core::time::Duration = ms(500);

/// Opcode and, for EDL, the request.
fn trace(u: &Model) -> Vec<(u16, u8)> {
    let commands = u.serial.peer.commands.iter();
    commands
        .map(|c| {
            let op = u16::from_le_bytes([c[0], c[1]]);
            (op, if op == 0xfc00 { c[3] } else { 0 })
        })
        .collect()
}
fn controller(b: &mut Buffers, line: Line) -> Controller<'_> {
    let cfg = Config { line, ..fast() };
    Controller::new(&mut b.rx, &mut b.tx, cfg).unwrap()
}
fn go<R>(s: &World, f: impl Future<Output = R>) -> R {
    s.run_within(LIMIT, f).expect("hung")
}

#[test]
fn order_on_both_chips() {
    for chip in [Chip::Wcn7850, PEACH] {
        for line in [BOOT, TWO_WIRE] {
            let (s, mut u) = wcn(chip, 5);
            let mut buffers = Buffers::new();
            let mut c = controller(&mut buffers, line);
            let version = go(&s, identify(&mut c, &mut u, &s, chip)).unwrap();
            assert_eq!((version.rom, version.suffix()), (0x200, 0x20));
            let (image, mut nvram) = (patch(486, 3), nvm());
            let files = Image::Files(single(chip, &image, &mut nvram, true));
            let up = go(&s, c.load_wcn(&mut u, &s, files, Some(ADDRESS))).unwrap();
            let edl = |r| (0xfc00, r);
            let mut order = vec![
                edl(0x19),
                (0xfc48, 0),
                edl(0x1e),
                edl(0x1e),
                edl(0x23),
                edl(0x1e),
                (0xfc17, 0),
                (Opcode::RESET.0, 0),
                (0xfc14, 0),
                (Opcode::READ_BD_ADDR.0, 0),
            ];
            // Mainline reads the label after the reset, the stock library
            // right after the download.
            let old = chip == Chip::Wcn7850;
            order.insert(if old { 8 } else { 6 }, edl(0x20));
            assert_eq!(trace(&u), order);
            let high = speed(chip).rate();
            assert_eq!(up.board, Some(0));
            assert_eq!(up.label.unwrap().bytes(), b"MODEL.2.0-1");
            assert_eq!(format!("{:?}", up.label.unwrap()), "\"MODEL.2.0-1\"");
            assert_eq!(up.detected.address, Some(ADDRESS));
            assert_eq!(up.detected.line, Line::new(high, line.flow));
            assert_eq!(
                up.detected.quirks,
                Quirks::SIMULTANEOUS_DISCOVERY | Quirks::WIDEBAND_SPEECH_SUPPORTED
            );
            let patched = Version {
                patch: 7,
                ..version
            };
            assert_eq!(up.detected.identity, Identity::Wcn(chip, patched));
            let hold = |baud| Line::new(baud, Flow::Hold);
            let four = |from| [hold(from), hold(high), Line::new(high, Flow::RtsCts)];
            let mut lines = vec![line];
            // A WCN786x changes for its peripheral core, and Bluetooth is
            // told again.
            let from: &[u32] = if old { &[115_200] } else { &[115_200, high] };
            for &from in from {
                if line == BOOT {
                    lines.extend(four(from));
                } else {
                    lines.push(Line::new(high, Flow::Ready));
                }
            }
            assert_eq!(u.serial.changes, lines);
            // Speed in byte one of the HCI tag, unlike WCN3990. The sleep
            // bit has moved between the two.
            let (hci, sleep): ([u8; 4], [u8; 2]) = if old {
                ([0x82, 14, 0, 17], [0x31, 0x10])
            } else {
                ([2, 15, 0, 17], [0x30, 0x11])
            };
            assert!(nvram.windows(4).any(|w| w == hci));
            assert!(nvram.ends_with(&sleep));
            let peer = &u.serial.peer;
            assert_eq!(peer.images, [image, nvram]);
            assert_eq!((peer.errors, peer.logging), (0, false));
            assert_eq!(peer.pulses, []);
            assert!(c.ibs().unwrap().asleep());
            assert_eq!(c.state(), State::Ready);
        }
    }
}

#[test]
fn acknowledgements_follow_the_patch_mode() {
    for mode in 0..=3 {
        let (s, mut u) = wcn(Chip::Wcn7850, 16);
        let mut buffers = Buffers::new();
        let mut c = buffers.controller();
        go(&s, identify(&mut c, &mut u, &s, Chip::Wcn7850)).unwrap();
        let image = patch(900, mode);
        let (mut first, mut second) = (nvm(), nvm());
        let files = Image::Files(single(Chip::Wcn7850, &image, &mut first, false));
        go(&s, c.load_wcn(&mut u, &s, files, None)).unwrap();
        assert_eq!(u.serial.peer.images[0], image);
        c.after_reset(&s);
        u.serial.peer.power_cycle();
        go(&s, identify(&mut c, &mut u, &s, Chip::Wcn7850)).unwrap();
        u.inject(Inject::Reject(Opcode(0xfc00), 3));
        let files = Image::Files(single(Chip::Wcn7850, &image, &mut second, false));
        assert_eq!(
            go(&s, c.load_wcn(&mut u, &s, files, None)),
            Err(Error::Device(Fault::Status(3))),
            "mode {mode}"
        );
        assert_eq!(c.state(), State::Failed);
    }
}

fn boot(
    board: Board,
    reported: u16,
    default: bool,
    fault: Option<Inject>,
) -> (Result<u16, Error>, Option<u8>) {
    let (s, _) = wcn(PEACH, 16);
    let mut cfg = profile(PEACH);
    (cfg.soc, cfg.board) = (WCN786X[0], reported);
    let mut u = Model::new(cfg);
    let mut buffers = Buffers::new();
    let mut c = buffers.controller();
    go(&s, identify(&mut c, &mut u, &s, PEACH)).unwrap();
    // The sleep tag tells the files apart.
    let mut raw = [nvm(), nvm(), nvm()];
    for (i, n) in raw.iter_mut().enumerate() {
        *n.last_mut().unwrap() = 0x10 * (i as u8 + 1);
    }
    let [plain, one, two] = &mut raw;
    let (plain, one, two) = (
        prepared(PEACH, plain, false),
        prepared(PEACH, one, false),
        prepared(PEACH, two, false),
    );
    let image = patch(64, 3);
    // An entry for an unprogrammed ID is never used.
    let boards = [(0xffff, two), (0x12, one), (0x112, two)];
    let files = Files {
        patch: Patch::parse(&image).unwrap(),
        nvm: default.then_some(plain),
        boards: &boards,
        board,
    };
    if let Some(f) = fault {
        u.serial.peer.on_request(0x23, f);
    }
    let result = go(&s, c.load_wcn(&mut u, &s, Image::Files(files), None));
    let sent = u.serial.peer.images.get(1);
    (
        result.map(|r| r.board.unwrap()),
        sent.map(|n| *n.last().unwrap() >> 4),
    )
}

#[test]
fn the_board_selects_its_nvm() {
    let read = |id| boot(Board::Read, id, true, None);
    assert_eq!(read(0x12), (Ok(0x12), Some(2)));
    assert_eq!(read(0x112), (Ok(0x112), Some(3)));
    // Unprogrammed, or without a file of its own.
    assert_eq!(read(0), (Ok(0), Some(1)));
    assert_eq!(read(0xffff), (Ok(0xffff), Some(1)));
    assert_eq!(read(0x13), (Ok(0x13), Some(1)));
    // The host's word goes before the radio's.
    let fixed = boot(Board::Fixed(0x112), 0x12, false, None);
    assert_eq!(fixed, (Ok(0x112), Some(3)));
    let none = boot(Board::Read, 0x13, false, None);
    assert_eq!(none, (Err(Unsupported::Board(0x13).into()), None));
}

#[test]
fn unasked_acknowledgements_do_not_pass_for_other_answers() {
    let (s, _) = wcn(PEACH, 16);
    let mut cfg = profile(PEACH);
    (cfg.soc, cfg.board) = (WCN786X[1], 0x12);
    let mut u = Model::new(cfg);
    let mut buffers = Buffers::new();
    let mut c = buffers.controller();
    go(&s, identify(&mut c, &mut u, &s, PEACH)).unwrap();
    u.inject(Inject::Acknowledge);
    let (image, mut nvram) = (patch(1000, 3), nvm());
    let files = Image::Files(single(PEACH, &image, &mut nvram, true));
    let up = go(&s, c.load_wcn(&mut u, &s, files, None)).unwrap();
    assert_eq!(up.board, Some(0x12));
    assert_eq!(up.label.unwrap().bytes(), b"MODEL.2.0-1");
}

#[test]
fn a_failed_board_request_means_the_default() {
    let op = Opcode(0xfc00);
    for fault in [Inject::Drop(op), Inject::Reject(op, 1), Inject::BadVendor] {
        let r = boot(Board::Read, 0x12, true, Some(fault));
        assert_eq!(r, (Ok(0xffff), Some(1)), "{fault:?}");
    }
}

#[test]
fn an_open_point_needs_the_callers_grant() {
    let image = patch(64, 3);
    for &(step, ..) in Carried::ALL {
        let chip = Chip::Wcn786x {
            carried: Carried::WCN7850.without(step),
            versions: Versions::Listed,
        };
        let (s, mut u) = wcn(chip, 16);
        let mut buffers = Buffers::new();
        let mut c = buffers.controller();
        go(&s, identify(&mut c, &mut u, &s, chip)).unwrap();
        let calls = u.calls();
        let mut raw = nvm();
        let files = Image::Files(single(chip, &image, &mut raw, true));
        let r = go(&s, c.load_wcn(&mut u, &s, files, Some(ADDRESS)));
        if step == Carried::FEATURES {
            assert_eq!(r.unwrap().detected.quirks, Quirks::NONE);
            continue;
        }
        let refused = Err(Error::Unsupported(Unsupported::Carried(step)));
        assert_eq!(r.map(|_| ()), refused);
        // Refused before anything was sent, so another try is fine.
        assert_eq!((c.state(), u.calls()), (State::Identified, calls));
    }
}

#[test]
fn the_nvm_carries_the_address() {
    let none = Chip::Wcn786x {
        carried: Carried::NONE,
        versions: Versions::Listed,
    };
    let image = patch(64, 3);
    for (public, honest) in [(None, true), (Some(ADDRESS), true), (None, false)] {
        let (s, mut u) = wcn(none, 16);
        let mut buffers = Buffers::new();
        let mut c = buffers.controller();
        go(&s, identify(&mut c, &mut u, &s, none)).unwrap();
        let mut raw = nvm();
        let own = Nvm::prepare_wcn786x(&mut raw, speed(none), true, Some(ADDRESS)).unwrap();
        assert_eq!(
            (own.public(), own.factory()),
            (Some(ADDRESS), Some(ADDRESS))
        );
        let files = Files {
            patch: Patch::parse(&image).unwrap(),
            nvm: Some(own),
            boards: &[],
            board: Board::Read,
        };
        if honest {
            u.serial.peer.hci.config_mut().bdaddr = ADDRESS;
        }
        let up = go(&s, c.load_wcn(&mut u, &s, Image::Files(files), public));
        assert!(!trace(&u).contains(&(0xfc14, 0)));
        if honest {
            let up = up.unwrap().detected;
            assert_eq!((up.address, up.quirks), (Some(ADDRESS), Quirks::NONE));
        } else {
            assert_eq!(up, Err(Fault::Address.into()));
        }
    }
    // Neither an empty address nor a file without the tag.
    for (raw, address) in [
        (nvm(), bt_hci::BdAddr::NONE),
        (tlv(2, &tag(17, &[2, 4, 0])), ADDRESS),
    ] {
        let mut raw = raw;
        let r = Nvm::prepare_wcn786x(&mut raw, Baud::BOOT, false, Some(address));
        assert_eq!(r.map(|_| ()), Err(Invalid::Address.into()));
    }
}

#[test]
fn elf_patches_are_for_wcn786x() {
    for size in [243, 486, 700] {
        let image = elf(size);
        let file = Patch::parse(&image).unwrap();
        assert!(file.is_elf() && file.mode().vendor(true) && !file.mode().vendor(false));
        for chip in [Chip::Wcn7850, PEACH] {
            let (s, mut u) = wcn(chip, 16);
            let mut buffers = Buffers::new();
            let mut c = buffers.controller();
            go(&s, identify(&mut c, &mut u, &s, chip)).unwrap();
            let mut raw = nvm();
            let files = Image::Files(single(chip, &image, &mut raw, false));
            let up = go(&s, c.load_wcn(&mut u, &s, files, None));
            if chip == PEACH {
                up.unwrap();
                assert_eq!(u.serial.peer.images[0], image);
            } else {
                assert_eq!(up, Err(Unsupported::Image(0x7f).into()));
            }
        }
        // A segment beyond the end, a foreign byte order, a cut header.
        for (at, value) in [(68, 0xff), (5, 2), (42, 31), (44, 0)] {
            let mut bad = image.clone();
            bad[at] = value;
            if at == 68 {
                bad[69] = 0xff;
            }
            assert_eq!(
                Patch::parse(&bad).map(|_| ()),
                Err(Invalid::Firmware.into())
            );
        }
        assert!(Patch::parse(&image[..51]).is_err());
    }
}

#[test]
fn unknown_revisions_need_an_explicit_choice() {
    let any = Chip::Wcn786x {
        carried: Carried::NONE,
        versions: Versions::Any,
    };
    // A WCN7850 where a WCN786x was described, and a later revision.
    for soc in [0x4017_0200, 0x4021_0300] {
        let (s, _) = wcn(PEACH, 16);
        let mut cfg = profile(PEACH);
        cfg.soc = soc;
        let mut u = Model::new(cfg);
        let mut buffers = Buffers::new();
        let mut c = buffers.controller();
        assert_eq!(
            go(&s, identify(&mut c, &mut u, &s, PEACH)),
            Err(Unsupported::Version(soc).into())
        );
        assert_eq!(c.state(), State::Failed);
        // The peripheral core already says so.
        assert_eq!((trace(&u), u.serial.peer.requests.len()), (vec![], 1));
        c.after_reset(&s);
        u.serial.peer.power_cycle();
        assert_eq!(go(&s, identify(&mut c, &mut u, &s, any)).unwrap().soc, soc);
    }
    for soc in WCN786X {
        assert!(PEACH.accepts(soc));
    }
    assert!(Chip::Wcn7850.accepts(1));
}

#[test]
fn files_and_chips_do_not_mix() {
    let image = patch(64, 3);
    let (s, mut u) = wcn(PEACH, 16);
    let mut buffers = Buffers::new();
    let mut c = buffers.controller();
    go(&s, identify(&mut c, &mut u, &s, PEACH)).unwrap();
    let calls = u.calls();
    let state = Err(Error::Invalid(Invalid::State));
    let old = c.load_qca(&mut u, &s, Firmware::Rom(Baud::BOOT), None);
    assert_eq!(go(&s, old).map(|_| ()), state);

    let (mut own, mut old, mut boot) = (nvm(), nvm(), nvm());
    let good = single(PEACH, &image, &mut own, false);
    let mut try_files = |files| {
        let load = c.load_wcn(&mut u, &s, Image::Files(files), None);
        go(&s, load).unwrap_err()
    };
    let foreign = Nvm::prepare(&mut old, Baud::new(HIGH).unwrap(), false).unwrap();
    let slow = Nvm::prepare_wcn786x(&mut boot, Baud::BOOT, false, None).unwrap();
    assert_eq!(
        try_files(Files { nvm: None, ..good }),
        Invalid::Firmware.into()
    );
    assert_eq!(
        try_files(Files {
            nvm: Some(foreign),
            ..good
        }),
        Invalid::Version.into()
    );
    assert_eq!(
        try_files(Files {
            boards: &[(1, slow)],
            ..good
        }),
        Invalid::Baud.into()
    );
    assert_eq!(u.calls(), calls);

    // Neither does a WCN3990 take the later layout.
    let (s, mut u) = world(Profile::Qualcomm, 16);
    let mut buffers = Buffers::new();
    let mut c = buffers.controller();
    go(&s, c.probe_qca(&mut u, &s)).unwrap();
    let fw = Firmware::Download {
        patch: good.patch,
        nvm: slow,
    };
    assert_eq!(
        go(&s, c.load_qca(&mut u, &s, fw, None)),
        Err(Invalid::Version.into())
    );
}

#[test]
fn setup_failures_and_line_policy() {
    let (s, mut u) = wcn(PEACH, 4);
    let mut buffers = Buffers::new();
    let mut c = controller(&mut buffers, Line::new(115_200, Flow::Hold));
    assert_eq!(
        go(&s, identify(&mut c, &mut u, &s, PEACH)),
        Err(Invalid::Policy.into())
    );
    assert_eq!(u.calls(), 0);

    let image = patch(300, 3);
    for (op, want) in [(0xfc17, None), (0xfc14, Some(9)), (0x0c03, Some(9))] {
        let (s, mut u) = wcn(PEACH, 16);
        let mut buffers = Buffers::new();
        let mut c = buffers.controller();
        go(&s, identify(&mut c, &mut u, &s, PEACH)).unwrap();
        u.inject(Inject::Reject(Opcode(op), 9));
        let mut raw = nvm();
        let files = Image::Files(single(PEACH, &image, &mut raw, true));
        let r = go(&s, c.load_wcn(&mut u, &s, files, Some(ADDRESS)));
        match want {
            Some(status) => assert_eq!(r, Err(Fault::Status(status).into())),
            None => assert!(r.is_ok()),
        }
    }
    let (s, mut u) = wcn(PEACH, 16);
    let mut c = controller(&mut buffers, BOOT);
    go(&s, shared(&mut c, &mut u, &s, PEACH)).unwrap();
    u.inject(Inject::BadVendor);
    assert_eq!(
        go(&s, c.probe_wcn(&mut u, &s, PEACH)),
        Err(Fault::Reply.into())
    );
    c.after_reset(&s);
    u.serial.peer.power_cycle();
    go(&s, identify(&mut c, &mut u, &s, PEACH)).unwrap();
    // Dropped in the middle of the download.
    let mut raw = nvm();
    let files = Image::Files(single(PEACH, &image, &mut raw, true));
    let r = s.run_within(ms(12), c.load_wcn(&mut u, &s, files, None));
    assert!(r.is_none());
    assert_eq!(c.state(), State::Loading);
    assert_eq!(
        go(&s, identify(&mut c, &mut u, &s, PEACH)),
        Err(Invalid::State.into())
    );
}

#[test]
fn the_radio_is_told_before_power_goes() {
    let (s, mut u) = wcn(PEACH, 16);
    let mut buffers = Buffers::new();
    let mut c = buffers.controller();
    let image = patch(64, 3);
    for lost in [false, true] {
        go(&s, identify(&mut c, &mut u, &s, PEACH)).unwrap();
        let mut raw = nvm();
        let files = Image::Files(single(PEACH, &image, &mut raw, true));
        go(&s, c.load_wcn(&mut u, &s, files, None)).unwrap();
        {
            let mut port = c.port(&mut u, &s, command_only, NoWake);
            assert_eq!(go(&s, port.shutdown(&s)), Err(Invalid::State.into()));
            go(&s, port.open(&s)).unwrap();
        }
        if lost {
            u.inject(Inject::Drop(Opcode(0xfc08)));
        }
        let mut port = c.port(&mut u, &s, command_only, NoWake);
        let begin = s.now();
        let result = go(&s, port.shutdown(&s));
        if lost {
            assert!(matches!(
                result,
                Err(Error::Timeout {
                    waiting_for: Wait::Command,
                    ..
                })
            ));
        } else {
            result.unwrap();
            assert!(s.now().since(begin) >= ms(8));
        }
        // It slept, so a wake byte went first.
        assert_eq!(u.serial.peer.controls.first(), Some(&0xfd));
        assert_eq!(u.serial.peer.shutdown, !lost);
        assert_eq!(c.state(), State::Loading);
        c.after_reset(&s);
        u.serial.peer.power_cycle();
    }
}

proptest! {
    #[test]
    fn completions_never_panic(params in proptest::collection::vec(any::<u8>(), 0..24)) {
        use hci_uart::wire::qca::{board, label};
        let version = Version::parse_complete(&params);
        prop_assert!(version.is_err() || params.len() == 15);
        if let Some(text) = label(&params) {
            prop_assert_eq!(text.len(), usize::from(params[2]));
        }
        prop_assert!(board(&params).is_none() || params.len() >= 5);
    }
}
