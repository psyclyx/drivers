//! The SM8850 command set: where replies go, how an end marker is framed
//! on v5 uplink, and which commands take none.
mod common;
use common::*;
use qmap::{
    Mode,
    control::{self, Header, Kind, Order, Pending},
    dfc::{Body, Grant, Indication, Packet},
};
use rmnet::{Command, Commands, Config, Control, Controller, Error, Inbound, Invalid, Path};

fn phone() -> Config {
    Config {
        commands: Commands::Extended,
        ..config(Control::Map(EP))
    }
}
fn grant(id: u32, sequence: u16, bytes: u32, flag: bool) -> Vec<u8> {
    let mut b = vec![0; 32];
    Packet::request(
        MUX,
        id,
        Body::Indication(Indication {
            bearer: KEY.bearer,
            sequence,
            low_latency: flag,
            grant: Grant {
                bytes,
                bidirectional: flag,
                ..Grant::default()
            },
            ..Indication::default()
        }),
    )
    .write(&mut b)
    .unwrap();
    b
}
fn end(id: u32, bearer: u8, sequence: u16) -> Vec<u8> {
    let mut b = vec![0; 24];
    Packet::request(MUX, id, Body::End(bearer, sequence))
        .write(&mut b)
        .unwrap();
    b
}
/// Send everything queued: the path and the bytes of each message.
fn drain(c: &mut Controller<'_>, now: hw::Instant) -> Vec<(Path, Vec<u8>)> {
    let mut out = Vec::new();
    while let Some(f) = c.feedback().unwrap() {
        out.push((f.path(), f.wire().to_vec()));
        f.sent(now);
    }
    out
}

#[test]
fn the_preset_differs_only_in_the_command_set() {
    assert_eq!(
        Config::SM8850,
        Config {
            commands: Commands::Extended,
            ..Config::LINUX
        }
    );
}

#[test]
fn grants_are_acknowledged_on_the_control_channel() {
    for (cfg, path) in [
        (config(Control::Map(EP)), Path::Data),
        (phone(), Path::Control),
    ] {
        let s = world();
        let mut banks = Banks::default();
        let mut c = banks.bearer(&s, cfg);
        drain(&mut c, s.now());
        let mut wire = grant(9, 4, 5000, true);
        let Ok(Command::Dfc(p)) = c.control(s.now(), &wire[..]) else {
            panic!()
        };
        assert!(matches!(p.body, Body::Indication(v) if v.low_latency));
        assert_eq!(c.credit(KEY).unwrap().remaining, 5000);
        wire[5] |= Kind::Ack as u8;
        assert_eq!(drain(&mut c, s.now()), [(path, wire)]);
    }
}

#[test]
fn an_end_marker_confirmation_carries_a_checksum_header_on_v5() {
    let confirm = Packet {
        mux: MUX,
        transaction: 0x1122_3344,
        kind: Kind::Ack,
        body: Body::End(KEY.bearer, 0x5566),
    };
    // struct qmapv5_dfc_end_marker_cnf, field by field.
    let v5 = [
        0xc0, MUX, 0, 20, 4, 0, 0, 0, 13, 1, 0, 0, 0x11, 0x22, 0x33, 0x44, 1, 0, KEY.bearer, 0, 0,
        0, 0x55, 0x66, 0, 0, 0, 0,
    ];
    let mut plain = vec![0; confirm.size()];
    confirm.write(&mut plain).unwrap();
    for (cfg, up, want) in [
        (config(Control::Map(EP)), Mode::V5, plain.clone()),
        (phone(), Mode::Plain, plain),
        (phone(), Mode::V5, v5.to_vec()),
    ] {
        let s = world();
        let mut banks = Banks::default();
        let mut c = banks.start(&s, cfg, format(up));
        c.activate(KEY).unwrap();
        drain(&mut c, s.now());
        let marker = end(0x1122_3344, KEY.bearer, 0x5566);
        // Nothing left of an older grant: confirmed at once.
        c.control(s.now(), &marker[..]).unwrap();
        assert_eq!(drain(&mut c, s.now()), [(Path::Data, want.clone())]);
        // Credit left: confirmed when a new grant ends it.
        c.control(s.now(), &grant(1, 0x5566, 500, false)[..])
            .unwrap();
        drain(&mut c, s.now());
        c.control(s.now(), &marker[..]).unwrap();
        assert!(!c.has_feedback());
        c.control(s.now(), &grant(2, 0x5567, 500, false)[..])
            .unwrap();
        assert_eq!(drain(&mut c, s.now())[1], (Path::Data, want));
    }
    assert_eq!(Packet::parse_v5(&v5), Ok(confirm));
}

#[test]
fn an_end_marker_for_an_unknown_bearer_is_echoed_on_the_control_channel() {
    let s = world();
    let mut banks = Banks::default();
    let mut c = banks.bearer(&s, phone());
    drain(&mut c, s.now());
    let mut wire = end(5, KEY.bearer + 1, 3);
    c.control(s.now(), &wire[..]).unwrap();
    wire[5] = Kind::Ack as u8;
    assert_eq!(drain(&mut c, s.now()), [(Path::Control, wire)]);
}

#[test]
fn reports_and_performance_commands_take_no_reply() {
    for code in [31, 32, 34, 40, 41, 42, 43, 44] {
        let mut wire = [0; 16];
        Header::request(code, 6)
            .write(MUX, &[1, 2, 3, 4], &mut wire)
            .unwrap();
        for (cfg, silent) in [(phone(), true), (config(Control::Map(EP)), false)] {
            let s = world();
            let mut banks = Banks::default();
            let mut c = banks.bearer(&s, cfg);
            drain(&mut c, s.now());
            let got = c.control(s.now(), &wire[..]).unwrap();
            assert_eq!(matches!(got, Command::Ignored(h) if h.code == code), silent);
            assert_eq!(drain(&mut c, s.now()).is_empty(), silent);
        }
    }
    // Unknown elsewhere on the control channel is still refused there.
    let s = world();
    let mut banks = Banks::default();
    let mut c = banks.bearer(&s, phone());
    drain(&mut c, s.now());
    let mut wire = [0; 12];
    Header::request(99, 6).write(MUX, &[], &mut wire).unwrap();
    assert!(matches!(
        c.control(s.now(), &wire[..]),
        Ok(Command::Rejected(_, Kind::Unsupported))
    ));
    assert_eq!(drain(&mut c, s.now())[0].0, Path::Control);
}

/// A report between data packets must not stop the receive loop, which a
/// queued reply does.
#[test]
fn pending_bytes_on_the_data_path_do_not_stall_receive() {
    let report = Pending {
        sequence: 1,
        burst: 2,
        row: 0x0102_0304,
        flow: 5,
    };
    let mut one = vec![0; 28];
    report
        .write(
            MUX,
            Header::request(control::PENDING_BYTES, 0),
            Order::Little,
            &mut one,
        )
        .unwrap();
    assert_eq!(one[20..24], [4, 3, 2, 1]);
    let mut unknown = vec![0; 12];
    Header::request(99, 0)
        .write(MUX, &[], &mut unknown)
        .unwrap();
    let wire = [&one[..], &unknown, &one].concat();
    let s = world();
    let mut banks = Banks::default();
    let mut c = banks.bearer(&s, phone());
    drain(&mut c, s.now());
    let mut rx = c.receive(&wire[..]).unwrap();
    for i in 0..3 {
        match rx.next(&mut c, s.now()).unwrap().unwrap() {
            Inbound::Control(Command::Pending(_, got)) if i != 1 => assert_eq!(got, report),
            Inbound::Control(Command::Ignored(h)) if i == 1 => assert_eq!(h.code, 99),
            other => panic!("{other:?}"),
        }
    }
    assert!(!c.has_feedback());

    let mut banks = Banks::default();
    let mut c = banks.bearer(&s, config(Control::Map(EP)));
    drain(&mut c, s.now());
    let mut rx = c.receive(&wire[..]).unwrap();
    rx.next(&mut c, s.now()).unwrap();
    assert!(matches!(
        rx.next(&mut c, s.now()),
        Err(Error::Invalid(Invalid::Pending))
    ));
}

#[test]
fn a_blocked_bearer_still_sends_any_empty_tcp_segment() {
    for (cfg, syn) in [(config(Control::Map(EP)), false), (phone(), true)] {
        let s = world();
        let mut banks = Banks::default();
        let mut c = banks.bearer(&s, cfg);
        drain(&mut c, s.now());
        c.control(s.now(), &grant(9, 4, 0, true)[..]).unwrap();
        drain(&mut c, s.now());
        assert_eq!(c.credit(KEY).unwrap().remaining, 0);
        let mut p = ip(false, true, &[]);
        assert!(raw_ip::is_tcp_ack(&p[..]));
        p[33] = 2;
        raw_ip::repair(&mut p, raw_ip::Checksum::Full).unwrap();
        assert!(raw_ip::is_tcp_bare(&p[..]) && !raw_ip::is_tcp_ack(&p[..]));
        let mut out = [0; 256];
        let mut b = c.batch(&mut out).unwrap();
        assert_eq!(b.push(s.now(), rmnet::Route::new(MUX), &p[..]).is_ok(), syn);
    }
}
