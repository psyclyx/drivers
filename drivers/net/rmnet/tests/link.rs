//! Controller lifecycle, negotiated limits and interface ownership.
mod common;
use common::{Banks, EP, KEY, MARK, MUX, config, format, world};
use hw::Kind;
use qmap::Mode;
use qmi::wda;
use rmnet::{
    Bearer, Config, Control, Controller, Direction, Error, Format, Invalid, Key, State, Tables,
    Unsupported,
};

#[test]
fn table_preflight_and_mode_mismatch() {
    let mut b = Banks::default();
    let t = Tables {
        interfaces: &mut [],
        bearers: &mut b.bearers,
        flows: &mut b.flows,
    };
    assert!(matches!(
        Controller::new(t, Config::LINUX),
        Err(Error::Invalid(Invalid::Storage))
    ));
    for threshold in [0, 5] {
        let mut cfg = Config {
            threshold,
            ..Config::LINUX
        };
        if threshold != 0 {
            cfg.timeouts.control = core::time::Duration::ZERO;
        }
        assert!(matches!(
            Controller::new(b.tables(), cfg),
            Err(Error::Invalid(Invalid::Config))
        ));
    }
    let f = format(Mode::V5);
    for x in [
        Format { alignment: 0, ..f },
        Format {
            alignment: 128,
            ..f
        },
        Format {
            up: Direction {
                mode: Mode::DownlinkV4,
                ..f.up
            },
            ..f
        },
        Format {
            down: Direction {
                mode: Mode::UplinkV4,
                ..f.down
            },
            ..f
        },
        Format {
            up: Direction {
                datagrams: 0,
                ..f.up
            },
            ..f
        },
        Format {
            down: Direction {
                bytes: 23,
                ..f.down
            },
            ..f
        },
    ] {
        assert_eq!(x.validate(), Err(Invalid::Config.into()));
    }
}
#[test]
fn format_negotiation_is_directional() {
    let a = |protocol| wda::Aggregation {
        protocol: Some(protocol),
        packets: Some(16),
        bytes: Some(16384),
    };
    for (protocol, mode) in [
        (wda::QMAP, Mode::Plain),
        (wda::V4, Mode::UplinkV4),
        (wda::V5, Mode::V5),
    ] {
        let mut v = wda::Current {
            format: wda::Format::raw(a(protocol), a(protocol)),
            padding: Some(0),
            flow: Some(true),
        };
        assert_eq!(Format::negotiated(v, 4), Ok(format(mode)));
        v.format.up.bytes = None;
        assert!(Format::negotiated(v, 4).is_err());
        v.format.up = a(protocol);
        v.format.down.packets = Some(65536);
        assert!(Format::negotiated(v, 4).is_err());
        v.format.down = a(protocol);
        v.format.qos = Some(true);
        assert_eq!(Format::negotiated(v, 4), Err(Unsupported::Format.into()));
    }
    for protocol in [0, 2, 6, 7, 10] {
        let v = wda::Current {
            format: wda::Format::raw(a(protocol), a(protocol)),
            ..wda::Current::default()
        };
        assert!(Format::negotiated(v, 4).is_err());
    }
}
#[test]
fn interface_mtu_and_capacity() {
    let s = world();
    let mut b = Banks::default();
    let mut c = Controller::new(b.tables(), Config::LINUX).unwrap();
    assert_eq!(c.state(), State::Attached);
    assert!(c.bind(MUX, 1500, None).is_err());
    let mut f = format(Mode::V5);
    f.up.bytes = 1508;
    c.start(&s, f).unwrap();
    assert_eq!(c.start(&s, f), Err(Invalid::State.into()));
    for mtu in [0, 19, 1501, u16::MAX] {
        assert_eq!(c.bind(MUX, mtu, None), Err(Invalid::Length.into()));
    }
    for mux in 0..4 {
        c.bind(mux, 1500, None).unwrap();
        assert!(c.enabled(mux));
    }
    assert_eq!(c.bind(0, 1500, None), Err(Invalid::Interface.into()));
    assert_eq!(c.bind(255, 1500, None), Err(Invalid::Interface.into()));
    assert_eq!(c.bind(4, 1500, None), Err(Invalid::Storage.into()));
    c.unbind(0).unwrap();
    c.bind(MUX, 1200, None).unwrap();
    assert_eq!(c.mtu(MUX), Some(1200));
    assert_eq!(c.activate(KEY), Err(Unsupported::Operation.into()));
    c.stop(&s).unwrap();
    assert_eq!(c.state(), State::Stopped);
    assert_eq!(c.format(), None);
    assert_eq!(c.mtu(MUX), None);
}
#[test]
fn mappings_reassign_and_teardown() {
    let s = world();
    let mut b = Banks::default();
    let mut c = b.bearer(&s, config(Control::Qmi));
    let other = Key { bearer: 1, ..KEY };
    assert_eq!(c.resolve(MARK), Some(KEY));
    assert_eq!(c.map(MARK, 1), Err(Invalid::Bearer.into()));
    assert_eq!(c.release(KEY), Err(Invalid::Mapping.into()));
    c.activate(other).unwrap();
    c.map(MARK, 1).unwrap();
    c.release(KEY).unwrap();
    assert_eq!(c.resolve(MARK), Some(other));
    c.unmap(MARK).unwrap();
    assert_eq!(c.unmap(MARK), Err(Invalid::Mapping.into()));
    assert_eq!(c.resolve(MARK), None);
    c.map(MARK, 1).unwrap();
    c.unbind(MUX).unwrap();
    assert_eq!(c.resolve(MARK), None);
    assert!(c.credit(other).is_none());
    assert_eq!(c.activate(other), Err(Invalid::Interface.into()));
    c.bind(MUX, 1280, None).unwrap();
    assert_eq!(
        c.activate(Key { bearer: 255, ..KEY }),
        Err(Invalid::Bearer.into())
    );
    c.stop(&s).unwrap();
}
#[test]
fn credit_storage_and_restart_invalidates_cursor() {
    let s = world();
    let mut b = Banks::default();
    let mut bearers = [Bearer::new()];
    let mut c = Controller::new(
        Tables {
            bearers: &mut bearers,
            ..b.tables()
        },
        config(Control::Qmi),
    )
    .unwrap();
    let f = format(Mode::Plain);
    c.start(&s, f).unwrap();
    c.bind(MUX, 1400, None).unwrap();
    c.activate(KEY).unwrap();
    assert_eq!(
        c.activate(Key { bearer: 1, ..KEY }),
        Err(Invalid::Storage.into())
    );
    let bytes = [0, MUX, 0, 1, 0];
    let mut receive = c.receive(&bytes).unwrap();
    c.lost(&s);
    assert_eq!(c.state(), State::Failed);
    assert!(c.start(&s, f).is_err());
    c.stop(&s).unwrap();
    c.start(&s, f).unwrap();
    assert_eq!(
        receive.next(&mut c, s.now()).unwrap_err().kind(),
        Kind::Invalid
    );
    assert!(c.credit(KEY).is_none());
}
#[test]
fn command_obligations_prevent_teardown() {
    let s = world();
    let mut b = Banks::default();
    let mut c = b.bearer(&s, config(Control::Map(EP)));
    assert_eq!(c.stop(&s), Err(Invalid::Pending.into()));
    let fb = c.feedback().unwrap().unwrap();
    fb.sent(s.now());
    assert!(c.outstanding());
    assert_eq!(c.stop(&s), Err(Invalid::Pending.into()));
    c.lost(&s);
    assert!(!c.outstanding());
    c.stop(&s).unwrap();
}
