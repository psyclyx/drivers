//! Message order, repeaters and refusals.
mod common;
use common::*;
use dp::hdcp::modern;
use hw::{Kind, error::Timeout, time::ms};
use qcom_hdcp::{
    Action, Config, Content, Controller, Error, Fault, Invalid, Message as M, Method, Scratch,
    State, Timeouts, Unsupported, Wait, capable,
};
use qcom_hdcp_model::{Fault as Bad, Trusted, VERSION};

#[test]
fn plain_sink() {
    let s = world();
    let (mut app, mut a) = (trusted(false), wire(false));
    let begin = s.with_device(|_, cx| cx.now());
    let session = once(&s, &mut app, &mut a).unwrap();
    assert_eq!(session.topology, None);
    let took = s.with_device(|_, cx| cx.now()).since(begin);
    assert!(took >= ms(350) && took < ms(400), "{took:?}");
    assert_eq!(
        a.receiver.messages,
        [M::Init, M::FreshKey, M::Locality, M::SessionKey, M::Type]
    );
    assert_eq!(a.receiver.streams, [0]);
    assert_eq!(
        app.messages,
        [M::Certificate, M::Hash, M::Pairing, M::LocalityHash]
    );
    assert_eq!(
        app.calls,
        [
            Method::Version,
            Method::Init,
            Method::SessionInit,
            Method::TransmitterInit,
            Method::StartAuth,
            Method::Received,
            Method::Received,
            Method::Received,
            Method::Received,
            Method::SetHardwareKey,
            Method::TransmitterDeinit,
            Method::SessionDeinit,
            Method::Deinit,
        ]
    );
    assert!(app.released());
    assert_eq!(app.errors, [] as [&str; 0]);
    assert_eq!(a.receiver.errors, [] as [u32; 0]);
}
#[test]
fn paired_sink_skips_the_pairing_information() {
    let s = world();
    let (mut app, mut a) = (trusted(false), wire(false));
    app.paired = true;
    once(&s, &mut app, &mut a).unwrap();
    assert_eq!(app.messages, [M::Certificate, M::Hash, M::LocalityHash]);
    assert_eq!(a.receiver.messages[1], M::StoredKey);
}
#[test]
fn repeater() {
    let s = world();
    let (mut app, mut a) = (trusted(true), wire(true));
    app.locality = 3;
    app.streams = 2;
    app.count = 2;
    let topology = once(&s, &mut app, &mut a).unwrap().topology.unwrap();
    assert_eq!((topology.count(), topology.depth()), (2, 1));
    let count = |m| a.receiver.messages.iter().filter(|x| **x == m).count();
    assert_eq!(count(M::Locality), 4);
    assert_eq!(count(M::Acknowledge), 1);
    assert_eq!(count(M::Streams), 3);
    assert_eq!(count(M::Type), 0);
    assert_eq!(a.receiver.streams, [0, 0, 1, 0]);
    assert!(app.errors.is_empty() && a.receiver.errors.is_empty());
}
#[test]
fn receiver_list_changes() {
    let s = world();
    let (mut app, mut a) = (trusted(true), wire(true));
    let mut scratch = Scratch::EMPTY;
    let mut c = Controller::new(&mut app, &mut scratch, Config::LINUX).unwrap();
    s.run(async {
        c.start(&s).await.unwrap();
        c.authenticate(&s, &mut a).await.unwrap();
        assert_eq!(c.check(&s, &mut a).await, Ok(Action::Unchanged));
        a.receiver.change();
        assert_eq!(c.check(&s, &mut a).await, Ok(Action::Topology));
        assert!(c.session().unwrap().topology.is_some());
        assert_eq!(a.receiver.messages.last(), Some(&M::Acknowledge));
        // The sink asks for a new authentication.
        for bit in [8, 16] {
            a.receiver.extra = bit;
            assert_eq!(c.check(&s, &mut a).await, Ok(Action::Revoked(bit)));
            assert_eq!((c.session(), c.state()), (None, State::Stopped));
            assert!(c.released());
            c.start(&s).await.unwrap();
            c.authenticate(&s, &mut a).await.unwrap();
        }
        c.stop(&s).await.unwrap();
    });
    assert!(app.released() && app.errors.is_empty());
}
#[test]
fn support() {
    let s = world();
    let mut a = wire(false);
    assert_eq!(s.run(capable(&mut a, &s)), Ok(true));
    a.receiver.bytes.set(modern::RX_CAPS, 1);
    assert_eq!(s.run(capable(&mut a, &s)), Ok(false));
    for keys in [true, false] {
        let mut app = trusted(false);
        app.keys = keys;
        let mut scratch = Scratch::EMPTY;
        let mut c = Controller::new(&mut app, &mut scratch, Config::LINUX).unwrap();
        assert_eq!(s.run(c.provisioned(&s)), Ok(keys));
        assert_eq!((c.state(), c.version()), (State::Stopped, VERSION));
        s.run(c.start(&s)).unwrap();
        s.run(c.stop(&s)).unwrap();
        assert!(app.released() && app.errors.is_empty());
    }
}
#[test]
fn another_interface_version() {
    let s = world();
    let (mut app, mut a) = (trusted(false), wire(false));
    app.version = 0x02_02_00;
    assert_eq!(
        once(&s, &mut app, &mut a),
        Err(Unsupported::Version(0x02_02_00).into())
    );
    assert!(app.released());
}
#[test]
fn every_refusal_closes_the_application() {
    for method in [
        Method::Version,
        Method::Init,
        Method::SessionInit,
        Method::TransmitterInit,
        Method::StartAuth,
        Method::Received,
        Method::QueryStreamType,
        Method::SetHardwareKey,
    ] {
        let s = world();
        let (mut app, mut a) = (trusted(true), wire(true));
        app.faults.push(Bad::Refuse(method, 5));
        let r = once(&s, &mut app, &mut a);
        assert_eq!(r, Err(Fault::Status { method, status: 5 }.into()));
        assert!(app.released(), "{method:?}");
        assert!(app.errors.is_empty(), "{:?}", app.errors);
        // The next attempt works.
        once(&s, &mut app, &mut a).unwrap();
    }
}
#[test]
fn a_refused_release_can_be_repeated() {
    for method in [
        Method::TransmitterDeinit,
        Method::SessionDeinit,
        Method::Deinit,
    ] {
        let s = world();
        let mut a = wire(false);
        let mut app = trusted(false);
        app.faults.push(Bad::Refuse(method, 5));
        let mut scratch = Scratch::EMPTY;
        let mut c = Controller::new(&mut app, &mut scratch, Config::LINUX).unwrap();
        s.run(async {
            c.start(&s).await.unwrap();
            c.authenticate(&s, &mut a).await.unwrap();
            assert!(c.stop(&s).await.is_err());
            assert_eq!((c.state(), c.session()), (State::Failed, None));
            assert!(!c.released());
            assert_eq!(c.start(&s).await, Err(Invalid::State.into()));
            c.stop(&s).await.unwrap();
            assert!(c.released());
        });
        assert!(app.released() && app.errors.is_empty());
    }
}
#[test]
fn wrong_answers() {
    let reply = |after, id| Err(Fault::Reply { after, id }.into());
    for (after, bytes, expected) in [
        (M::Certificate, &[][..], reply(M::Certificate, 0)),
        (M::Certificate, &[9][..], reply(M::Certificate, 9)),
        (M::Pairing, &[11][..], reply(M::Pairing, 11)),
        (M::LocalityHash, &[99][..], reply(M::LocalityHash, 99)),
        (M::Receivers, &[16][..], reply(M::Receivers, 16)),
        (
            M::Certificate,
            &[4, 1, 2][..],
            Err(Fault::Short {
                message: M::FreshKey,
                len: 2,
            }
            .into()),
        ),
        (
            M::StreamsReady,
            &[16, 0, 0, 1, 0, 0][..],
            Err(Fault::Streams(0).into()),
        ),
        (
            M::StreamsReady,
            &[16, 0, 0, 1, 1, 0, 0, 0][..],
            Err(Fault::Streams(256).into()),
        ),
    ] {
        let s = world();
        let (mut app, mut a) = (trusted(true), wire(true));
        app.faults.push(Bad::Answer(after, bytes));
        assert_eq!(once(&s, &mut app, &mut a), expected);
        assert!(app.released());
    }
    for method in [Method::Init, Method::Received] {
        let s = world();
        let (mut app, mut a) = (trusted(true), wire(true));
        app.faults.push(Bad::Short(method));
        let r = once(&s, &mut app, &mut a);
        let Err(Error::Device(Fault::Size { method: m, .. })) = r else {
            panic!("{r:?}");
        };
        assert_eq!(m, method);
        assert!(app.released());
    }
    // A lost new context cannot be closed. The caller unloads the
    // application.
    let s = world();
    let (mut app, mut a) = (trusted(false), wire(false));
    app.faults.push(Bad::Short(Method::StartAuth));
    let mut scratch = Scratch::EMPTY;
    let mut c = Controller::new(&mut app, &mut scratch, Config::LINUX).unwrap();
    s.run(c.start(&s)).unwrap();
    assert!(s.run(c.authenticate(&s, &mut a)).is_err());
    assert_eq!((c.state(), c.released()), (State::Failed, false));
    assert!(s.run(c.stop(&s)).is_err());
}
#[test]
fn repetitions_end() {
    let s = world();
    let cfg = Config {
        rounds: 4,
        ..Config::LINUX
    };
    for (locality, streams) in [(4, 0), (0, 4)] {
        let mut a = wire(true);
        let mut app = Trusted {
            locality,
            streams,
            ..trusted(true)
        };
        let mut scratch = Scratch::EMPTY;
        let mut c = Controller::new(&mut app, &mut scratch, cfg).unwrap();
        s.run(c.start(&s)).unwrap();
        let r = s.run(c.authenticate(&s, &mut a));
        assert_eq!(r, Err(Fault::Rounds.into()));
        assert!(c.released() && app.released());
    }
}
#[test]
fn silent_sink() {
    for (repeater, paired, limit, label) in [
        (false, false, 1000, Wait::Hash),
        (false, true, 250, Wait::Hash),
        (true, false, 1000, Wait::Hash),
    ] {
        let s = world();
        let (mut app, mut a) = (trusted(repeater), wire(repeater));
        app.paired = paired;
        a.receiver.delay = usize::MAX;
        assert_eq!(
            once(&s, &mut app, &mut a),
            Err(Error::Timeout {
                waiting_for: label,
                timeout: Timeout {
                    after: ms(limit),
                    last: Some(0),
                },
            })
        );
        assert!(app.released());
    }
    // A slow sink is still in time.
    let s = world();
    let (mut app, mut a) = (trusted(true), wire(true));
    a.receiver.delay = 20;
    once(&s, &mut app, &mut a).unwrap();
}
#[test]
fn slow_transfer() {
    let s = world();
    let mut app = trusted(false);
    let mut a = wire(false);
    a = dp_aux_model::Model::new(a.receiver, dp_aux_model::ModelConfig { latency: ms(4) });
    let r = once(&s, &mut app, &mut a);
    assert_eq!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Transfer,
            timeout: Timeout::new(ms(110)),
        })
    );
    assert!(app.released());
}
#[test]
fn content_type_and_settings() {
    let s = world();
    let cfg = Config {
        content: Content::Type1,
        ..Config::LINUX
    };
    let (mut app, mut a) = (trusted(false), wire(false));
    let mut scratch = Scratch::EMPTY;
    let mut c = Controller::new(&mut app, &mut scratch, cfg).unwrap();
    assert_eq!(s.run(c.stop(&s)), Ok(()));
    assert_eq!(
        s.run(c.authenticate(&s, &mut a)),
        Err(Invalid::State.into())
    );
    assert_eq!(s.run(c.check(&s, &mut a)), Err(Invalid::State.into()));
    s.run(c.start(&s)).unwrap();
    s.run(c.authenticate(&s, &mut a)).unwrap();
    assert_eq!(a.receiver.streams, [1]);
    s.run(c.stop(&s)).unwrap();
    for cfg in [
        Config {
            rounds: 0,
            ..Config::LINUX
        },
        Config {
            timeouts: Timeouts {
                fresh: hw::Bound::new(ms(1), ms(0)),
                ..Timeouts::LINUX
            },
            ..Config::LINUX
        },
    ] {
        let r = Controller::new(trusted(false), &mut scratch, cfg);
        assert_eq!(r.err(), Some(Invalid::Timing.into()));
    }
}
#[test]
fn broken_transport() {
    for (kind, error) in [
        (Kind::Gone, Error::Gone),
        (Kind::Device, Fault::Transport(Kind::Device).into()),
    ] {
        for n in 0..16 {
            let s = world();
            let (mut app, mut a) = (trusted(true), wire(true));
            app.faults.push(Bad::Broken(n, kind));
            let mut scratch = Scratch::EMPTY;
            let mut c = Controller::new(&mut app, &mut scratch, Config::LINUX).unwrap();
            let r = s.run(async {
                c.start(&s).await?;
                c.authenticate(&s, &mut a).await?;
                c.stop(&s).await
            });
            assert_eq!(r, Err(error), "{n}");
            assert_eq!(c.session(), None);
        }
    }
}
