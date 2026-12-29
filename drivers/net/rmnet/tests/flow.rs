//! DFC credit, link transitions and acknowledgement deadlines.
mod common;
use common::{Banks, EP, KEY, MUX, command, config, grant, ip, packet, udp, world};
use hw::{Clock, Instant, time::ms};
use qmap::{
    Mode,
    control::{Command as Wire, Kind},
    dfc::{self, Body, Event, Indication, Packet, Trigger},
};
use qmi::{
    dfc as service,
    packed::{Array, Sequence},
};
use rmnet::{Command, Config, Control, Controller, Error, Invalid, Key, Path, Route, State, Watch};
use rmnet_model::{Fault, Grant, Model};
fn start(c: &mut Controller<'_>, s: &(impl hw::Diag + Clock)) -> Model {
    let mut peer = Model::control();
    let fb = c.feedback().unwrap().unwrap();
    assert_eq!(fb.path(), Path::Control);
    assert_eq!(
        packet(fb.wire()).body,
        Body::Configure(dfc::Config {
            endpoint: EP.kind,
            interface: EP.interface,
            link: true
        })
    );
    fb.try_send(s, &mut peer).unwrap();
    assert_eq!(peer.bound, Some(EP));
    let b = peer.queue.pop_front().unwrap();
    assert!(matches!(
        c.control(s.now(), b.as_slice()),
        Ok(Command::Dfc(_))
    ));
    assert!(c.configured());
    peer
}
fn send(c: &mut Controller<'_>, now: Instant, data: &[u8]) -> rmnet::Result<()> {
    let mut out = [0; 256];
    let mut tx = c.batch(&mut out)?;
    tx.push(now, Route::new(MUX), data)?;
    tx.commit(now)
}
fn indication(id: u32, sequence: u16, n: u32, link: Option<bool>) -> Vec<u8> {
    command(Packet::request(
        MUX,
        id,
        Body::Indication(Indication {
            bearer: KEY.bearer,
            sequence,
            status: 0,
            link,
            low_latency: false,
            grant: grant(n),
        }),
    ))
}
fn ack(c: &mut Controller<'_>, now: Instant) -> Packet {
    let fb = c.feedback().unwrap().unwrap();
    assert_eq!(fb.path(), Path::Data);
    let p = packet(fb.wire());
    assert_eq!(p.kind, Kind::Ack);
    fb.sent(now);
    p
}
fn row(key: Key, n: u32) -> service::Grant<'static> {
    service::Grant {
        bearer: service::Bearer {
            subscription: 2,
            mux: key.mux,
            id: key.bearer,
        },
        bytes: n,
        sequence: 55,
        qos: Sequence::new(&[]),
    }
}
fn apply(c: &mut Controller<'_>, n: u32, flags: u32, ack: bool) {
    let grants = [row(KEY, n)];
    let ancillary = [service::Ancillary {
        bearer: grants[0].bearer,
        flags,
    }];
    c.indication(
        Instant::ZERO,
        service::Indication::Flow(service::Flow {
            grants: Some(Sequence::new(&grants)),
            ack: Some(ack),
            ancillary: Some(Array::new(&ancillary)),
        }),
    )
    .unwrap();
}
#[test]
fn configure_timeout_late_reply_and_retry() {
    let s = world();
    let mut banks = Banks::default();
    let mut c = banks.bearer(&s, config(Control::Map(EP)));
    let mut peer = Model::control();
    peer.busy = 1;
    let fb = c.feedback().unwrap().unwrap();
    let id = packet(fb.wire()).transaction;
    assert!(!fb.try_send(&s, &mut peer).unwrap());
    assert_eq!(c.tick(s.now() + ms(2000)), None);
    let fb = c.feedback().unwrap().unwrap();
    assert_eq!(packet(fb.wire()).transaction, id);
    assert!(fb.try_send(&s, &mut peer).unwrap());
    assert_eq!(c.configure(), Err(Invalid::Pending.into()));
    assert_eq!(c.tick(s.now() + ms(999)), None);
    assert_eq!(c.tick(s.now() + ms(1000)), Some(Watch::Configuration));
    let late = peer.queue.pop_front().unwrap();
    c.configure().unwrap();
    let fb = c.feedback().unwrap().unwrap();
    assert_ne!(packet(fb.wire()).transaction, id);
    fb.try_send(&s, &mut peer).unwrap();
    assert!(matches!(
        c.control(s.now(), late.as_slice()),
        Ok(Command::Stale(_))
    ));
    assert!(!c.configured());
    c.control(s.now(), peer.queue.pop_front().unwrap().as_slice())
        .unwrap();
    assert!(c.configured());
    assert!(!c.outstanding());
}
#[test]
fn credit_uses_whole_packets_and_defers_matching_end() {
    let s = world();
    let mut banks = Banks::default();
    let mut c = banks.bearer(&s, config(Control::Map(EP)));
    let mut peer = start(&mut c, &s);
    let bytes = indication(77, 5, 100, None);
    c.control(s.now(), bytes.as_slice()).unwrap();
    assert_eq!(ack(&mut c, s.now()).transaction, 77);
    let end = command(Packet::request(MUX, 81, Body::End(KEY.bearer, 5)));
    c.control(s.now(), end.as_slice()).unwrap();
    assert!(!c.has_feedback());
    assert!(c.outstanding());
    let data = udp(&[3; 30]);
    send(&mut c, s.now(), &data).unwrap();
    assert_eq!(c.credit(KEY).unwrap().remaining, 42);
    c.control(s.now(), bytes.as_slice()).unwrap();
    ack(&mut c, s.now());
    assert_eq!(c.credit(KEY).unwrap().remaining, 42);
    send(&mut c, s.now(), &data).unwrap();
    let credit = c.credit(KEY).unwrap();
    assert_eq!((credit.remaining, credit.in_flight), (0, 116));
    let query = c.feedback().unwrap().unwrap();
    assert_eq!(query.path(), Path::Control);
    assert_eq!(packet(query.wire()).body, Body::Query(KEY.bearer));
    query.try_send(&s, &mut peer).unwrap();
    assert_eq!(
        ack(&mut c, s.now()),
        Packet {
            mux: MUX,
            transaction: 81,
            kind: Kind::Ack,
            body: Body::End(KEY.bearer, 5)
        }
    );
    assert_eq!(send(&mut c, s.now(), &data), Err(Invalid::Blocked.into()));
    c.control(s.now(), peer.queue.pop_front().unwrap().as_slice())
        .unwrap();
    assert!(!c.outstanding());
    c.control(s.now(), end.as_slice()).unwrap();
    assert_eq!(ack(&mut c, s.now()).transaction, 81);
}
#[test]
fn query_correction_and_watchdog() {
    let s = world();
    let mut banks = Banks::default();
    let mut c = banks.bearer(&s, config(Control::Map(EP)));
    let mut peer = start(&mut c, &s);
    let bytes = indication(2, 9, 80, None);
    c.control(s.now(), bytes.as_slice()).unwrap();
    ack(&mut c, s.now());
    send(&mut c, s.now(), &udp(&[0; 45])).unwrap();
    peer.grants.push(Grant {
        key: KEY,
        subscription: 2,
        sequence: 0,
        value: dfc::Grant {
            bytes: 50,
            received: Some(20),
            bidirectional: false,
        },
    });
    let fb = c.feedback().unwrap().unwrap();
    let request = packet(fb.wire());
    fb.try_send(&s, &mut peer).unwrap();
    let stale = command(Packet {
        body: Body::Reply(12, Some(grant(200))),
        kind: Kind::Ack,
        ..request
    });
    assert!(matches!(
        c.control(s.now(), stale.as_slice()),
        Ok(Command::Stale(_))
    ));
    assert!(c.outstanding());
    let b = peer.queue.pop_front().unwrap();
    c.control(s.now(), b.as_slice()).unwrap();
    let credit = c.credit(KEY).unwrap();
    assert_eq!(
        (credit.remaining, credit.in_flight, credit.sequence),
        (0, 53, 65535)
    );
    assert_eq!(c.tick(s.now() + ms(49)), None);
    assert_eq!(c.tick(s.now() + ms(50)), Some(Watch::Recovered(KEY)));
    let credit = c.credit(KEY).unwrap();
    assert_eq!(
        (credit.remaining, credit.in_flight),
        (Config::LINUX.initial, 0)
    );
    assert!(matches!(
        c.control(s.now(), b.as_slice()),
        Ok(Command::Stale(_))
    ));
}
#[test]
fn grant_invalidates_old_query_and_link_updates_gate_traffic() {
    let s = world();
    let mut banks = Banks::default();
    let mut c = banks.bearer(&s, config(Control::Map(EP)));
    let mut peer = start(&mut c, &s);
    c.query(KEY).unwrap();
    c.feedback()
        .unwrap()
        .unwrap()
        .try_send(&s, &mut peer)
        .unwrap();
    for (id, link, grant, expected) in [
        (4, None, 900, 900),
        (5, Some(false), 0, 0),
        (6, None, 700, 0),
        (7, Some(true), 0, 1),
    ] {
        c.control(s.now(), &indication(id, 4, grant, link)[..])
            .unwrap();
        ack(&mut c, s.now());
        assert_eq!(c.credit(KEY).unwrap().remaining, expected);
    }
    assert!(matches!(
        c.control(s.now(), peer.queue.pop_front().unwrap().as_slice()),
        Ok(Command::Stale(_))
    ));
    peer.inject(Fault::Missing);
    c.query(KEY).unwrap();
    c.feedback()
        .unwrap()
        .unwrap()
        .try_send(&s, &mut peer)
        .unwrap();
    assert_eq!(c.tick(s.now() + ms(1000)), Some(Watch::Query(KEY)));
}
#[test]
fn qmi_threshold_then_disable_and_ack_bypass() {
    let s = world();
    let mut banks = Banks::default();
    let mut c = banks.bearer(&s, config(Control::Qmi));
    apply(&mut c, 30, service::BIDIRECTIONAL, true);
    send(&mut c, s.now(), &udp(b"large")).unwrap();
    for (index, trigger) in [Trigger::Threshold, Trigger::Disable]
        .into_iter()
        .enumerate()
    {
        let f = c.feedback().unwrap().unwrap();
        assert_eq!(f.path(), Path::Data);
        let frame = Mode::Plain.parse(f.wire()).unwrap();
        let e = Event::parse(Wire::parse(frame).unwrap()).unwrap();
        assert_eq!(e.trigger, trigger);
        assert_eq!(e.transaction, index as u32 + 1);
        assert_eq!(e.sequence, 55);
        assert_eq!(e.bearer, KEY.bearer);
        f.sent(s.now());
    }
    assert_eq!(
        send(&mut c, s.now(), &udp(b"a")),
        Err(Invalid::Blocked.into())
    );
    send(&mut c, s.now(), &ip(false, true, &[])).unwrap();
    assert_eq!(c.credit(KEY).unwrap().in_flight, 73);
    assert!(!c.has_feedback());
    apply(&mut c, 0, 0, false);
    assert!(send(&mut c, s.now(), &ip(false, true, &[])).is_err());
}
#[test]
fn qmi_switch_suppression_and_wildcard() {
    let s = world();
    let mut banks = Banks::default();
    let mut c = banks.bearer(&s, config(Control::Qmi));
    apply(&mut c, 0, service::SWITCH, false);
    apply(&mut c, 111, 0, false);
    assert!(c.credit(KEY).unwrap().switching);
    assert_eq!(c.credit(KEY).unwrap().remaining, 0);
    apply(&mut c, 90, service::SWITCH, false);
    assert!(!c.credit(KEY).unwrap().switching);
    let other = Key { bearer: 23, ..KEY };
    c.activate(other).unwrap();
    let any = Key {
        bearer: service::ALL,
        ..KEY
    };
    let grants = [row(any, 700)];
    c.queried(s.now(), Some(Sequence::new(&grants))).unwrap();
    assert_eq!(c.credit(KEY).unwrap().remaining, 700);
    assert_eq!(c.credit(other).unwrap().remaining, 700);
    let mut foreign = row(KEY, 123);
    foreign.bearer.subscription = 8;
    c.queried(s.now(), Some(Sequence::new(&[foreign]))).unwrap();
    assert_eq!(c.credit(KEY).unwrap().remaining, 700);
}
#[test]
fn new_grants_preflight_slot_count() {
    let s = world();
    let mut banks = Banks::default();
    let mut c = banks.bearer(&s, config(Control::Qmi));
    let rows = [1, 2, 3, 4].map(|bearer| row(Key { bearer, ..KEY }, 345));
    let ind = service::Indication::Flow(service::Flow {
        grants: Some(Sequence::new(&rows)),
        ..service::Flow::default()
    });
    assert!(matches!(
        c.indication(s.now(), ind),
        Err(Error::Invalid(Invalid::Storage))
    ));
    assert!(c.credit(Key { bearer: 1, ..KEY }).is_none());
    let grants = Sequence::new(&rows[..3]);
    c.indication(
        s.now(),
        service::Indication::Flow(service::Flow {
            grants: Some(grants),
            ..service::Flow::default()
        }),
    )
    .unwrap();
    assert_eq!(c.credit(Key { bearer: 3, ..KEY }).unwrap().remaining, 345);
}
#[test]
fn sleep_ignores_grants_and_wake_resynchronizes() {
    let s = world();
    let mut banks = Banks::default();
    let mut c = banks.bearer(&s, config(Control::Map(EP)));
    let mut peer = start(&mut c, &s);
    assert_eq!(c.desired_power(s.now() + ms(999)), None);
    assert_eq!(c.desired_power(s.now() + ms(1000)), Some(true));
    c.power(&s, true).unwrap();
    assert_eq!(c.state(), State::Sleeping);
    c.control(s.now(), &indication(3, 1, 4000, None)[..])
        .unwrap();
    ack(&mut c, s.now());
    assert_eq!(c.credit(KEY).unwrap().remaining, Config::LINUX.resume);
    send(&mut c, s.now(), &udp(b"wake")).unwrap();
    assert_eq!(c.desired_power(s.now()), Some(false));
    assert!(!c.has_feedback());
    c.power(&s, false).unwrap();
    assert_eq!(c.state(), State::Running);
    let fb = c.feedback().unwrap().unwrap();
    assert_eq!(packet(fb.wire()).body, Body::Query(KEY.bearer));
    fb.try_send(&s, &mut peer).unwrap();
}

#[test]
fn transaction_reuse_and_deferred_replacement() {
    let s = world();
    let mut banks = Banks::default();
    let mut c = banks.bearer(&s, config(Control::Map(EP)));
    start(&mut c, &s);
    c.control(s.now(), &indication(0, 11, 700, None)[..])
        .unwrap();
    ack(&mut c, s.now());
    let marker = command(Packet::request(MUX, 9, Body::End(KEY.bearer, 11)));
    c.control(s.now(), marker.as_slice()).unwrap();
    c.control(s.now(), &indication(0, 12, 800, None)[..])
        .unwrap();
    assert_eq!(ack(&mut c, s.now()).transaction, 0);
    let end = ack(&mut c, s.now());
    assert_eq!(end.transaction, 9);
    assert_eq!(end.body, Body::End(KEY.bearer, 11));
    assert_eq!(c.credit(KEY).unwrap().remaining, 800);
}
#[test]
fn feedback_removal_invalidates_queries() {
    let s = world();
    let mut banks = Banks::default();
    let mut c = banks.bearer(&s, config(Control::Map(EP)));
    let mut peer = Model::control();
    peer.vanish();
    let fb = c.feedback().unwrap().unwrap();
    assert_eq!(fb.try_send(&s, &mut peer), Err(Error::Gone));
    assert_eq!(c.state(), State::Failed);
    assert!(!c.outstanding());
}
