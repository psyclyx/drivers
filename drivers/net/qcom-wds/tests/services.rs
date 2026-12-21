//! Service quality, network capabilities and radio availability.
mod common;
use common::{MAP, TIMEOUTS, ignore, world};
use qcom_wds::{Availability, Controller, Event, Flow, Quality, Reply, State};
use qcom_wds_model::{Peer, Qos, Systems};
use qmi::{
    dsd,
    packed::Sequence,
    qos,
    radio::{Bind, Empty, Octets},
};

#[test]
fn flow_queries_and_network_support_loss() {
    let s = world();
    let mut flows = [Flow::new(17), Flow::new(22)];
    let state = Quality::new(MAP, Some(2), &mut flows).unwrap();
    let mut c = Controller::new(state, [0; 128], [0; 128], TIMEOUTS).unwrap();
    let mut port = Peer::new(
        Qos {
            supported: true,
            flows: vec![(17, 1)],
            ..Default::default()
        },
        128,
    );
    let flow = qos::Flow { id: 17 };
    assert!(c.begin(&s, qos::GetFlow, flow).is_err());
    let bind = qos::Mux {
        endpoint: Some(MAP.endpoint),
        mux: Some(MAP.mux),
        direction: Some(1),
    };
    assert!(c.begin(&s, qos::BindMux, bind).is_err());
    s.run(c.execute(
        &mut port,
        &s,
        qos::BindSubscription,
        Bind { subscription: 2 },
        &mut ignore,
    ))
    .unwrap();
    s.run(c.execute(&mut port, &s, qos::BindMux, bind, &mut ignore))
        .unwrap();
    s.run(c.execute(&mut port, &s, qos::GetNetwork, Empty, &mut ignore))
        .unwrap();
    assert_eq!(c.device().supported(), Some(true));
    s.run(c.execute(&mut port, &s, qos::GetFlow, flow, &mut ignore))
        .unwrap();
    assert!(c.device().flow(17).unwrap().active());
    let change = qos::Event {
        id: 17,
        status: 2,
        event: 4,
    };
    port.post(qos::Changed, qos::Transition { change }).unwrap();
    let mut observed = None;
    s.run(c.execute(&mut port, &s, qos::GetFlow, flow, &mut |event| {
        if let Event::Flow(v) = event {
            observed = Some(v);
        }
    }))
    .unwrap();
    assert_eq!(observed, Some(change));
    assert_eq!(c.device().flow(17).unwrap().status(), Some(2));
    port.post(qos::NetworkChanged, qos::Network { supported: false })
        .unwrap();
    s.run(c.execute(&mut port, &s, qos::GetNetwork, Empty, &mut ignore))
        .unwrap();
    assert_eq!(c.device().supported(), Some(false));
    assert_eq!(c.device().flow(17).unwrap().status(), None);
    s.run(c.execute(&mut port, &s, qos::Reset, Empty, &mut ignore))
        .unwrap();
    assert_eq!(c.state(), State::Attached);
}
#[test]
fn duplicate_flow_rejected() {
    assert!(Quality::new(MAP, None, &mut [Flow::new(17), Flow::new(17)]).is_err());
}
const SYSTEM: dsd::System = dsd::System {
    technology: 1,
    rat: 2,
    options: 1 << 37,
};
#[test]
fn availability_cache_is_bounded_and_race_safe() {
    let s = world();
    let mut slots = [SYSTEM];
    let mut c =
        Controller::new(Availability::new(&mut slots), [0; 128], [0; 128], TIMEOUTS).unwrap();
    let mut port = Peer::new(
        Systems {
            available: vec![SYSTEM],
            ..Default::default()
        },
        128,
    );
    s.run(c.execute(
        &mut port,
        &s,
        dsd::Register,
        dsd::Subscription {
            enabled: Some(true),
        },
        &mut ignore,
    ))
    .unwrap();
    assert!(port.service.reports);
    let newer = [dsd::System { rat: 11, ..SYSTEM }, SYSTEM];
    port.post(
        dsd::Changed,
        dsd::Systems {
            available: Some(Sequence::new(&newer)),
        },
    )
    .unwrap();
    let mut reported = None;
    s.run(c.execute(&mut port, &s, dsd::GetSystems, Empty, &mut |e| {
        if let Event::Systems(v) = e {
            reported = v.available.map(Sequence::len);
        }
    }))
    .unwrap();
    assert_eq!(reported, Some(2));
    assert_eq!(c.device().reported(), Some(2));
    assert!(c.device().truncated());
    assert_eq!(c.device().systems(), Some(&newer[..1]));
    s.run(c.execute(&mut port, &s, dsd::GetSystems, Empty, &mut ignore))
        .unwrap();
    assert_eq!(c.device().systems(), Some(&[SYSTEM][..]));
    assert!(!c.device().truncated());
    port.post(
        dsd::Changed,
        dsd::Systems {
            available: Some(Sequence::new(&[])),
        },
    )
    .unwrap();
    c.step(&mut port, &s, &mut ignore).unwrap();
    assert_eq!(c.device().reported(), Some(0));
    c.lost(&s);
    assert_eq!(c.device().reported(), None);
}
#[test]
fn apn_assignment_and_query() {
    let s = world();
    let mut c = Controller::new(Availability::new(&mut []), [0; 128], [0; 128], TIMEOUTS).unwrap();
    let mut port = Peer::new(Systems::default(), 128);
    let roles = dsd::Roles {
        entry: dsd::Entry {
            name: Octets(b"sample"),
            kinds: 1 << 4,
        },
        priority: None,
    };
    s.run(c.execute(&mut port, &s, dsd::SetApn, roles, &mut ignore))
        .unwrap();
    let reply = s
        .run(c.execute(
            &mut port,
            &s,
            dsd::GetApn,
            dsd::ApnType { kind: 4 },
            &mut ignore,
        ))
        .unwrap();
    assert!(matches!(reply,Reply::Success(v) if v.name==Some(&b"sample"[..])));
}
