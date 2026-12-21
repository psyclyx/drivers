//! Connection state, races, rejection detail and primary transaction lifetime.
mod common;
use common::{CFG, MAP, client, ignore, online, pair, ready, world};
use hw::{NopHal, time::ms};
use qcom_wds::{Binding, Config, Data, Error, Event, Family, Fault, Network, Reply, State, Step};
use qcom_wds_model::{Mode, Modem, Peer};
use qmi::{
    Status,
    radio::{Empty, Method},
    wds::{self, StartSettings, runtime},
};

#[test]
fn ordered_bring_up_and_disconnect() {
    let s = world();
    let (mut c, mut peer) = pair();
    assert_eq!(c.state(), State::Attached);
    assert!(c.begin(&s, wds::Start, StartSettings::default()).is_err());
    assert!(
        c.begin(&s, wds::SetFamily, wds::Family { family: 4 })
            .is_err()
    );
    s.run(c.configure(&mut peer, &s, &mut ignore)).unwrap();
    assert_eq!(peer.service.binding, CFG.binding);
    assert_eq!(peer.service.family, Some(4));
    assert_eq!(peer.service.subscription, Some(2));
    assert_eq!(
        peer.history.iter().map(|h| h.id).collect::<Vec<_>>(),
        [0xaf, 0xa2, 0x4d]
    );
    s.run(c.configure(&mut peer, &s, &mut ignore)).unwrap();
    assert_eq!(peer.history.len(), 3);
    let input = StartSettings {
        apn: Some(b"test"),
        username: Some(b"sample"),
        auth: Some(1),
        ..Default::default()
    };
    let handle = s
        .run(c.activate(&mut peer, &s, input, &mut ignore))
        .unwrap();
    assert_eq!(c.device().handle(), Some(handle));
    assert_eq!(peer.service.apn, b"test");
    assert_eq!(c.state(), State::Linked);
    assert_eq!(c.device().network(), None);
    assert!(c.stop(&s).is_err());
    assert!(
        c.begin(
            &s,
            wds::Stop,
            wds::StopSettings {
                handle: handle + 1,
                disable_autoconnect: None
            }
        )
        .is_err()
    );
    let network = s
        .run(c.refresh(&mut peer, &s, &mut ignore))
        .unwrap()
        .unwrap();
    assert_eq!(network, Network::V4(peer.service.v4, Some(1500)));
    assert_eq!(c.state(), State::Online);
    assert!(c.begin(&s, wds::Reset, Empty).is_err());
    s.run(c.deactivate(&mut peer, &s, Some(true), &mut ignore))
        .unwrap();
    assert_eq!(c.state(), State::Ready);
    assert_eq!(peer.service.handle, None);
    assert_eq!(c.device().network(), None);
    c.stop(&s).unwrap();
    assert_eq!(c.state(), State::Stopped);
    c.rebind(&s).unwrap();
    assert_eq!(c.state(), State::Attached);
    let (tx, rx) = c.into_buffers();
    assert_eq!(tx, [0; 256]);
    assert_eq!(rx, [0; 1024]);
}
#[test]
fn implicit_and_legacy_ipv6() {
    let s = world();
    for binding in [Binding::Implicit, Binding::Port(23)] {
        let mut c = client(Config {
            binding,
            family: Family::V6,
            subscription: None,
        });
        let mut peer = Peer::new(Modem::default(), 1024);
        s.run(c.configure(&mut peer, &s, &mut ignore)).unwrap();
        assert_eq!(peer.service.binding, binding);
        assert_eq!(
            peer.history.len(),
            if binding == Binding::Implicit { 1 } else { 2 }
        );
        assert!(
            c.begin(
                &s,
                wds::Start,
                StartSettings {
                    family: Some(4),
                    ..Default::default()
                }
            )
            .is_err()
        );
        s.run(c.activate(&mut peer, &s, StartSettings::default(), &mut ignore))
            .unwrap();
        let network = s
            .run(c.refresh(&mut peer, &s, &mut ignore))
            .unwrap()
            .unwrap();
        assert_eq!(network, Network::V6(peer.service.v6, Some(1500)));
        peer.service.v6.address = None;
        assert!(
            s.run(c.refresh(&mut peer, &s, &mut ignore))
                .unwrap()
                .is_some()
        );
    }
}
#[test]
fn invalid_identity_and_configuration() {
    let mut map = MAP;
    map.mux = u8::MAX;
    assert!(
        Data::new(Config {
            binding: Binding::Mux(map, None),
            ..CFG
        })
        .is_err()
    );
    let (mut c, mut peer) = pair();
    assert!(
        c.begin(
            &NopHal,
            wds::BindSubscription,
            qmi::radio::Bind { subscription: 1 }
        )
        .is_err()
    );
    let s = world();
    s.run(c.execute(
        &mut peer,
        &s,
        wds::BindSubscription,
        qmi::radio::Bind { subscription: 2 },
        &mut ignore,
    ))
    .unwrap();
    assert!(c.begin(&s, wds::BindMux, wds::Mux::default()).is_err());
    assert!(c.begin(&s, wds::BindPort, wds::Port { port: 1 }).is_err());
    s.run(c.configure(&mut peer, &s, &mut ignore)).unwrap();
    assert!(
        c.begin(
            &s,
            wds::Start,
            StartSettings {
                auth: Some(4),
                ..Default::default()
            }
        )
        .is_err()
    );
    assert_eq!(peer.history.len(), 3);
}
#[test]
fn indication_before_activation_completion() {
    let s = world();
    let (mut c, mut peer) = ready(&s);
    Modem::link(&mut peer, wds::SUSPENDED, false).unwrap();
    s.run(c.activate(&mut peer, &s, StartSettings::default(), &mut ignore))
        .unwrap();
    assert_eq!(c.state(), State::Suspended);
    assert_eq!(s.run(c.refresh(&mut peer, &s, &mut ignore)), Ok(None));
    Modem::link(&mut peer, wds::CONNECTED, false).unwrap();
    c.step(&mut peer, &s, &mut ignore).unwrap();
    assert_eq!(c.state(), State::Online);
    assert_eq!(c.device().bearer(), Some(1));
    assert_eq!(c.device().xlat(), Some(false));
}
#[test]
fn disconnect_event_wins_over_start_reply() {
    let s = world();
    let (mut c, mut peer) = ready(&s);
    c.begin(&s, wds::Start, StartSettings::default()).unwrap();
    c.step(&mut peer, &s, &mut ignore).unwrap();
    Modem::link(&mut peer, wds::DISCONNECTED, false).unwrap();
    peer.incoming.swap(0, 1);
    let result = s.run(c.finish(&mut peer, &s, wds::Start, &mut ignore));
    assert!(matches!(result, Err(Error::Device(Fault::Disconnected))));
    assert_eq!(c.device().handle(), None);
    assert_eq!(c.state(), State::Ready);
}
#[test]
fn suspended_and_reconfigured_are_gated() {
    let s = world();
    let (mut c, mut peer) = online(&s);
    Modem::link(&mut peer, wds::SUSPENDED, false).unwrap();
    assert_eq!(c.step(&mut peer, &s, &mut ignore), Ok(Step::Notice));
    assert_eq!(c.device().network(), None);
    Modem::link(&mut peer, wds::CONNECTED, true).unwrap();
    c.step(&mut peer, &s, &mut ignore).unwrap();
    assert_eq!(c.state(), State::Linked);
    assert_eq!(c.device().network(), None);
    peer.service.mtu = Some(1400);
    let network = s
        .run(c.refresh(&mut peer, &s, &mut ignore))
        .unwrap()
        .unwrap();
    assert_eq!(network.mtu(), Some(1400));
    Modem::link(&mut peer, wds::DISCONNECTED, false).unwrap();
    c.step(&mut peer, &s, &mut ignore).unwrap();
    assert_eq!(c.state(), State::Ready);
    assert_eq!(c.device().handle(), None);
}
#[test]
fn concurrent_change_discards_older_settings_reply() {
    let s = world();
    let (mut c, mut peer) = online(&s);
    peer.post(
        wds::SettingsChanged,
        runtime::Changed {
            mask: Some(runtime::mask::MTU),
        },
    )
    .unwrap();
    let result = s.run(c.refresh(&mut peer, &s, &mut ignore));
    assert_eq!(result, Err(Error::Device(Fault::Changed)));
    assert_eq!(c.device().network(), None);
    s.run(c.refresh(&mut peer, &s, &mut ignore)).unwrap();
    peer.service.mtu = Some(10);
    assert_eq!(
        s.run(c.refresh(&mut peer, &s, &mut ignore)),
        Err(Error::Device(Fault::Network))
    );
    assert_eq!(c.state(), State::Linked);
}
#[test]
fn wrong_family_cannot_tear_down_this_client() {
    let s = world();
    let (mut c, mut peer) = online(&s);
    peer.post(
        wds::StatusChanged,
        wds::LinkChange {
            change: wds::Change {
                state: wds::DISCONNECTED,
                reconfigure: true,
            },
            family: Some(wds::IPV6),
            reason: None,
            detail: None,
            bearer: None,
            xlat: None,
            technology: None,
        },
    )
    .unwrap();
    c.step(&mut peer, &s, &mut ignore).unwrap();
    assert_eq!(c.state(), State::Online);
}
#[test]
fn blocked_stop_cancelled_on_disconnect() {
    let s = world();
    let (mut c, mut peer) = online(&s);
    let handle = c.device().handle().unwrap();
    c.begin(
        &s,
        wds::Stop,
        wds::StopSettings {
            handle,
            disable_autoconnect: None,
        },
    )
    .unwrap();
    peer.busy = 1;
    Modem::link(&mut peer, wds::DISCONNECTED, false).unwrap();
    assert_eq!(c.step(&mut peer, &s, &mut ignore), Ok(Step::Notice));
    assert!(c.step(&mut peer, &s, &mut ignore).is_err());
    c.cancel_unsent(&s).unwrap();
    c.stop(&s).unwrap();
    assert!(!peer.history.iter().any(|h| h.id == wds::Stop::ID));
}
#[test]
fn service_refusal_preserves_call_end_reason() {
    let s = world();
    let (mut c, mut peer) = ready(&s);
    let end = wds::End {
        reason: Some(18),
        detail: Some(wds::Reason {
            domain: 3,
            cause: -17,
        }),
    };
    peer.service.failure = Some(end);
    let result = s.run(c.activate(&mut peer, &s, StartSettings::default(), &mut ignore));
    assert_eq!(
        result,
        Err(Error::Device(Fault::Status(Status::failure(14))))
    );
    assert_eq!(c.device().end(), end);
    assert_eq!(c.state(), State::Ready);
    assert_eq!(c.device().handle(), None);
}
#[test]
fn abort_on_publication_keeps_original_transaction() {
    let s = world();
    let (mut c, mut peer) = ready(&s);
    peer.service.defer = true;
    let request = c.begin(&s, wds::Start, StartSettings::default()).unwrap();
    assert!(c.try_abort(&mut peer, &s).is_err());
    assert_eq!(c.step(&mut peer, &s, &mut ignore), Ok(Step::Sent));
    peer.busy = 1;
    assert_eq!(c.try_abort(&mut peer, &s), Ok(None));
    let abort = c.try_abort(&mut peer, &s).unwrap().unwrap();
    assert_eq!(abort.id, wds::Abort::ID);
    assert_eq!(c.side(), Some(abort));
    let mut side = None;
    c.step(&mut peer, &s, &mut |e| {
        if let Event::Abort(status) = e {
            side = Some(status);
        }
    })
    .unwrap();
    assert_eq!(side, Some(Status::OK));
    assert_eq!(c.pending(), Some(request));
    assert!(Modem::complete(&mut peer).unwrap());
    let reply = s
        .run(c.finish(&mut peer, &s, wds::Start, &mut ignore))
        .unwrap();
    assert!(matches!(reply,Reply::Rejected(f) if f.status.error==4));
    assert_eq!(c.state(), State::Ready);
    assert_eq!(c.device().handle(), None);
}
#[test]
fn dropped_start_future_resumes_once() {
    let s = world();
    let (mut c, mut peer) = ready(&s);
    peer.service.defer = true;
    assert!(
        s.run_within(
            ms(2),
            c.activate(&mut peer, &s, StartSettings::default(), &mut ignore),
        )
        .is_none()
    );
    assert!(c.pending().is_some());
    assert!(c.cancel_unsent(&s).is_err());
    assert!(Modem::complete(&mut peer).unwrap());
    assert!(matches!(
        s.run(c.finish(&mut peer, &s, wds::Start, &mut ignore)),
        Ok(Reply::Success(_))
    ));
    assert_eq!(c.device().handle(), Some(1));
    assert_eq!(
        peer.history
            .iter()
            .filter(|h| h.id == wds::Start::ID)
            .count(),
        1
    );
}
#[test]
fn timeout_retains_request_and_skips_stale_reply() {
    let s = world();
    let (mut c, mut peer) = ready(&s);
    peer.next = Mode::Stale;
    let mut seen = None;
    let result = s.run(
        c.activate(&mut peer, &s, StartSettings::default(), &mut |e| {
            if let Event::Other(m) = e {
                seen = Some(m.header);
            }
        }),
    );
    assert!(matches!(result, Err(Error::Timeout { .. })));
    let req = c.pending().unwrap();
    assert!(!seen.unwrap().matches(req));
    assert!(
        s.run(c.finish(&mut peer, &s, wds::GetStatus, &mut ignore))
            .is_err()
    );
    let mut b = vec![0; 32];
    let n = wds::Start
        .success(&mut b, req, wds::Started { handle: 1 })
        .unwrap();
    b.truncate(n);
    peer.incoming.push_back(b);
    s.run(c.finish(&mut peer, &s, wds::Start, &mut ignore))
        .unwrap();
    assert_eq!(peer.history.len(), 4);
    assert_eq!(c.state(), State::Linked);
}
#[test]
fn malformed_success_cannot_leave_session_reusable() {
    let s = world();
    let (mut c, mut peer) = ready(&s);
    let req = c.begin(&s, wds::Start, StartSettings::default()).unwrap();
    peer.next = Mode::Drop;
    c.step(&mut peer, &s, &mut ignore).unwrap();
    let mut bad = vec![0; 14];
    qmi::respond(&mut bad, req, Status::OK).unwrap();
    peer.incoming.push_back(bad);
    assert!(
        s.run(c.finish(&mut peer, &s, wds::Start, &mut ignore))
            .is_err()
    );
    assert_eq!(c.state(), State::Uncertain);
    assert!(c.begin(&s, wds::Reset, qmi::radio::Empty).is_err());
    assert!(c.step(&mut peer, &s, &mut ignore).is_err());
    assert!(c.stop(&s).is_err());
    assert!(c.begin(&s, wds::Start, StartSettings::default()).is_err());
    c.lost(&s);
    assert_eq!(c.state(), State::Failed);
    assert!(c.pending().is_none());
    c.rebind(&s).unwrap();
    assert_eq!(c.state(), State::Attached);
}
#[test]
fn partial_query_does_not_replace_snapshot() {
    let s = world();
    let (mut c, mut peer) = online(&s);
    let before = c.device().network();
    peer.service.mtu = Some(1300);
    let requested = runtime::Requested {
        mask: Some(runtime::mask::MTU),
    };
    let reply = s
        .run(c.execute(&mut peer, &s, wds::GetSettings, requested, &mut ignore))
        .unwrap();
    assert!(matches!(reply,Reply::Success(v) if v.mtu==Some(1300)));
    assert_eq!(c.device().network(), before);
}

#[test]
fn lease_change_cannot_reuse_completed_configuration() {
    let s = world();
    let (mut c, _) = ready(&s);
    let mut p = ipc_model::Boot::new(pair().1, 0);
    assert_eq!(
        s.run(c.configure(&mut p, &s, &mut ignore)),
        Err(Error::Gone)
    );
    assert_eq!(c.state(), State::Failed);
    assert_eq!(p.port.accesses, 0);
    assert!(c.interruption().primary.is_none());
    c.rebind(&s).unwrap();
    s.run(c.configure(&mut p, &s, &mut ignore)).unwrap();
    let n = p.port.accesses;
    s.run(c.configure(&mut p, &s, &mut ignore)).unwrap();
    assert_eq!(p.port.accesses, n);
    assert_eq!(p.port.history.len(), 3);
}

#[test]
fn lease_change_takes_precedence_over_an_invalidated_stop() {
    use ipc::qmi::Interrupted;
    let s = world();
    let (mut c, mut p) = online(&s);
    let key = c
        .begin(
            &s,
            wds::Stop,
            wds::StopSettings {
                handle: c.device().handle().unwrap(),
                disable_autoconnect: None,
            },
        )
        .unwrap();
    p.busy = 1;
    Modem::link(&mut p, wds::DISCONNECTED, false).unwrap();
    assert_eq!(c.step(&mut p, &s, &mut ignore), Ok(Step::Notice));
    let mut fresh = ipc_model::Boot::new(pair().1, 0);
    assert_eq!(c.step(&mut fresh, &s, &mut ignore), Err(Error::Gone));
    assert_eq!(fresh.port.accesses, 0);
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.interruption().primary, Some(Interrupted::Queued(key)));
}

#[test]
fn lease_change_discards_an_unconsumed_packet_handle() {
    use ipc::qmi::Interrupted;
    let s = world();
    let (mut c, mut p) = ready(&s);
    let key = c.begin(&s, wds::Start, StartSettings::default()).unwrap();
    for expected in [Step::Sent, Step::Reply] {
        assert_eq!(c.step(&mut p, &s, &mut ignore), Ok(expected));
    }
    let mut fresh = ipc_model::Boot::new(pair().1, 0);
    assert!(matches!(
        s.run(c.finish(&mut fresh, &s, wds::Start, &mut ignore)),
        Err(Error::Gone)
    ));
    assert_eq!(c.interruption().primary, Some(Interrupted::Replied(key)));
    assert_eq!(fresh.port.accesses, 0);
    assert_eq!(c.device().handle(), None);
}

#[test]
fn lease_change_revokes_network_before_cached_access_or_reactivation() {
    for query in [false, true] {
        let s = world();
        let (mut c, p) = online(&s);
        assert!(c.checked(&p, &s).unwrap().network().is_some());
        let mut next = ipc_model::Boot::new(pair().1, 0);
        if query {
            assert!(matches!(c.checked(&next, &s), Err(Error::Gone)));
        } else {
            assert_eq!(
                s.run(c.activate(&mut next, &s, StartSettings::default(), &mut ignore)),
                Err(Error::Gone)
            );
        }
        assert_eq!(next.port.accesses, 0);
        assert_eq!(c.device().network(), None);
        assert_eq!(c.device().handle(), None);
        assert!(c.interruption().primary.is_none());
    }
}
