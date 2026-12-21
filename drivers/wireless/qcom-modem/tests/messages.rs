//! Wireless messaging transport acknowledgements, storage and deferred results.
mod common;
use common::{call, client, host, pair, step};
use qcom_modem::{
    Error, Fault, Messages, Reply, State, Step, Wait,
    messages::{Delivery, Event, Ticket},
};
use qcom_modem_model::{Messages as Service, Mode, Model, Order};
use qmi::{
    packed::Sequence,
    radio::{Empty, Octets, Wide},
    wms::{self, extended as sms},
};

fn pdu() -> wms::Pdu<'static> {
    wms::Pdu {
        format: wms::POINT_TO_POINT,
        data: Octets(b"sample"),
    }
}
fn request() -> wms::Send<'static> {
    wms::Send {
        pdu: pdu(),
        dedicated: None,
        follow: None,
        timer: None,
        ims: Some(true),
    }
}
fn deferred() -> sms::Submission<'static> {
    sms::Submission {
        pdu: pdu(),
        dedicated: None,
        follow: None,
        timer: None,
        ims: Some(true),
        retry: None,
        previous: None,
        token: Some(42),
        link: None,
    }
}
fn delivery(transaction: u32, ack: u8) -> wms::Delivery<'static> {
    wms::Delivery {
        transfer: Some(wms::Transfer {
            transaction,
            ack,
            pdu: pdu(),
        }),
        ims: Some(true),
        ..Default::default()
    }
}
fn ticket(transaction: u32) -> Ticket {
    let (s, mut c, mut p) = pair::<Service>();
    p.post(wms::Incoming, delivery(transaction, wms::ACK))
        .unwrap();
    c.step(&mut p, &s, &mut |_| {}).unwrap();
    c.device().tickets().next().unwrap()
}
#[test]
fn queue_capacity_duplicates_and_recovery() {
    let s = host();
    let mut c = client(Messages::<1>::default());
    let mut p = Model::<Service>::default();
    for (t, ack, expected) in [
        (9, wms::NO_ACK, Delivery::NoAck),
        (7, wms::ACK, Delivery::Queued(ticket(7))),
        (7, wms::ACK, Delivery::Repeated(ticket(7))),
        (8, wms::ACK, Delivery::Full(ticket(8))),
    ] {
        p.post(wms::Incoming, delivery(t, ack)).unwrap();
        let mut got = None;
        c.step(&mut p, &s, &mut |e| {
            if let Event::Incoming(v, d) = e {
                assert_eq!(v.transfer.unwrap().pdu.data.0, b"sample");
                got = Some(d);
            }
        })
        .unwrap();
        assert_eq!(got, Some(expected));
    }
    assert!(c.stop(&s).is_err());
    assert!(c.begin(&s, wms::Reset, Empty).is_err());
    assert!(
        c.begin(&s, sms::Bind, sms::Subscription { subscription: 0 })
            .is_err()
    );
    assert!(
        c.begin(&s, wms::Acknowledge, ticket(8).reply(true))
            .is_err()
    );
    call(&s, &mut p, &mut c, wms::Acknowledge, ticket(7).reply(true));
    assert!(c.device().acknowledged().unwrap().accepted());
    assert_eq!(c.admit(&s, ticket(8)).unwrap(), Delivery::Queued(ticket(8)));
    let mut negative = ticket(8).reply(false);
    negative.gsm = Some(wms::GsmError {
        relay: 6,
        transport: 8,
    });
    call(&s, &mut p, &mut c, wms::Acknowledge, negative);
    assert_eq!(p.state().receipts.len(), 2);
    assert!(!p.state().receipts[1].success);
    c.stop(&s).unwrap();
}

#[test]
fn no_implicit_ack_after_transport_or_network_refusal() {
    let (s, mut c, mut p) = pair::<Service>();
    let ack = ticket(3).reply(true);
    c.admit(&s, ticket(3)).unwrap();
    c.begin(&s, wms::Acknowledge, ack).unwrap();
    c.cancel_unsent(&s).unwrap();
    p.peer.next = Mode::Reject(qmi::code::NETWORK_NOT_READY);
    assert!(matches!(
        s.run(c.execute(&mut p, &s, wms::Acknowledge, ack, &mut |_| {})),
        Ok(Reply::Rejected(_))
    ));
    assert_eq!(c.device().tickets().next(), Some(ticket(3)));
    assert_eq!(p.state().receipts.len(), 0);
    p.state_mut().failure = Some(0);
    call(&s, &mut p, &mut c, wms::Acknowledge, ack);
    assert!(!c.device().acknowledged().unwrap().accepted());
    assert_eq!(c.device().tickets().next(), Some(ticket(3)));
    p.state_mut().failure = None;
    let action = sms::Acknowledgement {
        receipt: ack.receipt,
        cdma: None,
        gsm: None,
        ims: ack.ims,
        token: Some(4),
    };
    p.order = Order::Early;
    let mut got = false;
    s.run(c.execute(&mut p, &s, sms::Acknowledge, action, &mut |e| {
        if let Event::Acknowledged(result) = e {
            got = result.accepted();
        }
    }))
    .unwrap();
    assert!(got);
    assert_eq!(c.device().tickets().count(), 0);
    c.stop(&s).unwrap();
}

#[test]
fn receipt_can_complete_before_an_unrelated_submit_reply() {
    let (s, mut c, mut p) = pair::<Service>();
    p.post(wms::Incoming, delivery(91, wms::ACK)).unwrap();
    c.begin(&s, wms::Submit, request()).unwrap();
    assert_eq!(step(&s, &mut p, &mut c), Step::Sent);
    assert_eq!(step(&s, &mut p, &mut c), Step::Notice);
    let request = p.peer.incoming.pop_front().unwrap();
    let ack = ticket(91).reply(true);
    p.peer.busy = 1;
    assert_eq!(c.acknowledge(&mut p, &s, ack).unwrap(), None);
    let side = c.acknowledge(&mut p, &s, ack).unwrap().unwrap();
    assert_ne!(side.transaction, c.pending().unwrap().transaction);
    assert!(c.acknowledge(&mut p, &s, ack).is_err());
    assert_eq!(step(&s, &mut p, &mut c), Step::Notice);
    assert_eq!(c.side(), None);
    assert_eq!(c.device().tickets().count(), 0);
    p.peer.incoming.push_back(request);
    s.run(c.finish(&mut p, &s, wms::Submit, &mut |_| {}))
        .unwrap();
    assert_eq!(c.device().submission().unwrap().id, Some(0));
    c.stop(&s).unwrap();
}

#[test]
fn corrupt_matched_secondary_reply_blocks_replay() {
    let (s, mut c, mut p) = pair::<Service>();
    c.admit(&s, ticket(8)).unwrap();
    let ack = ticket(8).reply(true);
    c.acknowledge(&mut p, &s, ack).unwrap().unwrap();
    // The QMI header and TLV boundaries remain valid. Only the status field is absent.
    p.peer.incoming.front_mut().unwrap()[7] = 99;
    assert!(matches!(
        c.step(&mut p, &s, &mut |_| {}),
        Err(Error::Device(Fault::Frame(_)))
    ));
    assert_eq!(c.state(), State::Uncertain);
    assert!(c.acknowledge(&mut p, &s, ack).is_err());
    assert_eq!(p.state().receipts.len(), 1);
    c.lost(&s);
    c.rebind(&s).unwrap();
    assert_eq!(c.device().tickets().count(), 0);
}

#[test]
fn resend_needs_a_distinct_request_and_original_reference() {
    let (s, mut c, mut p) = pair::<Service>();
    let mut input = deferred();
    input.retry = Some(true);
    assert!(c.begin(&s, sms::Submit, input).is_err());
    input.previous = Some(74);
    p.state_mut().reference = u16::MAX;
    p.order = Order::Hold;
    call(&s, &mut p, &mut c, sms::Submit, input);
    assert!(c.begin(&s, sms::Submit, input).is_err());
    assert!(matches!(
        s.run(c.drain(&mut p, &s, &mut |_| {})),
        Err(Error::Timeout {
            waiting_for: Wait::Deferred,
            ..
        })
    ));
    assert_eq!(p.peer.history.len(), 1);
    p.post(
        sms::Submitted,
        sms::Outcome {
            result: 0,
            id: Some(3),
            cdma: None,
            class: None,
            gsm: None,
            failure: None,
            cause: None,
            alpha: None,
            token: None,
        },
    )
    .unwrap();
    let mut stale = false;
    c.step(&mut p, &s, &mut |e| stale = matches!(e, Event::Stale(_)))
        .unwrap();
    assert!(stale);
    assert!(c.device().pending().is_some());
    p.release();
    s.run(c.drain(&mut p, &s, &mut |_| {})).unwrap();
    assert_eq!(c.device().submission().unwrap().id, Some(u16::MAX));
    p.state_mut().result = 31;
    p.order = Order::Early;
    input.token = Some(43);
    call(&s, &mut p, &mut c, sms::Submit, input);
    assert_eq!(
        c.device().outcome().unwrap().check(),
        Err(Error::Device(Fault::Deferred(31)))
    );
    assert_eq!(c.device().submission().unwrap().id, None);
    assert_eq!(p.state().reference, 0);
}

#[test]
fn invalid_transfer_or_receipt_does_not_change_the_queue() {
    let (s, mut c, mut p) = pair::<Service>();
    for v in [
        delivery(4, 2),
        wms::Delivery {
            mode: Some(3),
            ..delivery(4, wms::ACK)
        },
    ] {
        p.post(wms::Incoming, v).unwrap();
        assert!(c.step(&mut p, &s, &mut |_| {}).is_err());
        assert_eq!(c.device().tickets().count(), 0);
    }
    c.admit(&s, ticket(4)).unwrap();
    let mut ack = ticket(4).reply(true);
    ack.gsm = Some(wms::GsmError {
        relay: 4,
        transport: 1,
    });
    assert!(c.begin(&s, wms::Acknowledge, ack).is_err());
    ack.gsm = None;
    ack.ims = None;
    assert!(c.begin(&s, wms::Acknowledge, ack).is_err());
    assert!(
        c.admit(&s, {
            let mut bad = ticket(7);
            bad.protocol = 3;
            bad
        })
        .is_err()
    );
    c.lost(&s);
    assert_eq!(c.device().tickets().count(), 0);
}

#[test]
fn message_store_tag_filter_forward_and_delete() {
    let (s, mut c, mut p) = pair::<Service>();
    let query = sms::Storage {
        storage: 1,
        mode: None,
    };
    let capacity = call(&s, &mut p, &mut c, sms::GetCapacity, query);
    let save = wms::Save {
        message: wms::Stored {
            storage: 1,
            pdu: pdu(),
        },
    };
    let index = call(&s, &mut p, &mut c, wms::Write, save).index;
    assert_eq!(
        call(&s, &mut p, &mut c, sms::GetCapacity, query).free,
        Some(capacity.max - 1)
    );
    let location = wms::Location { storage: 1, index };
    call(
        &s,
        &mut p,
        &mut c,
        wms::SetTag,
        wms::Tag {
            change: wms::Change { location, tag: 2 },
            mode: None,
        },
    );
    let list = call(
        &s,
        &mut p,
        &mut c,
        wms::ListMessages,
        wms::Filter {
            storage: 1,
            tag: Some(2),
            mode: None,
        },
    );
    assert_eq!(
        list.entries.0.iter().collect::<Vec<_>>(),
        [wms::Entry { index, tag: 2 }]
    );
    let read = wms::Read {
        location,
        mode: None,
        ims: Some(true),
    };
    let row = call(&s, &mut p, &mut c, wms::ReadRaw, read).message;
    assert_eq!(row.tag, 2);
    assert_eq!(row.pdu.data.0, b"sample");
    let source = wms::Source { location, mode: 1 };
    let first = call(
        &s,
        &mut p,
        &mut c,
        wms::SendStored,
        wms::Resend { source, ims: None },
    )
    .id;
    call(
        &s,
        &mut p,
        &mut c,
        sms::SendStored,
        sms::Saved {
            source,
            ims: None,
            token: Some(8),
        },
    );
    s.run(c.drain(&mut p, &s, &mut |_| {})).unwrap();
    assert_ne!(first, c.device().submission().unwrap().id);
    call(
        &s,
        &mut p,
        &mut c,
        wms::Delete,
        wms::Removal {
            storage: 1,
            index: None,
            tag: Some(2),
            mode: None,
        },
    );
    assert!(matches!(
        s.run(c.execute(&mut p, &s, wms::ReadRaw, read, &mut |_| {})),
        Ok(Reply::Rejected(_))
    ));
}

#[test]
fn service_center_parameters_waiting_and_routes() {
    let (s, mut c, mut p) = pair::<Service>();
    let configure = wms::Reports {
        waiting: Some(true),
        ..Default::default()
    };
    call(&s, &mut p, &mut c, wms::Configure, configure);
    call(
        &s,
        &mut p,
        &mut c,
        sms::SetWaiting,
        sms::Waiting {
            counts: Sequence::new(&[sms::Count {
                kind: 0,
                active: true,
                count: 3,
            }]),
        },
    );
    let mut count = None;
    c.step(&mut p, &s, &mut |e| {
        if let Event::Waiting(v) = e {
            count = v.counts.iter().next().map(|n| n.count);
        }
    })
    .unwrap();
    assert_eq!(count, Some(3));
    call(
        &s,
        &mut p,
        &mut c,
        sms::SetCenter,
        sms::ChangeCenter {
            digits: b"mock",
            kind: Some(b"129"),
        },
    );
    let mut changed = false;
    c.step(&mut p, &s, &mut |e| {
        if let Event::Center(v) = e {
            changed = v.address.kind == *b"129";
        }
    })
    .unwrap();
    assert!(changed);
    assert_eq!(
        call(&s, &mut p, &mut c, sms::GetCenter, Empty)
            .address
            .digits
            .0,
        b"mock"
    );
    call(
        &s,
        &mut p,
        &mut c,
        sms::SetParameters,
        sms::Update {
            mode: 1,
            protocol: Some(4),
            destination: Some(Octets(b"test")),
            ..Default::default()
        },
    );
    let params = call(
        &s,
        &mut p,
        &mut c,
        sms::GetParameters,
        wms::Mode { mode: 1 },
    );
    assert_eq!(params.protocol, Some(4));
    assert_eq!(params.destination.unwrap().0, b"test");
    let route = wms::Route {
        kind: 0,
        class: 1,
        storage: 2,
        action: 2,
    };
    call(
        &s,
        &mut p,
        &mut c,
        wms::SetRoutes,
        wms::Routes {
            routes: Wide(Sequence::new(&[route])),
            reports: Some(3),
        },
    );
    let routes = call(&s, &mut p, &mut c, wms::GetRoutes, Empty);
    assert_eq!(routes.routes.0.iter().next(), Some(route));
    assert_eq!(routes.reports, Some(3));
}

#[test]
fn broadcast_channel_content_and_radio_separation() {
    let (s, mut c, mut p) = pair::<Service>();
    call(
        &s,
        &mut p,
        &mut c,
        wms::Register,
        wms::Registration {
            channels: Some(true),
            ..Default::default()
        },
    );
    let range = wms::Range {
        first: 40,
        last: 60,
        selected: true,
    };
    assert!(
        c.begin(
            &s,
            wms::SetChannels,
            wms::Channels {
                mode: 1,
                channels: Some(Wide(Sequence::new(&[wms::Range { first: 61, ..range }]))),
                categories: None
            }
        )
        .is_err()
    );
    call(
        &s,
        &mut p,
        &mut c,
        wms::SetChannels,
        wms::Channels {
            mode: 1,
            channels: Some(Wide(Sequence::new(&[range]))),
            categories: None,
        },
    );
    step(&s, &mut p, &mut c);
    call(
        &s,
        &mut p,
        &mut c,
        wms::Activate,
        wms::Broadcast {
            activation: wms::Activation {
                mode: 1,
                enabled: true,
            },
            unfiltered: None,
        },
    );
    let mut active = false;
    c.step(&mut p, &s, &mut |e| {
        if let Event::Broadcast(v) = e {
            active = v.state.unwrap().enabled;
        }
    })
    .unwrap();
    assert!(active);
    let state = call(&s, &mut p, &mut c, wms::GetChannels, wms::Mode { mode: 1 })
        .state
        .unwrap();
    assert_eq!(state.channels.0.iter().next(), Some(range));
    let cat = sms::Category {
        category: 7,
        language: 9,
        selected: true,
    };
    call(
        &s,
        &mut p,
        &mut c,
        wms::SetChannels,
        wms::Channels {
            mode: 0,
            categories: Some(Wide(Sequence::new(&[cat]))),
            channels: None,
        },
    );
    let state = call(&s, &mut p, &mut c, wms::GetChannels, wms::Mode { mode: 0 })
        .cdma
        .unwrap();
    assert_eq!(state.categories.0.iter().next(), Some(cat));
    assert!(!state.enabled);
}

#[test]
fn status_indications_win_over_earlier_queries() {
    let (s, mut c, mut p) = pair::<Service>();
    call(
        &s,
        &mut p,
        &mut c,
        sms::Bind,
        sms::Subscription { subscription: 1 },
    );
    call(
        &s,
        &mut p,
        &mut c,
        sms::SetPrimary,
        sms::Selection { primary: true },
    );
    assert_eq!(c.device().binding(), Some(1));
    assert_eq!(c.device().primary(), Some(true));
    p.state_mut().ready.ready = Some(0);
    p.post(sms::Ready, sms::Status { ready: 3 }).unwrap();
    assert_eq!(
        call(&s, &mut p, &mut c, sms::GetReady, Empty).ready,
        Some(0)
    );
    assert_eq!(c.device().ready(), Some(3));
    p.post(wms::RegistrationChanged, wms::Transport { status: 2 })
        .unwrap();
    call(&s, &mut p, &mut c, wms::GetRegistration, Empty);
    assert_eq!(c.device().registration(), Some(2));
    p.post(
        sms::LayerChanged,
        sms::TransportEvent {
            registered: true,
            bearer: Some(sms::Bearer {
                kind: 1,
                capability: 1,
            }),
        },
    )
    .unwrap();
    call(&s, &mut p, &mut c, sms::GetLayer, Empty);
    assert_eq!(c.device().layer().registered, Some(true));
    call(&s, &mut p, &mut c, wms::Reset, Empty);
    assert_eq!(c.device().primary(), None);
    assert_eq!(c.device().layer().bearer, None);
}

#[test]
fn incoming_ack_blocks_teardown_while_reset_is_being_sent() {
    let (s, mut c, mut p) = pair::<Service>();
    p.post(wms::Incoming, delivery(8, wms::ACK)).unwrap();
    let conflict = s.run(c.execute(&mut p, &s, wms::Reset, Empty, &mut |_| {}));
    assert!(matches!(conflict, Err(Error::Device(Fault::Conflict))));
    assert_eq!(c.state(), State::Uncertain);
    assert_eq!(c.device().tickets().next(), Some(ticket(8)));
}

#[test]
fn subscription_change_rejects_previous_overflow_ticket() {
    let s = host();
    let mut c = client(Messages::<0>::default());
    let mut p = Model::<Service>::default();
    let mut retained = None;
    p.post(wms::Incoming, delivery(88, wms::ACK)).unwrap();
    c.step(&mut p, &s, &mut |e| {
        if let Event::Incoming(_, Delivery::Full(t)) = e {
            retained = Some(t);
        }
    })
    .unwrap();
    let retained = retained.unwrap();
    assert_eq!(c.admit(&s, retained), Ok(Delivery::Full(retained)));
    call(
        &s,
        &mut p,
        &mut c,
        sms::Bind,
        sms::Subscription { subscription: 1 },
    );
    assert_eq!(c.admit(&s, retained), Err(Error::Device(Fault::Changed)));
    assert_eq!(c.device().binding(), Some(1));
}

#[test]
fn same_number_after_node_restart_cannot_acknowledge_stale_delivery() {
    run_recovery(qcom_qrtr_model::fixture::Restart::Peer);
}
#[test]
fn glink_reboot_with_identical_router_addresses() {
    run_recovery(qcom_qrtr_model::fixture::Restart::Transport);
}
fn run_recovery(mode: qcom_qrtr_model::fixture::Restart) {
    use ipc::qmi::radio::Interrupted;
    use qcom_qrtr_model::fixture::{self, Phase, kind};
    use qmi::radio::Method;
    let accesses = fixture::sweep(&async |s, plan| {
        let mut c = client(Messages::<1>::default());
        let mut queued: Option<Ticket> = None;
        let mut deferred = None;
        let mut prior = None;
        fixture::restart(
            s,
            plan,
            qcom_modem::address::<Messages<1>>(2, 5).unwrap(),
            mode,
            |fresh| {
                let mut peer = Model::<Service>::default();
                move |raw| {
                    let header = qmi::Message::parse(raw).unwrap().header;
                    if header.id == wms::Configure::ID {
                        peer.post(wms::Incoming, delivery(42, wms::ACK)).unwrap();
                        peer.post(wms::Incoming, delivery(43, wms::ACK)).unwrap();
                    }
                    peer.process(raw).unwrap();
                    if !fresh && header.id == wms::Acknowledge::ID {
                        return Vec::new();
                    }
                    peer.peer.incoming.drain(..).collect()
                }
            },
            async |phase, p| {
                if phase.interrupted() {
                    assert_eq!(c.drain(p, s, &mut |_| {}).await, Err(Error::Gone));
                    assert_eq!(c.state(), State::Failed);
                    assert_eq!(c.device().tickets().count(), 0);
                    assert_eq!(c.device().reports().enabled, None);
                    assert_eq!(c.interruption().side, prior.map(Interrupted::Waiting));
                    return Ok(());
                }
                if phase == Phase::After {
                    c.rebind(s).map_err(kind)?;
                }
                let mut full = None;
                let reports = wms::Reports {
                    enabled: Some(true),
                    ..Default::default()
                };
                c.execute(p, s, wms::Configure, reports, &mut |e| {
                    if let Event::Incoming(_, Delivery::Full(t)) = e {
                        full = Some(t);
                    }
                })
                .await
                .map_err(kind)?;
                assert_eq!(c.device().reports().enabled, Some(true));
                let now = c.device().tickets().next().unwrap();
                let overflow = full.unwrap();
                if phase == Phase::After {
                    let old = queued.unwrap();
                    assert_eq!(now.transaction, old.transaction);
                    assert_ne!(now, old);
                    assert!(matches!(
                        c.device().reply(old, true),
                        Err(Error::Device(Fault::Changed))
                    ));
                    assert_eq!(
                        c.admit(s, deferred.unwrap()),
                        Err(Error::Device(Fault::Changed))
                    );
                }
                let reply = c.device().reply(now, true).map_err(kind)?;
                let sent = c.acknowledge(p, s, reply).map_err(kind)?.unwrap();
                if phase == Phase::Before {
                    queued = Some(now);
                    deferred = Some(overflow);
                    prior = Some(sent);
                    return Ok(());
                }
                assert_ne!(Some(sent), prior);
                c.drain(p, s, &mut |_| {}).await.map_err(kind)?;
                assert_eq!(c.admit(s, overflow), Ok(Delivery::Queued(overflow)));
                let ack = c.device().reply(overflow, true).map_err(kind)?;
                c.execute(p, s, wms::Acknowledge, ack, &mut |_| {})
                    .await
                    .map_err(kind)?;
                c.stop(s).map_err(kind)
            },
        )
        .await
    });
    println!("{mode:?} WMS restart {accesses}");
    assert!(accesses > 70);
}
