//! Directory paging, readiness and update races.
mod common;
use common::{Client, Host, call, client, host, pair, step};
use qcom_modem::{Error, Fault, Invalid, Phonebook, Reply, State, Step, phonebook::Event};
use qcom_modem_model::{Model, Order, Phonebook as Service};
use qmi::{
    packed::Sequence,
    pbm::{self, records as r},
    radio::{Empty, Method, Octets},
};
const BOOK: pbm::Phonebook = pbm::Phonebook {
    session: 0,
    kind: 1,
};
const QUERY: pbm::Query = pbm::Query { phonebook: BOOK };
fn name() -> r::Name<'static> {
    r::Name::new(b"X\0Y\0").unwrap()
}
fn row(id: u16) -> r::Record<'static> {
    r::Record {
        id,
        name: name(),
        number: r::Address {
            kind: 0,
            plan: 1,
            digits: Octets(b"mock"),
        },
    }
}
fn write(id: u16) -> r::Write<'static> {
    r::Write {
        entry: r::Entry {
            phonebook: BOOK,
            record: row(id),
        },
        second: None,
        numbers: None,
        groups: None,
        emails: None,
    }
}
fn span(first: u16, last: u16) -> r::Range {
    r::Range {
        span: r::Span {
            phonebook: BOOK,
            first,
            last,
        },
    }
}
fn records<'a>(sequence: u16, rows: &'a [r::Record<'a>]) -> r::Rows<'a> {
    r::Rows {
        batch: r::Batch {
            sequence,
            phonebook: BOOK,
            records: Sequence::new(rows),
        },
        names: None,
        numbers: None,
        groups: None,
        emails: None,
        visibility: None,
    }
}
fn directory() -> (Host, Client<Phonebook>, Model<Service>) {
    let (s, mut c, mut p) = pair::<Service>();
    for id in [7, 2, 6, 8, 4] {
        assert_eq!(
            call(&s, &mut p, &mut c, r::WriteRecord, write(id)).id,
            Some(id)
        );
    }
    (s, c, p)
}

#[test]
fn paged_snapshot_handles_wrap_and_auxiliary_columns() {
    let (s, mut c, mut p) = directory();
    p.state_mut().sequence = u16::MAX;
    p.state_mut().rows = 2;
    let extra = r::Additional {
        number: row(1).number,
        tag: 8,
    };
    call(
        &s,
        &mut p,
        &mut c,
        r::WriteRecord,
        r::Write {
            second: Some(name()),
            numbers: Some(Sequence::new(&[extra])),
            groups: Some(Octets(&[4, 5])),
            emails: Some(Sequence::new(&[name()])),
            ..write(4)
        },
    );
    assert_eq!(call(&s, &mut p, &mut c, r::Read, span(1, 8)).count, Some(5));
    assert_eq!(c.state(), State::Active);
    let mut indices = Vec::new();
    let mut sequences = Vec::new();
    s.run(c.drain(&mut p, &s, &mut |e| {
        if let Event::Rows(v, progress) = e {
            indices.extend(v.batch.records.iter().map(|row| row.id));
            sequences.push(v.batch.sequence);
            assert_eq!(usize::from(progress.delivered), indices.len());
            if sequences.len() == 1 {
                let alias = v.names.unwrap().iter().next().unwrap();
                assert_eq!(alias.id, 4);
                assert_eq!(alias.name.units().collect::<Vec<_>>(), [88, 89]);
                assert_eq!(
                    v.numbers
                        .unwrap()
                        .iter()
                        .next()
                        .unwrap()
                        .entries
                        .iter()
                        .next()
                        .unwrap()
                        .tag,
                    8
                );
                assert_eq!(
                    v.emails
                        .unwrap()
                        .iter()
                        .next()
                        .unwrap()
                        .addresses
                        .iter()
                        .next()
                        .unwrap()
                        .bytes(),
                    b"X\0Y\0"
                );
                assert_eq!(v.groups.unwrap().iter().next().unwrap().groups.0, [4, 5]);
            }
        }
    }))
    .unwrap();
    assert_eq!(sequences, [u16::MAX, 0, 1]);
    assert_eq!(indices, [2, 4, 6, 7, 8]);
    assert_eq!(c.device().progress().unwrap().result(), Some(Ok(5)));
    c.stop(&s).unwrap();
}

#[test]
fn response_can_follow_all_rows_or_report_an_empty_selection() {
    let (s, mut c, mut p) = directory();
    p.order = Order::Early;
    let mut count = 0;
    s.run(c.execute(&mut p, &s, r::Read, span(4, 7), &mut |e| {
        if let Event::Rows(v, progress) = e {
            assert_eq!(progress.expected, None);
            count += v.batch.records.len();
        }
    }))
    .unwrap();
    assert_eq!(count, 3);
    assert_eq!(c.device().progress().unwrap().result(), Some(Ok(3)));
    call(&s, &mut p, &mut c, r::Read, span(11, 31));
    assert_eq!(c.device().progress().unwrap().result(), Some(Ok(0)));
    assert_eq!(step(&s, &mut p, &mut c), Step::Idle);
}

#[test]
fn stale_gap_duplicate_and_out_of_range_rows_do_not_consume_progress() {
    let (s, mut c, mut p) = directory();
    p.order = Order::Drop;
    call(&s, &mut p, &mut c, r::Read, span(1, 4));
    p.post(r::Records, records(10, &[row(1)])).unwrap();
    step(&s, &mut p, &mut c);
    let previous = c.device().progress();
    let mut stale = 0;
    for seq in [10, 12] {
        p.post(r::Records, records(seq, &[row(2)])).unwrap();
        c.step(&mut p, &s, &mut |e| {
            if matches!(e, Event::Stale(_)) {
                stale += 1;
            }
        })
        .unwrap();
    }
    assert_eq!(stale, 2);
    for rows in [
        &[row(0)][..],
        &[row(1)],
        &[row(3), row(3)],
        &[row(2), row(3)],
        &[row(5)],
        &[],
    ] {
        p.post(r::Records, records(11, rows)).unwrap();
        assert!(c.step(&mut p, &s, &mut |_| {}).is_err());
        assert_eq!(c.device().progress(), previous);
    }
    p.post(
        r::Records,
        r::Rows {
            names: Some(Sequence::new(&[r::Alias {
                id: 4,
                name: name(),
            }])),
            ..records(11, &[row(2)])
        },
    )
    .unwrap();
    assert!(c.step(&mut p, &s, &mut |_| {}).is_err());
    p.post(r::Records, records(11, &[row(2)])).unwrap();
    s.run(c.drain(&mut p, &s, &mut |_| {})).unwrap();
    assert_eq!(c.device().progress().unwrap().result(), Some(Ok(2)));
}

#[test]
fn unreconciled_paging_prevents_new_reads_without_replaying_the_request() {
    let (s, mut c, mut p) = directory();
    p.order = Order::Hold;
    call(&s, &mut p, &mut c, r::Read, span(1, 6));
    let sent = p.peer.history.len();
    assert!(matches!(
        s.run(c.drain(&mut p, &s, &mut |_| {})),
        Err(Error::Timeout { .. })
    ));
    assert!(c.begin(&s, r::Read, span(3, 6)).is_err());
    assert!(c.stop(&s).is_err());
    assert_eq!(sent, p.peer.history.len());
    p.post(
        r::Changed,
        r::Update {
            change: r::Change {
                phonebook: BOOK,
                id: 9,
                operation: 2,
            },
        },
    )
    .unwrap();
    step(&s, &mut p, &mut c);
    assert!(!c.device().progress().unwrap().changed);
    p.post(
        r::Changed,
        r::Update {
            change: r::Change {
                phonebook: BOOK,
                id: 2,
                operation: 3,
            },
        },
    )
    .unwrap();
    p.release();
    s.run(c.drain(&mut p, &s, &mut |_| {})).unwrap();
    assert_eq!(
        c.device().progress().unwrap().result(),
        Some(Err(Error::Device(Fault::Changed)))
    );
    c.stop(&s).unwrap();
}

#[test]
fn refresh_and_initialization_invalidate_state_without_user_records() {
    let (s, mut c, mut p) = directory();
    let all = pbm::Phonebook { kind: 7, ..BOOK };
    p.post(
        r::AllReady,
        r::Available {
            sessions: Sequence::new(&[all]),
        },
    )
    .unwrap();
    step(&s, &mut p, &mut c);
    assert_eq!(c.device().ready(all), Some(true));
    let status = |value| r::Refreshing {
        status: r::Status {
            phonebook: BOOK,
            value,
        },
    };
    p.post(r::Refresh, status(r::REFRESH_START)).unwrap();
    call(&s, &mut p, &mut c, r::GetState, QUERY);
    assert_eq!(c.device().ready(BOOK), Some(false));
    assert_eq!(
        c.device().ready(pbm::Phonebook { kind: 2, ..BOOK }),
        Some(true)
    );
    p.post(r::Refresh, status(r::REFRESH_END)).unwrap();
    step(&s, &mut p, &mut c);
    assert_eq!(c.device().ready(BOOK), None);
    p.post(r::Ready, QUERY).unwrap();
    step(&s, &mut p, &mut c);
    assert_eq!(c.device().ready(BOOK), Some(true));
    p.order = Order::Hold;
    call(&s, &mut p, &mut c, r::Read, span(1, 6));
    p.post(r::SimReady, r::Initialized { slot: 0 }).unwrap();
    p.release();
    s.run(c.drain(&mut p, &s, &mut |_| {})).unwrap();
    assert_eq!(c.device().ready(BOOK), None);
    assert!(c.device().progress().unwrap().changed);
}

#[test]
fn one_based_positions_search_and_capacity() {
    let (s, mut c, mut p) = directory();
    let cap = call(&s, &mut p, &mut c, pbm::GetCapabilities, QUERY)
        .basic
        .unwrap()
        .capacity;
    assert_eq!(cap.used, 5);
    let all = call(&s, &mut p, &mut c, pbm::GetAll, Empty);
    assert_eq!(
        all.books
            .unwrap()
            .iter()
            .next()
            .unwrap()
            .books
            .iter()
            .next()
            .unwrap()
            .used,
        5
    );
    let select = |id| r::Selection {
        key: r::Key {
            phonebook: BOOK,
            id,
        },
    };
    assert_eq!(call(&s, &mut p, &mut c, r::Next, select(2)).id, Some(4));
    assert_eq!(call(&s, &mut p, &mut c, r::NextFree, select(2)).id, Some(3));
    let id = call(&s, &mut p, &mut c, r::WriteRecord, write(0))
        .id
        .unwrap();
    assert_eq!(id, 1);
    let query = r::Search {
        phonebook: BOOK,
        name: Some(name()),
        number: Some(Octets(b"mock")),
    };
    let ids = call(&s, &mut p, &mut c, r::Find, query).ids.unwrap();
    assert_eq!(ids.0.iter().collect::<Vec<_>>(), [1, 2, 4, 6, 7, 8]);
    call(&s, &mut p, &mut c, r::Delete, select(4));
    assert_eq!(call(&s, &mut p, &mut c, r::Next, select(2)).id, Some(6));
    p.state_mut().status = 3;
    assert!(matches!(
        s.run(c.execute(&mut p, &s, r::Read, span(1, 8), &mut |_| {})),
        Ok(Reply::Rejected(_))
    ));
    assert_eq!(c.device().progress(), None);
}

#[test]
fn distinct_group_and_label_encoding_and_notifications() {
    let (s, mut c, mut p) = pair::<Service>();
    let mask = r::GROUPS | r::LABELS;
    call(
        &s,
        &mut p,
        &mut c,
        r::Bind,
        r::Subscription {
            subscription: Some(1),
        },
    );
    call(
        &s,
        &mut p,
        &mut c,
        pbm::Register,
        pbm::Registration { mask },
    );
    assert_eq!(c.device().subscriptions(), mask);
    assert_eq!(c.device().binding(), Some(1));
    let edit = |operation| r::Edit {
        operation,
        session: 0,
        label: r::Label {
            id: 4,
            name: name(),
        },
    };
    let label = r::ChangeLabel {
        edit: Some(edit(0)),
    };
    assert_eq!(
        call(&s, &mut p, &mut c, r::SetLabel, label)
            .label
            .unwrap()
            .id,
        4
    );
    let mut op = 0;
    c.step(&mut p, &s, &mut |e| {
        if let Event::Label(v) = e {
            op = v.edit.operation;
        }
    })
    .unwrap();
    assert_eq!(op, 1);
    let catalog = call(&s, &mut p, &mut c, r::GetLabels, Empty);
    assert_eq!(
        catalog
            .sessions
            .unwrap()
            .iter()
            .next()
            .unwrap()
            .labels
            .iter()
            .next()
            .unwrap()
            .id,
        4
    );
    assert!(
        c.begin(&s, r::SetGroup, r::ChangeGroup { edit: edit(0) })
            .is_err()
    );
    call(
        &s,
        &mut p,
        &mut c,
        r::SetGroup,
        r::ChangeGroup { edit: edit(1) },
    );
    step(&s, &mut p, &mut c);
    call(
        &s,
        &mut p,
        &mut c,
        r::SetGroup,
        r::ChangeGroup { edit: edit(3) },
    );
    let groups = call(&s, &mut p, &mut c, r::GetGroups, Empty);
    assert_eq!(
        groups.sessions.unwrap().iter().next().unwrap().labels.len(),
        0
    );
}

#[test]
fn service_number_directory_exposes_the_source_as_received() {
    let (s, mut c, mut p) = pair::<Service>();
    p.state_mut().entries.push(b"device".to_vec());
    let current = call(&s, &mut p, &mut c, pbm::GetEmergency, Empty);
    assert_eq!(current.fixed.unwrap().iter().next().unwrap().0, b"device");
    p.post(
        r::EmergencyChanged,
        r::Emergency {
            fixed: Sequence::new(&[]),
            saved: Some(Sequence::new(&[Octets(b"state")])),
            cards: None,
            networks: None,
            extra_fixed: None,
            extra_saved: None,
        },
    )
    .unwrap();
    let mut received = false;
    c.step(&mut p, &s, &mut |e| {
        if let Event::Emergency(v) = e {
            received = v.saved.unwrap().iter().next().unwrap().0 == b"state";
        }
    })
    .unwrap();
    assert!(received);
}

#[test]
fn read_response_must_cover_any_already_delivered_rows() {
    let (s, mut c, mut p) = directory();
    p.order = Order::Early;
    let request = c.begin(&s, r::Read, span(1, 2)).unwrap();
    step(&s, &mut p, &mut c);
    step(&s, &mut p, &mut c);
    let bad = p.peer.incoming.front_mut().unwrap();
    let n = r::Read
        .success(bad, request, r::Count { count: Some(0) })
        .unwrap();
    bad.truncate(n);
    assert!(matches!(
        s.run(c.finish(&mut p, &s, r::Read, &mut |_| {})),
        Err(Error::Device(Fault::Conflict))
    ));
    assert_eq!(c.state(), State::Uncertain);
}

#[test]
fn bounded_map_rejects_overflow_and_does_not_wrap_endpoints() {
    let s = host();
    let mut c = client(Phonebook::<1>::default());
    assert_eq!(
        c.begin(&s, r::Read, span(0, u16::MAX)),
        Err(Error::Invalid(Invalid::Storage))
    );
    assert_eq!(
        c.begin(&s, r::Read, span(2, 1)),
        Err(Error::Invalid(Invalid::Config))
    );
    assert_eq!(
        c.begin(&s, r::Read, span(1, 9)),
        Err(Error::Invalid(Invalid::Storage))
    );
    c.begin(&s, r::Read, span(u16::MAX - 7, u16::MAX)).unwrap();
    c.cancel_unsent(&s).unwrap();
    assert_eq!(c.device().progress(), None);
}
