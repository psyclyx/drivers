//! Inventory, refresh coordination, deferred card traffic and APDU coverage.
mod common;
use common::{call, client, host, pair, step};
use proptest::prelude::*;
use qcom_modem::{
    Cards, Error, Fault, Invalid, Key, Reply, State, Step,
    cards::{Data, Disposition, Event, Reception},
};
use qcom_modem_model::{Cards as Card, Model, Order};
use qmi::{
    packed::Sequence,
    radio::{Empty, Method, Octets, Wide},
    uim::{self, Session, card, channel, extended as ext, file, pin},
};

fn session() -> Session<'static> {
    Session {
        kind: 6,
        aid: Octets(&[]),
    }
}
fn transfer(id: Option<u8>) -> channel::Transfer<'static> {
    channel::Transfer {
        slot: 1,
        command: Octets(&[0, 1, 2, 3]),
        channel: id,
        procedure: None,
    }
}
fn channel() -> channel::Open<'static> {
    channel::Open {
        slot: 1,
        aid: Some(Octets(&[1, 2])),
        fci: None,
    }
}
fn close(id: u8) -> channel::Change<'static> {
    channel::Change {
        slot: 1,
        aid: None,
        channel: Some(id),
        fci: None,
        terminate: None,
    }
}
fn file() -> file::File<'static> {
    file::File {
        id: 2,
        path: Octets(&[0, 1]),
    }
}
fn read(token: Option<u32>) -> file::Read<'static> {
    file::Read {
        session: session(),
        file: file(),
        extent: file::Extent {
            offset: 1,
            length: 4,
        },
        token,
        encrypt: None,
    }
}
fn verify() -> pin::Verify<'static> {
    pin::Verify {
        session: session(),
        code: pin::Code {
            id: 1,
            value: Octets(b"mock"),
        },
        token: None,
    }
}

#[test]
fn inventory_uses_distinct_logical_and_physical_indices() {
    let (s, mut c, mut p) = pair::<Card>();
    call(
        &s,
        &mut p,
        &mut c,
        uim::Register,
        uim::Registration {
            mask: uim::CARD_EVENTS | uim::SLOT_EVENTS,
        },
    );
    call(&s, &mut p, &mut c, uim::GetSlots, Empty);
    call(&s, &mut p, &mut c, uim::GetCards, Empty);
    assert_eq!(c.device().subscriptions(), Some(17));
    assert_eq!(c.device().physical(1), Some(1));
    assert_eq!(c.device().physical(0), None);
    assert_eq!(c.device().card(1).unwrap().state, card::PRESENT);
    let selected = c.device().selected(0).unwrap();
    assert!(selected.ready());
    assert_eq!(selected.index, 0);
    assert_eq!(
        c.device().slot(Session {
            kind: 0,
            ..session()
        }),
        Some(1)
    );
    assert_eq!(
        c.device().slot(Session {
            kind: 24,
            ..session()
        }),
        Some(5)
    );
    assert_eq!(
        c.device().slot(Session {
            kind: 255,
            ..session()
        }),
        None
    );
    p.order = Order::Early;
    call(&s, &mut p, &mut c, uim::PowerOff, uim::Slot { slot: 1 });
    assert_eq!(c.device().selected(0), None);
    assert_eq!(c.device().card(1).unwrap().state, card::ABSENT);
    call(&s, &mut p, &mut c, uim::PowerOn, uim::Slot { slot: 1 });
    step(&s, &mut p, &mut c);
    assert!(c.device().selected(0).unwrap().ready());
}

#[test]
fn channels_require_ownership_and_close_before_stop() {
    let (s, mut c, mut p) = pair::<Card>();
    assert_eq!(
        c.begin(&s, uim::SendApdu, transfer(Some(3))),
        Err(Error::Invalid(Invalid::State))
    );
    let opened = call(&s, &mut p, &mut c, uim::OpenChannel, channel())
        .channel
        .unwrap();
    assert!(c.device().opened(1, opened));
    assert!(c.stop(&s).is_err());
    assert!(c.begin(&s, uim::Reset, Empty).is_err());
    p.state_mut().response = vec![1, 2, 3, 0x90, 0];
    let (data, status) = call(&s, &mut p, &mut c, uim::SendApdu, transfer(Some(opened)))
        .split()
        .unwrap();
    assert_eq!(data, &[1, 2, 3]);
    assert_eq!(status.value(), 0x9000);
    call(&s, &mut p, &mut c, uim::LogicalChannel, close(opened));
    assert!(!c.device().opened(1, opened));
    assert!(c.begin(&s, uim::LogicalChannel, close(opened)).is_err());
    c.stop(&s).unwrap();
}

#[test]
fn physical_removal_and_session_close_clear_owned_channels() {
    let (s, mut c, mut p) = pair::<Card>();
    call(&s, &mut p, &mut c, uim::GetCards, Empty);
    call(&s, &mut p, &mut c, uim::OpenChannel, channel());
    p.post(
        ext::SessionClosed,
        ext::Closed {
            slot: 1,
            channel: Some(3),
            aid: None,
        },
    )
    .unwrap();
    step(&s, &mut p, &mut c);
    assert!(!c.device().opened(1, 3));
    call(&s, &mut p, &mut c, uim::OpenChannel, channel());
    p.state_mut().present = false;
    p.post(uim::SlotChanged, p.state().slots()).unwrap();
    step(&s, &mut p, &mut c);
    assert!(!c.device().opened(1, 3));
    assert!(c.device().card(1).is_none());
    c.stop(&s).unwrap();
}

#[test]
fn invalidated_open_cannot_resurrect_a_channel() {
    let (s, mut c, mut p) = pair::<Card>();
    p.state_mut().present = false;
    p.post(uim::CardChanged, p.state().status()).unwrap();
    let result = s.run(c.execute(&mut p, &s, uim::OpenChannel, channel(), &mut |_| {}));
    assert!(matches!(result, Err(Error::Device(Fault::Changed))));
    assert!(!c.device().opened(1, 3));
    assert_eq!(c.state(), State::Ready);
}

#[test]
fn queued_card_change_prevents_credential_publication() {
    let (s, mut c, mut p) = pair::<Card>();
    p.peer.busy = 1;
    p.state_mut().present = false;
    p.post(uim::CardChanged, p.state().status()).unwrap();
    c.begin(&s, uim::VerifyPin, verify()).unwrap();
    assert_eq!(step(&s, &mut p, &mut c), Step::Notice);
    assert_eq!(
        c.step(&mut p, &s, &mut |_| {}),
        Err(Error::Device(Fault::Changed))
    );
    c.cancel_unsent(&s).unwrap();
    assert_eq!(p.peer.history.len(), 0);
    let (tx, rx) = c.into_buffers();
    assert!(tx.into_iter().chain(rx).all(|b| b == 0));
}

#[test]
fn pin_refusal_keeps_retry_status_without_replay() {
    let (s, mut c, mut p) = pair::<Card>();
    let counters = pin::Remaining {
        verify: 2,
        unblock: 6,
    };
    p.state_mut().pin_error = Some(counters);
    let reply = s
        .run(c.execute(&mut p, &s, uim::VerifyPin, verify(), &mut |_| {}))
        .unwrap();
    assert!(matches!(reply,Reply::Rejected(f) if f.status.error==12));
    assert_eq!(c.device().remaining(), Some(counters));
    assert_eq!(c.device().status().unwrap().value(), 0x63c2);
    assert_eq!(step(&s, &mut p, &mut c), Step::Idle);
    assert_eq!(p.peer.history.len(), 1);
    let result = call(
        &s,
        &mut p,
        &mut c,
        uim::VerifyPin,
        pin::Verify {
            token: Some(2),
            ..verify()
        },
    );
    assert_eq!(result.token, Some(2));
    s.run(c.drain(&mut p, &s, &mut |_| {})).unwrap();
    assert_eq!(
        c.device().completed(),
        Some(Key::new(uim::VerifyPin::ID, Some(2)))
    );
    assert_eq!(c.device().remaining(), None);
}

#[test]
fn direct_and_deferred_file_access_match_and_preserve_offsets() {
    let (s, mut c, mut p) = pair::<Card>();
    let input = file::Write {
        session: session(),
        file: file(),
        data: file::Data {
            offset: 1,
            bytes: Octets(b"abcd"),
        },
        token: Some(9),
    };
    call(&s, &mut p, &mut c, uim::WriteFile, input);
    assert!(c.begin(&s, uim::ReadFile, read(None)).is_err());
    s.run(c.drain(&mut p, &s, &mut |_| {})).unwrap();
    assert_eq!(
        call(&s, &mut p, &mut c, uim::ReadFile, read(None))
            .bytes
            .unwrap()
            .0,
        b"abcd"
    );
    let mut bytes = Vec::new();
    p.order = Order::Early;
    s.run(
        c.execute(&mut p, &s, uim::ReadFile, read(Some(7)), &mut |v| {
            if let Event::Done(key, Data::File(data)) = v {
                assert_eq!(key, Key::new(uim::ReadFile::ID, Some(7)));
                bytes.extend_from_slice(data.bytes.unwrap().0);
            }
        }),
    )
    .unwrap();
    assert_eq!(&bytes, b"abcd");
    let odd = file::File {
        id: 3,
        path: Octets(&[0]),
    };
    assert!(
        c.begin(
            &s,
            uim::ReadFile,
            file::Read {
                file: odd,
                ..read(None)
            }
        )
        .is_err()
    );
}

#[test]
fn deferred_authentication_retains_the_matching_result_only() {
    let (s, mut c, mut p) = pair::<Card>();
    p.order = Order::Hold;
    let input = ext::Authentication {
        session: session(),
        data: ext::Challenge {
            context: 1,
            data: Octets(b"test"),
        },
        token: Some(91),
    };
    call(&s, &mut p, &mut c, ext::Authenticate, input);
    p.post(
        ext::AuthDone,
        ext::Auth {
            token: 92,
            status: None,
            data: None,
        },
    )
    .unwrap();
    let mut stale = false;
    c.step(&mut p, &s, &mut |ev| {
        stale = matches!(ev, Event::Stale(_));
    })
    .unwrap();
    assert!(stale);
    assert_eq!(
        c.device().pending(),
        Some(Key::new(ext::Authenticate::ID, Some(91)))
    );
    p.release();
    let mut delivered = false;
    s.run(c.drain(&mut p, &s, &mut |v| {
        if let Event::Done(_, Data::Authentication(data)) = v {
            assert_eq!(data.data.unwrap().0, b"sample");
            delivered = true;
        }
    }))
    .unwrap();
    assert!(delivered);
}

#[test]
fn refresh_vote_is_independent_of_the_primary_command() {
    let (s, mut c, mut p) = pair::<Card>();
    let change = file::Event {
        stage: 0,
        mode: 3,
        session: session(),
        files: Wide(Sequence::new(&[])),
    };
    p.post(
        uim::Refresh,
        file::Refresh {
            event: Some(change),
        },
    )
    .unwrap();
    let key = c.begin(&s, uim::GetCards, Empty).unwrap();
    assert_eq!(step(&s, &mut p, &mut c), Step::Sent);
    assert_eq!(step(&s, &mut p, &mut c), Step::Notice);
    assert_eq!(c.device().refresh(), Some((0, 3)));
    let mut scratch = [0; 64];
    let vote = ext::Vote {
        session: session(),
        ok: true,
    };
    let side = c.vote(&mut p, &s, vote, &mut scratch).unwrap().unwrap();
    assert!(scratch.into_iter().all(|b| b == 0));
    assert_ne!(key.transaction, side.transaction);
    s.run(c.finish(&mut p, &s, uim::GetCards, &mut |_| {}))
        .unwrap();
    let mut answer = None;
    s.run(c.drain(&mut p, &s, &mut |v| {
        if let Event::RefreshReply(key, status) = v {
            answer = Some((key, status));
        }
    }))
    .unwrap();
    assert_eq!(answer, Some((side, qmi::Status::OK)));
}

#[test]
fn long_apdu_can_arrive_first_or_with_a_refused_immediate_reply() {
    for order in [Order::Early, Order::Normal] {
        let s = host();
        let mut bytes = [0; 48];
        let mut map = [0; 6];
        let mut c = client(Cards::with_apdu(&mut bytes, &mut map).unwrap());
        let card = Card {
            response: vec![1, 2, 3, 4, 5, 6, 0x90, 0],
            fragment: 3,
            reverse: true,
            refused: true,
            ..Default::default()
        };
        let mut p = Model::new(card);
        p.order = order;
        let response = s
            .run(c.execute(&mut p, &s, uim::SendApdu, transfer(None), &mut |_| {}))
            .unwrap();
        assert!(matches!(response,Reply::Rejected(f) if f.status.error==68));
        if order == Order::Normal {
            assert!(c.stop(&s).is_err());
            assert!(c.long_response().is_err());
        }
        s.run(c.drain(&mut p, &s, &mut |_| {})).unwrap();
        let (data, status) = c.long_response().unwrap().split().unwrap();
        assert_eq!(status.value(), 0x9000);
        assert_eq!(data, &[1, 2, 3, 4, 5, 6]);
        c.clear_apdu().unwrap();
        assert!(c.long_response().is_err());
        drop(c);
        assert_eq!(bytes, [0; 48]);
        assert_eq!(map, [0; 6]);
    }
}

fn fragment(token: u32, offset: u16, data: &[u8]) -> ext::Chunk<'_> {
    ext::Chunk {
        part: ext::Part {
            token,
            size: 5,
            offset,
            data: Octets(data),
        },
    }
}
#[test]
fn fragment_overlap_duplicates_and_missing_ranges() {
    let s = host();
    let mut bytes = [0; 8];
    let mut map = [0; 1];
    let mut c = client(Cards::with_apdu(&mut bytes, &mut map).unwrap());
    let mut p = Model::new(Card {
        response: vec![1, 2, 3, 0x90, 0],
        fragment: 2,
        ..Default::default()
    });
    p.order = Order::Drop;
    let key = call(&s, &mut p, &mut c, uim::SendApdu, transfer(None))
        .long
        .unwrap();
    for chunk in [
        fragment(key.token, 2, &[3, 0x90, 0]),
        fragment(key.token, 2, &[3, 0x90]),
        fragment(key.token + 1, 0, &[8, 8]),
        fragment(key.token, 0, &[1]),
    ] {
        p.post(ext::ApduPart, chunk).unwrap();
        step(&s, &mut p, &mut c);
        assert_eq!(c.device().reception(), Reception::Receiving(key));
    }
    p.post(ext::ApduPart, fragment(key.token, 1, &[2, 3]))
        .unwrap();
    step(&s, &mut p, &mut c);
    assert_eq!(
        c.long_response().unwrap().data.unwrap().0,
        p.state().response
    );
}

#[test]
fn conflicting_fragment_data_is_never_released() {
    let s = host();
    let mut bytes = [0; 8];
    let mut map = [0; 1];
    let mut c = client(Cards::with_apdu(&mut bytes, &mut map).unwrap());
    let mut p = Model::new(Card {
        response: vec![1, 2, 3, 0x90, 0],
        fragment: 2,
        ..Default::default()
    });
    p.order = Order::Drop;
    let key = call(&s, &mut p, &mut c, uim::SendApdu, transfer(None))
        .long
        .unwrap();
    p.post(ext::ApduPart, fragment(key.token, 0, &[1, 2]))
        .unwrap();
    step(&s, &mut p, &mut c);
    p.post(ext::ApduPart, fragment(key.token, 1, &[8, 3]))
        .unwrap();
    assert!(c.step(&mut p, &s, &mut |_| {}).is_err());
    assert_eq!(c.device().reception(), Reception::Invalid(key));
    assert!(matches!(
        c.long_response(),
        Err(Error::Device(Fault::Conflict))
    ));
}

#[test]
fn small_storage_streams_to_the_caller() {
    let (s, mut c, mut p) = pair::<Card>();
    p.state_mut().response = vec![1, 2, 3, 0x90, 0];
    p.state_mut().fragment = 4;
    let key = call(&s, &mut p, &mut c, uim::SendApdu, transfer(None))
        .long
        .unwrap();
    assert_eq!(c.device().reception(), Reception::Streaming(key));
    assert!(matches!(
        c.long_response(),
        Err(Error::Device(Fault::Overflow))
    ));
    let mut seen = Vec::new();
    for _ in 0..2 {
        c.step(&mut p, &s, &mut |v| {
            if let Event::Fragment(chunk, Disposition::External) = v {
                seen.extend_from_slice(chunk.data.0);
            }
        })
        .unwrap();
    }
    assert_eq!(seen, p.state().response);
}

proptest! {
#[test]
fn arbitrary_apdu_lengths_and_reversed_fragments(data in proptest::collection::vec(any::<u8>(),0..85),chunk in 7..32u16,reverse in any::<bool>()){
let s=host();let mut bytes=[0;96];let mut map=[0;12];
let mut c=client(Cards::with_apdu(&mut bytes,&mut map).unwrap());
let mut p=Model::new(Card{response:data.clone(),fragment:chunk,reverse,..Default::default()});p.state_mut().response.extend_from_slice(&[0x90,0]);
call(&s,&mut p,&mut c,uim::SendApdu,transfer(None));
while matches!(c.device().reception(),Reception::Receiving(_)){
prop_assert_eq!(step(&s,&mut p,&mut c),Step::Notice);
}
prop_assert_eq!(c.long_response().unwrap().split().unwrap().0,data.as_slice());
}
}

#[test]
fn lease_change_precedes_refresh_vote_conflicts() {
    use ipc::qmi::Interrupted;
    for replied in [true, false] {
        let (s, mut c, mut p) = pair::<Card>();
        let key = c.begin(&s, uim::GetCards, Empty).unwrap();
        assert_eq!(step(&s, &mut p, &mut c), Step::Sent);
        let vote = ext::Vote {
            session: session(),
            ok: true,
        };
        let mut scratch = [0; 64];
        let (primary, side) = if replied {
            assert_eq!(step(&s, &mut p, &mut c), Step::Reply);
            (Interrupted::Replied(key), None)
        } else {
            let side = c.vote(&mut p, &s, vote, &mut scratch).unwrap().unwrap();
            (Interrupted::Waiting(key), Some(Interrupted::Waiting(side)))
        };
        // The same conflict is local as long as the lease is unchanged.
        scratch.fill(0xa5);
        assert_eq!(
            c.vote(&mut p, &s, vote, &mut scratch),
            Err(Error::Invalid(Invalid::State))
        );
        assert_eq!(scratch, [0; 64]);
        assert_eq!(c.pending(), Some(key));
        let mut next = ipc_model::Boot::new(pair::<Card>().2, 3);
        scratch.fill(0x55);
        assert_eq!(c.vote(&mut next, &s, vote, &mut scratch), Err(Error::Gone));
        assert_eq!(scratch, [0; 64]);
        assert_eq!(c.state(), State::Failed);
        assert_eq!(c.interruption().primary, Some(primary));
        assert_eq!(c.interruption().side, side);
        assert_eq!(next.port.peer.accesses, 0);
        assert!(c.complete(&s, uim::GetCards).is_err());
    }
}
