//! Configuration requests, deferred correlation and segmented image transfer.
mod common;
use common::{call, pair, step};
use hw::time::ms;
use proptest::prelude::*;
use qcom_modem::{
    Error, Fault, Key, Outcome, State, Step,
    configs::{Detail, Event, Upload},
};
use qcom_modem_model::{Configs as Store, Mode, Order};
use qmi::{
    pdc,
    radio::{Method, Octets},
};

fn id() -> pdc::Id<'static> {
    pdc::Id {
        kind: pdc::SOFTWARE,
        id: Octets(b"mock"),
    }
}
fn query(token: u32) -> pdc::Query {
    pdc::Query {
        kind: pdc::SOFTWARE,
        token: Some(token),
    }
}

#[test]
fn upload_selection_activation_and_deletion_are_independent() {
    let (s, mut c, mut p) = pair::<Store>();
    let mut upload = Upload::new(id(), b"abcdefghijkl", 5, 17).unwrap();
    s.run(c.upload(&mut p, &s, &mut upload, &mut |_| {}))
        .unwrap();
    assert!(upload.complete());
    assert_eq!(upload.received(), 12);
    assert_eq!(p.state().image, b"abcdefghijkl");
    assert_eq!(p.peer.history.len(), 3);
    assert_eq!(
        c.device().outcome(),
        Some(Outcome {
            key: Key::new(pdc::Load::ID, Some(19)),
            result: 0
        })
    );
    assert!(!p.state().selected && !p.state().active);
    call(
        &s,
        &mut p,
        &mut c,
        pdc::SetSelected,
        pdc::Select {
            config: id(),
            token: Some(22),
        },
    );
    assert!(c.stop(&s).is_err());
    assert!(c.begin(&s, pdc::Activate, query(23)).is_err());
    s.run(c.drain(&mut p, &s, &mut |_| {})).unwrap();
    assert!(p.state().selected && !p.state().active);
    call(&s, &mut p, &mut c, pdc::Activate, query(23));
    step(&s, &mut p, &mut c);
    assert!(p.state().active);
    call(&s, &mut p, &mut c, pdc::Deactivate, query(24));
    step(&s, &mut p, &mut c);
    call(
        &s,
        &mut p,
        &mut c,
        pdc::Delete,
        pdc::Removal {
            kind: pdc::SOFTWARE,
            token: Some(25),
            id: Some(id().id),
        },
    );
    s.run(c.drain(&mut p, &s, &mut |_| {})).unwrap();
    assert_eq!(p.state().image.len(), 0);
    c.stop(&s).unwrap();
}

#[test]
fn cancellation_after_publication_and_early_progress() {
    let (s, mut c, mut p) = pair::<Store>();
    let mut cursor = Upload::new(id(), b"example", 4, u32::MAX).unwrap();
    p.peer.next = Mode::Drop;
    assert!(
        s.run_within(ms(2), c.upload(&mut p, &s, &mut cursor, &mut |_| {}))
            .is_none()
    );
    assert_eq!(cursor.received(), 0);
    assert_eq!(p.state().image, b"exam");
    let key = c.pending().unwrap();
    let mut reply = vec![0; 32];
    let count = pdc::Load
        .success(
            &mut reply,
            key,
            pdc::Token {
                token: Some(u32::MAX),
            },
        )
        .unwrap();
    reply.truncate(count);
    p.peer.incoming.push_back(reply);
    s.run(c.upload(&mut p, &s, &mut cursor, &mut |_| {}))
        .unwrap();
    assert_eq!(p.state().image, b"example");
    assert_eq!(p.peer.history.len(), 2);
    assert_eq!(c.device().outcome().unwrap().key.token, Some(0));
    s.run(c.upload(&mut p, &s, &mut cursor, &mut |_| {}))
        .unwrap();
    assert_eq!(p.peer.history.len(), 2);
}

#[test]
fn retained_transfer_resumes_after_a_missing_indication() {
    let (s, mut c, mut p) = pair::<Store>();
    p.order = Order::Hold;
    let mut cursor = Upload::new(id(), b"sample", 3, 9).unwrap();
    assert!(matches!(
        s.run(c.upload(&mut p, &s, &mut cursor, &mut |_| {})),
        Err(Error::Timeout { .. })
    ));
    assert!(c.pending().is_none());
    assert_eq!(c.device().pending(), Some(Key::new(pdc::Load::ID, Some(9))));
    p.post(
        pdc::Loaded,
        pdc::Progress {
            result: 0,
            token: Some(77),
            received: Some(3),
            remaining: Some(3),
            reset: None,
        },
    )
    .unwrap();
    let mut stale = false;
    assert_eq!(
        c.step(&mut p, &s, &mut |ev| {
            stale = matches!(ev, Event::Stale(_));
        })
        .unwrap(),
        Step::Notice
    );
    assert!(stale);
    assert!(c.device().pending().is_some());
    p.release();
    s.run(c.upload(&mut p, &s, &mut cursor, &mut |_| {}))
        .unwrap();
    assert_eq!(p.peer.history.len(), 2);
    assert_eq!(p.state().image, b"sample");
}

#[test]
fn mismatch_reset_and_negative_completion_prevent_replay() {
    for mode in 0..3 {
        let (s, mut c, mut p) = pair::<Store>();
        match mode {
            0 => p.state_mut().mismatch = true,
            1 => p.state_mut().reset = true,
            _ => p.state_mut().error = 7,
        }
        let mut cursor = Upload::new(id(), b"example", 3, 0).unwrap();
        let expected = if mode == 2 {
            Fault::Deferred(7)
        } else {
            Fault::Mismatch
        };
        for _ in 0..2 {
            assert_eq!(
                s.run(c.upload(&mut p, &s, &mut cursor, &mut |_| {})),
                Err(Error::Device(expected))
            );
            assert_eq!(cursor.received(), 0);
        }
        assert_eq!(p.peer.history.len(), 1);
    }
}

#[test]
fn limits_complete_inline_or_after_acknowledgement() {
    let (s, mut c, mut p) = pair::<Store>();
    let query = query(2);
    let immediate = call(&s, &mut p, &mut c, pdc::GetLimits, query);
    assert!(immediate.max.is_none());
    assert_eq!(c.state(), State::Active);
    let mut capacity = None;
    s.run(c.drain(&mut p, &s, &mut |ev| {
        if let Event::Done(out, Detail::Capacity(data)) = ev {
            out.check().unwrap();
            capacity = data.max;
        }
    }))
    .unwrap();
    assert_eq!(capacity, Some(1 << 32));
    p.state_mut().inline = true;
    assert_eq!(
        call(&s, &mut p, &mut c, pdc::GetLimits, query).max,
        capacity
    );
    assert!(c.device().pending().is_none());
}

#[test]
fn negative_response_contradicting_a_matched_completion() {
    let (s, mut c, mut p) = pair::<Store>();
    p.peer.next = Mode::Reject(5);
    p.post(
        pdc::Activated,
        pdc::Completion {
            result: 0,
            token: Some(5),
        },
    )
    .unwrap();
    let result = s.run(c.execute(&mut p, &s, pdc::Activate, query(5), &mut |_| {}));
    assert!(matches!(result, Err(Error::Device(Fault::Conflict))));
    assert_eq!(c.state(), State::Uncertain);
}

#[test]
fn profile_directory_and_subscription_merging() {
    let (s, mut c, mut p) = pair::<Store>();
    call(
        &s,
        &mut p,
        &mut c,
        pdc::Register,
        pdc::Indications {
            reports: Some(true),
            refresh: None,
        },
    );
    call(
        &s,
        &mut p,
        &mut c,
        pdc::Register,
        pdc::Indications {
            reports: None,
            refresh: Some(true),
        },
    );
    assert_eq!(c.device().subscriptions().reports, Some(true));
    p.order = Order::Early;
    let mut count = None;
    s.run(c.execute(
        &mut p,
        &s,
        pdc::ListConfigs,
        pdc::Filter {
            token: Some(6),
            kind: None,
        },
        &mut |event| {
            if let Event::Done(_, Detail::Directory(list)) = event {
                count = list.configs.map(qmi::packed::Sequence::len);
            }
        },
    ))
    .unwrap();
    assert_eq!(count, Some(0));
    c.stop(&s).unwrap();
}

proptest! {
#[test]
fn exact_frame_progress(data in proptest::collection::vec(any::<u8>(),1..90),chunk in 5..100u16,token in any::<u32>(),early in any::<bool>()){
let (s,mut c,mut p)=pair::<Store>();
let mut cursor=Upload::new(id(),&data,chunk,token).unwrap();
if early{p.order=Order::Early;}
s.run(c.upload(&mut p,&s,&mut cursor,&mut |_|{})).unwrap();
prop_assert!(cursor.complete());
prop_assert_eq!(p.peer.history.len(),data.len().div_ceil(usize::from(chunk)));
prop_assert_eq!(&p.state().image,&data);
}
}

#[test]
fn deferred_upload_cannot_cross_a_service_rebind() {
    let (s, mut c, mut p) = pair::<Store>();
    let mut cursor = Upload::new(id(), b"example", 4, 9).unwrap();
    p.order = Order::Hold;
    assert!(
        s.run_within(ms(2), c.upload(&mut p, &s, &mut cursor, &mut |_| {}))
            .is_none()
    );
    let req = p.peer.history[0];
    assert_eq!(c.pending(), None);
    assert_eq!(c.deferred(), Some(req));
    c.lost(&s);
    assert_eq!(c.deferred(), Some(req));
    assert_eq!(c.interruption().primary, None);
    assert_eq!(c.device().pending(), None);
    c.rebind(&s).unwrap();
    assert_eq!(c.deferred(), None);
    p = qcom_modem_model::Model::default();
    assert_eq!(
        s.run(c.upload(&mut p, &s, &mut cursor, &mut |_| {})),
        Err(Error::Device(Fault::Changed))
    );
    assert_eq!(p.peer.history.len(), 0);
    let mut replacement = Upload::new(id(), b"replacement", 4, 19).unwrap();
    s.run(c.upload(&mut p, &s, &mut replacement, &mut |_| {}))
        .unwrap();
    assert_eq!(p.state().image, b"replacement");
    assert_eq!(c.deferred(), None);
    assert!(replacement.complete());
}

#[test]
fn lease_change_rejects_a_fully_confirmed_upload_cursor() {
    let (s, mut c, mut p) = pair::<Store>();
    let mut cursor = Upload::new(id(), b"sample", 3, 5).unwrap();
    s.run(c.upload(&mut p, &s, &mut cursor, &mut |_| {}))
        .unwrap();
    assert!(cursor.complete());
    let mut next = ipc_model::Boot::new(pair::<Store>().2, 0);
    assert_eq!(
        s.run(c.upload(&mut next, &s, &mut cursor, &mut |_| panic!())),
        Err(Error::Gone)
    );
    assert!(c.device().outcome().is_none());
    assert_eq!(next.port.peer.accesses, 0);
    c.rebind(&s).unwrap();
    assert_eq!(
        s.run(c.upload(&mut next, &s, &mut cursor, &mut |_| panic!())),
        Err(Error::Device(Fault::Changed))
    );
    assert_eq!(next.port.peer.accesses, 0);
}
