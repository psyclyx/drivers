//! Synthetic call inventory, media handover and USSD exchanges.
mod common;
use common::{Client, Host, call, pair, step};
use proptest::prelude::*;
use qcom_modem::{
    Calls, Error, Fault, Reply, State, Step,
    calls::{Ended, Event, Ussd},
};
use qcom_modem_model::{Calls as Service, Mode, Model, Order};
use qmi::{
    packed::Sequence,
    radio::{Empty, Octets},
    voice::{self, extended as ip, state},
};

fn monitor() -> (Host, Client<Calls>, Model<Service>) {
    let (s, mut c, mut p) = pair::<Service>();
    call(
        &s,
        &mut p,
        &mut c,
        voice::Register,
        voice::Indications {
            calls: Some(true),
            ussd: Some(true),
            codec: Some(true),
            ..Default::default()
        },
    );
    (s, c, p)
}
fn incoming() -> (Host, Client<Calls>, Model<Service>, u8) {
    let (s, mut c, mut p) = monitor();
    let id = p.incoming(ip::VOIP).unwrap();
    step(&s, &mut p, &mut c);
    (s, c, p, id)
}
fn number() -> voice::Number<'static> {
    voice::Number {
        digits: b"mock",
        kind: Some(ip::VOIP),
        audio: Some(ip::RX | ip::TX),
        ..Default::default()
    }
}
fn ussd() -> voice::Ussd<'static> {
    voice::Ussd {
        payload: voice::Payload {
            encoding: 1,
            data: Octets(b"sample"),
        },
    }
}
fn tone(id: u8) -> voice::Tone {
    voice::Tone {
        tone: voice::Digit { id, digit: b'3' },
    }
}
#[test]
fn incoming_answer_tone_hold_and_release() {
    let (s, mut c, mut p, id) = incoming();
    let key = voice::Id { id };
    assert_eq!(c.device().call(id).unwrap().state, state::INCOMING);
    assert!(c.begin(&s, voice::StartTone, tone(id)).is_err());
    call(&s, &mut p, &mut c, voice::Answer, key);
    assert_eq!(c.device().call(id).unwrap().state, state::INCOMING);
    step(&s, &mut p, &mut c);
    assert_eq!(c.device().call(id).unwrap().state, state::ACTIVE);
    assert!(c.begin(&s, voice::Answer, key).is_err());
    call(&s, &mut p, &mut c, voice::StartTone, tone(id));
    assert_eq!(c.device().tone(), Some(id));
    assert!(c.stop(&s).is_err());
    call(&s, &mut p, &mut c, voice::StopTone, key);
    assert_eq!(p.state().tone, None);
    call(
        &s,
        &mut p,
        &mut c,
        voice::Manage,
        voice::Management {
            action: 10,
            id: None,
        },
    );
    step(&s, &mut p, &mut c);
    assert_eq!(c.device().call(id).unwrap().state, state::HELD);
    p.order = Order::Early;
    call(&s, &mut p, &mut c, voice::End, key);
    assert_eq!(c.device().call(id), None);
    assert_eq!(
        c.device().ended(),
        Some(Ended {
            id,
            reason: Some(25)
        })
    );
    c.stop(&s).unwrap();
}

#[test]
fn declined_and_recycled_identifier_is_not_the_previous_call() {
    let (s, mut c, mut p, id) = incoming();
    call(
        &s,
        &mut p,
        &mut c,
        ip::Accept,
        ip::Answer {
            id,
            reject: Some(true),
            ..Default::default()
        },
    );
    step(&s, &mut p, &mut c);
    assert_eq!(c.device().iter().count(), 0);
    let next = p.incoming(ip::VIDEO).unwrap();
    assert_eq!(id, next);
    step(&s, &mut p, &mut c);
    assert_eq!(c.device().call(id).unwrap().kind, ip::VIDEO);
}

#[test]
fn dial_acknowledgement_does_not_recreate_an_ended_call() {
    let (s, mut c, mut p) = monitor();
    p.order = Order::Early;
    p.state_mut().early_end = true;
    let id = call(&s, &mut p, &mut c, voice::Dial, number()).id.unwrap();
    assert_eq!(c.device().ended().unwrap().id, id);
    assert_eq!(c.device().dialing(), None);
    assert!(c.device().call(id).is_none());
    assert!(c.begin(&s, voice::End, voice::Id { id }).is_err());
}

#[test]
fn direct_dial_waits_for_inventory_and_query_does_not_override_newer_state() {
    let (s, mut c, mut p) = monitor();
    let id = call(&s, &mut p, &mut c, voice::Dial, number()).id.unwrap();
    assert_eq!(c.device().dialing(), Some(id));
    step(&s, &mut p, &mut c);
    assert!(c.device().synchronized());
    assert_eq!(c.device().dialing(), None);
    let mut updated = p.state().calls[0];
    updated.state = state::ACTIVE;
    p.post(
        voice::CallsChanged,
        voice::Update::new(Sequence::new(&[updated])),
    )
    .unwrap();
    let snapshot = call(&s, &mut p, &mut c, voice::GetCalls, Empty);
    assert_eq!(
        snapshot.calls.unwrap().iter().next().unwrap().state,
        state::ORIGINATING
    );
    assert_eq!(c.device().call(id), Some(updated));
    assert_eq!(c.state(), State::Ready);
}

#[test]
fn disappearing_call_invalidates_a_queued_command() {
    let (s, mut c, mut p, id) = incoming();
    c.begin(&s, voice::Answer, voice::Id { id }).unwrap();
    p.peer.busy = 1;
    p.state_mut().calls.clear();
    p.inventory().unwrap();
    assert_eq!(step(&s, &mut p, &mut c), Step::Notice);
    assert_eq!(
        c.step(&mut p, &s, &mut |_| {}),
        Err(Error::Device(Fault::Changed))
    );
    c.cancel_unsent(&s).unwrap();
    assert_eq!(p.peer.history.len(), 1);
}

#[test]
fn speech_codec_upgrade_and_handover_metadata_follow_the_active_call() {
    let (s, mut c, mut p, id) = incoming();
    p.order = Order::Early;
    call(
        &s,
        &mut p,
        &mut c,
        ip::Accept,
        ip::Answer {
            id,
            audio: Some(3),
            ..Default::default()
        },
    );
    let speech = ip::Codec {
        network: Some(4),
        codec: Some(7),
        rate: Some(16_000),
        id: Some(id),
    };
    p.post(ip::Speech, speech).unwrap();
    step(&s, &mut p, &mut c);
    assert_eq!(c.device().codec(), Some(speech));
    let proposal = ip::Modification {
        id,
        kind: Some(ip::VIDEO),
        audio: Some(3),
        video: Some(1),
        failure: None,
    };
    p.post(ip::ModifyRequested, proposal).unwrap();
    step(&s, &mut p, &mut c);
    assert_eq!(c.device().proposal().unwrap().id, id);
    call(
        &s,
        &mut p,
        &mut c,
        ip::ManageIp,
        ip::Management {
            action: 7,
            id: Some(id),
            kind: Some(ip::VIDEO),
            audio: Some(3),
            video: Some(1),
            uri: None,
        },
    );
    step(&s, &mut p, &mut c);
    assert_eq!(c.device().call(id).unwrap().kind, ip::VIDEO);
    assert!(c.device().proposal().is_none());
    p.post(ip::Handover, ip::Transition { state: 3 }).unwrap();
    step(&s, &mut p, &mut c);
    assert_eq!(c.device().handover(), Some(3));
    call(&s, &mut p, &mut c, voice::End, voice::Id { id });
    step(&s, &mut p, &mut c);
    assert_eq!(c.device().codec(), None);
}

#[test]
fn ussd_early_prompt_and_deferred_completion_are_independent() {
    let (s, mut c, mut p) = monitor();
    p.state_mut().prompt = true;
    p.order = Order::Early;
    call(&s, &mut p, &mut c, voice::Submit, ussd());
    assert_eq!(c.device().ussd(), Ussd::Input);
    assert_eq!(c.device().result().unwrap().error, Some(0));
    assert!(c.stop(&s).is_err());
    assert!(c.begin(&s, voice::Originate, ussd()).is_err());
    call(&s, &mut p, &mut c, voice::Respond, ussd());
    assert_eq!(c.device().ussd(), Ussd::Waiting);
    step(&s, &mut p, &mut c);
    assert_eq!(c.device().ussd(), Ussd::Idle);
    c.stop(&s).unwrap();
}

#[test]
fn ussd_held_completion_does_not_reactivate_a_cancelled_exchange() {
    let (s, mut c, mut p) = monitor();
    p.order = Order::Hold;
    call(&s, &mut p, &mut c, voice::Submit, ussd());
    assert_eq!(c.device().ussd(), Ussd::Waiting);
    let command = c.cancel_ussd(&mut p, &s).unwrap().unwrap();
    assert_eq!(c.side(), Some(command));
    let mut cancelled = false;
    s.run(c.drain(&mut p, &s, &mut |ev| {
        if let Event::Cancelled(status) = ev {
            cancelled = status.is_ok();
        }
    }))
    .unwrap();
    assert!(cancelled);
    p.release();
    step(&s, &mut p, &mut c);
    step(&s, &mut p, &mut c);
    assert_eq!(c.device().ussd(), Ussd::Idle);
    assert!(c.device().result().is_none());
}

#[test]
fn invalid_and_rejected_controls_preserve_state() {
    let (s, mut c, mut p) = monitor();
    assert!(c.begin(&s, voice::Dial, voice::Number::default()).is_err());
    assert!(
        c.begin(
            &s,
            voice::Dial,
            voice::Number {
                audio: Some(4),
                ..number()
            }
        )
        .is_err()
    );
    let unsupported = voice::Tone {
        tone: voice::Digit { id: 3, digit: b'!' },
    };
    assert!(c.begin(&s, voice::StartTone, unsupported).is_err());
    p.peer.next = Mode::Reject(5);
    let answer = s
        .run(c.execute(&mut p, &s, voice::Submit, ussd(), &mut |_| {}))
        .unwrap();
    assert!(matches!(answer, Reply::Rejected(_)));
    assert_eq!(c.device().ussd(), Ussd::Idle);
}

#[test]
fn duplicate_identifiers_do_not_partially_replace_the_table() {
    let (s, mut c, mut p, id) = incoming();
    let first = c.device().call(id).unwrap();
    let mut repeated = first;
    repeated.state = state::ENDED;
    p.post(
        voice::CallsChanged,
        voice::Update::new(Sequence::new(&[repeated, first])),
    )
    .unwrap();
    assert!(c.step(&mut p, &s, &mut |_| {}).is_err());
    assert_eq!(c.device().call(id), Some(first));
}

proptest! {
#[test]
fn all_identifier_values_are_lossless(id in any::<u8>(),kind in any::<u8>()){
let (s,mut c,mut p)=pair::<Service>();
let status=voice::Call{id,state:state::ACTIVE,kind,direction:1,mode:8,line:0,multipart:0};
p.post(voice::CallsChanged,voice::Update::new(Sequence::new(&[status]))).unwrap();
step(&s,&mut p,&mut c);
prop_assert_eq!(c.device().call(id),Some(status));
prop_assert_eq!(c.device().iter().count(),1);
}
}
