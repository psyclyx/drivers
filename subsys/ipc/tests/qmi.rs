//! Serialized service exchanges on a packet transport.
use hw::{Bound, NopHal, time::ms};
use ipc::qmi::{Channel, Error, Fault, Invalid, State, Step, Wait};
use ipc_model::Queue;
use qmi::{Header, Kind, Message, ServiceResult};
use sim::{DMA_BASE, FlatRegs, Sim};
const BOUND: Bound = Bound::new(ms(5), ms(1));
fn write(bytes: &mut [u8], transaction: u16) -> ServiceResult<usize> {
    Ok(Header::request(transaction, 42).write(bytes, 0)?)
}
fn packet(h: Header) -> Vec<u8> {
    let mut bytes = vec![0; 7];
    h.write(&mut bytes, 0).unwrap();
    bytes
}
fn ignore(_: Message<'_>) {
    panic!("unexpected message")
}
#[test]
fn bounded_delivery_and_late_packets() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut port = Queue::new(2, 64);
    let mut c = Channel::new([0; 7], [0; 64]).unwrap();
    assert!(matches!(
        s.run(c.call(&mut port, &s, BOUND, write, &mut ignore)),
        Err(Error::Timeout {
            waiting_for: Wait::Exchange,
            ..
        })
    ));
    let stale = c.pending().unwrap();
    assert_eq!(c.state(), State::Waiting);
    assert!(c.cancel_unsent(&s).is_err());
    assert!(c.begin(&s, write).is_err());
    assert_eq!(c.abandon(&s), Ok(stale));
    let key = c.begin(&s, write).unwrap();
    for h in [
        stale.response(),
        Header::indication(7),
        Header::request(key.transaction, 11).response(),
        key.response(),
    ] {
        port.incoming.push_back(packet(h));
    }
    let mut seen = Vec::new();
    let msg = s
        .run(c.finish(&mut port, &s, BOUND, &mut |m| seen.push(m.header)))
        .unwrap();
    assert!(msg.header.matches(key));
    assert!(
        s.events()
            .iter()
            .any(|v| v.contains("wait Exchange ready after"))
    );
    assert_eq!(
        seen,
        [
            stale.response(),
            Header::indication(7),
            Header::request(key.transaction, 11).response()
        ]
    );
    assert_eq!(port.outgoing.len(), 2);
    assert_eq!(c.pending(), None);
}
#[test]
fn unpublished_response_is_not_an_acknowledgment() {
    let mut port = Queue::new(0, 64);
    let mut c = Channel::new([0; 7], [0; 64]).unwrap();
    let key = c.begin(&NopHal, write).unwrap();
    port.incoming.push_back(packet(key.response()));
    assert_eq!(
        c.step(&mut port, &NopHal, &mut |m| assert_eq!(
            m.header,
            key.response()
        )),
        Ok(Step::Notice)
    );
    assert_eq!(c.state(), State::Queued);
    assert_eq!(c.step(&mut port, &NopHal, &mut ignore), Ok(Step::Blocked));
    c.cancel_unsent(&NopHal).unwrap();
    assert_eq!(c.state(), State::Idle);
    assert!(c.complete(&NopHal).is_err());
}
#[test]
fn cancelled_call_resumes_without_replaying() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut port = Queue::new(2, 64);
    let mut c = Channel::new([0; 7], [0; 64]).unwrap();
    assert!(
        s.run_within(ms(2), c.call(&mut port, &s, BOUND, write, &mut ignore))
            .is_none()
    );
    let expected = c.pending().unwrap().response();
    port.incoming.push_back(vec![0]);
    port.incoming.push_back(packet(expected));
    assert!(matches!(
        c.step(&mut port, &s, &mut ignore),
        Err(Error::Device(Fault::Message(_)))
    ));
    assert_eq!(c.step(&mut port, &s, &mut ignore), Ok(Step::Reply));
    assert_eq!(c.step(&mut port, &s, &mut ignore), Ok(Step::Reply));
    assert_eq!(
        s.run(c.finish(&mut port, &s, BOUND, &mut ignore))
            .unwrap()
            .header,
        expected
    );
    assert_eq!(port.outgoing.len(), 1);
}
#[test]
fn peer_failure_requires_reset() {
    let mut port = Queue::new(2, 64);
    let mut c = Channel::new([0; 7], [0; 64]).unwrap();
    let header = c.begin(&NopHal, write).unwrap();
    port.fault = Some(hw::Kind::Gone);
    assert_eq!(c.step(&mut port, &NopHal, &mut ignore), Err(Error::Gone));
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.pending(), Some(header));
    assert_eq!(
        c.interruption(),
        Some(ipc::qmi::Interrupted::Sending(header))
    );
    assert!(c.interruption().unwrap().may_have_run());
    assert!(c.cancel_unsent(&NopHal).is_err());
    c.reset(&NopHal);
    port.incoming.push_back(packet(Header::indication(7)));
    assert_eq!(
        c.step(&mut port, &NopHal, &mut |m| assert_eq!(
            m.header.kind,
            Kind::Indication
        )),
        Ok(Step::Notice)
    );
    let next = c.begin(&NopHal, write).unwrap();
    assert_ne!(next, header);
}
#[test]
fn encoding_contract_and_future_sizes() {
    assert!(Channel::new([0; 6], [0; 7]).is_err());
    let mut c = Channel::new([0; 7], [0; 64]).unwrap();
    assert_eq!(
        c.begin(&NopHal, |_, _| Ok(8)),
        Err(Error::Invalid(Invalid::Storage))
    );
    assert_eq!(
        c.begin(&NopHal, |bytes, t| Ok(
            Header::request(t + 1, 42).write(bytes, 0)?
        )),
        Err(Error::Invalid(Invalid::Request))
    );
    let mut port = Queue::new(1, 64);
    let mut notices = ignore;
    {
        let f = c.call(&mut port, &NopHal, BOUND, write, &mut notices);
        hw::testing::assert_send(&f);
        println!("call {}", size_of_val(&f));
    }
    {
        let f = c.finish(&mut port, &NopHal, BOUND, &mut notices);
        hw::testing::assert_send(&f);
        println!("finish {}", size_of_val(&f));
    }
    assert_eq!(c.into_buffers().0.len(), 7);
}
proptest::proptest! {
#[test]
fn only_matching_reply_finishes(transaction:u16,id:u16,response:bool){
let mut port=Queue::new(1,64);
let mut c=Channel::new([0;7],[0;7]).unwrap();
let header=c.begin(&NopHal,write).unwrap();
c.step(&mut port,&NopHal,&mut ignore).unwrap();
let other=Header::request(transaction,id);
port.incoming.push_back(packet(if response{other.response()}else{other}));
let step=c.step(&mut port,&NopHal,&mut |_|{}).unwrap();
proptest::prop_assert_eq!(step==Step::Reply,response&&header.id==id&&header.transaction==transaction);
}
}

#[test]
fn side_request_while_waiting() {
    let mut port = Queue::new(1, 64);
    let mut c = Channel::new([0; 7], [0; 64]).unwrap();
    let key = c.begin(&NopHal, write).unwrap();
    assert_eq!(c.step(&mut port, &NopHal, &mut ignore), Ok(Step::Sent));
    let aux = c.auxiliary(43);
    assert_ne!(key.transaction, aux.transaction);
    port.incoming.push_back(packet(aux.response()));
    port.incoming.push_back(packet(key.response()));
    assert_eq!(
        c.step(&mut port, &NopHal, &mut |msg| assert!(
            msg.header.matches(aux)
        )),
        Ok(Step::Notice)
    );
    assert_eq!(c.pending(), Some(key));
    assert_eq!(c.step(&mut port, &NopHal, &mut ignore), Ok(Step::Reply));
    assert!(c.complete(&NopHal).unwrap().header.matches(key));
}
#[test]
fn disconnect_erases_messages_and_retains_only_unsettled_phases() {
    use ipc::qmi::Interrupted;
    for phase in 0..=3 {
        let mut port = Queue::new(2, 64);
        let mut c = Channel::new([0xab; 32], [0xcd; 64]).unwrap();
        let mut expected = None;
        if phase > 0 {
            let key = c.begin(&NopHal, write).unwrap();
            expected = Some(Interrupted::Queued(key));
            if phase > 1 {
                assert_eq!(c.step(&mut port, &NopHal, &mut ignore), Ok(Step::Sent));
                expected = Some(Interrupted::Waiting(key));
            }
            if phase > 2 {
                port.incoming.push_back(packet(key.response()));
                assert_eq!(c.step(&mut port, &NopHal, &mut ignore), Ok(Step::Reply));
                expected = Some(Interrupted::Replied(key));
            }
        }
        assert_eq!(c.interruption(), None);
        c.disconnect(&NopHal);
        c.disconnect(&NopHal);
        assert_eq!(c.interruption(), expected);
        assert_eq!(c.pending(), expected.map(Interrupted::request));
        assert!(c.complete(&NopHal).is_err());
        assert!(c.step(&mut port, &NopHal, &mut ignore).is_err());
        assert_eq!(c.into_buffers(), ([0; 32], [0; 64]));
    }
}

#[test]
fn backpressured_receive_failure_does_not_publish() {
    let mut port = Queue::new(0, 64);
    port.incoming.push_back(vec![0; 65]);
    let mut c = Channel::new([0; 32], [0; 64]).unwrap();
    let key = c.begin(&NopHal, write).unwrap();
    assert!(c.step(&mut port, &NopHal, &mut ignore).is_err());
    assert_eq!(c.interruption(), Some(ipc::qmi::Interrupted::Queued(key)));
    assert!(!c.interruption().unwrap().may_have_run());
    c.reset(&NopHal);
    assert_eq!(c.interruption(), None);
    assert_ne!(c.begin(&NopHal, write).unwrap(), key);
}

#[test]
fn transport_replacement_preserves_phase_without_observing_replies() {
    use ipc::{Packet, qmi::Interrupted};
    use ipc_model::Boot;
    for phase in 0..=3 {
        for replacement in [None, Some(0)] {
            let mut port = Boot::new(Queue::new(2, 64), u64::MAX);
            let mut c = Channel::new([0; 32], [0; 64]).unwrap();
            assert_eq!(c.step(&mut port, &NopHal, &mut ignore), Ok(Step::Idle));
            let mut expected = None;
            if phase > 0 {
                let key = c.begin(&NopHal, write).unwrap();
                expected = Some(Interrupted::Queued(key));
                if phase > 1 {
                    assert_eq!(c.step(&mut port, &NopHal, &mut ignore), Ok(Step::Sent));
                    expected = Some(Interrupted::Waiting(key));
                }
                if phase > 2 {
                    port.port.incoming.push_back(packet(key.response()));
                    assert_eq!(c.step(&mut port, &NopHal, &mut ignore), Ok(Step::Reply));
                    expected = Some(Interrupted::Replied(key));
                }
            }
            port.port = Queue::new(2, 64);
            port.generation = replacement;
            port.port.incoming.push_back(vec![0]);
            assert_eq!(c.step(&mut port, &NopHal, &mut ignore), Err(Error::Gone));
            assert_eq!(c.interruption(), expected);
            assert_eq!(c.state(), State::Failed);
            assert!(c.complete(&NopHal).is_err());
            assert_eq!(port.port.incoming.len(), 1);
            assert_eq!(port.port.outgoing.len(), 0);
            c.reset(&NopHal);
            assert_eq!(port.try_recv(&mut [0]), Ok(Some(1)));
            c.begin(&NopHal, write).unwrap();
            assert_eq!(c.step(&mut port, &NopHal, &mut ignore), Ok(Step::Sent));
            assert_eq!(port.port.outgoing.len(), 1);
        }
    }
}
