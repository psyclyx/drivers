//! Shared event and virtual data interface helpers.
#![allow(dead_code, unreachable_pub)]
use super::common::{D, KEY, Radio, S, segment};
use brcmfmac::{Buffer, Completion, FlowKey, FlowState, Poll, Ring, wire::wl::event::Event};
use eth::MacAddr;
use hw::DmaBuffer;

pub fn event(s: &S, radio: &mut Radio<'_>) -> Vec<u8> {
    let b = s.alloc(512, 128);
    b.sync_for_device(0, 512);
    radio.post(s, Buffer::Event, segment(&b), 55).unwrap();
    s.with_device(brcmfmac_model::BrcmfmacModel::work);
    let Poll::Item(Completion::Event {
        offset,
        length,
        status: 0,
        cookie: 55,
        ..
    }) = radio.poll(s, Ring::Control).unwrap()
    else {
        panic!("no firmware event");
    };
    let mut data = vec![0; usize::from(length)];
    b.sync_for_cpu(usize::from(offset), data.len());
    b.read_bytes(usize::from(offset), &mut data);
    data
}

pub fn notify<'a, T>(
    events: &'a [D],
    parse: impl Fn(Event<'_>) -> brcmfmac::Result<Option<T>> + 'a,
) -> impl FnMut(Completion) -> Option<T> + 'a {
    move |c| {
        let Completion::Event {
            status: 0,
            cookie,
            offset,
            length,
            ..
        } = c
        else {
            return None;
        };
        let buffer = &events[cookie as usize];
        let mut bytes = vec![0; usize::from(length)];
        buffer.sync_for_cpu(usize::from(offset), bytes.len());
        buffer.read_bytes(usize::from(offset), &mut bytes);
        parse(Event::parse(&bytes).unwrap()).unwrap()
    }
}

pub fn traffic(s: &S, radio: &mut Radio<'_>, interface: u8, local: MacAddr, peer: MacAddr) {
    let key = FlowKey {
        interface,
        destination: peer,
        source: local,
        ..KEY
    };
    let id = radio.create(s, key).unwrap();
    let check = |radio: &mut Radio<'_>, state| {
        assert_eq!(
            radio.poll(s, Ring::Control),
            Ok(Poll::Item(Completion::Flow {
                flow: id,
                status: 0,
                state
            }))
        );
    };
    check(radio, FlowState::Open);
    let mut out = s.alloc(4, 64);
    out.write_bytes(0, b"data");
    out.sync_for_device(0, 4);
    let header = eth::frame::Header {
        dst: peer,
        src: local,
        ethertype: 0x86dd,
    };
    radio
        .transmit(s, id, &header, KEY.tid, segment(&out), 7)
        .unwrap();
    assert!(matches!(
        radio.poll(s, Ring::Transmit).unwrap(),
        Poll::Item(Completion::Transmit {
            cookie: 7,
            status: 0,
            ..
        })
    ));
    let rx = s.alloc(128, 64);
    rx.sync_for_device(0, 128);
    radio.post(s, Buffer::Receive, segment(&rx), 8).unwrap();
    s.with_device(|m, cx| {
        let packet = m.transmitted.last().unwrap().clone();
        assert_eq!(&packet[14..], b"data");
        assert!(m.receive(cx, interface, &packet, 0));
    });
    let Poll::Item(Completion::Receive {
        cookie: 8,
        interface: received,
        status: 0,
        length: 18,
        offset,
        ..
    }) = radio.poll(s, Ring::Receive).unwrap()
    else {
        panic!()
    };
    assert_eq!(received, interface);
    let mut got = [0; 4];
    rx.sync_for_cpu(usize::from(offset), 18);
    rx.read_bytes(usize::from(offset) + 14, &mut got);
    assert_eq!(&got, b"data");
    radio.delete(s, id).unwrap();
    check(radio, FlowState::Free);
}
