//! IPC9 combined work items through actual model DMA rings.
mod common;
use brcmfmac::{
    AggregateLimits, Aggregation as A, Arena, Buffer, Completion, Depths, Device, Error, Fault,
    Features, Flow, FlowState, Invalid, Poll, Ring, Slot, State, TxTags, Unsupported, Wait, Wake,
    wire::{
        aggregate::{self, Header},
        message::Response,
        post::Receive,
    },
};
use brcmfmac_model::{Fault as Inject, Function, ModelConfig, SHARED};
use common::*;
use hw::{BusAddr, DmaBuffer, Segment};
use proptest::prelude::*;

const ALL: A = A::POST.with(A::TX).with(A::RX);
const DEPTH: Depths = Depths {
    flow: 12,
    rx: 3,
    tx: 3,
    ..DEPTHS
};

fn setup<'a>(flows: &'a mut [Flow], slots: &'a mut [Slot]) -> (S, Radio<'a>, Function) {
    let (s, ctrl, p) = booted(ModelConfig::default());
    s.with_device(|m, _| m.offer_aggregation(0xff, 10, 7));
    let offer = ctrl.aggregate_offer().unwrap();
    assert_eq!(
        (offer.modes(), offer.max_tx(), offer.max_rx()),
        (ALL, 10, 7)
    );
    let arena = Arena::new(&ctrl.shared().unwrap(), DEPTH, flows.len()).unwrap();
    let mut radio = Device::new(ctrl, s.alloc(arena.bytes(), Arena::ALIGN), flows, slots);
    radio
        .start_aggregated(&s, DEPTH, Wake::InBand, TxTags::NONE, ALL)
        .unwrap();
    assert_eq!(radio.aggregation(), offer);
    s.with_device(|m, _| {
        assert_eq!(m.word(SHARED + 132), 0x0200_0eff);
        assert_eq!(m.word(SHARED + 136), 0x070a);
    });
    (s, radio, p)
}

fn expect(r: &mut Radio<'_>, s: &S, state: FlowState) {
    assert_eq!(
        r.poll(s, Ring::Control),
        Ok(Poll::Item(Completion::Flow {
            flow: 2,
            state,
            status: 0
        }))
    );
}
fn queue_tx(r: &mut Radio<'_>, s: &S, tx: &D, n: u64, fault: Inject) {
    s.with_device(|m, _| m.inject(Inject::Pause));
    for i in 0..n {
        r.transmit(s, 2, &HEADER, 3, segment(tx), i).unwrap();
    }
    s.with_device(|m, cx| {
        m.inject(fault);
        m.work(cx);
    });
}
fn post(r: &mut Radio<'_>, s: &S, n: usize) -> Vec<D> {
    let pages: Vec<_> = (0..n).map(|_| s.alloc(64, 8)).collect();
    for (i, p) in pages.iter().enumerate() {
        p.sync_for_device(0, 64);
        if i % 2 == 1 {
            let ids = r
                .post_pair(
                    s,
                    [
                        (segment(&pages[i - 1]), i as u64 - 1),
                        (segment(p), i as u64),
                    ],
                )
                .unwrap();
            assert_ne!(ids[0], ids[1]);
        } else if i + 1 == n {
            r.post(s, Buffer::Receive, segment(p), i as u64).unwrap();
        }
    }
    pages
}
fn receive(s: &S, n: usize, fault: Inject) {
    s.with_device(|m, cx| {
        m.inject(fault);
        let data: Vec<_> = (0..n).map(|i| [u8::try_from(i).unwrap(); 23]).collect();
        let frames: Vec<_> = data
            .iter()
            .enumerate()
            .map(|(i, frame)| {
                (
                    &frame[..],
                    if i.is_multiple_of(2) { 0 } else { 6 },
                    if i.is_multiple_of(2) { 0x800 } else { 0 },
                )
            })
            .collect();
        assert_eq!(m.receive_many(cx, 0, &frames), n);
    });
}
fn read_rx(r: &mut Radio<'_>, s: &S, page: &D, i: usize) {
    let Poll::Item(item) = r.poll(s, Ring::Receive).unwrap() else {
        panic!()
    };
    assert_eq!(
        item.receive_kind(),
        Some(Receive::Ethernet {
            checked: i.is_multiple_of(2)
        })
    );
    let Completion::Receive {
        cookie,
        length,
        offset,
        interface,
        status,
        rx_status,
        ..
    } = item
    else {
        panic!()
    };
    assert_eq!(
        (cookie, length, interface, status, rx_status),
        (i as u64, 23, 0, 0, [0, 0])
    );
    assert_eq!(offset, if i.is_multiple_of(2) { 8 } else { 6 });
    let mut bytes = [0; 23];
    page.sync_for_cpu(0, 64);
    page.read_bytes(usize::from(offset), &mut bytes);
    assert_eq!(bytes, [u8::try_from(i).unwrap(); 23]);
}
fn read_tx(r: &mut Radio<'_>, s: &S, cookie: u64) {
    assert_eq!(
        r.poll(s, Ring::Transmit),
        Ok(Poll::Item(Completion::Transmit {
            cookie,
            flow: 2,
            status: 0,
            tx_status: 0
        }))
    );
}

#[test]
fn wrapped_full_length_batches_and_interleaved_ownership() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 17];
    let (s, mut r, p) = setup(&mut flows, &mut slots);
    assert_eq!(r.create(&s, KEY), Ok(2));
    expect(&mut r, &s, FlowState::Open);
    let mut tx = s.alloc(8, 4);
    tx.write_bytes(0, b"full mac");
    tx.sync_for_device(0, 8);
    for _ in 0..4 {
        let rx = post(&mut r, &s, 7);
        queue_tx(&mut r, &s, &tx, 10, Inject::None);
        receive(&s, 7, Inject::None);
        assert_eq!(r.outstanding().count(), 17);
        let irq = r.controller().irq_handle().take_irq().unwrap();
        assert_eq!(irq.0 & 6, 6);
        r.on_irq(irq);
        for i in 0..10 {
            read_tx(&mut r, &s, i);
            if let Some(page) = rx.get(i as usize) {
                read_rx(&mut r, &s, page, i as usize);
            }
            assert_eq!(u64::from(r.flow(2).unwrap().inflight()), 9 - i);
            assert_eq!(u64::from(r.posted(Buffer::Receive)), 6u64.saturating_sub(i));
        }
        assert_eq!(r.poll(&s, Ring::Transmit), Ok(Poll::Empty));
        assert_eq!(r.poll(&s, Ring::Receive), Ok(Poll::Empty));
        assert_eq!(r.outstanding().count(), 0);
    }
    s.with_device(|m, _| assert_eq!(m.transmitted.len(), 40));
    let mut reports = vec![];
    s.run(r.suspend(&s, |event| reports.push(event))).unwrap();
    assert_eq!(reports, [Completion::Mailbox(brcmfmac::Mailbox::D3_ACK)]);
    s.run(r.resume(&s)).unwrap();
    queue_tx(&mut r, &s, &tx, 4, Inject::None);
    r.delete(&s, 2).unwrap();
    expect(&mut r, &s, FlowState::Draining);
    for i in 0..4 {
        read_tx(&mut r, &s, i);
    }
    assert_eq!(r.flow(2).unwrap().state(), FlowState::Free);
    s.run(r.stop(&s, &p)).unwrap();
}

#[test]
fn partial_head_retains_both_directions() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 12];
    let (s, mut r, p) = setup(&mut flows, &mut slots);
    r.create(&s, KEY).unwrap();
    expect(&mut r, &s, FlowState::Open);
    let rx = post(&mut r, &s, 5);
    let tx = s.alloc(8, 4);
    tx.sync_for_device(0, 8);
    queue_tx(&mut r, &s, &tx, 6, Inject::HoldExtension);
    receive(&s, 5, Inject::HoldExtension);
    for ring in [Ring::Transmit, Ring::Receive] {
        assert_eq!(r.poll(&s, ring), Ok(Poll::Pending));
        assert!(matches!(
            s.run(r.poll_synced(&s, ring)),
            Err(Error::Timeout {
                waiting_for: Wait::Sync,
                ..
            })
        ));
        assert_eq!(r.outstanding().count(), 11);
    }
    s.with_device(|m, cx| {
        m.inject(Inject::None);
        m.work(cx);
    });
    for i in 0..6 {
        read_tx(&mut r, &s, i);
    }
    read_rx(&mut r, &s, &rx[0], 0);
    assert_eq!(
        s.run(r.suspend(&s, |_| panic!())),
        Err(Invalid::Busy.into())
    );
    for (i, page) in rx.iter().enumerate().skip(1) {
        read_rx(&mut r, &s, page, i);
    }
    s.run(r.stop(&s, &p)).unwrap();
}

#[test]
fn invalid_last_packet_does_not_release_the_first() {
    for fault in [
        Inject::DuplicateAggregate,
        Inject::AggregateCount(0),
        Inject::AggregateCount(11),
    ] {
        let mut flows = [Flow::EMPTY; 1];
        let mut slots = [Slot::EMPTY; 17];
        let (s, mut r, p) = setup(&mut flows, &mut slots);
        r.create(&s, KEY).unwrap();
        expect(&mut r, &s, FlowState::Open);
        let _rx = post(&mut r, &s, 7);
        let tx = s.alloc(8, 4);
        tx.sync_for_device(0, 8);
        queue_tx(&mut r, &s, &tx, 10, fault);
        receive(&s, 7, fault);
        for ring in [Ring::Transmit, Ring::Receive, Ring::Transmit] {
            assert!(matches!(
                r.poll(&s, ring),
                Err(Error::Device(Fault::Completion { .. }))
            ));
            assert_eq!(r.outstanding().count(), 17);
        }
        s.run(r.stop(&s, &p)).unwrap();
        let mut ids = Vec::new();
        r.drain_stopped(|id, _| ids.push(id)).unwrap();
        assert_eq!(ids, (1..=17).collect::<Vec<_>>());
    }
}

#[test]
fn partial_delivery_before_firmware_restart_releases_each_cookie_once() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 7];
    let (s, mut r, p) = setup(&mut flows, &mut slots);
    let rx = post(&mut r, &s, 7);
    receive(&s, 7, Inject::None);
    read_rx(&mut r, &s, &rx[0], 0);
    read_rx(&mut r, &s, &rx[1], 1);
    s.with_device(|m, _| m.republish());
    assert_eq!(r.check_firmware(&s), Err(Fault::Restart.into()));
    s.run(r.stop(&s, &p)).unwrap();
    let mut ids = Vec::new();
    r.drain_stopped(|id, _| ids.push(id)).unwrap();
    assert_eq!(ids, [3, 4, 5, 6, 7]);
    assert_eq!(r.aggregation(), AggregateLimits::NONE);
    s.run(r.reload(&s, &p, &image())).unwrap();
    assert_eq!(r.controller().aggregate_offer(), Ok(AggregateLimits::NONE));
    r.start(&s, DEPTH, Wake::InBand).unwrap();
    assert_eq!(r.poll(&s, Ring::Receive), Ok(Poll::Empty));
    let next = post(&mut r, &s, 1);
    receive(&s, 1, Inject::None);
    read_rx(&mut r, &s, &next[0], 0);
    s.run(r.stop(&s, &p)).unwrap();
}

#[test]
fn unsupported_or_unsynchronized_aggregation_stays_unpublished() {
    for (version, features, flags, expected) in [
        (7, Features::DMA_INDEX, 0x0e, A::NONE),
        (9, Features::XOR, 0x0f, A::POST),
        (9, Features::DMA_INDEX | Features::SEQUENCE, 0x0e, A::POST),
        (9, Features::DMA_INDEX, 0x0d, A::TX | A::RX),
    ] {
        let (s, ctrl, p) = booted(ModelConfig {
            version,
            features,
            ..ModelConfig::default()
        });
        s.with_device(|m, _| m.offer_aggregation(flags, 10, 7));
        assert_eq!(ctrl.aggregate_offer().unwrap().modes(), expected);
        let mut flows = [Flow::EMPTY; 1];
        let mut slots = [Slot::EMPTY; 4];
        let mut r = Device::new(ctrl, s.alloc(4096, 128), &mut flows, &mut slots);
        assert_eq!(
            r.start_aggregated(&s, DEPTH, Wake::None, TxTags::NONE, ALL),
            Err(Unsupported::Ipc.into())
        );
        assert_eq!(r.controller().state(), State::Ready);
        assert_eq!(s.with_device(|m, _| m.word(SHARED + 84)), 0);
        r.start_aggregated(&s, DEPTH, Wake::None, TxTags::NONE, expected)
            .unwrap();
        assert_eq!(r.aggregation().modes(), expected);
        if expected == A::POST {
            let rx = post(&mut r, &s, 2);
            receive(&s, 2, Inject::None);
            for (i, page) in rx.iter().enumerate() {
                read_rx(&mut r, &s, page, i);
            }
        } else {
            let first = s.alloc(64, 4);
            let second = s.alloc(64, 4);
            assert_eq!(
                r.post_pair(&s, [(segment(&first), 1), (segment(&second), 2)]),
                Err(Unsupported::Ipc.into())
            );
        }
        s.run(r.stop(&s, &p)).unwrap();
    }
}
#[test]
fn bad_limits_and_lost_hostcap() {
    let (s, ctrl, p) = booted(ModelConfig::default());
    s.with_device(|m, _| m.offer_aggregation(0xff, 11, 0));
    assert_eq!(ctrl.aggregate_offer().unwrap().modes(), A::POST);
    s.with_device(|m, _| m.offer_aggregation(0x0e, 5, 3));
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 2];
    let mut r = Device::new(ctrl, s.alloc(4096, 128), &mut flows, &mut slots);
    for depths in [Depths { tx: 2, ..DEPTH }, Depths { rx: 2, ..DEPTH }] {
        assert_eq!(
            r.start_aggregated(&s, depths, Wake::None, TxTags::NONE, ALL),
            Err(Invalid::Config.into())
        );
    }
    s.with_device(|m, _| m.inject(Inject::RefuseAggregation));
    assert_eq!(
        r.start_aggregated(&s, DEPTH, Wake::None, TxTags::NONE, ALL),
        Err(Fault::Shared {
            address: SHARED + 132
        }
        .into())
    );
    assert_eq!(r.controller().state(), State::Failed);
    assert_eq!(s.with_device(|m, _| m.word(SHARED + 84)), 0);
    s.run(r.stop(&s, &p)).unwrap();
}

#[test]
fn pair_preflight_is_atomic() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 3];
    let (s, mut r, p) = setup(&mut flows, &mut slots);
    let first = s.alloc(48, 8);
    let second = s.alloc(48, 8);
    let third = s.alloc(48, 8);
    let fourth = s.alloc(48, 8);
    let input = [(segment(&first), 1), (segment(&second), 2)];
    for bad in [
        segment(&first),
        Segment::new(first.bus_addr().offset(47), 22),
        Segment::new(second.bus_addr(), 21),
        Segment::new(BusAddr(u64::MAX), 2),
    ] {
        assert_eq!(
            r.post_pair(&s, [input[0], (bad, 3)]),
            Err(Invalid::Dma.into())
        );
        assert_eq!(r.outstanding().count(), 0);
        assert_eq!(r.posted(Buffer::Receive), 0);
    }
    assert_eq!(r.post_pair(&s, input), Ok([1, 2]));
    assert_eq!(
        r.post_pair(&s, [(segment(&third), 3), (segment(&fourth), 4)]),
        Err(Invalid::Token.into())
    );
    assert_eq!(r.outstanding().count(), 2);
    s.run(r.stop(&s, &p)).unwrap();
}

proptest! {
    #[test]
    fn paired_descriptor_offsets(ids in any::<[u32;2]>(),a in any::<u64>(),b in any::<u64>(),n in 0u32..65540,m in 0u32..65540){
        let input=[Segment::new(BusAddr(a),n),Segment::new(BusAddr(b),m)];
        let end=|base:u64,bytes:u32|u128::from(base)+u128::from(bytes);
        let valid=ids[0]!=ids[1]&&!ids.contains(&0)&&(1..=65535).contains(&n)&&(1..=65535).contains(&m)
                &&end(a,n)<=1u128<<64&&end(b,m)<=1u128<<64&&(end(a,n)<=u128::from(b)||end(b,m)<=u128::from(a));
        let encoded=aggregate::pair(ids,input);
        prop_assert_eq!(encoded.is_ok(),valid);
        if let Ok(raw)=encoded{
            prop_assert_eq!(&raw.0[..4],&[0x31,2,0,0]);
            prop_assert_eq!(&raw.0[4..6],&(n as u16).to_le_bytes());
            prop_assert_eq!(&raw.0[6..8],&(m as u16).to_le_bytes());
            prop_assert_eq!(&raw.0[8..12],&ids[0].to_le_bytes());
            prop_assert_eq!(&raw.0[12..16],&ids[1].to_le_bytes());
            prop_assert_eq!(&raw.0[16..24],&a.to_le_bytes());
            prop_assert_eq!(&raw.0[24..32],&b.to_le_bytes());
        }
    }
    #[test]
    fn valid_only_for_negotiated_limits(tx in 0u8..12,rx in 0u8..9,count in 0u8..14,flags in any::<u8>()){
        let limits=AggregateLimits::advertised(Features::DMA_INDEX,flags,tx,rx);
        for (kind,bit,max,limit,first) in [(0x30,4,tx,10,4),(0x32,8,rx,7,2)]{
            let mut r=Response([0;40]);
            r.0[..2].copy_from_slice(&[kind,count]);
            let header=Header::parse(limits,&r);
            prop_assert_eq!(header.is_ok(),flags&bit!=0&&count>0&&count<=max&&max<=limit);
            if let Ok(h)=header{
                prop_assert_eq!(h.count(),count);
                prop_assert_eq!(h.extended(),count>first);
            }
        }
    }
}
