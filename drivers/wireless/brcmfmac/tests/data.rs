//! DMA and TCM index layouts, mixed traffic and malformed replies.
mod common;
use brcmfmac::{
    Buffer, Command, Completion, Device, Error, Fault, Features, Flow, FlowState, Invalid, Poll,
    Ring, Slot, Wait, Wake,
};
use brcmfmac_model::{Fault as Inject, ModelConfig};
use common::*;
use hw::{
    BusAddr, DmaBuffer, Segment,
    time::{ms, us},
};

fn expect_flow(dev: &mut Radio<'_>, s: &S, flow: u16, state: FlowState) {
    assert_eq!(
        dev.poll(s, Ring::Control),
        Ok(Poll::Item(Completion::Flow {
            flow,
            state,
            status: 0
        }))
    );
}

#[test]
fn wrap_both_index_styles_and_both_widths() {
    for features in [
        Features::DMA_INDEX,
        Features::DMA_INDEX | Features::SHORT | Features::DAR,
        Features::SEQUENCE | Features::SHORT,
        Features::XOR | Features::READY,
    ] {
        let mut flows = [Flow::EMPTY; 2];
        let mut slots = [Slot::EMPTY; 8];
        let (s, mut d, p) = running(
            ModelConfig {
                features,
                ..ModelConfig::default()
            },
            Wake::None,
            &mut flows,
            &mut slots,
        );
        let irq = d.controller().irq_handle();
        assert_eq!(d.create(&s, KEY), Ok(2));
        assert!(s.irq_asserted());
        d.on_irq(irq.take_irq().unwrap());
        assert_ne!(d.take_pending().0, 0);
        assert!(!s.irq_asserted());
        expect_flow(&mut d, &s, 2, FlowState::Open);
        let mut tx = s.alloc(4, 4);
        tx.write_bytes(0, b"data");
        tx.sync_for_device(0, 4);
        let rx = s.alloc(128, 8);
        for i in 0..12 {
            d.transmit(&s, 2, &HEADER, 3, segment(&tx), i).unwrap();
            d.post(&s, Buffer::Receive, segment(&rx), i + 100).unwrap();
            assert!(s.with_device(|m, cx| m.receive(cx, 0, b"packet", 0)));
            assert_eq!(
                d.poll(&s, Ring::Transmit),
                Ok(Poll::Item(Completion::Transmit {
                    cookie: i,
                    flow: 2,
                    status: 0,
                    tx_status: 0
                }))
            );
            assert_eq!(
                d.poll(&s, Ring::Receive),
                Ok(Poll::Item(Completion::Receive {
                    cookie: i + 100,
                    interface: 0,
                    status: 0,
                    offset: 8,
                    length: 6,
                    flags: 0,
                    rx_status: [0; 2]
                }))
            );
            rx.sync_for_cpu(8, 6);
            let mut data = [0; 6];
            rx.read_bytes(8, &mut data);
            assert_eq!(&data, b"packet");
        }
        assert_eq!(d.posted(Buffer::Receive), 0);
        assert_eq!(d.poll(&s, Ring::Receive), Ok(Poll::Empty));
        s.with_device(|m, _| {
            assert_eq!(m.transmitted.len(), 12);
            assert_eq!(&m.transmitted[11][..14], &HEADER.encode());
            assert_eq!(&m.transmitted[11][14..], b"data");
        });
        s.run(d.stop(&s, &p)).unwrap();
    }
}

#[test]
fn control_transaction_and_asynchronous_events() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 3];
    let (s, mut d, _) = active(&mut flows, &mut slots);
    let response = s.alloc(64, 8);
    let event = s.alloc(64, 8);
    let mut inbuf = s.alloc(4, 4);
    inbuf.write_bytes(0, b"foo\0");
    inbuf.sync_for_device(0, 4);
    let cmd = Command {
        interface: 1,
        code: 262,
        input: segment(&inbuf),
        output: 64,
    };
    assert_eq!(d.ioctl(&s, cmd), Err(Invalid::Command.into()));
    d.post(&s, Buffer::Response, segment(&response), 8).unwrap();
    d.post(&s, Buffer::Event, segment(&event), 9).unwrap();
    assert!(s.with_device(|m, cx| {
        m.replies.push_back((-23, b"reply".to_vec()));
        m.event(cx, 1, b"event")
    }));
    let transaction = d.ioctl(&s, cmd).unwrap();
    assert_eq!(d.ioctl(&s, cmd), Err(Invalid::Busy.into()));
    assert_eq!(
        d.poll(&s, Ring::Control),
        Ok(Poll::Item(Completion::Event {
            cookie: 9,
            interface: 1,
            status: 0,
            offset: 8,
            length: 5,
            sequence: 0
        }))
    );
    assert_eq!(
        d.poll(&s, Ring::Control),
        Ok(Poll::Item(Completion::Ack {
            transaction,
            status: 0
        }))
    );
    assert_eq!(d.command(), Some((cmd, transaction, true)));
    assert_eq!(
        d.poll(&s, Ring::Control),
        Ok(Poll::Item(Completion::Reply {
            cookie: 8,
            transaction,
            status: -23,
            length: 5
        }))
    );
    assert_eq!(d.command(), None);
    response.sync_for_cpu(0, 5);
    let mut data = [0; 5];
    response.read_bytes(0, &mut data);
    assert_eq!(&data, b"reply");
    event.sync_for_cpu(8, 5);
    event.read_bytes(8, &mut data);
    assert_eq!(&data, b"event");
    assert_eq!(d.outstanding().count(), 0);
    s.with_device(|m, _| assert_eq!(m.commands, vec![(262, b"foo\0".to_vec())]));
}

#[test]
fn failed_and_successful_flow_transitions() {
    let mut flows = [Flow::EMPTY; 2];
    let mut slots = [Slot::EMPTY; 8];
    let (s, mut d, _) = active(&mut flows, &mut slots);
    let payload = s.alloc(16, 4);
    s.with_device(|m, _| m.inject(Inject::Flow));
    let flow = d.create(&s, KEY).unwrap();
    assert_eq!(d.create(&s, KEY), Err(Invalid::Flow.into()));
    assert_eq!(
        d.poll(&s, Ring::Control),
        Ok(Poll::Item(Completion::Flow {
            flow,
            status: -5,
            state: FlowState::Free
        }))
    );
    s.with_device(|m, _| m.inject(Inject::None));
    assert_eq!(d.create(&s, KEY), Ok(flow));
    expect_flow(&mut d, &s, flow, FlowState::Open);
    d.suspend_flow(&s, flow).unwrap();
    expect_flow(&mut d, &s, flow, FlowState::Suspended);
    assert_eq!(
        d.transmit(&s, flow, &HEADER, 1, segment(&payload), 42),
        Err(Invalid::Flow.into())
    );
    d.resume_flow(&s, flow).unwrap();
    expect_flow(&mut d, &s, flow, FlowState::Open);
    d.flush(&s, flow).unwrap();
    expect_flow(&mut d, &s, flow, FlowState::Open);
    d.transmit(&s, flow, &HEADER, 1, segment(&payload), 42)
        .unwrap();
    d.delete(&s, flow).unwrap();
    expect_flow(&mut d, &s, flow, FlowState::Draining);
    assert_eq!(d.create(&s, KEY), Err(Invalid::Flow.into()));
    d.poll(&s, Ring::Transmit).unwrap();
    assert_eq!(d.flow(flow).unwrap().state(), FlowState::Free);
    assert_eq!(d.create(&s, KEY), Ok(flow));
    expect_flow(&mut d, &s, flow, FlowState::Open);
}

#[test]
fn no_slot_or_full_ring_does_not_publish() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 4];
    let (s, mut d, _) = active(&mut flows, &mut slots);
    s.with_device(|m, _| m.inject(Inject::Pause));
    for i in 0..3 {
        d.post(&s, Buffer::Receive, segment(&s.alloc(48, 8)), i)
            .unwrap();
    }
    assert_eq!(
        d.post(&s, Buffer::Receive, segment(&s.alloc(48, 8)), 4),
        Err(Invalid::Full.into())
    );
    assert_eq!(d.outstanding().count(), 3);
    d.post(&s, Buffer::Event, segment(&s.alloc(48, 8)), 42)
        .unwrap();
    assert_eq!(
        d.post(&s, Buffer::Event, segment(&s.alloc(48, 8)), 43),
        Err(Invalid::Token.into())
    );
    s.with_device(|m, cx| {
        m.inject(Inject::None);
        m.work(cx);
        assert!(m.receive(cx, 0, b"abc", 4));
    });
    d.poll(&s, Ring::Receive).unwrap();
    d.post(&s, Buffer::Receive, segment(&s.alloc(48, 8)), 4)
        .unwrap();
}

#[test]
fn index_and_segment_range_checks() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 1];
    let (s, mut d, _) = active(&mut flows, &mut slots);
    for seg in [
        Segment::new(BusAddr(0), 0),
        Segment::new(BusAddr(u64::MAX - 1), 16),
        Segment::new(BusAddr(0), 65536),
    ] {
        assert_eq!(
            d.post(&s, Buffer::Receive, seg, 1),
            Err(Invalid::Dma.into())
        );
    }
    s.with_device(|m, cx| m.device_index(cx, 1, 4));
    assert_eq!(
        d.post(&s, Buffer::Receive, segment(&s.alloc(64, 4)), 1),
        Err(Fault::Index { ring: 1, index: 4 }.into())
    );
    assert_eq!(d.outstanding().count(), 0);
}

#[test]
fn corrupt_completions_leave_the_buffer_mapped() {
    for fault in [Inject::Length, Inject::Packet] {
        let mut flows = [Flow::EMPTY; 1];
        let mut slots = [Slot::EMPTY; 2];
        let (s, mut d, p) = active(&mut flows, &mut slots);
        d.post(&s, Buffer::Receive, segment(&s.alloc(64, 8)), 42)
            .unwrap();
        s.with_device(|m, cx| {
            m.inject(fault);
            assert!(m.receive(cx, 0, b"short", 0));
        });
        assert!(matches!(
            d.poll(&s, Ring::Receive),
            Err(Error::Device(Fault::Completion { .. }))
        ));
        assert_eq!(d.outstanding().count(), 1);
        s.run(d.stop(&s, &p)).unwrap();
        let (_ctrl, arena) = d.into_buffers();
        assert!(arena.len() >= 512);
        assert!(slots[0].packet().is_some());
    }
}

#[test]
fn mismatched_reply_after_ack() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 2];
    let (s, mut d, _) = active(&mut flows, &mut slots);
    s.with_device(|m, _| m.inject(Inject::Transaction));
    d.post(&s, Buffer::Response, segment(&s.alloc(48, 8)), 2)
        .unwrap();
    d.ioctl(
        &s,
        Command {
            input: Segment::default(),
            interface: 0,
            code: 1,
            output: 4,
        },
    )
    .unwrap();
    d.poll(&s, Ring::Control).unwrap();
    assert!(matches!(
        d.poll(&s, Ring::Control),
        Err(Error::Device(Fault::Completion { kind: 12, .. }))
    ));
    assert_eq!(d.posted(Buffer::Response), 1);
}

#[test]
fn delayed_completion_is_rechecked_and_times_out() {
    for feature in [Features::SEQUENCE, Features::XOR] {
        let mut flows = [Flow::EMPTY; 1];
        let mut slots = [Slot::EMPTY; 2];
        let (s, mut d, _) = running(
            ModelConfig {
                features: feature,
                ..ModelConfig::default()
            },
            Wake::None,
            &mut flows,
            &mut slots,
        );
        s.with_device(|m, _| m.inject(Inject::Split(us(35))));
        let flow = d.create(&s, KEY).unwrap();
        assert_eq!(d.poll(&s, Ring::Control), Ok(Poll::Pending));
        let status = s
            .run_within(ms(1), d.poll_synced(&s, Ring::Control))
            .expect("bounded");
        assert_eq!(
            status,
            Ok(Some(Completion::Flow {
                flow,
                status: 0,
                state: FlowState::Open
            }))
        );
        s.with_device(|m, _| m.inject(Inject::Split(ms(1))));
        d.delete(&s, flow).unwrap();
        assert!(matches!(
            s.run(d.poll_synced(&s, Ring::Control)),
            Err(Error::Timeout {
                waiting_for: Wait::Sync,
                ..
            })
        ));
    }
}

#[test]
fn short_or_unaddressable_dma_arena_is_rejected() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 2];
    let (s, c, _) = booted(ModelConfig::default());
    let mut d = Device::new(c, s.alloc(128, 128), &mut flows, &mut slots);
    assert_eq!(d.start(&s, DEPTHS, Wake::None), Err(Invalid::Dma.into()));
}
#[test]
fn removed_endpoint_stops_pending_dma_and_irq_delivery() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 4];
    let (s, mut radio, _) = active(&mut flows, &mut slots);
    let mut rx = s.alloc(128, 8);
    let mut event = s.alloc(128, 8);
    rx.zero(0, 128);
    event.zero(0, 128);
    rx.sync_for_device(0, 128);
    event.sync_for_device(0, 128);
    radio.post(&s, Buffer::Event, segment(&event), 8).unwrap();
    radio.post(&s, Buffer::Receive, segment(&rx), 9).unwrap();
    s.with_device(|m, _| m.inject(Inject::Split(ms(1))));
    radio.create(&s, KEY).unwrap();
    assert!(s.irq_asserted());
    let irq = radio.controller().irq_handle();
    s.with_device(|m, _| m.vanish());
    assert!(!s.irq_asserted());
    assert_eq!(irq.take_irq(), Err(Error::Gone));
    radio.release_removed(&s);
    let (_, arena) = radio.into_buffers();
    let snapshot = || {
        let mut bytes = vec![0; arena.len()];
        arena.sync_for_cpu(0, bytes.len());
        arena.read_bytes(0, &mut bytes);
        bytes
    };
    let before = snapshot();
    s.with_device(|m, cx| {
        m.indicate(cx, 1);
        m.work(cx);
        m.device_index(cx, 0, 1);
        assert!(!m.receive(cx, 0, b"ignored", 0));
        assert!(!m.event(cx, 0, b"ignored"));
    });
    s.advance(ms(2));
    assert_eq!(snapshot(), before);
    assert!(!s.irq_asserted());
    for b in [&rx, &event] {
        b.sync_for_cpu(0, 128);
        let mut bytes = [1; 128];
        b.read_bytes(0, &mut bytes);
        assert_eq!(bytes, [0; 128]);
    }
}
