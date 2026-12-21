//! Transaction atomicity, event validation, ring wrap and recycling.
mod common;
use common::{boot, bytes, open, ring};
use hw::{BusAddr, DmaBuffer, Segment, time::us};
use qcom_gsi::{
    Buffers, ChannelKind, Code, Error, EventRing, Fault, Invalid, Part, Prefetch, Queues, Slot,
    regs,
};
use qcom_gsi_model::{Event, Model};
use sim::{DMA_BASE, Sim};
#[test]
fn mixed_chains_wrap_and_publish_once() {
    let s = Sim::new(Model::default(), BusAddr(0x8_0000_0000));
    let mut c = boot(&s);
    let mut slots = [Slot::new(); 8];
    let mut q = open(&s, &mut c, ChannelKind::Command, &mut slots);
    let op = Part::Immediate {
        opcode: 0x2010,
        payload: bytes(&s, &[0; 16]),
    };
    let first = Part::Data(bytes(&s, b"fragment"));
    let second = Part::Data(bytes(&s, b" two"));
    assert!(!q.published(0));
    assert!(!q.published(1));
    assert!(q.check_range(first.segment().unwrap()).is_ok());
    assert_eq!(
        q.check_range(Segment::new(BusAddr(u64::MAX), 8)),
        Err(Invalid::Part.into())
    );
    for batch in 0..9u64 {
        for i in 0..2 {
            q.stage(0, &[op, first, second], batch * 2 + i, i == 1)
                .unwrap();
        }
        assert_eq!(q.free(0), Ok(1));
        assert_eq!(
            q.stage(0, &[first, second], 0, true),
            Err(Invalid::Credits.into())
        );
        assert_eq!(q.poll(&s), Ok(None));
        assert!(!q.published(0));
        assert!(q.publish(&s, 0).unwrap());
        assert!(q.published(0));
        assert!(!q.publish(&s, 0).unwrap());
        assert!(s.irq_asserted());
        assert_eq!(c.service().unwrap().ready, 1 << 5);
        assert_eq!(q.available(), Ok(2));
        let mut tags = vec![];
        assert_eq!(
            q.drain(&s, 3, |done| {
                tags.push(done.transaction.tag);
                assert_eq!((done.transaction.entries, done.transaction.bytes), (3, 12));
                assert_eq!(done.code, Code::End);
            }),
            Ok(2)
        );
        assert_eq!(tags, [batch * 2, batch * 2 + 1]);
        assert_eq!(q.pending(), 0);
        assert!(!q.published(0));
        s.with_device(|m, _| {
            for i in 0..2 {
                let tx = m.tx.pop_front().unwrap();
                assert_eq!(tx.parts[0].kind, 3);
                assert_eq!(tx.parts[0].parameter, 0x2010);
                assert_eq!(tx.parts[1].flags, 1);
                assert_eq!(tx.parts[2].flags, if i == 0 { 0x600 } else { 0x200 });
                assert_eq!(tx.packet, b"fragment two");
            }
        });
    }
    s.run(c.release(&s, &mut q)).unwrap();
}
#[test]
fn gci_out_of_order_shared_with_default_rx_and_shadow_producer() {
    let s = Sim::new(Model::default(), BusAddr(0x1_8000_0000));
    let mut c = boot(&s);
    let mut coal = [Slot::new(); 4];
    let mut normal = [Slot::new(); 8];
    let mut mapped = ring(&s, 4, ChannelKind::Coalescing, &mut coal);
    mapped.channel = mapped.channel.managed(Prefetch::Smart, 7);
    let mut q = Queues::new(
        s.mmio(),
        EventRing::new(1),
        Buffers {
            channels: [mapped, ring(&s, 5, ChannelKind::Receive, &mut normal)],
            events: s.alloc(64, 64),
            update: Some(s.alloc(8, 8)),
        },
    )
    .unwrap();
    s.run(c.setup(&s, &mut q)).unwrap();
    s.run(c.start(&s, &mut q)).unwrap();
    let buffers = [
        s.alloc(32, 32),
        s.alloc(32, 32),
        s.alloc(32, 32),
        s.alloc(32, 32),
    ];
    let part = |i: usize| Part::Data(Segment::new(buffers[i].bus_addr(), 32));
    for i in 0..2 {
        q.stage(0, &[part(i)], 10 + i as u64, true).unwrap();
    }
    q.publish(&s, 0).unwrap();
    q.submit(&s, 1, &[part(2)], 12, true).unwrap();
    assert_eq!(q.credits(), 0);
    assert_eq!(
        q.submit(&s, 1, &[part(3)], 13, true),
        Err(Invalid::Credits.into())
    );
    s.with_device(|m, cx| {
        assert_eq!(m.get(regs::CH_C_QOS.at(4, 128)), 0x0107_0801);
        assert_eq!(m.get(regs::CH_C_SCRATCH_2.at(4, 128)), 0);
        assert!(m.deliver(cx, 4, 1, b"second", 3));
        assert!(m.deliver(cx, 5, 0, &[0x42; 50], 0));
    });
    let done = q.poll(&s).unwrap().unwrap();
    assert_eq!(
        (done.transaction.tag, done.vector, done.reported),
        (11, Some(3), 6)
    );
    assert_eq!(q.free(0), Ok(1));
    q.submit(&s, 0, &[part(3)], 13, true).unwrap();
    let default = q.poll(&s).unwrap().unwrap();
    assert_eq!(default.transaction.tag, 12);
    assert_eq!(
        (default.vector, default.reported, default.code),
        (None, 32, Code::Overflow)
    );
    s.with_device(|m, cx| {
        assert!(m.deliver(cx, 4, 0, b"first", 2));
        assert!(m.deliver(cx, 4, 0, b"third", 0));
    });
    let mut tags = Vec::new();
    q.drain(&s, 3, |r| tags.push((r.transaction.tag, r.vector)))
        .unwrap();
    assert_eq!(tags, [(10, Some(2)), (13, Some(0))]);
    for b in &buffers {
        b.sync_for_cpu(0, 32);
    }
    assert_eq!(buffers[0].read_u8(0), b'f');
    assert_eq!(buffers[1].read_u8(0), b's');
    assert_eq!(buffers[2].read_u8(0), 0x42);
    assert_eq!(buffers[3].read_u8(0), b't');
    assert_eq!(q.free(0), Ok(3));
    assert_eq!(q.credits(), 3);
    s.run(c.release(&s, &mut q)).unwrap();
}
#[test]
fn invalid_component_fails_before_staging_any_descriptor() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = boot(&s);
    let mut slots = [Slot::new(); 8];
    let mut q = open(&s, &mut c, ChannelKind::Command, &mut slots);
    let dma = Part::Data(bytes(&s, b"ABCD"));
    for bad in [
        Part::Data(Segment::default()),
        Part::Data(Segment::new(BusAddr(u64::MAX), 4)),
        Part::Immediate {
            opcode: 0,
            payload: Segment::new(BusAddr(4), 4),
        },
    ] {
        assert_eq!(q.stage(0, &[dma, bad], 0, true), Err(Invalid::Part.into()));
    }
    let ring_addr = s.with_device(|m, _| {
        BusAddr(
            u64::from(m.get(regs::CH_C_CNTXT_2.at(3, 128)))
                | u64::from(m.get(regs::CH_C_CNTXT_3.at(3, 128))) << 32,
        )
    });
    assert_eq!(
        q.stage(0, &[Part::Data(Segment::new(ring_addr, 4))], 0, true),
        Err(Invalid::Overlap.into())
    );
    assert_eq!(q.pending(), 0);
    assert_eq!(q.free(0), Ok(7));
    assert!(!q.publish(&s, 0).unwrap());
    assert_eq!(q.submit(&s, 1, &[dma], 0, true), Err(Invalid::Index.into()));
    assert_eq!(
        q.submit(&s, 0, &[dma; 5], 0, true),
        Err(Invalid::Part.into())
    );
    s.run(c.release(&s, &mut q)).unwrap();
}
#[test]
fn every_malformed_completion_retains_the_lease_until_reset() {
    for bad in 0..7 {
        let s = Sim::new(Model::default(), DMA_BASE);
        let mut c = boot(&s);
        let mut slots = [Slot::new(); 8];
        let mut q = open(&s, &mut c, ChannelKind::Receive, &mut slots);
        let part = Part::Data(bytes(&s, b"abcd"));
        assert!(q.stage(0, &[Part::Nop], 33, false).is_err());
        assert!(q.stage(0, &[part, part], 33, false).is_err());
        q.submit(&s, 0, &[part], 34, true).unwrap();
        s.with_device(|m, cx| {
            let rx = m.rx[0];
            let mut event = Event {
                channel: 3,
                reference: rx.reference,
                vector: None,
                length: 2,
                code: 2,
                interrupt: true,
            };
            match bad {
                0 => event.reference += 16,
                1 => event.reference ^= 1 << 32,
                2 => event.length = 5,
                3 => event.code = 67,
                4 => event.channel = 6,
                5 => event.vector = Some(0),
                _ => event.reference += 1,
            }
            m.post_to(cx, 5, event);
        });
        let error = if bad == 2 {
            Fault::Count
        } else if bad == 3 {
            Fault::Event(67)
        } else {
            Fault::Mismatch
        };
        for _ in 0..2 {
            assert_eq!(q.poll(&s), Err(error.into()));
        }
        assert_eq!(q.pending(), 1);
        assert_eq!(q.cancelled(), None);
        s.run(c.reset(&s, &mut q)).unwrap();
        assert_eq!(q.cancelled().unwrap().tag, 34);
        assert_eq!(q.pending(), 0);
        s.run(c.release(&s, &mut q)).unwrap();
    }
}
#[test]
fn partial_batch_delivery_never_completes_a_later_or_unpublished_chain() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = boot(&s);
    let mut slots = [Slot::new(); 8];
    let mut q = open(&s, &mut c, ChannelKind::Command, &mut slots);
    s.with_device(|m, _| m.defer = true);
    q.submit(&s, 0, &[Part::Nop], 1, true).unwrap();
    q.submit(&s, 0, &[Part::Nop], 2, true).unwrap();
    q.stage(0, &[Part::Nop], 3, true).unwrap();
    s.with_device(|m, cx| {
        let mut event = m.deferred.pop_front().unwrap();
        m.post(cx, event);
        event.reference += 32;
        m.post(cx, event);
    });
    let mut done = Vec::new();
    assert_eq!(
        q.drain(&s, 4, |r| done.push(r.transaction.tag)),
        Err(Fault::Mismatch.into())
    );
    assert_eq!(done, [1]);
    assert_eq!(q.pending(), 2);
    assert_eq!(q.poll(&s), Err(Fault::Mismatch.into()));
    s.run(c.release(&s, &mut q)).unwrap();
    assert_eq!(q.cancelled().unwrap().tag, 2);
    assert_eq!(q.cancelled().unwrap().tag, 3);
}
#[test]
fn interrupt_moderation_and_cursor_faults() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = boot(&s);
    let mut slots = [Slot::new(); 8];
    let mut q = Queues::new(
        s.mmio(),
        EventRing {
            id: 1,
            count: 2,
            ticks: 8,
            enabled: true,
        },
        Buffers {
            channels: [ring(&s, 0, ChannelKind::Command, &mut slots)],
            events: s.alloc(128, 128),
            update: None,
        },
    )
    .unwrap();
    s.run(c.setup(&s, &mut q)).unwrap();
    s.run(c.start(&s, &mut q)).unwrap();
    q.submit(&s, 0, &[Part::Nop], 0, true).unwrap();
    assert!(!s.irq_asserted());
    s.advance(us(260));
    assert!(s.irq_asserted());
    assert_eq!(c.service().unwrap().ready, 2);
    q.submit(&s, 0, &[Part::Nop], 1, true).unwrap();
    q.submit(&s, 0, &[Part::Nop], 2, true).unwrap();
    assert!(s.irq_asserted());
    c.interrupt(1, false).unwrap();
    assert!(!s.irq_asserted());
    assert_eq!(q.drain(&s, 8, |_| {}), Ok(3));
    c.interrupt(1, true).unwrap();
    assert_eq!(c.service().unwrap().ready, 2);
    s.with_device(|m, _| m.set(regs::EV_CH_E_CNTXT_4.at(1, 128), 3));
    assert_eq!(q.available(), Err(Fault::Cursor(3).into()));
    s.with_device(|m, _| m.vanish());
    assert_eq!(q.available(), Err(Error::Gone));
}

#[test]
fn heterogeneous_retention_honors_gci_and_keeps_completions() {
    for (coal, normal) in [(4, 5), (5, 4)] {
        let s = Sim::new(Model::default(), DMA_BASE);
        let mut c = boot(&s);
        let mut command = [Slot::new(); 4];
        let mut first = [Slot::new(); 4];
        let mut second = [Slot::new(); 4];
        let mut tx = open(&s, &mut c, ChannelKind::Transmit, &mut command);
        let mut rx = Queues::new(
            s.mmio(),
            EventRing::new(1),
            Buffers {
                channels: [
                    ring(&s, normal, ChannelKind::Receive, &mut first),
                    ring(&s, coal, ChannelKind::Coalescing, &mut second),
                ],
                events: s.alloc(128, 128),
                update: Some(s.alloc(8, 8)),
            },
        )
        .unwrap();
        s.run(c.setup(&s, &mut rx)).unwrap();
        s.run(c.start(&s, &mut rx)).unwrap();
        c.retention(0x38, 0x22).unwrap();
        assert!(c.retention(0x30, 0x22).is_err());
        assert!(c.retention(0x38, 0x20).is_err());
        assert!(!rx.group().quiet().unwrap());
        let a = s.alloc(64, 64);
        let b = s.alloc(64, 64);
        let part = |d: &sim::SimDma<Model>| Part::Data(Segment::new(d.bus_addr(), 64));
        rx.submit(&s, 0, &[part(&a)], 44, true).unwrap();
        rx.stage(1, &[part(&b)], 55, true).unwrap();
        assert!(!rx.group().quiet().unwrap());
        rx.publish(&s, 1).unwrap();
        let tx_part = Part::Data(bytes(&s, b"group continuity"));
        tx.submit(&s, 0, &[tx_part], 9, true).unwrap();
        assert!(!tx.group().quiet().unwrap());
        tx.poll(&s).unwrap().unwrap();
        {
            let mut groups = [rx.group(), tx.group()];
            for g in &mut groups {
                assert!(g.quiet().unwrap());
                s.run(g.pause(&mut c, &s)).unwrap();
                assert!(g.quiet().unwrap());
            }
            s.with_device(|m, cx| assert!(!m.deliver(cx, coal, 0, b"sleep", 1)));
            for g in &mut groups {
                s.run(g.start(&mut c, &s)).unwrap();
            }
        }
        s.with_device(|m, cx| {
            let suffix = &m.commands[m.commands.len() - 6..];
            let ids: Vec<_> = suffix
                .iter()
                .map(|(r, v)| {
                    assert_eq!(*r, regs::CH_CMD);
                    (v >> 24, *v as u8)
                })
                .collect();
            assert_eq!(
                ids,
                [
                    (2, coal),
                    (2, normal),
                    (2, 3),
                    (1, coal),
                    (1, normal),
                    (1, 3)
                ]
            );
            assert!(m.deliver(cx, coal, 0, b"awake", 2));
        });
        assert!(!rx.group().quiet().unwrap());
        let event = rx.poll(&s).unwrap().unwrap();
        assert_eq!((event.transaction.tag, event.vector), (55, Some(2)));
        assert!(!rx.group().quiet().unwrap());
        b.sync_for_cpu(0, 64);
        assert_eq!(b.read_u8(0), b'a');
        s.run(c.release(&s, &mut rx)).unwrap();
        assert_eq!(rx.cancelled().unwrap().tag, 44);
        s.run(c.release(&s, &mut tx)).unwrap();
        c.retention(0, 0).unwrap();
        c.shutdown(&s).unwrap();
    }
}
