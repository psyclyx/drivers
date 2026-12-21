//! AP and CP end markers, queue steering, and ring ownership.
mod common;
use common::*;
use cpif::{
    Flags,
    pktproc::{End, REAR},
};
use exynos_pktproc::{Fault, Invalid};
use hw::Segment;
use ipc::Datagram;
use proptest::prelude::*;
use sim::DMA_BASE;

#[test]
fn quota_and_wrap() {
    let (s, mut c) = up();
    for batch in [9, 7, 15, 4] {
        for i in 0..batch {
            assert!(c.stage(&s, 1, CHANNEL, &[i as u8; 61]).unwrap());
        }
        assert_eq!(s.with_device(|m, cx| m.collect(cx, 1)), Ok(0));
        let space = c.tx_space(&s, 1).unwrap();
        assert_eq!(space.free, 15 - batch);
        assert_eq!(space.staged, batch);
        assert!(c.tx_pending(&s).unwrap());
        assert_eq!(c.notification(), Flags::NONE);
        assert_eq!(c.publish(&s, 1), Ok(batch));
        assert_eq!(c.publish(&s, 1), Ok(0));
        assert_eq!(c.notification(), Flags::SEND_RAW);
        assert_eq!(c.tx_space(&s, 1).unwrap().pending, batch);
        c.notified();
        s.with_device(|m, cx| {
            m.packets.clear();
            assert_eq!(m.collect(cx, 1), Ok(batch));
            for (i, p) in m.packets.iter().enumerate() {
                assert_eq!(p.data, vec![i as u8; 61]);
                assert_eq!(p.descriptor.length, 61 + 76);
                assert_eq!(
                    p.descriptor.last,
                    (i + 1) % 4 == 0 || i + 1 == batch as usize
                );
                assert_eq!(p.descriptor.channel(), CHANNEL);
            }
        });
        assert!(!c.tx_pending(&s).unwrap());
        assert_eq!(c.tx_space(&s, 1).unwrap().free, 15);
    }
}
#[test]
fn ack_priority_and_unrestricted_peer() {
    let (s, mut c) = up_with(config(), End::Peer);
    let pure = tcp(0x10, &[]);
    let data = tcp(0x10, b"x");
    assert_eq!(c.select_tx(&pure), Ok(0));
    for frame in [tcp(0x18, &[]), data.clone(), vec![0xff; 20]] {
        assert_eq!(c.select_tx(&frame), Ok(1));
    }
    let mut port = c.port(&s, 1).unwrap();
    assert!(port.try_send_to(CHANNEL, &pure).unwrap());
    assert!(port.try_send_to(CHANNEL, &data).unwrap());
    s.with_device(|m, cx| {
        assert_eq!(m.collect(cx, 0), Ok(1));
        assert_eq!(m.collect(cx, 1), Ok(1));
        assert_eq!(m.packets[0].data, pure);
        assert_eq!(m.packets[1].data, data);
        assert!(!m.packets.iter().any(|p| p.descriptor.last));
    });
}
#[test]
fn slot_access_checks() {
    let (s, mut c) = up();
    let slot = c.tx_slot(&s, 1).unwrap().unwrap();
    assert_eq!(slot.len, 180);
    s.with_device(|_, cx| cx.write(slot.addr, b"test"));
    let wrong = Segment::new(slot.addr.offset(1), 4);
    assert_eq!(
        c.stage_slot(&s, 1, CHANNEL, wrong),
        Err(Invalid::Segment.into())
    );
    assert_eq!(
        c.stage(&s, 1, CHANNEL, &[0; 181]),
        Err(Invalid::Length(181).into())
    );
    assert_eq!(c.stage(&s, 1, 245, &[0]), Err(Invalid::Channel(245).into()));
    assert_eq!(c.stage(&s, 2, CHANNEL, &[0]), Err(Invalid::Queue(2).into()));
    assert_eq!(c.stage(&s, 1, CHANNEL, &[]), Err(Invalid::Length(0).into()));
    let exact = Segment::new(slot.addr, 4);
    c.stage_slot(&s, 1, CHANNEL, exact).unwrap();
    assert_eq!(
        c.stage_slot(&s, 1, CHANNEL, exact),
        Err(Invalid::Segment.into())
    );
    c.publish(&s, 1).unwrap();
    s.with_device(|m, cx| {
        m.collect(cx, 1).unwrap();
        assert_eq!(m.packets[0].data, b"test");
    });
}
#[test]
fn backpressure_and_unpublished_cursor() {
    let (s, mut c) = up();
    for i in 0..3 {
        assert!(c.stage(&s, 0, CHANNEL, &[i]).unwrap());
    }
    assert!(!c.stage(&s, 0, CHANNEL, b"busy").unwrap());
    let q = c.layout().tx(0).unwrap();
    let rear = DMA_BASE.offset(u64::from(q.info) + REAR as u64);
    for illegal in [1, 3, 4, 7] {
        s.with_device(|_, cx| cx.write_u32_le(rear, illegal));
        assert_eq!(c.tx_space(&s, 0), Err(Fault::Cursor(illegal).into()));
    }
    s.with_device(|_, cx| cx.write_u32_le(rear, 0));
    c.publish(&s, 0).unwrap();
    assert!(!c.stage(&s, 0, CHANNEL, b"busy").unwrap());
    assert_eq!(s.with_device(|m, cx| m.collect(cx, 0)), Ok(3));
    assert!(c.stage(&s, 0, CHANNEL, b"free").unwrap());
}
proptest! {
    #[test]
    fn batches_preserve_each_byte(n in 1usize..=15,len in 1usize..=180,pad in any::<bool>(),quota in 1u16..=16){
        let mut cfg=config();cfg.tx.as_mut().unwrap().padding=pad;
        let(s,mut c)=up_with(cfg,End::Host(quota.try_into().unwrap()));
        let bytes=vec![len as u8;len];
        for _ in 0..n{prop_assert!(c.stage(&s,1,CHANNEL,&bytes).unwrap());}
        prop_assert_eq!(c.publish(&s,1),Ok(n as u32));
        prop_assert_eq!(s.with_device(|m,cx|m.collect(cx,1)),Ok(n as u32));
        prop_assert!(s.with_device(|m,_|m.packets.iter().all(|p|p.data==bytes)));
    }
}
