//! Posted receive slots, device-owned ring slots and coalescing.
mod common;
use common::*;
use cpif::pktproc::{Address, End, Lro, REAR, RxFormat, Status};
use exynos_pktproc::{Error, Fault, Invalid, Splitter, Version};
use exynos_pktproc_model::{Error as PeerError, Fault as Inject};
use hw::ByteSource;
use ipc::Datagram;
use proptest::prelude::*;
use sim::DMA_BASE;

#[test]
fn posted_socket_recycling_and_queue_irqs() {
    let (s, mut c) = up();
    for round in 0u8..4 {
        for i in 0..7 {
            deliver(&s, 1, &[round, i]);
        }
        assert_eq!(
            s.with_device(|m, cx| m.deliver(cx, 1, descriptor(), b"full")),
            Err(PeerError::Full)
        );
        assert_eq!(s.asserted_vectors(), [1]);
        assert_eq!(c.available(&s, 0), Ok(0));
        assert_eq!(c.available(&s, 1), Ok(7));
        let slot = c.peek(&s, 1).unwrap().unwrap();
        assert_eq!(slot.segment().len, 2);
        assert_eq!(
            slot.segment().addr,
            DMA_BASE.offset(3072 + 32 + u64::from(round * 7 % 8) * 256)
        );
        assert_eq!(slot.array_at::<2>(0), [round, 0]);
        assert!(slot.descriptor().status.checksum_ok());
        assert_eq!(
            c.receive(&s, 1, |view| view.copy(&mut [0])),
            Err(Invalid::Buffer(2).into())
        );
        for i in 0..7 {
            let mut b = [0xff; 3];
            assert_eq!(
                c.port(&s, 1).unwrap().try_recv_from(&mut b),
                Ok(Some((CHANNEL, 2)))
            );
            assert_eq!(b, [round, i, 0xff]);
        }
        assert_eq!(c.available(&s, 1), Ok(0));
        assert!(!c.discard(&s, 1).unwrap());
        s.with_device(|m, _| m.ack(1));
        assert!(!s.irq_asserted());
    }
}
#[test]
fn ring_v1_and_v2() {
    for version in [Version::V1, Version::V2] {
        let mut cfg = config();
        cfg.address = Address::Bits32;
        cfg.base = 0x4800_0000;
        cfg.tx = None;
        let rx = cfg.rx.as_mut().unwrap();
        rx.queues = 1;
        rx.front = 0;
        rx.format = RxFormat::Ring;
        rx.exclusive = false;
        rx.version = version;
        let (s, mut c) = up_with(cfg, End::Peer);
        assert_eq!(c.end(), None);
        for i in 0..20 {
            deliver(&s, 0, &[i; 123]);
            assert_eq!(s.asserted_vectors(), [0]);
            let mut dst = [0; 192];
            assert_eq!(c.receive(&s, 0, |p| p.copy(&mut dst)), Ok(Some(123)));
            assert_eq!(dst[..123], [i; 123]);
            assert_eq!(c.available(&s, 0), Ok(0));
        }
        let address = cfg.base + 1024 + 4096 - 2;
        s.with_device(|m, _| m.inject(Inject::Address(address)));
        deliver(&s, 0, &[1; 3]);
        assert_eq!(c.peek(&s, 0).err(), Some(Fault::Address(address).into()));
        assert!(c.discard(&s, 0).unwrap());
    }
}
#[test]
fn corrupt_completions_can_be_discarded() {
    let (s, mut c) = up();
    for (fault, expected) in [
        (Inject::Length(193), Fault::Length(193)),
        (Inject::Address(0x108), Fault::Address(0x108)),
        (
            Inject::Address(config().base + 1024),
            Fault::Address(config().base + 1024),
        ),
        (Inject::Channel(0xff), Fault::Channel(0xff)),
        (Inject::Channel(245), Fault::Channel(245)),
        (Inject::Reserved, Fault::Wire(cpif::Error::Field)),
    ] {
        s.with_device(|m, _| m.inject(fault));
        deliver(&s, 0, &[0xa7; 12]);
        assert_eq!(c.peek(&s, 0).err(), Some(Error::Device(expected)));
        assert_eq!(c.available(&s, 0), Ok(1));
        assert!(c.discard(&s, 0).unwrap());
        assert_eq!(c.available(&s, 0), Ok(0));
    }
}
#[test]
fn reserved_capacity_and_cursor_regression() {
    let mut cfg = config();
    cfg.rx.as_mut().unwrap().reserve = 3;
    let (s, mut c) = up_with(cfg, End::Peer);
    let rear = DMA_BASE.offset(4 + REAR as u64);
    for _ in 0..5 {
        deliver(&s, 0, &[0x66]);
    }
    assert_eq!(c.available(&s, 0), Ok(5));
    for bad in [4, 6, 7, 8] {
        s.with_device(|_, cx| cx.write_u32_le(rear, bad));
        assert_eq!(c.available(&s, 0), Err(Fault::Cursor(bad).into()));
    }
    s.with_device(|_, cx| cx.write_u32_le(rear, 5));
    assert!(c.discard(&s, 0).unwrap());
    deliver(&s, 0, &[0x88]);
    assert_eq!(c.available(&s, 0), Ok(5));
}
fn part(s: &World, flags: Lro, body: &[u8]) {
    let mut d = descriptor();
    d.lro = flags;
    s.with_device(|m, cx| m.deliver(cx, 0, d, body)).unwrap();
}
#[test]
fn reconstruct_tcp_aggregate() {
    let (s, mut c) = up();
    part(&s, Lro::ON | Lro::FIRST, &tcp(0x19, b"abc"));
    part(&s, Lro::ON | Lro::MIDDLE, b"defg");
    part(&s, Lro::LAST, b"h");
    let mut dst = [0; 64];
    assert_eq!(
        c.port(&s, 0).unwrap().try_recv_from(&mut dst),
        Err(Invalid::Splitter.into())
    );
    let mut head = [0; 48];
    let mut split = Splitter::new(&mut head);
    for (i, payload) in [b"abc".as_slice(), b"defg", b"h"].into_iter().enumerate() {
        let n = 40 + payload.len();
        let mut port = c.split_port(&s, 0, &mut split).unwrap();
        assert_eq!(
            port.try_recv_from(&mut dst[..n - 1]),
            Err(Invalid::Buffer(n).into())
        );
        assert_eq!(port.try_recv_from(&mut dst), Ok(Some((CHANNEL, n))));
        assert_eq!(split.pending(), i != 2);
        assert_eq!(raw_ip::verify(&dst[..n]), Ok(raw_ip::Status::Valid));
        assert_eq!(
            u16::from_be_bytes(dst[4..6].try_into().unwrap()),
            u16::MAX.wrapping_add(i as u16)
        );
        let seq = u32::from_be_bytes(dst[24..28].try_into().unwrap());
        assert_eq!(seq, [u32::MAX - 2, 0, 4][i]);
        assert_eq!(dst[33], if i == 2 { 0x19 } else { 0x10 });
        assert_eq!(&dst[40..n], payload);
    }
}
#[test]
fn reconstruct_udp6_with_checksum() {
    let (s, mut c) = up();
    let mut udp = [0; 53];
    udp[0] = 0x60;
    udp[6] = 17;
    udp[23] = 1;
    udp[39] = 2;
    udp[48..].copy_from_slice(b"hello");
    raw_ip::repair(&mut udp, raw_ip::Checksum::Full).unwrap();
    part(&s, Lro::ON | Lro::FIRST, &udp);
    part(&s, Lro::ON | Lro::LAST, b"end");
    let mut header = [0; 48];
    let mut split = Splitter::new(&mut header);
    let mut p = c.split_port(&s, 0, &mut split).unwrap();
    let mut dst = [0; 64];
    assert_eq!(p.try_recv_from(&mut dst), Ok(Some((CHANNEL, 53))));
    assert_eq!(&dst[..53], &udp);
    assert_eq!(p.try_recv_from(&mut dst), Ok(Some((CHANNEL, 51))));
    assert_eq!(dst[44..46], [0, 11]);
    assert_eq!(dst[48..51], *b"end");
    assert_eq!(raw_ip::verify(&dst[..51]), Ok(raw_ip::Status::Valid));
    assert!(!split.pending());
}
#[test]
fn reject_lro_order_and_bad_checksums() {
    let (s, mut c) = up();
    let mut header = [0; 40];
    let mut split = Splitter::new(&mut header);
    part(&s, Lro::LAST, b"late");
    assert_eq!(
        c.split_port(&s, 0, &mut split)
            .unwrap()
            .try_recv_from(&mut [0; 64]),
        Err(Fault::Sequence.into())
    );
    c.discard(&s, 0).unwrap();
    let mut d = descriptor();
    d.status |= Status::TCPCF;
    d.lro = Lro::ON | Lro::FIRST;
    s.with_device(|m, cx| m.deliver(cx, 0, d, &tcp(0x10, b"hi")))
        .unwrap();
    assert_eq!(
        c.split_port(&s, 0, &mut split)
            .unwrap()
            .try_recv_from(&mut [0; 64]),
        Err(Fault::Checksum(d.status.0).into())
    );
    c.discard(&s, 0).unwrap();
    part(&s, Lro::ON | Lro::FIRST, &[255; 4]);
    assert!(matches!(
        c.split_port(&s, 0, &mut split)
            .unwrap()
            .try_recv_from(&mut [0; 64]),
        Err(Error::Device(Fault::Header(_)))
    ));
    assert!(!split.pending());
}
proptest! {
    #[test]
    fn independent_queues(seq in proptest::collection::vec((0u8..2,1usize..=192),1..=20)){
        let(s,mut c)=up();
        for (i,(q,len)) in seq.into_iter().enumerate(){
            let payload=vec![i as u8;len];
            deliver(&s,q,&payload);
            prop_assert_eq!(c.available(&s,q^1),Ok(0));
            let mut dst=[0;192];
            prop_assert_eq!(c.port(&s,q).unwrap().try_recv_from(&mut dst),Ok(Some((CHANNEL,len))));
            prop_assert_eq!(&dst[..len],payload);
        }
    }
}

#[test]
fn aggregate_cannot_span_modem_reset_or_skipped_ring_lap() {
    for reset in [false, true] {
        let (s, mut c) = up();
        let mut header = [0; 64];
        let mut split = Splitter::new(&mut header);
        let mut dst = [0; 64];
        part(&s, Lro::ON | Lro::FIRST, &tcp(0x19, b"abc"));
        let mut service = ipc::Binding::new();
        let mut port = c.split_port(&s, 0, &mut split).unwrap();
        assert!(service.bind(port.generation()));
        assert_eq!(port.try_recv_from(&mut dst), Ok(Some((CHANNEL, 43))));
        let count = if reset {
            c.stop(&s);
            c.prepare(&s).unwrap();
            s.with_device(exynos_pktproc_model::Model::negotiate)
                .unwrap();
            c.start(&s).unwrap();
            1
        } else {
            c.layout().rx(0).unwrap().count
        };
        for _ in 0..count {
            part(&s, Lro::MIDDLE, b"skipped");
            assert_eq!(c.discard(&s, 0), Ok(true));
        }
        // The index, queue, channel and next LRO flag all match.
        part(&s, Lro::LAST, b"last");
        let before = dst;
        let mut port = c.split_port(&s, 0, &mut split).unwrap();
        assert_eq!(service.accepts(port.generation()), !reset);
        assert_eq!(port.try_recv_from(&mut dst), Err(Fault::Sequence.into()));
        assert_eq!(before, dst);
        assert!(split.pending());
        assert_eq!(c.available(&s, 0), Ok(1));
        assert_eq!(c.discard(&s, 0), Ok(true));
        split.reset();
        deliver(&s, 0, b"clean");
        assert_eq!(
            c.split_port(&s, 0, &mut split)
                .unwrap()
                .try_recv_from(&mut dst),
            Ok(Some((CHANNEL, 5)))
        );
        assert_eq!(&dst[..5], b"clean");
    }
}
