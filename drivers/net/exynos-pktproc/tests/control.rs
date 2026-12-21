//! Layout checks, negotiation, reset and removal.
mod common;
use common::*;
use cpif::pktproc::{Address, End, FORE, Queue, REAR, RECORD, RxFormat};
use exynos_pktproc::{Controller, Error, Fault, Invalid, State, Version};
use exynos_pktproc_model::{Error as PeerError, Fault as Inject};
use hw::{BusAddr, DmaBuffer, dma::HostDma, testing::assert_send};
use proptest::prelude::*;
use sim::DMA_BASE;

#[test]
fn geometry_and_empty_slot() {
    let cfg = config();
    let layout = cfg.layout().unwrap();
    assert_eq!(layout.bytes(), 14_592);
    let down = layout.rx(1).unwrap();
    assert_eq!(
        (down.count, down.info, down.buffers, down.descriptors),
        (8, 24, 3072, 256)
    );
    assert!(layout.rx(2).is_none());
    let ack = layout.tx(0).unwrap();
    let normal = layout.tx(1).unwrap();
    assert_eq!(ack.slot, 1024);
    assert_eq!(ack.limit, 948);
    assert_eq!(normal.limit, 180);
    assert_eq!((ack.count, normal.count, normal.descriptors), (4, 16, 5376));
    let (s, c) = up();
    s.with_device(|_, cx| {
        let mut record = [0; RECORD];
        cx.read(DMA_BASE.offset(24), &mut record);
        let q = Queue::parse(cfg.address, &record).unwrap();
        assert_eq!(q.buffers, cfg.base + 3072);
        assert_eq!(q.descriptors, cfg.base + 256);
        assert_eq!((q.fore, q.rear), (7, 0));
    });
    assert_eq!(c.end(), Some(End::Host(4.try_into().unwrap())));
    let mut cfg = cfg;
    cfg.tx = None;
    let map = cfg.layout().unwrap();
    assert_eq!(map.bytes(), 5120);
    assert!(map.tx(0).is_none());
}
#[test]
fn reject_aliasing_size_and_protocol_mismatch() {
    let baseline = config();
    let rejects =
        |cfg: exynos_pktproc::Config| assert_eq!(cfg.layout(), Err(Invalid::Layout.into()));
    let mut cfg = baseline;
    cfg.address = Address::Bits32;
    rejects(cfg);
    cfg = baseline;
    cfg.base = u64::MAX - 99;
    rejects(cfg);
    let cases: [fn(&mut exynos_pktproc::Downlink); 11] = [
        |d: &mut exynos_pktproc::Downlink| d.version = Version::V1,
        |d| d.format = RxFormat::Ring,
        |d| d.front = 100,
        |d| d.queues = 5,
        |d| d.queues = 0,
        |d| d.regions.info.len = 43,
        |d| d.regions.buffers.offset = 6400,
        |d| d.regions.buffers.len = u32::MAX,
        |d| d.regions.descriptors.len = 255,
        |d| d.reserve = 8,
        |d| d.reserve = 0,
    ];
    for mutate in cases {
        let mut cfg = baseline;
        mutate(cfg.rx.as_mut().unwrap());
        rejects(cfg);
    }
    let mut cfg = baseline;
    cfg.tx.as_mut().unwrap().queues = 1;
    rejects(cfg);
    cfg = baseline;
    cfg.tx.as_mut().unwrap().max_packet = 76;
    rejects(cfg);
    cfg.tx = None;
    cfg.rx = None;
    rejects(cfg);
    for (addr, len) in [(0, 14591), (3, 14592), (u64::MAX - 3, 14592)] {
        let mem = HostDma::new(vec![0; len], BusAddr(addr));
        assert!(matches!(
            Controller::new(mem, baseline),
            Err(Error::Invalid(Invalid::Window))
        ));
    }
    let mem = HostDma::new(vec![0; 14592], BusAddr(0x8000));
    assert_send(&Controller::new(mem, baseline).unwrap());
}
#[test]
fn negotiation_retry_and_reset() {
    let (s, mut c) = world(config(), End::Peer);
    assert_eq!(c.start(&s), Err(Invalid::State.into()));
    c.prepare(&s).unwrap();
    assert_eq!(c.prepare(&s), Err(Invalid::State.into()));
    assert_eq!(c.available(&s, 0), Err(Invalid::State.into()));
    s.with_device(|m, cx| {
        m.inject(Inject::Quota);
        m.negotiate(cx).unwrap();
    });
    assert_eq!(c.start(&s), Err(Fault::Negotiation.into()));
    assert_eq!(c.state(), State::Prepared);
    s.with_device(|_, cx| {
        assert_eq!(cx.read_u32_le(DMA_BASE.offset(4 + FORE as u64)), 0);
        cx.write_u32_le(DMA_BASE.offset(5120), u32::MAX);
    });
    assert_eq!(c.start(&s), Err(Error::Gone));
    s.with_device(|_, cx| cx.write_u32_le(DMA_BASE.offset(5120), 2));
    s.with_device(exynos_pktproc_model::Model::negotiate)
        .unwrap();
    c.start(&s).unwrap();
    assert_eq!(c.end(), Some(End::Peer));
    assert!(c.send(&s, CHANNEL, b"hello").unwrap());
    assert!(!c.notification().is_empty());
    c.stop(&s);
    assert!(c.notification().is_empty());
    assert_eq!(c.state(), State::Stopped);
    c.prepare(&s).unwrap();
    assert_eq!(c.start(&s), Err(Fault::Negotiation.into()));
    s.with_device(exynos_pktproc_model::Model::negotiate)
        .unwrap();
    c.start(&s).unwrap();
    assert!(!c.tx_pending(&s).unwrap());
    c.stop(&s);
    assert_eq!(c.into_buffer().bus_addr(), DMA_BASE);
}
#[test]
fn poison_and_link_loss() {
    let (s, mut c) = up();
    let rx = c.layout().rx(0).unwrap();
    let tx = c.layout().tx(0).unwrap();
    for q in [rx, tx] {
        s.with_device(|_, cx| {
            cx.write_u32_le(DMA_BASE.offset(u64::from(q.info) + REAR as u64), u32::MAX);
        });
    }
    assert_eq!(c.available(&s, 0), Err(Error::Gone));
    assert_eq!(c.tx_space(&s, 0), Err(Error::Gone));
    s.with_device(|m, cx| {
        m.vanish();
        assert_eq!(m.collect(cx, 0), Err(PeerError::Gone));
        assert_eq!(m.deliver(cx, 0, descriptor(), b"bad"), Err(PeerError::Gone));
    });
    c.stop(&s);
    assert_eq!(c.send(&s, CHANNEL, b"data"), Err(Invalid::State.into()));
}
proptest! {
    #[test]
    fn layout_never_overruns(queues in 0u8..=6,slot in 0u32..1024,front in 0u16..256,reserve in 0u32..32,bytes in 0u32..100_000){
        let mut cfg=config();
        cfg.tx=None;
        let d=cfg.rx.as_mut().unwrap();
        d.queues=queues;d.slot=slot;d.front=front;d.reserve=reserve;d.regions.buffers.len=bytes;
        if let Ok(layout)=cfg.layout(){
            for index in 0..queues{
                let q=layout.rx(index).unwrap();
                prop_assert!(q.buffers+q.count*q.slot<=layout.bytes());
                prop_assert!(q.descriptors+q.count*q.stride<=1024);
                prop_assert!(q.slot>=u32::from(q.limit)+u32::from(front));
                prop_assert!(q.count>reserve && reserve>0);
            }
        }
    }
}

#[test]
fn init_done_posts_downlink_before_phone_start() {
    let (s, mut c) = world(config(), End::Peer);
    c.prepare(&s).unwrap();
    c.arm(&s).unwrap();
    assert_eq!(c.state(), State::Armed);
    assert_eq!(c.start(&s), Err(Fault::Negotiation.into()));
    assert_eq!(c.state(), State::Armed);
    s.with_device(exynos_pktproc_model::Model::negotiate)
        .unwrap();
    deliver(&s, 0, b"early");
    assert_eq!(c.available(&s, 0), Err(Invalid::State.into()));
    c.start(&s).unwrap();
    let mut received = [0; 5];
    assert_eq!(c.receive(&s, 0, |pkt| pkt.copy(&mut received)), Ok(Some(5)));
    assert_eq!(&received, b"early");
    assert_eq!(c.end(), Some(End::Peer));
}
