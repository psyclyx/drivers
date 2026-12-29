//! virtio-blk against the model: limits, every request type, multi-queue,
//! read-only, resize, errors.

mod common;

use common::*;
use hw::{DmaBuffer, Segment};
use virtio::Error;
use virtio::blk::wire::{ID_BYTES, Status};
use virtio::blk::{self, BlkDevice, BlkFeatures, ReqBuf, Request, Transfer};
use virtio::error::Invalid;
use virtio::ring::Virtqueue;
use virtio_model::{Backend, Fault, ModelConfig};

#[test]
fn limits_follow_virtblk_read_limits() {
    let w = BlkWorld::new(ModelConfig::blk(), 64);
    let l = w.dev.limits();
    assert_eq!(l.capacity, (32 << 20) >> 9);
    assert_eq!(l.max_segments, 62, "seg_max 254 clamped to ring - 2");
    assert_eq!(l.max_segment_size, 1 << 20);
    assert_eq!(l.logical_block_size, 512);
    assert_eq!(l.physical_block_size, 512);
    assert_eq!(l.io_min, 512 * 8);
    assert_eq!(l.io_opt, 512 * 64);
    assert!(!l.read_only);
    assert!(l.writeback);
    assert_eq!(l.num_queues, 2);
    assert_eq!(l.max_discard_sectors, 0x3fff_ffff);
    assert_eq!(l.max_discard_segments, 1);
    assert_eq!(l.discard_granularity, 512);
    assert!(l.write_zeroes_may_unmap);
    assert_eq!(l.geometry, Some((1024, 16, 63)));
    assert_eq!(l.blocks(), l.capacity);
    assert!(l.has_discard());
    assert!(w.dev.features().contains(BlkFeatures::FLUSH));
    assert_eq!(BlkDevice::min_ring_size(), 3);
    // Without CONFIG_WCE, writeback follows FLUSH.
    let mut cfg = ModelConfig::blk();
    cfg.device_features = cfg.device_features.without(BlkFeatures::CONFIG_WCE.into());
    let (sim, mut ctrl) = world(cfg);
    bring_up(&sim, &mut ctrl, Backend::Blk);
    assert!(BlkDevice::identify(&ctrl, 256).unwrap().limits().writeback);
    // Minimal device: no SEG_MAX, no BLK_SIZE, no MQ.
    let mut cfg = ModelConfig::blk();
    cfg.device_features = ModelConfig::TRANSPORT_FEATURES;
    let (sim, mut ctrl) = world(cfg);
    bring_up(&sim, &mut ctrl, Backend::Blk);
    let l = *BlkDevice::identify(&ctrl, 256).unwrap().limits();
    assert_eq!(
        (
            l.max_segments,
            l.logical_block_size,
            l.num_queues,
            l.max_discard_segments
        ),
        (1, 512, 1, 0)
    );
    assert_eq!(l.max_segment_size, u32::MAX);
}

#[test]
fn write_read_flush_round_trip() {
    let mut w = BlkWorld::new(ModelConfig::blk(), 64);
    let data = pattern(1, 8192);
    assert_eq!(w.write(16, &data).unwrap(), 1, "status byte only");
    assert_eq!(w.exec(Request::Flush, &[]).unwrap(), 1);
    let back = w.read(16, 8192).unwrap();
    assert_eq!(back, data);
    assert_eq!(
        w.sim.with_device(|m, _| m.store()[8192..16384].to_vec()),
        data
    );
    // Multi-segment write and read.
    let a = w.sim.alloc(4096, 512);
    let b = w.sim.alloc(4096, 512);
    let mut a2 = a;
    a2.write_bytes(0, &pattern(2, 4096));
    let mut b2 = b;
    b2.write_bytes(0, &pattern(3, 4096));
    let segs = [
        Segment::new(a2.bus_addr(), 4096),
        Segment::new(b2.bus_addr(), 4096),
    ];
    w.exec(Request::Out { sector: 1000 }, &segs).unwrap();
    let store = w
        .sim
        .with_device(|m, _| m.store()[1000 * 512..1000 * 512 + 8192].to_vec());
    assert_eq!(&store[..4096], &pattern(2, 4096));
    assert_eq!(&store[4096..], &pattern(3, 4096));
    let r1 = w.sim.alloc(2048, 512);
    let r2 = w.sim.alloc(6144, 512);
    let segs = [
        Segment::new(r1.bus_addr(), 2048),
        Segment::new(r2.bus_addr(), 6144),
    ];
    assert_eq!(w.exec(Request::In { sector: 1000 }, &segs).unwrap(), 8193);
    let mut got = vec![0u8; 8192];
    r1.read_bytes(0, &mut got[..2048]);
    r2.read_bytes(0, &mut got[2048..]);
    assert_eq!(got, store);
    assert_eq!(w.vq.free(), 64);
}

#[test]
fn get_id_discard_write_zeroes() {
    let mut w = BlkWorld::new(ModelConfig::blk(), 64);
    let id = w.sim.alloc(ID_BYTES, 16);
    assert_eq!(
        w.exec(
            Request::GetId,
            &[Segment::new(id.bus_addr(), ID_BYTES as u32)]
        )
        .unwrap(),
        21
    );
    let mut s = [0u8; 20];
    id.read_bytes(0, &mut s);
    assert_eq!(&s[..18], b"halos-virtio-model");
    // Fill, then discard a range: zeros.
    w.write(0, &pattern(5, 4096)).unwrap();
    let mut ranges = w.sim.alloc(64, 16);
    let mut bytes = [0u8; 64];
    let n = blk::discard_ranges(&[(2, 4)], false, &mut bytes).unwrap();
    ranges.write_bytes(0, &bytes[..n]);
    w.exec(
        Request::Discard,
        &[Segment::new(ranges.bus_addr(), n as u32)],
    )
    .unwrap();
    let store = w.sim.with_device(|m, _| m.store()[..4096].to_vec());
    assert_eq!(&store[..1024], &pattern(5, 4096)[..1024]);
    assert!(store[1024..3072].iter().all(|b| *b == 0));
    assert_eq!(&store[3072..], &pattern(5, 4096)[3072..]);
    // Write zeroes with unmap: two ranges, sectors 0..1 and 6..7.
    let n = blk::discard_ranges(&[(0, 1), (6, 1)], true, &mut bytes).unwrap();
    ranges.write_bytes(0, &bytes[..n]);
    w.exec(
        Request::WriteZeroes,
        &[Segment::new(ranges.bus_addr(), n as u32)],
    )
    .unwrap();
    let store = w.sim.with_device(|m, _| m.store()[..4096].to_vec());
    assert!(store[..512].iter().all(|b| *b == 0));
    assert_eq!(&store[512..1024], &pattern(5, 4096)[512..1024]);
    assert!(store[3072..3584].iter().all(|b| *b == 0));
    assert_eq!(&store[3584..], &pattern(5, 4096)[3584..]);
    // Discard with the unmap flag is an error on the model (as on QEMU).
    let n = blk::discard_ranges(&[(0, 2)], true, &mut bytes).unwrap();
    ranges.write_bytes(0, &bytes[..n]);
    assert_eq!(
        w.exec(
            Request::Discard,
            &[Segment::new(ranges.bus_addr(), n as u32)]
        ),
        Err(Error::Device(virtio::error::Fault::Blk(Status::IoErr)))
    );
    // Secure erase: not offered -> UNSUPP.
    assert_eq!(
        w.exec(
            Request::SecureErase,
            &[Segment::new(ranges.bus_addr(), n as u32)]
        ),
        Err(Error::Device(virtio::error::Fault::Blk(Status::Unsupp)))
    );
}

#[test]
fn errors_and_limits() {
    let mut w = BlkWorld::new(ModelConfig::blk(), 64);
    // Beyond capacity.
    let cap = w.dev.limits().capacity;
    assert_eq!(
        w.write(cap - 1, &pattern(0, 1024)),
        Err(Error::Device(virtio::error::Fault::Blk(Status::IoErr)))
    );
    assert_eq!(w.sim.with_device(|m, _| m.io_errors()), 1);
    // Forced I/O error.
    w.sim.with_device(|m, _| m.inject(Fault::IoError));
    assert_eq!(
        w.exec(Request::Flush, &[]),
        Err(Error::Device(virtio::error::Fault::Blk(Status::IoErr)))
    );
    assert_eq!(w.exec(Request::Flush, &[]), Ok(1));
    // Read-only device.
    let mut cfg = ModelConfig::blk();
    cfg.read_only = true;
    cfg.device_features |= BlkFeatures::RO.into();
    let mut w = BlkWorld::new(cfg, 64);
    assert!(w.dev.limits().read_only);
    assert_eq!(
        w.write(0, &pattern(0, 512)),
        Err(Error::Device(virtio::error::Fault::Blk(Status::IoErr)))
    );
    assert!(w.read(0, 512).is_ok());
    // Chain shape errors never reach the device.
    assert_eq!(
        w.exec(Request::Flush, &[Segment::new(hw::BusAddr(0x1000), 512)]),
        Err(Error::Invalid(Invalid::Length(1)))
    );
    assert_eq!(
        w.exec(Request::In { sector: 0 }, &[]),
        Err(Error::Invalid(Invalid::EmptyChain))
    );
}

#[test]
fn request_timeout_and_broken_queue() {
    let mut cfg = ModelConfig::blk();
    cfg.process_latency = ms(1000);
    let c = fast_config(&cfg);
    let (sim, mut ctrl) = world_with(cfg, c);
    bring_up(&sim, &mut ctrl, Backend::Blk);
    let mut vq = split_queue(&sim, &ctrl, 0, 16);
    setup(&sim, &mut ctrl, &vq).unwrap();
    go_live(&sim, &mut ctrl, &[0]);
    let mut hdrs = sim.alloc(64, 64);
    let area = ReqBuf { offset: 0 };
    let t0 = sim.now();
    let r = sim.run(blk::exec(
        &sim,
        &mut vq,
        &Transfer::new(Request::Flush, &[]),
        &area,
        &mut hdrs,
        1u32,
        ctrl.timeouts(),
    ));
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: virtio::error::Wait::Request,
                ..
            })
        ),
        "{r:?}"
    );
    assert!(sim.now() - t0 >= fast().request.limit);
    // The late completion arrives; the used entry is still valid.
    sim.advance(ms(1000));
    assert_eq!(vq.poll_used(&sim).unwrap().token, 1);
    // A bad id breaks the queue; exec reports it.
    sim.with_device(|m, _| m.inject(Fault::UsedBadId));
    let mut cfg = ModelConfig::blk();
    cfg.process_latency = core::time::Duration::ZERO;
    let mut w = BlkWorld::new(cfg, 16);
    w.sim.with_device(|m, _| m.inject(Fault::UsedBadId));
    let r = w.exec(Request::Flush, &[]);
    assert!(
        matches!(
            r,
            Err(Error::Device(virtio::error::Fault::QueueBroken(
                virtio::BadRing::IdOutOfRange(21)
            )))
        ),
        "{r:?}"
    );
    assert!(w.vq.fault().is_some());
}

#[test]
fn multi_queue_blk() {
    let (sim, mut ctrl) = world(ModelConfig::blk());
    bring_up(&sim, &mut ctrl, Backend::Blk);
    let dev = BlkDevice::identify(&ctrl, 32).unwrap();
    assert_eq!(dev.limits().num_queues, 2);
    let mut vqs: Vec<SplitQ> = (0..2).map(|i| split_queue(&sim, &ctrl, i, 32)).collect();
    for q in &vqs {
        setup(&sim, &mut ctrl, q).unwrap();
    }
    ctrl.set_queue_vector(0, Some(1)).unwrap();
    ctrl.set_queue_vector(1, Some(2)).unwrap();
    go_live(&sim, &mut ctrl, &[0, 1]);
    let mut hdrs = sim.alloc(ReqBuf::LEN * 4, 64);
    let mut bufs: Vec<Dma> = (0..2).map(|_| sim.alloc(512, 512)).collect();
    bufs[0].write_bytes(0, &pattern(10, 512));
    bufs[1].write_bytes(0, &pattern(11, 512));
    let mut scratch = [Segment::default(); 4];
    for (i, q) in vqs.iter_mut().enumerate() {
        let area = ReqBuf {
            offset: i * ReqBuf::LEN,
        };
        let seg = [Segment::new(bufs[i].bus_addr(), 512)];
        let xfer = Transfer::new(
            Request::Out {
                sector: 100 + i as u64,
            },
            &seg,
        );
        blk::submit(q, &sim, &xfer, &area, &mut hdrs, i as u32, &mut scratch).unwrap();
    }
    // Both queued, neither kicked: the device has done nothing.
    assert_eq!(
        sim.with_device(|m, _| m.queue(0).completed + m.queue(1).completed),
        0
    );
    vqs[1].kick(&sim);
    assert_eq!(sim.asserted_vectors(), [2]);
    assert_eq!(vqs[1].poll_used(&sim).unwrap().token, 1);
    assert!(vqs[0].poll_used(&sim).is_none());
    vqs[0].kick(&sim);
    assert_eq!(sim.asserted_vectors(), [1, 2]);
    assert_eq!(vqs[0].poll_used(&sim).unwrap().token, 0);
    let store = sim.with_device(|m, _| m.store()[100 * 512..102 * 512].to_vec());
    assert_eq!(&store[..512], &pattern(10, 512));
    assert_eq!(&store[512..], &pattern(11, 512));
    assert_eq!(BlkDevice::queue_depth(vqs[0].free(), true), 32);
}

#[test]
fn packed_ring_blk_round_trip() {
    let (sim, mut ctrl) = world_packed(ModelConfig::blk());
    bring_up(&sim, &mut ctrl, Backend::Blk);
    let mut vq = packed_queue(&sim, &ctrl, 0, 64);
    setup(&sim, &mut ctrl, &vq).unwrap();
    let dev = BlkDevice::identify(&ctrl, 64).unwrap();
    go_live(&sim, &mut ctrl, &[0]);
    let mut hdrs = sim.alloc(ReqBuf::LEN * 2, 64);
    let mut buf = sim.alloc(4096, 512);
    buf.write_bytes(0, &pattern(42, 4096));
    let seg = [Segment::new(buf.bus_addr(), 4096)];
    let area = ReqBuf { offset: 0 };
    let t = *ctrl.timeouts();
    sim.run(blk::exec(
        &sim,
        &mut vq,
        &Transfer::new(Request::Out { sector: 8 }, &seg),
        &area,
        &mut hdrs,
        1u32,
        &t,
    ))
    .unwrap();
    let rb = sim.alloc(4096, 512);
    let seg = [Segment::new(rb.bus_addr(), 4096)];
    sim.run(blk::exec(
        &sim,
        &mut vq,
        &Transfer::new(Request::In { sector: 8 }, &seg),
        &area,
        &mut hdrs,
        2u32,
        &t,
    ))
    .unwrap();
    let mut got = vec![0u8; 4096];
    rb.read_bytes(0, &mut got);
    assert_eq!(got, pattern(42, 4096));
    assert_eq!(dev.limits().capacity, (32 << 20) >> 9);
    assert_eq!(vq.free(), 64);
}

/// `probe`'s auditors over the modern transport's bring-up and blk I/O on
/// a split queue (indirect descriptors as negotiated): avail publish
/// before the notify, used index before the used entries and the status
/// byte, every buffer synced.
#[test]
fn split_bring_up_and_io_pass_the_fence_and_sync_audits() {
    let mut w = BlkWorld::new(ModelConfig::blk(), 8);
    for i in 0..20 {
        let data = pattern(i, 1024);
        w.write(u64::from(i) * 2, &data).unwrap();
        assert_eq!(w.read(u64::from(i) * 2, 1024).unwrap(), data);
    }
    w.exec(Request::Flush, &[]).unwrap();
    let map = modern_map(&w.sim);
    assert_audits_clean(&w.sim, map);
}

/// The same over a packed queue (`VIRTIO_F_RING_PACKED`), wrapping it.
#[test]
fn packed_bring_up_and_io_pass_the_fence_and_sync_audits() {
    let (sim, mut ctrl) = world_packed(ModelConfig::blk());
    bring_up(&sim, &mut ctrl, Backend::Blk);
    let mut vq = packed_queue(&sim, &ctrl, 0, 8);
    setup(&sim, &mut ctrl, &vq).unwrap();
    BlkDevice::identify(&ctrl, 8).unwrap();
    go_live(&sim, &mut ctrl, &[0]);
    let mut hdrs = sim.alloc(ReqBuf::LEN, 64);
    let mut buf = sim.alloc(512, 512);
    let seg = [Segment::new(buf.bus_addr(), 512)];
    let area = ReqBuf { offset: 0 };
    let t = *ctrl.timeouts();
    for i in 0..20u32 {
        buf.write_bytes(0, &pattern(i, 512));
        buf.sync_for_device(0, 512);
        let x = Transfer::new(Request::Out { sector: 8 }, &seg);
        sim.run(blk::exec(&sim, &mut vq, &x, &area, &mut hdrs, 2 * i, &t))
            .unwrap();
        let x = Transfer::new(Request::In { sector: 8 }, &seg);
        sim.run(blk::exec(
            &sim,
            &mut vq,
            &x,
            &area,
            &mut hdrs,
            2 * i + 1,
            &t,
        ))
        .unwrap();
        buf.sync_for_cpu(0, 512);
        let mut got = vec![0u8; 512];
        buf.read_bytes(0, &mut got);
        assert_eq!(got, pattern(i, 512));
    }
    assert_audits_clean(&sim, modern_map(&sim));
}
