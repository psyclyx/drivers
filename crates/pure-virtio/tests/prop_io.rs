//! Property tests of random I/O against the model: virtio-blk writes and
//! reads versus a shadow disk, virtio-net loopback frames of random sizes
//! through mergeable buffers of random sizes.

mod common;

use common::*;
use proptest::prelude::*;
use pure_hw::DmaBytes;
use pure_virtio::blk::Request;
use pure_virtio::features::Features;
use pure_virtio::net::rx::{Reassembler, RxStep};
use pure_virtio::net::wire::NetHdr;
use pure_virtio::ring::Virtqueue;
use pure_virtio_model::ModelConfig;

#[derive(Debug, Clone)]
enum BlkOp {
    Write { sector: u64, sectors: u8, seed: u32 },
    Read { sector: u64, sectors: u8 },
    Flush,
}

fn blk_ops() -> impl Strategy<Value = Vec<BlkOp>> {
    prop::collection::vec(
        prop_oneof![
            4 => (0u64..120, 1u8..9, any::<u32>()).prop_map(|(sector, sectors, seed)| BlkOp::Write { sector, sectors, seed }),
            4 => (0u64..120, 1u8..9).prop_map(|(sector, sectors)| BlkOp::Read { sector, sectors }),
            1 => Just(BlkOp::Flush),
        ],
        1..40,
    )
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 48, failure_persistence: None, ..ProptestConfig::default() })]

    /// Random writes and reads match a shadow disk, on split and packed
    /// rings alike.
    #[test]
    fn blk_matches_shadow_disk(ops in blk_ops(), packed: bool) {
        let mut cfg = ModelConfig::blk();
        cfg.capacity = 128;
        let mut shadow = vec![0u8; 128 * 512];
        if packed {
            let (sim, mut ctrl) = world_packed(cfg);
            bring_up(&sim, &mut ctrl, pure_virtio_model::Backend::Blk);
            let mut vq = packed_queue(&sim, &ctrl, 0, 32);
            setup(&mut ctrl, &vq).unwrap();
            go_live(&mut ctrl, &[0]);
            let mut hdrs = sim.alloc(4096, 64);
            for (token, op) in (1u32..).zip(ops.iter()) {
                let area = pure_virtio::blk::ReqBuf { offset: (token as usize % 64) * pure_virtio::blk::ReqBuf::LEN };
                let t = *ctrl.timeouts();
                match op {
                    BlkOp::Write { sector, sectors, seed } => {
                        let bytes = pattern(*seed, *sectors as usize * 512);
                        let mut buf = sim.alloc(bytes.len(), 512);
                        pure_hw::DmaBuffer::write_bytes(&mut buf, 0, &bytes);
                        let seg = [pure_hw::Segment::new(pure_hw::DmaBuffer::bus_addr(&buf), bytes.len() as u32)];
                        let r = sim.run(pure_virtio::blk::exec(&sim, &mut vq, &pure_virtio::blk::Transfer::new(Request::Out { sector: *sector }, &seg), &area, &mut hdrs, token, &t));
                        let start = *sector as usize * 512;
                        if start + bytes.len() <= shadow.len() {
                            prop_assert!(r.is_ok(), "{r:?}");
                            shadow[start..start + bytes.len()].copy_from_slice(&bytes);
                        } else {
                            prop_assert!(r.is_err());
                        }
                    }
                    BlkOp::Read { sector, sectors } => {
                        let len = *sectors as usize * 512;
                        let buf = sim.alloc(len, 512);
                        let seg = [pure_hw::Segment::new(pure_hw::DmaBuffer::bus_addr(&buf), len as u32)];
                        let r = sim.run(pure_virtio::blk::exec(&sim, &mut vq, &pure_virtio::blk::Transfer::new(Request::In { sector: *sector }, &seg), &area, &mut hdrs, token, &t));
                        let start = *sector as usize * 512;
                        if start + len <= shadow.len() {
                            prop_assert_eq!(r, Ok(len as u32 + 1));
                            let mut got = vec![0u8; len];
                            pure_hw::DmaBuffer::read_bytes(&buf, 0, &mut got);
                            prop_assert_eq!(&got[..], &shadow[start..start + len]);
                        } else {
                            prop_assert!(r.is_err());
                        }
                    }
                    BlkOp::Flush => {
                        prop_assert_eq!(sim.run(pure_virtio::blk::exec(&sim, &mut vq, &pure_virtio::blk::Transfer::new(Request::Flush, &[]), &area, &mut hdrs, token, &t)), Ok(1));
                    }
                }
                prop_assert_eq!(vq.free(), 32);
            }
            prop_assert_eq!(sim.with_device(|m, _| m.store().to_vec()), shadow);
        } else {
            let mut w = BlkWorld::new(cfg, 32);
            for op in &ops {
                match op {
                    BlkOp::Write { sector, sectors, seed } => {
                        let bytes = pattern(*seed, *sectors as usize * 512);
                        let r = w.write(*sector, &bytes);
                        let start = *sector as usize * 512;
                        if start + bytes.len() <= shadow.len() {
                            prop_assert!(r.is_ok(), "{r:?}");
                            shadow[start..start + bytes.len()].copy_from_slice(&bytes);
                        } else {
                            prop_assert!(r.is_err());
                        }
                    }
                    BlkOp::Read { sector, sectors } => {
                        let len = *sectors as usize * 512;
                        let r = w.read(*sector, len);
                        let start = *sector as usize * 512;
                        if start + len <= shadow.len() {
                            prop_assert_eq!(r.unwrap(), &shadow[start..start + len]);
                        } else {
                            prop_assert!(r.is_err());
                        }
                    }
                    BlkOp::Flush => {
                        prop_assert_eq!(w.exec(Request::Flush, &[]), Ok(1));
                    }
                }
                prop_assert_eq!(w.vq.free(), 32);
            }
            prop_assert_eq!(w.sim.with_device(|m, _| m.store().to_vec()), shadow);
        }
    }

    /// Random frames through a loopback device with random mergeable buffer
    /// sizes come back intact and in order, using as many buffers as the
    /// header says.
    #[test]
    fn net_loopback_mergeable(lens in prop::collection::vec(60usize..4000, 1..12), buf_len in 128u32..2048) {
        let mut cfg = ModelConfig::net();
        cfg.loopback = true;
        cfg.device_features = cfg.device_features.without(Features::RING_INDIRECT_DESC);
        let buf_len = (buf_len + 63) & !63;
        let mut w = NetWorld::with_buf_len(cfg, 64, 60, Some(buf_len));
        let mut re = Reassembler::<u32, 64>::new(w.dev.hdr_len(), true);
        let hdr_len = w.dev.hdr_len() as usize;
        for len in &lens {
            let f = test_frame(*len);
            let token = w.transmit(&f);
            w.sim.tick();
            prop_assert_eq!(w.tx.poll_used(&w.sim).map(|u| u.token), Some(token));
            let mut got = None;
            let mut used_tokens = Vec::new();
            while let Some(u) = w.rx.poll_used(&w.sim) {
                used_tokens.push(u.token);
                let bufs = &w.rx_bufs;
                match re.used(u.token, u.len, || NetHdr::decode(&DmaBytes(&bufs[u.token as usize]), hdr_len)) {
                    RxStep::Partial => {}
                    RxStep::Packet(p) => {
                        let expect_bufs = (hdr_len + f.len()).div_ceil(buf_len as usize);
                        prop_assert_eq!(p.bufs.len(), expect_bufs);
                        prop_assert_eq!(p.hdr.num_buffers as usize, expect_bufs);
                        got = Some(w.packet_bytes(&p));
                    }
                    RxStep::Dropped { reason, .. } => return Err(TestCaseError::fail(format!("{reason:?}"))),
                }
                if got.is_some() { break; }
            }
            prop_assert_eq!(got, Some(f));
            for t in used_tokens {
                w.repost(t);
            }
            w.rx.kick(&w.sim);
        }
        prop_assert!(!re.in_progress());
    }
}
