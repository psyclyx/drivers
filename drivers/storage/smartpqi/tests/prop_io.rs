//! Property tests over the data path: random READ/WRITE (10)/(16) of
//! random lengths, split into random segments (spanned and chained IUs),
//! on the RAID and AIO paths, against a shadow disk; and a queue driven
//! around its rings many times.

mod common;

use common::*;
use hw::{DmaBuffer, Segment};
use proptest::prelude::*;
use scsi::Command;
use smartpqi_model::ModelConfig;

#[derive(Debug, Clone)]
struct Op {
    write: bool,
    sixteen: bool,
    aio: bool,
    lba: u32,
    blocks: u16,
    cuts: Vec<u16>,
    seed: u8,
}

fn op() -> impl Strategy<Value = Op> {
    (
        any::<bool>(),
        any::<bool>(),
        any::<bool>(),
        0u32..1900,
        1u16..=96,
        proptest::collection::vec(1u16..4096, 0..40),
        any::<u8>(),
    )
        .prop_map(|(write, sixteen, aio, lba, blocks, cuts, seed)| Op {
            write,
            sixteen,
            aio,
            lba,
            blocks,
            cuts,
            seed,
        })
}

/// `len` bytes at `base` cut at the (sorted, deduplicated) points.
fn split(base: hw::BusAddr, len: usize, cuts: &[u16]) -> Vec<Segment> {
    let mut points: Vec<usize> = cuts
        .iter()
        .map(|c| usize::from(*c) % len)
        .filter(|c| *c > 0)
        .collect();
    points.sort_unstable();
    points.dedup();
    let mut out = Vec::new();
    let mut at = 0;
    for p in points.into_iter().chain([len]) {
        out.push(Segment::new(base.offset(at as u64), (p - at) as u32));
        at = p;
    }
    out
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 24, ..ProptestConfig::default() })]

    #[test]
    fn io_matches_a_shadow_disk(ops in proptest::collection::vec(op(), 1..12)) {
        let (sim, mut ctrl) = world(ModelConfig::default());
        let mut up = bring_up(&sim, &mut ctrl);
        let devs = discover(&sim, &mut ctrl, &mut up);
        // One shadow per device: the volume and drive 0 (AIO).
        let mut shadow = [vec![0u8; 2048 * 512], vec![0u8; 2048 * 512]];
        for o in ops {
            let blocks = u32::from(o.blocks).min(2048 - o.lba);
            let len = blocks as usize * 512;
            let (dev, sh) = if o.aio { (devs[1], 1) } else { (devs[0], 0) };
            let cmd = match (o.write, o.sixteen) {
                (true, false) => Command::write10(o.lba, blocks as u16, false, 512),
                (true, true) => Command::write16(u64::from(o.lba), blocks, false, 512),
                (false, false) => Command::read10(o.lba, blocks as u16, false, 512),
                (false, true) => Command::read16(u64::from(o.lba), blocks, false, 512),
            };
            let at = o.lba as usize * 512;
            if o.write {
                let data = pattern(len, o.seed);
                let src = filled(&sim, &data);
                let segs = split(src.bus_addr(), len, &o.cuts);
                let c = io(&sim, &mut up, &dev, cmd, &segs);
                prop_assert!(c.outcome.is_good(), "{:?}", c);
                shadow[sh][at..at + len].copy_from_slice(&data);
            } else {
                let dst = sim.alloc(len, 4096);
                let segs = split(dst.bus_addr(), len, &o.cuts);
                let c = io(&sim, &mut up, &dev, cmd, &segs);
                prop_assert!(c.outcome.is_good(), "{:?}", c);
                prop_assert!(contents(&dst, len) == shadow[sh][at..at + len]);
            }
        }
        prop_assert_eq!(up.q.outstanding(), 0);
        prop_assert!(up.q.fault().is_none());
    }
}

/// Many more commands than either ring holds, in bursts: indices wrap
/// many times and nothing is lost.
#[test]
fn rings_wrap() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut up = bring_up(&sim, &mut ctrl);
    let devs = discover(&sim, &mut ctrl, &mut up);
    let mut done = 0;
    for round in 0..40 {
        let n = 1 + round % 9;
        for i in 0..n {
            let d = devs[i % 2];
            up.q.submit(
                &sim,
                &smartpqi::Request::to(&d, 0, 0, Command::test_unit_ready(), &[]),
            )
            .unwrap();
        }
        while up.q.outstanding() != 0 {
            for c in reap(&sim, &mut up.q, &up.errs) {
                assert!(c.outcome.is_good());
                done += 1;
            }
        }
    }
    assert_eq!(done, (0..40).map(|r| 1 + r % 9).sum::<usize>());
    let s = up.q.state();
    assert_eq!(s.progress as usize, done);
}
