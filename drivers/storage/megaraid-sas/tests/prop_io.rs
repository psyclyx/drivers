//! Property test of the data path against the model: random READ/WRITE
//! (10 and 16) sequences over random segment splits and SGL formats agree
//! with a shadow disk, and every command completes exactly once.

mod common;

use common::*;
use hw::{DmaBuffer, Segment};
use megaraid_sas::io::{Request, Target};
use megaraid_sas_model::ModelConfig;
use proptest::prelude::*;
use scsi::Command;

const BLOCK: usize = 512;
const BLOCKS: u64 = 2048;

#[derive(Debug, Clone)]
struct Op {
    write: bool,
    sixteen: bool,
    lba: u64,
    blocks: u32,
    pieces: usize,
    seed: u8,
}

fn op() -> impl Strategy<Value = Op> {
    (
        any::<bool>(),
        any::<bool>(),
        0..BLOCKS - 16,
        1u32..=16,
        1usize..=8,
        any::<u8>(),
    )
        .prop_map(|(write, sixteen, lba, blocks, pieces, seed)| Op {
            write,
            sixteen,
            lba,
            blocks,
            pieces,
            seed,
        })
}

fn split(base: hw::BusAddr, len: usize, pieces: usize) -> Vec<Segment> {
    let mut v = Vec::new();
    let step = (len / pieces).max(1);
    let mut at = 0;
    while at < len {
        let n = if v.len() + 1 == pieces {
            len - at
        } else {
            step.min(len - at)
        };
        v.push(Segment::new(base.offset(at as u64), n as u32));
        at += n;
    }
    v
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(24))]

    #[test]
    fn io_agrees_with_a_shadow_disk(ieee in any::<bool>(), ops in prop::collection::vec(op(), 1..12)) {
        let m = ModelConfig { ieee, ..ModelConfig::default() };
        let (sim, mut ctrl) = world(m);
        let mut up = bring_up(&sim, &mut ctrl, 8);
        let mut shadow = vec![0u8; BLOCKS as usize * BLOCK];
        for o in ops {
            let len = o.blocks as usize * BLOCK;
            let cmd = match (o.write, o.sixteen) {
                (true, true) => Command::write16(o.lba, o.blocks, false, 512),
                (true, false) => Command::write10(o.lba as u32, o.blocks as u16, false, 512),
                (false, true) => Command::read16(o.lba, o.blocks, false, 512),
                (false, false) => Command::read10(o.lba as u32, o.blocks as u16, false, 512),
            };
            let at = o.lba as usize * BLOCK;
            let buf = if o.write {
                let d = pattern(len, o.seed);
                shadow[at..at + len].copy_from_slice(&d);
                filled(&sim, &d)
            } else {
                sim.alloc(len, 4096)
            };
            let segs = split(buf.bus_addr(), len, o.pieces);
            let tag = up.q.submit(&sim, &Request { target: Target::Logical(0), lun: 0, command: cmd, data: &segs }).unwrap();
            let done = reap(&sim, &mut up.q);
            prop_assert_eq!(done.len(), 1);
            prop_assert_eq!(done[0].tag, tag);
            prop_assert!(done[0].outcome.is_good());
            if !o.write {
                prop_assert!(contents(&buf, len) == shadow[at..at + len]);
            }
        }
        prop_assert_eq!(up.q.outstanding(), 0);
    }
}

proptest! {
    /// `QueueState::fits` and `restore_tags` against a bit-by-bit model:
    /// a state fits when its consumer is inside the reply queue and every
    /// outstanding tag is a slot, and then the rebuilt tag set is exactly
    /// the outstanding tags.
    #[test]
    fn queue_state_restores_as_modelled(
        slots in 1u32..=megaraid_sas::io::MAX_SLOTS,
        entries in 1u32..=1024,
        consumer in 0u32..=1100,
        outstanding in any::<u64>(),
    ) {
        use megaraid_sas::io::{QueueState, restore_tags};
        let s = QueueState { consumer, outstanding, desynced: false };
        let in_slots = (0..64).all(|t| outstanding & (1 << t) == 0 || t < slots);
        prop_assert_eq!(s.fits(entries, slots), consumer < entries && in_slots);
        let tags = restore_tags(slots, outstanding);
        for t in 0..64u8 {
            let want = u32::from(t) < slots && outstanding & (1 << t) != 0;
            prop_assert_eq!(tags.is_reserved(t), want);
        }
    }
}
