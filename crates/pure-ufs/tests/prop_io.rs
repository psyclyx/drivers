//! Property tests: random batches of writes and reads through the legacy
//! list and through MCQ queues agree with a shadow copy of the disk, and
//! every request completes exactly once with its own tag.

#![allow(clippy::many_single_char_names)]

mod common;

use common::*;
use proptest::prelude::*;
use pure_hw::DmaBuffer;
use pure_scsi::Command;
use pure_ufs::{Queue, Quirks, Segment};
use pure_ufs_model::ModelConfig;

const BS: usize = 4096;
const BLOCKS: u32 = 64;

#[derive(Debug, Clone)]
enum Op {
    Write {
        lba: u32,
        n: u16,
        seed: u32,
        split: bool,
    },
    Read {
        lba: u32,
        n: u16,
    },
}

fn op() -> impl Strategy<Value = Op> {
    prop_oneof![
        (0..BLOCKS - 4, 1u16..4, any::<u32>(), any::<bool>()).prop_map(|(lba, n, seed, split)| {
            Op::Write {
                lba,
                n,
                seed,
                split,
            }
        }),
        (0..BLOCKS - 4, 1u16..4).prop_map(|(lba, n)| Op::Read { lba, n }),
    ]
}

fn cfg() -> ModelConfig {
    ModelConfig {
        lu0_blocks: u64::from(BLOCKS),
        ..ModelConfig::default()
    }
}

fn pattern(seed: u32, len: usize) -> Vec<u8> {
    (0..len)
        .map(|i| ((i as u32).wrapping_mul(2_654_435_761).wrapping_add(seed) >> 24) as u8)
        .collect()
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 24, ..ProptestConfig::default() })]

    #[test]
    fn legacy_batches_match_a_shadow_disk(batches in prop::collection::vec(prop::collection::vec(op(), 1..12), 1..5)) {
        let (sim, _ctrl, mut list, _tasks, _info) = ready(cfg());
        let mut shadow = vec![0u8; BLOCKS as usize * BS];
        for batch in batches {
            // Writes in one batch may overlap each other; apply them one
            // at a time, then issue the reads as one batch.
            let mut reads = Vec::new();
            for o in &batch {
                match *o {
                    Op::Write { lba, n, seed, split } => {
                        let len = usize::from(n) * BS;
                        let data = pattern(seed, len);
                        let mut b = alloc(&sim, len);
                        b.write_bytes(0, &data);
                        let segs: Vec<Segment> = if split && len > 2048 {
                            vec![
                                Segment::new(b.bus_addr(), 2048),
                                Segment::new(b.bus_addr().offset(2048), (len - 2048) as u32),
                            ]
                        } else {
                            vec![seg(&b)]
                        };
                        let c = run_scsi(&sim, &mut list, &Command::write10(lba, n, false, BS as u32), &segs);
                        prop_assert!(c.outcome(Quirks::NONE).is_good());
                        let s = lba as usize * BS;
                        shadow[s..s + len].copy_from_slice(&data);
                    }
                    Op::Read { lba, n } => reads.push((lba, n)),
                }
            }
            let mut inflight = Vec::new();
            for (lba, n) in reads {
                let b = alloc(&sim, usize::from(n) * BS);
                let t = list.reserve().unwrap();
                list.issue(&sim, t, 0, &Command::read10(lba, n, false, BS as u32), false, &[seg(&b)]).unwrap();
                inflight.push((t, lba, n, b));
            }
            let got = wait_n(&sim, &mut list, inflight.len(), ms(10));
            prop_assert_eq!(got.len(), inflight.len());
            let mut tags: Vec<_> = got.iter().map(|c| c.tag).collect();
            tags.sort();
            tags.dedup();
            prop_assert_eq!(tags.len(), inflight.len());
            for (t, lba, n, b) in &inflight {
                prop_assert!(got.iter().any(|c| c.tag == *t && c.outcome(Quirks::NONE).is_good()));
                let s = *lba as usize * BS;
                prop_assert_eq!(read_all(b), shadow[s..s + usize::from(*n) * BS].to_vec());
            }
            prop_assert!(list.is_idle());
        }
    }

    #[test]
    fn mcq_queues_match_a_shadow_disk(ops in prop::collection::vec((op(), 0usize..3), 1..30)) {
        let mcfg = ModelConfig { lu0_blocks: u64::from(BLOCKS), ..ModelConfig::mcq() };
        let (sim, _ctrl, mut qs, _tasks, _info) = ready_mcq(mcfg, 3, 4);
        let mut shadow = vec![0u8; BLOCKS as usize * BS];
        for (o, qi) in ops {
            let q = &mut qs[qi];
            match o {
                Op::Write { lba, n, seed, .. } => {
                    let len = usize::from(n) * BS;
                    let data = pattern(seed, len);
                    let mut b = alloc(&sim, len);
                    b.write_bytes(0, &data);
                    let t = q.reserve().unwrap();
                    q.issue(&sim, t, 0, &Command::write16(u64::from(lba), u32::from(n), false, BS as u32), false, &[seg(&b)]).unwrap();
                    let c = wait_q(&sim, q, 1, ms(1));
                    prop_assert_eq!(c.len(), 1);
                    prop_assert_eq!(c[0].tag, t);
                    let s = lba as usize * BS;
                    shadow[s..s + len].copy_from_slice(&data);
                }
                Op::Read { lba, n } => {
                    let b = alloc(&sim, usize::from(n) * BS);
                    let t = q.reserve().unwrap();
                    q.issue(&sim, t, 0, &Command::read16(u64::from(lba), u32::from(n), false, BS as u32), false, &[seg(&b)]).unwrap();
                    let c = wait_q(&sim, q, 1, ms(1));
                    prop_assert_eq!(c.len(), 1);
                    prop_assert!(c[0].outcome(Quirks::NONE).is_good());
                    let s = lba as usize * BS;
                    prop_assert_eq!(read_all(&b), shadow[s..s + usize::from(n) * BS].to_vec());
                }
            }
        }
    }
}
