//! Property test: random sequences of DMA / NCQ writes, reads, TRIMs and
//! flushes against a shadow copy of the disk. Every read must return what
//! the shadow says; every NCQ batch may complete in any order.

mod common;

use common::*;
use proptest::prelude::*;
use pure_ahci::port::Segment;
use pure_ahci::wire::ata;
use pure_ahci_model::ModelConfig;
use pure_sim::DmaBuffer;

const SECTORS: u64 = 1024;

#[derive(Debug, Clone)]
enum Op {
    Write {
        lba: u64,
        n: u32,
        seed: u32,
        ncq: bool,
    },
    Read {
        lba: u64,
        n: u32,
        ncq: bool,
    },
    Trim {
        lba: u64,
        n: u32,
    },
    Flush,
}

fn op() -> impl Strategy<Value = Op> {
    let range =
        (0u64..SECTORS, 1u32..=16).prop_map(|(lba, n)| (lba.min(SECTORS - u64::from(n)), n));
    prop_oneof![
        4 => (range.clone(), any::<u32>(), any::<bool>()).prop_map(|((lba, n), seed, ncq)| Op::Write { lba, n, seed, ncq }),
        4 => (range.clone(), any::<bool>()).prop_map(|((lba, n), ncq)| Op::Read { lba, n, ncq }),
        1 => range.prop_map(|(lba, n)| Op::Trim { lba, n }),
        1 => Just(Op::Flush),
    ]
}

fn pattern(seed: u32, len: usize) -> Vec<u8> {
    (0..len)
        .map(|i| ((i as u32).wrapping_mul(2_654_435_761).wrapping_add(seed) >> 24) as u8)
        .collect()
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 48, failure_persistence: None, ..ProptestConfig::default() })]

    #[test]
    fn random_io_matches_shadow(ops in prop::collection::vec(op(), 1..40), reverse: bool) {
        let (sim, _ctrl, mut port, _id, dev) = ready(ModelConfig {
            ncq_reverse: reverse,
            disks: vec![Some(pure_ahci_model::DiskConfig { sectors: SECTORS, ..Default::default() }), None, None, None, None, None],
            ..ModelConfig::default()
        });
        prop_assert!(dev.ncq);
        let mut shadow = vec![0u8; (SECTORS * 512) as usize];
        // Group consecutive ops of the same protocol class into batches so
        // NCQ commands overlap.
        let mut i = 0;
        while i < ops.len() {
            let ncq = matches!(ops[i], Op::Write { ncq: true, .. } | Op::Read { ncq: true, .. });
            let mut batch = Vec::new();
            while i < ops.len() && batch.len() < 8 {
                let same = matches!(ops[i], Op::Write { ncq: n, .. } | Op::Read { ncq: n, .. } if n == ncq);
                if !same && !batch.is_empty() { break; }
                batch.push(ops[i].clone());
                i += 1;
                if !same { break; }
            }
            // Commands in one NCQ batch complete in any order, so: writes
            // overlapping an earlier write in the batch are skipped, and
            // reads overlapping any write in the batch are skipped; the
            // remaining reads must see the pre-batch state.
            let before = shadow.clone();
            let all_writes: Vec<(u64, u32)> = batch
                .iter()
                .filter_map(|o| match o {
                    Op::Write { lba, n, .. } => Some((*lba, *n)),
                    _ => None,
                })
                .collect();
            let overlaps = |lba: u64, n: u32, set: &[(u64, u32)]| {
                set.iter().any(|(l, c)| lba < l + u64::from(*c) && *l < lba + u64::from(n))
            };
            let mut pending: Vec<(pure_ahci::port::Slot, Op, pure_sim::SimDma<pure_ahci_model::AhciModel>)> = Vec::new();
            let mut written: Vec<(u64, u32)> = Vec::new();
            for o in batch {
                match o {
                    Op::Write { lba, n, seed, ncq } => {
                        if overlaps(lba, n, &written) {
                            continue;
                        }
                        let len = n as usize * 512;
                        let mut b = alloc(&sim, len);
                        let data = pattern(seed, len);
                        b.write_bytes(0, &data);
                        let cmd = if ncq { ata::write_fpdma(lba, n, false).unwrap() } else { ata::write_dma(lba, n, true).unwrap() };
                        let s = issue(&sim, &mut port, &cmd, &[Segment::new(b.bus_addr(), len as u32)]);
                        shadow[(lba * 512) as usize..((lba + u64::from(n)) * 512) as usize].copy_from_slice(&data);
                        written.push((lba, n));
                        pending.push((s, Op::Write { lba, n, seed, ncq }, b));
                    }
                    Op::Read { lba, n, ncq } => {
                        if overlaps(lba, n, &all_writes) {
                            continue;
                        }
                        let len = n as usize * 512;
                        let b = alloc(&sim, len);
                        let cmd = if ncq { ata::read_fpdma(lba, n).unwrap() } else { ata::read_dma(lba, n, true).unwrap() };
                        let s = issue(&sim, &mut port, &cmd, &[Segment::new(b.bus_addr(), len as u32)]);
                        pending.push((s, Op::Read { lba, n, ncq }, b));
                    }
                    Op::Trim { lba, n } => {
                        let mut page = alloc(&sim, 512);
                        let mut bytes = [0u8; 512];
                        ata::encode_trim_ranges(&mut bytes, lba, u64::from(n)).unwrap();
                        page.write_bytes(0, &bytes);
                        let s = issue(&sim, &mut port, &ata::dsm_trim(1).unwrap(), &[Segment::new(page.bus_addr(), 512)]);
                        shadow[(lba * 512) as usize..((lba + u64::from(n)) * 512) as usize].fill(0);
                        pending.push((s, Op::Trim { lba, n }, page));
                    }
                    Op::Flush => {
                        let s = issue(&sim, &mut port, &ata::flush_cache(true), &[]);
                        let b = alloc(&sim, 512);
                        pending.push((s, Op::Flush, b));
                    }
                }
            }
            let done = wait_completions(&sim, &mut port, pending.len(), ms(50));
            prop_assert_eq!(done.len(), pending.len());
            for c in &done {
                prop_assert!(c.is_ok(), "{:?}", c);
            }
            for (s, o, b) in pending {
                prop_assert!(done.iter().any(|c| c.slot == s));
                if let Op::Read { lba, n, .. } = o {
                    let got = read_all(&b);
                    let want = &before[(lba * 512) as usize..((lba + u64::from(n)) * 512) as usize];
                    prop_assert_eq!(&got[..], want, "read at {} x{}", lba, n);
                }
            }
            prop_assert!(port.is_idle());
        }
        // Final check of the whole disk.
        sim.with_device(|m, _| assert_eq!(m.disk(0).unwrap().data(), &shadow[..]));
    }
}
