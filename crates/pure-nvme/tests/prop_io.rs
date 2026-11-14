//! Property test: random sequences of writes, reads, write-zeroes and
//! deallocates through the driver agree with a shadow copy of the
//! namespace, for random queue depths and transfer shapes.

mod common;

use common::*;
use proptest::prelude::*;
use pure_nvme::prp::PageSize;
use pure_nvme::wire::nvm::{self, DsmRange, dsm_attr};
use pure_nvme_model::ModelConfig;
use pure_sim::DmaBuffer;

#[derive(Debug, Clone)]
enum Op {
    Write {
        lba: u64,
        nlb: u32,
        seed: u8,
        offset: usize,
    },
    Read {
        lba: u64,
        nlb: u32,
        offset: usize,
    },
    Zero {
        lba: u64,
        nlb: u32,
    },
    Discard {
        lba: u64,
        nlb: u32,
    },
    Flush,
}

const BLOCKS: u64 = 1024;

fn op() -> impl Strategy<Value = Op> {
    let range =
        (0u64..BLOCKS).prop_flat_map(|lba| (Just(lba), 1u32..=((BLOCKS - lba).min(40) as u32)));
    prop_oneof![
        // PRP1 may be offset within its page but must stay dword aligned (§4.1.1).
        4 => (range.clone(), any::<u8>(), 0usize..1024).prop_map(|((lba, nlb), seed, offset)| Op::Write { lba, nlb, seed, offset: offset * 4 }),
        4 => (range.clone(), 0usize..1024).prop_map(|((lba, nlb), offset)| Op::Read { lba, nlb, offset: offset * 4 }),
        1 => range.clone().prop_map(|(lba, nlb)| Op::Zero { lba, nlb }),
        1 => range.prop_map(|(lba, nlb)| Op::Discard { lba, nlb }),
        1 => Just(Op::Flush),
    ]
}

proptest! {
    #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 2 } else { 48 }, failure_persistence: None, ..ProptestConfig::default() })]
    #[test]
    fn random_io_matches_shadow(ops in prop::collection::vec(op(), 1..40), depth in 2u32..9, lba_shift in prop::sample::select(vec![9u8, 12])) {
        let cfg = ModelConfig { ns_blocks: BLOCKS, lba_shift, ..ModelConfig::default() };
        let (sim, mut ctrl) = world(cfg);
        bring_up(&sim, &mut ctrl, 1);
        let mut pair = make_pair(&sim, &mut ctrl, 1, Some(depth));
        let bs = 1usize << lba_shift;
        let mut shadow = vec![0u8; BLOCKS as usize * bs];
        let mut cid = 0u16;
        for o in ops {
            cid = cid.wrapping_add(1);
            match o {
                Op::Write { lba, nlb, seed, offset } => {
                    let len = nlb as usize * bs;
                    let mut t = transfer(&sim, offset, len);
                    let data: Vec<u8> = (0..len).map(|i| (i as u8) ^ seed).collect();
                    t.data.write_bytes(offset, &data);
                    let c = run_io(&sim, &mut pair, &write_cmd(1, lba, nlb, t.prps).with_cid(cid));
                    assert_ok(&c, cid);
                    shadow[lba as usize * bs..lba as usize * bs + len].copy_from_slice(&data);
                }
                Op::Read { lba, nlb, offset } => {
                    let len = nlb as usize * bs;
                    let r = transfer(&sim, offset, len);
                    let c = run_io(&sim, &mut pair, &read_cmd(1, lba, nlb, r.prps).with_cid(cid));
                    assert_ok(&c, cid);
                    let mut got = vec![0u8; len];
                    r.data.read_bytes(offset, &mut got);
                    prop_assert_eq!(&got[..], &shadow[lba as usize * bs..lba as usize * bs + len]);
                }
                Op::Zero { lba, nlb } => {
                    let c = run_io(&sim, &mut pair, &nvm::write_zeroes(1, lba, nlb, false).unwrap().with_cid(cid));
                    assert_ok(&c, cid);
                    shadow[lba as usize * bs..(lba as usize + nlb as usize) * bs].fill(0);
                }
                Op::Discard { lba, nlb } => {
                    let mut ranges = sim.alloc(256 * 16, 4096);
                    ranges.write_bytes(0, &DsmRange { cattr: 0, nlb, slba: lba }.to_bytes());
                    let prps = pure_nvme::prp::prps_for_small_transfer(PageSize::SHIFT_4K, ranges.bus_addr(), 4096).unwrap();
                    let c = run_io(&sim, &mut pair, &prps.apply(nvm::dataset_management(1, 1, dsm_attr::AD).unwrap()).with_cid(cid));
                    assert_ok(&c, cid);
                    shadow[lba as usize * bs..(lba as usize + nlb as usize) * bs].fill(0);
                }
                Op::Flush => {
                    let c = run_io(&sim, &mut pair, &nvm::flush(1).with_cid(cid));
                    assert_ok(&c, cid);
                }
            }
            prop_assert_eq!(pair.in_flight(), 0);
            prop_assert!(!pair.is_desynced());
        }
        let ns = sim.with_device(|m, _| m.namespace(1).to_vec());
        prop_assert_eq!(ns, shadow);
    }
}
