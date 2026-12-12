//! Property test of the data path against a model of the namespace: any
//! sequence of writes and reads, under any stream chunking, stutter, R2T
//! window, H2C and C2H size, digest choice and payload scattering, reads
//! back exactly what a byte array would.

mod common;

use common::*;
use nvme_spec::nvm::ReadWrite;
use nvme_tcp::Data;
use nvme_tcp::wire::Digests;
use nvme_tcp_model::ModelConfig;
use proptest::prelude::*;

#[derive(Debug, Clone)]
enum Op {
    Write { slba: u64, nlb: u32, seed: u8 },
    Read { slba: u64, nlb: u32 },
}

fn op() -> impl Strategy<Value = Op> {
    prop_oneof![
        (0u64..200, 1u32..=40, any::<u8>()).prop_map(|(slba, nlb, seed)| Op::Write {
            slba,
            nlb,
            seed
        }),
        (0u64..200, 1u32..=40).prop_map(|(slba, nlb)| Op::Read { slba, nlb }),
    ]
}

proptest! {
    #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 2 } else { 48 }, failure_persistence: None, ..ProptestConfig::default() })]
    #[test]
    fn io_matches_a_byte_array(
        io_chunk in prop_oneof![Just(usize::MAX), 1usize..3000],
        stutter in prop_oneof![Just(None), (2u32..6).prop_map(Some)],
        maxh2cdata in prop_oneof![Just(4096u32), Just(8192), Just(65536)],
        r2t_max in 512u32..40_000,
        c2h_chunk in 100u32..20_000,
        c2h_success: bool,
        header: bool,
        data: bool,
        piece in prop_oneof![Just(None), (1usize..5000).prop_map(Some)],
        batch in 1usize..6,
        ops in proptest::collection::vec(op(), 1..12),
    ) {
        let m = ModelConfig {
            io_chunk,
            stutter,
            maxh2cdata,
            r2t_max,
            c2h_chunk,
            c2h_success,
            ..ModelConfig::default()
        };
        let cfg = nvme_tcp::Config { digests: Digests { header, data }, ..config_for(&m) };
        let (sim, mut ctrl) = world_with(m, cfg);
        bring_up(&sim, &mut ctrl, 1);
        let mut q = io_queue(&sim, &ctrl, 1);
        let mut model = vec![0u8; 2048 * 512];
        // Commands go out `batch` at a time. Within a batch the target may
        // run them in any order, so a batch never holds two writes to one
        // block, and a read in it sees each block before or after its write.
        let mut batches: Vec<Vec<Op>> = Vec::new();
        for o in ops {
            let range = |o: &Op| match *o {
                Op::Write { slba, nlb, .. } | Op::Read { slba, nlb } => (slba, slba + u64::from(nlb)),
            };
            let clash = batches.last().is_some_and(|b: &Vec<Op>| {
                b.len() >= batch
                    || (matches!(o, Op::Write { .. })
                        && b.iter().any(|x| matches!(x, Op::Write { .. }) && {
                            let (a, e) = range(x);
                            let (c, d) = range(&o);
                            a < d && c < e
                        }))
            });
            if batches.is_empty() || clash {
                batches.push(Vec::new());
            }
            batches.last_mut().unwrap().push(o);
        }
        for chunk in &batches {
            let mut p = Bufs { piece, ..Bufs::default() };
            let mut reads = Vec::new();
            let before = model.clone();
            for o in chunk {
                match *o {
                    Op::Write { slba, nlb, seed } => {
                        let bytes = pattern(seed, nlb as usize * 512);
                        let cid = q.submit(ReadWrite::new(1, slba, nlb).write().unwrap(),
                                           Data::ToController(bytes.len() as u32)).unwrap();
                        model[slba as usize * 512..][..bytes.len()].copy_from_slice(&bytes);
                        p.out.insert(cid, bytes);
                    }
                    Op::Read { slba, nlb } => {
                        let len = nlb as usize * 512;
                        let cid = q.submit(ReadWrite::new(1, slba, nlb).read().unwrap(),
                                           Data::FromController(len as u32)).unwrap();
                        p.inn.insert(cid, vec![0; len]);
                        reads.push((cid, slba as usize * 512, len));
                    }
                }
            }
            let done = drive(&sim, &mut q, &mut p, chunk.len()).unwrap();
            prop_assert!(done.iter().all(|c| c.status.is_success()));
            for (cid, at, len) in reads {
                let got = &p.inn[&cid];
                // Unordered with this batch's writes: either the old or the
                // new contents, per block.
                for b in 0..len / 512 {
                    let g = &got[b * 512..][..512];
                    let old = &before[at + b * 512..][..512];
                    let new = &model[at + b * 512..][..512];
                    prop_assert!(g == old || g == new, "read block {} of {}", b, cid);
                }
            }
        }
        let stored = sim.with_device(|t, _| t.storage().to_vec());
        prop_assert!(stored == model);
    }
}
