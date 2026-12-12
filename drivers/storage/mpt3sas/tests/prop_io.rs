//! Random READ/WRITE (10 and 16) over random segment splits, in both SGL
//! formats, against a shadow copy of the disk.

mod common;

use common::*;
use hw::{DmaBuffer, PciKey, Segment};
use mpt3sas::MpiVersion;
use mpt3sas_model::ModelConfig;
use proptest::prelude::*;
use scsi::Command;

#[derive(Debug, Clone)]
struct Op {
    write: bool,
    sixteen: bool,
    lba: u32,
    blocks: u16,
    cuts: Vec<u16>,
    seed: u8,
}

fn op() -> impl Strategy<Value = Op> {
    (
        any::<bool>(),
        any::<bool>(),
        0u32..2040,
        1u16..=8,
        prop::collection::vec(1u16..4096, 0..12),
        any::<u8>(),
    )
        .prop_map(|(write, sixteen, lba, blocks, cuts, seed)| Op {
            write,
            sixteen,
            lba,
            blocks,
            cuts,
            seed,
        })
}

/// Split `len` bytes at `cuts` (taken modulo the length), at most `max`
/// pieces.
fn pieces(len: u32, cuts: &[u16], max: usize) -> Vec<(u32, u32)> {
    let mut at: Vec<u32> = cuts
        .iter()
        .map(|&c| u32::from(c) % len)
        .filter(|&c| c != 0)
        .collect();
    at.sort_unstable();
    at.dedup();
    at.truncate(max.saturating_sub(1));
    let mut out = Vec::new();
    let mut prev = 0;
    for c in at.into_iter().chain([len]) {
        out.push((prev, c - prev));
        prev = c;
    }
    out
}

fn check(version: MpiVersion, ops: &[Op]) {
    let m = ModelConfig {
        version,
        facts: ModelConfig::facts_for(version),
        ..ModelConfig::default()
    };
    let id = if version == MpiVersion::Mpi2 {
        SAS2008
    } else {
        SAS3008
    };
    let (sim, mut ctrl) = world_with(m, mpt3sas::Config::for_pci(PciKey::new(id)).unwrap());
    let mut up = bring_up(&sim, &mut ctrl, CHOICE);
    let max = up.mu.geometry().sgl.max_segments();
    let mut shadow = vec![0u8; 2048 * 512];
    for op in ops {
        let len = u32::from(op.blocks) * 512;
        let buf = sim.alloc(len as usize, 4096);
        let segs: Vec<Segment> = pieces(len, &op.cuts, max)
            .into_iter()
            .map(|(off, n)| Segment::new(buf.bus_addr().offset(u64::from(off)), n))
            .collect();
        let lba = op.lba.min(2048 - u32::from(op.blocks));
        let at = lba as usize * 512;
        let cmd = match (op.write, op.sixteen) {
            (true, false) => Command::write10(lba, op.blocks, false, 512),
            (true, true) => Command::write16(u64::from(lba), u32::from(op.blocks), false, 512),
            (false, false) => Command::read10(lba, op.blocks, false, 512),
            (false, true) => Command::read16(u64::from(lba), u32::from(op.blocks), false, 512),
        };
        if op.write {
            let data = pattern(len as usize, op.seed);
            let mut b = buf;
            b.write_bytes(0, &data);
            b.sync_for_device(0, len as usize);
            let c = run(&sim, &mut up.mu, 9, cmd, &segs);
            assert!(c.outcome.is_good(), "{op:?}: {c:?}");
            shadow[at..at + len as usize].copy_from_slice(&data);
        } else {
            let c = run(&sim, &mut up.mu, 9, cmd, &segs);
            assert!(c.outcome.is_good(), "{op:?}: {c:?}");
            assert!(
                contents(&buf, len as usize) == shadow[at..at + len as usize],
                "{op:?}"
            );
        }
    }
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 24, ..ProptestConfig::default() })]

    #[test]
    fn ieee_io_matches_a_shadow_disk(ops in prop::collection::vec(op(), 1..12)) {
        check(MpiVersion::Mpi25, &ops);
    }

    #[test]
    fn mpi_io_matches_a_shadow_disk(ops in prop::collection::vec(op(), 1..12)) {
        check(MpiVersion::Mpi2, &ops);
    }
}
