//! PE affinity: `MPIDR_EL1` → the GIC's routing and SGI encodings
//! (`gic_cpu_to_affinity`, `__gic_populate_rdist`, `gic_compute_target_list`,
//! `gic_send_sgi`).

use crate::regs::Sgi1r;

/// `MPIDR_AFFINITY_LEVEL(mpidr, level)`: Aff0..Aff2 at bits 0, 8, 16 and
/// Aff3 at bit 32.
#[must_use]
pub const fn mpidr_level(mpidr: u64, level: u32) -> u64 {
    let shift = match level {
        0 => 0,
        1 => 8,
        2 => 16,
        _ => 32,
    };
    (mpidr >> shift) & 0xff
}

/// `gic_cpu_to_affinity`: the affinity in `GICD_IROUTER` layout
/// (Aff3 at 32, Aff2 at 16, Aff1 at 8, Aff0 at 0). With the ASR8601
/// erratum the levels are shifted down by one first.
#[must_use]
pub const fn cpu_to_affinity(mpidr: u64, asr8601: bool) -> u64 {
    let mpidr = if asr8601 {
        mpidr_level(mpidr, 1) | (mpidr_level(mpidr, 2) << 8)
    } else {
        mpidr
    };
    (mpidr_level(mpidr, 3) << 32)
        | (mpidr_level(mpidr, 2) << 16)
        | (mpidr_level(mpidr, 1) << 8)
        | mpidr_level(mpidr, 0)
}

/// `__gic_populate_rdist`: the 32-bit value `GICR_TYPER[63:32]` holds for
/// the PE with routing affinity `aff` (Aff3.Aff2.Aff1.Aff0, a byte each).
#[must_use]
pub const fn typer_affinity(aff: u64) -> u32 {
    ((mpidr_level(aff, 3) << 24)
        | (mpidr_level(aff, 2) << 16)
        | (mpidr_level(aff, 1) << 8)
        | mpidr_level(aff, 0)) as u32
}

/// `MPIDR_RS`: the range selector, Aff0 bits 7:4.
#[must_use]
pub const fn range_selector(aff: u64) -> u64 {
    (aff & 0xf0) >> 4
}

/// `MPIDR_TO_SGI_CLUSTER_ID`: everything but Aff0's low nibble.
#[must_use]
pub const fn cluster_id(aff: u64) -> u64 {
    aff & !0xf
}

/// `gic_send_sgi`: the `ICC_SGI1R_EL1` value raising SGI `intid` on the
/// PEs of `cluster_id` whose Aff0 low nibbles are set in `tlist`.
#[must_use]
pub const fn sgi1r(cluster_id: u64, tlist: u16, intid: u32) -> Sgi1r {
    Sgi1r(0)
        .with(Sgi1r::AFF3, mpidr_level(cluster_id, 3))
        .with(Sgi1r::AFF2, mpidr_level(cluster_id, 2))
        .with(Sgi1r::INTID, intid as u64)
        .with(Sgi1r::AFF1, mpidr_level(cluster_id, 1))
        .with(Sgi1r::RS, range_selector(cluster_id))
        .with(Sgi1r::TARGET_LIST, tlist as u64)
}

/// `gic_compute_target_list` over a list of target affinities, in the
/// caller's CPU order: each item is one `ICC_SGI1R_EL1` write, a cluster
/// and the run of consecutive targets in it. As in Linux, targets of one
/// cluster that are not adjacent in the list cost one write per run.
#[derive(Debug, Clone)]
pub struct TargetLists<'a> {
    affs: &'a [u64],
    pos: usize,
}

impl<'a> TargetLists<'a> {
    /// Group `affs` (routing affinities, [`cpu_to_affinity`]).
    #[must_use]
    pub const fn new(affs: &'a [u64]) -> Self {
        Self { affs, pos: 0 }
    }
}

impl Iterator for TargetLists<'_> {
    /// `(cluster_id, tlist)`.
    type Item = (u64, u16);

    fn next(&mut self) -> Option<(u64, u16)> {
        let first = *self.affs.get(self.pos)?;
        let cluster = cluster_id(first);
        let mut tlist = 0u16;
        while let Some(&a) = self.affs.get(self.pos) {
            if cluster_id(a) != cluster {
                break;
            }
            tlist |= 1 << (a & 0xf);
            self.pos += 1;
        }
        Some((cluster, tlist))
    }
}

/// Decode an `ICC_SGI1R_EL1` write back into the affinities it targets:
/// what a model or a hypervisor trapping the register does. Calls `f` with
/// each targeted affinity (IROUTER layout).
pub fn sgi1r_targets(v: Sgi1r, mut f: impl FnMut(u64)) {
    let base = (v.get(Sgi1r::AFF3) << 32)
        | (v.get(Sgi1r::AFF2) << 16)
        | (v.get(Sgi1r::AFF1) << 8)
        | (v.get(Sgi1r::RS) << 4);
    let tl = v.get(Sgi1r::TARGET_LIST);
    for bit in 0..16 {
        if tl & (1 << bit) != 0 {
            f(base | bit);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    #[test]
    fn affinity_layouts() {
        let mpidr = 0x0000_0012_8003_0201; // Aff3 0x12, U/MT bits, Aff2 3, Aff1 2, Aff0 1
        assert_eq!(cpu_to_affinity(mpidr, false), 0x12_0003_0201);
        assert_eq!(typer_affinity(0x12_0003_0201), 0x1203_0201);
        // ASR8601: Aff1 → Aff0, Aff2 → Aff1.
        assert_eq!(cpu_to_affinity(0x0003_0201, true), 0x0302);
        assert_eq!(range_selector(0x35), 3);
        assert_eq!(cluster_id(0x0102_0035), 0x0102_0030);
    }

    #[test]
    fn sgi1r_matches_linux_shifts() {
        let v = sgi1r((1 << 32) | (2 << 16) | (3 << 8) | 0x30, 0b1010, 5);
        assert_eq!(v.get(Sgi1r::AFF3), 0x01);
        assert_eq!(v.get(Sgi1r::AFF2), 0x02);
        assert_eq!(v.get(Sgi1r::AFF1), 0x03);
        assert_eq!(v.get(Sgi1r::RS), 3);
        assert_eq!(v.get(Sgi1r::INTID), 5);
        assert_eq!(v.get(Sgi1r::TARGET_LIST), 0b1010);
        assert_eq!(
            v.0,
            (1 << 48) | (2 << 32) | (5 << 24) | (3 << 16) | (3 << 44) | 0b1010
        );
    }

    #[test]
    fn target_lists_group_runs() {
        let affs = [0x100, 0x101, 0x103, 0x200, 0x10f, 0x110];
        let got: Vec<_> = TargetLists::new(&affs).collect();
        assert_eq!(
            got,
            [(0x100, 0b1011), (0x200, 1), (0x100, 1 << 15), (0x110, 1)]
        );
        assert_eq!(TargetLists::new(&[]).count(), 0);
    }

    proptest! {
        /// Every target appears in exactly one write, and decoding the
        /// writes gives back the set of targets.
        #[test]
        fn target_lists_cover_exactly(raw in prop::collection::vec((0u64..4, 0u64..4, 0u64..32), 0..24)) {
            let mut affs: Vec<u64> = raw.iter().map(|&(a2, a1, a0)| (a2 << 16) | (a1 << 8) | a0).collect();
            affs.dedup();
            let mut back = Vec::new();
            for (cluster, tl) in TargetLists::new(&affs) {
                prop_assert_ne!(tl, 0);
                sgi1r_targets(sgi1r(cluster, tl, 1), |a| back.push(a));
            }
            let mut want = affs.clone();
            want.sort_unstable();
            want.dedup();
            back.sort_unstable();
            back.dedup();
            prop_assert_eq!(back, want);
        }

        #[test]
        fn typer_affinity_roundtrips(a3: u8, a2: u8, a1: u8, a0: u8) {
            let mpidr = (u64::from(a3) << 32) | (u64::from(a2) << 16) | (u64::from(a1) << 8) | u64::from(a0);
            let aff = cpu_to_affinity(mpidr, false);
            prop_assert_eq!(aff, mpidr);
            let t = typer_affinity(aff);
            prop_assert_eq!(t, (u32::from(a3) << 24) | (u32::from(a2) << 16) | (u32::from(a1) << 8) | u32::from(a0));
        }
    }
}
