//! x2APIC cluster addressing (`x2apic_cluster.c`): the logical ID an
//! x2APIC derives from its APIC ID (SDM 11.12.10.2: cluster `ID[19:4]` in
//! bits 31:16, `1 << ID[3:0]` in bits 15:0), and the collapse of a CPU set
//! into one logical IPI per cluster (`__x2apic_send_IPI_mask`: "Collapse
//! cpus in a cluster so a single IPI per cluster is sent").

/// `apic_cluster(apicid)`: `apicid >> 4`.
#[must_use]
#[inline(always)]
pub const fn x2apic_cluster(apicid: u32) -> u32 {
    apicid >> 4
}

/// The logical x2APIC ID `APIC_LDR` reads for `apicid` (what
/// `init_x2apic_ldr` records in `x86_cpu_to_logical_apicid`).
#[must_use]
#[inline(always)]
pub const fn x2apic_logical_id(apicid: u32) -> u32 {
    (x2apic_cluster(apicid) << 16) | (1 << (apicid & 0xf))
}

/// Does logical destination `dest` include the APIC whose logical ID is
/// `ldr` (cluster model: same cluster, any common bit)?
#[must_use]
#[inline(always)]
pub const fn x2apic_logical_match(dest: u32, ldr: u32) -> bool {
    dest >> 16 == ldr >> 16 && dest & ldr & 0xffff != 0
}

/// The logical destinations covering `apicids`, one per run of APIC IDs
/// in the same cluster: sorted input (Linux's CPU order usually is) gives
/// one IPI per cluster.
#[derive(Debug, Clone)]
pub struct ClusterTargets<'a> {
    ids: &'a [u32],
    pos: usize,
}

impl<'a> ClusterTargets<'a> {
    /// Group `apicids`.
    #[must_use]
    pub const fn new(apicids: &'a [u32]) -> Self {
        Self {
            ids: apicids,
            pos: 0,
        }
    }
}

impl Iterator for ClusterTargets<'_> {
    /// A logical destination: cluster `<< 16 | bitmap`.
    type Item = u32;

    fn next(&mut self) -> Option<u32> {
        let first = *self.ids.get(self.pos)?;
        let cluster = x2apic_cluster(first);
        let mut dest = 0u32;
        while let Some(&id) = self.ids.get(self.pos) {
            if x2apic_cluster(id) != cluster {
                break;
            }
            dest |= x2apic_logical_id(id);
            self.pos += 1;
        }
        Some(dest)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    #[test]
    fn sdm_examples() {
        assert_eq!(x2apic_logical_id(0), 1);
        assert_eq!(x2apic_logical_id(0x13), 0x1_0008);
        let ids = [0, 1, 3, 0x10, 0x11, 2];
        let got: Vec<_> = ClusterTargets::new(&ids).collect();
        assert_eq!(got, [0b1011, 0x1_0003, 0b100]);
        assert!(x2apic_logical_match(0x1_0003, x2apic_logical_id(0x11)));
        assert!(!x2apic_logical_match(0x1_0003, x2apic_logical_id(0x01)));
    }

    proptest! {
        /// Every APIC ID is matched by exactly the destinations of its run
        /// and by at least one; no other ID in the input set is reached by
        /// a destination built without it.
        #[test]
        fn cover_exactly(mut ids in prop::collection::vec(0u32..0x60, 0..32)) {
            ids.sort_unstable();
            ids.dedup();
            let dests: Vec<_> = ClusterTargets::new(&ids).collect();
            let clusters: Vec<_> = {
                let mut c: Vec<_> = ids.iter().map(|&i| x2apic_cluster(i)).collect();
                c.dedup();
                c
            };
            prop_assert_eq!(dests.len(), clusters.len());
            for id in 0u32..0x60 {
                let hits = dests.iter().filter(|&&d| x2apic_logical_match(d, x2apic_logical_id(id))).count();
                prop_assert_eq!(hits, usize::from(ids.contains(&id)));
            }
        }
    }
}
