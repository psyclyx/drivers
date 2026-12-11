//! Errata as data: `gic_quirks[]` of `irq-gic-v3.c` and `irq-gic.c`,
//! matched the way `gic_enable_quirks` (on `GICD_IIDR`) and
//! `gic_enable_of_quirks` (on the device-tree node) match them.
//!
//! Firmware lookups (a node's `compatible`, a boolean property, the
//! machine's `compatible`, the SMCCC SoC id) are the caller's; it hands
//! what it found in a [`Firmware`].

use pure_hw::flags;

flags! {
    /// Workarounds in effect. Bits 0–3 are Linux's `gic_data.flags`
    /// (`FLAGS_WORKAROUND_*`); the rest stand for Linux's static keys and
    /// in-place fixups, named after them.
    pub struct Quirks(u64) {
        /// Firmware left `GICR_WAKER` inaccessible: never touch it
        /// (`gic_enable_redist` returns at once).
        GICR_WAKER_MSM8996 = 0, "FLAGS_WORKAROUND_GICR_WAKER_MSM8996";
        /// Reading reserved registers aborts: do not read `GICD_TYPER2`.
        CAVIUM_ERRATUM_38539 = 1, "FLAGS_WORKAROUND_CAVIUM_ERRATUM_38539";
        /// Affinities are shifted down a level (`gic_cpu_to_affinity`).
        ASR_ERRATUM_8601001 = 2, "FLAGS_WORKAROUND_ASR_ERRATUM_8601001";
        /// RK3399 integration: force `GICD_CTLR.DS` when Group 0 is ours
        /// (`gic_prio_init`).
        INSECURE = 3, "FLAGS_WORKAROUND_INSECURE";
        /// HIP06/HIP07 report ESPIs they do not have: clear
        /// `GICD_TYPER[9:8]` (`gic_enable_quirk_hip06_07`).
        HIP06_07_ESPI = 8, "gic_enable_quirk_hip06_07";
        /// NVIDIA T241-FABRIC-4: SPI state reads go to per-chip alias
        /// frames (`gic_nvidia_t241_erratum`). Recorded; the alias frames
        /// are not implemented (see the README's known gaps).
        NVIDIA_T241 = 9, "gic_nvidia_t241_erratum";
        /// GIC-700 2941627: an SPI routed to another PE must also be
        /// deactivated through `GICD_ICACTIVER` (`gic_arm64_2941627_erratum`).
        ARM64_2941627 = 10, "gic_arm64_2941627_erratum";
        /// The redistributors' tables are not coherent
        /// (`RDIST_FLAGS_FORCE_NON_SHAREABLE`; matters only to an ITS).
        RDIST_NON_COHERENT = 11, "RDIST_FLAGS_FORCE_NON_SHAREABLE";
        /// GICv2 on a bus that cannot do byte accesses: `ITARGETSR`
        /// updates read-modify-write a word (`needs_rmw_access`).
        V2_RMW_ACCESS = 12, "needs_rmw_access";
    }
}

/// How a row is selected (`struct gic_quirk`: `compatible`, `property`,
/// or `iidr`/`mask`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Match {
    /// The GIC node is compatible with this string.
    Compatible(&'static str),
    /// The GIC node has this boolean property.
    Property(&'static str),
    /// `(GICD_IIDR & mask) == iidr`.
    Iidr {
        /// Value after masking.
        iidr: u32,
        /// Mask.
        mask: u32,
    },
}

/// Further condition an `init` hook checks before applying the row.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Also {
    /// Nothing more.
    Always,
    /// `of_machine_is_compatible(..)`.
    Machine(&'static str),
    /// `arm_smccc_get_soc_id_version() == ..` (and, in Linux, at least
    /// three chips' redistributor regions, which the caller checks).
    SocId(i32),
}

/// One row of `gic_quirks[]`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Quirk {
    /// Linux's description, as printed by "GIC: enabling workaround for %s".
    pub desc: &'static str,
    /// What selects it.
    pub matches: Match,
    /// What the `init` hook checks besides.
    pub also: Also,
    /// What it sets.
    pub sets: Quirks,
}

/// `SMCCC_SOC_ID_T241`.
pub const SMCCC_SOC_ID_T241: i32 = 0x036b_0241;

/// `irq-gic-v3.c` `gic_quirks[]`, in Linux's order.
pub const GICV3_QUIRKS: &[Quirk] = &[
    Quirk {
        desc: "GICv3: Qualcomm MSM8996 broken firmware",
        matches: Match::Compatible("qcom,msm8996-gic-v3"),
        also: Also::Always,
        sets: Quirks::GICR_WAKER_MSM8996,
    },
    Quirk {
        desc: "GICv3: ASR erratum 8601001",
        matches: Match::Compatible("asr,asr8601-gic-v3"),
        also: Also::Always,
        sets: Quirks::ASR_ERRATUM_8601001,
    },
    Quirk {
        desc: "GICv3: HIP06 erratum 161010803",
        matches: Match::Iidr {
            iidr: 0x0204_043b,
            mask: 0xffff_ffff,
        },
        also: Also::Always,
        sets: Quirks::HIP06_07_ESPI,
    },
    Quirk {
        desc: "GICv3: HIP07 erratum 161010803",
        matches: Match::Iidr {
            iidr: 0x0000_0000,
            mask: 0xffff_ffff,
        },
        also: Also::Always,
        sets: Quirks::HIP06_07_ESPI,
    },
    Quirk {
        desc: "GICv3: Cavium erratum 38539",
        matches: Match::Iidr {
            iidr: 0xa000_034c,
            mask: 0xe8f0_0fff,
        },
        also: Also::Always,
        sets: Quirks::CAVIUM_ERRATUM_38539,
    },
    Quirk {
        desc: "GICv3: NVIDIA erratum T241-FABRIC-4",
        matches: Match::Iidr {
            iidr: 0x0402_043b,
            mask: 0xffff_ffff,
        },
        also: Also::SocId(SMCCC_SOC_ID_T241),
        sets: Quirks::NVIDIA_T241,
    },
    Quirk {
        desc: "GICv3: ARM64 erratum 2941627",
        matches: Match::Iidr {
            iidr: 0x0400_043b,
            mask: 0xff0e_0fff,
        },
        also: Also::Always,
        sets: Quirks::ARM64_2941627,
    },
    Quirk {
        desc: "GICv3: ARM64 erratum 2941627",
        matches: Match::Iidr {
            iidr: 0x0402_043b,
            mask: 0xff0f_0fff,
        },
        also: Also::Always,
        sets: Quirks::ARM64_2941627,
    },
    Quirk {
        desc: "GICv3: non-coherent attribute",
        matches: Match::Property("dma-noncoherent"),
        also: Also::Always,
        sets: Quirks::RDIST_NON_COHERENT,
    },
    Quirk {
        desc: "GICv3: Insecure RK3399 integration",
        matches: Match::Iidr {
            iidr: 0x0000_043b,
            mask: 0xff00_0fff,
        },
        also: Also::Machine("rockchip,rk3399"),
        sets: Quirks::INSECURE,
    },
];

/// `irq-gic.c` `gic_quirks[]`.
pub const GICV2_QUIRKS: &[Quirk] = &[Quirk {
    desc: "broken byte access",
    matches: Match::Compatible("arm,pl390"),
    also: Also::Machine("renesas,emev2"),
    sets: Quirks::V2_RMW_ACCESS,
}];

/// What the caller's firmware description says about the GIC node and the
/// machine. Empty by default (an ACPI system, or a bare-metal caller that
/// knows its GIC is not one of the broken ones).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Firmware<'a> {
    /// The GIC node's `compatible` strings.
    pub compatible: &'a [&'a str],
    /// Boolean properties present on the GIC node.
    pub properties: &'a [&'a str],
    /// The root node's `compatible` strings.
    pub machine: &'a [&'a str],
    /// `arm_smccc_get_soc_id_version()`, if the firmware implements it.
    pub soc_id: Option<i32>,
}

impl Firmware<'_> {
    fn has(list: &[&str], s: &str) -> bool {
        list.contains(&s)
    }
}

impl Quirk {
    /// Does this row apply? IIDR rows match on `iidr`; node rows on `fw`
    /// (Linux runs `gic_enable_of_quirks` and `gic_enable_quirks` over the
    /// same table, each skipping the other's rows).
    #[must_use]
    pub fn applies(&self, iidr: u32, fw: &Firmware<'_>) -> bool {
        let first = match self.matches {
            Match::Compatible(c) => Firmware::has(fw.compatible, c),
            Match::Property(p) => Firmware::has(fw.properties, p),
            Match::Iidr { iidr: want, mask } => iidr & mask == want,
        };
        first
            && match self.also {
                Also::Always => true,
                Also::Machine(m) => Firmware::has(fw.machine, m),
                Also::SocId(id) => fw.soc_id == Some(id),
            }
    }
}

/// Every workaround `table` selects for a GIC with `iidr` described by `fw`.
#[must_use]
pub fn quirks_for(table: &[Quirk], iidr: u32, fw: &Firmware<'_>) -> Quirks {
    table
        .iter()
        .filter(|q| q.applies(iidr, fw))
        .fold(Quirks::NONE, |acc, q| acc | q.sets)
}

/// [`quirks_for`] over [`GICV3_QUIRKS`] with IIDR rows only: what a
/// caller with no firmware description gets.
#[must_use]
pub fn iidr_quirks(iidr: u32) -> Quirks {
    quirks_for(GICV3_QUIRKS, iidr, &Firmware::default())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn iidr_rows() {
        assert_eq!(iidr_quirks(0x0204_043b), Quirks::HIP06_07_ESPI);
        assert_eq!(iidr_quirks(0), Quirks::HIP06_07_ESPI, "HIP07 has no IIDR");
        assert_eq!(iidr_quirks(0xa000_034c), Quirks::CAVIUM_ERRATUM_38539);
        assert_eq!(
            iidr_quirks(0xb001_034c),
            Quirks::CAVIUM_ERRATUM_38539,
            "bits outside 0xe8f00fff"
        );
        assert_eq!(
            iidr_quirks(0xa010_034c),
            Quirks::NONE,
            "a different variant"
        );
        // GIC-700 r0/r1 and variant 2: 2941627; T241 needs its SoC id.
        assert_eq!(iidr_quirks(0x0400_043b), Quirks::ARM64_2941627);
        assert_eq!(iidr_quirks(0x0401_043b), Quirks::ARM64_2941627);
        assert_eq!(iidr_quirks(0x0402_043b), Quirks::ARM64_2941627);
        let t241 = Firmware {
            soc_id: Some(SMCCC_SOC_ID_T241),
            ..Firmware::default()
        };
        assert_eq!(
            quirks_for(GICV3_QUIRKS, 0x0402_043b, &t241),
            Quirks::NVIDIA_T241 | Quirks::ARM64_2941627
        );
        // QEMU's GICv3 reports 0x0000043b: it matches the RK3399 row's IIDR,
        // which then needs the machine as well.
        assert_eq!(iidr_quirks(0x0100_043b), Quirks::NONE);
        let rk = Firmware {
            machine: &["rockchip,rk3399"],
            ..Firmware::default()
        };
        assert_eq!(quirks_for(GICV3_QUIRKS, 0x0000_043b, &rk), Quirks::INSECURE);
        assert_eq!(iidr_quirks(0x0000_043b), Quirks::NONE);
    }

    #[test]
    fn node_rows() {
        let fw = Firmware {
            compatible: &["qcom,msm8996-gic-v3", "arm,gic-v3"],
            properties: &["dma-noncoherent"],
            ..Firmware::default()
        };
        assert_eq!(
            quirks_for(GICV3_QUIRKS, 0x0300_043b, &fw),
            Quirks::GICR_WAKER_MSM8996 | Quirks::RDIST_NON_COHERENT
        );
        let asr = Firmware {
            compatible: &["asr,asr8601-gic-v3"],
            ..Firmware::default()
        };
        assert_eq!(
            quirks_for(GICV3_QUIRKS, 0x0300_043b, &asr),
            Quirks::ASR_ERRATUM_8601001
        );
        let emev2 = Firmware {
            compatible: &["arm,pl390"],
            machine: &["renesas,emev2"],
            ..Firmware::default()
        };
        assert_eq!(quirks_for(GICV2_QUIRKS, 0, &emev2), Quirks::V2_RMW_ACCESS);
        let pl390 = Firmware {
            compatible: &["arm,pl390"],
            ..Firmware::default()
        };
        assert_eq!(quirks_for(GICV2_QUIRKS, 0, &pl390), Quirks::NONE);
        assert_eq!(GICV3_QUIRKS.len(), 10);
    }
}
