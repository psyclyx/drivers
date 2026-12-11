//! Errata: the out-of-line workaround table of `arm_arch_timer.c`
//! (`ool_workarounds[]`, `struct arch_timer_erratum_workaround`) as data,
//! and the CPUs whose `CVAL` is only 32 bits wide (`__arch_timer_check_delta`).
//!
//! Matching is the caller's: a DT property, an arm64 CPU capability or an
//! ACPI OEM triple are all things only the kernel knows how to look up.
//! What the driver knows is *which* workaround each match selects and what
//! it changes: an unstable counter needs the re-read loop a workaround
//! implements in the caller's `SysReg`, and `set_next_event` must read the
//! counter through that same path.

/// How an erratum is identified (`enum arch_timer_erratum_match_type`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Match {
    /// A boolean property on the timer's device-tree node (`ate_match_dt`).
    DtProperty(&'static str),
    /// An arm64 CPU capability (`ate_match_local_cap_id`), by its name.
    LocalCap(&'static str),
    /// An ACPI GTDT OEM triple (`ate_match_acpi_oem_info`).
    AcpiOem {
        /// `oem_id`, 6 characters.
        oem_id: &'static str,
        /// `oem_table_id`, 8 characters.
        oem_table_id: &'static str,
        /// `oem_revision`.
        oem_revision: u32,
    },
}

/// One row of `ool_workarounds[]`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Erratum {
    /// What selects it.
    pub matches: Match,
    /// Linux's description string.
    pub desc: &'static str,
    /// The counter can return a stale value: reads of `CNTPCT`/`CNTVCT` go
    /// through the workaround (`read_cntpct_el0`/`read_cntvct_el0`) and
    /// `set_next_event` reads the counter the same way
    /// (`erratum_set_next_event_generic`).
    pub unstable_counter: bool,
    /// The compat vDSO must not use the counter (`disable_compat_vdso`).
    pub disable_compat_vdso: bool,
}

const fn unstable(matches: Match, desc: &'static str) -> Erratum {
    Erratum {
        matches,
        desc,
        unstable_counter: true,
        disable_compat_vdso: false,
    }
}

/// `ool_workarounds[]`, every row regardless of the `CONFIG_*` that
/// guards it in Linux.
pub const OOL_WORKAROUNDS: &[Erratum] = &[
    unstable(
        Match::DtProperty("fsl,erratum-a008585"),
        "Freescale erratum a005858",
    ),
    unstable(
        Match::DtProperty("hisilicon,erratum-161010101"),
        "HiSilicon erratum 161010101",
    ),
    unstable(
        Match::AcpiOem {
            oem_id: "HISI  ",
            oem_table_id: "HIP05   ",
            oem_revision: 0,
        },
        "HiSilicon erratum 161010101",
    ),
    unstable(
        Match::AcpiOem {
            oem_id: "HISI  ",
            oem_table_id: "HIP06   ",
            oem_revision: 0,
        },
        "HiSilicon erratum 161010101",
    ),
    unstable(
        Match::AcpiOem {
            oem_id: "HISI  ",
            oem_table_id: "HIP07   ",
            oem_revision: 0,
        },
        "HiSilicon erratum 161010101",
    ),
    unstable(
        Match::LocalCap("ARM64_WORKAROUND_858921"),
        "ARM erratum 858921",
    ),
    unstable(
        Match::DtProperty("allwinner,erratum-unknown1"),
        "Allwinner erratum UNKNOWN1",
    ),
    Erratum {
        matches: Match::LocalCap("ARM64_WORKAROUND_1418040"),
        desc: "ARM erratum 1418040",
        unstable_counter: false,
        disable_compat_vdso: true,
    },
];

/// The workaround a device-tree property selects (`arch_timer_check_dt_erratum`).
#[must_use]
pub fn erratum_for_dt_property(property: &str) -> Option<&'static Erratum> {
    OOL_WORKAROUNDS
        .iter()
        .find(|e| matches!(e.matches, Match::DtProperty(p) if p == property))
}

/// The workaround an arm64 CPU capability selects (`arch_timer_check_local_cap_erratum`).
#[must_use]
pub fn erratum_for_local_cap(cap: &str) -> Option<&'static Erratum> {
    OOL_WORKAROUNDS
        .iter()
        .find(|e| matches!(e.matches, Match::LocalCap(c) if c == cap))
}

/// The workaround an ACPI OEM triple selects (`arch_timer_check_acpi_oem_erratum`).
#[must_use]
pub fn erratum_for_acpi_oem(
    oem_id: &str,
    oem_table_id: &str,
    oem_revision: u32,
) -> Option<&'static Erratum> {
    OOL_WORKAROUNDS.iter().find(|e| {
        matches!(
            e.matches,
            Match::AcpiOem { oem_id: i, oem_table_id: t, oem_revision: r }
                if i == oem_id && t == oem_table_id && r == oem_revision
        )
    })
}

/// `MIDR_EL1` field extraction (`MIDR_IMPLEMENTOR`, `MIDR_VARIANT`,
/// `MIDR_PARTNUM`, `MIDR_REVISION`).
pub mod midr {
    /// Implementer, bits 31:24.
    #[must_use]
    pub const fn implementer(midr: u32) -> u32 {
        midr >> 24
    }
    /// Variant, bits 23:20.
    #[must_use]
    pub const fn variant(midr: u32) -> u32 {
        (midr >> 20) & 0xf
    }
    /// Part number, bits 15:4.
    #[must_use]
    pub const fn partnum(midr: u32) -> u32 {
        (midr >> 4) & 0xfff
    }
    /// Revision, bits 3:0.
    #[must_use]
    pub const fn revision(midr: u32) -> u32 {
        midr & 0xf
    }
    /// `ARM_CPU_IMP_APM`.
    pub const IMP_APM: u32 = 0x50;
    /// `APM_CPU_PART_XGENE`.
    pub const PART_XGENE: u32 = 0x000;
    /// `APM_CPU_VAR_POTENZA`.
    pub const VAR_POTENZA: u32 = 0x0;
}

/// `__arch_timer_check_delta`'s `broken_cval_midrs[]`: X-Gene 1 implements
/// `CVAL` in terms of `TVAL`, so a one-shot delta is limited to 31 bits.
#[must_use]
pub const fn has_broken_cval(midr_el1: u32) -> bool {
    midr::implementer(midr_el1) == midr::IMP_APM
        && midr::partnum(midr_el1) == midr::PART_XGENE
        && midr::variant(midr_el1) == midr::VAR_POTENZA
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_lookups() {
        assert_eq!(OOL_WORKAROUNDS.len(), 8);
        let e = erratum_for_dt_property("fsl,erratum-a008585").unwrap();
        assert!(e.unstable_counter && !e.disable_compat_vdso);
        assert!(erratum_for_dt_property("nope").is_none());
        let e = erratum_for_local_cap("ARM64_WORKAROUND_1418040").unwrap();
        assert!(!e.unstable_counter && e.disable_compat_vdso);
        assert!(
            erratum_for_local_cap("ARM64_WORKAROUND_858921")
                .unwrap()
                .unstable_counter
        );
        assert!(erratum_for_acpi_oem("HISI  ", "HIP06   ", 0).is_some());
        assert!(erratum_for_acpi_oem("HISI  ", "HIP06   ", 1).is_none());
        assert!(erratum_for_acpi_oem("INTEL ", "HIP06   ", 0).is_none());
        assert_eq!(e.desc, "ARM erratum 1418040");
    }

    #[test]
    fn xgene_detection() {
        // MIDR of an X-Gene 1 Potenza r0p1: implementer 'P', variant 0, part 0.
        let xgene = (midr::IMP_APM << 24) | (0xf << 16) | 0x1;
        assert!(has_broken_cval(xgene));
        assert!(
            !has_broken_cval(xgene | (1 << 20)),
            "variant 1 is not Potenza"
        );
        // Cortex-A57 r1p1 (QEMU default).
        let a57 = 0x411f_d071;
        assert!(!has_broken_cval(a57));
        assert_eq!(midr::implementer(a57), 0x41);
        assert_eq!(midr::partnum(a57), 0xd07);
        assert_eq!(midr::variant(a57), 1);
        assert_eq!(midr::revision(a57), 1);
    }
}
