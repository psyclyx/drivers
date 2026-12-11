//! CPU-keyed behaviour, from Linux. There is no PCI id here: the local
//! APIC's quirks are keyed on the CPU (`struct x86_cpu_id`), so the table
//! key is [`CpuId`].
//!
//! | Here | Linux |
//! |------|-------|
//! | [`DEADLINE_ERRATA`], [`deadline_timer_usable`] | `deadline_match[]`, `apic_validate_deadline_timer()` (`apic.c`) |
//! | [`modern_apic`] | `modern_apic()` (`apic.c`) |
//! | [`init_udelay_us`] | `smp_set_init_udelay()` (`smpboot.c`) |
//! | [`quirks_for`] | the three above as one flag set |

use pure_hw::flags;

use crate::wire::cpuid::{CpuId, Features, Vendor};

flags! {
    /// Decisions Linux takes from the CPU's identity. Linux keeps them as
    /// feature bits and file-local variables, not one flag word; the
    /// second name is where each comes from.
    pub struct Quirks(u32) {
        /// The TSC-deadline timer is advertised but unusable on this
        /// microcode ("TSC_DEADLINE disabled due to Errata").
        TSC_DEADLINE_ERRATUM = 0, "apic_validate_deadline_timer";
        /// Not a "modern" APIC: `sync_Arb_IDs()` is needed (a P6-era
        /// 82489DX-style arbitration bus).
        LEGACY_APIC = 1, "!modern_apic";
        /// Hold INIT asserted for 10 ms before de-asserting it
        /// (`UDELAY_10MS_LEGACY`; modern CPUs need no delay).
        INIT_DELAY_10MS = 2, "UDELAY_10MS_LEGACY";
    }
}

/// One `deadline_match[]` row: Intel family 6 `model`, steppings
/// `steppings.0..=steppings.1`, the first good microcode revision.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DeadlineErratum {
    /// Family 6 model (`INTEL_*`).
    pub model: u8,
    /// Inclusive stepping range (`X86_MATCH_VFM_STEPS`; all steppings for
    /// `X86_MATCH_VFM`).
    pub steppings: (u8, u8),
    /// `driver_data`: the minimum microcode revision.
    pub min_microcode: u32,
    /// Linux's name for the model.
    pub name: &'static str,
}

const fn row(model: u8, lo: u8, hi: u8, min_microcode: u32, name: &'static str) -> DeadlineErratum {
    DeadlineErratum {
        model,
        steppings: (lo, hi),
        min_microcode,
        name,
    }
}

/// `deadline_match[]`, in Linux's order.
pub const DEADLINE_ERRATA: &[DeadlineErratum] = &[
    row(0x3f, 0x2, 0x2, 0x3a, "INTEL_HASWELL_X (EP)"),
    row(0x3f, 0x4, 0x4, 0x0f, "INTEL_HASWELL_X (EX)"),
    row(0x4f, 0x0, 0xf, 0x0b00_0020, "INTEL_BROADWELL_X"),
    row(0x56, 0x2, 0x2, 0x0000_0011, "INTEL_BROADWELL_D"),
    row(0x56, 0x3, 0x3, 0x0700_000e, "INTEL_BROADWELL_D"),
    row(0x56, 0x4, 0x4, 0x0f00_000c, "INTEL_BROADWELL_D"),
    row(0x56, 0x5, 0x5, 0x0e00_0003, "INTEL_BROADWELL_D"),
    row(0x55, 0x3, 0x3, 0x0100_0136, "INTEL_SKYLAKE_X"),
    row(0x55, 0x4, 0x4, 0x0200_0014, "INTEL_SKYLAKE_X"),
    row(0x55, 0x5, 0xf, 0, "INTEL_SKYLAKE_X"),
    row(0x3c, 0x0, 0xf, 0x22, "INTEL_HASWELL"),
    row(0x45, 0x0, 0xf, 0x20, "INTEL_HASWELL_L"),
    row(0x46, 0x0, 0xf, 0x17, "INTEL_HASWELL_G"),
    row(0x3d, 0x0, 0xf, 0x25, "INTEL_BROADWELL"),
    row(0x47, 0x0, 0xf, 0x17, "INTEL_BROADWELL_G"),
    row(0x4e, 0x0, 0xf, 0xb2, "INTEL_SKYLAKE_L"),
    row(0x5e, 0x0, 0xf, 0xb2, "INTEL_SKYLAKE"),
    row(0x8e, 0x0, 0xf, 0x52, "INTEL_KABYLAKE_L"),
    row(0x9e, 0x0, 0xf, 0x52, "INTEL_KABYLAKE"),
];

/// The first `deadline_match[]` row matching `cpu` (`x86_match_cpu`).
#[must_use]
pub fn deadline_erratum(cpu: &CpuId) -> Option<&'static DeadlineErratum> {
    if cpu.vendor != Vendor::Intel || cpu.family != 6 {
        return None;
    }
    DEADLINE_ERRATA
        .iter()
        .find(|r| r.model == cpu.model && (r.steppings.0..=r.steppings.1).contains(&cpu.stepping))
}

/// `apic_validate_deadline_timer()`: the CPU advertises the TSC-deadline
/// timer, and either runs under a hypervisor, matches no errata row, or
/// has at least the row's microcode. (Xen PV is the caller's.)
#[must_use]
pub fn deadline_timer_usable(cpu: &CpuId, features: &Features) -> bool {
    if !features.tsc_deadline {
        return false;
    }
    if features.hypervisor {
        return true;
    }
    deadline_erratum(cpu).is_none_or(|r| cpu.microcode >= r.min_microcode)
}

/// `modern_apic()`: AMD family 0xf and later and every Hygon are modern
/// whatever their APIC version says; otherwise an `APIC_LVR` version of
/// at least `0x14`.
#[must_use]
pub const fn modern_apic(cpu: &CpuId, lvr_version: u8) -> bool {
    match cpu.vendor {
        Vendor::Amd if cpu.family >= 0xf => true,
        Vendor::Hygon => true,
        _ => lvr_version >= 0x14,
    }
}

/// `smp_set_init_udelay()`: microseconds to hold INIT asserted. Zero on
/// Intel from the Pentium Pro (family 6 model 1), AMD from family 0xf
/// and Hygon from family 0x18; `UDELAY_10MS_LEGACY` otherwise.
#[must_use]
pub const fn init_udelay_us(cpu: &CpuId) -> u32 {
    let modern = match cpu.vendor {
        Vendor::Intel => cpu.family > 6 || (cpu.family == 6 && cpu.model >= 1),
        Vendor::Hygon => cpu.family >= 0x18,
        Vendor::Amd => cpu.family >= 0xf,
        Vendor::Other => false,
    };
    if modern { 0 } else { 10_000 }
}

/// Linux's decisions for `cpu` with `features` and an `APIC_LVR` version
/// of `lvr_version`.
#[must_use]
pub fn quirks_for(cpu: &CpuId, features: &Features, lvr_version: u8) -> Quirks {
    let mut q = Quirks::NONE;
    if features.tsc_deadline && !deadline_timer_usable(cpu, features) {
        q |= Quirks::TSC_DEADLINE_ERRATUM;
    }
    if !modern_apic(cpu, lvr_version) {
        q |= Quirks::LEGACY_APIC;
    }
    if init_udelay_us(cpu) != 0 {
        q |= Quirks::INIT_DELAY_10MS;
    }
    q
}

#[cfg(test)]
mod tests {
    use super::*;

    fn intel(model: u8, stepping: u8, microcode: u32) -> CpuId {
        CpuId {
            vendor: Vendor::Intel,
            family: 6,
            model,
            stepping,
            microcode,
        }
    }
    const DL: Features = Features {
        apic: true,
        x2apic: true,
        tsc_deadline: true,
        hypervisor: false,
        arat: true,
    };

    #[test]
    fn deadline_errata() {
        // Skylake desktop needs 0xb2.
        assert!(!deadline_timer_usable(&intel(0x5e, 3, 0xb1), &DL));
        assert!(deadline_timer_usable(&intel(0x5e, 3, 0xb2), &DL));
        // Haswell-X EP stepping 2 vs. an unlisted stepping.
        assert!(!deadline_timer_usable(&intel(0x3f, 2, 0x39), &DL));
        assert!(deadline_timer_usable(&intel(0x3f, 3, 0), &DL));
        // Skylake-X 5..15: every microcode is fine.
        assert!(deadline_timer_usable(&intel(0x55, 7, 0), &DL));
        // A hypervisor is trusted; no feature, no timer.
        let hv = Features {
            hypervisor: true,
            ..DL
        };
        assert!(deadline_timer_usable(&intel(0x5e, 3, 0), &hv));
        let none = Features {
            tsc_deadline: false,
            ..DL
        };
        assert!(!deadline_timer_usable(&intel(0x9e, 0, 0x100), &none));
        // AMD never matches.
        let amd = CpuId {
            vendor: Vendor::Amd,
            ..intel(0x5e, 3, 0)
        };
        assert!(deadline_erratum(&amd).is_none());
        assert_eq!(DEADLINE_ERRATA.len(), 19);
        assert_eq!(
            quirks_for(&intel(0x5e, 3, 0), &DL, 0x14),
            Quirks::TSC_DEADLINE_ERRATUM
        );
    }

    #[test]
    fn modern_and_init_delay() {
        let p5 = CpuId {
            family: 5,
            ..intel(4, 3, 0)
        };
        assert!(!modern_apic(&p5, 0x11));
        assert!(modern_apic(&intel(0x5e, 0, 0), 0x15));
        let k8 = CpuId {
            vendor: Vendor::Amd,
            family: 0xf,
            ..p5
        };
        assert!(modern_apic(&k8, 0x10));
        assert_eq!(init_udelay_us(&p5), 10_000);
        assert_eq!(init_udelay_us(&intel(1, 0, 0)), 0);
        assert_eq!(init_udelay_us(&k8), 0);
        let hy = CpuId {
            vendor: Vendor::Hygon,
            family: 0x18,
            ..p5
        };
        assert_eq!(init_udelay_us(&hy), 0);
        assert!(modern_apic(&hy, 0));
        assert_eq!(
            quirks_for(&p5, &Features::default(), 0x11),
            Quirks::LEGACY_APIC | Quirks::INIT_DELAY_10MS
        );
    }
}
