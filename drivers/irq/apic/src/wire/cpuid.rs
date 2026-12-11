//! What the APIC driver needs from CPUID, decoded from the raw registers
//! the caller reads (a `forbid(unsafe)` crate cannot execute `cpuid`):
//! the vendor, the display family/model/stepping (`x86_family()`,
//! `x86_model()`, `x86_stepping()` in `arch/x86/lib/cpu.c`), and the
//! feature bits `X86_FEATURE_APIC`, `X2APIC`, `TSC_DEADLINE_TIMER`,
//! `HYPERVISOR` and `ARAT`.

/// CPU vendor (leaf 0).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Vendor {
    /// "GenuineIntel".
    Intel,
    /// "AuthenticAMD".
    Amd,
    /// "HygonGenuine".
    Hygon,
    /// Anything else.
    Other,
}

impl Vendor {
    /// From leaf 0's `EBX`, `EDX`, `ECX` (the 12-byte string in that order).
    #[must_use]
    pub const fn from_cpuid(ebx: u32, edx: u32, ecx: u32) -> Self {
        match (ebx, edx, ecx) {
            // "Genu" "ineI" "ntel"
            (0x756e_6547, 0x4965_6e69, 0x6c65_746e) => Self::Intel,
            // "Auth" "enti" "cAMD"
            (0x6874_7541, 0x6974_6e65, 0x444d_4163) => Self::Amd,
            // "Hygo" "nGen" "uine"
            (0x6f67_7948, 0x6e65_476e, 0x656e_6975) => Self::Hygon,
            _ => Self::Other,
        }
    }
}

/// The identity Linux's quirk decisions are keyed on.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct CpuId {
    /// Vendor.
    pub vendor: Vendor,
    /// Display family (`x86_family`).
    pub family: u8,
    /// Display model (`x86_model`).
    pub model: u8,
    /// Stepping.
    pub stepping: u8,
    /// Microcode revision (`boot_cpu_data.microcode`, from
    /// `MSR_IA32_UCODE_REV` on Intel).
    pub microcode: u32,
}

impl CpuId {
    /// Decode leaf 1 `EAX` (the signature) for `vendor`.
    #[must_use]
    pub const fn from_signature(vendor: Vendor, sig: u32, microcode: u32) -> Self {
        let mut family = (sig >> 8) & 0xf;
        if family == 0xf {
            family += (sig >> 20) & 0xff;
        }
        let mut model = (sig >> 4) & 0xf;
        if family >= 0x6 {
            model += ((sig >> 16) & 0xf) << 4;
        }
        Self {
            vendor,
            family: family as u8,
            model: model as u8,
            stepping: (sig & 0xf) as u8,
            microcode,
        }
    }
}

/// The CPUID feature bits the driver uses.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Features {
    /// `X86_FEATURE_APIC` (leaf 1 `EDX[9]`): a local APIC is present and
    /// enabled in `MSR_IA32_APICBASE`.
    pub apic: bool,
    /// `X86_FEATURE_X2APIC` (leaf 1 `ECX[21]`).
    pub x2apic: bool,
    /// `X86_FEATURE_TSC_DEADLINE_TIMER` (leaf 1 `ECX[24]`).
    pub tsc_deadline: bool,
    /// `X86_FEATURE_HYPERVISOR` (leaf 1 `ECX[31]`).
    pub hypervisor: bool,
    /// `X86_FEATURE_ARAT` (leaf 6 `EAX[2]`): the timer keeps running in
    /// deep C-states.
    pub arat: bool,
}

impl Features {
    /// Decode leaf 1 `ECX`/`EDX` and leaf 6 `EAX`.
    #[must_use]
    pub const fn from_cpuid(leaf1_ecx: u32, leaf1_edx: u32, leaf6_eax: u32) -> Self {
        Self {
            apic: leaf1_edx & (1 << 9) != 0,
            x2apic: leaf1_ecx & (1 << 21) != 0,
            tsc_deadline: leaf1_ecx & (1 << 24) != 0,
            hypervisor: leaf1_ecx & (1 << 31) != 0,
            arat: leaf6_eax & (1 << 2) != 0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decodes_known_signatures() {
        // Skylake-S 0x506e3: family 6, model 0x5e, stepping 3.
        let c = CpuId::from_signature(Vendor::Intel, 0x0005_06e3, 0xb2);
        assert_eq!((c.family, c.model, c.stepping), (6, 0x5e, 3));
        // AMD Zen 2 0x830f10: family 0x17, model 0x31.
        let c = CpuId::from_signature(Vendor::Amd, 0x0083_0f10, 0);
        assert_eq!((c.family, c.model, c.stepping), (0x17, 0x31, 0));
        // QEMU's qemu64: 0x663 → family 6 model 6.
        let c = CpuId::from_signature(Vendor::Amd, 0x663, 0);
        assert_eq!((c.family, c.model), (6, 6));
        // Pentium (family 5): the extended model is not added.
        let c = CpuId::from_signature(Vendor::Intel, 0x0001_0543, 0);
        assert_eq!((c.family, c.model), (5, 4));
        assert_eq!(
            Vendor::from_cpuid(0x756e_6547, 0x4965_6e69, 0x6c65_746e),
            Vendor::Intel
        );
        assert_eq!(
            Vendor::from_cpuid(0x6874_7541, 0x6974_6e65, 0x444d_4163),
            Vendor::Amd
        );
        assert_eq!(Vendor::from_cpuid(0, 0, 0), Vendor::Other);
        let f = Features::from_cpuid(1 << 21 | 1 << 24 | 1 << 31, 1 << 9, 4);
        assert!(f.apic && f.x2apic && f.tsc_deadline && f.hypervisor && f.arat);
        assert_eq!(Features::from_cpuid(0, 0, 0), Features::default());
    }
}
