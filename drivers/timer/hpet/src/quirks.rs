//! What Linux knows about HPET blocks beyond the spec, as data.
//!
//! There is no PCI table: the HPET is found through ACPI (`hpet_address`
//! from the HPET table in `acpi/boot.c`) or forced by the chipset quirks
//! in `arch/x86/kernel/quirks.c` (`force_hpet_address`); both are the
//! caller's. What remains is policy, `hpet_enable()`'s decision rules and
//! the well-known identities.

/// `hpet=` command line policy (`hpet_setup()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Policy {
    /// `hpet=disable` (`boot_hpet_disable`): never use the block.
    pub disable: bool,
    /// `hpet=force` (`hpet_force_user`): use it even where
    /// [`pc10_damaged`] would refuse.
    pub force: bool,
    /// `hpet_msi_disable`: do not use FSB delivery even when offered.
    pub msi_disable: bool,
}

/// `hpet_is_pc10_damaged()`: Intel CPUs whose package C-state limit
/// allows PC10 stop the HPET in PC10, so Linux refuses to use it unless
/// forced. Inputs are what the caller read: `CPUID(5).ECX` and the MWAIT
/// sub-state word from `CPUID(5).EDX`, the low nibble of
/// `MSR_PKG_CST_CONFIG_CONTROL`, whether the CPU is Intel and has MWAIT.
#[must_use]
pub const fn pc10_damaged(
    intel_with_mwait: bool,
    cpuid5_ecx: u32,
    mwait_substates: u32,
    pkg_cst_limit: u8,
    policy: Policy,
) -> bool {
    /// `CPUID5_ECX_EXTENSIONS_SUPPORTED`.
    const EXTENSIONS_SUPPORTED: u32 = 0x1;
    /// `CPUID5_ECX_INTERRUPT_BREAK`.
    const INTERRUPT_BREAK: u32 = 0x2;
    if !intel_with_mwait {
        return false;
    }
    let pc10_supported = cpuid5_ecx & EXTENSIONS_SUPPORTED != 0
        && cpuid5_ecx & INTERRUPT_BREAK != 0
        && mwait_substates & (0xf << 28) != 0;
    if !pc10_supported {
        return false;
    }
    // "Check whether PC10 is enabled in PKG C-state limit"
    if (pkg_cst_limit & 0xf) < 8 {
        return false;
    }
    // `hpet_force_user`: "HPET force enabled via command line, but
    // dysfunctional in PC10."
    !policy.force
}

/// `hpet_enable()`'s `CONFIG_HPET_EMULATE_RTC` rule: legacy routing needs
/// at least two channels, the tick timer and the RTC emulation channel.
#[must_use]
pub const fn legacy_needs_two_timers(timers: u8, emulate_rtc: bool) -> bool {
    emulate_rtc && timers < 2
}

/// PCI vendor id in `HPET_ID` of QEMU's model and of Intel chipsets.
pub const VENDOR_INTEL: u16 = 0x8086;
/// `HPET_ID` of QEMU `hw/timer/hpet.c`: revision 1, 3 timers, 64-bit
/// counter, legacy routing, vendor Intel.
pub const QEMU_ID: u32 = 0x8086_a201;
/// Counter period of QEMU's model: 10 ns (100 MHz).
pub const QEMU_PERIOD_FS: u32 = 10_000_000;
/// Counter period of the ICH-family HPET: 14.318 MHz.
pub const ICH_PERIOD_FS: u32 = 69_841_279;

/// How many `HPET_CFG` reads `hpet_cfg_working()` allows the AMD SB700
/// SMM emulation to answer all ones before giving up.
pub const CFG_WORKING_READS: u32 = 1000;
/// How many TSC cycles `hpet_counting()` waits for the counter to move
/// ("4 GHz == 50us, 1 GHz == 200us").
pub const COUNTING_TSC_CYCLES: u64 = 200_000;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pc10_rule() {
        let p = Policy::default();
        assert!(!pc10_damaged(false, 3, 0xf << 28, 8, p));
        assert!(!pc10_damaged(true, 1, 0xf << 28, 8, p));
        assert!(!pc10_damaged(true, 3, 0, 8, p));
        assert!(!pc10_damaged(true, 3, 0xf << 28, 7, p));
        assert!(pc10_damaged(true, 3, 0xf << 28, 8, p));
        assert!(!pc10_damaged(
            true,
            3,
            0xf << 28,
            8,
            Policy { force: true, ..p }
        ));
        assert!(legacy_needs_two_timers(1, true));
        assert!(!legacy_needs_two_timers(1, false));
        assert!(!legacy_needs_two_timers(3, true));
    }
}
