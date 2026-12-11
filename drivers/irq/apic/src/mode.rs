//! The APIC's global state in `MSR_IA32_APICBASE`: disabled, xAPIC or
//! x2APIC, and the transitions Linux makes between them.
//!
//! | Here | Linux (`apic.c`) |
//! |------|-------|
//! | [`check_x2apic`] | `check_x2apic` + `x2apic_hw_locked` |
//! | [`enable_x2apic`] | `__x2apic_enable` |
//! | [`disable_x2apic`] | `x2apic_disable` → `__x2apic_disable` |
//! | [`enable_xapic`] | `apic_force_enable` (32-bit: firmware left the APIC off) |
//!
//! The SDM's state machine (11.12.5): disabled → xAPIC → x2APIC are legal;
//! x2APIC → xAPIC is not and must pass through disabled, which is what
//! `__x2apic_disable`'s two writes do.

use crate::error::{Result, Unsupported};
use crate::msr::Msr;
use crate::regs::{
    ARCH_CAP_XAPIC_DISABLE, ApicBase, LEGACY_XAPIC_DISABLED, MSR_IA32_APICBASE,
    MSR_IA32_ARCH_CAPABILITIES, MSR_IA32_XAPIC_DISABLE_STATUS,
};
use crate::wire::cpuid::Features;

/// What `MSR_IA32_APICBASE.{EN, EXTD}` say.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// `EN` clear.
    Disabled,
    /// `EN` set, `EXTD` clear: the MMIO page at [`base_address`].
    XApic,
    /// `EN` and `EXTD` set: MSRs.
    X2Apic,
    /// `EXTD` without `EN`: an invalid state.
    Invalid,
}

impl Mode {
    /// Decode.
    #[must_use]
    pub const fn of(base: ApicBase) -> Self {
        match (
            base.is_set(ApicBase::ENABLE),
            base.is_set(ApicBase::X2APIC_ENABLE),
        ) {
            (false, false) => Self::Disabled,
            (true, false) => Self::XApic,
            (true, true) => Self::X2Apic,
            (false, true) => Self::Invalid,
        }
    }
}

/// `x2apic_state` after `check_x2apic`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum X2ApicState {
    /// `X2APIC_OFF`: supported, not on.
    Off,
    /// `X2APIC_DISABLED`: the CPU has none.
    Disabled,
    /// `X2APIC_ON`: firmware turned it on ("enabled by BIOS, switching to
    /// x2apic ops").
    On,
    /// `X2APIC_ON_LOCKED`: on, and firmware locked it on.
    OnLocked,
}

/// Read `MSR_IA32_APICBASE`.
#[must_use]
pub fn read_base(msr: &impl Msr) -> ApicBase {
    ApicBase(msr.rdmsr(MSR_IA32_APICBASE))
}

/// The xAPIC page's physical address (`MSR_IA32_APICBASE_BASE`).
#[must_use]
pub fn base_address(msr: &impl Msr) -> u64 {
    read_base(msr).get(ApicBase::BASE) << 12
}

/// The current mode.
#[must_use]
pub fn mode(msr: &impl Msr) -> Mode {
    Mode::of(read_base(msr))
}

/// `x2apic_hw_locked`: `MSR_IA32_ARCH_CAPABILITIES.XAPIC_DISABLE` and
/// then `IA32_XAPIC_DISABLE_STATUS.LEGACY_XAPIC_DISABLED`.
/// `has_arch_capabilities` is `X86_FEATURE_ARCH_CAPABILITIES` (CPUID
/// leaf 7 `EDX[29]`; `x86_read_arch_cap_msr` reads 0 without it).
#[must_use]
pub fn x2apic_hw_locked(msr: &impl Msr, has_arch_capabilities: bool) -> bool {
    if !has_arch_capabilities {
        return false;
    }
    if msr.rdmsr(MSR_IA32_ARCH_CAPABILITIES) & ARCH_CAP_XAPIC_DISABLE == 0 {
        return false;
    }
    msr.rdmsr(MSR_IA32_XAPIC_DISABLE_STATUS) & LEGACY_XAPIC_DISABLED != 0
}

/// `check_x2apic`.
#[must_use]
pub fn check_x2apic(
    msr: &impl Msr,
    features: &Features,
    has_arch_capabilities: bool,
) -> X2ApicState {
    if mode(msr) == Mode::X2Apic {
        if x2apic_hw_locked(msr, has_arch_capabilities) {
            X2ApicState::OnLocked
        } else {
            X2ApicState::On
        }
    } else if !features.x2apic {
        X2ApicState::Disabled
    } else {
        X2ApicState::Off
    }
}

/// `__x2apic_enable`: set `EXTD` unless already set. Returns whether it
/// changed anything. The APIC must be enabled (xAPIC mode) first.
pub fn enable_x2apic(msr: &impl Msr, features: &Features) -> Result<bool> {
    if !features.x2apic {
        return Err(Unsupported::NoX2Apic.into());
    }
    let v = read_base(msr);
    match Mode::of(v) {
        Mode::X2Apic => Ok(false),
        Mode::XApic => {
            msr.wrmsr(MSR_IA32_APICBASE, v.with(ApicBase::X2APIC_ENABLE, 1).0);
            Ok(true)
        }
        Mode::Disabled | Mode::Invalid => Err(Unsupported::ApicDisabled.into()),
    }
}

/// `x2apic_disable` → `__x2apic_disable`: back to xAPIC mode through the
/// disabled state ("Disable xapic and x2apic first and then reenable
/// xapic mode"). Refused when the APIC ID does not fit eight bits
/// ("Cannot disable x2apic, id") or firmware locked x2APIC on. Returns
/// whether it changed anything.
pub fn disable_x2apic(msr: &impl Msr, apic_id: u32, locked: bool) -> Result<bool> {
    let v = read_base(msr);
    if !v.is_set(ApicBase::X2APIC_ENABLE) {
        return Ok(false);
    }
    if apic_id >= 255 {
        return Err(Unsupported::X2ApicIdTooLarge { id: apic_id }.into());
    }
    if locked {
        return Err(Unsupported::X2ApicLocked.into());
    }
    msr.wrmsr(
        MSR_IA32_APICBASE,
        v.without(ApicBase::X2APIC_ENABLE)
            .without(ApicBase::ENABLE)
            .0,
    );
    msr.wrmsr(MSR_IA32_APICBASE, v.without(ApicBase::X2APIC_ENABLE).0);
    Ok(true)
}

/// `apic_force_enable`: set `EN` (xAPIC mode) at the current base when
/// firmware left the APIC disabled. Returns whether it changed anything.
pub fn enable_xapic(msr: &impl Msr) -> bool {
    let v = read_base(msr);
    if v.is_set(ApicBase::ENABLE) {
        return false;
    }
    msr.wrmsr(MSR_IA32_APICBASE, v.with(ApicBase::ENABLE, 1).0);
    true
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::cell::RefCell;
    use std::vec::Vec;

    #[derive(Default)]
    struct Msrs {
        base: core::cell::Cell<u64>,
        arch: u64,
        status: u64,
        writes: RefCell<Vec<u64>>,
    }
    impl Msr for Msrs {
        fn rdmsr(&self, msr: u32) -> u64 {
            match msr {
                MSR_IA32_APICBASE => self.base.get(),
                MSR_IA32_ARCH_CAPABILITIES => self.arch,
                MSR_IA32_XAPIC_DISABLE_STATUS => self.status,
                _ => 0,
            }
        }
        fn wrmsr(&self, msr: u32, v: u64) {
            assert_eq!(msr, MSR_IA32_APICBASE);
            self.base.set(v);
            self.writes.borrow_mut().push(v);
        }
        fn wrmsr_fence(&self) {}
    }

    const X2: Features = Features {
        apic: true,
        x2apic: true,
        tsc_deadline: false,
        hypervisor: false,
        arat: false,
    };

    #[test]
    fn transitions_follow_linux() {
        let m = Msrs::default();
        m.base.set(0xfee0_0900); // BSP | EN
        assert_eq!(mode(&m), Mode::XApic);
        assert_eq!(base_address(&m), 0xfee0_0000);
        assert_eq!(check_x2apic(&m, &X2, true), X2ApicState::Off);
        assert_eq!(
            check_x2apic(&m, &Features::default(), true),
            X2ApicState::Disabled
        );
        assert_eq!(
            enable_x2apic(&m, &Features::default()),
            Err(Unsupported::NoX2Apic.into())
        );
        assert_eq!(enable_x2apic(&m, &X2), Ok(true));
        assert_eq!(m.base.get(), 0xfee0_0d00);
        assert_eq!(enable_x2apic(&m, &X2), Ok(false));
        assert_eq!(check_x2apic(&m, &X2, true), X2ApicState::On);
        assert_eq!(
            disable_x2apic(&m, 300, false),
            Err(Unsupported::X2ApicIdTooLarge { id: 300 }.into())
        );
        assert_eq!(
            disable_x2apic(&m, 0, true),
            Err(Unsupported::X2ApicLocked.into())
        );
        m.writes.borrow_mut().clear();
        assert_eq!(disable_x2apic(&m, 0, false), Ok(true));
        assert_eq!(*m.writes.borrow(), [0xfee0_0100, 0xfee0_0900]);
        assert_eq!(disable_x2apic(&m, 0, false), Ok(false));
        m.base.set(0xfee0_0100);
        assert_eq!(mode(&m), Mode::Disabled);
        assert_eq!(
            enable_x2apic(&m, &X2),
            Err(Unsupported::ApicDisabled.into())
        );
        assert!(enable_xapic(&m));
        assert!(!enable_xapic(&m));
        assert_eq!(Mode::of(ApicBase(1 << 10)), Mode::Invalid);
    }

    #[test]
    fn lock_detection() {
        let m = Msrs {
            arch: ARCH_CAP_XAPIC_DISABLE,
            status: LEGACY_XAPIC_DISABLED,
            ..Msrs::default()
        };
        m.base.set(0xfee0_0d00);
        assert!(x2apic_hw_locked(&m, true));
        assert!(!x2apic_hw_locked(&m, false));
        assert_eq!(check_x2apic(&m, &X2, true), X2ApicState::OnLocked);
        let m = Msrs {
            status: LEGACY_XAPIC_DISABLED,
            ..Msrs::default()
        };
        assert!(!x2apic_hw_locked(&m, true));
    }
}
