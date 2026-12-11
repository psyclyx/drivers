//! Power management capability decode and the D-state transition rules
//! (`pci.c`: `pci_pm_init()`, `pci_set_low_power_state()`,
//! `pci_pme_capable()`, `pci_power_up()`).

use crate::regs::{Pmc, Pmcsr};

/// `pci_power_t`: the D-states, with Linux's `PCI_D3cold` as a fourth
/// value the register cannot express and `PCI_UNKNOWN`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum PowerState {
    /// `PCI_D0`.
    D0,
    /// `PCI_D1`.
    D1,
    /// `PCI_D2`.
    D2,
    /// `PCI_D3hot`.
    D3hot,
    /// `PCI_D3cold`: main power removed; configuration space unreadable.
    D3cold,
    /// `PCI_UNKNOWN`.
    Unknown,
}

impl PowerState {
    /// From `PCI_PM_CTRL_STATE_MASK`.
    #[must_use]
    pub const fn from_pmcsr(pmcsr: u16) -> Self {
        match pmcsr & 3 {
            0 => PowerState::D0,
            1 => PowerState::D1,
            2 => PowerState::D2,
            _ => PowerState::D3hot,
        }
    }
    /// The 2-bit encoding for D0..D3hot (D3cold and unknown map to D3hot,
    /// which is the only register-expressible deep state).
    #[must_use]
    pub const fn code(self) -> u16 {
        match self {
            PowerState::D0 => 0,
            PowerState::D1 => 1,
            PowerState::D2 => 2,
            PowerState::D3hot | PowerState::D3cold | PowerState::Unknown => 3,
        }
    }
    /// `pci_power_name()`.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            PowerState::D0 => "D0",
            PowerState::D1 => "D1",
            PowerState::D2 => "D2",
            PowerState::D3hot => "D3hot",
            PowerState::D3cold => "D3cold",
            PowerState::Unknown => "unknown",
        }
    }
}

impl core::fmt::Display for PowerState {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(self.name())
    }
}

/// `PCI_PM_PMC` decoded (`pci_pm_init()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PmInfo {
    /// `PCI_PM_CAP_VER_MASK`; Linux refuses versions above 3.
    pub version: u8,
    /// `PCI_PM_CAP_D1`.
    pub d1_support: bool,
    /// `PCI_PM_CAP_D2`.
    pub d2_support: bool,
    /// `PCI_PM_CAP_PME_MASK >> PCI_PM_CAP_PME_SHIFT`: one bit per state
    /// D0, D1, D2, D3hot, D3cold (`dev->pme_support`).
    pub pme_support: u8,
    /// `PCI_PM_CAP_DSI`.
    pub dsi: bool,
    /// `PCI_PM_CAP_PME_CLOCK`.
    pub pme_clock: bool,
}

impl PmInfo {
    /// Decode `PCI_PM_PMC`.
    #[must_use]
    pub fn decode(pmc: u16) -> Self {
        let p = Pmc(pmc);
        Self {
            version: p.get(Pmc::VERSION) as u8,
            d1_support: p.is_set(Pmc::D1),
            d2_support: p.is_set(Pmc::D2),
            pme_support: p.get(Pmc::PME_SUPPORT) as u8,
            dsi: p.is_set(Pmc::DSI),
            pme_clock: p.is_set(Pmc::PME_CLOCK),
        }
    }
    /// `pci_pm_init()`: "unsupported PM cap regs version".
    #[must_use]
    pub const fn is_supported(&self) -> bool {
        self.version <= 3
    }
    /// `pci_pme_capable()`: can the function signal PME# from `state`?
    #[must_use]
    pub const fn pme_capable(&self, state: PowerState) -> bool {
        let bit = match state {
            PowerState::D0 => 0,
            PowerState::D1 => 1,
            PowerState::D2 => 2,
            PowerState::D3hot => 3,
            PowerState::D3cold => 4,
            PowerState::Unknown => return false,
        };
        self.pme_support & (1 << bit) != 0
    }
    /// Does the function support `state` as a target of
    /// `pci_set_low_power_state()`?
    #[must_use]
    pub const fn supports(&self, state: PowerState) -> bool {
        match state {
            PowerState::D0 | PowerState::D3hot => true,
            PowerState::D1 => self.d1_support,
            PowerState::D2 => self.d2_support,
            PowerState::D3cold | PowerState::Unknown => false,
        }
    }
}

/// Why a power transition is refused before touching the device.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TransitionError {
    /// `pci_set_low_power_state()`: "Invalid power transition": from a
    /// low-power state one may only go deeper (D1 → D3hot yes, D3hot → D1
    /// no; D0 is reached through `power_up`).
    Invalid,
    /// The target state is not supported by the capability (`-EIO`).
    Unsupported,
}

/// `pci_set_low_power_state()`'s validation of a transition from
/// `current` to `target` (which must be D1, D2 or D3hot). `Ok(false)` means
/// "already there, nothing to do".
pub const fn validate_low_power(
    info: &PmInfo,
    current: PowerState,
    target: PowerState,
) -> Result<bool, TransitionError> {
    if matches!(
        target,
        PowerState::D0 | PowerState::D3cold | PowerState::Unknown
    ) {
        return Err(TransitionError::Invalid);
    }
    // `dev->current_state <= PCI_D3cold && dev->current_state > state`
    if !matches!(current, PowerState::Unknown) && (current as u8) > (target as u8) {
        return Err(TransitionError::Invalid);
    }
    if !info.supports(target) {
        return Err(TransitionError::Unsupported);
    }
    Ok(!matches!((current, target), (a, b) if a as u8 == b as u8))
}

/// `pci_power_up()`'s `need_restore`: a transition from D3hot without
/// `PCI_PM_CTRL_NO_SOFT_RESET` may have reset the function to "D0
/// Uninitialized", so its BARs need restoring.
#[inline]
#[must_use]
pub fn need_restore_after_power_up(pmcsr: u16, previous: PowerState) -> bool {
    let p = Pmcsr(pmcsr);
    let state = PowerState::from_pmcsr(pmcsr);
    (matches!(state, PowerState::D3hot) || previous as u8 >= PowerState::D3hot as u8)
        && !p.is_set(Pmcsr::NO_SOFT_RESET)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decode_pmc() {
        // Typical PCIe endpoint: version 3, PME from D0/D3hot/D3cold.
        let i = PmInfo::decode(0xc803);
        assert_eq!(i.version, 3);
        assert!(i.is_supported());
        assert!(!i.d1_support && !i.d2_support);
        assert_eq!(i.pme_support, 0b11001);
        assert!(i.pme_capable(PowerState::D0));
        assert!(!i.pme_capable(PowerState::D1));
        assert!(i.pme_capable(PowerState::D3cold));
        assert!(!i.pme_capable(PowerState::Unknown));
        assert!(!PmInfo::decode(0x0004).is_supported());
        assert_eq!(PowerState::from_pmcsr(0x0003), PowerState::D3hot);
        assert_eq!(PowerState::D3cold.code(), 3);
        assert_eq!(std::format!("{}", PowerState::D3hot), "D3hot");
    }

    #[test]
    fn transitions() {
        let i = PmInfo::decode(0x0a03); // D1 + D2 supported (0x0200 | 0x0800? no: D1=0x0200, D2=0x0400)
        let i2 = PmInfo {
            d2_support: true,
            ..i
        };
        assert_eq!(
            validate_low_power(&i2, PowerState::D0, PowerState::D3hot),
            Ok(true)
        );
        assert_eq!(
            validate_low_power(&i2, PowerState::D1, PowerState::D3hot),
            Ok(true)
        );
        assert_eq!(
            validate_low_power(&i2, PowerState::D3hot, PowerState::D1),
            Err(TransitionError::Invalid)
        );
        assert_eq!(
            validate_low_power(&i2, PowerState::D3hot, PowerState::D3hot),
            Ok(false)
        );
        assert_eq!(
            validate_low_power(&i2, PowerState::Unknown, PowerState::D1),
            Ok(true)
        );
        let no_d1 = PmInfo::decode(0x0003);
        assert_eq!(
            validate_low_power(&no_d1, PowerState::D0, PowerState::D1),
            Err(TransitionError::Unsupported)
        );
        assert_eq!(
            validate_low_power(&no_d1, PowerState::D0, PowerState::D0),
            Err(TransitionError::Invalid)
        );
        assert!(need_restore_after_power_up(0x0003, PowerState::Unknown));
        assert!(!need_restore_after_power_up(0x000b, PowerState::D3hot));
        assert!(!need_restore_after_power_up(0x0000, PowerState::D0));
        assert!(need_restore_after_power_up(0x0000, PowerState::D3cold));
    }
}
