//! ASPM and L1 PM Substates on one link (`pcie/aspm.c`): what both ends
//! support and have enabled (`pcie_aspm_cap_init()`, `aspm_l1ss_init()`),
//! the L1.2 timing (`aspm_calc_l12_info()`), and the enable/disable
//! sequence (`pcie_config_aspm_link()`, `pcie_config_aspm_l1ss()`). The
//! arithmetic is [`crate::wire::aspm`]; this module does the register
//! order the spec requires: L1 enabled upstream first and disabled
//! downstream first, substates cleared child-first and set parent-first,
//! L1.2 off while its timing is written.
//!
//! A link is the downstream port (`up`) and function 0 below it (`down`);
//! Linux programs every function of a multi-function device alike, which
//! a caller does by calling [`configure`] once per function.

use hw::PciConfig;

use crate::device::Device;
use crate::error::{Error, Unsupported};
use crate::quirks::Quirks;
use crate::regs::{
    PCI_EXP_LNKCAP, PCI_EXP_LNKCAP_ASPM_L0S, PCI_EXP_LNKCAP_ASPM_L1, PCI_EXP_LNKCTL,
    PCI_EXP_LNKCTL_ASPMC, PCI_L1SS_CAP, PCI_L1SS_CTL1, PCI_L1SS_CTL1_CM_RESTORE_TIME,
    PCI_L1SS_CTL1_L1_2_MASK, PCI_L1SS_CTL1_L1SS_MASK, PCI_L1SS_CTL1_LTR_L12_TH_SCALE,
    PCI_L1SS_CTL1_LTR_L12_TH_VALUE, PCI_L1SS_CTL2, PCI_L1SS_CTL2_T_PWR_ON_SCALE,
    PCI_L1SS_CTL2_T_PWR_ON_VALUE,
};
use crate::wire::aspm::{
    LinkState, calc_l12_info, effective_state, enabled, l1ss_ctl1_bits, lnkctl_bits, supported,
};

/// What the two ends of a link can do and are doing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LinkAspm {
    /// `aspm_support` (both ends; L1.2 only with an LTR path).
    pub capable: LinkState,
    /// `aspm_enabled` now.
    pub enabled: LinkState,
}

/// `PCI_EXP_LNKCAP` as `pcie_aspm_cap_init()` sees it: the ASPM support bits
/// a quirk removed (`pcie_aspm_remove_cap()`: [`Quirks::ASPM_NO_L0S`],
/// [`Quirks::ASPM_NO_L1`]) cleared.
fn lnkcap<C: PciConfig>(d: &Device<C>, e: crate::caps::PcieCap) -> u32 {
    let mut cap = e.read32(d.config(), PCI_EXP_LNKCAP);
    if d.quirks().contains(Quirks::ASPM_NO_L0S) {
        cap &= !PCI_EXP_LNKCAP_ASPM_L0S;
    }
    if d.quirks().contains(Quirks::ASPM_NO_L1) {
        cap &= !PCI_EXP_LNKCAP_ASPM_L1;
    }
    cap
}

fn l1ss_cap<C: PciConfig>(d: &Device<C>) -> Option<u32> {
    let c = d.ext_at(|c| c.l1ss, Unsupported::L1ss).ok()?;
    Some(c.read32(d.config(), PCI_L1SS_CAP))
}
fn l1ss_ctl1<C: PciConfig>(d: &Device<C>) -> u32 {
    d.ext_at(|c| c.l1ss, Unsupported::L1ss)
        .map_or(0, |c| c.read32(d.config(), PCI_L1SS_CTL1))
}

/// `pcie_aspm_cap_init()` for the link between `up` and `down`.
/// `ltr_path` is whether LTR is enabled from the root to `down`
/// (`child->ltr_path`), without which ASPM L1.2 is not offered.
pub fn read<U: PciConfig, D: PciConfig>(
    up: &Device<U>,
    down: &Device<D>,
    ltr_path: bool,
) -> Result<LinkAspm, Error> {
    let pe = up.exp_cap()?;
    let ce = down.exp_cap()?;
    let capable = supported(
        lnkcap(up, pe),
        lnkcap(down, ce),
        l1ss_cap(up),
        l1ss_cap(down),
        ltr_path,
    );
    let en = enabled(
        pe.read16(up.config(), PCI_EXP_LNKCTL),
        ce.read16(down.config(), PCI_EXP_LNKCTL),
        l1ss_ctl1(up),
        l1ss_ctl1(down),
    );
    Ok(LinkAspm {
        capable,
        enabled: en,
    })
}

/// `aspm_calc_l12_info()`'s register writes: L1.2 off in both ports,
/// `T_POWER_ON` in both, `Common_Mode_Restore_Time` upstream, the LTR
/// L1.2 threshold in both, L1.2 enables restored.
fn program_l12_timing<U: PciConfig, D: PciConfig>(
    up: &Device<U>,
    down: &Device<D>,
) -> Result<(), Error> {
    let pc = up.ext_at(|c| c.l1ss, Unsupported::L1ss)?;
    let cc = down.ext_at(|c| c.l1ss, Unsupported::L1ss)?;
    let (u, d) = (up.config(), down.config());
    let info = calc_l12_info(pc.read32(u, PCI_L1SS_CAP), cc.read32(d, PCI_L1SS_CAP));
    let pctl1 = pc.read32(u, PCI_L1SS_CTL1);
    let cctl1 = cc.read32(d, PCI_L1SS_CTL1);
    let p_en = pctl1 & PCI_L1SS_CTL1_L1_2_MASK;
    let c_en = cctl1 & PCI_L1SS_CTL1_L1_2_MASK;
    if p_en != 0 || c_en != 0 {
        cc.clear_and_set32(d, PCI_L1SS_CTL1, PCI_L1SS_CTL1_L1_2_MASK, 0);
        pc.clear_and_set32(u, PCI_L1SS_CTL1, PCI_L1SS_CTL1_L1_2_MASK, 0);
    }
    let pwr = PCI_L1SS_CTL2_T_PWR_ON_VALUE | PCI_L1SS_CTL2_T_PWR_ON_SCALE;
    pc.clear_and_set32(u, PCI_L1SS_CTL2, pwr, info.ctl2);
    cc.clear_and_set32(d, PCI_L1SS_CTL2, pwr, info.ctl2);
    pc.clear_and_set32(
        u,
        PCI_L1SS_CTL1,
        PCI_L1SS_CTL1_CM_RESTORE_TIME,
        info.ctl1 & PCI_L1SS_CTL1_CM_RESTORE_TIME,
    );
    let th = PCI_L1SS_CTL1_LTR_L12_TH_VALUE | PCI_L1SS_CTL1_LTR_L12_TH_SCALE;
    pc.clear_and_set32(u, PCI_L1SS_CTL1, th, info.ctl1 & th);
    cc.clear_and_set32(d, PCI_L1SS_CTL1, th, info.ctl1 & th);
    if p_en != 0 || c_en != 0 {
        pc.clear_and_set32(u, PCI_L1SS_CTL1, 0, p_en);
        cc.clear_and_set32(d, PCI_L1SS_CTL1, 0, c_en);
    }
    Ok(())
}

/// `pcie_config_aspm_link()`: enable exactly `requested` (filtered by
/// [`effective_state`] against what the link supports; both ends taken to
/// be in D0) and return what was programmed.
pub fn configure<U: PciConfig, D: PciConfig>(
    up: &Device<U>,
    down: &Device<D>,
    requested: LinkState,
    ltr_path: bool,
) -> Result<LinkState, Error> {
    let now = read(up, down, ltr_path)?;
    let state = effective_state(requested, now.capable, LinkState::NONE, now.enabled, true);
    let pe = up.exp_cap()?;
    let ce = down.exp_cap()?;
    // Substates first (pcie_config_aspm_l1ss()).
    if now.capable.intersects(LinkState::L1SS) {
        if state.intersects(LinkState::L1_2_MASK) {
            program_l12_timing(up, down)?;
        }
        let pc = up.ext_at(|c| c.l1ss, Unsupported::L1ss)?;
        let cc = down.ext_at(|c| c.l1ss, Unsupported::L1ss)?;
        let val = l1ss_ctl1_bits(state);
        cc.clear_and_set32(down.config(), PCI_L1SS_CTL1, PCI_L1SS_CTL1_L1SS_MASK, 0);
        pc.clear_and_set32(up.config(), PCI_L1SS_CTL1, PCI_L1SS_CTL1_L1SS_MASK, 0);
        pc.clear_and_set32(up.config(), PCI_L1SS_CTL1, PCI_L1SS_CTL1_L1SS_MASK, val);
        cc.clear_and_set32(down.config(), PCI_L1SS_CTL1, PCI_L1SS_CTL1_L1SS_MASK, val);
    }
    let (upstream, dwstream) = lnkctl_bits(state);
    let l1 = state.contains(LinkState::L1);
    if l1 {
        pe.clear_and_set16(up.config(), PCI_EXP_LNKCTL, PCI_EXP_LNKCTL_ASPMC, upstream);
    }
    ce.clear_and_set16(
        down.config(),
        PCI_EXP_LNKCTL,
        PCI_EXP_LNKCTL_ASPMC,
        dwstream,
    );
    if !l1 {
        pe.clear_and_set16(up.config(), PCI_EXP_LNKCTL, PCI_EXP_LNKCTL_ASPMC, upstream);
    }
    Ok(state)
}
