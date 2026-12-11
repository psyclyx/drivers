//! ASPM and L1 PM Substates arithmetic (`pcie/aspm.c`): exit-latency and
//! acceptable-latency decoding, `pcie_aspm_check_latency()` as a per-hop
//! function, `encode_l12_threshold()` and `calc_l12_pwron()`, the
//! `aspm_calc_l12_info()` register values, the link-state set
//! (`PCIE_LINK_STATE_*`), the policy table and the conversion of a link
//! state to `LNKCTL`/`L1SS_CTL1` bits.

use crate::regs::{
    L1ssCap, L1ssCtl1, L1ssCtl2, LnkCap, PCI_EXP_LNKCTL_ASPM_L0S, PCI_EXP_LNKCTL_ASPM_L1,
    PCI_L1SS_CAP_ASPM_L1_1, PCI_L1SS_CAP_ASPM_L1_2, PCI_L1SS_CAP_L1_PM_SS, PCI_L1SS_CAP_PCIPM_L1_1,
    PCI_L1SS_CAP_PCIPM_L1_2, PCI_L1SS_CTL1_ASPM_L1_1, PCI_L1SS_CTL1_ASPM_L1_2,
    PCI_L1SS_CTL1_PCIPM_L1_1, PCI_L1SS_CTL1_PCIPM_L1_2,
};

/// `NSEC_PER_USEC`.
pub const NSEC_PER_USEC: u32 = 1000;

pure_hw::flags! {
    /// `PCIE_LINK_STATE_*` (`include/linux/pci.h` and the two direction
    /// bits of `pcie/aspm.c`), bit-compatible with Linux.
    pub struct LinkState(u8) {
        /// Upstream-direction L0s (`PCIE_LINK_STATE_L0S_UP`).
        L0S_UP = 0, "PCIE_LINK_STATE_L0S_UP";
        /// Downstream-direction L0s (`PCIE_LINK_STATE_L0S_DW`).
        L0S_DW = 1, "PCIE_LINK_STATE_L0S_DW";
        /// `PCIE_LINK_STATE_L1`.
        L1 = 2, "PCIE_LINK_STATE_L1";
        /// `PCIE_LINK_STATE_L1_1`.
        L1_1 = 3, "PCIE_LINK_STATE_L1_1";
        /// `PCIE_LINK_STATE_L1_2`.
        L1_2 = 4, "PCIE_LINK_STATE_L1_2";
        /// `PCIE_LINK_STATE_L1_1_PCIPM`.
        L1_1_PCIPM = 5, "PCIE_LINK_STATE_L1_1_PCIPM";
        /// `PCIE_LINK_STATE_L1_2_PCIPM`.
        L1_2_PCIPM = 6, "PCIE_LINK_STATE_L1_2_PCIPM";
        /// `PCIE_LINK_STATE_CLKPM`.
        CLKPM = 7, "PCIE_LINK_STATE_CLKPM";
    }
}

impl LinkState {
    /// `PCIE_LINK_STATE_L0S`: both directions.
    pub const L0S: Self = Self(Self::L0S_UP.0 | Self::L0S_DW.0);
    /// `PCIE_LINK_STATE_L1SS`: every substate.
    pub const L1SS: Self =
        Self(Self::L1_1.0 | Self::L1_2.0 | Self::L1_1_PCIPM.0 | Self::L1_2_PCIPM.0);
    /// `PCIE_LINK_STATE_L1_2_MASK`.
    pub const L1_2_MASK: Self = Self(Self::L1_2.0 | Self::L1_2_PCIPM.0);
    /// `PCIE_LINK_STATE_L1_SS_PCIPM`.
    pub const L1_SS_PCIPM: Self = Self(Self::L1_1_PCIPM.0 | Self::L1_2_PCIPM.0);
    /// `PCIE_LINK_STATE_ASPM_ALL`: everything but clock PM.
    pub const ASPM_ALL: Self = Self(Self::L0S.0 | Self::L1.0 | Self::L1SS.0);
    /// `PCIE_LINK_STATE_ALL` (renamed: `flags!` already generates `ALL`, the
    /// table of named flags).
    pub const ALL_STATES: Self = Self(Self::ASPM_ALL.0 | Self::CLKPM.0);
    /// Intersection.
    #[inline]
    #[must_use]
    pub const fn and(self, other: Self) -> Self {
        Self(self.0 & other.0)
    }
}

/// `aspm_policy` (`POLICY_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Policy {
    /// `POLICY_DEFAULT`: keep what firmware enabled.
    #[default]
    Default,
    /// `POLICY_PERFORMANCE`: disable ASPM and clock PM.
    Performance,
    /// `POLICY_POWERSAVE`: enable L0s and L1.
    Powersave,
    /// `POLICY_POWER_SUPERSAVE`: enable everything.
    PowerSupersave,
}

impl Policy {
    /// `policy_str[]`.
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Policy::Default => "default",
            Policy::Performance => "performance",
            Policy::Powersave => "powersave",
            Policy::PowerSupersave => "powersupersave",
        }
    }
    /// `policy_to_aspm_state()`: the state to configure given the link's
    /// `aspm_default` (what firmware had enabled).
    #[must_use]
    pub const fn aspm_state(self, default: LinkState) -> LinkState {
        match self {
            Policy::Performance => LinkState::NONE,
            Policy::Powersave => LinkState(LinkState::L0S.0 | LinkState::L1.0),
            Policy::PowerSupersave => LinkState::ASPM_ALL,
            Policy::Default => default,
        }
    }
    /// `policy_to_clkpm_state()`.
    #[must_use]
    pub const fn clkpm_state(self, default: bool) -> bool {
        match self {
            Policy::Performance => false,
            Policy::Powersave | Policy::PowerSupersave => true,
            Policy::Default => default,
        }
    }
}

/// `calc_l0s_latency()`: a port's L0s exit latency in ns from `LNKCAP`
/// (`PCI_EXP_LNKCAP_L0SEL`; encoding 7 means "more than 4 µs", taken as 5).
#[must_use]
pub fn calc_l0s_latency(lnkcap: u32) -> u32 {
    let enc = LnkCap(lnkcap).get(LnkCap::L0SEL);
    if enc == 7 {
        5 * NSEC_PER_USEC
    } else {
        64 << enc
    }
}

/// `calc_l0s_acceptable()`: an endpoint's acceptable L0s latency in ns
/// from the 3-bit `PCI_EXP_DEVCAP_L0S` field (7 = no limit).
#[must_use]
pub const fn calc_l0s_acceptable(encoding: u32) -> u32 {
    if encoding == 7 {
        u32::MAX
    } else {
        64 << encoding
    }
}

/// `calc_l1_latency()`: L1 exit latency in ns (`PCI_EXP_LNKCAP_L1EL`;
/// 7 means "more than 64 µs", taken as 65).
#[must_use]
pub fn calc_l1_latency(lnkcap: u32) -> u32 {
    let enc = LnkCap(lnkcap).get(LnkCap::L1EL);
    if enc == 7 {
        65 * NSEC_PER_USEC
    } else {
        NSEC_PER_USEC << enc
    }
}

/// `calc_l1_acceptable()`: acceptable L1 latency in ns from the 3-bit
/// `PCI_EXP_DEVCAP_L1` field (7 = no limit).
#[must_use]
pub const fn calc_l1_acceptable(encoding: u32) -> u32 {
    if encoding == 7 {
        u32::MAX
    } else {
        NSEC_PER_USEC << encoding
    }
}

/// One link on the path from an endpoint to the root
/// (`pcie_aspm_check_latency()`'s loop body): the upstream component's
/// `LNKCAP` and the downstream function 0's `LNKCAP`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Hop {
    /// `PCI_EXP_LNKCAP` of the upstream component (`link->pdev`).
    pub lnkcap_up: u32,
    /// `PCI_EXP_LNKCAP` of the downstream function 0.
    pub lnkcap_dw: u32,
}

/// `pcie_aspm_check_latency()` for one hop: `capable` minus the states
/// whose exit latency exceeds the endpoint's acceptable latency. `hops_up`
/// is how many links lie between this one and the endpoint (0 for the
/// endpoint's own link); every switch on the way adds 1 µs to L1 exit.
#[must_use]
pub fn check_latency_hop(
    capable: LinkState,
    hop: Hop,
    acceptable_l0s: u32,
    acceptable_l1: u32,
    hops_up: u32,
) -> LinkState {
    let mut c = capable;
    let up_l0s = calc_l0s_latency(hop.lnkcap_up);
    let up_l1 = calc_l1_latency(hop.lnkcap_up);
    let dw_l0s = calc_l0s_latency(hop.lnkcap_dw);
    let dw_l1 = calc_l1_latency(hop.lnkcap_dw);
    if c.contains(LinkState::L0S_UP) && up_l0s > acceptable_l0s {
        c = c.without(LinkState::L0S_UP);
    }
    if c.contains(LinkState::L0S_DW) && dw_l0s > acceptable_l0s {
        c = c.without(LinkState::L0S_DW);
    }
    let latency = up_l1.max(dw_l1);
    let switch_latency = hops_up.saturating_mul(NSEC_PER_USEC);
    if c.contains(LinkState::L1) && latency.saturating_add(switch_latency) > acceptable_l1 {
        c = c.without(LinkState::L1);
    }
    c
}

/// `FIELD_MAX(PCI_L1SS_CTL1_LTR_L12_TH_VALUE)`.
pub const L12_TH_VALUE_MAX: u64 = 0x3ff;

/// `encode_l12_threshold()`: `(scale, value)` for an LTR_L1.2_THRESHOLD of
/// `threshold_us` microseconds. Scale `n` means value × `32^n` ns up to
/// scale 5; larger thresholds saturate at scale 5, value 0x3ff.
#[must_use]
pub const fn encode_l12_threshold(threshold_us: u32) -> (u8, u16) {
    let ns = threshold_us as u64 * NSEC_PER_USEC as u64;
    let mut scale = 0u8;
    while scale < 5 {
        let unit = 1u64 << (5 * scale);
        if ns <= unit * L12_TH_VALUE_MAX {
            // roundup(ns, unit) / unit
            return (scale, ns.div_ceil(unit) as u16);
        }
        scale += 1;
    }
    let unit = 1u64 << 25;
    if ns <= unit * L12_TH_VALUE_MAX {
        (5, ns.div_ceil(unit) as u16)
    } else {
        (5, L12_TH_VALUE_MAX as u16)
    }
}

/// The threshold in ns a `(scale, value)` pair denotes (`None` for the
/// reserved scales 6 and 7).
#[must_use]
pub const fn decode_l12_threshold(scale: u8, value: u16) -> Option<u64> {
    if scale > 5 {
        return None;
    }
    Some((value as u64 & L12_TH_VALUE_MAX) << (5 * scale))
}

/// `calc_l12_pwron()`: T_POWER_ON in µs from scale and value; `None` for
/// the reserved scale 3 (Linux logs "Invalid T_PwrOn scale" and uses 0).
#[must_use]
pub const fn calc_l12_pwron(scale: u8, value: u8) -> Option<u32> {
    match scale {
        0 => Some(value as u32 * 2),
        1 => Some(value as u32 * 10),
        2 => Some(value as u32 * 100),
        _ => None,
    }
}

/// `aspm_calc_l12_info()`'s results: the `L1SS_CTL1` timing fields and
/// the `L1SS_CTL2` T_POWER_ON for both ports.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct L12Info {
    /// `PCI_L1SS_CTL1` timing bits: `CM_RESTORE_TIME`, `LTR_L12_TH_VALUE`,
    /// `LTR_L12_TH_SCALE` (enable bits zero).
    pub ctl1: u32,
    /// `PCI_L1SS_CTL2`: `T_PWR_ON_SCALE` and `T_PWR_ON_VALUE`.
    pub ctl2: u32,
    /// The greater Common_Mode_Restore_Time, µs.
    pub t_common_mode: u32,
    /// The greater T_POWER_ON, µs.
    pub t_power_on: u32,
    /// `l1_2_threshold = 2 + 4 + t_common_mode + t_power_on`, µs.
    pub l1_2_threshold_us: u32,
}

/// `aspm_calc_l12_info()`'s arithmetic over the two `PCI_L1SS_CAP` words.
#[must_use]
pub fn calc_l12_info(parent_l1ss_cap: u32, child_l1ss_cap: u32) -> L12Info {
    let p = L1ssCap(parent_l1ss_cap);
    let c = L1ssCap(child_l1ss_cap);
    let t_common_mode = p
        .get(L1ssCap::CM_RESTORE_TIME)
        .max(c.get(L1ssCap::CM_RESTORE_TIME));
    let (s1, v1) = (
        p.get(L1ssCap::P_PWR_ON_SCALE),
        p.get(L1ssCap::P_PWR_ON_VALUE),
    );
    let (s2, v2) = (
        c.get(L1ssCap::P_PWR_ON_SCALE),
        c.get(L1ssCap::P_PWR_ON_VALUE),
    );
    let pw1 = calc_l12_pwron(s1 as u8, v1 as u8).unwrap_or(0);
    let pw2 = calc_l12_pwron(s2 as u8, v2 as u8).unwrap_or(0);
    let (scale, value, t_power_on) = if pw1 > pw2 {
        (s1, v1, pw1)
    } else {
        (s2, v2, pw2)
    };
    let ctl2 = L1ssCtl2(0)
        .with(L1ssCtl2::T_PWR_ON_SCALE, scale)
        .with(L1ssCtl2::T_PWR_ON_VALUE, value)
        .0;
    let l1_2_threshold_us = 2 + 4 + t_common_mode + t_power_on;
    let (th_scale, th_value) = encode_l12_threshold(l1_2_threshold_us);
    let ctl1 = L1ssCtl1(0)
        .with(L1ssCtl1::CM_RESTORE_TIME, t_common_mode)
        .with(L1ssCtl1::LTR_L12_TH_VALUE, u32::from(th_value))
        .with(L1ssCtl1::LTR_L12_TH_SCALE, u32::from(th_scale))
        .0;
    L12Info {
        ctl1,
        ctl2,
        t_common_mode,
        t_power_on,
        l1_2_threshold_us,
    }
}

/// The ASPM states both ends of a link support (`pcie_aspm_cap_init()` +
/// `aspm_l1ss_init()`): L0s and L1 need both `LNKCAP`s; the substates need
/// both `L1SS_CAP`s with `L1_PM_SS`; ASPM L1.2 also needs LTR on the whole
/// path to the root (`child->ltr_path`).
#[must_use]
pub fn supported(
    parent_lnkcap: u32,
    child_lnkcap: u32,
    parent_l1ss_cap: Option<u32>,
    child_l1ss_cap: Option<u32>,
    ltr_path: bool,
) -> LinkState {
    let p = LnkCap(parent_lnkcap);
    let c = LnkCap(child_lnkcap);
    let mut s = LinkState::NONE;
    if p.is_set(LnkCap::ASPM_L0S) && c.is_set(LnkCap::ASPM_L0S) {
        s |= LinkState::L0S;
    }
    if p.is_set(LnkCap::ASPM_L1) && c.is_set(LnkCap::ASPM_L1) {
        s |= LinkState::L1;
    }
    if let (Some(pc), Some(cc)) = (parent_l1ss_cap, child_l1ss_cap) {
        let pc = if pc & PCI_L1SS_CAP_L1_PM_SS != 0 {
            pc
        } else {
            0
        };
        let mut cc = if cc & PCI_L1SS_CAP_L1_PM_SS != 0 {
            cc
        } else {
            0
        };
        if !ltr_path {
            cc &= !PCI_L1SS_CAP_ASPM_L1_2;
        }
        let both = pc & cc;
        if both & PCI_L1SS_CAP_ASPM_L1_1 != 0 {
            s |= LinkState::L1_1;
        }
        if both & PCI_L1SS_CAP_ASPM_L1_2 != 0 {
            s |= LinkState::L1_2;
        }
        if both & PCI_L1SS_CAP_PCIPM_L1_1 != 0 {
            s |= LinkState::L1_1_PCIPM;
        }
        if both & PCI_L1SS_CAP_PCIPM_L1_2 != 0 {
            s |= LinkState::L1_2_PCIPM;
        }
    }
    s
}

/// What is enabled now (`pcie_aspm_cap_init()`'s `aspm_enabled`): L0s
/// upstream from the child's `LNKCTL`, downstream from the parent's; L1
/// and the substates when both sides have the bit.
#[must_use]
pub const fn enabled(
    parent_lnkctl: u16,
    child_lnkctl: u16,
    parent_l1ss_ctl1: u32,
    child_l1ss_ctl1: u32,
) -> LinkState {
    let mut e = 0u8;
    if child_lnkctl & PCI_EXP_LNKCTL_ASPM_L0S != 0 {
        e |= LinkState::L0S_UP.0;
    }
    if parent_lnkctl & PCI_EXP_LNKCTL_ASPM_L0S != 0 {
        e |= LinkState::L0S_DW.0;
    }
    if parent_lnkctl & child_lnkctl & PCI_EXP_LNKCTL_ASPM_L1 != 0 {
        e |= LinkState::L1.0;
    }
    let both = parent_l1ss_ctl1 & child_l1ss_ctl1;
    if both & PCI_L1SS_CTL1_ASPM_L1_1 != 0 {
        e |= LinkState::L1_1.0;
    }
    if both & PCI_L1SS_CTL1_ASPM_L1_2 != 0 {
        e |= LinkState::L1_2.0;
    }
    if both & PCI_L1SS_CTL1_PCIPM_L1_1 != 0 {
        e |= LinkState::L1_1_PCIPM.0;
    }
    if both & PCI_L1SS_CTL1_PCIPM_L1_2 != 0 {
        e |= LinkState::L1_2_PCIPM.0;
    }
    LinkState(e)
}

/// `pcie_config_aspm_link()`'s conversion of a link state to the
/// `PCI_EXP_LNKCTL_ASPMC` bits of the upstream component and of the
/// downstream components: L0s upstream-direction is the *downstream*
/// device's L0s enable and vice versa; L1 goes to both.
#[must_use]
pub const fn lnkctl_bits(state: LinkState) -> (u16, u16) {
    let mut upstream = 0u16;
    let mut dwstream = 0u16;
    if state.contains(LinkState::L0S_UP) {
        dwstream |= PCI_EXP_LNKCTL_ASPM_L0S;
    }
    if state.contains(LinkState::L0S_DW) {
        upstream |= PCI_EXP_LNKCTL_ASPM_L0S;
    }
    if state.contains(LinkState::L1) {
        upstream |= PCI_EXP_LNKCTL_ASPM_L1;
        dwstream |= PCI_EXP_LNKCTL_ASPM_L1;
    }
    (upstream, dwstream)
}

/// `pcie_config_aspm_l1ss()`'s `PCI_L1SS_CTL1` enable bits for `state`.
#[must_use]
pub const fn l1ss_ctl1_bits(state: LinkState) -> u32 {
    let mut v = 0u32;
    if state.contains(LinkState::L1_1) {
        v |= PCI_L1SS_CTL1_ASPM_L1_1;
    }
    if state.contains(LinkState::L1_2) {
        v |= PCI_L1SS_CTL1_ASPM_L1_2;
    }
    if state.contains(LinkState::L1_1_PCIPM) {
        v |= PCI_L1SS_CTL1_PCIPM_L1_1;
    }
    if state.contains(LinkState::L1_2_PCIPM) {
        v |= PCI_L1SS_CTL1_PCIPM_L1_2;
    }
    v
}

/// `pcie_config_aspm_link()`'s state filtering: only capable and not
/// disabled states, no substates without L1, and no PCI-PM substates
/// unless both ports are in D0 (keeping the ones already enabled).
#[must_use]
pub const fn effective_state(
    requested: LinkState,
    capable: LinkState,
    disabled: LinkState,
    enabled_now: LinkState,
    both_d0: bool,
) -> LinkState {
    let mut s = requested.and(capable.without(disabled));
    if !s.contains(LinkState::L1) {
        s = s.without(LinkState::L1SS);
    }
    if !both_d0 {
        s = s.without(LinkState::L1_SS_PCIPM);
        s = s.with(enabled_now.and(LinkState::L1_SS_PCIPM));
    }
    s
}

/// `pci_calc_aspm_enable_mask()`: enabling a substate implies L1.
#[must_use]
pub const fn enable_mask(state: LinkState) -> LinkState {
    let mut s = state.without(LinkState::CLKPM);
    if s.intersects(LinkState::L1SS) {
        s = s.with(LinkState::L1);
    }
    s
}

/// `pci_calc_aspm_disable_mask()`: disabling L1 disables the substates.
#[must_use]
pub const fn disable_mask(state: LinkState) -> LinkState {
    let mut s = state.without(LinkState::CLKPM);
    if s.contains(LinkState::L1) {
        s = s.with(LinkState::L1SS);
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn latencies() {
        // L0SEL = 2 (256 ns), L1EL = 3 (8 µs).
        let cap = (2 << 12) | (3 << 15);
        assert_eq!(calc_l0s_latency(cap), 256);
        assert_eq!(calc_l1_latency(cap), 8000);
        assert_eq!(calc_l0s_latency(7 << 12), 5000);
        assert_eq!(calc_l1_latency(7 << 15), 65000);
        assert_eq!(calc_l0s_acceptable(7), u32::MAX);
        assert_eq!(calc_l0s_acceptable(0), 64);
        assert_eq!(calc_l1_acceptable(6), 64000);
        assert_eq!(calc_l1_acceptable(7), u32::MAX);
    }

    #[test]
    fn check_latency() {
        let all = LinkState::L0S | LinkState::L1;
        let hop = Hop {
            lnkcap_up: (2 << 12) | (3 << 15), // 256 ns, 8 µs
            lnkcap_dw: (3 << 12) | (4 << 15), // 512 ns, 16 µs
        };
        // Acceptable: L0s 512 ns, L1 16 µs: everything fits at hop 0.
        assert_eq!(check_latency_hop(all, hop, 512, 16000, 0), all);
        // One switch up: L1 needs 17 µs now.
        assert_eq!(check_latency_hop(all, hop, 512, 16000, 1), LinkState::L0S);
        // Acceptable L0s 256: the downstream direction (512) is out.
        assert_eq!(
            check_latency_hop(all, hop, 256, 64000, 0),
            LinkState::L0S_UP | LinkState::L1
        );
        // Not capable to begin with: stays not capable.
        assert_eq!(
            check_latency_hop(LinkState::NONE, hop, u32::MAX, u32::MAX, 0),
            LinkState::NONE
        );
    }

    #[test]
    fn l12_threshold_encoding() {
        assert_eq!(encode_l12_threshold(0), (0, 0));
        assert_eq!(encode_l12_threshold(1), (0, 1000));
        assert_eq!(encode_l12_threshold(2), (1, 63)); // 2000 ns / 32 = 62.5 -> 63
        assert_eq!(encode_l12_threshold(33), (2, 33)); // 33000 / 1024 = 32.2 -> 33
        assert_eq!(encode_l12_threshold(u32::MAX), (5, 0x3ff));
        assert_eq!(decode_l12_threshold(1, 63), Some(2016));
        assert_eq!(decode_l12_threshold(6, 1), None);
        assert_eq!(calc_l12_pwron(0, 5), Some(10));
        assert_eq!(calc_l12_pwron(1, 5), Some(50));
        assert_eq!(calc_l12_pwron(2, 5), Some(500));
        assert_eq!(calc_l12_pwron(3, 5), None);
    }

    #[test]
    fn l12_info_matches_aspm_calc_l12_info() {
        // Parent: CM restore 40 µs, T_POWER_ON scale 1 value 5 (50 µs).
        // Child: CM restore 30 µs, scale 0 value 10 (20 µs).
        let parent = (40 << 8) | (1 << 16) | (5 << 19) | 0x1f;
        let child = (30 << 8) | (10 << 19) | 0x1f;
        let i = calc_l12_info(parent, child);
        assert_eq!(i.t_common_mode, 40);
        assert_eq!(i.t_power_on, 50);
        assert_eq!(i.l1_2_threshold_us, 96);
        assert_eq!(i.ctl2, (1) | (5 << 3));
        let (scale, value) = encode_l12_threshold(96);
        assert_eq!((scale, value), (2, 94)); // 96000 / 1024 = 93.75
        assert_eq!(
            i.ctl1,
            (40 << 8) | (u32::from(value) << 16) | (u32::from(scale) << 29)
        );
    }

    #[test]
    fn support_enable_and_bits() {
        let lnkcap = 0xc00; // L0s + L1
        let l1ss = 0x1f | (1 << 8);
        let s = supported(lnkcap, lnkcap, Some(l1ss), Some(l1ss), true);
        assert_eq!(s, LinkState::ASPM_ALL);
        // No LTR path: no ASPM L1.2.
        let s = supported(lnkcap, lnkcap, Some(l1ss), Some(l1ss), false);
        assert_eq!(s, LinkState::ASPM_ALL.without(LinkState::L1_2));
        // Child without L1_PM_SS: no substates.
        assert_eq!(
            supported(lnkcap, lnkcap, Some(l1ss), Some(0xf), true),
            LinkState::L0S | LinkState::L1
        );
        assert_eq!(supported(0x400, 0x800, None, None, true), LinkState::NONE);
        let e = enabled(0x0002, 0x0003, 0x8, 0xc);
        assert_eq!(e, LinkState::L0S_UP | LinkState::L1 | LinkState::L1_1);
        assert_eq!(lnkctl_bits(LinkState::L0S_UP), (0, 1));
        assert_eq!(lnkctl_bits(LinkState::L0S_DW), (1, 0));
        assert_eq!(lnkctl_bits(LinkState::L1 | LinkState::L0S), (3, 3));
        assert_eq!(l1ss_ctl1_bits(LinkState::L1SS), 0xf);
        assert_eq!(l1ss_ctl1_bits(LinkState::L1_2), 0x4);
        assert_eq!(
            effective_state(
                LinkState::ASPM_ALL,
                LinkState::ASPM_ALL,
                LinkState::L1,
                LinkState::NONE,
                true
            ),
            LinkState::L0S
        );
        assert_eq!(
            effective_state(
                LinkState::ASPM_ALL,
                LinkState::ASPM_ALL,
                LinkState::NONE,
                LinkState::L1_1_PCIPM,
                false
            ),
            LinkState::L0S
                | LinkState::L1
                | LinkState::L1_1
                | LinkState::L1_2
                | LinkState::L1_1_PCIPM
        );
        assert_eq!(
            enable_mask(LinkState::L1_1 | LinkState::CLKPM),
            LinkState::L1_1 | LinkState::L1
        );
        assert_eq!(disable_mask(LinkState::L1), LinkState::L1 | LinkState::L1SS);
        assert_eq!(
            Policy::Powersave.aspm_state(LinkState::NONE),
            LinkState::L0S | LinkState::L1
        );
        assert_eq!(Policy::Default.aspm_state(LinkState::L1), LinkState::L1);
        assert!(Policy::PowerSupersave.clkpm_state(false));
        assert!(!Policy::Performance.clkpm_state(true));
        assert_eq!(Policy::Default.as_str(), "default");
    }

    proptest! {
        /// The encoded threshold is never below the requested one and is
        /// within one unit above it, unless saturated.
        #[test]
        fn l12_threshold_rounds_up(us in 0u32..100_000_000) {
            let (scale, value) = encode_l12_threshold(us);
            let ns = u64::from(us) * 1000;
            let dec = decode_l12_threshold(scale, value).unwrap();
            if (scale, value) == (5, 0x3ff) && ns > (0x3ffu64 << 25) {
                prop_assert!(dec <= ns);
            } else {
                prop_assert!(dec >= ns);
                prop_assert!(dec - ns < (1u64 << (5 * u32::from(scale))));
            }
        }

        #[test]
        fn check_latency_only_removes(cap: u8, up: u32, dw: u32, a0: u32, a1: u32, hops in 0u32..64) {
            let c = LinkState(cap);
            let r = check_latency_hop(c, Hop { lnkcap_up: up, lnkcap_dw: dw }, a0, a1, hops);
            prop_assert!(c.contains(r));
            prop_assert_eq!(r.without(LinkState::L0S | LinkState::L1), c.without(LinkState::L0S | LinkState::L1));
        }
    }
}
