//! VSIs and the switch (Linux `ice_adminq_cmd.h` `struct ice_aqc_vsi_props`,
//! `struct ice_aqc_add_get_update_free_vsi*`, `struct ice_aqc_get_sw_cfg*`,
//! `struct ice_sw_rule_lkup_rx_tx`; `ice_lib.c` `ice_set_dflt_vsi_ctx()`,
//! `ice_vsi_setup_q_map()`, `ice_set_rss_vsi_ctx()`, `ice_vsi_init()`;
//! `ice_switch.c` `ice_get_initial_sw_cfg()`, `ice_fill_sw_rule()`,
//! `ice_fill_sw_info()`).
//!
//! A VSI (virtual station interface) is the switch's endpoint for a set of
//! queues. The PF gets one at bring-up; MAC filters are switch rules that
//! forward a destination address to it.

use hw::ByteSource;

use crate::wire::aq::opc;
use libie::Desc;

/// Bytes of the VSI context (`sizeof(struct ice_aqc_vsi_props)`).
pub const PROPS_SIZE: usize = 128;

/// `ICE_AQ_VSI_PROP_*_VALID`.
pub mod valid {
    /// Switch section.
    pub const SW: u16 = 1 << 0;
    /// Security section.
    pub const SECURITY: u16 = 1 << 1;
    /// VLAN section.
    pub const VLAN: u16 = 1 << 2;
    /// Rx queue map.
    pub const RXQ_MAP: u16 = 1 << 6;
    /// Queueing options (RSS).
    pub const Q_OPT: u16 = 1 << 7;
}

/// `ICE_AQ_VSI_TYPE_PF`.
pub const TYPE_PF: u16 = 2;
/// `ICE_AQ_VSI_SW_FLAG_ALLOW_LB`.
pub const SW_FLAG_ALLOW_LB: u8 = 1 << 5;
/// `ICE_AQ_VSI_SW_FLAG_SRC_PRUNE`.
pub const SW_FLAG_SRC_PRUNE: u8 = 1 << 7;
/// `ICE_AQ_VSI_SW_FLAG_LAN_ENA`.
pub const SW_FLAG_LAN_ENA: u8 = 1 << 4;
/// `ICE_AQ_VSI_SEC_FLAG_ALLOW_DEST_OVRD`.
pub const SEC_FLAG_ALLOW_DEST_OVRD: u8 = 1 << 0;
/// `ICE_AQ_VSI_INNER_VLAN_TX_MODE_ALL`.
pub const INNER_VLAN_TX_MODE_ALL: u8 = 0x3;
/// `ICE_AQ_VSI_INNER_VLAN_EMODE_NOTHING` in place (`<< ICE_AQ_VSI_INNER_VLAN_EMODE_S`).
pub const INNER_VLAN_EMODE_NOTHING: u8 = 0x3 << 3;
/// `ICE_AQ_VSI_OUTER_VLAN_EMODE_NOTHING` in place.
pub const OUTER_VLAN_EMODE_NOTHING: u8 = 0x3;
/// `ICE_AQ_VSI_OUTER_TAG_VLAN_8100` in place (`<< ICE_AQ_VSI_OUTER_TAG_TYPE_S`).
pub const OUTER_TAG_VLAN_8100: u8 = 0x2 << 2;
/// `ICE_AQ_VSI_OUTER_VLAN_TX_MODE_ALL` in place (`<< ICE_AQ_VSI_OUTER_VLAN_TX_MODE_S`).
pub const OUTER_VLAN_TX_MODE_ALL: u8 = 0x3 << 5;
/// `ICE_AQ_VSI_Q_MAP_CONTIG`.
pub const Q_MAP_CONTIG: u16 = 0;
/// `ICE_AQ_VSI_TC_Q_NUM_S`.
pub const TC_Q_NUM_S: u16 = 11;
/// `ICE_AQ_VSI_Q_OPT_RSS_LUT_PF`.
pub const RSS_LUT_PF: u8 = 0x2;
/// `ICE_AQ_VSI_Q_OPT_RSS_HASH_S`.
pub const RSS_HASH_S: u8 = 6;
/// `ICE_AQ_VSI_NUM_M`.
pub const VSI_NUM_M: u16 = 0x03FF;

/// `ICE_UP_TABLE_TRANSLATE(0..7, 0..7)`: user priority `n` to `n`.
pub const UP_TABLE_1TO1: u32 = {
    let mut t = 0u32;
    let mut i = 0u32;
    while i < 8 {
        t |= i << (3 * i);
        i += 1;
    }
    t
};

/// The VSI context fields the driver sets (`struct ice_aqc_vsi_props`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct VsiProps {
    /// `ICE_AQ_VSI_PROP_*_VALID`.
    pub valid_sections: u16,
    /// Switch id.
    pub sw_id: u8,
    /// `sw_flags`.
    pub sw_flags: u8,
    /// `sw_flags2`.
    pub sw_flags2: u8,
    /// `sec_flags`.
    pub sec_flags: u8,
    /// `inner_vlan_flags`.
    pub inner_vlan_flags: u8,
    /// `outer_vlan_flags` (double VLAN mode).
    pub outer_vlan_flags: u8,
    /// User priority to TC, ingress.
    pub ingress_table: u32,
    /// User priority to TC, egress.
    pub egress_table: u32,
    /// Outer to inner user priority.
    pub outer_up_table: u32,
    /// `mapping_flags`.
    pub mapping_flags: u16,
    /// `q_mapping[0]`: first absolute Rx queue.
    pub q_first: u16,
    /// `q_mapping[1]`: Rx queue count.
    pub q_count: u16,
    /// `tc_mapping[0]`: offset and `log2` count of TC 0's queues.
    pub tc0_mapping: u16,
    /// `q_opt_rss`.
    pub q_opt_rss: u8,
}

impl VsiProps {
    /// `ice_vsi_init()` for a PF VSI at probe: `ice_set_dflt_vsi_ctx()`,
    /// VEB loopback, the RSS options, the contiguous queue map
    /// (`ice_vsi_setup_q_map()` for one TC) and the security section.
    /// Like Linux on first add (`ICE_VSI_FLAG_INIT`), only the security
    /// section is marked valid; the rest are defaults firmware takes. In
    /// double VLAN mode the inner tag is left in the packet and the outer
    /// (0x8100) tag accepted on transmit and left in place too.
    #[must_use]
    pub fn pf(sw_id: u8, q_first: u16, q_count: u16, dvm: bool) -> Self {
        Self {
            valid_sections: valid::SECURITY,
            sw_id,
            sw_flags: SW_FLAG_SRC_PRUNE | SW_FLAG_ALLOW_LB,
            sw_flags2: SW_FLAG_LAN_ENA,
            sec_flags: SEC_FLAG_ALLOW_DEST_OVRD,
            inner_vlan_flags: INNER_VLAN_TX_MODE_ALL
                | if dvm { INNER_VLAN_EMODE_NOTHING } else { 0 },
            outer_vlan_flags: if dvm {
                OUTER_VLAN_TX_MODE_ALL | OUTER_TAG_VLAN_8100 | OUTER_VLAN_EMODE_NOTHING
            } else {
                0
            },
            ingress_table: UP_TABLE_1TO1,
            egress_table: UP_TABLE_1TO1,
            outer_up_table: UP_TABLE_1TO1,
            mapping_flags: Q_MAP_CONTIG,
            q_first,
            q_count,
            tc0_mapping: (order_base_2(q_count) as u16) << TC_Q_NUM_S,
            q_opt_rss: RSS_LUT_PF,
        }
    }

    /// The 128 wire bytes.
    #[must_use]
    pub fn encode(&self) -> [u8; PROPS_SIZE] {
        let mut b = [0u8; PROPS_SIZE];
        b[0..2].copy_from_slice(&self.valid_sections.to_le_bytes());
        b[2] = self.sw_id;
        b[3] = self.sw_flags;
        b[4] = self.sw_flags2;
        b[6] = self.sec_flags;
        b[12] = self.inner_vlan_flags;
        b[26] = self.outer_vlan_flags;
        b[16..20].copy_from_slice(&self.ingress_table.to_le_bytes());
        b[20..24].copy_from_slice(&self.egress_table.to_le_bytes());
        b[28..30].copy_from_slice(&self.mapping_flags.to_le_bytes());
        b[30..32].copy_from_slice(&self.q_first.to_le_bytes());
        b[32..34].copy_from_slice(&self.q_count.to_le_bytes());
        b[62..64].copy_from_slice(&self.tc0_mapping.to_le_bytes());
        b[78] = self.q_opt_rss;
        b[84..88].copy_from_slice(&self.outer_up_table.to_le_bytes());
        b
    }

    /// From 128 bytes (models).
    #[must_use]
    pub fn read<S: ByteSource + ?Sized>(s: &S) -> Self {
        Self {
            valid_sections: s.u16_at(0),
            sw_id: s.u8_at(2),
            sw_flags: s.u8_at(3),
            sw_flags2: s.u8_at(4),
            sec_flags: s.u8_at(6),
            inner_vlan_flags: s.u8_at(12),
            outer_vlan_flags: s.u8_at(26),
            ingress_table: s.u32_at(16),
            egress_table: s.u32_at(20),
            outer_up_table: s.u32_at(84),
            mapping_flags: s.u16_at(28),
            q_first: s.u16_at(30),
            q_count: s.u16_at(32),
            tc0_mapping: s.u16_at(62),
            q_opt_rss: s.u8_at(78),
        }
    }
}

/// `order_base_2()`: the smallest `n` with `1 << n >= x` (0 for 0 and 1).
#[must_use]
pub const fn order_base_2(x: u16) -> u32 {
    if x <= 1 {
        0
    } else {
        16 - (x - 1).leading_zeros()
    }
}

/// The Add VSI (`0x0210`) command for a PF VSI from the shared pool
/// (`ice_aq_add_vsi()` with `alloc_from_pool`).
#[must_use]
pub const fn add_vsi() -> Desc {
    Desc::direct(opc::ADD_VSI)
        .with_p16(6, TYPE_PF)
        .reads_buffer()
}

/// The Free VSI (`0x0213`) command (`ice_aq_free_vsi()`, not keeping the
/// allocation).
#[must_use]
pub const fn free_vsi(vsi_num: u16) -> Desc {
    Desc::direct(opc::FREE_VSI).with_p16(0, vsi_num | 0x8000)
}

/// What an Add VSI completion reports (`struct ice_aqc_add_update_free_vsi_resp`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VsiAdded {
    /// The hardware VSI number.
    pub vsi_num: u16,
    /// VSIs in use.
    pub used: u16,
    /// VSIs free.
    pub free: u16,
}

impl VsiAdded {
    /// From the completion.
    #[must_use]
    pub const fn from_desc(d: &Desc) -> Self {
        Self {
            vsi_num: d.p16(0) & VSI_NUM_M,
            used: d.p16(4),
            free: d.p16(6),
        }
    }
}

/// `ICE_SW_CFG_MAX_BUF_LEN`.
pub const SW_CFG_BUF_LEN: usize = 2048;
/// Bytes per Get Switch Configuration element.
pub const SW_CFG_ELEM_SIZE: usize = 6;
/// `ICE_AQC_GET_SW_CONF_RESP_PHYS_PORT`.
pub const SW_CFG_PHYS_PORT: u8 = 0;
/// `ICE_AQC_GET_SW_CONF_RESP_VIRT_PORT`.
pub const SW_CFG_VIRT_PORT: u8 = 1;
/// `ICE_AQC_GET_SW_CONF_RESP_VSI`.
pub const SW_CFG_VSI: u8 = 2;

/// One Get Switch Configuration element (`struct ice_aqc_get_sw_cfg_resp_elem`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SwCfgElem {
    /// VSI or port number.
    pub num: u16,
    /// `ICE_AQC_GET_SW_CONF_RESP_*`.
    pub kind: u8,
    /// Switch id.
    pub swid: u16,
    /// PF or VF number.
    pub func: u16,
    /// A VF's.
    pub is_vf: bool,
}

impl SwCfgElem {
    /// Element `i` of a response.
    #[must_use]
    pub fn read<S: ByteSource + ?Sized>(s: &S, i: usize) -> Self {
        let o = i * SW_CFG_ELEM_SIZE;
        let vp = s.u16_at(o);
        let pf = s.u16_at(o + 4);
        Self {
            num: vp & 0x3FF,
            kind: (vp >> 14) as u8,
            swid: s.u16_at(o + 2),
            func: pf & 0x7FFF,
            is_vf: pf & 0x8000 != 0,
        }
    }
    /// The six wire bytes (models).
    #[must_use]
    pub fn encode(&self) -> [u8; SW_CFG_ELEM_SIZE] {
        let mut b = [0u8; SW_CFG_ELEM_SIZE];
        b[0..2].copy_from_slice(&((self.num & 0x3FF) | (u16::from(self.kind) << 14)).to_le_bytes());
        b[2..4].copy_from_slice(&self.swid.to_le_bytes());
        b[4..6].copy_from_slice(
            &((self.func & 0x7FFF) | if self.is_vf { 0x8000 } else { 0 }).to_le_bytes(),
        );
        b
    }
}

/// The Get Switch Configuration (`0x0200`) command starting at element
/// `first` (`ice_aq_get_sw_cfg()`).
#[must_use]
pub const fn get_sw_cfg(first: u16) -> Desc {
    Desc::direct(opc::GET_SW_CFG).with_p16(2, first)
}

/// From its completion: `(next element to ask for (0: done), elements returned)`.
#[must_use]
pub const fn sw_cfg_counts(d: &Desc) -> (u16, u16) {
    (d.p16(2), d.p16(4))
}

/// What `ice_get_initial_sw_cfg()` keeps: the physical port's number and switch id.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PortInfo {
    /// Logical port (`pi->lport`).
    pub lport: u8,
    /// Switch id (`pi->sw_id`).
    pub sw_id: u16,
    /// The function the port belongs to.
    pub pf_vf_num: u16,
}

/// Fold one element in (`ice_init_port_info()` for the physical port; the
/// firmware VSI is skipped).
#[must_use]
pub fn port_from(e: &SwCfgElem, prev: Option<PortInfo>) -> Option<PortInfo> {
    match e.kind {
        SW_CFG_PHYS_PORT if prev.is_none() => Some(PortInfo {
            lport: e.num as u8,
            sw_id: e.swid,
            pf_vf_num: e.func,
        }),
        _ => prev,
    }
}

/// `DUMMY_ETH_HDR_LEN`.
pub const DUMMY_ETH_HDR_LEN: usize = 16;
/// `dummy_eth_header`.
pub const DUMMY_ETH_HDR: [u8; DUMMY_ETH_HDR_LEN] =
    [2, 0, 0, 0, 0, 0, 2, 0, 0, 0, 0, 0, 0x81, 0, 0, 0];
/// Bytes of one lookup rule with the dummy header (`ICE_SW_RULE_RX_TX_ETH_HDR_SIZE`).
pub const RULE_SIZE: usize = 16 + DUMMY_ETH_HDR_LEN;
/// `ICE_AQC_SW_RULES_T_LKUP_RX`.
pub const RULE_LKUP_RX: u16 = 0;
/// `ICE_AQC_SW_RULES_T_LKUP_TX`.
pub const RULE_LKUP_TX: u16 = 1;
/// `ICE_SW_LKUP_MAC`: the MAC recipe.
pub const LKUP_MAC: u16 = 1;
/// `ICE_SINGLE_ACT_VSI_ID_S`.
pub const ACT_VSI_ID_S: u32 = 4;
/// `ICE_SINGLE_ACT_LB_ENABLE`.
pub const ACT_LB_ENABLE: u32 = 1 << 2;
/// `ICE_SINGLE_ACT_LAN_ENABLE`.
pub const ACT_LAN_ENABLE: u32 = 1 << 3;
/// `ICE_SINGLE_ACT_VALID_BIT`.
pub const ACT_VALID_BIT: u32 = 1 << 17;

/// A MAC filter forwarding `mac` to hardware VSI `vsi` (`ice_fill_sw_rule()`
/// for an `ICE_FLTR_TX` `ICE_SW_LKUP_MAC` `ICE_FWD_TO_VSI` filter, as
/// `ice_fltr_add_mac_to_list()` builds it): a Tx lookup rule from the VSI,
/// loopback enabled, LAN enabled only for multicast and broadcast
/// (`ice_fill_sw_info()` on a VEB).
#[must_use]
pub fn mac_rule(mac: [u8; 6], vsi: u16) -> [u8; RULE_SIZE] {
    let mut act = (u32::from(vsi & VSI_NUM_M) << ACT_VSI_ID_S) | ACT_VALID_BIT | ACT_LB_ENABLE;
    if mac[0] & 1 != 0 {
        act |= ACT_LAN_ENABLE;
    }
    let mut b = [0u8; RULE_SIZE];
    b[0..2].copy_from_slice(&RULE_LKUP_TX.to_le_bytes());
    b[4..6].copy_from_slice(&LKUP_MAC.to_le_bytes());
    b[6..8].copy_from_slice(&vsi.to_le_bytes());
    b[8..12].copy_from_slice(&act.to_le_bytes());
    b[14..16].copy_from_slice(&(DUMMY_ETH_HDR_LEN as u16).to_le_bytes());
    b[16..].copy_from_slice(&DUMMY_ETH_HDR);
    b[16..22].copy_from_slice(&mac);
    b
}

/// A lookup rule, decoded (models; `struct ice_sw_rule_lkup_rx_tx`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rule {
    /// `ICE_AQC_SW_RULES_T_*`.
    pub kind: u16,
    /// Status (response).
    pub status: u16,
    /// Recipe (`ICE_SW_LKUP_*`).
    pub recipe: u16,
    /// Source port or VSI.
    pub src: u16,
    /// Action.
    pub act: u32,
    /// Rule index (response).
    pub index: u16,
    /// The destination address in the dummy header.
    pub dst: [u8; 6],
}

impl Rule {
    /// Decode one rule.
    #[must_use]
    pub fn read<S: ByteSource + ?Sized>(s: &S, off: usize) -> Self {
        Self {
            kind: s.u16_at(off),
            status: s.u16_at(off + 2),
            recipe: s.u16_at(off + 4),
            src: s.u16_at(off + 6),
            act: s.u32_at(off + 8),
            index: s.u16_at(off + 12),
            dst: s.array_at(off + 16),
        }
    }
    /// The VSI a forward-to-VSI action names.
    #[must_use]
    pub const fn vsi(&self) -> u16 {
        ((self.act >> ACT_VSI_ID_S) & 0x3FF) as u16
    }
}

/// The Add Switch Rules (`0x02A0`) command for `n` rules.
#[must_use]
pub const fn add_sw_rules(n: u16) -> Desc {
    Desc::direct(opc::ADD_SW_RULES)
        .with_p16(0, n)
        .reads_buffer()
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn pf_context_matches_ice_vsi_init() {
        let p = VsiProps::pf(3, 64, 4, false);
        let b = p.encode();
        assert_eq!(VsiProps::read(&b[..]), p);
        assert_eq!(p.tc0_mapping, 2 << 11);
        assert_eq!(b[3], 0xA0);
        assert_eq!(UP_TABLE_1TO1, 0o76_543_210);
        assert_eq!(order_base_2(5), 3);
        assert_eq!(order_base_2(1), 0);
        assert_eq!(p.outer_vlan_flags, 0);
        let d = VsiProps::pf(3, 64, 4, true);
        let b = d.encode();
        assert_eq!(VsiProps::read(&b[..]), d);
        // linux: TX_MODE_ALL << 5 | VLAN_8100 << 2 | EMODE_NOTHING
        assert_eq!((b[12], b[26]), (0x1B, 0x6B));
    }

    #[test]
    fn mac_rules_follow_fill_sw_rule() {
        let r = Rule::read(&mac_rule([0x52, 0x54, 0, 1, 2, 3], 9)[..], 0);
        assert_eq!(
            (r.kind, r.recipe, r.src, r.vsi()),
            (RULE_LKUP_TX, LKUP_MAC, 9, 9)
        );
        assert_eq!(r.act & ACT_LAN_ENABLE, 0);
        assert_eq!(r.dst, [0x52, 0x54, 0, 1, 2, 3]);
        let b = Rule::read(&mac_rule([0xff; 6], 9)[..], 0);
        assert_ne!(b.act & ACT_LAN_ENABLE, 0);
    }

    proptest! {
        #[test]
        fn sw_cfg_roundtrips(num in 0u16..1024, kind in 0u8..4, swid: u16, func in 0u16..0x8000, is_vf: bool) {
            let e = SwCfgElem { num, kind, swid, func, is_vf };
            prop_assert_eq!(SwCfgElem::read(&e.encode()[..], 0), e);
        }

        #[test]
        fn order_base_2_is_ceil_log2(x in 2u16..) {
            let n = order_base_2(x);
            prop_assert!(1u32 << n >= u32::from(x));
            prop_assert!(1u32 << (n - 1) < u32::from(x));
        }
    }
}
