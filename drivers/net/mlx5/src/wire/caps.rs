//! The capability fields this driver reads (`MLX5_CAP_GEN`,
//! `MLX5_CAP_ETH`), and the changes `handle_hca_cap()` makes before
//! SET_HCA_CAP.

use super::ifc::{cmd_hca_cap as cap, eth_cap, hca_cap};
use super::prm::Prm;

/// The general device capabilities the driver uses (`cmd_hca_cap`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct HcaCaps {
    /// `page_request_disable`: no page EQ is needed.
    pub page_request_disable: bool,
    /// `vhca_id`.
    pub vhca_id: u16,
    /// `log_max_qp`.
    pub log_max_qp: u8,
    /// `log_max_cq_sz`.
    pub log_max_cq_sz: u8,
    /// `log_max_cq`.
    pub log_max_cq: u8,
    /// `log_max_eq_sz`.
    pub log_max_eq_sz: u8,
    /// `log_max_eq`.
    pub log_max_eq: u8,
    /// `log_max_mkey`.
    pub log_max_mkey: u8,
    /// `release_all_pages`.
    pub release_all_pages: bool,
    /// `cache_line_128byte`.
    pub cache_line_128byte: bool,
    /// `pkey_table_size`.
    pub pkey_table_size: u16,
    /// `vport_group_manager`.
    pub vport_group_manager: bool,
    /// `port_type`: [`cap::PORT_TYPE_ETH`] for Ethernet.
    pub port_type: u8,
    /// `num_ports`.
    pub num_ports: u8,
    /// `cqe_version`.
    pub cqe_version: u8,
    /// `cmdif_checksum`.
    pub cmdif_checksum: u8,
    /// `dct`.
    pub dct: bool,
    /// `eth_net_offloads`: the Ethernet capability page exists.
    pub eth_net_offloads: bool,
    /// `roce`.
    pub roce: bool,
    /// `uar_4k`.
    pub uar_4k: bool,
    /// `log_pg_sz`.
    pub log_pg_sz: u8,
    /// `bf`: BlueFlame registers.
    pub bf: bool,
    /// `log_bf_reg_size`.
    pub log_bf_reg_size: u8,
    /// `max_wqe_sz_sq` (bytes).
    pub max_wqe_sz_sq: u16,
    /// `log_max_transport_domain`.
    pub log_max_transport_domain: u8,
    /// `log_max_pd`.
    pub log_max_pd: u8,
    /// `log_max_rq`.
    pub log_max_rq: u8,
    /// `log_max_sq`.
    pub log_max_sq: u8,
    /// `log_max_tir`.
    pub log_max_tir: u8,
    /// `log_max_tis`.
    pub log_max_tis: u8,
    /// `log_max_wq_sz`.
    pub log_max_wq_sz: u8,
    /// `max_num_eqs`.
    pub max_num_eqs: u16,
    /// `log_uar_page_sz`.
    pub log_uar_page_sz: u16,
    /// `sw_owner_id`: INIT_HCA takes a software owner id.
    pub sw_owner_id: bool,
}

impl HcaCaps {
    /// Decode from a QUERY_HCA_CAP output (the capability at byte 0x10).
    pub fn read<P: Prm + ?Sized>(out: &P) -> Self {
        let at = hca_cap::CAPABILITY;
        let g = |f: super::prm::Fld| f.at(at).get(out);
        Self {
            page_request_disable: g(cap::PAGE_REQUEST_DISABLE) != 0,
            vhca_id: g(cap::VHCA_ID) as u16,
            log_max_qp: g(cap::LOG_MAX_QP) as u8,
            log_max_cq_sz: g(cap::LOG_MAX_CQ_SZ) as u8,
            log_max_cq: g(cap::LOG_MAX_CQ) as u8,
            log_max_eq_sz: g(cap::LOG_MAX_EQ_SZ) as u8,
            log_max_eq: g(cap::LOG_MAX_EQ) as u8,
            log_max_mkey: g(cap::LOG_MAX_MKEY) as u8,
            release_all_pages: g(cap::RELEASE_ALL_PAGES) != 0,
            cache_line_128byte: g(cap::CACHE_LINE_128BYTE) != 0,
            pkey_table_size: g(cap::PKEY_TABLE_SIZE) as u16,
            vport_group_manager: g(cap::VPORT_GROUP_MANAGER) != 0,
            port_type: g(cap::PORT_TYPE) as u8,
            num_ports: g(cap::NUM_PORTS) as u8,
            cqe_version: g(cap::CQE_VERSION) as u8,
            cmdif_checksum: g(cap::CMDIF_CHECKSUM) as u8,
            dct: g(cap::DCT) != 0,
            eth_net_offloads: g(cap::ETH_NET_OFFLOADS) != 0,
            roce: g(cap::ROCE) != 0,
            uar_4k: g(cap::UAR_4K) != 0,
            log_pg_sz: g(cap::LOG_PG_SZ) as u8,
            bf: g(cap::BF) != 0,
            log_bf_reg_size: g(cap::LOG_BF_REG_SIZE) as u8,
            max_wqe_sz_sq: g(cap::MAX_WQE_SZ_SQ) as u16,
            log_max_transport_domain: g(cap::LOG_MAX_TRANSPORT_DOMAIN) as u8,
            log_max_pd: g(cap::LOG_MAX_PD) as u8,
            log_max_rq: g(cap::LOG_MAX_RQ) as u8,
            log_max_sq: g(cap::LOG_MAX_SQ) as u8,
            log_max_tir: g(cap::LOG_MAX_TIR) as u8,
            log_max_tis: g(cap::LOG_MAX_TIS) as u8,
            log_max_wq_sz: g(cap::LOG_MAX_WQ_SZ) as u8,
            max_num_eqs: g(cap::MAX_NUM_EQS) as u16,
            log_uar_page_sz: g(cap::LOG_UAR_PAGE_SZ) as u16,
            sw_owner_id: g(cap::SW_OWNER_ID) != 0,
        }
    }

    /// Is the port Ethernet?
    #[must_use]
    pub const fn is_eth(&self) -> bool {
        self.port_type as u32 == cap::PORT_TYPE_ETH
    }
}

/// The Ethernet offload capabilities the driver uses
/// (`per_protocol_networking_offload_caps`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct EthCaps {
    /// `csum_cap`.
    pub csum: bool,
    /// `vlan_cap`.
    pub vlan: bool,
    /// `lro_cap`.
    pub lro: bool,
    /// `max_lso_cap` (log2 bytes).
    pub max_lso: u8,
    /// `wqe_inline_mode` (`MLX5_CAP_INLINE_MODE_*`).
    pub wqe_inline_mode: u8,
}

impl EthCaps {
    /// Decode from a QUERY_HCA_CAP output.
    pub fn read<P: Prm + ?Sized>(out: &P) -> Self {
        let at = hca_cap::CAPABILITY;
        Self {
            csum: eth_cap::CSUM_CAP.at(at).get(out) != 0,
            vlan: eth_cap::VLAN_CAP.at(at).get(out) != 0,
            lro: eth_cap::LRO_CAP.at(at).get(out) != 0,
            max_lso: eth_cap::MAX_LSO_CAP.at(at).get(out) as u8,
            wqe_inline_mode: eth_cap::WQE_INLINE_MODE.at(at).get(out) as u8,
        }
    }
}

/// What the host tells `handle_hca_cap()` about itself.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HostCaps {
    /// `PAGE_SHIFT`.
    pub page_shift: u8,
    /// `cache_line_size()` in bytes.
    pub cache_line: u16,
    /// The profile's `log_max_qp` bound (`LOG_MAX_SUPPORTED_QPS` resolves to
    /// `min(18, max)`).
    pub log_max_qp: u8,
}

/// The general-capability edits `handle_hca_cap()` makes to the current
/// capability before SET_HCA_CAP, given the device maximum, applied to
/// the SET input (`input` holds the capability at byte 0x10).
///
/// Applied: `pkey_table_size` (128 entries), `log_max_qp` (the profile's,
/// bounded by the maximum), `cmdif_checksum = 0`, `uar_4k` when the host
/// page is larger than 4 KiB, `log_uar_page_sz`, `cache_line_128byte`,
/// `dct`, `release_all_pages`. Left as the device has them: the
/// PCI-sync, VF MSI-X, vhca-state, `icm_mng_function_id_mode`,
/// `mkey_by_name`, RoCE and `abs_native_port_num` edits (see the README).
pub fn apply_linux_edits<P: Prm + ?Sized>(input: &mut P, max: &HcaCaps, host: HostCaps) {
    let at = hca_cap::CAPABILITY;
    let s = |p: &mut P, f: super::prm::Fld, v: u32| f.at(at).set(p, v);
    // "we limit the size of the pkey table to 128 entries for now"
    // (to_fw_pkey_sz(dev, 128) == 0)
    s(input, cap::PKEY_TABLE_SIZE, 0);
    s(
        input,
        cap::LOG_MAX_QP,
        u32::from(host.log_max_qp.min(max.log_max_qp)),
    );
    // "disable cmdif checksum"
    s(input, cap::CMDIF_CHECKSUM, 0);
    // "Enable 4K UAR only when HCA supports it and page size is bigger than 4K."
    if max.uar_4k && host.page_shift > 12 {
        s(input, cap::UAR_4K, 1);
    }
    s(
        input,
        cap::LOG_UAR_PAGE_SZ,
        u32::from(host.page_shift.saturating_sub(12)),
    );
    if max.cache_line_128byte {
        s(
            input,
            cap::CACHE_LINE_128BYTE,
            u32::from(host.cache_line >= 128),
        );
    }
    if max.dct {
        s(input, cap::DCT, 1);
    }
    if max.release_all_pages {
        s(input, cap::RELEASE_ALL_PAGES, 1);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec;

    #[test]
    fn edits_follow_handle_hca_cap() {
        let mut b = vec![0u8; hca_cap::LEN];
        let at = hca_cap::CAPABILITY;
        cap::PKEY_TABLE_SIZE.at(at).set(b.as_mut_slice(), 5);
        cap::CMDIF_CHECKSUM.at(at).set(b.as_mut_slice(), 3);
        let max = HcaCaps {
            log_max_qp: 24,
            cache_line_128byte: true,
            ..HcaCaps::default()
        };
        let host = HostCaps {
            page_shift: 12,
            cache_line: 64,
            log_max_qp: 18,
        };
        apply_linux_edits(b.as_mut_slice(), &max, host);
        let caps = HcaCaps::read(b.as_slice());
        assert_eq!(caps.pkey_table_size, 0);
        assert_eq!(caps.cmdif_checksum, 0);
        assert_eq!(caps.log_max_qp, 18);
        assert!(!caps.cache_line_128byte && !caps.uar_4k);
        assert_eq!(caps.log_uar_page_sz, 0);
    }
}
