//! Capability discovery (List Function/Device Capabilities, `0x000A` /
//! `0x000B`; Linux `ice_common.c` `ice_parse_common_caps()`,
//! `ice_parse_func_caps()`, `ice_parse_dev_caps()`,
//! `ice_recalc_port_limited_caps()`; `struct libie_aqc_list_caps_elem`).
//!
//! The response is an array of 32-byte elements: a capability id, a
//! version, and three numbers whose meaning depends on the id. The parsers
//! read them one at a time through [`ByteSource`], so the response can be
//! decoded straight out of the DMA buffer it arrived in.

use hw::ByteSource;

/// Bytes per element (`sizeof(struct libie_aqc_list_caps_elem)`).
pub const ELEM_SIZE: usize = 32;

/// Capability ids (`LIBIE_AQC_CAPS_*`).
pub mod id {
    /// Switching mode.
    pub const SWITCH_MODE: u16 = 0x0001;
    /// Manageability mode.
    pub const MNG_MODE: u16 = 0x0002;
    /// Bitmap of valid PFs.
    pub const VALID_FUNCTIONS: u16 = 0x0005;
    /// SR-IOV.
    pub const SRIOV: u16 = 0x0012;
    /// VFs.
    pub const VF: u16 = 0x0013;
    /// VSIs.
    pub const VSI: u16 = 0x0017;
    /// DCB.
    pub const DCB: u16 = 0x0018;
    /// RSS table.
    pub const RSS: u16 = 0x0040;
    /// Rx queues.
    pub const RXQS: u16 = 0x0041;
    /// Tx queues.
    pub const TXQS: u16 = 0x0042;
    /// MSI-X vectors.
    pub const MSIX: u16 = 0x0043;
    /// Flow director.
    pub const FD: u16 = 0x0045;
    /// IEEE 1588.
    pub const PTP: u16 = 0x0046;
    /// Largest MTU.
    pub const MAX_MTU: u16 = 0x0047;
    /// An NVM update is pending.
    pub const PENDING_NVM_VER: u16 = 0x0049;
    /// An option ROM update is pending.
    pub const PENDING_OROM_VER: u16 = 0x004B;
    /// A netlist update is pending.
    pub const PENDING_NET_VER: u16 = 0x004D;
    /// RDMA.
    pub const RDMA: u16 = 0x0051;
    /// PCIe reset avoidance.
    pub const PCIE_RESET_AVOIDANCE: u16 = 0x0076;
    /// Post-update reset restriction.
    pub const POST_UPDATE_RESET_RESTRICT: u16 = 0x0077;
    /// NVM management.
    pub const NVM_MGMT: u16 = 0x0080;
    /// Tx scheduler topology compatibility mode.
    pub const TX_SCHED_TOPO_COMP_MODE: u16 = 0x0085;
}

/// `ICE_MAX_VSI`: what `ice_parse_vsi_func_caps()` divides among PFs.
pub const MAX_VSI: u32 = 768;
/// `ICE_NVM_MGMT_UNIFIED_UPD_SUPPORT`.
pub const NVM_MGMT_UNIFIED_UPD_SUPPORT: u32 = 1 << 3;

/// One element (`struct libie_aqc_list_caps_elem`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Elem {
    /// Capability id.
    pub cap: u16,
    /// Major version.
    pub major_ver: u8,
    /// Minor version.
    pub minor_ver: u8,
    /// How many of the resource.
    pub number: u32,
    /// Logical id.
    pub logical_id: u32,
    /// Physical id.
    pub phys_id: u32,
}

impl Elem {
    /// Element `i` of a response.
    #[must_use]
    pub fn read<S: ByteSource + ?Sized>(src: &S, i: usize) -> Self {
        let o = i * ELEM_SIZE;
        Self {
            cap: src.u16_at(o),
            major_ver: src.u8_at(o + 2),
            minor_ver: src.u8_at(o + 3),
            number: src.u32_at(o + 4),
            logical_id: src.u32_at(o + 8),
            phys_id: src.u32_at(o + 12),
        }
    }

    /// The 32 wire bytes (models).
    #[must_use]
    pub fn encode(&self) -> [u8; ELEM_SIZE] {
        let mut b = [0u8; ELEM_SIZE];
        b[0..2].copy_from_slice(&self.cap.to_le_bytes());
        b[2] = self.major_ver;
        b[3] = self.minor_ver;
        b[4..8].copy_from_slice(&self.number.to_le_bytes());
        b[8..12].copy_from_slice(&self.logical_id.to_le_bytes());
        b[12..16].copy_from_slice(&self.phys_id.to_le_bytes());
        b
    }
}

/// `struct ice_hw_common_caps`: what both lists report.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct CommonCaps {
    /// Bitmap of valid PFs.
    pub valid_functions: u32,
    /// SR-IOV 1.1.
    pub sr_iov_1_1: bool,
    /// DCB.
    pub dcb: bool,
    /// Active TC bitmap.
    pub active_tc_bitmap: u32,
    /// Largest TC count.
    pub maxtc: u32,
    /// RSS table size.
    pub rss_table_size: u32,
    /// RSS table entry width.
    pub rss_table_entry_width: u32,
    /// Rx queues.
    pub num_rxq: u32,
    /// First Rx queue (absolute).
    pub rxq_first_id: u32,
    /// Tx queues.
    pub num_txq: u32,
    /// First Tx queue (absolute).
    pub txq_first_id: u32,
    /// MSI-X vectors.
    pub num_msix_vectors: u32,
    /// First MSI-X vector (absolute).
    pub msix_vector_first_id: u32,
    /// Largest MTU.
    pub max_mtu: u32,
    /// An NVM update is pending.
    pub nvm_update_pending_nvm: bool,
    /// An option ROM update is pending.
    pub nvm_update_pending_orom: bool,
    /// A netlist update is pending.
    pub nvm_update_pending_netlist: bool,
    /// Unified NVM update.
    pub nvm_unified_update: bool,
    /// RDMA.
    pub rdma: bool,
    /// PCIe reset avoidance.
    pub pcie_reset_avoidance: bool,
    /// Post-update reset restriction.
    pub reset_restrict_support: bool,
    /// Tx scheduler topology compatibility mode.
    pub tx_sched_topo_comp_mode_en: bool,
}

impl CommonCaps {
    /// `ice_parse_common_caps()`: fold one element in; `false` if it is not
    /// a common capability.
    pub fn parse(&mut self, e: &Elem) -> bool {
        match e.cap {
            id::VALID_FUNCTIONS => self.valid_functions = e.number,
            id::SRIOV => self.sr_iov_1_1 = e.number == 1,
            id::DCB => {
                self.dcb = e.number == 1;
                self.active_tc_bitmap = e.logical_id;
                self.maxtc = e.phys_id;
            }
            id::RSS => {
                self.rss_table_size = e.number;
                self.rss_table_entry_width = e.logical_id;
            }
            id::RXQS => {
                self.num_rxq = e.number;
                self.rxq_first_id = e.phys_id;
            }
            id::TXQS => {
                self.num_txq = e.number;
                self.txq_first_id = e.phys_id;
            }
            id::MSIX => {
                self.num_msix_vectors = e.number;
                self.msix_vector_first_id = e.phys_id;
            }
            id::PENDING_NVM_VER => self.nvm_update_pending_nvm = true,
            id::PENDING_OROM_VER => self.nvm_update_pending_orom = true,
            id::PENDING_NET_VER => self.nvm_update_pending_netlist = true,
            id::NVM_MGMT => {
                self.nvm_unified_update = e.number & NVM_MGMT_UNIFIED_UPD_SUPPORT != 0;
            }
            // linux: only with CONFIG_INFINIBAND_IRDMA; the RDMA driver is
            // not ours, so RDMA stays off.
            id::RDMA => self.rdma = false,
            id::MAX_MTU => self.max_mtu = e.number,
            id::PCIE_RESET_AVOIDANCE => self.pcie_reset_avoidance = e.number > 0,
            id::POST_UPDATE_RESET_RESTRICT => self.reset_restrict_support = e.number == 1,
            id::TX_SCHED_TOPO_COMP_MODE => self.tx_sched_topo_comp_mode_en = e.number == 1,
            _ => return false,
        }
        true
    }

    /// `ice_recalc_port_limited_caps()`: more than four functions means at
    /// most four TCs per port and no RDMA.
    pub fn recalc_port_limited(&mut self, num_funcs: u32) {
        if num_funcs > 4 {
            self.maxtc = 4;
            self.rdma = false;
        }
    }
}

/// `struct ice_hw_dev_caps`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct DevCaps {
    /// The common part.
    pub common: CommonCaps,
    /// VFs exposed.
    pub num_vfs_exposed: u32,
    /// VSIs allocated to the host.
    pub num_vsi_allocd_to_host: u32,
    /// Functions (`hweight32(valid_functions)`).
    pub num_funcs: u32,
}

impl DevCaps {
    /// `ice_parse_dev_caps()` over `count` elements of `src` (clamped to
    /// the elements `src` holds).
    #[must_use]
    pub fn parse<S: ByteSource + ?Sized>(src: &S, count: u32) -> Self {
        let mut d = Self::default();
        for i in 0..elems_in(src, count) {
            let e = Elem::read(src, i);
            d.common.parse(&e);
            match e.cap {
                id::VALID_FUNCTIONS => d.num_funcs = e.number.count_ones(),
                id::VF => d.num_vfs_exposed = e.number,
                id::VSI => d.num_vsi_allocd_to_host = e.number,
                _ => {}
            }
        }
        d.common.recalc_port_limited(d.num_funcs);
        d
    }
}

/// `struct ice_hw_func_caps`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FuncCaps {
    /// The common part.
    pub common: CommonCaps,
    /// VFs allocated to this PF.
    pub num_allocd_vfs: u32,
    /// First VF id.
    pub vf_base_id: u32,
    /// VSIs guaranteed to this PF (`ice_get_num_per_func(hw, ICE_MAX_VSI)`).
    pub guar_num_vsi: u32,
}

impl FuncCaps {
    /// `ice_parse_func_caps()`; `dev` are the device capabilities parsed
    /// before ("This assumes device capabilities are always scanned before
    /// function capabilities").
    #[must_use]
    pub fn parse<S: ByteSource + ?Sized>(src: &S, count: u32, dev: &DevCaps) -> Self {
        let mut f = Self::default();
        for i in 0..elems_in(src, count) {
            let e = Elem::read(src, i);
            f.common.parse(&e);
            match e.cap {
                id::VF => {
                    f.num_allocd_vfs = e.number;
                    f.vf_base_id = e.logical_id;
                }
                id::VSI => f.guar_num_vsi = num_per_func(dev.common.valid_functions, MAX_VSI),
                _ => {}
            }
        }
        f.common.recalc_port_limited(dev.num_funcs);
        f
    }
}

/// `ice_get_num_per_func()`: `max` split among the valid functions (the
/// low eight bits of the bitmap); 0 if none.
#[must_use]
pub const fn num_per_func(valid_functions: u32, max: u32) -> u32 {
    let funcs = (valid_functions & 0xFF).count_ones();
    match max.checked_div(funcs) {
        Some(n) => n,
        None => 0,
    }
}

/// `ice_func_id_to_logical_id()`: the PFs below `pf_id` in the bitmap.
#[must_use]
pub const fn logical_pf_id(valid_functions: u32, pf_id: u8) -> u8 {
    if pf_id >= 32 {
        return valid_functions.count_ones() as u8;
    }
    (valid_functions & ((1u32 << pf_id) - 1)).count_ones() as u8
}

/// How many elements of a `count`-element response `src` can hold.
#[must_use]
pub fn elems_in<S: ByteSource + ?Sized>(src: &S, count: u32) -> usize {
    (count as usize).min(src.len() / ELEM_SIZE)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    fn response(elems: &[Elem]) -> Vec<u8> {
        elems.iter().flat_map(Elem::encode).collect()
    }

    #[test]
    fn e810_like_lists_parse() {
        let dev = response(&[
            Elem {
                cap: id::VALID_FUNCTIONS,
                number: 0b1111,
                ..Elem::default()
            },
            Elem {
                cap: id::RXQS,
                number: 2048,
                ..Elem::default()
            },
            Elem {
                cap: id::VSI,
                number: 768,
                ..Elem::default()
            },
            Elem {
                cap: id::DCB,
                number: 1,
                logical_id: 1,
                phys_id: 8,
                ..Elem::default()
            },
        ]);
        let d = DevCaps::parse(&dev[..], 4);
        assert_eq!(
            (d.num_funcs, d.common.num_rxq, d.common.maxtc),
            (4, 2048, 8)
        );
        let func = response(&[
            Elem {
                cap: id::RXQS,
                number: 256,
                phys_id: 512,
                ..Elem::default()
            },
            Elem {
                cap: id::TXQS,
                number: 256,
                phys_id: 512,
                ..Elem::default()
            },
            Elem {
                cap: id::MSIX,
                number: 64,
                phys_id: 128,
                ..Elem::default()
            },
            Elem {
                cap: id::VSI,
                number: 1,
                ..Elem::default()
            },
            Elem {
                cap: id::MAX_MTU,
                number: 9702,
                ..Elem::default()
            },
            Elem {
                cap: 0x7777,
                number: 9,
                ..Elem::default()
            },
        ]);
        let f = FuncCaps::parse(&func[..], 6, &d);
        assert_eq!((f.common.num_txq, f.common.txq_first_id), (256, 512));
        assert_eq!(
            (f.common.num_msix_vectors, f.common.msix_vector_first_id),
            (64, 128)
        );
        assert_eq!(f.guar_num_vsi, 768 / 4);
        assert_eq!(f.common.max_mtu, 9702);
        assert_eq!(logical_pf_id(0b1011, 3), 2);
    }

    #[test]
    fn eight_functions_limit_tcs() {
        let dev = response(&[
            Elem {
                cap: id::DCB,
                number: 1,
                phys_id: 8,
                ..Elem::default()
            },
            Elem {
                cap: id::VALID_FUNCTIONS,
                number: 0xFF,
                ..Elem::default()
            },
        ]);
        assert_eq!(DevCaps::parse(&dev[..], 2).common.maxtc, 4);
    }

    proptest! {
        #[test]
        fn elems_roundtrip(cap: u16, maj: u8, min: u8, n: u32, l: u32, p: u32) {
            let e = Elem { cap, major_ver: maj, minor_ver: min, number: n, logical_id: l, phys_id: p };
            prop_assert_eq!(Elem::read(&e.encode()[..], 0), e);
        }

        /// A count beyond the buffer never reads past it.
        #[test]
        fn count_is_clamped(bytes in proptest::collection::vec(any::<u8>(), 0..300), count: u32) {
            let d = DevCaps::parse(&bytes[..], count);
            let _ = FuncCaps::parse(&bytes[..], count, &d);
            prop_assert!(elems_in(&bytes[..], count) * ELEM_SIZE <= bytes.len());
        }

        #[test]
        fn logical_id_counts_lower_functions(bm: u32, pf in 0u8..32) {
            let model = (0..pf).filter(|i| bm >> i & 1 == 1).count() as u8;
            prop_assert_eq!(logical_pf_id(bm, pf), model);
        }
    }
}
