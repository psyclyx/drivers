//! Capability records (List Function/Device Capabilities, `0x000A` /
//! `0x000B`; `struct libie_aqc_list_caps`, `struct
//! libie_aqc_list_caps_elem`; Linux `i40e_aq_discover_capabilities()`,
//! `ice_aq_list_caps()`).
//!
//! The response is an array of 32-byte records: a capability id, a
//! version, and three numbers whose meaning depends on the id. [`Elem`]
//! reads one through [`ByteSource`], so a response is decoded straight out
//! of the DMA buffer it arrived in. What each driver keeps from them
//! (`struct i40e_hw_capabilities`, `struct ice_hw_func_caps`) is its own.

use hw::ByteSource;

use crate::desc::Desc;

/// Bytes per record (`sizeof(struct libie_aqc_list_caps_elem)`).
pub const ELEM_SIZE: usize = 32;

/// Capability ids (`LIBIE_AQC_CAPS_*`).
pub mod id {
    /// Switching mode.
    pub const SWITCH_MODE: u16 = 0x0001;
    /// Manageability mode.
    pub const MNG_MODE: u16 = 0x0002;
    /// NPAR active (i40e).
    pub const NPAR_ACTIVE: u16 = 0x0003;
    /// Bitmap of valid PFs.
    pub const VALID_FUNCTIONS: u16 = 0x0005;
    /// SR-IOV.
    pub const SRIOV: u16 = 0x0012;
    /// VFs.
    pub const VF: u16 = 0x0013;
    /// VMDq (i40e).
    pub const VMDQ: u16 = 0x0014;
    /// VSIs.
    pub const VSI: u16 = 0x0017;
    /// DCB.
    pub const DCB: u16 = 0x0018;
    /// FCoE (i40e).
    pub const FCOE: u16 = 0x0021;
    /// iSCSI (i40e).
    pub const ISCSI: u16 = 0x0022;
    /// RSS table.
    pub const RSS: u16 = 0x0040;
    /// Rx queues.
    pub const RXQS: u16 = 0x0041;
    /// Tx queues.
    pub const TXQS: u16 = 0x0042;
    /// MSI-X vectors.
    pub const MSIX: u16 = 0x0043;
    /// VF MSI-X vectors (i40e).
    pub const VF_MSIX: u16 = 0x0044;
    /// Flow director.
    pub const FD: u16 = 0x0045;
    /// IEEE 1588 (`LIBIE_AQC_CAPS_1588`).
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
    /// Flex-10 (i40e).
    pub const FLEX10: u16 = 0x00F1;
}

/// One record (`struct libie_aqc_list_caps_elem`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Elem {
    /// Capability id ([`id`]).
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
    /// Record `i` of a response.
    #[inline]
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

/// How many records of a `count`-record response `src` holds.
#[inline]
#[must_use]
pub fn elems_in<S: ByteSource + ?Sized>(src: &S, count: u32) -> usize {
    (count as usize).min(src.len() / ELEM_SIZE)
}

/// List capabilities (`opcode`: [`LIST_FUNC_CAPS`](crate::opc::LIST_FUNC_CAPS)
/// or [`LIST_DEV_CAPS`](crate::opc::LIST_DEV_CAPS)) into a buffer of `len`
/// bytes.
#[inline]
#[must_use]
pub const fn list(opcode: u16, len: u16) -> Desc {
    Desc::indirect(opcode, len, false)
}

/// Records in a list-capabilities response (`cmd->count`).
#[inline]
#[must_use]
pub const fn count(d: &Desc) -> u32 {
    d.p32(4)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    proptest! {
        #[test]
        fn records_round_trip(cap: u16, major_ver: u8, minor_ver: u8, number: u32, logical_id: u32, phys_id: u32, at in 0usize..4) {
            let e = Elem { cap, major_ver, minor_ver, number, logical_id, phys_id };
            let mut buf = [0u8; 4 * ELEM_SIZE];
            buf[at * ELEM_SIZE..(at + 1) * ELEM_SIZE].copy_from_slice(&e.encode());
            prop_assert_eq!(Elem::read(&buf[..], at), e);
        }

        #[test]
        fn elems_in_never_reads_past_the_buffer(len in 0usize..512, count: u32) {
            let bytes = std::vec![0u8; len];
            prop_assert!(elems_in(&bytes[..], count) * ELEM_SIZE <= bytes.len());
            prop_assert!(elems_in(&bytes[..], count) as u64 <= u64::from(count));
        }
    }

    #[test]
    fn list_commands_are_indirect_reads() {
        let d = list(crate::opc::LIST_DEV_CAPS, 4096);
        assert_eq!(d.datalen, 4096);
        assert!(d.flags.is_set(crate::desc::AqFlags::BUF));
        assert!(!d.flags.is_set(crate::desc::AqFlags::RD));
        assert_eq!(count(&d.with_p32(4, 9)), 9);
    }
}
