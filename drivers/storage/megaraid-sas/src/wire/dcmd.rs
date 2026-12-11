//! DCMD opcodes and the structures they return (`megaraid_sas.h`:
//! `struct megasas_ctrl_info`, `MR_LD_LIST`, `MR_LD_TARGETID_LIST`,
//! `MR_PD_LIST`), decoded field by field through [`ByteSource`].

use hw::ByteSource;

/// `MR_DCMD_CTRL_GET_INFO`.
pub const MR_DCMD_CTRL_GET_INFO: u32 = 0x0101_0000;
/// `MR_DCMD_LD_GET_LIST`.
pub const MR_DCMD_LD_GET_LIST: u32 = 0x0301_0000;
/// `MR_DCMD_LD_LIST_QUERY`.
pub const MR_DCMD_LD_LIST_QUERY: u32 = 0x0301_0100;
/// `MR_DCMD_PD_LIST_QUERY`.
pub const MR_DCMD_PD_LIST_QUERY: u32 = 0x0201_0100;
/// `MR_DCMD_CTRL_CACHE_FLUSH`.
pub const MR_DCMD_CTRL_CACHE_FLUSH: u32 = 0x0110_1000;
/// `MR_DCMD_CTRL_SHUTDOWN`.
pub const MR_DCMD_CTRL_SHUTDOWN: u32 = 0x0105_0000;
/// `MR_DCMD_HIBERNATE_SHUTDOWN`.
pub const MR_DCMD_HIBERNATE_SHUTDOWN: u32 = 0x0106_0000;
/// `MR_DCMD_CTRL_EVENT_GET_INFO`.
pub const MR_DCMD_CTRL_EVENT_GET_INFO: u32 = 0x0104_0100;
/// `MR_DCMD_CTRL_EVENT_WAIT`.
pub const MR_DCMD_CTRL_EVENT_WAIT: u32 = 0x0104_0500;

/// `MR_FLUSH_CTRL_CACHE`.
pub const MR_FLUSH_CTRL_CACHE: u8 = 0x01;
/// `MR_FLUSH_DISK_CACHE`.
pub const MR_FLUSH_DISK_CACHE: u8 = 0x02;
/// `MR_PD_QUERY_TYPE_EXPOSED_TO_HOST`.
pub const MR_PD_QUERY_TYPE_EXPOSED_TO_HOST: u8 = 5;
/// `MR_LD_QUERY_TYPE_EXPOSED_TO_HOST`.
pub const MR_LD_QUERY_TYPE_EXPOSED_TO_HOST: u8 = 1;
/// `MR_PD_STATE_SYSTEM`: what Linux records for an exposed PD.
pub const MR_PD_STATE_SYSTEM: u8 = 0x40;

/// `MAX_LOGICAL_DRIVES_EXT`.
pub const MAX_LOGICAL_DRIVES_EXT: usize = 256;
/// `MAX_LOGICAL_DRIVES` (legacy firmware's `fw_supported_vd_count`).
pub const MAX_LOGICAL_DRIVES: u32 = 64;
/// `MEGASAS_MAX_PD_CHANNELS * MEGASAS_MAX_DEV_PER_CHANNEL`.
pub const MEGASAS_MAX_PD: usize = 2 * 128;

/// `sizeof(struct megasas_ctrl_info)`.
pub const CTRL_INFO_SIZE: usize = 0x950;
/// `sizeof(struct MR_LD_LIST)`.
pub const LD_LIST_SIZE: usize = 8 + MAX_LOGICAL_DRIVES_EXT * 16;
/// `sizeof(struct MR_LD_TARGETID_LIST)`.
pub const LD_TARGETID_LIST_SIZE: usize = 11 + MAX_LOGICAL_DRIVES_EXT;
/// `sizeof(struct MR_PD_ADDRESS)`.
pub const PD_ADDRESS_SIZE: usize = 24;
/// `MEGASAS_MAX_PD * sizeof(struct MR_PD_LIST)` (what Linux asks for).
pub const PD_LIST_SIZE: usize = MEGASAS_MAX_PD * (8 + PD_ADDRESS_SIZE);

/// The `megasas_ctrl_info` fields the driver and its caller use.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CtrlInfo {
    /// `pci.vendor_id`, `pci.device_id`, `pci.sub_vendor_id`, `pci.sub_device_id`.
    pub pci: [u16; 4],
    /// `max_lds`.
    pub max_lds: u8,
    /// `product_name` (NUL padded).
    pub product_name: [u8; 80],
    /// `serial_no`.
    pub serial_no: [u8; 32],
    /// `max_concurrent_cmds`.
    pub max_concurrent_cmds: u16,
    /// `max_sge_count`.
    pub max_sge_count: u16,
    /// `max_request_size` (sectors).
    pub max_request_size: u32,
    /// `ld_present_count`.
    pub ld_present_count: u16,
    /// `pd_present_count`.
    pub pd_present_count: u16,
    /// `memory_size` (MB): zero means an iMR (`instance->is_imr`).
    pub memory_size: u16,
    /// `max_strips_per_io`.
    pub max_strips_per_io: u16,
    /// `stripe_sz_ops.min` (log2 sectors per strip).
    pub stripe_sz_min: u8,
    /// `properties.OnOffProperties.disableOnlineCtrlReset`.
    pub disable_online_ctrl_reset: bool,
    /// `properties.on_off_properties2.enable_fw_dev_list`.
    pub enable_fw_dev_list: bool,
    /// `package_version`.
    pub package_version: [u8; 0x60],
    /// `TaskAbortTO` (s).
    pub task_abort_tmo: u8,
    /// `MaxResetTO` (s).
    pub max_reset_tmo: u8,
}

/// Offsets inside `megasas_ctrl_info`.
pub mod ctrl_off {
    /// `pci`.
    pub const PCI: usize = 0x000;
    /// `max_lds`.
    pub const MAX_LDS: usize = 0x53f;
    /// `product_name`.
    pub const PRODUCT_NAME: usize = 0x540;
    /// `serial_no`.
    pub const SERIAL_NO: usize = 0x590;
    /// `max_concurrent_cmds`.
    pub const MAX_CONCURRENT_CMDS: usize = 0x5b8;
    /// `max_sge_count`.
    pub const MAX_SGE_COUNT: usize = 0x5ba;
    /// `max_request_size`.
    pub const MAX_REQUEST_SIZE: usize = 0x5bc;
    /// `ld_present_count`.
    pub const LD_PRESENT_COUNT: usize = 0x5c0;
    /// `pd_present_count`.
    pub const PD_PRESENT_COUNT: usize = 0x5c6;
    /// `memory_size`.
    pub const MEMORY_SIZE: usize = 0x5d0;
    /// `max_strips_per_io`.
    pub const MAX_STRIPS_PER_IO: usize = 0x5da;
    /// `stripe_sz_ops.min`.
    pub const STRIPE_SZ_MIN: usize = 0x5e8;
    /// `properties.OnOffProperties` (bit 10: `disableOnlineCtrlReset`).
    pub const ON_OFF_PROPERTIES: usize = 0x620;
    /// `properties.on_off_properties2` (bit 6: `enable_fw_dev_list`).
    pub const ON_OFF_PROPERTIES2: usize = 0x624;
    /// `package_version`.
    pub const PACKAGE_VERSION: usize = 0x640;
    /// `TaskAbortTO`.
    pub const TASK_ABORT_TO: usize = 0x94b;
    /// `MaxResetTO`.
    pub const MAX_RESET_TO: usize = 0x94c;
}

impl CtrlInfo {
    /// Decode; `b` must hold [`CTRL_INFO_SIZE`] bytes.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Self {
        use ctrl_off as o;
        let onoff = b.u32_at(o::ON_OFF_PROPERTIES);
        let onoff2 = b.u16_at(o::ON_OFF_PROPERTIES2);
        Self {
            pci: [
                b.u16_at(o::PCI),
                b.u16_at(o::PCI + 2),
                b.u16_at(o::PCI + 4),
                b.u16_at(o::PCI + 6),
            ],
            max_lds: b.u8_at(o::MAX_LDS),
            product_name: b.array_at(o::PRODUCT_NAME),
            serial_no: b.array_at(o::SERIAL_NO),
            max_concurrent_cmds: b.u16_at(o::MAX_CONCURRENT_CMDS),
            max_sge_count: b.u16_at(o::MAX_SGE_COUNT),
            max_request_size: b.u32_at(o::MAX_REQUEST_SIZE),
            ld_present_count: b.u16_at(o::LD_PRESENT_COUNT),
            pd_present_count: b.u16_at(o::PD_PRESENT_COUNT),
            memory_size: b.u16_at(o::MEMORY_SIZE),
            max_strips_per_io: b.u16_at(o::MAX_STRIPS_PER_IO),
            stripe_sz_min: b.u8_at(o::STRIPE_SZ_MIN),
            disable_online_ctrl_reset: onoff & (1 << 10) != 0,
            enable_fw_dev_list: onoff2 & (1 << 6) != 0,
            package_version: b.array_at(o::PACKAGE_VERSION),
            task_abort_tmo: b.u8_at(o::TASK_ABORT_TO),
            max_reset_tmo: b.u8_at(o::MAX_RESET_TO),
        }
    }

    /// `megasas_init_fw()`'s `tmp_sectors`: `min((1 << stripe_sz_ops.min)
    /// times max_strips_per_io, max_request_size)`; zero on firmware older
    /// than version 30, which did not report the first.
    #[must_use]
    pub const fn max_sectors_limit(&self) -> u32 {
        let a = (1u64 << (self.stripe_sz_min & 31)) * self.max_strips_per_io as u64;
        let b = self.max_request_size as u64;
        (if a < b { a } else { b }) as u32
    }

    /// `instance->is_imr`: no cache memory.
    #[must_use]
    pub const fn is_imr(&self) -> bool {
        self.memory_size == 0
    }

    /// The product name up to its NUL, as bytes.
    #[must_use]
    pub fn product(&self) -> &[u8] {
        nul_terminated(&self.product_name)
    }
}

/// `max_sectors_per_req` (`megasas_init_fw()`): `max_num_sge *
/// SGE_BUFFER_SIZE / 512`, lowered to the controller info limit when that
/// is non-zero.
#[must_use]
pub const fn max_sectors_per_req(max_num_sge: u8, limit: u32) -> u32 {
    let by_sge = max_num_sge as u32 * 4096 / 512;
    if limit != 0 && by_sge > limit {
        limit
    } else {
        by_sge
    }
}

/// The bytes of `b` before its first NUL.
#[must_use]
pub fn nul_terminated(b: &[u8]) -> &[u8] {
    let n = b.iter().position(|&c| c == 0).unwrap_or(b.len());
    &b[..n]
}

/// A set of target ids (Linux's `ld_ids[]`, `pd_list[]` presence), one
/// bit per id 0..=255.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct TargetSet(pub [u64; 4]);

impl TargetSet {
    /// The empty set.
    pub const EMPTY: Self = Self([0; 4]);
    /// Add `id`.
    #[inline]
    pub fn insert(&mut self, id: u8) {
        self.0[usize::from(id >> 6)] |= 1 << (id & 63);
    }
    /// Is `id` present?
    #[inline]
    #[must_use]
    pub const fn contains(&self, id: u8) -> bool {
        self.0[(id >> 6) as usize] & (1 << (id & 63)) != 0
    }
    /// How many ids.
    #[must_use]
    pub const fn len(&self) -> u32 {
        self.0[0].count_ones()
            + self.0[1].count_ones()
            + self.0[2].count_ones()
            + self.0[3].count_ones()
    }
    /// Empty?
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len() == 0
    }
    /// The ids, ascending.
    pub fn iter(&self) -> impl Iterator<Item = u8> + '_ {
        (0..=255u8).filter(|&i| self.contains(i))
    }
}

/// `megasas_ld_list_query()`'s `DCMD_SUCCESS` arm over an
/// `MR_LD_TARGETID_LIST`: `None` if `count` exceeds `max` (Linux leaves
/// `ld_ids` untouched then).
#[must_use]
pub fn ld_targetid_list<B: ByteSource + ?Sized>(b: &B, max: u32) -> Option<TargetSet> {
    let count = b.u32_at(4);
    if count > max {
        return None;
    }
    let mut s = TargetSet::EMPTY;
    let room = b.len().saturating_sub(11);
    for i in 0..(count as usize).min(room) {
        s.insert(b.u8_at(11 + i));
    }
    Some(s)
}

/// `megasas_get_ld_list()`'s `DCMD_SUCCESS` arm over an `MR_LD_LIST`:
/// every listed drive whose `state` is non-zero. `None` if `ldCount`
/// exceeds `max`.
#[must_use]
pub fn ld_list<B: ByteSource + ?Sized>(b: &B, max: u32) -> Option<TargetSet> {
    let count = b.u32_at(0);
    if count > max {
        return None;
    }
    let mut s = TargetSet::EMPTY;
    let room = b.len().saturating_sub(8) / 16;
    for i in 0..(count as usize).min(room) {
        let e = 8 + i * 16;
        if b.u8_at(e + 4) != 0 {
            s.insert(b.u8_at(e));
        }
    }
    Some(s)
}

/// One `MR_PD_ADDRESS`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PdAddress {
    /// `deviceId`: the target id of a system PD.
    pub device_id: u16,
    /// `enclDeviceId`.
    pub encl_device_id: u16,
    /// `scsiDevType`.
    pub scsi_dev_type: u8,
    /// `sasAddr[0]`.
    pub sas_addr: u64,
}

/// The entries of an `MR_PD_LIST` (`megasas_get_pd_list()`). `None` if
/// `count` exceeds `MEGASAS_MAX_PD`.
pub fn pd_list<B: ByteSource + ?Sized>(b: &B) -> Option<impl Iterator<Item = PdAddress> + '_> {
    let count = b.u32_at(4) as usize;
    if count > MEGASAS_MAX_PD {
        return None;
    }
    let room = b.len().saturating_sub(8) / PD_ADDRESS_SIZE;
    Some((0..count.min(room)).map(move |i| {
        let e = 8 + i * PD_ADDRESS_SIZE;
        PdAddress {
            device_id: b.u16_at(e),
            encl_device_id: b.u16_at(e + 2),
            scsi_dev_type: b.u8_at(e + 6),
            sas_addr: b.u64_at(e + 8),
        }
    }))
}

/// The system PDs' target ids of an `MR_PD_LIST` (ids above 255 are not
/// addressable by an MFI pass-through frame's `target_id`).
#[must_use]
pub fn pd_targets<B: ByteSource + ?Sized>(b: &B) -> Option<TargetSet> {
    let mut s = TargetSet::EMPTY;
    for pd in pd_list(b)? {
        if let Ok(id) = u8::try_from(pd.device_id) {
            s.insert(id);
        }
    }
    Some(s)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec;
    use std::vec::Vec;

    #[test]
    fn sizes_match_linux() {
        assert_eq!(CTRL_INFO_SIZE, 2384);
        assert_eq!(LD_LIST_SIZE, 4104);
        assert_eq!(LD_TARGETID_LIST_SIZE, 267);
        assert_eq!(PD_LIST_SIZE, 8192);
    }

    #[test]
    fn ctrl_info_fields() {
        let mut b = vec![0u8; CTRL_INFO_SIZE];
        b[0..2].copy_from_slice(&0x1000u16.to_le_bytes());
        b[ctrl_off::PRODUCT_NAME..ctrl_off::PRODUCT_NAME + 4].copy_from_slice(b"QEMU");
        b[ctrl_off::MAX_STRIPS_PER_IO..ctrl_off::MAX_STRIPS_PER_IO + 2]
            .copy_from_slice(&42u16.to_le_bytes());
        b[ctrl_off::STRIPE_SZ_MIN] = 3;
        b[ctrl_off::MAX_REQUEST_SIZE..ctrl_off::MAX_REQUEST_SIZE + 4]
            .copy_from_slice(&1000u32.to_le_bytes());
        b[ctrl_off::ON_OFF_PROPERTIES + 1] = 0x04;
        b[ctrl_off::MAX_RESET_TO] = 9;
        let c = CtrlInfo::parse(&b[..]);
        assert_eq!(c.pci[0], 0x1000);
        assert_eq!(c.product(), b"QEMU");
        assert_eq!(c.max_sectors_limit(), 336);
        assert!(c.disable_online_ctrl_reset);
        assert!(c.is_imr());
        assert_eq!(c.max_reset_tmo, 9);
        assert_eq!(max_sectors_per_req(80, 336), 336);
        assert_eq!(max_sectors_per_req(80, 0), 640);
    }

    #[test]
    fn lists() {
        let mut q = vec![0u8; LD_TARGETID_LIST_SIZE];
        q[4] = 2;
        q[11] = 0;
        q[12] = 7;
        let s = ld_targetid_list(&q[..], 64).unwrap();
        assert_eq!(s.iter().collect::<Vec<_>>(), [0, 7]);
        q[4] = 65;
        assert!(ld_targetid_list(&q[..], 64).is_none());

        let mut l = vec![0u8; LD_LIST_SIZE];
        l[0] = 2;
        l[8] = 3;
        l[8 + 4] = 3; // optimal
        l[24] = 4; // state 0: not listed
        assert_eq!(ld_list(&l[..], 64).unwrap().iter().collect::<Vec<_>>(), [3]);

        let mut p = vec![0u8; PD_LIST_SIZE];
        p[4] = 1;
        p[8] = 5;
        p[8 + 6] = 0;
        let pds: Vec<_> = pd_list(&p[..]).unwrap().collect();
        assert_eq!(pds.len(), 1);
        assert_eq!(pds[0].device_id, 5);
        assert!(pd_targets(&p[..]).unwrap().contains(5));
    }

    proptest! {
        /// `TargetSet` behaves like a set of `u8`.
        #[test]
        fn target_set_is_a_set(ids in prop::collection::btree_set(any::<u8>(), 0..64)) {
            let mut s = TargetSet::EMPTY;
            for &i in &ids { s.insert(i); }
            prop_assert_eq!(s.len() as usize, ids.len());
            prop_assert_eq!(s.iter().collect::<Vec<_>>(), ids.iter().copied().collect::<Vec<_>>());
        }
    }
}
