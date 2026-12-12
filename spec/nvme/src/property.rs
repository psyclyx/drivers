//! Controller properties (NVMe base spec §3.1.4; Linux `include/linux/nvme.h`
//! `NVME_REG_*`, `NVME_CAP_*`, `NVME_CC_*`, `NVME_CSTS_*`).
//!
//! The properties are the controller's configuration and status: on PCIe
//! they are memory-mapped registers in BAR0 (the PCIe driver's `regs!` map
//! puts these types at these offsets); on a fabrics transport the host
//! reads and writes them with Property Get and Property Set commands
//! ([`crate::fabrics::PropertyGet`], [`crate::fabrics::PropertySet`]).
//! The layouts are the same either way, so both hosts and every model
//! decode them with these types.

use hw::bitfield;

/// Property offsets (`NVME_REG_*`): the PCIe BAR0 offset and the fabrics
/// Property Get/Set `OFST` are the same number.
pub mod offset {
    /// Controller Capabilities, 8 bytes (`NVME_REG_CAP`).
    pub const CAP: u32 = 0x00;
    /// Version, 4 bytes (`NVME_REG_VS`).
    pub const VS: u32 = 0x08;
    /// Controller Configuration, 4 bytes (`NVME_REG_CC`).
    pub const CC: u32 = 0x14;
    /// Controller Status, 4 bytes (`NVME_REG_CSTS`).
    pub const CSTS: u32 = 0x1c;
    /// NVM Subsystem Reset, 4 bytes (`NVME_REG_NSSR`).
    pub const NSSR: u32 = 0x20;
    /// Controller Ready Timeouts, 4 bytes (`NVME_REG_CRTO`).
    pub const CRTO: u32 = 0x68;
}

/// The size of the property at `offset`: 8 bytes for `CAP` (and the PCIe
/// 64-bit queue base registers, which fabrics controllers lack), 4 for the
/// rest. Linux picks `nvmf_reg_read64()` for `NVME_REG_CAP` and
/// `nvmf_reg_read32()` otherwise.
#[must_use]
pub const fn is_64bit(offset: u32) -> bool {
    matches!(offset, offset::CAP | 0x28 | 0x30 | 0x48 | 0x50)
}

/// The value written to `NSSR` ([`offset::NSSR`]) to request an NVM Subsystem Reset
/// (`NVME_SUBSYS_RESET`, ASCII "NVMe").
pub const NSSR_MAGIC: u32 = 0x4E56_4D65;

/// `CC.IOSQES` for 64-byte submission queue entries (`NVME_NVM_IOSQES`).
pub const NVM_IOSQES: u32 = 6;
/// `CC.IOCQES` for 16-byte completion queue entries (`NVME_NVM_IOCQES`).
pub const NVM_IOCQES: u32 = 4;

bitfield! {
    /// Controller Capabilities (CAP), §3.1.3.1.
    pub struct Cap(u64) {
        /// Maximum Queue Entries Supported, 0's based (`NVME_CAP_MQES`).
        MQES: [0..16],
        /// Contiguous Queues Required.
        CQR: [16],
        /// Arbitration Mechanism Supported (bit 0: WRRU, bit 1: vendor).
        AMS: [17..19],
        /// Timeout for `CSTS.RDY` transitions, in 500 ms units (`NVME_CAP_TIMEOUT`).
        TO: [24..32],
        /// Doorbell Stride: doorbells are `4 << DSTRD` bytes apart (`NVME_CAP_STRIDE`).
        DSTRD: [32..36],
        /// NVM Subsystem Reset Supported (`NVME_CAP_NSSRC`).
        NSSRS: [36],
        /// Command Sets Supported: bit 0 NVM, bit 6 "one or more I/O command
        /// sets", bit 7 admin-only (`NVME_CAP_CSS`).
        CSS: [37..45],
        /// Boot Partition Support.
        BPS: [45],
        /// Controller Power Scope.
        CPS: [46..48],
        /// Memory Page Size Minimum, page = `2^(12 + MPSMIN)` (`NVME_CAP_MPSMIN`).
        MPSMIN: [48..52],
        /// Memory Page Size Maximum (`NVME_CAP_MPSMAX`).
        MPSMAX: [52..56],
        /// Persistent Memory Region Supported.
        PMRS: [56],
        /// Controller Memory Buffer Supported (`NVME_CAP_CMBS`).
        CMBS: [57],
        /// NVM Subsystem Shutdown Supported.
        NSSS: [58],
        /// Controller Ready With Media Support (`NVME_CAP_CRMS_CRWMS`).
        CRWMS: [59],
        /// Controller Ready Independent of Media Support (`NVME_CAP_CRMS_CRIMS`).
        CRIMS: [60],
    }
}

/// `CAP.CSS` bit: the NVM command set is supported (`NVME_CAP_CSS_NVM`).
pub const CAP_CSS_NVM: u64 = 1 << 0;
/// `CAP.CSS` bit: one or more I/O command sets selectable via CSI
/// (`NVME_CAP_CSS_CSI`).
pub const CAP_CSS_CSI: u64 = 1 << 6;

impl Cap {
    /// Doorbell stride in bytes, `4 << DSTRD` (Linux `dev->db_stride` is in
    /// dwords: `1 << NVME_CAP_STRIDE(cap)`).
    #[inline]
    #[must_use]
    pub fn doorbell_stride_bytes(self) -> usize {
        4usize << self.get(Cap::DSTRD)
    }
    /// Smallest supported page shift, `12 + MPSMIN`.
    #[inline]
    #[must_use]
    pub fn mps_min_shift(self) -> u8 {
        12 + self.get(Cap::MPSMIN) as u8
    }
    /// Largest supported page shift, `12 + MPSMAX`.
    #[inline]
    #[must_use]
    pub fn mps_max_shift(self) -> u8 {
        12 + self.get(Cap::MPSMAX) as u8
    }
    /// Maximum queue depth in entries (`MQES + 1`).
    #[inline]
    #[must_use]
    pub fn max_queue_entries(self) -> u32 {
        self.get(Cap::MQES) as u32 + 1
    }
}

bitfield! {
    /// Version (VS), §3.1.3.2. Compare with [`version`].
    pub struct Vs(u32) {
        /// Tertiary version.
        TER: [0..8],
        /// Minor version.
        MNR: [8..16],
        /// Major version.
        MJR: [16..32],
    }
}

/// Encode a version as the `VS` register does (`NVME_VS(major, minor, tertiary)`).
#[must_use]
pub const fn version(major: u32, minor: u32, tertiary: u32) -> u32 {
    (major << 16) | (minor << 8) | tertiary
}

bitfield! {
    /// Controller Configuration (CC), §3.1.3.5.
    pub struct Cc(u32) {
        /// Enable (`NVME_CC_ENABLE`).
        EN: [0],
        /// I/O Command Set Selected (`NVME_CC_CSS_*`): 0 NVM, 6 all CSI, 7 admin only.
        CSS: [4..7],
        /// Memory Page Size, page = `2^(12 + MPS)` (`NVME_CC_MPS_SHIFT`).
        MPS: [7..11],
        /// Arbitration Mechanism Selected: 0 round robin, 1 WRRU, 7 vendor.
        AMS: [11..14],
        /// Shutdown Notification: 0 none, 1 normal, 2 abrupt (`NVME_CC_SHN_*`).
        SHN: [14..16],
        /// I/O Submission Queue Entry Size as a power of two (`NVME_CC_IOSQES`).
        IOSQES: [16..20],
        /// I/O Completion Queue Entry Size as a power of two (`NVME_CC_IOCQES`).
        IOCQES: [20..24],
        /// Controller Ready Independent of Media Enable (`NVME_CC_CRIME`).
        CRIME: [24],
    }
}

/// `CC.CSS` value selecting the NVM command set (`NVME_CC_CSS_NVM`).
pub const CC_CSS_NVM: u32 = 0;
/// `CC.CSS` value selecting all supported I/O command sets (`NVME_CC_CSS_CSI`).
pub const CC_CSS_CSI: u32 = 6;
/// `CC.AMS` round robin (`NVME_CC_AMS_RR`).
pub const CC_AMS_RR: u32 = 0;
/// `CC.SHN` no notification (`NVME_CC_SHN_NONE`).
pub const CC_SHN_NONE: u32 = 0;
/// `CC.SHN` normal shutdown (`NVME_CC_SHN_NORMAL`).
pub const CC_SHN_NORMAL: u32 = 1;
/// `CC.SHN` abrupt shutdown (`NVME_CC_SHN_ABRUPT`).
pub const CC_SHN_ABRUPT: u32 = 2;

bitfield! {
    /// Controller Status (CSTS), §3.1.3.6.
    pub struct Csts(u32) {
        /// Ready (`NVME_CSTS_RDY`).
        RDY: [0],
        /// Controller Fatal Status (`NVME_CSTS_CFS`).
        CFS: [1],
        /// Shutdown Status: 0 normal operation, 1 occurring, 2 complete (`NVME_CSTS_SHST_*`).
        SHST: [2..4],
        /// NVM Subsystem Reset Occurred; write 1 to clear (`NVME_CSTS_NSSRO`).
        NSSRO: [4],
        /// Processing Paused (`NVME_CSTS_PP`).
        PP: [5],
        /// Shutdown Type.
        ST: [6],
    }
}

/// `CSTS.SHST`: normal operation (`NVME_CSTS_SHST_NORMAL`).
pub const CSTS_SHST_NORMAL: u32 = 0;
/// `CSTS.SHST`: shutdown processing occurring (`NVME_CSTS_SHST_OCCUR`).
pub const CSTS_SHST_OCCURRING: u32 = 1;
/// `CSTS.SHST`: shutdown processing complete (`NVME_CSTS_SHST_CMPLT`).
pub const CSTS_SHST_COMPLETE: u32 = 2;

impl Csts {
    /// A `CSTS` read of all ones means the device is gone from the bus.
    /// Linux: `if (csts == ~0) return -ENODEV;` in `nvme_wait_ready()`.
    #[inline]
    #[must_use]
    pub const fn is_gone(self) -> bool {
        self.0 == u32::MAX
    }
}

impl Cap {
    /// A `CAP` read of all ones: the device is gone (bits 63:61 are
    /// reserved, so no controller reports it). Linux reads `CAP` right
    /// after its `CSTS == ~0` check in `nvme_pci_enable()`; a removal
    /// between the two must not be mistaken for an unusable page size.
    #[inline]
    #[must_use]
    pub const fn is_gone(self) -> bool {
        self.0 == u64::MAX
    }
}

impl Vs {
    /// A `VS` read of all ones: the device is gone (no version 65535.255.255).
    #[inline]
    #[must_use]
    pub const fn is_gone(self) -> bool {
        self.0 == u32::MAX
    }
}
bitfield! {
    /// Controller Ready Timeouts (CRTO), §3.1.3.21 (NVMe 2.0).
    pub struct Crto(u32) {
        /// Controller Ready With Media Timeout, 500 ms units (`NVME_CRTO_CRWMT`).
        CRWMT: [0..16],
        /// Controller Ready Independent of Media Timeout (`NVME_CRTO_CRIMT`).
        CRIMT: [16..32],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cap_fields() {
        let cap = Cap(0x0000_0020_2001_03ff);
        assert_eq!(cap.get(Cap::MQES), 0x3ff);
        assert_eq!(cap.max_queue_entries(), 1024);
        assert_eq!(cap.get(Cap::TO), 0x20);
        assert_eq!(cap.get(Cap::DSTRD), 0);
        assert_eq!(cap.doorbell_stride_bytes(), 4);
        assert_eq!(cap.get(Cap::CSS), 1);
        assert_eq!(cap.mps_min_shift(), 12);
        assert_eq!(cap.mps_max_shift(), 12);
        assert!(cap.is_set(Cap::CQR));
    }

    #[test]
    fn cc_linux_value() {
        // Linux nvme_enable_ctrl for a 4K host page, NVM command set, then EN.
        let cc = Cc(0)
            .with(Cc::CSS, CC_CSS_NVM)
            .with(Cc::MPS, 0)
            .with(Cc::AMS, CC_AMS_RR)
            .with(Cc::SHN, CC_SHN_NONE)
            .with(Cc::IOSQES, NVM_IOSQES)
            .with(Cc::IOCQES, NVM_IOCQES);
        assert_eq!(cc.raw(), 0x0046_0000);
        assert_eq!(cc.with(Cc::EN, 1).raw(), 0x0046_0001);
    }

    #[test]
    fn version_macro() {
        assert_eq!(version(1, 4, 0), 0x0001_0400);
        let vs = Vs(version(2, 0, 1));
        assert_eq!(vs.get(Vs::MJR), 2);
        assert_eq!(vs.get(Vs::MNR), 0);
        assert_eq!(vs.get(Vs::TER), 1);
    }

    #[test]
    fn offsets_and_widths_match_linux() {
        assert_eq!(
            (offset::CAP, offset::VS, offset::CC, offset::CSTS),
            (0, 8, 0x14, 0x1c)
        );
        assert_eq!((offset::NSSR, offset::CRTO), (0x20, 0x68));
        assert!(is_64bit(offset::CAP));
        assert!(!is_64bit(offset::CC) && !is_64bit(offset::CSTS) && !is_64bit(offset::VS));
    }
}
