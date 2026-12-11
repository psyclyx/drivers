//! Controller register map (NVMe base spec §3.1, Linux `include/linux/nvme.h`
//! `enum { NVME_REG_* }`).
//!
//! Offsets are bytes from the start of BAR0. Names match the specification
//! and the Linux defines so a reader can cross-reference either.
//! Register bit layouts follow the NVMe 2.0 base specification; every field
//! Linux reads or writes is present, and fields it ignores are included
//! where a model or a future caller may need them.

use hw::{Reg, bitfield};

hw::regs! {
    /// The NVMe controller registers in BAR0 (§3.1, Linux
    /// `include/linux/nvme.h` `enum { NVME_REG_* }`).
    pub map NVME {
        /// Controller Capabilities (`NVME_REG_CAP`), read-only, 64-bit.
        CAP: Cap = 0x0000;
        /// Version (`NVME_REG_VS`), read-only.
        VS: Vs = 0x0008;
        /// Interrupt Mask Set (`NVME_REG_INTMS`): writing 1 masks a vector. Only
        /// meaningful for pin-based and MSI interrupts; undefined with MSI-X.
        INTMS: u32 = 0x000c, unordered;
        /// Interrupt Mask Clear (`NVME_REG_INTMC`): writing 1 unmasks a vector.
        INTMC: u32 = 0x0010, unordered;
        /// Controller Configuration (`NVME_REG_CC`).
        CC: Cc = 0x0014;
        /// Controller Status (`NVME_REG_CSTS`).
        CSTS: Csts = 0x001c;
        /// NVM Subsystem Reset (`NVME_REG_NSSR`): write [`NSSR_MAGIC`] to reset.
        NSSR: u32 = 0x0020;
        /// Admin Queue Attributes (`NVME_REG_AQA`).
        AQA: Aqa = 0x0024;
        /// Admin Submission Queue Base Address (`NVME_REG_ASQ`), 64-bit.
        ASQ: u64 = 0x0028;
        /// Admin Completion Queue Base Address (`NVME_REG_ACQ`), 64-bit.
        ACQ: u64 = 0x0030;
        /// Controller Memory Buffer Location (`NVME_REG_CMBLOC`).
        CMBLOC: Cmbloc = 0x0038;
        /// Controller Memory Buffer Size (`NVME_REG_CMBSZ`).
        CMBSZ: Cmbsz = 0x003c;
        /// Boot Partition Information (`NVME_REG_BPINFO`).
        BPINFO: Bpinfo = 0x0040;
        /// Boot Partition Read Select (`NVME_REG_BPRSEL`).
        BPRSEL: Bprsel = 0x0044;
        /// Boot Partition Memory Buffer Location (`NVME_REG_BPMBL`), 64-bit.
        BPMBL: Bpmbl = 0x0048;
        /// Controller Memory Buffer Memory Space Control (`NVME_REG_CMBMSC`), 64-bit.
        CMBMSC: Cmbmsc = 0x0050;
        /// Controller Memory Buffer Status.
        CMBSTS: u32 = 0x0058;
        /// Controller Ready Timeouts (`NVME_REG_CRTO`), NVMe 2.0.
        CRTO: Crto = 0x0068;
        /// Persistent Memory Region Capabilities (`NVME_REG_PMRCAP`).
        PMRCAP: u32 = 0x0e00;
        /// Persistent Memory Region Control (`NVME_REG_PMRCTL`).
        PMRCTL: u32 = 0x0e04;
        /// Persistent Memory Region Status (`NVME_REG_PMRSTS`).
        PMRSTS: u32 = 0x0e08;
        /// Persistent Memory Region Elasticity Buffer Size (`NVME_REG_PMREBS`).
        PMREBS: u32 = 0x0e0c;
        /// Persistent Memory Region Sustained Write Throughput (`NVME_REG_PMRSWTP`).
        PMRSWTP: u32 = 0x0e10;
        /// Submission Queue 0 Tail Doorbell (`NVME_REG_DBS`); the doorbell
        /// array starts here, `4 << CAP.DSTRD` bytes apart. See
        /// [`sq_tail_doorbell`] and [`cq_head_doorbell`].
        DBS: u32 = 0x1000, region;
    }
}

/// The value written to [`NSSR`] to request an NVM Subsystem Reset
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
    /// Admin Queue Attributes (AQA), §3.1.3.8. Both sizes are 0's based.
    pub struct Aqa(u32) {
        /// Admin Submission Queue Size (0's based).
        ASQS: [0..12],
        /// Admin Completion Queue Size (0's based).
        ACQS: [16..28],
    }
}

impl Aqa {
    /// The value Linux writes: `aqa = depth - 1; aqa |= aqa << 16`
    /// (`nvme_pci_configure_admin_queue()`).
    #[inline]
    #[must_use]
    pub fn for_depth(depth: u32) -> Self {
        Self(0)
            .with(Aqa::ASQS, depth - 1)
            .with(Aqa::ACQS, depth - 1)
    }
}

bitfield! {
    /// Controller Memory Buffer Location (CMBLOC), §3.1.3.11.
    pub struct Cmbloc(u32) {
        /// Base Indicator Register (`NVME_CMB_BIR`).
        BIR: [0..3],
        /// CMB Queue Mixed Memory Support.
        CQMMS: [3],
        /// CMB Queue Physically Discontiguous Support.
        CQPDS: [4],
        /// CMB Data Pointer Mixed Locations Support.
        CDPMLS: [5],
        /// CMB Data Pointer and Command Independent Locations Support.
        CDPCILS: [6],
        /// CMB Data Metadata Mixed Memory Support.
        CDMMMS: [7],
        /// CMB Queue Dword Alignment.
        CQDA: [8],
        /// Offset, in `CMBSZ.SZU` units (`NVME_CMB_OFST`).
        OFST: [12..32],
    }
}

bitfield! {
    /// Controller Memory Buffer Size (CMBSZ), §3.1.3.12.
    pub struct Cmbsz(u32) {
        /// Submission Queue Support (`NVME_CMBSZ_SQS`).
        SQS: [0],
        /// Completion Queue Support (`NVME_CMBSZ_CQS`).
        CQS: [1],
        /// PRP/SGL List Support (`NVME_CMBSZ_LISTS`).
        LISTS: [2],
        /// Read Data Support (`NVME_CMBSZ_RDS`).
        RDS: [3],
        /// Write Data Support (`NVME_CMBSZ_WDS`).
        WDS: [4],
        /// Size Units: `4 KiB << (4 * SZU)` (`NVME_CMBSZ_SZU_*`).
        SZU: [8..12],
        /// Size, in `SZU` units (`NVME_CMBSZ_SZ_*`).
        SZ: [12..32],
    }
}

impl Cmbsz {
    /// Size unit in bytes (`nvme_cmb_size_unit()`).
    #[inline]
    #[must_use]
    pub fn size_unit(self) -> u64 {
        1u64 << (12 + 4 * self.get(Cmbsz::SZU))
    }
    /// CMB size in bytes (`nvme_cmb_size()` times the unit).
    #[inline]
    #[must_use]
    pub fn size_bytes(self) -> u64 {
        u64::from(self.get(Cmbsz::SZ)) * self.size_unit()
    }
}

bitfield! {
    /// Controller Memory Buffer Memory Space Control (CMBMSC), §3.1.3.13.
    pub struct Cmbmsc(u64) {
        /// Capabilities Registers Enabled (`NVME_CMBMSC_CRE`).
        CRE: [0],
        /// Controller Memory Space Enable (`NVME_CMBMSC_CMSE`).
        CMSE: [1],
        /// Controller Base Address, bits 63:12.
        CBA: [12..64],
    }
}

bitfield! {
    /// Boot Partition Information (BPINFO), §3.1.3.15.
    pub struct Bpinfo(u32) {
        /// Boot Partition Size, in 128 KiB units.
        BPSZ: [0..15],
        /// Boot Read Status: 0 none, 1 in progress, 2 success, 3 error.
        BRS: [24..26],
        /// Active Boot Partition ID.
        ABPID: [31],
    }
}

bitfield! {
    /// Boot Partition Read Select (BPRSEL), §3.1.3.16.
    pub struct Bprsel(u32) {
        /// Boot Partition Read Size, in 4 KiB units.
        BPRSZ: [0..10],
        /// Boot Partition Read Offset, in 4 KiB units.
        BPROF: [10..30],
        /// Boot Partition Identifier.
        BPID: [31],
    }
}

bitfield! {
    /// Boot Partition Memory Buffer Location (BPMBL), §3.1.3.17.
    pub struct Bpmbl(u64) {
        /// Boot Partition Memory Buffer Base Address, bits 63:12.
        BMBBA: [12..64],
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

/// Submission queue `qid`'s tail doorbell: `DBS + (2 * qid) * (4 << DSTRD)`
/// (§3.1.3.25; Linux `nvmeq->q_db = &dev->dbs[qid * 2 * dev->db_stride]`).
#[inline(always)]
#[must_use]
pub const fn sq_tail_doorbell(qid: u16, dstrd: u32) -> Reg<u32> {
    Reg::new(DBS.offset + (2 * qid as usize) * (4usize << dstrd))
}

/// Completion queue `qid`'s head doorbell: `DBS + (2 * qid + 1) * (4 << DSTRD)`
/// (§3.1.3.26; Linux `nvmeq->q_db + nvmeq->dev->db_stride`).
#[inline(always)]
#[must_use]
pub const fn cq_head_doorbell(qid: u16, dstrd: u32) -> Reg<u32> {
    Reg::new(DBS.offset + (2 * qid as usize + 1) * (4usize << dstrd))
}

/// Bytes of BAR needed to reach the doorbells of `nr_io_queues` I/O queues
/// plus the admin queue (Linux `db_bar_size()`).
#[must_use]
pub const fn doorbell_bar_size(nr_io_queues: u32, dstrd: u32) -> usize {
    DBS.offset + ((nr_io_queues as usize + 1) * 8 * (1usize << dstrd))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn doorbell_offsets_match_linux() {
        // db_stride = 1 dword: SQ0 tail 0x1000, CQ0 head 0x1004, SQ1 tail 0x1008.
        assert_eq!(sq_tail_doorbell(0, 0).offset, 0x1000);
        assert_eq!(cq_head_doorbell(0, 0).offset, 0x1004);
        assert_eq!(sq_tail_doorbell(1, 0).offset, 0x1008);
        assert_eq!(cq_head_doorbell(1, 0).offset, 0x100c);
        // DSTRD = 2 → 16-byte stride.
        assert_eq!(sq_tail_doorbell(1, 2).offset, 0x1020);
        assert_eq!(cq_head_doorbell(1, 2).offset, 0x1030);
        assert_eq!(doorbell_bar_size(0, 0), 0x1008);
        assert_eq!(doorbell_bar_size(3, 1), 0x1000 + 4 * 8 * 2);
    }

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
}
