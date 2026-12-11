//! The remapping unit's register file (VT-d specification §11.4, Linux
//! `drivers/iommu/intel/iommu.h` `DMAR_*_REG` and the `DMA_GCMD_*`,
//! `DMA_GSTS_*`, `DMA_CCMD_*`, `DMA_TLB_*`, `DMA_FSTS_*` bit macros).
//!
//! Offsets are bytes from the register base the ACPI DMAR table's DRHD
//! structure gives ([`wire::dmar::Drhd::address`](crate::wire::dmar::Drhd)).
//! Two register groups sit at offsets the unit reports rather than fixed
//! ones: the IOTLB invalidation pair at `ECAP.IRO * 16`
//! ([`iva_reg`], [`iotlb_reg`]) and the fault recording registers at
//! `CAP.FRO * 16` ([`frcd_reg`]); they are not in [`DMAR`].
//!
//! Registers that never publish memory to the unit (fault status and
//! control, the fault event message, the protected-memory enable) are
//! `unordered`: Linux writes them with no ordering requirement against
//! the table memory. Every other write (`GCMD`, `RTADDR`, `CCMD`, the
//! IOTLB pair, `IQA`, `IQT`) may make table or queue memory live and is
//! preceded by a `Fence::DmaWrite`, as Linux's `writel()`/`writeq()`.

use hw::{Reg, bitfield};

hw::regs! {
    /// The VT-d remapping hardware unit registers (Linux `iommu.h`).
    pub map DMAR {
        /// Architecture version (`DMAR_VER_REG`).
        DMAR_VER_REG: Ver = 0x00;
        /// Capabilities (`DMAR_CAP_REG`), 64-bit.
        DMAR_CAP_REG: Cap = 0x08;
        /// Extended capabilities (`DMAR_ECAP_REG`), 64-bit.
        DMAR_ECAP_REG: Ecap = 0x10;
        /// Global command (`DMAR_GCMD_REG`), write-only.
        DMAR_GCMD_REG: Gcmd = 0x18;
        /// Global status (`DMAR_GSTS_REG`).
        DMAR_GSTS_REG: Gsts = 0x1c;
        /// Root table address (`DMAR_RTADDR_REG`), 64-bit.
        DMAR_RTADDR_REG: Rtaddr = 0x20;
        /// Context command (`DMAR_CCMD_REG`), 64-bit; `ICC` (bit 63) in the
        /// high dword starts the invalidation.
        DMAR_CCMD_REG: Ccmd = 0x28;
        /// Fault status (`DMAR_FSTS_REG`), write 1 to clear.
        DMAR_FSTS_REG: Fsts = 0x34, unordered;
        /// Fault event control (`DMAR_FECTL_REG`).
        DMAR_FECTL_REG: Fectl = 0x38, unordered;
        /// Fault event interrupt data (`DMAR_FEDATA_REG`).
        DMAR_FEDATA_REG: u32 = 0x3c, unordered;
        /// Fault event interrupt address (`DMAR_FEADDR_REG`).
        DMAR_FEADDR_REG: u32 = 0x40, unordered;
        /// Fault event interrupt upper address (`DMAR_FEUADDR_REG`).
        DMAR_FEUADDR_REG: u32 = 0x44, unordered;
        /// Protected memory enable (`DMAR_PMEN_REG`).
        DMAR_PMEN_REG: Pmen = 0x64, unordered;
        /// Protected low memory base (`DMAR_PLMBASE_REG`).
        DMAR_PLMBASE_REG: u32 = 0x68, unordered;
        /// Protected low memory limit (`DMAR_PLMLIMIT_REG`).
        DMAR_PLMLIMIT_REG: u32 = 0x6c, unordered;
        /// Protected high memory base (`DMAR_PHMBASE_REG`), 64-bit.
        DMAR_PHMBASE_REG: u64 = 0x70, unordered;
        /// Protected high memory limit (`DMAR_PHMLIMIT_REG`), 64-bit.
        DMAR_PHMLIMIT_REG: u64 = 0x78, unordered;
        /// Invalidation queue head (`DMAR_IQH_REG`): the index of the next
        /// descriptor the unit fetches, `<< DMAR_IQ_SHIFT`. Read as the low
        /// dword (bits 63:19 are reserved).
        DMAR_IQH_REG: u32 = 0x80;
        /// Invalidation queue tail (`DMAR_IQT_REG`): the doorbell. Linux
        /// writes the low dword (`writel`).
        DMAR_IQT_REG: u32 = 0x88;
        /// Invalidation queue address (`DMAR_IQA_REG`), 64-bit.
        DMAR_IQA_REG: Iqa = 0x90;
        /// Invalidation completion status (`DMAR_ICS_REG`).
        DMAR_ICS_REG: u32 = 0x9c, unordered;
        /// Invalidation queue error record (`DMAR_IQER_REG`), 64-bit.
        DMAR_IQER_REG: Iqer = 0xb0;
        /// Interrupt remapping table address (`DMAR_IRTA_REG`), 64-bit.
        DMAR_IRTA_REG: u64 = 0xb8;
    }
}

/// `DMAR_IQ_SHIFT`: `IQH`/`IQT` hold a descriptor index shifted by 4
/// (128-bit descriptors; 5 for the 256-bit ones of scalable mode).
pub const DMAR_IQ_SHIFT: u32 = 4;

/// The Invalidate Address register (`IVA_REG`) at `ECAP.IRO * 16`
/// (Linux `ecap_iotlb_offset()`).
#[must_use]
pub const fn iva_reg(iro_offset: usize) -> Reg<Iva> {
    Reg::new(iro_offset)
}

/// The IOTLB Invalidate register (`IOTLB_REG`) at `ECAP.IRO * 16 + 8`;
/// `IVT` (bit 63) starts the invalidation.
#[must_use]
pub const fn iotlb_reg(iro_offset: usize) -> Reg<Iotlb> {
    Reg::new(iro_offset + 8)
}

/// Bytes per fault recording register (`PRIMARY_FAULT_REG_LEN`).
pub const PRIMARY_FAULT_REG_LEN: usize = 16;

/// Dword `dword` (0..4) of fault recording register `index`, the unit's
/// fault recording area starting at `CAP.FRO * 16`. Linux reads dword 3
/// (`F`, type, reason), dword 2 (source id, `PP`) and the low quadword
/// (the faulting page), and clears a record by writing `F` to dword 3.
#[must_use]
pub const fn frcd_reg(fro_offset: usize, index: usize, dword: usize) -> Reg<u32> {
    Reg::new(fro_offset + index * PRIMARY_FAULT_REG_LEN + dword * 4)
}

bitfield! {
    /// Version (`DMAR_VER_REG`).
    pub struct Ver(u32) {
        /// Minor version (`DMAR_VER_MINOR`).
        MIN: [0..4],
        /// Major version (`DMAR_VER_MAJOR`).
        MAX: [4..8],
    }
}

bitfield! {
    /// Capability register (`DMAR_CAP_REG`, VT-d §11.4.2; Linux `cap_*`).
    pub struct Cap(u64) {
        /// Number of domains: `2^(4 + 2 * ND)` (`cap_ndoms`).
        ND: [0..3],
        /// Advanced fault logging (`cap_afl`).
        AFL: [3],
        /// Required write-buffer flushing (`cap_rwbf`).
        RWBF: [4],
        /// Protected low-memory region (`cap_plmr`).
        PLMR: [5],
        /// Protected high-memory region (`cap_phmr`).
        PHMR: [6],
        /// Caching mode: not-present and erroneous entries may be cached
        /// (`cap_caching_mode`).
        CM: [7],
        /// Supported adjusted guest address widths, one bit per page-table
        /// depth: bit 1 = 39-bit (3 levels), 2 = 48-bit (4), 3 = 57-bit (5)
        /// (`cap_sagaw`).
        SAGAW: [8..13],
        /// Maximum guest address width minus one (`cap_mgaw`).
        MGAW: [16..22],
        /// Zero-length reads (`cap_zlr`).
        ZLR: [22],
        /// Fault recording register offset in 16-byte units
        /// (`cap_fault_reg_offset`).
        FRO: [24..34],
        /// Second-level large page support: bit 0 = 2 MiB, bit 1 = 1 GiB
        /// (`cap_super_page_val`).
        SLLPS: [34..38],
        /// Page-selective invalidation (`cap_pgsel_inv`).
        PSI: [39],
        /// Number of fault recording registers minus one (`cap_num_fault_regs`).
        NFR: [40..48],
        /// Maximum address mask value for page-selective invalidation
        /// (`cap_max_amask_val`).
        MAMV: [48..54],
        /// Write draining (`cap_write_drain`).
        DWD: [54],
        /// Read draining (`cap_read_drain`).
        DRD: [55],
        /// First-level 1 GiB pages (`cap_fl1gp_support`).
        FL1GP: [56],
        /// Posted interrupts (`cap_pi_support`).
        PI: [59],
        /// First-level 5-level paging (`cap_fl5lp_support`).
        FL5LP: [60],
        /// Enhanced command support (`cap_ecmds`).
        ECMDS: [61],
        /// Enhanced set interrupt remap table pointer (`cap_esirtps`).
        ESIRTPS: [62],
        /// Enhanced set root table pointer: SRTP invalidates every
        /// translation cache itself (`cap_esrtps`).
        ESRTPS: [63],
    }
}

bitfield! {
    /// Extended capability register (`DMAR_ECAP_REG`, VT-d §11.4.3; Linux `ecap_*`).
    pub struct Ecap(u64) {
        /// Page-walk coherency: the unit snoops table reads (`ecap_coherent`).
        C: [0],
        /// Queued invalidation (`ecap_qis`).
        QI: [1],
        /// Device-TLBs (`ecap_dev_iotlb_support`).
        DT: [2],
        /// Interrupt remapping (`ecap_ir_support`).
        IR: [3],
        /// Extended interrupt mode (`ecap_eim_support`).
        EIM: [4],
        /// Pass-through translation type (`ecap_pass_through`).
        PT: [6],
        /// Snoop control (`ecap_sc_support`).
        SC: [7],
        /// IOTLB register offset in 16-byte units (`ecap_iotlb_offset`).
        IRO: [8..18],
        /// Maximum handle mask value (`ecap_max_handle_mask`).
        MHMV: [20..24],
        /// Memory type support (`ecap_mts`).
        MTS: [25],
        /// Nested translation (`ecap_nest`).
        NEST: [26],
        /// Page requests (`ecap_prs`).
        PRS: [29],
        /// Execute requests (`ecap_ers`).
        ERS: [30],
        /// Supervisor requests (`ecap_srs`).
        SRS: [31],
        /// No write flag (`ecap_nwfs`).
        NWFS: [33],
        /// Extended accessed flag (`ecap_eafs`).
        EAFS: [34],
        /// PASID size (`ecap_pss`).
        PSS: [35..40],
        /// PASID support (`ecap_pasid`).
        PASID: [40],
        /// Device-TLB invalidation throttling (`ecap_dit`).
        DIT: [41],
        /// Page-request drain (`ecap_pds`).
        PDS: [42],
        /// Scalable-mode translation (`ecap_smts`).
        SMTS: [43],
        /// Virtual command (`VCS`).
        VCS: [44],
        /// Second-level accessed/dirty (`ecap_slads`).
        SLADS: [45],
        /// Second-level translation in scalable mode (`ecap_slts`).
        SLTS: [46],
        /// First-level translation (`ecap_flts`).
        FLTS: [47],
        /// Scalable-mode page-walk coherency (`ecap_smpwc`).
        SMPWC: [48],
        /// RID_PASID (`ecap_rps`).
        RPS: [49],
        /// Performance monitoring (`ecap_pms`).
        PMS: [51],
    }
}

bitfield! {
    /// Global command (`DMAR_GCMD_REG`, Linux `DMA_GCMD_*`). `TE`, `QIE`,
    /// `IRE`, `CFI` are persistent (the shadow the driver keeps); `SRTP`,
    /// `SFL`, `WBF`, `SIRTP` are one-shot commands written on top of it.
    pub struct Gcmd(u32) {
        /// Compatibility format interrupts.
        CFI: [23],
        /// Set interrupt remap table pointer.
        SIRTP: [24],
        /// Interrupt remapping enable.
        IRE: [25],
        /// Queued invalidation enable.
        QIE: [26],
        /// Write buffer flush.
        WBF: [27],
        /// Enable advanced fault logging.
        EAFL: [28],
        /// Set fault log.
        SFL: [29],
        /// Set root table pointer.
        SRTP: [30],
        /// Translation enable.
        TE: [31],
    }
}

bitfield! {
    /// Global status (`DMAR_GSTS_REG`, Linux `DMA_GSTS_*`).
    pub struct Gsts(u32) {
        /// Compatibility format interrupt status.
        CFIS: [23],
        /// Interrupt remap table pointer status.
        IRTPS: [24],
        /// Interrupt remapping enable status.
        IRES: [25],
        /// Queued invalidation enable status.
        QIES: [26],
        /// Write buffer flush status: set while a flush is in progress.
        WBFS: [27],
        /// Advanced fault logging status.
        AFLS: [28],
        /// Fault log status.
        FLS: [29],
        /// Root table pointer status: set once `SRTP` has latched `RTADDR`.
        RTPS: [30],
        /// Translation enable status.
        TES: [31],
    }
}

bitfield! {
    /// Root table address (`DMAR_RTADDR_REG`).
    pub struct Rtaddr(u64) {
        /// Translation table mode: 0 legacy, 1 scalable (`DMA_RTADDR_SMT`).
        TTM: [10..12],
        /// Root table address, 4 KiB aligned (bits 63:12).
        RTA: [12..64],
    }
}

bitfield! {
    /// Context command (`DMAR_CCMD_REG`, Linux `DMA_CCMD_*`).
    pub struct Ccmd(u64) {
        /// Domain id (`DMA_CCMD_DID`).
        DID: [0..16],
        /// Source id (`DMA_CCMD_SID`).
        SID: [16..32],
        /// Function mask (`DMA_CCMD_FM`).
        FM: [32..34],
        /// Actual invalidation granularity, reported on completion.
        CAIG: [59..61],
        /// Requested granularity: 1 global, 2 domain, 3 device
        /// (`DMA_CCMD_GLOBAL_INVL` ...).
        CIRG: [61..63],
        /// Invalidate context cache: set to start, clears when done
        /// (`DMA_CCMD_ICC`).
        ICC: [63],
    }
}

bitfield! {
    /// Fault status (`DMAR_FSTS_REG`, Linux `DMA_FSTS_*`); the status bits
    /// are write-1-to-clear.
    pub struct Fsts(u32) {
        /// Primary fault overflow.
        PFO: [0],
        /// Primary pending fault: a fault recording register holds a fault.
        PPF: [1],
        /// Advanced fault overflow.
        AFO: [2],
        /// Advanced pending fault.
        APF: [3],
        /// Invalidation queue error.
        IQE: [4],
        /// Invalidation completion error.
        ICE: [5],
        /// Invalidation time-out error.
        ITE: [6],
        /// Page request overflow (deprecated).
        PRO: [7],
        /// Fault record index: the first recording register to look at
        /// (`dma_fsts_fault_record_index`).
        FRI: [8..16],
    }
}

bitfield! {
    /// Fault event control (`DMAR_FECTL_REG`).
    pub struct Fectl(u32) {
        /// Interrupt pending.
        IP: [30],
        /// Interrupt mask (`DMA_FECTL_IM`).
        IM: [31],
    }
}

bitfield! {
    /// Protected memory enable (`DMAR_PMEN_REG`, Linux `DMA_PMEN_*`).
    pub struct Pmen(u32) {
        /// Protected region status.
        PRS: [0],
        /// Enable protected memory.
        EPM: [31],
    }
}

bitfield! {
    /// Invalidation queue address (`DMAR_IQA_REG`).
    pub struct Iqa(u64) {
        /// Queue size: `2^QS` 4 KiB pages, 256 descriptors per page for
        /// 128-bit descriptors.
        QS: [0..3],
        /// Descriptor width: 0 = 128-bit, 1 = 256-bit.
        DW: [11],
        /// Queue base address, 4 KiB aligned (bits 63:12).
        IQA: [12..64],
    }
}

bitfield! {
    /// Invalidation queue error record (`DMAR_IQER_REG`).
    pub struct Iqer(u64) {
        /// Invalidation queue error information (`DMAR_IQER_REG_IQEI`).
        IQEI: [0..4],
        /// Source id of a device-TLB time-out (`DMAR_IQER_REG_ITESID`).
        ITESID: [32..48],
        /// Source id of an invalidation completion error (`DMAR_IQER_REG_ICESID`).
        ICESID: [48..64],
    }
}

bitfield! {
    /// IOTLB invalidate register (`IOTLB_REG`, Linux `DMA_TLB_*`).
    pub struct Iotlb(u64) {
        /// Domain id (`DMA_TLB_DID`).
        DID: [32..48],
        /// Drain writes (`DMA_TLB_WRITE_DRAIN`).
        DW: [48],
        /// Drain reads (`DMA_TLB_READ_DRAIN`).
        DR: [49],
        /// Actual granularity, reported on completion (`DMA_TLB_IAIG`);
        /// 0 means the request failed.
        IAIG: [57..59],
        /// Requested granularity: 1 global, 2 domain, 3 page
        /// (`DMA_TLB_IIRG`).
        IIRG: [60..62],
        /// Invalidate IOTLB: set to start, clears when done (`DMA_TLB_IVT`).
        IVT: [63],
    }
}

bitfield! {
    /// Invalidate address register (`IVA_REG`).
    pub struct Iva(u64) {
        /// Address mask: invalidate `2^AM` pages.
        AM: [0..6],
        /// Invalidation hint: only leaf entries changed.
        IH: [6],
        /// Page address (bits 63:12).
        ADDR: [12..64],
    }
}

impl Cap {
    /// Does the register read as all ones (the unit is gone)?
    #[must_use]
    pub const fn is_gone(self) -> bool {
        self.0 == u64::MAX
    }
}

impl Gsts {
    /// Does the register read as all ones (the unit is gone)?
    #[must_use]
    pub const fn is_gone(self) -> bool {
        self.0 == u32::MAX
    }
}

impl Fsts {
    /// Does the register read as all ones (the unit is gone)?
    #[must_use]
    pub const fn is_gone(self) -> bool {
        self.0 == u32::MAX
    }
}

/// The rows of one unit's map that `CAP`/`ECAP` place: the IOTLB pair at
/// `ECAP.IRO * 16` and the `CAP.NFR + 1` fault recording registers at
/// `CAP.FRO * 16` (cleared by the IRQ path, never publishing memory, so
/// `unordered`). An embedder tracing a unit appends these to [`DMAR`] for
/// that unit's map.
#[must_use]
pub fn unit_rows(caps: &crate::wire::Caps) -> [hw::RegInfo; 3] {
    use hw::regmap::{Fields, Width};
    let iro = caps.iotlb_reg_offset();
    [
        hw::RegInfo::new("IVA_REG", iro, Width::W64, <Iva as Fields>::INFO),
        hw::RegInfo::new("IOTLB_REG", iro + 8, Width::W64, <Iotlb as Fields>::INFO),
        hw::RegInfo::new("FRCD_REG", caps.fault_reg_offset(), Width::W32, &[])
            .array(usize::from(caps.num_fault_regs()) * 4, 4)
            .unordered(),
    ]
}
