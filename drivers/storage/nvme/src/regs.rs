//! Controller register map (NVMe base spec §3.1, Linux `include/linux/nvme.h`
//! `enum { NVME_REG_* }`).
//!
//! Offsets are bytes from the start of BAR0. Names match the specification
//! and the Linux defines so a reader can cross-reference either.
//! Register bit layouts follow the NVMe 2.0 base specification; every field
//! Linux reads or writes is present, and fields it ignores are included
//! where a model or a future caller may need them.
//!
//! The controller properties a fabrics host shares (`CAP`, `VS`, `CC`,
//! `CSTS`, `CRTO`) have their layouts in [`nvme_spec::property`]; this map
//! puts them at their BAR0 offsets next to the PCIe-only registers (admin
//! queue bases, CMB, boot partitions, doorbells).

use hw::{Reg, bitfield};
use nvme_spec::property::{Cap, Cc, Crto, Csts, Vs};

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
        /// NVM Subsystem Reset (`NVME_REG_NSSR`): write [`nvme_spec::property::NSSR_MAGIC`] to reset.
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
}
