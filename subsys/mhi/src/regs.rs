//! The MHI register maps, with the names of Linux
//! `drivers/bus/mhi/common.h`.
//!
//! Three blocks, each relative to its own base:
//!
//! * [`MHI`]: the MHI control registers at the start of the region the
//!   controller driver hands in (`mhi_cntrl->regs`);
//! * [`BHI`]: the boot host interface at `BHIOFF` (`mhi_cntrl->bhi`);
//! * [`BHIE`]: the extended boot interface at `BHIEOFF` (`mhi_cntrl->bhie`).
//!
//! The channel and event-ring doorbells are 64-bit pairs at run-time
//! offsets (`CHDBOFF + 8 * chan`, `ERDBOFF + 8 * ring`), written high
//! dword first (`mhi_write_db()`); they are not rows of a map because the
//! device decides where they are. Every row is ordered: a write to any of
//! them may follow (and publish) a context or ring update.

use hw::bitfield;

hw::regs! {
    /// MHI control registers (`common.h`, "MHI registers").
    pub map MHI {
        /// `MHIREGLEN`: length of the MHI register space.
        MHIREGLEN: u32 = 0x00;
        /// `MHIVER`: MHI version.
        MHIVER: u32 = 0x08;
        /// `MHICFG`: channel and event ring counts.
        MHICFG: Mhicfg = 0x10;
        /// `CHDBOFF`: offset of the channel doorbell array.
        CHDBOFF: u32 = 0x18;
        /// `ERDBOFF`: offset of the event ring doorbell array.
        ERDBOFF: u32 = 0x20;
        /// `BHIOFF`: offset of the BHI block.
        BHIOFF: u32 = 0x28;
        /// `BHIEOFF`: offset of the BHIe block.
        BHIEOFF: u32 = 0x2c;
        /// `DEBUGOFF`.
        DEBUGOFF: u32 = 0x30;
        /// `MHICTRL`: the host's requested MHI state and the reset bit.
        MHICTRL: Mhictrl = 0x38;
        /// `MHISTATUS`: the device's MHI state, SYS_ERR and READY.
        MHISTATUS: Mhistatus = 0x48;
        /// `CCABAP_LOWER`: channel context array base, low dword.
        CCABAP_LOWER: u32 = 0x58;
        /// `CCABAP_HIGHER`.
        CCABAP_HIGHER: u32 = 0x5c;
        /// `ECABAP_LOWER`: event context array base, low dword.
        ECABAP_LOWER: u32 = 0x60;
        /// `ECABAP_HIGHER`.
        ECABAP_HIGHER: u32 = 0x64;
        /// `CRCBAP_LOWER`: command ring context base, low dword.
        CRCBAP_LOWER: u32 = 0x68;
        /// `CRCBAP_HIGHER`.
        CRCBAP_HIGHER: u32 = 0x6c;
        /// `CRDB_LOWER`: command ring doorbell, low dword (written last).
        CRDB_LOWER: u32 = 0x70;
        /// `CRDB_HIGHER`.
        CRDB_HIGHER: u32 = 0x74;
        /// `MHICTRLBASE_LOWER`: control IOVA window base.
        MHICTRLBASE_LOWER: u32 = 0x80;
        /// `MHICTRLBASE_HIGHER`.
        MHICTRLBASE_HIGHER: u32 = 0x84;
        /// `MHICTRLLIMIT_LOWER`.
        MHICTRLLIMIT_LOWER: u32 = 0x88;
        /// `MHICTRLLIMIT_HIGHER`.
        MHICTRLLIMIT_HIGHER: u32 = 0x8c;
        /// `MHIDATABASE_LOWER`: data IOVA window base.
        MHIDATABASE_LOWER: u32 = 0x98;
        /// `MHIDATABASE_HIGHER`.
        MHIDATABASE_HIGHER: u32 = 0x9c;
        /// `MHIDATALIMIT_LOWER`.
        MHIDATALIMIT_LOWER: u32 = 0xa0;
        /// `MHIDATALIMIT_HIGHER`.
        MHIDATALIMIT_HIGHER: u32 = 0xa4;
        /// `MHI_SOC_RESET_REQ_OFFSET` (`internal.h`): the generic SoC reset.
        MHI_SOC_RESET_REQ: u32 = 0xb0;
    }
}

hw::regs! {
    /// Boot host interface (`common.h`, "BHI registers"), relative to
    /// `BHIOFF`.
    pub map BHI {
        /// `BHI_BHIVERSION_MINOR`.
        BHI_BHIVERSION_MINOR: u32 = 0x00;
        /// `BHI_BHIVERSION_MAJOR`.
        BHI_BHIVERSION_MAJOR: u32 = 0x04;
        /// `BHI_IMGADDR_LOW`.
        BHI_IMGADDR_LOW: u32 = 0x08;
        /// `BHI_IMGADDR_HIGH`.
        BHI_IMGADDR_HIGH: u32 = 0x0c;
        /// `BHI_IMGSIZE`.
        BHI_IMGSIZE: u32 = 0x10;
        /// `BHI_IMGTXDB`: the session id; writing it starts the transfer.
        BHI_IMGTXDB: u32 = 0x18;
        /// `BHI_INTVEC`: the MSI vector for BHI/state interrupts.
        BHI_INTVEC: u32 = 0x20;
        /// `BHI_EXECENV`: the device's execution environment.
        BHI_EXECENV: u32 = 0x28;
        /// `BHI_STATUS`.
        BHI_STATUS: BhiStatus = 0x2c;
        /// `BHI_ERRCODE`.
        BHI_ERRCODE: u32 = 0x30;
        /// `BHI_ERRDBG1`.
        BHI_ERRDBG1: u32 = 0x34;
        /// `BHI_ERRDBG2`.
        BHI_ERRDBG2: u32 = 0x38;
        /// `BHI_ERRDBG3`.
        BHI_ERRDBG3: u32 = 0x3c;
        /// `BHI_SERIALNU`.
        BHI_SERIALNU: u32 = 0x40;
        /// `BHI_SBLANTIROLLVER`.
        BHI_SBLANTIROLLVER: u32 = 0x44;
        /// `BHI_NUMSEG`.
        BHI_NUMSEG: u32 = 0x48;
        /// `BHI_MSMHWID(n)`, n < 6.
        BHI_MSMHWID: u32 = 0x4c, array(6, 4);
        /// `BHI_OEMPKHASH(n)`, n < 16.
        BHI_OEMPKHASH: u32 = 0x64, array(16, 4);
    }
}

hw::regs! {
    /// Extended boot interface (`common.h`, "BHIE registers"), relative
    /// to `BHIEOFF`.
    pub map BHIE {
        /// `BHIE_MSMSOCID_OFFS`.
        BHIE_MSMSOCID: u32 = 0x00;
        /// `BHIE_TXVECADDR_LOW_OFFS`: image vector table, low dword.
        BHIE_TXVECADDR_LOW: u32 = 0x2c;
        /// `BHIE_TXVECADDR_HIGH_OFFS`.
        BHIE_TXVECADDR_HIGH: u32 = 0x30;
        /// `BHIE_TXVECSIZE_OFFS`: vector table size in bytes.
        BHIE_TXVECSIZE: u32 = 0x34;
        /// `BHIE_TXVECDB_OFFS`: the sequence id; writing it starts the transfer.
        BHIE_TXVECDB: VecDb = 0x3c;
        /// `BHIE_TXVECSTATUS_OFFS`.
        BHIE_TXVECSTATUS: VecStatus = 0x44;
        /// `BHIE_RXVECADDR_LOW_OFFS`: RDDM vector table, low dword.
        BHIE_RXVECADDR_LOW: u32 = 0x60;
        /// `BHIE_RXVECADDR_HIGH_OFFS`.
        BHIE_RXVECADDR_HIGH: u32 = 0x64;
        /// `BHIE_RXVECSIZE_OFFS`.
        BHIE_RXVECSIZE: u32 = 0x68;
        /// `BHIE_RXVECDB_OFFS`.
        BHIE_RXVECDB: VecDb = 0x70;
        /// `BHIE_RXVECSTATUS_OFFS`.
        BHIE_RXVECSTATUS: VecStatus = 0x78;
    }
}

bitfield! {
    /// `MHICFG` (`MHICFG_*_MASK`).
    pub struct Mhicfg(u32) {
        /// `MHICFG_NCH_MASK`: channels.
        NCH: [0..8],
        /// `MHICFG_NHWCH_MASK`: hardware channels.
        NHWCH: [8..16],
        /// `MHICFG_NER_MASK`: event rings.
        NER: [16..24],
        /// `MHICFG_NHWER_MASK`: hardware event rings.
        NHWER: [24..32],
    }
}

bitfield! {
    /// `MHICTRL` (`MHICTRL_*_MASK`).
    pub struct Mhictrl(u32) {
        /// `MHICTRL_RESET_MASK`: request an MHI reset; the device clears it.
        RESET: [1],
        /// `MHICTRL_MHISTATE_MASK`: the state the host asks for.
        MHISTATE: [8..16],
    }
}

bitfield! {
    /// `MHISTATUS` (`MHISTATUS_*_MASK`).
    pub struct Mhistatus(u32) {
        /// `MHISTATUS_READY_MASK`.
        READY: [0],
        /// `MHISTATUS_SYSERR_MASK`.
        SYSERR: [2],
        /// `MHISTATUS_MHISTATE_MASK`.
        MHISTATE: [8..16],
    }
}

bitfield! {
    /// `BHI_STATUS` (`BHI_STATUS_MASK`).
    pub struct BhiStatus(u32) {
        /// `BHI_STATUS_MASK`: reset, success or error.
        STATUS: [30..32],
    }
}

bitfield! {
    /// `BHIE_TXVECDB` / `BHIE_RXVECDB`.
    pub struct VecDb(u32) {
        /// `BHIE_*VECDB_SEQNUM_BMSK`.
        SEQNUM: [0..30],
    }
}

bitfield! {
    /// `BHIE_TXVECSTATUS` / `BHIE_RXVECSTATUS`.
    pub struct VecStatus(u32) {
        /// `BHIE_*VECSTATUS_SEQNUM_BMSK`.
        SEQNUM: [0..30],
        /// `BHIE_*VECSTATUS_STATUS_BMSK`.
        STATUS: [30..32],
    }
}

/// `BHI_TXDB_SEQNUM_BMSK`: the session id field of `BHI_IMGTXDB`.
pub const BHI_TXDB_SEQNUM_BMSK: u32 = 0x3fff_ffff;
/// `BHI_STATUS_RESET`.
pub const BHI_STATUS_RESET: u32 = 0x00;
/// `BHI_STATUS_SUCCESS`.
pub const BHI_STATUS_SUCCESS: u32 = 0x02;
/// `BHI_STATUS_ERROR`.
pub const BHI_STATUS_ERROR: u32 = 0x03;
/// `BHIE_*VECSTATUS_STATUS_RESET`.
pub const BHIE_STATUS_RESET: u32 = 0x00;
/// `BHIE_*VECSTATUS_STATUS_XFER_COMPL`.
pub const BHIE_STATUS_XFER_COMPL: u32 = 0x02;
/// `BHIE_*VECSTATUS_STATUS_ERROR`.
pub const BHIE_STATUS_ERROR: u32 = 0x03;
/// `MHI_SOC_RESET_REQ` (`internal.h`).
pub const MHI_SOC_RESET_REQ_BIT: u32 = 1;
/// `MHI_DEV_WAKE_DB` (`internal.h`): the channel doorbell slot that is the
/// device wake doorbell.
pub const MHI_DEV_WAKE_DB: usize = 127;
/// Bytes per doorbell (a 64-bit pair).
pub const DB_STRIDE: usize = 8;

#[cfg(test)]
mod tests {
    use super::*;

    fn mask(f: hw::bits::Field<u32>) -> u32 {
        (((1u64 << f.width) - 1) << f.shift) as u32
    }

    /// Field positions against the `GENMASK`s of `common.h`.
    #[test]
    fn fields_match_linux_masks() {
        assert_eq!(mask(Mhicfg::NHWER), 0xff00_0000);
        assert_eq!(mask(Mhicfg::NER), 0x00ff_0000);
        assert_eq!(mask(Mhicfg::NHWCH), 0x0000_ff00);
        assert_eq!(mask(Mhicfg::NCH), 0x0000_00ff);
        assert_eq!(mask(Mhictrl::MHISTATE), 0xff00);
        assert_eq!(mask(Mhictrl::RESET), 0x2);
        assert_eq!(mask(Mhistatus::MHISTATE), 0xff00);
        assert_eq!(mask(Mhistatus::SYSERR), 0x4);
        assert_eq!(mask(Mhistatus::READY), 0x1);
        assert_eq!(mask(BhiStatus::STATUS), 0xc000_0000);
        assert_eq!(mask(VecStatus::SEQNUM), BHI_TXDB_SEQNUM_BMSK);
        assert_eq!(BHI_OEMPKHASH.at(15, 4).offset, 0xa0);
        assert_eq!(BHIE_RXVECSTATUS.offset, 0x78);
        assert_eq!(MHIDATALIMIT_HIGHER.offset, 0xa4);
    }
}
