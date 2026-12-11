//! The i801 SMBus host interface: the I/O (or MMIO) register block at
//! `SMBBAR` and the host configuration register in PCI configuration
//! space, with Linux's names and bits (`drivers/i2c/busses/i2c-i801.c`;
//! Intel ICH9 datasheet §18.2, "SMBus I/O Registers").
//!
//! Every register is one byte. The block is 32 bytes on ICH3 and later.

use hw::bitfield;

hw::regs! {
    /// The SMBus host register block (`SMB_IOSIZE` bytes at `SMBBAR`, or
    /// the memory block at BAR 0). No register publishes memory: the
    /// i801 has no DMA.
    pub map I801 {
        /// `SMBHSTSTS`: host status (write 1 to clear).
        SMBHSTSTS: HstSts = 0, unordered;
        /// `SMBHSTCNT`: host control. Reading it resets the block-buffer index.
        SMBHSTCNT: HstCnt = 2, unordered;
        /// `SMBHSTCMD`: the command byte sent after the address.
        SMBHSTCMD: u8 = 3, unordered;
        /// `SMBHSTADD`: target address in bits 7:1, R/W# in bit 0.
        SMBHSTADD: u8 = 4, unordered;
        /// `SMBHSTDAT0`: data 0 (the byte, the word's low byte, the block count).
        SMBHSTDAT0: u8 = 5, unordered;
        /// `SMBHSTDAT1`: data 1 (the word's high byte; the command for an I2C
        /// block read).
        SMBHSTDAT1: u8 = 6, unordered;
        /// `SMBBLKDAT`: block data (the 32-byte buffer in E32B mode, one byte at a
        /// time otherwise).
        SMBBLKDAT: u8 = 7, unordered;
        /// `SMBPEC`: packet error check byte (ICH3 and later).
        SMBPEC: u8 = 8, unordered;
        /// `SMBAUXSTS`: auxiliary status (ICH4 and later).
        SMBAUXSTS: AuxSts = 12, unordered;
        /// `SMBAUXCTL`: auxiliary control (ICH4 and later).
        SMBAUXCTL: AuxCtl = 13, unordered;
        /// `SMBSLVSTS`: target (slave) status: Host Notify (ICH3 and later).
        SMBSLVSTS: SlvSts = 16, unordered;
        /// `SMBSLVCMD`: target (slave) command: Host Notify enables (ICH3 and later).
        SMBSLVCMD: SlvCmd = 17, unordered;
        /// `SMBNTFDADD`: address of the device that sent a Host Notify (bits 7:1).
        SMBNTFDADD: u8 = 20, unordered;
        /// `SMBNTFDDAT`: the Host Notify data word, low byte (Linux notes it reads
        /// 0 on every platform tested and ignores it).
        SMBNTFDDAT_LOW: u8 = 22, unordered;
        /// `SMBNTFDDAT`, high byte.
        SMBNTFDDAT_HIGH: u8 = 23, unordered;
    }
}

/// Size of the register block on ICH3 and later.
pub const SMB_IOSIZE: usize = 32;

bitfield! {
    /// `SMBHSTSTS`.
    pub struct HstSts(u8) {
        /// `SMBHSTSTS_HOST_BUSY`: a transaction is running.
        HOST_BUSY: [0],
        /// `SMBHSTSTS_INTR`: the transaction completed successfully.
        INTR: [1],
        /// `SMBHSTSTS_DEV_ERR`: invalid command, no ACK, or timeout on the bus.
        DEV_ERR: [2],
        /// `SMBHSTSTS_BUS_ERR`: transaction collision (lost arbitration).
        BUS_ERR: [3],
        /// `SMBHSTSTS_FAILED`: the transaction was killed.
        FAILED: [4],
        /// `SMBHSTSTS_SMBALERT_STS`: SMBALERT# asserted.
        SMBALERT_STS: [5],
        /// `SMBHSTSTS_INUSE_STS`: the software semaphore (set by reading
        /// the register while clear, cleared by writing 1).
        INUSE_STS: [6],
        /// `SMBHSTSTS_BYTE_DONE`: a byte of a byte-by-byte block moved.
        BYTE_DONE: [7],
    }
}

/// `STATUS_ERROR_FLAGS`: FAILED | BUS_ERR | DEV_ERR.
pub const STATUS_ERROR_FLAGS: u8 = 0x1c;
/// `STATUS_FLAGS`: BYTE_DONE | INTR | the error flags.
pub const STATUS_FLAGS: u8 = 0x80 | 0x02 | STATUS_ERROR_FLAGS;

bitfield! {
    /// `SMBHSTCNT`.
    pub struct HstCnt(u8) {
        /// `SMBHSTCNT_INTREN`: interrupt on completion.
        INTREN: [0],
        /// `SMBHSTCNT_KILL`: abort the running transaction.
        KILL: [1],
        /// The transaction type (`I801_QUICK` .. `I801_BLOCK_PROC_CALL`,
        /// already shifted: the constants below are the register bits).
        SMB_CMD: [2..5],
        /// `SMBHSTCNT_LAST_BYTE`: the next byte read is the last.
        LAST_BYTE: [5],
        /// `SMBHSTCNT_START`: start the transaction (write-only).
        START: [6],
        /// `SMBHSTCNT_PEC_EN` (ICH3 and later).
        PEC_EN: [7],
    }
}

/// `I801_QUICK`.
pub const I801_QUICK: u8 = 0x00;
/// `I801_BYTE`.
pub const I801_BYTE: u8 = 0x04;
/// `I801_BYTE_DATA`.
pub const I801_BYTE_DATA: u8 = 0x08;
/// `I801_WORD_DATA`.
pub const I801_WORD_DATA: u8 = 0x0c;
/// `I801_PROC_CALL`.
pub const I801_PROC_CALL: u8 = 0x10;
/// `I801_BLOCK_DATA`.
pub const I801_BLOCK_DATA: u8 = 0x14;
/// `I801_I2C_BLOCK_DATA` (ICH5 and later).
pub const I801_I2C_BLOCK_DATA: u8 = 0x18;
/// `I801_BLOCK_PROC_CALL`.
pub const I801_BLOCK_PROC_CALL: u8 = 0x1c;

bitfield! {
    /// `SMBAUXSTS` (ICH4 and later).
    pub struct AuxSts(u8) {
        /// `SMBAUXSTS_CRCE`: PEC (CRC) error.
        CRCE: [0],
        /// `SMBAUXSTS_STCO`: SMBus TCO mode.
        STCO: [1],
    }
}

bitfield! {
    /// `SMBAUXCTL` (ICH4 and later).
    pub struct AuxCtl(u8) {
        /// `SMBAUXCTL_CRC`: hardware PEC.
        CRC: [0],
        /// `SMBAUXCTL_E32B`: the 32-byte block buffer.
        E32B: [1],
    }
}

bitfield! {
    /// `SMBSLVSTS`.
    pub struct SlvSts(u8) {
        /// `SMBSLVSTS_HST_NTFY_STS`: a Host Notify message arrived.
        HST_NTFY_STS: [0],
    }
}

bitfield! {
    /// `SMBSLVCMD`.
    pub struct SlvCmd(u8) {
        /// `SMBSLVCMD_HST_NTFY_INTREN`: interrupt on Host Notify.
        HST_NTFY_INTREN: [0],
        /// `SMBSLVCMD_SMBALERT_DISABLE`: no interrupt from SMBALERT#.
        SMBALERT_DISABLE: [2],
    }
}

/// PCI configuration space of the SMBus function.
pub mod pci {
    use hw::bitfield;

    /// `SMBBAR_MMIO`: BAR 0, the memory-mapped register block on PCHs that
    /// have one.
    pub const SMBBAR_MMIO: u8 = 0;
    /// `SMBBAR`: BAR 4, the I/O register block.
    pub const SMBBAR: u8 = 4;
    /// Offset of BAR `n`.
    #[must_use]
    pub const fn bar_offset(n: u8) -> u16 {
        0x10 + 4 * n as u16
    }
    /// `SMBHSTCFG`: host configuration.
    pub const SMBHSTCFG: u16 = 0x40;
    /// `TCOBASE` (TCO watchdog base, ICH; the watchdog is the caller's).
    pub const TCOBASE: u16 = 0x50;
    /// `TCOCTL`.
    pub const TCOCTL: u16 = 0x54;

    bitfield! {
        /// `SMBHSTCFG`.
        pub struct HstCfg(u8) {
            /// `SMBHSTCFG_HST_EN`: the host controller is enabled.
            HST_EN: [0],
            /// `SMBHSTCFG_SMB_SMI_EN`: completion raises SMI# instead of an interrupt.
            SMB_SMI_EN: [1],
            /// `SMBHSTCFG_I2C_EN`: I2C timing/behaviour (used for I2C block writes).
            I2C_EN: [2],
            /// `SMBHSTCFG_SPD_WD`: SPD write disable (Lynx Point and later).
            SPD_WD: [4],
        }
    }
}

/// `SMBHSTADD` for `addr` in direction `read` (`i801_set_hstadd`).
#[inline(always)]
#[must_use]
pub const fn hstadd(addr: u8, read: bool) -> u8 {
    (addr << 1) | read as u8
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn linux_values() {
        assert_eq!(STATUS_FLAGS, 0x9e);
        assert_eq!(HstSts(0).with(HstSts::BYTE_DONE, 1).0, 0x80);
        assert_eq!(HstCnt(0).with(HstCnt::START, 1).0, 0x40);
        assert_eq!(
            HstCnt(0).with(HstCnt::SMB_CMD, I801_BLOCK_DATA >> 2).0,
            0x14
        );
        assert_eq!(pci::bar_offset(pci::SMBBAR), 0x20);
        assert_eq!(hstadd(0x50, true), 0xa1);
        assert_eq!(SlvCmd(0).with(SlvCmd::SMBALERT_DISABLE, 1).0, 0x04);
    }
}
