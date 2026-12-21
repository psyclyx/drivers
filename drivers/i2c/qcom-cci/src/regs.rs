//! Register map relative to CCI_HW_VERSION. Linux
//! `drivers/i2c/busses/i2c-qcom-cci.c` and `cam_cci_hwreg.h`.
//! Every queue word is written by the CPU. CCI has no DMA interface.

use crate::{Master, Queue};
use hw::Reg;

hw::regs! {
    /// CCI with two independent I²C masters and two queues per master.
    pub map CCI{
        /// Hardware version.
        HW_VERSION:u32=0,unordered;
        /// Reset selected blocks and issue reset.
        RESET_CMD:u32=0x004,unordered;
        /// One start bit per queue.
        QUEUE_START:u32=0x008,unordered;
        /// Select the CID used for WAIT_SYNC on a CSID.
        SET_CID_SYNC_TIMER:u32=0x010,array(4,4),unordered;
        /// One halt request bit per master.
        HALT_REQ:u32=0x034,unordered;
        /// High and low SCL times.
        I2C_M0_SCL_CTL:u32=0x100,array(2,0x100),unordered;
        /// STOP and START setup.
        I2C_M0_SDA_CTL_0:u32=0x104,array(2,0x100),unordered;
        /// Data and START hold.
        I2C_M0_SDA_CTL_1:u32=0x108,array(2,0x100),unordered;
        /// Bus-free time.
        I2C_M0_SDA_CTL_2:u32=0x10c,array(2,0x100),unordered;
        /// Clock stretching, read hold and spike suppression.
        I2C_M0_MISC_CTL:u32=0x110,array(2,0x100),unordered;
        /// Read FIFO port.
        I2C_M0_READ_DATA:u32=0x118,array(2,0x100),unordered;
        /// Available read FIFO words.
        I2C_M0_READ_BUF_LEVEL:u32=0x11c,array(2,0x100),unordered;
        /// Read threshold in words.
        I2C_M0_RD_THRESHOLD:u32=0x120,array(2,0x100),unordered;
        /// Programmed execution count.
        I2C_M0_Q0_EXEC_WORD_CNT:u32=0x300,array(4,0x100),unordered;
        /// Words resident in queue RAM.
        I2C_M0_Q0_CUR_WORD_CNT:u32=0x304,array(4,0x100),unordered;
        /// Active command.
        I2C_M0_Q0_CUR_CMD:u32=0x308,array(4,0x100),unordered;
        /// Report status.
        I2C_M0_Q0_REPORT_STATUS:u32=0x30c,array(4,0x100),unordered;
        /// Push one command word.
        I2C_M0_Q0_LOAD_DATA:u32=0x310,array(4,0x100),unordered;
        /// Commit the two clear registers.
        IRQ_GLOBAL_CLEAR_CMD:u32=0xc00,unordered;
        /// Interrupt enable.
        IRQ_MASK_0:u32=0xc04,unordered;
        /// Acknowledge status.
        IRQ_CLEAR_0:u32=0xc08,unordered;
        /// Queue, read, reset and halt status.
        IRQ_STATUS_0:u32=0xc0c,unordered;
        /// Read-threshold enable.
        IRQ_MASK_1:u32=0xc10,unordered;
        /// Acknowledge read threshold.
        IRQ_CLEAR_1:u32=0xc14,unordered;
        /// Read threshold and pause.
        IRQ_STATUS_1:u32=0xc18,unordered;
    }
}

/// CCI_RESET_CMD_RMSK.
pub const RESET_ALL: u32 = 0x0f73_f3f7;
/// CCI_IRQ_STATUS_0_RST_DONE_ACK.
pub const RESET_DONE: u32 = 1 << 24;
/// CCI_I2C_RD_THRESHOLD_VALUE.
pub const RD_THRESHOLD: u32 = 0x30;
/// CCI_IRQ_MASK_0_RMSK.
pub const MASK_0: u32 = 0x7fff_7ff7;
/// CCI_IRQ_MASK_1_RMSK.
pub const MASK_1: u32 = 0x0011_0000;

/// A master-relative register offset.
#[inline]
#[must_use]
pub const fn master(base: Reg<u32>, m: Master) -> Reg<u32> {
    base.at(m as usize, 0x100)
}
/// The corresponding register for a master and queue.
#[inline]
#[must_use]
pub const fn queue(base: Reg<u32>, m: Master, q: Queue) -> Reg<u32> {
    base.at(m as usize * 2 + q as usize, 0x100)
}

impl Master {
    /// Master reset command.
    #[must_use]
    pub const fn reset(self) -> u32 {
        match self {
            Self::M0 => 0x3f1,
            Self::M1 => 0x3_f001,
        }
    }
    /// Start bit in QUEUE_START.
    #[must_use]
    pub const fn start(self, q: Queue) -> u32 {
        1 << (self as u8 * 2 + q as u8)
    }
    /// All command and FIFO errors for this master.
    #[must_use]
    pub const fn errors(self) -> u32 {
        match self {
            Self::M0 => 0x1800_0ee6,
            Self::M1 => 0x60ee_6000,
        }
    }
    /// NACK interrupt for one queue.
    #[must_use]
    pub const fn nack(self, q: Queue) -> u32 {
        1 << (27 + self as u8 * 2 + q as u8)
    }
    /// Read completion in IRQ_STATUS_0.
    #[must_use]
    pub const fn read_done(self) -> u32 {
        1 << (self as u8 * 12)
    }
    /// Queue report in IRQ_STATUS_0.
    #[must_use]
    pub const fn report(self, q: Queue) -> u32 {
        1 << (self as u8 * 12 + 4 + q as u8 * 4)
    }
    /// HALT acknowledgement in IRQ_STATUS_0.
    #[must_use]
    pub const fn halt_ack(self) -> u32 {
        1 << (25 + self as u8)
    }
    /// Threshold interrupt in IRQ_STATUS_1.
    #[must_use]
    pub const fn threshold(self) -> u32 {
        1 << (16 + self as u8 * 4)
    }
    /// Transfer status and errors in IRQ_STATUS_0.
    #[must_use]
    pub const fn events(self) -> u32 {
        self.read_done() | self.errors() | self.report(Queue::Priority) | self.report(Queue::Sync)
    }
}
