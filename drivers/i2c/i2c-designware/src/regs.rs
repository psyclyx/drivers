//! The DesignWare `DW_apb_i2c` register map, with the names and bits of
//! Linux `include/linux/designware_i2c.h` and `i2c-designware-core.h`.
//!
//! Every register is a 32-bit word at a 4-byte stride. The few bits Linux
//! does not name but the databook defines (the SDA-stuck recovery of
//! `DW_apb_i2c` 2.02a: `IC_ENABLE[3]`, `IC_STATUS[11]`,
//! `IC_TX_ABRT_SOURCE[16..17]`) are marked as such.

use hw::bitfield;

hw::regs! {
    /// The `DW_apb_i2c` register block (256 bytes; BAR 0 on PCI). No
    /// register publishes memory: the controller has no DMA here.
    pub map DW_IC {
        /// `DW_IC_CON`: control (writable only while disabled).
        IC_CON: Con = 0x00, unordered;
        /// `DW_IC_TAR`: target address (writable only while disabled).
        IC_TAR: Tar = 0x04, unordered;
        /// `DW_IC_SAR`: own (slave) address.
        IC_SAR: u32 = 0x08, unordered;
        /// `DW_IC_DATA_CMD`: write pushes a command into the TX FIFO, read pops the RX FIFO.
        IC_DATA_CMD: DataCmd = 0x10, unordered;
        /// `DW_IC_SS_SCL_HCNT`.
        IC_SS_SCL_HCNT: u32 = 0x14, unordered;
        /// `DW_IC_SS_SCL_LCNT`.
        IC_SS_SCL_LCNT: u32 = 0x18, unordered;
        /// `DW_IC_FS_SCL_HCNT` (fast mode and fast mode plus).
        IC_FS_SCL_HCNT: u32 = 0x1c, unordered;
        /// `DW_IC_FS_SCL_LCNT`.
        IC_FS_SCL_LCNT: u32 = 0x20, unordered;
        /// `DW_IC_HS_SCL_HCNT`.
        IC_HS_SCL_HCNT: u32 = 0x24, unordered;
        /// `DW_IC_HS_SCL_LCNT`.
        IC_HS_SCL_LCNT: u32 = 0x28, unordered;
        /// `DW_IC_INTR_STAT`: `RAW_INTR_STAT & INTR_MASK`.
        IC_INTR_STAT: Intr = 0x2c, unordered;
        /// `DW_IC_INTR_MASK`: 1 = enabled.
        IC_INTR_MASK: Intr = 0x30, unordered;
        /// `DW_IC_RAW_INTR_STAT`.
        IC_RAW_INTR_STAT: Intr = 0x34, unordered;
        /// `DW_IC_RX_TL`: `RX_FULL` when the RX level exceeds this.
        IC_RX_TL: u32 = 0x38, unordered;
        /// `DW_IC_TX_TL`: `TX_EMPTY` when the TX level is at or below this.
        IC_TX_TL: u32 = 0x3c, unordered;
        /// `DW_IC_CLR_INTR`: read clears every combined interrupt and the abort source.
        IC_CLR_INTR: u32 = 0x40, unordered;
        /// `DW_IC_CLR_RX_UNDER`.
        IC_CLR_RX_UNDER: u32 = 0x44, unordered;
        /// `DW_IC_CLR_RX_OVER`.
        IC_CLR_RX_OVER: u32 = 0x48, unordered;
        /// `DW_IC_CLR_TX_OVER`.
        IC_CLR_TX_OVER: u32 = 0x4c, unordered;
        /// `DW_IC_CLR_RD_REQ`.
        IC_CLR_RD_REQ: u32 = 0x50, unordered;
        /// `DW_IC_CLR_TX_ABRT`: read clears `TX_ABRT` and `IC_TX_ABRT_SOURCE` and
        /// releases the flushed TX FIFO.
        IC_CLR_TX_ABRT: u32 = 0x54, unordered;
        /// `DW_IC_CLR_RX_DONE`.
        IC_CLR_RX_DONE: u32 = 0x58, unordered;
        /// `DW_IC_CLR_ACTIVITY`.
        IC_CLR_ACTIVITY: u32 = 0x5c, unordered;
        /// `DW_IC_CLR_STOP_DET`.
        IC_CLR_STOP_DET: u32 = 0x60, unordered;
        /// `DW_IC_CLR_START_DET`.
        IC_CLR_START_DET: u32 = 0x64, unordered;
        /// `DW_IC_CLR_GEN_CALL`.
        IC_CLR_GEN_CALL: u32 = 0x68, unordered;
        /// `DW_IC_ENABLE`.
        IC_ENABLE: Enable = 0x6c, unordered;
        /// `DW_IC_STATUS`.
        IC_STATUS: Status = 0x70, unordered;
        /// `DW_IC_TXFLR`: TX FIFO level.
        IC_TXFLR: u32 = 0x74, unordered;
        /// `DW_IC_RXFLR`: RX FIFO level.
        IC_RXFLR: u32 = 0x78, unordered;
        /// `DW_IC_SDA_HOLD`: TX hold in bits 15:0, RX hold in bits 23:16.
        IC_SDA_HOLD: u32 = 0x7c, unordered;
        /// `DW_IC_TX_ABRT_SOURCE`.
        IC_TX_ABRT_SOURCE: u32 = 0x80, unordered;
        /// `DW_IC_ENABLE_STATUS`: bit 0 `IC_EN` (may be unimplemented and read 0).
        IC_ENABLE_STATUS: u32 = 0x9c, unordered;
        /// `DW_IC_CLR_RESTART_DET`.
        IC_CLR_RESTART_DET: u32 = 0xa8, unordered;
        /// `DW_IC_SMBUS_INTR_STAT`.
        IC_SMBUS_INTR_STAT: u32 = 0xc8, unordered;
        /// `DW_IC_SMBUS_INTR_MASK`.
        IC_SMBUS_INTR_MASK: u32 = 0xcc, unordered;
        /// `DW_IC_CLR_SMBUS_INTR`.
        IC_CLR_SMBUS_INTR: u32 = 0xd4, unordered;
        /// `DW_IC_COMP_PARAM_1`: hardware configuration (FIFO depths, max speed).
        IC_COMP_PARAM_1: CompParam1 = 0xf4, unordered;
        /// `DW_IC_COMP_VERSION`: ASCII version, e.g. `0x3230312a` = "201*".
        IC_COMP_VERSION: u32 = 0xf8, unordered;
        /// `DW_IC_COMP_TYPE`: [`COMP_TYPE_VALUE`].
        IC_COMP_TYPE: u32 = 0xfc, unordered;
    }
}

/// Size of the register block in bytes (`max_register = DW_IC_COMP_TYPE`).
pub const REGS_LEN: usize = 0x100;

/// `DW_IC_COMP_TYPE_VALUE`: "DW" + 0x0140.
pub const COMP_TYPE_VALUE: u32 = 0x4457_0140;
/// `DW_IC_SDA_HOLD_MIN_VERS`: "111*", the first version with `IC_SDA_HOLD`.
pub const SDA_HOLD_MIN_VERS: u32 = 0x3131_312a;

// ---------------------------------------------------------------------
// Bit fields.
// ---------------------------------------------------------------------

bitfield! {
    /// `DW_IC_CON`.
    pub struct Con(u32) {
        /// `DW_IC_CON_MASTER`.
        MASTER: [0],
        /// `DW_IC_CON_SPEED_MASK`: 1 standard, 2 fast (and fast plus), 3 high.
        SPEED: [1..3],
        /// `DW_IC_CON_10BITADDR_SLAVE`.
        TENBITADDR_SLAVE: [3],
        /// `DW_IC_CON_10BITADDR_MASTER`.
        TENBITADDR_MASTER: [4],
        /// `DW_IC_CON_RESTART_EN`.
        RESTART_EN: [5],
        /// `DW_IC_CON_SLAVE_DISABLE`.
        SLAVE_DISABLE: [6],
        /// `DW_IC_CON_STOP_DET_IFADDRESSED`.
        STOP_DET_IFADDRESSED: [7],
        /// `DW_IC_CON_TX_EMPTY_CTRL`.
        TX_EMPTY_CTRL: [8],
        /// `DW_IC_CON_RX_FIFO_FULL_HLD_CTRL`.
        RX_FIFO_FULL_HLD_CTRL: [9],
        /// `DW_IC_CON_BUS_CLEAR_CTRL` (`BUS_CLEAR_FEATURE_CTRL`): SDA/SCL
        /// stuck-low detection and recovery.
        BUS_CLEAR_CTRL: [11],
    }
}

/// `DW_IC_CON_SPEED_STD` (field value).
pub const SPEED_STD: u32 = 1;
/// `DW_IC_CON_SPEED_FAST` (field value).
pub const SPEED_FAST: u32 = 2;
/// `DW_IC_CON_SPEED_HIGH` (field value).
pub const SPEED_HIGH: u32 = 3;

bitfield! {
    /// `DW_IC_TAR`.
    pub struct Tar(u32) {
        /// Target address (7 or 10 bits).
        ADDR: [0..10],
        /// `IC_TAR.GC_OR_START`.
        GC_OR_START: [10],
        /// `IC_TAR.SPECIAL`.
        SPECIAL: [11],
        /// `DW_IC_TAR_10BITADDR_MASTER`: 10-bit addressing with
        /// `I2C_DYNAMIC_TAR_UPDATE`.
        TENBITADDR_MASTER: [12],
    }
}

bitfield! {
    /// `DW_IC_DATA_CMD`.
    pub struct DataCmd(u32) {
        /// `DW_IC_DATA_CMD_DAT`.
        DAT: [0..8],
        /// `CMD`: 1 = read (Linux writes `0x100`).
        CMD: [8],
        /// `STOP` after this byte (Linux `BIT(9)`).
        STOP: [9],
        /// `RESTART` before this byte (Linux `BIT(10)`).
        RESTART: [10],
        /// `DW_IC_DATA_CMD_FIRST_DATA_BYTE` (slave mode, on read).
        FIRST_DATA_BYTE: [11],
    }
}

/// `DATA_CMD` value for a read command (`0x100`).
pub const DATA_CMD_READ: u32 = 0x100;
/// `DATA_CMD` STOP bit (`BIT(9)`).
pub const DATA_CMD_STOP: u32 = 1 << 9;
/// `DATA_CMD` RESTART bit (`BIT(10)`).
pub const DATA_CMD_RESTART: u32 = 1 << 10;

bitfield! {
    /// `DW_IC_INTR_*`: the layout of `INTR_STAT`, `INTR_MASK` and `RAW_INTR_STAT`.
    pub struct Intr(u32) {
        /// `DW_IC_INTR_RX_UNDER`.
        RX_UNDER: [0],
        /// `DW_IC_INTR_RX_OVER`.
        RX_OVER: [1],
        /// `DW_IC_INTR_RX_FULL`.
        RX_FULL: [2],
        /// `DW_IC_INTR_TX_OVER`.
        TX_OVER: [3],
        /// `DW_IC_INTR_TX_EMPTY`.
        TX_EMPTY: [4],
        /// `DW_IC_INTR_RD_REQ`.
        RD_REQ: [5],
        /// `DW_IC_INTR_TX_ABRT`.
        TX_ABRT: [6],
        /// `DW_IC_INTR_RX_DONE`.
        RX_DONE: [7],
        /// `DW_IC_INTR_ACTIVITY`.
        ACTIVITY: [8],
        /// `DW_IC_INTR_STOP_DET`.
        STOP_DET: [9],
        /// `DW_IC_INTR_START_DET`.
        START_DET: [10],
        /// `DW_IC_INTR_GEN_CALL`.
        GEN_CALL: [11],
        /// `DW_IC_INTR_RESTART_DET`.
        RESTART_DET: [12],
        /// `DW_IC_INTR_MST_ON_HOLD`.
        MST_ON_HOLD: [13],
        /// `SCL_STUCK_AT_LOW` (databook; not used by Linux).
        SCL_STUCK_AT_LOW: [14],
    }
}

/// `DW_IC_INTR_RX_UNDER`.
pub const INTR_RX_UNDER: u32 = 1 << 0;
/// `DW_IC_INTR_RX_OVER`.
pub const INTR_RX_OVER: u32 = 1 << 1;
/// `DW_IC_INTR_RX_FULL`.
pub const INTR_RX_FULL: u32 = 1 << 2;
/// `DW_IC_INTR_TX_OVER`.
pub const INTR_TX_OVER: u32 = 1 << 3;
/// `DW_IC_INTR_TX_EMPTY`.
pub const INTR_TX_EMPTY: u32 = 1 << 4;
/// `DW_IC_INTR_RD_REQ`.
pub const INTR_RD_REQ: u32 = 1 << 5;
/// `DW_IC_INTR_TX_ABRT`.
pub const INTR_TX_ABRT: u32 = 1 << 6;
/// `DW_IC_INTR_RX_DONE`.
pub const INTR_RX_DONE: u32 = 1 << 7;
/// `DW_IC_INTR_ACTIVITY`.
pub const INTR_ACTIVITY: u32 = 1 << 8;
/// `DW_IC_INTR_STOP_DET`.
pub const INTR_STOP_DET: u32 = 1 << 9;
/// `DW_IC_INTR_START_DET`.
pub const INTR_START_DET: u32 = 1 << 10;
/// `DW_IC_INTR_GEN_CALL`.
pub const INTR_GEN_CALL: u32 = 1 << 11;
/// `DW_IC_INTR_RESTART_DET`.
pub const INTR_RESTART_DET: u32 = 1 << 12;
/// `DW_IC_INTR_MST_ON_HOLD`.
pub const INTR_MST_ON_HOLD: u32 = 1 << 13;

/// `DW_IC_INTR_DEFAULT_MASK`.
pub const INTR_DEFAULT_MASK: u32 = INTR_RX_FULL | INTR_TX_ABRT | INTR_STOP_DET;
/// `DW_IC_INTR_MASTER_MASK`.
pub const INTR_MASTER_MASK: u32 = INTR_DEFAULT_MASK | INTR_TX_EMPTY;

bitfield! {
    /// `DW_IC_ENABLE`.
    pub struct Enable(u32) {
        /// `DW_IC_ENABLE_ENABLE`.
        ENABLE: [0],
        /// `DW_IC_ENABLE_ABORT`: abort the transfer in progress; self-clearing.
        ABORT: [1],
        /// `TX_CMD_BLOCK` (databook; not used by Linux).
        TX_CMD_BLOCK: [2],
        /// `SDA_STUCK_RECOVERY_ENABLE` (databook 2.02a; not used by Linux):
        /// clock SCL until SDA is released; self-clearing.
        SDA_STUCK_RECOVERY_ENABLE: [3],
    }
}

bitfield! {
    /// `DW_IC_STATUS`.
    pub struct Status(u32) {
        /// `DW_IC_STATUS_ACTIVITY`.
        ACTIVITY: [0],
        /// `TFNF`: TX FIFO not full.
        TFNF: [1],
        /// `DW_IC_STATUS_TFE`: TX FIFO empty.
        TFE: [2],
        /// `DW_IC_STATUS_RFNE`: RX FIFO not empty.
        RFNE: [3],
        /// `RFF`: RX FIFO full.
        RFF: [4],
        /// `DW_IC_STATUS_MASTER_ACTIVITY`.
        MASTER_ACTIVITY: [5],
        /// `DW_IC_STATUS_SLAVE_ACTIVITY`.
        SLAVE_ACTIVITY: [6],
        /// `DW_IC_STATUS_MASTER_HOLD_TX_FIFO_EMPTY`.
        MASTER_HOLD_TX_FIFO_EMPTY: [7],
        /// `SDA_STUCK_NOT_RECOVERED` (databook 2.02a; not used by Linux).
        SDA_STUCK_NOT_RECOVERED: [11],
    }
}

bitfield! {
    /// `DW_IC_COMP_PARAM_1`.
    pub struct CompParam1(u32) {
        /// `APB_DATA_WIDTH`: 0 = 8, 1 = 16, 2 = 32 bits.
        APB_DATA_WIDTH: [0..2],
        /// `DW_IC_COMP_PARAM_1_SPEED_MODE_MASK`: 1 standard, 2 fast, 3 high.
        MAX_SPEED_MODE: [2..4],
        /// `HC_COUNT_VALUES`: the *CNT registers are hard-coded.
        HC_COUNT_VALUES: [4],
        /// `INTR_IO`: one combined interrupt line.
        INTR_IO: [5],
        /// `HAS_DMA`.
        HAS_DMA: [6],
        /// `ADD_ENCODED_PARAMS`: this register is implemented.
        ADD_ENCODED_PARAMS: [7],
        /// `DW_IC_FIFO_RX_FIELD`: RX FIFO depth − 1.
        RX_BUFFER_DEPTH: [8..16],
        /// `DW_IC_FIFO_TX_FIELD`: TX FIFO depth − 1.
        TX_BUFFER_DEPTH: [16..24],
    }
}

/// `DW_IC_COMP_PARAM_1_SPEED_MODE_HIGH` (field value).
pub const COMP_PARAM_1_SPEED_MODE_HIGH: u32 = 3;
/// `DW_IC_FIFO_MIN_DEPTH`.
pub const FIFO_MIN_DEPTH: u32 = 2;

/// `DW_IC_SDA_HOLD_RX_SHIFT`.
pub const SDA_HOLD_RX_SHIFT: u32 = 16;
/// `DW_IC_SDA_HOLD_RX_MASK`.
pub const SDA_HOLD_RX_MASK: u32 = 0x00ff_0000;

// ---------------------------------------------------------------------
// TX abort sources (`ABRT_*`, `DW_IC_TX_ABRT_*`).
// ---------------------------------------------------------------------

/// `ABRT_7B_ADDR_NOACK`.
pub const ABRT_7B_ADDR_NOACK: u32 = 0;
/// `ABRT_10ADDR1_NOACK`.
pub const ABRT_10ADDR1_NOACK: u32 = 1;
/// `ABRT_10ADDR2_NOACK`.
pub const ABRT_10ADDR2_NOACK: u32 = 2;
/// `ABRT_TXDATA_NOACK`.
pub const ABRT_TXDATA_NOACK: u32 = 3;
/// `ABRT_GCALL_NOACK`.
pub const ABRT_GCALL_NOACK: u32 = 4;
/// `ABRT_GCALL_READ`.
pub const ABRT_GCALL_READ: u32 = 5;
/// `ABRT_HS_ACKDET` (databook; Linux's table leaves it out).
pub const ABRT_HS_ACKDET: u32 = 6;
/// `ABRT_SBYTE_ACKDET`.
pub const ABRT_SBYTE_ACKDET: u32 = 7;
/// `ABRT_HS_NORSTRT` (databook).
pub const ABRT_HS_NORSTRT: u32 = 8;
/// `ABRT_SBYTE_NORSTRT`.
pub const ABRT_SBYTE_NORSTRT: u32 = 9;
/// `ABRT_10B_RD_NORSTRT`.
pub const ABRT_10B_RD_NORSTRT: u32 = 10;
/// `ABRT_MASTER_DIS`.
pub const ABRT_MASTER_DIS: u32 = 11;
/// `ARB_LOST`.
pub const ARB_LOST: u32 = 12;
/// `ABRT_SLAVE_FLUSH_TXFIFO`.
pub const ABRT_SLAVE_FLUSH_TXFIFO: u32 = 13;
/// `ABRT_SLAVE_ARBLOST`.
pub const ABRT_SLAVE_ARBLOST: u32 = 14;
/// `ABRT_SLAVE_RD_INTX`.
pub const ABRT_SLAVE_RD_INTX: u32 = 15;
/// `ABRT_USER_ABRT` (databook): the transfer was aborted through `IC_ENABLE.ABORT`.
pub const ABRT_USER_ABRT: u32 = 16;
/// `ABRT_SDA_STUCK_AT_LOW` (databook 2.02a): SDA held low past the stuck timeout.
pub const ABRT_SDA_STUCK_AT_LOW: u32 = 17;

/// `DW_IC_TX_ABRT_NOACK`: every "not acknowledged" source.
pub const TX_ABRT_NOACK: u32 = (1 << ABRT_7B_ADDR_NOACK)
    | (1 << ABRT_10ADDR1_NOACK)
    | (1 << ABRT_10ADDR2_NOACK)
    | (1 << ABRT_TXDATA_NOACK)
    | (1 << ABRT_GCALL_NOACK);

/// `TX_FLUSH_CNT`: the field of `IC_TX_ABRT_SOURCE` counting the commands
/// flushed by the abort (bits 31:23).
pub const TX_FLUSH_CNT_SHIFT: u32 = 23;

// ---------------------------------------------------------------------
// Intel LPSS private registers (`drivers/mfd/intel-lpss.c`).
// ---------------------------------------------------------------------

/// `LPSS_PRIV_OFFSET`: the LPSS private block inside BAR 0.
pub const LPSS_PRIV_OFFSET: usize = 0x200;
/// `LPSS_PRIV_RESETS` (relative to [`LPSS_PRIV_OFFSET`]).
pub const LPSS_PRIV_RESETS: usize = 0x04;
/// `LPSS_PRIV_RESETS_FUNC`: function out of reset.
pub const LPSS_PRIV_RESETS_FUNC: u32 = 0x3;
/// `LPSS_PRIV_RESETS_IDMA`: integrated DMA out of reset.
pub const LPSS_PRIV_RESETS_IDMA: u32 = 1 << 2;
/// `LPSS_PRIV_REMAP_ADDR` (relative to [`LPSS_PRIV_OFFSET`]).
pub const LPSS_PRIV_REMAP_ADDR: usize = 0x40;
/// `LPSS_PRIV_CAPS` (relative to [`LPSS_PRIV_OFFSET`]).
pub const LPSS_PRIV_CAPS: usize = 0xfc;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn linux_values() {
        assert_eq!(INTR_MASTER_MASK, 0x254);
        assert_eq!(TX_ABRT_NOACK, 0x1f);
        assert_eq!(Con::SPEED.mask(), 0x6);
        assert_eq!(CompParam1::TX_BUFFER_DEPTH.mask(), 0x00ff_0000);
        assert_eq!(CompParam1::RX_BUFFER_DEPTH.mask(), 0x0000_ff00);
        assert_eq!(CompParam1::MAX_SPEED_MODE.mask(), 0xc);
        assert_eq!(IC_COMP_TYPE.offset, 0xfc);
        assert_eq!(IC_ENABLE_STATUS.offset, 0x9c);
        assert_eq!(Tar::TENBITADDR_MASTER.mask(), 1 << 12);
    }
}
