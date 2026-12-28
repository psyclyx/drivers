//! SWRM registers. linux: techpack/audio/soc/swr-mstr-registers.h,
//! swrm_registers.h and swr-mstr-ctrl.c. All audio data travels over
//! the codec macro interface. These registers exchange control words.
use hw::Reg;
use soundwire::{Bank, Number, Port};

hw::bitfield! {
    /// COMP_PARAMS.
    pub struct Params(u32) {
        /// Output data ports.
        DOUT_PORTS: [0..5],
        /// Input data ports.
        DIN_PORTS: [5..10],
        /// Write FIFO depth.
        WR_FIFO_DEPTH: [10..15],
        /// Read FIFO depth.
        RD_FIFO_DEPTH: [15..20],
        /// Enumeration slots.
        AUTO_ENUM_SLAVES: [20..24],
        /// Data lanes.
        DATA_LANES: [24..27],
    }
}

hw::bitfield! {
    /// SWR_REG_VAL_PACK.
    pub struct Command(u32) {
        /// Peripheral register.
        REG: [0..16],
        /// Command identifier.
        ID: [16..20],
        /// Device number.
        DEVICE: [20..24],
        /// Byte to write or byte count to read.
        DATA: [24..32],
    }
}

hw::bitfield! {
    /// CMD_FIFO_STATUS.
    pub struct Fifo(u32) {
        /// Outstanding commands.
        WR: [8..13],
        /// Available read responses.
        RD: [16..21],
    }
}

hw::bitfield! {
    /// CMD_FIFO_RD_FIFO.
    pub struct Response(u32) {
        /// Read data.
        VALUE: [0..8],
        /// Command identifier.
        ID: [8..12],
    }
}

hw::bitfield! {
    /// MCP_FRAME_CTRL_BANK.
    pub struct FrameControl(u32) {
        /// Column code.
        COL: [0..3],
        /// Row code.
        ROW: [3..8],
        /// Log2 bus clock divider.
        CLK_DIV: [8..11],
        /// Frames per synchronization period minus one.
        SSP_PERIOD: [16..24],
    }
}

hw::bitfield! {
    /// DP_PORT_CTRL_BANK.
    pub struct PortControl(u32) {
        /// Sample interval low.
        INTERVAL: [0..8],
        /// First offset.
        OFFSET1: [8..16],
        /// Second offset.
        OFFSET2: [16..24],
        /// Channel enables.
        EN_CHAN: [24..32],
    }
}

hw::regs! {
    /// SoundWire manager control window.
    pub map SWRM {
        /// Hardware version.
        COMP_HW_VERSION: u32 = 0x0000, unordered;
        /// Component enable and IRQ mode.
        COMP_CFG: u32 = 0x0004, unordered;
        /// Software reset.
        COMP_SW_RESET: u32 = 0x0008, unordered;
        /// Data interface features.
        COMP_FEATURE_CFG: u32 = 0x0010, unordered;
        /// Link state.
        COMP_STATUS: u32 = 0x0014, unordered;
        /// Owning execution environment, from revision 2.0.
        LINK_MANAGER_EE: u32 = 0x0018, unordered;
        /// Link capabilities.
        COMP_PARAMS: Params = 0x0100, unordered;
        /// Latched IRQ causes.
        INTERRUPT_STATUS: u32 = 0x0200, unordered;
        /// Primary interrupt enables.
        INTERRUPT_EN: u32 = 0x0204, unordered;
        /// Interrupt clear.
        INTERRUPT_CLEAR: u32 = 0x0208, unordered;
        /// Secondary interrupt enables.
        CPU1_INTERRUPT_EN: u32 = 0x0210, unordered;
        /// Command write.
        CMD_FIFO_WR_CMD: Command = 0x0300, unordered;
        /// Command read.
        CMD_FIFO_RD_CMD: Command = 0x0304, unordered;
        /// FIFO flush.
        CMD_FIFO_CMD: u32 = 0x0308, unordered;
        /// FIFO fill levels.
        CMD_FIFO_STATUS: Fifo = 0x030c, unordered;
        /// Retries and command continuation.
        CMD_FIFO_CFG: u32 = 0x0314, unordered;
        /// Read data.
        CMD_FIFO_RD_FIFO: Response = 0x0318, unordered;
        /// Secondary command write.
        CPU1_CMD_FIFO_WR_CMD: Command = 0x031c, unordered;
        /// Secondary command read.
        CPU1_CMD_FIFO_RD_CMD: Command = 0x0320, unordered;
        /// Secondary FIFO fill levels.
        CPU1_CMD_FIFO_STATUS: Fifo = 0x0328, unordered;
        /// Secondary read data.
        CPU1_CMD_FIFO_RD_FIFO: Response = 0x0334, unordered;
        /// Enumeration enable.
        ENUMERATOR_CFG: u32 = 0x0500, unordered;
        /// Enumeration status.
        ENUMERATOR_STATUS: u32 = 0x0504, unordered;
        /// Logical address identity low.
        ENUMERATOR_SLAVE_DEV_ID_1: u32 = 0x0538, array(11,8), unordered;
        /// Logical address identity high.
        ENUMERATOR_SLAVE_DEV_ID_2: u32 = 0x053c, array(11,8), unordered;
        /// Frame synchronization without an external source.
        SELF_GENERATE_FRAME_SYNC: u32 = 0x0714, unordered;
        /// Frame shape and clock divider.
        MCP_FRAME_CTRL_BANK: FrameControl = 0x101c, array(2,0x40), unordered;
        /// Bus commands.
        MCP_BUS_CTRL: u32 = 0x1044, unordered;
        /// Ping count and clock pause.
        MCP_CFG: u32 = 0x1048, unordered;
        /// Active bank.
        MCP_STATUS: u32 = 0x104c, unordered;
        /// Device PING responses.
        MCP_SLV_STATUS: u32 = 0x1090, unordered;
        /// Data port configuration bank zero.
        DP_PORT_CTRL_BANK: PortControl = 0x1124, array(14,0x100), unordered;
        /// Lane control bank zero.
        DP_PORT_CTRL_2_BANK: u32 = 0x1128, array(14,0x100), unordered;
        /// Unbanked word length.
        DP_BLOCK_CTRL_1: u32 = 0x112c, array(14,0x100), unordered;
        /// Block group bank zero.
        DP_BLOCK_CTRL2_BANK: u32 = 0x1130, array(14,0x100), unordered;
        /// Horizontal limits bank zero.
        DP_PORT_HCTRL_BANK: u32 = 0x1134, array(14,0x100), unordered;
        /// Packing bank zero.
        DP_BLOCK_CTRL3_BANK: u32 = 0x1138, array(14,0x100), unordered;
        /// Sample interval high bank zero.
        DP_SAMPLECTRL2_BANK: u32 = 0x113c, array(14,0x100), unordered;
        /// PCM enable.
        DP_PCM_PORT_CTRL: u32 = 0x1154, array(14,0x100), unordered;
        /// Data port configuration bank one.
        DP_PORT_CTRL_BANK_1: PortControl = 0x1164, array(14,0x100), unordered;
        /// Lane control bank one.
        DP_PORT_CTRL_2_BANK_1: u32 = 0x1168, array(14,0x100), unordered;
        /// Block group bank one.
        DP_BLOCK_CTRL2_BANK_1: u32 = 0x1170, array(14,0x100), unordered;
        /// Horizontal limits bank one.
        DP_PORT_HCTRL_BANK_1: u32 = 0x1174, array(14,0x100), unordered;
        /// Packing bank one.
        DP_BLOCK_CTRL3_BANK_1: u32 = 0x1178, array(14,0x100), unordered;
        /// Sample interval high bank one.
        DP_SAMPLECTRL2_BANK_1: u32 = 0x117c, array(14,0x100), unordered;
        /// Execution environment one: latched IRQ causes.
        EE1_INTERRUPT_STATUS: u32 = 0x5000, unordered;
        /// Execution environment one: interrupt enables.
        EE1_INTERRUPT_EN: u32 = 0x5004, unordered;
        /// Execution environment one: interrupt clear.
        EE1_INTERRUPT_CLEAR: u32 = 0x5008, unordered;
        /// Execution environment one: command write.
        EE1_CMD_FIFO_WR_CMD: Command = 0x5020, unordered;
        /// Execution environment one: command read.
        EE1_CMD_FIFO_RD_CMD: Command = 0x5024, unordered;
        /// Execution environment one: read data.
        EE1_CMD_FIFO_RD_FIFO: Response = 0x5040, unordered;
        /// Execution environment one: FIFO fill levels.
        EE1_CMD_FIFO_STATUS: Fifo = 0x5050, unordered;
        /// Execution environment one: clock start.
        EE1_CLK_CTRL: u32 = 0x5060, unordered;
        /// Execution environment one: link state.
        EE1_LINK_STATUS: u32 = 0x5064, unordered;
    }
}

hw::regs! {
    /// Optional dedicated hardware control register.
    pub map HCTL_WINDOW {
        /// Clock control.
        HCTL: u32 = 0x00, unordered;
    }
}

/// Peripheral interrupt pending.
pub const PENDING: u32 = 1;
/// New peripheral attached.
pub const NEW: u32 = 2;
/// Enumeration status change.
pub const CHANGED: u32 = 4;
/// Manager bus clash.
pub const CLASH: u32 = 8;
/// Primary read FIFO overflow.
pub const RD_OVERFLOW: u32 = 0x10;
/// Primary read FIFO underflow.
pub const RD_UNDERFLOW: u32 = 0x20;
/// Write FIFO overflow.
pub const WR_OVERFLOW: u32 = 0x40;
/// Command failed.
pub const CMD_ERROR: u32 = 0x80;
/// Output port collision.
pub const COLLISION: u32 = 0x100;
/// Read enable and valid mismatch.
pub const MISMATCH: u32 = 0x200;
/// Primary special command complete.
pub const SPECIAL: u32 = 0x400;
/// Automatic enumeration failed.
pub const ENUM_FAILED: u32 = 0x800;
/// Enumeration table full.
pub const TABLE_FULL: u32 = 0x1000;
/// Bus reset complete.
pub const RESET_DONE: u32 = 0x2000;
/// Clock stop complete.
pub const STOP_DONE: u32 = 0x4000;
/// Port test error.
pub const TEST_ERROR: u32 = 0x8000;
/// External clock stop wake.
pub const WAKEUP: u32 = 0x1_0000;
/// Output rate mismatch.
pub const RATE_MISMATCH: u32 = 0x2_0000;
/// Secondary read FIFO overflow.
pub const CPU1_RD_OVERFLOW: u32 = 0x4_0000;
/// Secondary read FIFO underflow.
pub const CPU1_RD_UNDERFLOW: u32 = 0x8_0000;
/// Secondary special command complete.
pub const CPU1_SPECIAL: u32 = 0x10_0000;

/// Revision 2.x: a command got no answer and was skipped. The bit is
/// that of the secondary read underflow on revision 1.6.
pub const IGNORED: u32 = 0x8_0000;

/// Offset of an assigned device's enumerator entry.
pub const fn identity<T>(reg: Reg<T>, device: Number) -> Reg<T> {
    reg.at((device.get() - 1) as usize, 8)
}
/// Banked frame control.
pub const fn frame(bank: Bank) -> Reg<FrameControl> {
    MCP_FRAME_CTRL_BANK.at(bank as usize, 0x40)
}
/// Data port register at a one-based port number.
pub const fn port<T>(reg: Reg<T>, p: Port) -> Reg<T> {
    reg.at((p.get() - 1) as usize, 0x100)
}
/// Register in the selected data port parameter bank.
pub const fn banked<T>(reg: Reg<T>, p: Port, bank: Bank) -> Reg<T> {
    port(reg, p).at(bank as usize, 0x40)
}
/// Register address of the implementation-defined peripheral
/// divide-by-two switch.
pub const fn div2(bank: Bank) -> u16 {
    0xe0 + 0x10 * (bank as u16)
}
