//! SD Host Controller register map (SD Host Controller Simplified
//! Specification 4.20 §2; Linux `drivers/mmc/host/sdhci.h`).
//!
//! Offsets are bytes from the start of the slot's BAR (`PCI_SLOT_INFO`
//! names the first BAR; one BAR per slot, each at least 0x100 bytes). Names
//! follow `sdhci.h` (`SDHCI_*`) so either tree can be grepped; the spec's
//! mnemonics are in the doc comments. Every bit Linux reads or writes is
//! present.
//!
//! Register widths are the spec's (8, 16 and 32 bits) and the driver
//! accesses them at those widths, as `sdhci_readb/w/l` do: a controller may
//! treat a wider access to a byte register as a write to its neighbours
//! (`SDHCI_HOST_CONTROL` shares a dword with `POWER_CONTROL`,
//! `BLOCK_GAP_CONTROL` and `WAKE_UP_CONTROL`).

use pure_hw::{Reg, bitfield};

// ---------------------------------------------------------------------------
// Transfer registers (§2.2.1 .. §2.2.11)
// ---------------------------------------------------------------------------

/// SDMA System Address (`SDHCI_DMA_ADDRESS`); also Argument 2 for Auto
/// CMD23 (`SDHCI_ARGUMENT2`) and the 32-bit block count in v4.10 mode
/// (`SDHCI_32BIT_BLK_CNT`).
pub const DMA_ADDRESS: Reg<u32> = Reg::new(0x00);
/// `SDHCI_ARGUMENT2`: the Auto CMD23 argument.
pub const ARGUMENT2: Reg<u32> = DMA_ADDRESS;
/// `SDHCI_32BIT_BLK_CNT`: 32-bit block count (v4.10, `SDHCI_CTRL_V4_MODE`).
pub const BLK_CNT_32: Reg<u32> = DMA_ADDRESS;
/// Block Size (`SDHCI_BLOCK_SIZE`): transfer block size and the SDMA
/// buffer boundary.
pub const BLOCK_SIZE: Reg<BlockSize> = Reg::new(0x04);
/// Block Count (`SDHCI_BLOCK_COUNT`), 16 bits.
pub const BLOCK_COUNT: Reg<u16> = Reg::new(0x06);
/// Argument 1 (`SDHCI_ARGUMENT`).
pub const ARGUMENT: Reg<u32> = Reg::new(0x08);
/// Transfer Mode (`SDHCI_TRANSFER_MODE`).
pub const TRANSFER_MODE: Reg<TransferMode> = Reg::new(0x0c);
/// Command (`SDHCI_COMMAND`): writing it issues the command.
pub const COMMAND: Reg<CommandReg> = Reg::new(0x0e);
/// Response (`SDHCI_RESPONSE`): four dwords, `0x10..0x20`.
pub const RESPONSE: Reg<u32> = Reg::new(0x10);
/// Buffer Data Port (`SDHCI_BUFFER`) for PIO.
pub const BUFFER: Reg<u32> = Reg::new(0x20);
/// Present State (`SDHCI_PRESENT_STATE`), read-only.
pub const PRESENT_STATE: Reg<PresentState> = Reg::new(0x24);

// ---------------------------------------------------------------------------
// Host control (§2.2.12 .. §2.2.19)
// ---------------------------------------------------------------------------

/// Host Control 1 (`SDHCI_HOST_CONTROL`), 8 bits.
pub const HOST_CONTROL: Reg<HostControl> = Reg::new(0x28);
/// Power Control (`SDHCI_POWER_CONTROL`), 8 bits.
pub const POWER_CONTROL: Reg<PowerControl> = Reg::new(0x29);
/// Block Gap Control (`SDHCI_BLOCK_GAP_CONTROL`), 8 bits.
pub const BLOCK_GAP_CONTROL: Reg<u8> = Reg::new(0x2a);
/// Wakeup Control (`SDHCI_WAKE_UP_CONTROL`), 8 bits.
pub const WAKE_UP_CONTROL: Reg<WakeUpControl> = Reg::new(0x2b);
/// Clock Control (`SDHCI_CLOCK_CONTROL`), 16 bits.
pub const CLOCK_CONTROL: Reg<ClockControl> = Reg::new(0x2c);
/// Timeout Control (`SDHCI_TIMEOUT_CONTROL`): data timeout counter
/// exponent, 8 bits (low nibble used).
pub const TIMEOUT_CONTROL: Reg<u8> = Reg::new(0x2e);
/// Software Reset (`SDHCI_SOFTWARE_RESET`), 8 bits; each bit clears when
/// the reset completes.
pub const SOFTWARE_RESET: Reg<SoftwareReset> = Reg::new(0x2f);

// ---------------------------------------------------------------------------
// Interrupts (§2.2.20 .. §2.2.26)
// ---------------------------------------------------------------------------

/// Normal + Error Interrupt Status (`SDHCI_INT_STATUS`), RW1C.
pub const INT_STATUS: Reg<IntStatus> = Reg::new(0x30);
/// Normal + Error Interrupt Status Enable (`SDHCI_INT_ENABLE`).
pub const INT_ENABLE: Reg<IntStatus> = Reg::new(0x34);
/// Normal + Error Interrupt Signal Enable (`SDHCI_SIGNAL_ENABLE`).
pub const SIGNAL_ENABLE: Reg<IntStatus> = Reg::new(0x38);
/// Auto CMD Error Status (`SDHCI_AUTO_CMD_STATUS`), 16 bits, read-only.
pub const AUTO_CMD_STATUS: Reg<AutoCmdStatus> = Reg::new(0x3c);
/// Host Control 2 (`SDHCI_HOST_CONTROL2`), 16 bits, v3.00.
pub const HOST_CONTROL2: Reg<HostControl2> = Reg::new(0x3e);

// ---------------------------------------------------------------------------
// Capabilities (§2.2.27 .. §2.2.30)
// ---------------------------------------------------------------------------

/// Capabilities, low dword (`SDHCI_CAPABILITIES`).
pub const CAPABILITIES: Reg<Capabilities> = Reg::new(0x40);
/// Capabilities, high dword (`SDHCI_CAPABILITIES_1`), v3.00.
pub const CAPABILITIES_1: Reg<Capabilities1> = Reg::new(0x44);
/// Maximum Current Capabilities (`SDHCI_MAX_CURRENT`), units of 4 mA.
pub const MAX_CURRENT: Reg<MaxCurrent> = Reg::new(0x48);
/// Maximum Current Capabilities, high dword (`SDHCI_MAX_CURRENT_1`, VDD2).
pub const MAX_CURRENT_1: Reg<u32> = Reg::new(0x4c);
/// Force Event for Auto CMD Error Status (`SDHCI_SET_ACMD12_ERROR`), 16 bits.
pub const SET_ACMD12_ERROR: Reg<u16> = Reg::new(0x50);
/// Force Event for Error Interrupt Status (`SDHCI_SET_INT_ERROR`), 16 bits.
pub const SET_INT_ERROR: Reg<u16> = Reg::new(0x52);
/// ADMA Error Status (`SDHCI_ADMA_ERROR`), 8 bits.
pub const ADMA_ERROR: Reg<AdmaError> = Reg::new(0x54);
/// ADMA System Address, low dword (`SDHCI_ADMA_ADDRESS`).
pub const ADMA_ADDRESS: Reg<u32> = Reg::new(0x58);
/// ADMA System Address, high dword (`SDHCI_ADMA_ADDRESS_HI`), 64-bit mode.
pub const ADMA_ADDRESS_HI: Reg<u32> = Reg::new(0x5c);

// ---------------------------------------------------------------------------
// Preset values (§2.2.31 .. §2.2.38), v3.00
// ---------------------------------------------------------------------------

/// Preset Value for Initialization (not used by Linux; here for the map).
pub const PRESET_FOR_INIT: Reg<Preset> = Reg::new(0x60);
/// Preset Value for Default Speed.
pub const PRESET_FOR_DEFAULT_SPEED: Reg<Preset> = Reg::new(0x62);
/// `SDHCI_PRESET_FOR_HIGH_SPEED`.
pub const PRESET_FOR_HIGH_SPEED: Reg<Preset> = Reg::new(0x64);
/// `SDHCI_PRESET_FOR_SDR12`.
pub const PRESET_FOR_SDR12: Reg<Preset> = Reg::new(0x66);
/// `SDHCI_PRESET_FOR_SDR25`.
pub const PRESET_FOR_SDR25: Reg<Preset> = Reg::new(0x68);
/// `SDHCI_PRESET_FOR_SDR50`.
pub const PRESET_FOR_SDR50: Reg<Preset> = Reg::new(0x6a);
/// `SDHCI_PRESET_FOR_SDR104`.
pub const PRESET_FOR_SDR104: Reg<Preset> = Reg::new(0x6c);
/// `SDHCI_PRESET_FOR_DDR50`.
pub const PRESET_FOR_DDR50: Reg<Preset> = Reg::new(0x6e);
/// `SDHCI_PRESET_FOR_HS400` (non-standard; also `SDHCI_PRESET_FOR_UHS2`).
pub const PRESET_FOR_HS400: Reg<Preset> = Reg::new(0x74);
/// ADMA3 Integrated Descriptor Address (`SDHCI_ADMA3_ADDRESS`), v4.10.
pub const ADMA3_ADDRESS: Reg<u32> = Reg::new(0x78);

// ---------------------------------------------------------------------------
// Common area (§2.2.39, §2.2.40)
// ---------------------------------------------------------------------------

/// Slot Interrupt Status (`SDHCI_SLOT_INT_STATUS`), 16 bits: one bit per
/// slot, in the first slot's register block only.
pub const SLOT_INT_STATUS: Reg<u16> = Reg::new(0xfc);
/// Host Controller Version (`SDHCI_HOST_VERSION`), 16 bits.
pub const HOST_VERSION: Reg<HostVersion> = Reg::new(0xfe);

/// Size of one slot's standard register block (`pci_resource_len < 0x100`
/// is "Invalid iomem size" in `sdhci_pci_probe_slot`).
pub const SLOT_REGS_SIZE: usize = 0x100;

// ---------------------------------------------------------------------------
// Spec versions (`SDHCI_SPEC_*`) and divider limits
// ---------------------------------------------------------------------------

/// `SDHCI_SPEC_100`: Host Controller Specification Version 1.00.
pub const SPEC_100: u8 = 0;
/// `SDHCI_SPEC_200`: 2.00.
pub const SPEC_200: u8 = 1;
/// `SDHCI_SPEC_300`: 3.00.
pub const SPEC_300: u8 = 2;
/// `SDHCI_SPEC_400`: 4.00.
pub const SPEC_400: u8 = 3;
/// `SDHCI_SPEC_410`: 4.10.
pub const SPEC_410: u8 = 4;
/// `SDHCI_SPEC_420`: 4.20.
pub const SPEC_420: u8 = 5;

/// The spec version a `HOST_VERSION.SPEC_VER` code names (`"4.10"`).
#[must_use]
pub const fn spec_name(code: u8) -> &'static str {
    match code {
        SPEC_100 => "1.00",
        SPEC_200 => "2.00",
        SPEC_300 => "3.00",
        SPEC_400 => "4.00",
        SPEC_410 => "4.10",
        SPEC_420 => "4.20",
        _ => "unknown",
    }
}

/// `SDHCI_MAX_DIV_SPEC_200`: largest divider in 2.00 (power of two).
pub const MAX_DIV_SPEC_200: u32 = 256;
/// `SDHCI_MAX_DIV_SPEC_300`: largest divider in 3.00 (even, 10 bits).
pub const MAX_DIV_SPEC_300: u32 = 2046;

/// `SDHCI_DEFAULT_BOUNDARY_SIZE`: the SDMA buffer boundary Linux programs
/// (512 KiB; valid values are 4 KiB..512 KiB in powers of two).
pub const DEFAULT_BOUNDARY_SIZE: u32 = 512 * 1024;
/// `SDHCI_DEFAULT_BOUNDARY_ARG`: the encoding of the above in
/// `BLOCK_SIZE.SDMA_BOUNDARY` (`ilog2(size) - 12`).
pub const DEFAULT_BOUNDARY_ARG: u16 = 7;

/// `SDHCI_MAX_SEGS`: the most scatter elements a request may carry
/// ("assuming a 512KiB maximum requisition size and a minimum 4KiB page").
pub const MAX_SEGS: usize = 128;
/// Largest request in bytes (`mmc->max_req_size = 524288`).
pub const MAX_REQ_SIZE: u32 = 524_288;
/// Largest block count (`mmc->max_blk_count = 65535` unless
/// `SDHCI_QUIRK_NO_MULTIBLOCK`).
pub const MAX_BLK_COUNT: u16 = 65535;

/// `MAX_TUNING_LOOP`: how many tuning commands `__sdhci_execute_tuning`
/// issues before giving up.
pub const MAX_TUNING_LOOP: u32 = 40;

bitfield! {
    /// Block Size (§2.2.2): the SDMA buffer boundary and the block size.
    /// `SDHCI_MAKE_BLKSZ(dma, blksz)`.
    pub struct BlockSize(u16) {
        /// Transfer block size in bytes, 1..=2048 (plus 4 KiB when bit 15
        /// of the spec's "Host SDMA Buffer Boundary" variant is used,
        /// which Linux does not).
        BLKSZ: [0..12],
        /// SDMA buffer boundary: `4 KiB << n` (`host->sdma_boundary`).
        SDMA_BOUNDARY: [12..15],
    }
}

impl BlockSize {
    /// `SDHCI_MAKE_BLKSZ(dma, blksz)`.
    #[inline]
    #[must_use]
    pub const fn make(boundary: u16, blksz: u16) -> Self {
        Self(((boundary & 0x7) << 12) | (blksz & 0xfff))
    }
}

bitfield! {
    /// Transfer Mode (§2.2.5).
    pub struct TransferMode(u16) {
        /// DMA Enable (`SDHCI_TRNS_DMA`).
        DMA: [0],
        /// Block Count Enable (`SDHCI_TRNS_BLK_CNT_EN`).
        BLK_CNT_EN: [1],
        /// Auto CMD Enable: 1 = Auto CMD12 (`SDHCI_TRNS_AUTO_CMD12`), 2 =
        /// Auto CMD23 (`SDHCI_TRNS_AUTO_CMD23`), 3 = Auto Select
        /// (`SDHCI_TRNS_AUTO_SEL`, v4.10).
        AUTO_CMD: [2..4],
        /// Data Transfer Direction Select, 1 = read (`SDHCI_TRNS_READ`).
        READ: [4],
        /// Multi / Single Block Select (`SDHCI_TRNS_MULTI`).
        MULTI: [5],
        /// Response Type R1/R5 (`SDHCI_TRNS_RES_TYPE`, v4.10).
        RES_TYPE: [6],
        /// Response Error Check Enable (`SDHCI_TRNS_RES_ERR_CHECK`, v4.10).
        RES_ERR_CHECK: [7],
        /// Response Interrupt Disable (`SDHCI_TRNS_RES_INT_DIS`, v4.10).
        RES_INT_DIS: [8],
    }
}

impl TransferMode {
    /// `SDHCI_TRNS_AUTO_CMD12`.
    pub const AUTO_CMD12: u16 = 1;
    /// `SDHCI_TRNS_AUTO_CMD23`.
    pub const AUTO_CMD23: u16 = 2;
    /// `SDHCI_TRNS_AUTO_SEL`.
    pub const AUTO_SEL: u16 = 3;
}

bitfield! {
    /// Command (§2.2.6). `SDHCI_MAKE_CMD(c, f)`: the opcode in bits 13:8
    /// and the response/check flags in the low byte.
    pub struct CommandReg(u16) {
        /// Response Type Select (`SDHCI_CMD_RESP_MASK`): 0 none, 1 136-bit,
        /// 2 48-bit, 3 48-bit with busy.
        RESP_TYPE: [0..2],
        /// Sub Command Flag (`SDHCI_CMD_SUB_CMD`, v4.10).
        SUB_CMD: [2],
        /// Command CRC Check Enable (`SDHCI_CMD_CRC`).
        CRC: [3],
        /// Command Index Check Enable (`SDHCI_CMD_INDEX`).
        INDEX: [4],
        /// Data Present Select (`SDHCI_CMD_DATA`).
        DATA: [5],
        /// Command Type (`SDHCI_CMD_ABORTCMD` is 3): 0 normal, 1 suspend,
        /// 2 resume, 3 abort.
        CMD_TYPE: [6..8],
        /// Command Index (opcode), `SDHCI_GET_CMD`.
        CMD_INDEX: [8..14],
    }
}

impl CommandReg {
    /// `SDHCI_CMD_RESP_NONE`.
    pub const RESP_NONE: u16 = 0;
    /// `SDHCI_CMD_RESP_LONG`: 136-bit response (R2).
    pub const RESP_LONG: u16 = 1;
    /// `SDHCI_CMD_RESP_SHORT`: 48-bit response.
    pub const RESP_SHORT: u16 = 2;
    /// `SDHCI_CMD_RESP_SHORT_BUSY`: 48-bit response with busy (R1b).
    pub const RESP_SHORT_BUSY: u16 = 3;
    /// `SDHCI_CMD_ABORTCMD`'s command type.
    pub const TYPE_ABORT: u16 = 3;

    /// `SDHCI_MAKE_CMD(opcode, flags)`.
    #[inline]
    #[must_use]
    pub const fn make(opcode: u8, flags: u8) -> Self {
        Self(((opcode as u16) << 8) | flags as u16)
    }
    /// `SDHCI_GET_CMD`: the opcode of the last command written.
    #[inline]
    #[must_use]
    pub const fn opcode(self) -> u8 {
        ((self.0 >> 8) & 0x3f) as u8
    }
}

bitfield! {
    /// Present State (§2.2.9).
    pub struct PresentState(u32) {
        /// Command Inhibit (CMD) (`SDHCI_CMD_INHIBIT`).
        CMD_INHIBIT: [0],
        /// Command Inhibit (DAT) (`SDHCI_DATA_INHIBIT`).
        DATA_INHIBIT: [1],
        /// DAT Line Active.
        DAT_ACTIVE: [2],
        /// Re-Tuning Request (v3.00).
        RETUNE_REQ: [3],
        /// DAT[7:4] Line Signal Level (`SDHCI_DAT_4_TO_7_LVL_MASK`).
        DAT_4_TO_7_LVL: [4..8],
        /// Write Transfer Active (`SDHCI_DOING_WRITE`).
        DOING_WRITE: [8],
        /// Read Transfer Active (`SDHCI_DOING_READ`).
        DOING_READ: [9],
        /// Buffer Write Enable (`SDHCI_SPACE_AVAILABLE`).
        SPACE_AVAILABLE: [10],
        /// Buffer Read Enable (`SDHCI_DATA_AVAILABLE`).
        DATA_AVAILABLE: [11],
        /// Card Inserted (`SDHCI_CARD_PRESENT`).
        CARD_PRESENT: [16],
        /// Card State Stable (`SDHCI_CD_STABLE`).
        CD_STABLE: [17],
        /// Card Detect Pin Level (`SDHCI_CD_LVL`).
        CD_LVL: [18],
        /// Write Protect Switch Pin Level (`SDHCI_WRITE_PROTECT`), 1 =
        /// write enabled.
        WRITE_PROTECT: [19],
        /// DAT[3:0] Line Signal Level (`SDHCI_DATA_LVL_MASK`); bit 20 is
        /// DAT0, the busy line (`SDHCI_DATA_0_LVL_MASK`).
        DATA_LVL: [20..24],
        /// CMD Line Signal Level (`SDHCI_CMD_LVL`).
        CMD_LVL: [24],
        /// Host Regulator Voltage Stable (`SDHCI_HOST_REGULATOR_STABLE`, v4.10).
        HOST_REGULATOR_STABLE: [25],
        /// Command Not Issued By Error (`SDHCI_CMD_NOT_ISSUED_ERR`, v4.10).
        CMD_NOT_ISSUED_ERR: [27],
        /// Sub Command Status (`SDHCI_SUB_CMD_STATUS`, v4.10).
        SUB_CMD_STATUS: [28],
        /// UHS-II In Dormant State.
        UHS2_IN_DORMANT_STATE: [29],
        /// UHS-II Lane Synchronization.
        UHS2_LANE_SYNC: [30],
        /// UHS-II Interface Detection.
        UHS2_IF_DETECT: [31],
    }
}

impl PresentState {
    /// `SDHCI_DATA_0_LVL_MASK`: DAT0 high means the card is not busy
    /// (`sdhci_card_busy` returns `!(present_state & DATA_0_LVL)`).
    #[inline]
    #[must_use]
    pub const fn dat0_high(self) -> bool {
        self.0 & (1 << 20) != 0
    }
}

bitfield! {
    /// Host Control 1 (§2.2.10), 8 bits.
    pub struct HostControl(u8) {
        /// LED Control (`SDHCI_CTRL_LED`).
        LED: [0],
        /// Data Transfer Width, 1 = 4-bit (`SDHCI_CTRL_4BITBUS`).
        BITBUS_4: [1],
        /// High Speed Enable (`SDHCI_CTRL_HISPD`).
        HISPD: [2],
        /// DMA Select (`SDHCI_CTRL_DMA_MASK`): 0 SDMA, 1 ADMA1, 2 ADMA2
        /// 32-bit, 3 ADMA2 64-bit (or ADMA3 in v4.10).
        DMA_SEL: [3..5],
        /// Extended Data Transfer Width, 1 = 8-bit (`SDHCI_CTRL_8BITBUS`).
        BITBUS_8: [5],
        /// Card Detect Test Level (`SDHCI_CTRL_CDTEST_INS`).
        CDTEST_INS: [6],
        /// Card Detect Signal Selection (`SDHCI_CTRL_CDTEST_EN`).
        CDTEST_EN: [7],
    }
}

impl HostControl {
    /// `SDHCI_CTRL_SDMA`.
    pub const DMA_SDMA: u8 = 0;
    /// `SDHCI_CTRL_ADMA1`.
    pub const DMA_ADMA1: u8 = 1;
    /// `SDHCI_CTRL_ADMA32`.
    pub const DMA_ADMA32: u8 = 2;
    /// `SDHCI_CTRL_ADMA64` (and `SDHCI_CTRL_ADMA3`).
    pub const DMA_ADMA64: u8 = 3;
}

bitfield! {
    /// Power Control (§2.2.11), 8 bits.
    pub struct PowerControl(u8) {
        /// SD Bus Power (`SDHCI_POWER_ON`).
        POWER_ON: [0],
        /// SD Bus Voltage Select: 5 = 1.8 V (`SDHCI_POWER_180` is 0x0a),
        /// 6 = 3.0 V (`SDHCI_POWER_300` is 0x0c), 7 = 3.3 V
        /// (`SDHCI_POWER_330` is 0x0e).
        VOLTAGE: [1..4],
        /// VDD2 Power On (`SDHCI_VDD2_POWER_ON`, UHS-II / SD Express).
        VDD2_POWER_ON: [4],
        /// VDD2 Voltage Select (`SDHCI_VDD2_POWER_120/180`).
        VDD2_VOLTAGE: [5..8],
    }
}

impl PowerControl {
    /// `SDHCI_POWER_180`: 1.8 V, as the register byte (power off).
    pub const V180: u8 = 0x0a;
    /// `SDHCI_POWER_300`: 3.0 V.
    pub const V300: u8 = 0x0c;
    /// `SDHCI_POWER_330`: 3.3 V.
    pub const V330: u8 = 0x0e;
    /// `SDHCI_POWER_ON` as a byte.
    pub const ON: u8 = 0x01;
}

bitfield! {
    /// Wakeup Control (§2.2.13), 8 bits.
    pub struct WakeUpControl(u8) {
        /// Wakeup Event Enable On Card Interrupt (`SDHCI_WAKE_ON_INT`).
        ON_INT: [0],
        /// Wakeup Event Enable On SD Card Insertion (`SDHCI_WAKE_ON_INSERT`).
        ON_INSERT: [1],
        /// Wakeup Event Enable On SD Card Removal (`SDHCI_WAKE_ON_REMOVE`).
        ON_REMOVE: [2],
    }
}

bitfield! {
    /// Clock Control (§2.2.14), 16 bits.
    pub struct ClockControl(u16) {
        /// Internal Clock Enable (`SDHCI_CLOCK_INT_EN`).
        INT_EN: [0],
        /// Internal Clock Stable (`SDHCI_CLOCK_INT_STABLE`), read-only.
        INT_STABLE: [1],
        /// SD Clock Enable (`SDHCI_CLOCK_CARD_EN`).
        CARD_EN: [2],
        /// PLL Enable (`SDHCI_CLOCK_PLL_EN`, v4.10).
        PLL_EN: [3],
        /// Clock Generator Select, 1 = programmable (`SDHCI_PROG_CLOCK_MODE`).
        PROG_CLOCK_MODE: [5],
        /// Upper bits of the 10-bit divider (`SDHCI_DIV_HI_MASK`, v3.00).
        DIV_HI: [6..8],
        /// SDCLK Frequency Select, low 8 bits of the divider
        /// (`SDHCI_DIV_MASK` at `SDHCI_DIVIDER_SHIFT`).
        DIV_LO: [8..16],
    }
}

impl ClockControl {
    /// The 10-bit divider field value (`div` as `sdhci_calc_clk` encodes it).
    #[inline]
    #[must_use]
    pub const fn divider(self) -> u16 {
        ((self.0 >> 8) & 0xff) | (((self.0 >> 6) & 0x3) << 8)
    }
    /// Encode a 10-bit divider value into the two fields
    /// (`sdhci_calc_clk`'s `clk |= ...` tail).
    #[inline]
    #[must_use]
    pub const fn with_divider(self, div: u16) -> Self {
        let lo = (div & 0xff) << 8;
        let hi = ((div & 0x300) >> 8) << 6;
        Self((self.0 & !0x03c0 & !0xff00) | lo | hi)
    }
}

bitfield! {
    /// Software Reset (§2.2.16), 8 bits. Each bit is write-1-to-start and
    /// clears itself when the reset completes.
    pub struct SoftwareReset(u8) {
        /// Software Reset For All (`SDHCI_RESET_ALL`).
        ALL: [0],
        /// Software Reset For CMD Line (`SDHCI_RESET_CMD`).
        CMD: [1],
        /// Software Reset For DAT Line (`SDHCI_RESET_DATA`).
        DATA: [2],
    }
}

impl SoftwareReset {
    /// `SDHCI_RESET_ALL`.
    pub const RESET_ALL: u8 = 0x01;
    /// `SDHCI_RESET_CMD`.
    pub const RESET_CMD: u8 = 0x02;
    /// `SDHCI_RESET_DATA`.
    pub const RESET_DATA: u8 = 0x04;
}

bitfield! {
    /// Normal and Error Interrupt Status (§2.2.17, §2.2.18), one dword;
    /// the same layout serves `INT_ENABLE` and `SIGNAL_ENABLE`.
    pub struct IntStatus(u32) {
        /// Command Complete (`SDHCI_INT_RESPONSE`).
        RESPONSE: [0],
        /// Transfer Complete (`SDHCI_INT_DATA_END`).
        DATA_END: [1],
        /// Block Gap Event (`SDHCI_INT_BLK_GAP`).
        BLK_GAP: [2],
        /// DMA Interrupt (`SDHCI_INT_DMA_END`): the SDMA boundary was crossed.
        DMA_END: [3],
        /// Buffer Write Ready (`SDHCI_INT_SPACE_AVAIL`).
        SPACE_AVAIL: [4],
        /// Buffer Read Ready (`SDHCI_INT_DATA_AVAIL`).
        DATA_AVAIL: [5],
        /// Card Insertion (`SDHCI_INT_CARD_INSERT`).
        CARD_INSERT: [6],
        /// Card Removal (`SDHCI_INT_CARD_REMOVE`).
        CARD_REMOVE: [7],
        /// Card Interrupt (`SDHCI_INT_CARD_INT`, SDIO).
        CARD_INT: [8],
        /// INT_A / INT_B / INT_C (embedded).
        INT_ABC: [9..12],
        /// Re-Tuning Event (`SDHCI_INT_RETUNE`).
        RETUNE: [12],
        /// FX Event (`SDHCI_INT_FX_EVENT`, v4.10).
        FX_EVENT: [13],
        /// Command Queuing Event (`SDHCI_INT_CQE`).
        CQE: [14],
        /// Error Interrupt (`SDHCI_INT_ERROR`): any error bit below is set.
        ERROR: [15],
        /// Command Timeout Error (`SDHCI_INT_TIMEOUT`).
        TIMEOUT: [16],
        /// Command CRC Error (`SDHCI_INT_CRC`).
        CRC: [17],
        /// Command End Bit Error (`SDHCI_INT_END_BIT`).
        END_BIT: [18],
        /// Command Index Error (`SDHCI_INT_INDEX`).
        INDEX: [19],
        /// Data Timeout Error (`SDHCI_INT_DATA_TIMEOUT`).
        DATA_TIMEOUT: [20],
        /// Data CRC Error (`SDHCI_INT_DATA_CRC`).
        DATA_CRC: [21],
        /// Data End Bit Error (`SDHCI_INT_DATA_END_BIT`).
        DATA_END_BIT: [22],
        /// Current Limit Error (`SDHCI_INT_BUS_POWER`).
        BUS_POWER: [23],
        /// Auto CMD Error (`SDHCI_INT_AUTO_CMD_ERR`).
        AUTO_CMD_ERR: [24],
        /// ADMA Error (`SDHCI_INT_ADMA_ERROR`).
        ADMA_ERROR: [25],
        /// Tuning Error (`SDHCI_INT_TUNING_ERROR`).
        TUNING_ERROR: [26],
        /// Response Error (`SDHCI_INT_RESP_ERR`, v4.00).
        RESP_ERR: [27],
    }
}

impl IntStatus {
    /// `SDHCI_INT_NORMAL_MASK`.
    pub const NORMAL_MASK: u32 = 0x0000_7fff;
    /// `SDHCI_INT_ERROR_MASK`.
    pub const ERROR_MASK: u32 = 0xffff_8000;
    /// `SDHCI_INT_CMD_MASK`: the bits `sdhci_cmd_irq` handles.
    pub const CMD_MASK: u32 = (1 << 0) | (1 << 16) | (1 << 17) | (1 << 18) | (1 << 19) | (1 << 24);
    /// `SDHCI_INT_DATA_MASK`: the bits `sdhci_data_irq` handles.
    pub const DATA_MASK: u32 = (1 << 1)
        | (1 << 3)
        | (1 << 5)
        | (1 << 4)
        | (1 << 20)
        | (1 << 21)
        | (1 << 22)
        | (1 << 25)
        | (1 << 2)
        | (1 << 26);
    /// `SDHCI_INT_ALL_MASK`.
    pub const ALL_MASK: u32 = u32::MAX;
    /// The command error bits (`SDHCI_INT_TIMEOUT | CRC | END_BIT | INDEX`).
    pub const CMD_ERROR_MASK: u32 = (1 << 16) | (1 << 17) | (1 << 18) | (1 << 19);
    /// `sdhci_set_default_irqs`: what Linux enables for every request.
    pub const DEFAULT_IER: u32 = (1 << 23)
        | (1 << 22)
        | (1 << 21)
        | (1 << 20)
        | (1 << 19)
        | (1 << 18)
        | (1 << 17)
        | (1 << 16)
        | (1 << 1)
        | (1 << 0);
    /// The PIO interrupts `sdhci_set_transfer_irqs` toggles.
    pub const PIO_IRQS: u32 = (1 << 5) | (1 << 4);
    /// The DMA interrupts `sdhci_set_transfer_irqs` toggles.
    pub const DMA_IRQS: u32 = (1 << 3) | (1 << 25);
    /// The card-detect pair.
    pub const CARD_DETECT: u32 = (1 << 6) | (1 << 7);
    /// The bits `sdhci_irq` acknowledges in its first write (everything it
    /// understands except card detect, which it re-arms first).
    pub const ACK_MASK: u32 = Self::CMD_MASK | Self::DATA_MASK | (1 << 23);
}

bitfield! {
    /// Auto CMD Error Status (§2.2.19), 16 bits.
    pub struct AutoCmdStatus(u16) {
        /// Auto CMD12 Not Executed.
        NOT_EXECUTED: [0],
        /// Auto CMD Timeout Error (`SDHCI_AUTO_CMD_TIMEOUT`).
        TIMEOUT: [1],
        /// Auto CMD CRC Error (`SDHCI_AUTO_CMD_CRC`).
        CRC: [2],
        /// Auto CMD End Bit Error (`SDHCI_AUTO_CMD_END_BIT`).
        END_BIT: [3],
        /// Auto CMD Index Error (`SDHCI_AUTO_CMD_INDEX`).
        INDEX: [4],
        /// Auto CMD Response Error (`SDHCI_AUTO_CMD_RESP_ERR`, v4.10).
        RESP_ERR: [5],
        /// Command Not Issued By Auto CMD12 Error.
        CMD_NOT_ISSUED: [7],
    }
}

bitfield! {
    /// Host Control 2 (§2.2.20), 16 bits, v3.00.
    pub struct HostControl2(u16) {
        /// UHS Mode Select (`SDHCI_CTRL_UHS_MASK`): 0 SDR12, 1 SDR25, 2
        /// SDR50, 3 SDR104, 4 DDR50, 5 HS400 (non-standard), 7 UHS-II.
        UHS_MODE: [0..3],
        /// 1.8V Signaling Enable (`SDHCI_CTRL_VDD_180`).
        VDD_180: [3],
        /// Driver Strength Select (`SDHCI_CTRL_DRV_TYPE_MASK`): 0 B, 1 A,
        /// 2 C, 3 D.
        DRV_TYPE: [4..6],
        /// Execute Tuning (`SDHCI_CTRL_EXEC_TUNING`).
        EXEC_TUNING: [6],
        /// Sampling Clock Select (`SDHCI_CTRL_TUNED_CLK`).
        TUNED_CLK: [7],
        /// UHS-II Interface Enable (`SDHCI_CTRL_UHS2_ENABLE`).
        UHS2_ENABLE: [8],
        /// ADMA2 Length Mode (`SDHCI_CTRL_ADMA2_LEN_MODE`, 26-bit lengths).
        ADMA2_LEN_MODE: [10],
        /// CMD23 Enable (`SDHCI_CMD23_ENABLE`, v4.10 Auto Select).
        CMD23_ENABLE: [11],
        /// Host Version 4 Enable (`SDHCI_CTRL_V4_MODE`).
        V4_MODE: [12],
        /// 64-bit Addressing (`SDHCI_CTRL_64BIT_ADDR`, v4 mode).
        ADDR_64BIT: [13],
        /// Asynchronous Interrupt Enable (`SDHCI_CTRL_ASYNC_INT_ENABLE`).
        ASYNC_INT_ENABLE: [14],
        /// Preset Value Enable (`SDHCI_CTRL_PRESET_VAL_ENABLE`).
        PRESET_VAL_ENABLE: [15],
    }
}

impl HostControl2 {
    /// `SDHCI_CTRL_UHS_SDR12`.
    pub const UHS_SDR12: u16 = 0;
    /// `SDHCI_CTRL_UHS_SDR25`.
    pub const UHS_SDR25: u16 = 1;
    /// `SDHCI_CTRL_UHS_SDR50`.
    pub const UHS_SDR50: u16 = 2;
    /// `SDHCI_CTRL_UHS_SDR104`.
    pub const UHS_SDR104: u16 = 3;
    /// `SDHCI_CTRL_UHS_DDR50`.
    pub const UHS_DDR50: u16 = 4;
    /// `SDHCI_CTRL_HS400` (non-standard).
    pub const UHS_HS400: u16 = 5;
    /// `SDHCI_CTRL_UHS2`.
    pub const UHS_UHS2: u16 = 7;
    /// `SDHCI_CTRL_DRV_TYPE_B`.
    pub const DRV_B: u16 = 0;
    /// `SDHCI_CTRL_DRV_TYPE_A`.
    pub const DRV_A: u16 = 1;
    /// `SDHCI_CTRL_DRV_TYPE_C`.
    pub const DRV_C: u16 = 2;
    /// `SDHCI_CTRL_DRV_TYPE_D`.
    pub const DRV_D: u16 = 3;
}

bitfield! {
    /// Capabilities, low dword (§2.2.27).
    pub struct Capabilities(u32) {
        /// Timeout Clock Frequency (`SDHCI_TIMEOUT_CLK_MASK`), in kHz or
        /// MHz per `TIMEOUT_CLK_UNIT`; 0 = get it elsewhere.
        TIMEOUT_CLK: [0..6],
        /// Timeout Clock Unit, 1 = MHz (`SDHCI_TIMEOUT_CLK_UNIT`).
        TIMEOUT_CLK_UNIT: [7],
        /// Base Clock Frequency for SD Clock in MHz: 6 bits in 2.00
        /// (`SDHCI_CLOCK_BASE_MASK`), 8 bits from 3.00
        /// (`SDHCI_CLOCK_V3_BASE_MASK`); 0 = get it elsewhere.
        CLOCK_BASE: [8..16],
        /// Max Block Length (`SDHCI_MAX_BLOCK_MASK`): 0 = 512, 1 = 1024,
        /// 2 = 2048; 3 is invalid ("assuming 512 bytes").
        MAX_BLOCK: [16..18],
        /// 8-bit Support for Embedded Device (`SDHCI_CAN_DO_8BIT`).
        CAN_DO_8BIT: [18],
        /// ADMA2 Support (`SDHCI_CAN_DO_ADMA2`).
        CAN_DO_ADMA2: [19],
        /// ADMA1 Support (`SDHCI_CAN_DO_ADMA1`).
        CAN_DO_ADMA1: [20],
        /// High Speed Support (`SDHCI_CAN_DO_HISPD`).
        CAN_DO_HISPD: [21],
        /// SDMA Support (`SDHCI_CAN_DO_SDMA`).
        CAN_DO_SDMA: [22],
        /// Suspend / Resume Support (`SDHCI_CAN_DO_SUSPEND`).
        CAN_DO_SUSPEND: [23],
        /// Voltage Support 3.3 V (`SDHCI_CAN_VDD_330`).
        CAN_VDD_330: [24],
        /// Voltage Support 3.0 V (`SDHCI_CAN_VDD_300`).
        CAN_VDD_300: [25],
        /// Voltage Support 1.8 V (`SDHCI_CAN_VDD_180`).
        CAN_VDD_180: [26],
        /// 64-bit System Address Support for V4 mode (`SDHCI_CAN_64BIT_V4`).
        CAN_64BIT_V4: [27],
        /// 64-bit System Address Support for V3 mode (`SDHCI_CAN_64BIT`).
        CAN_64BIT: [28],
        /// Asynchronous Interrupt Support (`SDHCI_CAN_ASYNC_INT`).
        CAN_ASYNC_INT: [29],
        /// Slot Type: 0 removable, 1 embedded, 2 shared bus.
        SLOT_TYPE: [30..32],
    }
}

impl Capabilities {
    /// `SDHCI_CLOCK_BASE_MASK`: the 2.00 base clock field (6 bits).
    #[inline]
    #[must_use]
    pub const fn clock_base_v2(self) -> u32 {
        (self.0 >> 8) & 0x3f
    }
    /// `SDHCI_CLOCK_V3_BASE_MASK`: the 3.00 base clock field (8 bits).
    #[inline]
    #[must_use]
    pub const fn clock_base_v3(self) -> u32 {
        (self.0 >> 8) & 0xff
    }
}

bitfield! {
    /// Capabilities, high dword (§2.2.28), v3.00.
    pub struct Capabilities1(u32) {
        /// SDR50 Support (`SDHCI_SUPPORT_SDR50`).
        SUPPORT_SDR50: [0],
        /// SDR104 Support (`SDHCI_SUPPORT_SDR104`).
        SUPPORT_SDR104: [1],
        /// DDR50 Support (`SDHCI_SUPPORT_DDR50`).
        SUPPORT_DDR50: [2],
        /// UHS-II Support (`SDHCI_SUPPORT_UHS2`).
        SUPPORT_UHS2: [3],
        /// Driver Type A Support (`SDHCI_DRIVER_TYPE_A`).
        DRIVER_TYPE_A: [4],
        /// Driver Type C Support (`SDHCI_DRIVER_TYPE_C`).
        DRIVER_TYPE_C: [5],
        /// Driver Type D Support (`SDHCI_DRIVER_TYPE_D`).
        DRIVER_TYPE_D: [6],
        /// Timer Count for Re-Tuning (`SDHCI_RETUNING_TIMER_COUNT_MASK`):
        /// `2^(n-1)` seconds, 0 = disabled.
        RETUNING_TIMER_COUNT: [8..12],
        /// Use Tuning for SDR50 (`SDHCI_USE_SDR50_TUNING`).
        USE_SDR50_TUNING: [13],
        /// Re-Tuning Modes (`SDHCI_RETUNING_MODE_MASK`): 0 mode 1, 1 mode
        /// 2, 2 mode 3.
        RETUNING_MODE: [14..16],
        /// Clock Multiplier (`SDHCI_CLOCK_MUL_MASK`): 0 = no programmable
        /// clock mode, else the multiplier minus one.
        CLOCK_MUL: [16..24],
        /// ADMA3 Support (`SDHCI_CAN_DO_ADMA3`).
        CAN_DO_ADMA3: [27],
        /// VDD2 1.8 V Support (`SDHCI_CAN_VDD2_180`).
        CAN_VDD2_180: [28],
        /// HS400 Support (`SDHCI_SUPPORT_HS400`, non-standard: bit 63 of
        /// the capabilities, `SDHCI_QUIRK2_CAPS_BIT63_FOR_HS400`).
        SUPPORT_HS400: [31],
    }
}

/// `SDHCI_TUNING_MODE_1`.
pub const TUNING_MODE_1: u32 = 0;
/// `SDHCI_TUNING_MODE_2`.
pub const TUNING_MODE_2: u32 = 1;
/// `SDHCI_TUNING_MODE_3`.
pub const TUNING_MODE_3: u32 = 2;

bitfield! {
    /// Maximum Current Capabilities (§2.2.29), low dword; each field is
    /// the current in units of `SDHCI_MAX_CURRENT_MULTIPLIER` (4 mA).
    pub struct MaxCurrent(u32) {
        /// Maximum Current for 3.3 V (`SDHCI_MAX_CURRENT_330_MASK`).
        CURRENT_330: [0..8],
        /// Maximum Current for 3.0 V (`SDHCI_MAX_CURRENT_300_MASK`).
        CURRENT_300: [8..16],
        /// Maximum Current for 1.8 V (`SDHCI_MAX_CURRENT_180_MASK`).
        CURRENT_180: [16..24],
    }
}

/// `SDHCI_MAX_CURRENT_MULTIPLIER`: mA per unit of a `MaxCurrent` field.
pub const MAX_CURRENT_MULTIPLIER: u32 = 4;
/// `SDHCI_MAX_CURRENT_LIMIT`: largest field value.
pub const MAX_CURRENT_LIMIT: u32 = 0xff;

impl MaxCurrent {
    /// Maximum current in mA at 3.3 V (`mmc->max_current_330`).
    #[inline]
    #[must_use]
    pub const fn ma_330(self) -> u32 {
        (self.0 & 0xff) * MAX_CURRENT_MULTIPLIER
    }
    /// Maximum current in mA at 3.0 V.
    #[inline]
    #[must_use]
    pub const fn ma_300(self) -> u32 {
        ((self.0 >> 8) & 0xff) * MAX_CURRENT_MULTIPLIER
    }
    /// Maximum current in mA at 1.8 V.
    #[inline]
    #[must_use]
    pub const fn ma_180(self) -> u32 {
        ((self.0 >> 16) & 0xff) * MAX_CURRENT_MULTIPLIER
    }
}

bitfield! {
    /// ADMA Error Status (§2.2.30), 8 bits.
    pub struct AdmaError(u8) {
        /// ADMA Error State: 0 ST_STOP, 1 ST_FDS, 3 ST_TFR.
        STATE: [0..2],
        /// ADMA Length Mismatch Error.
        LEN_MISMATCH: [2],
    }
}

bitfield! {
    /// Preset Value register (§2.2.31 .. §2.2.38), 16 bits.
    pub struct Preset(u16) {
        /// SDCLK/RCLK Frequency Select Value (`SDHCI_PRESET_SDCLK_FREQ_MASK`).
        SDCLK_FREQ: [0..10],
        /// Clock Generator Select (`SDHCI_PRESET_CLKGEN_SEL`): 1 =
        /// programmable clock.
        CLKGEN_SEL: [10],
        /// Driver Strength Select Value (`SDHCI_PRESET_DRV_MASK`).
        DRV: [14..16],
    }
}

bitfield! {
    /// Host Controller Version (§2.2.40), 16 bits.
    pub struct HostVersion(u16) {
        /// Specification Version Number (`SDHCI_SPEC_VER_MASK`): one of
        /// `SPEC_100..=SPEC_420`.
        SPEC_VER: [0..8],
        /// Vendor Version Number (`SDHCI_VENDOR_VER_MASK`).
        VENDOR_VER: [8..16],
    }
}

/// Offset of the Linux-named vendor registers `sdhci-pci-core.c` touches,
/// for callers with those chips (not used by the generic path).
pub mod vendor {
    /// `INTEL_HS400_ES_REG`.
    pub const INTEL_HS400_ES_REG: usize = 0x78;
    /// `INTEL_ACTIVELTR`.
    pub const INTEL_ACTIVELTR: usize = 0x804;
    /// `INTEL_IDLELTR`.
    pub const INTEL_IDLELTR: usize = 0x808;
    /// `O2_SD_VENDOR_SETTING`.
    pub const O2_SD_VENDOR_SETTING: usize = 0x110;
    /// `O2_SD_VENDOR_SETTING2`.
    pub const O2_SD_VENDOR_SETTING2: usize = 0x1c8;
    /// JMicron: bit 0 enables the secondary (MMC) interface (`jmicron_enable_mmc`).
    pub const JMICRON_MMC_ENABLE: usize = 0xc0;
}

/// PCI configuration-space registers of an SDHCI function
/// (`sdhci-pci.h`, SD Host Controller spec §4).
pub mod pci {
    /// `PCI_SLOT_INFO`: slots (bits 6:4, 0-based count) and the first
    /// BAR (bits 2:0).
    pub const SLOT_INFO: u16 = 0x40;
    /// `PCI_SLOT_INFO_FIRST_BAR_MASK`.
    pub const SLOT_INFO_FIRST_BAR_MASK: u8 = 0x07;
    /// `MAX_SLOTS`.
    pub const MAX_SLOTS: u8 = 8;
    /// `PCI_CLASS_SYSTEM_SDHCI` as the 24-bit class code with a zero
    /// programming interface (`SYSTEM_SDHCI` is this `<< 8` in Linux's
    /// `pci_dev.class` units; the mask is `PCI_CLASS_MASK = 0xFFFF00`).
    pub const CLASS_SYSTEM_SDHCI: u32 = 0x08_0500;
    /// `PCI_CLASS_MASK`: match the class and sub-class, not the interface.
    pub const CLASS_MASK: u32 = 0xff_ff00;
    /// `PCI_SDHCI_IFPIO`: programming interface "PIO".
    pub const IF_PIO: u8 = 0x00;
    /// `PCI_SDHCI_IFDMA`: programming interface "DMA".
    pub const IF_DMA: u8 = 0x01;
    /// `PCI_SDHCI_IFVENDOR`: vendor-specific interface ("Aborting").
    pub const IF_VENDOR: u8 = 0x02;

    /// `PCI_SLOT_INFO_SLOTS(x) + 1`: how many slots the function has.
    #[inline]
    #[must_use]
    pub const fn slots(slot_info: u8) -> u8 {
        ((slot_info >> 4) & 7) + 1
    }
    /// The BAR of the first slot (`first_bar & PCI_SLOT_INFO_FIRST_BAR_MASK`).
    #[inline]
    #[must_use]
    pub const fn first_bar(slot_info: u8) -> u8 {
        slot_info & SLOT_INFO_FIRST_BAR_MASK
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn layout_matches_sdhci_h() {
        assert_eq!(BLOCK_SIZE.offset, 0x04);
        assert_eq!(COMMAND.offset, 0x0e);
        assert_eq!(PRESENT_STATE.offset, 0x24);
        assert_eq!(HOST_CONTROL2.offset, 0x3e);
        assert_eq!(CAPABILITIES_1.offset, 0x44);
        assert_eq!(ADMA_ADDRESS_HI.offset, 0x5c);
        assert_eq!(HOST_VERSION.offset, 0xfe);
        assert_eq!(BlockSize::make(7, 512).0, 0x7200);
        assert_eq!(CommandReg::make(17, 0x3a).0, 0x113a);
        assert_eq!(CommandReg::make(17, 0x3a).opcode(), 17);
        assert_eq!(IntStatus::CMD_MASK, 0x010f_0001);
        assert_eq!(IntStatus::DATA_MASK, 0x0670_003e);
        assert_eq!(IntStatus::DEFAULT_IER, 0x00ff_0003);
        assert_eq!(PowerControl::V330, 0x0e);
        assert_eq!(pci::slots(0x31), 4);
        assert_eq!(pci::first_bar(0x31), 1);
    }

    #[test]
    fn clock_divider_fields() {
        for div in [0u16, 1, 2, 0x80, 0xff, 0x100, 0x3ff] {
            let c = ClockControl(0x0005).with_divider(div);
            assert_eq!(c.divider(), div, "{div:#x}");
            assert_eq!(c.0 & 0x1f, 0x0005);
            assert_eq!(c.get(ClockControl::DIV_LO), div & 0xff);
            assert_eq!(c.get(ClockControl::DIV_HI), div >> 8);
        }
        // Linux: clk |= (div & 0xff) << 8; clk |= ((div & 0x300) >> 8) << 6
        let div = 0x2ab_u16;
        let linux = ((div & 0xff) << 8) | (((div & 0x300) >> 8) << 6);
        assert_eq!(ClockControl(0).with_divider(div).0, linux);
    }

    #[test]
    fn present_state_and_caps_helpers() {
        let ps = PresentState(1 << 20);
        assert!(ps.dat0_high());
        assert!(!PresentState(0).dat0_high());
        let caps = Capabilities(0x0578_34b4); // QEMU sdhci-pci default capareg
        assert_eq!(caps.get(Capabilities::TIMEOUT_CLK), 0x34);
        assert!(caps.is_set(Capabilities::TIMEOUT_CLK_UNIT));
        assert_eq!(caps.clock_base_v2(), 0x34);
        assert_eq!(caps.clock_base_v3(), 0x34);
        assert!(caps.is_set(Capabilities::CAN_DO_ADMA2));
        assert!(caps.is_set(Capabilities::CAN_DO_SDMA));
        assert!(caps.is_set(Capabilities::CAN_VDD_330));
        assert!(caps.is_set(Capabilities::CAN_VDD_180));
        assert!(!caps.is_set(Capabilities::CAN_64BIT));
        let mc = MaxCurrent(0x0000_0132);
        assert_eq!(mc.ma_330(), 0x32 * 4);
        assert_eq!(mc.ma_300(), 4);
        assert_eq!(mc.ma_180(), 0);
        assert_eq!(
            HostVersion(0x0102).get(HostVersion::SPEC_VER),
            u16::from(SPEC_300)
        );
    }
}
