//! Register map of the RTL8169/8168/8101/8125 family (Linux `r8169_main.c`:
//! `enum rtl_registers`, `enum rtl8168_8101_registers`, `enum
//! rtl8168_registers`, `enum rtl8125_registers`, `enum rtl_register_content`).
//!
//! Offsets are bytes from the start of the MMIO BAR (BAR2 on PCI parts, the
//! first memory BAR in general; Linux uses the first `IORESOURCE_MEM`
//! region). The r8169 register file is byte-addressed with mixed widths, so
//! every register is declared with the width Linux accesses it at
//! (`RTL_W8`/`RTL_W16`/`RTL_W32`). Names match Linux's enumerators with the
//! case of a Rust constant, so `ChipCmd` is [`CHIP_CMD`], `TxPoll_8125` is
//! [`TX_POLL_8125`] and `RX128_INT_EN` is [`rxcfg::RX128_INT_EN`].
//!
//! Registers whose bits overlap across chip generations (`RxConfig`,
//! `Config2`, `Config5`, `CPlusCmd`) are declared as plain masks in a
//! submodule, because [`bitfield!`] rejects overlapping fields; the rest are
//! `bitfield!` types.

use hw::bitfield;

hw::regs! {
    /// Every MMIO register of the RTL8169/8168/8101/8125 family, by Linux name
    /// (`enum rtl_registers`, `rtl8168_8101_registers`, `rtl8168_registers`,
    /// `rtl8125_registers`). Aliases at one offset (`EarlyTxThres`/`MaxTxPacketSize`,
    /// `FuncEvent`/`MISC`, ...) each have a row; a tracer names the first.
    /// Interrupt masks and the per-vector acknowledge never publish memory
    /// (`unordered`).
    pub map R8169 {
        /// `MAC0`: Ethernet hardware address, bytes 0..4 (32-bit write).
        MAC0: u32 = 0x00;
        /// `MAC4`: hardware address bytes 4..6 (32-bit write; upper half ignored).
        MAC4: u32 = 0x04;
        /// `MAR0`: multicast filter, low dword.
        MAR0: u32 = 0x08;
        /// `MAR0 + 4`: multicast filter, high dword.
        MAR4: u32 = 0x0c;
        /// `CounterAddrLow`: tally counter DMA address, low dword, with the
        /// `CounterReset`/`CounterDump` command bits.
        COUNTER_ADDR_LOW: u32 = 0x10;
        /// `CounterAddrHigh`.
        COUNTER_ADDR_HIGH: u32 = 0x14;
        /// `TxDescStartAddrLow`.
        TX_DESC_START_ADDR_LOW: u32 = 0x20;
        /// `TxDescStartAddrHigh`.
        TX_DESC_START_ADDR_HIGH: u32 = 0x24;
        /// `TxHDescStartAddrLow` (high-priority queue, unused by Linux).
        TX_HDESC_START_ADDR_LOW: u32 = 0x28;
        /// `TxHDescStartAddrHigh`.
        TX_HDESC_START_ADDR_HIGH: u32 = 0x2c;
        /// `FLASH`.
        FLASH: u32 = 0x30;
        /// `ERSR`.
        ERSR: u8 = 0x36;
        /// `ChipCmd`.
        CHIP_CMD: ChipCmd = 0x37;
        /// `TxPoll` (8169/8168/8101).
        TX_POLL: TxPoll = 0x38;
        /// `IntrMask` (16-bit, 8169/8168/8101).
        INTR_MASK: u16 = 0x3c, unordered;
        /// `IntrStatus` (16-bit, 8169/8168/8101), write-1-to-clear.
        INTR_STATUS: u16 = 0x3e;
        /// `TxConfig`: the chip version lives in bits 31:20 (`xid`).
        TX_CONFIG: u32 = 0x40;
        /// `TX_CONFIG_V2`: the extended chip version id (RTL9151AS).
        TX_CONFIG_V2: u32 = 0x60b0;
        /// `RxConfig`.
        RX_CONFIG: u32 = 0x44;
        /// `Cfg9346`: the configuration register lock.
        CFG9346: u8 = 0x50;
        /// `Config0`.
        CONFIG0: u8 = 0x51;
        /// `Config1`.
        CONFIG1: u8 = 0x52;
        /// `Config2`.
        CONFIG2: u8 = 0x53;
        /// `Config3`.
        CONFIG3: u8 = 0x54;
        /// `Config4`.
        CONFIG4: u8 = 0x55;
        /// `Config5`.
        CONFIG5: u8 = 0x56;
        /// `PHYAR`: the MDIO window of the 8169/8168 (`r8169_mdio_write()`).
        PHYAR: Phyar = 0x60;
        /// `PHYstatus`.
        PHY_STATUS: PhyStatus = 0x6c;
        /// `RxMaxSize`.
        RX_MAX_SIZE: u16 = 0xda;
        /// `CPlusCmd`.
        CPLUS_CMD: u16 = 0xe0;
        /// `IntrMitigate`: interrupt coalescing (see [`crate::irq::Coalesce`]).
        INTR_MITIGATE: u16 = 0xe2;
        /// `RxDescAddrLow`.
        RX_DESC_ADDR_LOW: u32 = 0xe4;
        /// `RxDescAddrHigh`.
        RX_DESC_ADDR_HIGH: u32 = 0xe8;
        /// `EarlyTxThres` (8169, unit of 32 bytes) and `MaxTxPacketSize`
        /// (8101/8168, unit of 128 bytes) share this offset.
        EARLY_TX_THRES: u8 = 0xec;
        /// `MaxTxPacketSize` (alias of [`EARLY_TX_THRES`] on 8101/8168).
        MAX_TX_PACKET_SIZE: u8 = 0xec;
        /// `FuncEvent` (and `MISC` on 8168e and later).
        FUNC_EVENT: u32 = 0xf0;
        /// `FuncEventMask`.
        FUNC_EVENT_MASK: u32 = 0xf4;
        /// `FuncPresetState`.
        FUNC_PRESET_STATE: u32 = 0xf8;
        /// `IBCR0` (8168ep CMAC).
        IBCR0: u8 = 0xf8;
        /// `IBCR2`.
        IBCR2: u8 = 0xf9;
        /// `IBIMR0`.
        IBIMR0: u8 = 0xfa;
        /// `IBISR0`.
        IBISR0: u8 = 0xfb;
        /// `FuncForceEvent`.
        FUNC_FORCE_EVENT: u32 = 0xfc;
        /// The undocumented register `rtl8169_set_magic_reg()` writes on
        /// RTL8169sc (also `EPHY_RXER_NUM` on 8168).
        MAGIC_7C: u32 = 0x7c;
        /// "set undocumented MAC Reg C+CR Offset 0x82h" (`rtl8169_init_phy()`,
        /// 8169 only).
        REG_82: u8 = 0x82;
        /// `CSIDR`: CSI (configuration space indirect) data.
        CSIDR: u32 = 0x64;
        /// `CSIAR`: CSI address/command.
        CSIAR: Csiar = 0x68;
        /// `PMCH`.
        PMCH: Pmch = 0x6f;
        /// `EPHYAR`: PCIe PHY (EPHY) window.
        EPHYAR: Ephyar = 0x80;
        /// `DLLPR`.
        DLLPR: Dllpr = 0xd0;
        /// `DBG_REG`.
        DBG_REG: DbgReg = 0xd1;
        /// `TWSI`.
        TWSI: u8 = 0xd2;
        /// `MCU`.
        MCU: Mcu = 0xd3;
        /// `EFUSEAR`.
        EFUSEAR: Efusear = 0xdc;
        /// `MISC_1`.
        MISC_1: Misc1 = 0xf2;
        /// `LED_CTRL` (8168).
        LED_CTRL: u16 = 0x18;
        /// `LED_FREQ`.
        LED_FREQ: u8 = 0x1a;
        /// `EEE_LED`.
        EEE_LED: u8 = 0x1b;
        /// `ERIDR`: ERI (extended register interface) data.
        ERIDR: u32 = 0x70;
        /// `ERIAR`: ERI address/command.
        ERIAR: Eriar = 0x74;
        /// `EPHY_RXER_NUM`.
        EPHY_RXER_NUM: u32 = 0x7c;
        /// `OCPDR`: MAC OCP data / GPHY data on 8168dp.
        OCPDR: Ocpdr = 0xb0;
        /// `OCPAR`: 8168dp OCP address.
        OCPAR: Ocpar = 0xb4;
        /// `GPHY_OCP`: the GPHY OCP window of 8168g and later.
        GPHY_OCP: Ocpdr = 0xb8;
        /// `RDSAR1` (8168c only).
        RDSAR1: u32 = 0xd0;
        /// The 32-bit register at `0xd0` whose bit 17 gates MDIO on 8168dp
        /// (`R8168DP_1_MDIO_ACCESS_BIT`, `r8168dp_2_mdio_start()`).
        DP_MDIO_ACCESS: u32 = 0xd0;
        /// `MISC` (8168e and later; same offset as `FuncEvent`).
        MISC: Misc = 0xf0;
        /// `COMBO_LTR_EXTEND`.
        COMBO_LTR_EXTEND: u8 = 0xb6;
        /// `LEDSEL0`.
        LEDSEL0: u16 = 0x18;
        /// `INT_CFG0_8125`.
        INT_CFG0_8125: IntCfg0 = 0x34;
        /// `IntrMask_8125` (32-bit).
        INTR_MASK_8125: u32 = 0x38, unordered;
        /// `IntrStatus_8125` (32-bit), write-1-to-clear.
        INTR_STATUS_8125: u32 = 0x3c;
        /// `INT_CFG1_8125`.
        INT_CFG1_8125: u16 = 0x7a;
        /// `LEDSEL2`.
        LEDSEL2: u16 = 0x84;
        /// `LEDSEL1`.
        LEDSEL1: u16 = 0x86;
        /// `TxPoll_8125` (16-bit; `BIT(0)` is the normal-priority poll).
        TX_POLL_8125: u16 = 0x90;
        /// `LEDSEL3`.
        LEDSEL3: u16 = 0x96;
        /// `RDSAR_Q1_LOW`: Rx descriptor start address of queue 1 (8127 RSS).
        RDSAR_Q1_LOW: u32 = 0x4000;
        /// `RSS_CTRL_8125`.
        RSS_CTRL_8125: RssCtrl = 0x4500;
        /// `Q_NUM_CTRL_8125`.
        Q_NUM_CTRL_8125: u16 = 0x4800;
        /// `EEE_TXIDLE_TIMER_8125`.
        EEE_TXIDLE_TIMER_8125: u16 = 0x6048;
        /// `IMR_CLEAR_VEC_MAP_REG`.
        IMR_CLEAR_VEC_MAP_REG: u32 = 0x0d00, unordered;
        /// `ISR_VEC_MAP_REG`: write-1-to-clear one vector's cause
        /// (`rtl8169_clear_hw_isr()`); it publishes no memory (the Rx rings
        /// have no doorbell), so it is as unordered as the masks.
        ISR_VEC_MAP_REG: u32 = 0x0d04, unordered;
        /// `IMR_SET_VEC_MAP_REG`.
        IMR_SET_VEC_MAP_REG: u32 = 0x0d0c, unordered;
        /// `RTL_DESC_TYPE_CTRL`.
        RTL_DESC_TYPE_CTRL: u8 = 0xd8;
        /// The 16-bit register at `0x382` `rtl_hw_start_8125_common()` writes `0x221b` to.
        REG_382: u16 = 0x382;
        /// The 16-bit register at `0x1880` `rtl_hw_start_8125_common()` clears `0x30` in.
        REG_1880: u16 = 0x1880;
        /// `R8127_SDS_CMD`.
        R8127_SDS_CMD: u16 = 0x2348;
        /// `R8127_SDS_ADDR`.
        R8127_SDS_ADDR: u16 = 0x234a;
        /// `R8127_SDS_DATA_IN`.
        R8127_SDS_DATA_IN: u16 = 0x234c;
        /// `R8127_SDS_DATA_OUT`.
        R8127_SDS_DATA_OUT: u16 = 0x234e;
        /// The SerDes PHY reset bit register of `r8127_sfp_sds_phy_reset()`.
        SDS_PHY_RESET_2350: u8 = 0x2350;
        /// `0x233a`.
        SDS_233A: u16 = 0x233a;
        /// `0x233e`.
        SDS_233E: u16 = 0x233e;
    }
}

// ---------------------------------------------------------------------------
// `enum rtl_registers`
// ---------------------------------------------------------------------------

/// `NoEarlyTx`: "Max value : no early transmit."
pub const NO_EARLY_TX: u8 = 0x3f;
/// `TxPacketMax`: `8064 >> 7`.
pub const TX_PACKET_MAX: u8 = (8064 >> 7) as u8;
/// `EarlySize`.
pub const EARLY_SIZE: u8 = 0x27;

// MAC OCP addresses (`enum rtl_registers` tail): accessed through
// [`OCPDR`], not as MMIO offsets.

/// `ALDPS_LTR` (MAC OCP).
pub const ALDPS_LTR: u16 = 0xe0a2;
/// `LTR_OBFF_LOCK` (MAC OCP).
pub const LTR_OBFF_LOCK: u16 = 0xe032;
/// `LTR_SNOOP` (MAC OCP).
pub const LTR_SNOOP: u16 = 0xe034;
/// `SEND_LTR_MSG` (MAC OCP).
pub const SEND_LTR_MSG: u16 = 0xe038;
/// `ALDPS_LTR_EN`.
pub const ALDPS_LTR_EN: u16 = 1 << 0;
/// `LTR_OBFF_LOCK_EN`.
pub const LTR_OBFF_LOCK_EN: u16 = 1 << 0;
/// `LINK_SPEED_CHANGE_EN`.
pub const LINK_SPEED_CHANGE_EN: u16 = 1 << 14;
/// `LTR_SNOOP_EN`: `GENMASK(15, 14)`.
pub const LTR_SNOOP_EN: u16 = 0xc000;
/// `LTR_MSG_EN`.
pub const LTR_MSG_EN: u16 = 1 << 0;
/// `OCP_STD_PHY_BASE`: where the standard MII registers sit in the GPHY OCP
/// space of 8168g and later (`r8168g_mdio_write()`).
pub const OCP_STD_PHY_BASE: u16 = 0xa400;
/// `RTL_PKG_DETECT` (MAC OCP, 8116AF detection).
pub const RTL_PKG_DETECT: u16 = 0xdc00;
/// `RTL_PKG_DETECT_MASK`.
pub const RTL_PKG_DETECT_MASK: u16 = 0x0078;
/// `RTL_PKG_DETECT_8116AF`.
pub const RTL_PKG_DETECT_8116AF: u16 = 0x0030;
/// `RTL_INT_HW_ID` (MAC OCP).
pub const RTL_INT_HW_ID: u16 = 0xd006;
/// `RTL_INT_HW_ID_MASK`.
pub const RTL_INT_HW_ID_MASK: u16 = 0x00ff;
/// `RTL_INT_HW_ID_8116AF`.
pub const RTL_INT_HW_ID_8116AF: u16 = 0x0000;
/// `OCP_SDS_ADDR_REG` (MAC OCP, 8127 SerDes).
pub const OCP_SDS_ADDR_REG: u16 = 0xeb10;
/// `OCP_SDS_CMD_REG`.
pub const OCP_SDS_CMD_REG: u16 = 0xeb0e;
/// `OCP_SDS_DATA_REG`.
pub const OCP_SDS_DATA_REG: u16 = 0xeb14;
/// `SDS_CMD_READ`.
pub const SDS_CMD_READ: u16 = 0x0001;

// ---------------------------------------------------------------------------
// `enum rtl8168_8101_registers`
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// `enum rtl8168_registers`
// ---------------------------------------------------------------------------

/// `R8168DP_1_MDIO_ACCESS_BIT`.
pub const R8168DP_1_MDIO_ACCESS_BIT: u32 = 0x0002_0000;
/// `COMBO_LTR_EXTEND_EN`.
pub const COMBO_LTR_EXTEND_EN: u8 = 1 << 0;

// ---------------------------------------------------------------------------
// `enum rtl8125_registers`
// ---------------------------------------------------------------------------

/// `MAC0_BKP`: the backup copy of the MAC address 8125 parts keep.
pub const MAC0_BKP: usize = 0x19e0;
/// `RSS_KEY_REG`.
pub const RSS_KEY_REG: usize = 0x4600;
/// `RSS_INDIRECTION_TBL_REG`.
pub const RSS_INDIRECTION_TBL_REG: usize = 0x4700;
/// `RTL_DESC_TYPE_RSS`.
pub const RTL_DESC_TYPE_RSS: u8 = 1 << 1;
/// First of the 8125 interrupt coalescing registers cleared in
/// `rtl_hw_start_8125()` (`for (i = 0xa00; i < 0xb00; i += 4)`).
pub const COALESCE_8125_START: usize = 0xa00;
/// End (exclusive) of the coalescing block on 8125A/D/BP/CP and 8127.
pub const COALESCE_8125_END: usize = 0xb00;
/// End (exclusive) of the coalescing block on 8125B and 8126A.
pub const COALESCE_8125B_END: usize = 0xa80;
/// `MSIX_ID_VEC_MAP_LINKCHG`.
pub const MSIX_ID_VEC_MAP_LINKCHG: u32 = 29;
/// `LEDSEL_MASK_8125`.
pub const LEDSEL_MASK_8125: u16 = 0x23f;
/// `R8127_SDS_CMD_EXEC`.
pub const R8127_SDS_CMD_EXEC: u16 = 1 << 0;
/// `R8127_SDS_CMD_WE`.
pub const R8127_SDS_CMD_WE: u16 = 1 << 1;

// ---------------------------------------------------------------------------
// `enum rtl_register_content`
// ---------------------------------------------------------------------------

bitfield! {
    /// `ChipCmd` bits (`ChipCmdBits`).
    pub struct ChipCmd(u8) {
        /// `RxBufEmpty`.
        RX_BUF_EMPTY: [0],
        /// `CmdTxEnb`.
        TX_ENB: [2],
        /// `CmdRxEnb`.
        RX_ENB: [3],
        /// `CmdReset`: self-clearing software reset.
        RESET: [4],
        /// `StopReq`.
        STOP_REQ: [7],
    }
}

bitfield! {
    /// `TxPoll` bits ("TXPoll register p.5").
    pub struct TxPoll(u8) {
        /// `FSWInt`: forced software interrupt.
        FSW_INT: [0],
        /// `NPQ`: poll the normal-priority queue.
        NPQ: [6],
        /// `HPQ`: poll the high-priority queue.
        HPQ: [7],
    }
}

/// `TxPoll_8125`'s normal-priority poll bit (`rtl8169_doorbell()`: `BIT(0)`).
pub const TX_POLL_8125_NPQ: u16 = 1 << 0;

bitfield! {
    /// Interrupt status/mask bits (`InterruptStatusBits`), shared by the
    /// 16-bit `IntrStatus`/`IntrMask` and the low half of the 32-bit 8125
    /// registers. Bits 29/8/0 are the 8125 multi-vector names
    /// (`ISRIMR_LINKCHG`, `ISRIMR_TOK_Q0`, `ISRIMR_ROK_Q0`).
    pub struct IntrStatus(u32) {
        /// `RxOK` / `ISRIMR_ROK_Q0`.
        RX_OK: [0],
        /// `RxErr`.
        RX_ERR: [1],
        /// `TxOK`.
        TX_OK: [2],
        /// `TxErr`.
        TX_ERR: [3],
        /// `RxOverflow`.
        RX_OVERFLOW: [4],
        /// `LinkChg`.
        LINK_CHG: [5],
        /// `RxFIFOOver`.
        RX_FIFO_OVER: [6],
        /// `TxDescUnavail`.
        TX_DESC_UNAVAIL: [7],
        /// `SWInt` / `ISRIMR_TOK_Q0`.
        SW_INT: [8],
        /// `PCSTimeout`.
        PCS_TIMEOUT: [14],
        /// `SYSErr`.
        SYS_ERR: [15],
        /// `ISRIMR_LINKCHG` (8125 vector-mapped mode).
        LINK_CHG_8125: [29],
    }
}

impl IntrStatus {
    /// `ISRIMR_TOK_Q0`: Tx OK, queue 0 (vector-mapped 8125).
    pub const TOK_Q0: hw::Field<u32> = Self::SW_INT;
    /// `ISRIMR_ROK_Q0`: Rx OK, queue 0 (vector-mapped 8125).
    pub const ROK_Q0: hw::Field<u32> = Self::RX_OK;
}

/// `TxConfig` bits.
pub mod txcfg {
    /// `TxInterFrameGapShift`.
    pub const INTER_FRAME_GAP_SHIFT: u32 = 24;
    /// `TxDMAShift`: "DMA burst value (0-7) is shift this many bits".
    pub const DMA_SHIFT: u32 = 8;
    /// `TX_DMA_BURST`: "Maximum PCI burst, '7' is unlimited".
    pub const TX_DMA_BURST: u32 = 7;
    /// `InterFrameGap`: "3 means InterFrameGap = the shortest one".
    pub const INTER_FRAME_GAP: u32 = 0x03;
    /// `TXCFG_AUTO_FIFO` (8111e-vl).
    pub const AUTO_FIFO: u32 = 1 << 7;
    /// `TXCFG_EMPTY` (8111e-vl).
    pub const EMPTY: u32 = 1 << 11;
    /// The chip id field: `(txconfig >> 20) & 0xfcf` (`rtl_init_one()`).
    #[inline]
    #[must_use]
    pub const fn xid(txconfig: u32) -> u32 {
        (txconfig >> 20) & 0xfcf
    }
}

/// `RxConfig` bits.
pub mod rxcfg {
    /// `AcceptErr`.
    pub const ACCEPT_ERR: u32 = 0x20;
    /// `AcceptRunt`.
    pub const ACCEPT_RUNT: u32 = 0x10;
    /// `RX_CONFIG_ACCEPT_ERR_MASK`.
    pub const ACCEPT_ERR_MASK: u32 = 0x30;
    /// `AcceptBroadcast`.
    pub const ACCEPT_BROADCAST: u32 = 0x08;
    /// `AcceptMulticast`.
    pub const ACCEPT_MULTICAST: u32 = 0x04;
    /// `AcceptMyPhys`.
    pub const ACCEPT_MY_PHYS: u32 = 0x02;
    /// `AcceptAllPhys`.
    pub const ACCEPT_ALL_PHYS: u32 = 0x01;
    /// `RX_CONFIG_ACCEPT_OK_MASK`.
    pub const ACCEPT_OK_MASK: u32 = 0x0f;
    /// `RX_CONFIG_ACCEPT_MASK`.
    pub const ACCEPT_MASK: u32 = 0x3f;
    /// `RXCFG_DMA_SHIFT`.
    pub const DMA_SHIFT: u32 = 8;
    /// `RX_DMA_BURST`: "Unlimited maximum PCI burst."
    pub const RX_DMA_BURST: u32 = 7 << DMA_SHIFT;
    /// `RX_EARLY_OFF`.
    pub const RX_EARLY_OFF: u32 = 1 << 11;
    /// `RX_PAUSE_SLOT_ON` (8125b and later; same bit as `RX_EARLY_OFF`).
    pub const RX_PAUSE_SLOT_ON: u32 = 1 << 11;
    /// `RXCFG_FIFO_SHIFT`.
    pub const FIFO_SHIFT: u32 = 13;
    /// `RX_FIFO_THRESH`: "No threshold before first PCI xfer".
    pub const RX_FIFO_THRESH: u32 = 7 << FIFO_SHIFT;
    /// `RX_MULTI_EN` (8111c only).
    pub const RX_MULTI_EN: u32 = 1 << 14;
    /// `RX128_INT_EN` (8111c and later).
    pub const RX128_INT_EN: u32 = 1 << 15;
    /// `RX_VLAN_INNER_8125`.
    pub const RX_VLAN_INNER_8125: u32 = 1 << 22;
    /// `RX_VLAN_OUTER_8125`.
    pub const RX_VLAN_OUTER_8125: u32 = 1 << 23;
    /// `RX_VLAN_8125`.
    pub const RX_VLAN_8125: u32 = RX_VLAN_INNER_8125 | RX_VLAN_OUTER_8125;
    /// `RX_FETCH_DFLT_8125`.
    pub const RX_FETCH_DFLT_8125: u32 = 8 << 27;
}

/// `Cfg9346` values (`Cfg9346Bits`).
pub mod cfg9346 {
    /// `Cfg9346_Lock`.
    pub const LOCK: u8 = 0x00;
    /// `Cfg9346_Unlock`.
    pub const UNLOCK: u8 = 0xc0;
}

/// `Config1` bits ("Config1 register p.24").
pub mod config1 {
    /// `LEDS1`.
    pub const LEDS1: u8 = 1 << 7;
    /// `LEDS0`.
    pub const LEDS0: u8 = 1 << 6;
    /// `Speed_down`.
    pub const SPEED_DOWN: u8 = 1 << 4;
    /// `MEMMAP`.
    pub const MEMMAP: u8 = 1 << 3;
    /// `IOMAP`.
    pub const IOMAP: u8 = 1 << 2;
    /// `VPD`.
    pub const VPD: u8 = 1 << 1;
    /// `PMEnable`: Power Management Enable.
    pub const PM_ENABLE: u8 = 1 << 0;
}

/// `Config2` bits ("Config2 register p. 25").
pub mod config2 {
    /// `ClkReqEn`: Clock Request Enable.
    pub const CLK_REQ_EN: u8 = 1 << 7;
    /// `MSIEnable` (8169 only; reserved on 8168).
    pub const MSI_ENABLE: u8 = 1 << 5;
    /// `PME_SIGNAL` (8168c and later; same bit as `MSIEnable`).
    pub const PME_SIGNAL: u8 = 1 << 5;
    /// `PCI_Clock_66MHz`.
    pub const PCI_CLOCK_66MHZ: u8 = 0x01;
    /// `PCI_Clock_33MHz`.
    pub const PCI_CLOCK_33MHZ: u8 = 0x00;
}

/// `Config3` bits ("Config3 register p.25").
pub mod config3 {
    /// `MagicPacket`: wake up on a Magic Packet.
    pub const MAGIC_PACKET: u8 = 1 << 5;
    /// `LinkUp`: wake up when the cable connection is re-established.
    pub const LINK_UP: u8 = 1 << 4;
    /// `Jumbo_En0` (8168 only).
    pub const JUMBO_EN0: u8 = 1 << 2;
    /// `Rdy_to_L23`: L23 enable.
    pub const RDY_TO_L23: u8 = 1 << 1;
    /// `Beacon_en` (8168 only).
    pub const BEACON_EN: u8 = 1 << 0;
}

/// `Config4` bits.
pub mod config4 {
    /// `Jumbo_En1` (8168 only).
    pub const JUMBO_EN1: u8 = 1 << 1;
    /// `BIT(0)`: the jumbo bit of 8168b and 8168dp (`rtl_jumbo_config()`).
    pub const BIT0: u8 = 1 << 0;
}

/// `Config5` bits ("Config5 register p.27").
pub mod config5 {
    /// `BWF`: accept broadcast wakeup frame.
    pub const BWF: u8 = 1 << 6;
    /// `MWF`: accept multicast wakeup frame.
    pub const MWF: u8 = 1 << 5;
    /// `UWF`: accept unicast wakeup frame.
    pub const UWF: u8 = 1 << 4;
    /// `Spi_en`.
    pub const SPI_EN: u8 = 1 << 3;
    /// `LanWake`.
    pub const LAN_WAKE: u8 = 1 << 1;
    /// `PMEStatus`.
    pub const PME_STATUS: u8 = 1 << 0;
    /// `ASPM_en` (same bit as `PMEStatus`).
    pub const ASPM_EN: u8 = 1 << 0;
}

/// `CPlusCmd` bits ("CPlusCmd p.31").
pub mod cpcmd {
    /// `EnableBist` (8168 8101).
    pub const ENABLE_BIST: u16 = 1 << 15;
    /// `Mac_dbgo_oe` (8168 8101).
    pub const MAC_DBGO_OE: u16 = 1 << 14;
    /// `EnAnaPLL` (8169).
    pub const EN_ANA_PLL: u16 = 1 << 14;
    /// `Normal_mode` (unused).
    pub const NORMAL_MODE: u16 = 1 << 13;
    /// `Force_half_dup`.
    pub const FORCE_HALF_DUP: u16 = 1 << 12;
    /// `Force_rxflow_en`.
    pub const FORCE_RXFLOW_EN: u16 = 1 << 11;
    /// `Force_txflow_en`.
    pub const FORCE_TXFLOW_EN: u16 = 1 << 10;
    /// `Cxpl_dbg_sel`.
    pub const CXPL_DBG_SEL: u16 = 1 << 9;
    /// `ASF`.
    pub const ASF: u16 = 1 << 8;
    /// `PktCntrDisable`.
    pub const PKT_CNTR_DISABLE: u16 = 1 << 7;
    /// `Mac_dbgo_sel`.
    pub const MAC_DBGO_SEL: u16 = 0x001c;
    /// `RxVlan`.
    pub const RX_VLAN: u16 = 1 << 6;
    /// `RxChkSum`.
    pub const RX_CHK_SUM: u16 = 1 << 5;
    /// `PCIDAC`.
    pub const PCIDAC: u16 = 1 << 4;
    /// `PCIMulRW`.
    pub const PCI_MUL_RW: u16 = 1 << 3;
    /// `INTT_MASK`: `GENMASK(1, 0)`, the coalescing timer scale.
    pub const INTT_MASK: u16 = 0x0003;
    /// `CPCMD_MASK`: what `rtl_init_one()` keeps of the reset value.
    pub const CPCMD_MASK: u16 = NORMAL_MODE | RX_VLAN | RX_CHK_SUM | INTT_MASK;
}

bitfield! {
    /// `PHYstatus` bits (`rtl8169_PHYstatus`).
    pub struct PhyStatus(u8) {
        /// `FullDup`.
        FULL_DUP: [0],
        /// `LinkStatus`.
        LINK_STATUS: [1],
        /// `_10bps`.
        SPEED_10: [2],
        /// `_100bps`.
        SPEED_100: [3],
        /// `_1000bpsF`.
        SPEED_1000F: [4],
        /// `RxFlowCtrl`.
        RX_FLOW_CTRL: [5],
        /// `TxFlowCtrl`.
        TX_FLOW_CTRL: [6],
        /// `TBI_Enable`.
        TBI_ENABLE: [7],
    }
}

/// `CounterReset` (in `CounterAddrLow`).
pub const COUNTER_RESET: u32 = 0x1;
/// `CounterDump` (in `CounterAddrLow`).
pub const COUNTER_DUMP: u32 = 0x8;
/// `MagicPacket_v2`: the ERI `0xdc` magic-packet enable of 8168evl and later.
pub const MAGIC_PACKET_V2: u32 = 1 << 16;

// ---------------------------------------------------------------------------
// Indirect access windows
// ---------------------------------------------------------------------------

bitfield! {
    /// `PHYAR`: `0x80000000 | (reg & 0x1f) << 16 | (value & 0xffff)`.
    pub struct Phyar(u32) {
        /// Data.
        DATA: [0..16],
        /// Register number.
        REG: [16..21],
        /// Write command on write; busy/done flag on read
        /// (`rtl_phyar_cond`).
        FLAG: [31],
    }
}

bitfield! {
    /// `EPHYAR`: `EPHYAR_WRITE_CMD | (value & EPHYAR_DATA_MASK) | (reg_addr &
    /// EPHYAR_REG_MASK) << EPHYAR_REG_SHIFT`.
    pub struct Ephyar(u32) {
        /// `EPHYAR_DATA_MASK`.
        DATA: [0..16],
        /// `EPHYAR_REG_MASK` at `EPHYAR_REG_SHIFT`.
        REG: [16..21],
        /// `EPHYAR_FLAG` / `EPHYAR_WRITE_CMD`.
        FLAG: [31],
    }
}

bitfield! {
    /// `ERIAR`: `ERIAR_WRITE_CMD | type | mask | addr`.
    pub struct Eriar(u32) {
        /// Address (dword aligned, `ERIAR_ADDR_BYTE_ALIGN`).
        ADDR: [0..12],
        /// Byte-enable mask (`ERIAR_MASK_*` >> 12).
        MASK: [12..16],
        /// `ERIAR_TYPE_SHIFT`: `EXGMAC` 0, `MSIX` 1, `ASF`/`OOB` 2.
        TYPE: [16..18],
        /// The 8168fp OOB base `r8168fp_adjust_ocp_cmd()` ORs in
        /// (`0xf70 << 18`).
        OOB_BASE: [18..30],
        /// `ERIAR_FLAG` / `ERIAR_WRITE_CMD`.
        FLAG: [31],
    }
}

/// `ERIAR_TYPE_*` values for [`Eriar::TYPE`].
pub mod eri_type {
    /// `ERIAR_EXGMAC`.
    pub const EXGMAC: u32 = 0x00;
    /// `ERIAR_MSIX`.
    pub const MSIX: u32 = 0x01;
    /// `ERIAR_ASF` / `ERIAR_OOB`.
    pub const OOB: u32 = 0x02;
}

/// `ERIAR_MASK_*` byte enables, as the 4-bit field value.
pub mod eri_mask {
    /// `ERIAR_MASK_0001`.
    pub const M0001: u32 = 0x1;
    /// `ERIAR_MASK_0011`.
    pub const M0011: u32 = 0x3;
    /// `ERIAR_MASK_0100`.
    pub const M0100: u32 = 0x4;
    /// `ERIAR_MASK_0101`.
    pub const M0101: u32 = 0x5;
    /// `ERIAR_MASK_1111`.
    pub const M1111: u32 = 0xf;
}

/// `0xf70`: the 8168fp OOB base (`RTL8168FP_OOBMAC_BASE` in the vendor driver).
pub const R8168FP_OOBMAC_BASE: u32 = 0xf70;

bitfield! {
    /// `OCPDR` / `GPHY_OCP`: `OCPAR_FLAG | (reg << 15) | data`.
    pub struct Ocpdr(u32) {
        /// `OCPDR_DATA_MASK`.
        DATA: [0..16],
        /// The register, which must be even and below `0x10000`
        /// (`rtl_ocp_reg_failure()`): `reg << 15` puts bits 1..16 of it here.
        REG: [16..31],
        /// `OCPDR_WRITE_CMD` / `OCPAR_FLAG`.
        FLAG: [31],
    }
}

bitfield! {
    /// `OCPAR` (8168dp): `OCPAR_FLAG | mask << 12 | (reg & 0x0fff)`.
    pub struct Ocpar(u32) {
        /// Register.
        REG: [0..12],
        /// Byte enables.
        MASK: [12..16],
        /// `OCPAR_FLAG`.
        FLAG: [31],
    }
}

bitfield! {
    /// `CSIAR`: `CSIAR_WRITE_CMD | (addr & CSIAR_ADDR_MASK) | CSIAR_BYTE_ENABLE | func << 16`.
    pub struct Csiar(u32) {
        /// `CSIAR_ADDR_MASK`.
        ADDR: [0..12],
        /// `CSIAR_BYTE_ENABLE` (`0xf000`).
        BYTE_ENABLE: [12..16],
        /// PCI function number.
        FUNC: [16..19],
        /// `CSIAR_FLAG` / `CSIAR_WRITE_CMD`.
        FLAG: [31],
    }
}

bitfield! {
    /// `EFUSEAR`: `(reg_addr & EFUSEAR_REG_MASK) << EFUSEAR_REG_SHIFT`.
    pub struct Efusear(u32) {
        /// `EFUSEAR_DATA_MASK`.
        DATA: [0..8],
        /// `EFUSEAR_REG_MASK` at `EFUSEAR_REG_SHIFT`.
        REG: [8..18],
        /// `EFUSEAR_FLAG`.
        FLAG: [31],
    }
}

bitfield! {
    /// `MCU` (0xd3) bits.
    pub struct Mcu(u8) {
        /// `LINK_LIST_RDY`.
        LINK_LIST_RDY: [1],
        /// `EN_OOB_RESET`.
        EN_OOB_RESET: [2],
        /// `EN_NDP`.
        EN_NDP: [3],
        /// `RX_EMPTY`.
        RX_EMPTY: [4],
        /// `TX_EMPTY`.
        TX_EMPTY: [5],
        /// `NOW_IS_OOB`.
        NOW_IS_OOB: [7],
    }
}

impl Mcu {
    /// `RXTX_EMPTY`.
    pub const RXTX_EMPTY: u8 = (1 << 5) | (1 << 4);
}

bitfield! {
    /// `DLLPR` (0xd0) bits.
    pub struct Dllpr(u8) {
        /// `PFM_EN`.
        PFM_EN: [6],
        /// `TX_10M_PS_EN`.
        TX_10M_PS_EN: [7],
    }
}

bitfield! {
    /// `DBG_REG` (0xd1) bits.
    pub struct DbgReg(u8) {
        /// `FIX_NAK_2`.
        FIX_NAK_2: [3],
        /// `FIX_NAK_1`.
        FIX_NAK_1: [4],
    }
}

bitfield! {
    /// `MISC` (0xf0, 8168e and later) bits.
    pub struct Misc(u32) {
        /// `EARLY_TALLY_EN`.
        EARLY_TALLY_EN: [16],
        /// `RXDV_GATED_EN`.
        RXDV_GATED_EN: [19],
        /// `PWM_EN`.
        PWM_EN: [22],
        /// `DISABLE_LAN_EN`: enable GPIO pin.
        DISABLE_LAN_EN: [23],
        /// `TXPLA_RST`.
        TXPLA_RST: [29],
    }
}

bitfield! {
    /// `MISC_1` (0xf2) bits.
    pub struct Misc1(u8) {
        /// `PFM_D3COLD_EN`.
        PFM_D3COLD_EN: [6],
    }
}

bitfield! {
    /// `PMCH` (0x6f) bits.
    pub struct Pmch(u8) {
        /// `D3HOT_NO_PLL_DOWN`.
        D3HOT_NO_PLL_DOWN: [6],
        /// `D3COLD_NO_PLL_DOWN`.
        D3COLD_NO_PLL_DOWN: [7],
    }
}

impl Pmch {
    /// `D3_NO_PLL_DOWN`.
    pub const D3_NO_PLL_DOWN: u8 = (1 << 7) | (1 << 6);
}

bitfield! {
    /// `RSS_CTRL_8125` (`rtl8169_set_rss_hash_opt()`): the packet types
    /// hashed, the indirection table size and the queue count.
    pub struct RssCtrl(u32) {
        /// `RSS_CTRL_TCP_IPV4_SUPP`.
        TCP_IPV4_SUPP: [0],
        /// `RSS_CTRL_IPV4_SUPP`.
        IPV4_SUPP: [1],
        /// `RSS_CTRL_TCP_IPV6_SUPP`.
        TCP_IPV6_SUPP: [2],
        /// `RSS_CTRL_IPV6_SUPP`.
        IPV6_SUPP: [3],
        /// `RSS_CTRL_IPV6_EXT_SUPP`.
        IPV6_EXT_SUPP: [4],
        /// `RSS_CTRL_TCP_IPV6_EXT_SUPP`.
        TCP_IPV6_EXT_SUPP: [5],
        /// `RSS_HASH_MASK` (`GENMASK(10, 8)`): `ilog2` of the indirection
        /// table entries.
        HASH: [8..11],
        /// `RSS_CTRL_UDP_IPV4_SUPP`.
        UDP_IPV4_SUPP: [11],
        /// `RSS_CTRL_UDP_IPV6_SUPP`.
        UDP_IPV6_SUPP: [12],
        /// `RSS_CPU_NUM_MASK` (`GENMASK(18, 16)`): `ilog2` of the Rx rings.
        CPU_NUM: [16..19],
    }
}

/// `RTL_RX_Q_NUM_MASK` in `Q_NUM_CTRL_8125` (`GENMASK(4, 2)`): `ilog2` of
/// the Rx rings (`rtl8125_set_rx_q_num()`).
pub const RTL_RX_Q_NUM_MASK: u16 = 0x001c;

bitfield! {
    /// `INT_CFG0_8125` bits.
    pub struct IntCfg0(u8) {
        /// `INT_CFG0_ENABLE_8125`: vector mapping on.
        ENABLE: [0],
        /// `INT_CFG0_CLKREQEN`.
        CLKREQEN: [3],
    }
}

/// `FuncEvent` bits `rtl_hw_start_8105e_1()`/`8402`/`8106` touch.
pub mod func_event {
    /// "Force LAN exit from ASPM if Rx/Tx are not idle".
    pub const FORCE_ASPM_EXIT: u32 = 0x0000_2800;
    /// "Disable Early Tally Counter".
    pub const EARLY_TALLY: u32 = 0x0001_0000;
}

/// `OOB_CMD_*` for the DASH firmware notifications.
pub mod oob_cmd {
    /// `OOB_CMD_RESET`.
    pub const RESET: u32 = 0x00;
    /// `OOB_CMD_DRIVER_START`.
    pub const DRIVER_START: u32 = 0x05;
    /// `OOB_CMD_DRIVER_STOP`.
    pub const DRIVER_STOP: u32 = 0x06;
}

/// `R8169_REGS_SIZE`: the register dump size (`ethtool -d`).
pub const REGS_SIZE: usize = 256;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn linux_constants() {
        assert_eq!(ChipCmd(0).with(ChipCmd::RESET, 1).0, 0x10);
        assert_eq!(ChipCmd(0).with(ChipCmd::STOP_REQ, 1).0, 0x80);
        assert_eq!(TxPoll(0).with(TxPoll::NPQ, 1).0, 0x40);
        assert_eq!(IntrStatus(0).with(IntrStatus::SYS_ERR, 1).0, 0x8000);
        assert_eq!(IntrStatus(0).with(IntrStatus::LINK_CHG, 1).0, 0x0020);
        assert_eq!(IntrStatus(0).with(IntrStatus::LINK_CHG_8125, 1).0, 1 << 29);
        assert_eq!(rxcfg::RX_DMA_BURST, 0x700);
        assert_eq!(rxcfg::RX_FIFO_THRESH, 0xe000);
        assert_eq!(rxcfg::RX_FETCH_DFLT_8125, 0x4000_0000);
        assert_eq!(cpcmd::CPCMD_MASK, 0x2063);
        assert_eq!(txcfg::xid(0x4c00_0000), 0x4c0);
        assert_eq!(txcfg::xid(0x5410_0000 | 0x30000), 0x541);
        assert_eq!(TX_PACKET_MAX, 0x3f);
        let e = Eriar(0)
            .with(Eriar::FLAG, 1)
            .with(Eriar::MASK, eri_mask::M1111)
            .with(Eriar::ADDR, 0xdc)
            .with(Eriar::OOB_BASE, R8168FP_OOBMAC_BASE)
            .with(Eriar::TYPE, eri_type::OOB);
        assert_eq!(e.0, 0x8000_0000 | 0xf000 | 0xdc | (0xf70 << 18) | (2 << 16));
        let o = Ocpdr(0)
            .with(Ocpdr::FLAG, 1)
            .with(Ocpdr::REG, 0xe8de >> 1)
            .with(Ocpdr::DATA, 0x1234);
        assert_eq!(o.0, 0x8000_0000 | (0xe8de << 15) | 0x1234);
        assert_eq!(
            Phyar(0)
                .with(Phyar::FLAG, 1)
                .with(Phyar::REG, 0x1f)
                .with(Phyar::DATA, 0xffff)
                .0,
            0x801f_ffff
        );
        assert_eq!(Efusear(0).with(Efusear::REG, 0x3ff).0, 0x3ff << 8);
        assert_eq!(Mcu::RXTX_EMPTY, 0x30);
        assert_eq!(Pmch::D3_NO_PLL_DOWN, 0xc0);
        assert_eq!(PhyStatus(0).with(PhyStatus::SPEED_1000F, 1).0, 0x10);
    }
}

#[cfg(test)]
mod map_tests {
    use super::*;

    /// The map names what a tracer sees, and the interrupt masks are the
    /// rows that never publish memory.
    #[test]
    fn map_names_registers() {
        let name = |off| hw::regmap::lookup(R8169, off).map(|h| h.reg.name);
        assert_eq!(name(0x37), Some("CHIP_CMD"));
        assert_eq!(name(0x38), Some("TX_POLL"));
        assert_eq!(name(0x90), Some("TX_POLL_8125"));
        assert_eq!(name(0x6c), Some("PHY_STATUS"));
        let unordered: std::vec::Vec<_> = R8169
            .iter()
            .filter(|r| !r.ordered)
            .map(|r| r.name)
            .collect();
        assert!(unordered.contains(&"INTR_MASK") && unordered.contains(&"INTR_MASK_8125"));
        assert!(!unordered.contains(&"TX_POLL"));
    }
}
