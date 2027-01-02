//! The iwlwifi register map of BAR0 (Linux `iwl-csr.h`, `iwl-fh.h`,
//! `fw/api/ctxt-info*.h`) and the periphery ("PRPH") addresses reached
//! through the `HBUS_TARG_PRPH_*` window (`iwl-prph.h`).
//!
//! Names and bit positions are Linux's `#define`s. Three kinds of address
//! exist on these NICs:
//!
//! * **CSR** registers, directly in BAR0 ([`IWL`]).
//! * **Periphery** registers ([`prph`]), reached by writing the address to
//!   [`HBUS_TARG_PRPH_RADDR`]/[`HBUS_TARG_PRPH_WADDR`] (with `3 << 24`,
//!   "4 bytes") and moving the data through [`HBUS_TARG_PRPH_RDAT`] /
//!   [`HBUS_TARG_PRPH_WDAT`]. The "UMAC" periphery of AX210 and later
//!   sits [`umac_prph_offset`](crate::family::MacCfg::umac_prph_offset)
//!   higher.
//! * **Device memory** (SRAM: the firmware's error tables), through
//!   [`HBUS_TARG_MEM_RADDR`] and auto-incrementing reads of
//!   [`HBUS_TARG_MEM_RDAT`].
//!
//! Every row a write to which may make the device read host memory is
//! ordered (the default): the write pointers ([`HBUS_TARG_WRPTR`],
//! [`RFH_Q0_FRBDCB_WIDX_TRG`]), the context-info kicks
//! ([`CSR_CTXT_INFO_BA`], [`CSR_CTXT_INFO_ADDR`],
//! [`CSR_HW_IF_CONFIG_REG`] which is also `CSR_CTXT_INFO_BOOT_CTRL`), the
//! ICT base ([`CSR_DRAM_INT_TBL_REG`]), the periphery data window (a
//! `UREG_CPU_INIT_RUN` write starts the firmware) and `CSR_GP_CNTRL`
//! (`ROM_START` on Bz). Masks, cause acknowledgements, the IVAR table and
//! the address halves of the indirect windows are `unordered`.

use hw::bitfield;

hw::regs! {
    /// The iwlwifi CSR space in BAR0 (`iwl-csr.h`), with the flow handler
    /// rows the gen2 transport touches (`iwl-fh.h`) and the context-info
    /// boot registers (`fw/api/ctxt-info*.h`).
    pub map IWL {
        /// `CSR_HW_IF_CONFIG_REG`: hardware interface configuration; on
        /// AX210 and later also `CSR_CTXT_INFO_BOOT_CTRL` (bit 1
        /// `CSR_AUTO_FUNC_BOOT_ENA` starts the self-load).
        CSR_HW_IF_CONFIG_REG: HwIfConfig = 0x000;
        /// `CSR_INT_COALESCING`: interrupt coalescing timer, 32 µs units
        /// (written as a byte).
        CSR_INT_COALESCING: u8 = 0x004, unordered;
        /// `CSR_INT_PERIODIC_REG`: the periodic RX interrupt (byte at 0x005).
        CSR_INT_PERIODIC_REG: u8 = 0x005, unordered;
        /// `CSR_INT`: host interrupt status; write one to acknowledge.
        CSR_INT: CsrInt = 0x008, unordered;
        /// `CSR_INT_MASK`: host interrupt enable.
        CSR_INT_MASK: CsrInt = 0x00c, unordered;
        /// `CSR_FH_INT_STATUS`: bus-master interrupt status; write one to
        /// acknowledge.
        CSR_FH_INT_STATUS: u32 = 0x010, unordered;
        /// `CSR_GPIO_IN`: external chip pins.
        CSR_GPIO_IN: u32 = 0x018, unordered;
        /// `CSR_RESET`: bus-master enable, NMI, software reset (pre-Bz).
        CSR_RESET: CsrReset = 0x020;
        /// `CSR_GP_CNTRL`: NIC power and access control.
        CSR_GP_CNTRL: GpCntrl = 0x024;
        /// `CSR_HW_REV`: MAC type and step.
        CSR_HW_REV: HwRev = 0x028;
        /// `CSR_FUNC_SCRATCH` (also `CSR_EEPROM_REG` on old parts): the
        /// firmware debug scratch Bz initialises before `ROM_START`.
        CSR_FUNC_SCRATCH: u32 = 0x02c, unordered;
        /// `CSR_GIO_REG`: PCIe GIO (L0s disable).
        CSR_GIO_REG: u32 = 0x03c, unordered;
        /// `CSR_UCODE_DRV_GP1`: driver/firmware handshake bits.
        CSR_UCODE_DRV_GP1: u32 = 0x054, unordered;
        /// `CSR_UCODE_DRV_GP1_SET`.
        CSR_UCODE_DRV_GP1_SET: u32 = 0x058, unordered;
        /// `CSR_UCODE_DRV_GP1_CLR`.
        CSR_UCODE_DRV_GP1_CLR: u32 = 0x05c, unordered;
        /// `CSR_UCODE_DRV_GP2`.
        CSR_UCODE_DRV_GP2: u32 = 0x060, unordered;
        /// `CSR_MBOX_SET_REG`: `OS_ALIVE` tells the ME the host owns the NIC.
        CSR_MBOX_SET_REG: u32 = 0x088, unordered;
        /// `CSR_HW_RF_ID`: the companion RF's type and step.
        CSR_HW_RF_ID: HwRfId = 0x09c;
        /// `CSR_DRAM_INT_TBL_REG`: the ICT table's address and enable.
        CSR_DRAM_INT_TBL_REG: u32 = 0x0a0;
        /// `CSR_MAC_SHADOW_REG_CTRL`: shadow register enable.
        CSR_MAC_SHADOW_REG_CTRL: u32 = 0x0a8, unordered;
        /// `CSR_LTR_LONG_VAL_AD`: the boot-time LTR value.
        CSR_LTR_LONG_VAL_AD: u32 = 0x0d4, unordered;
        /// `CSR_LTR_LAST_MSG`: read to keep the device busy while the IML
        /// loads on AX210.
        CSR_LTR_LAST_MSG: u32 = 0x0dc, unordered;
        /// `CSR_CTXT_INFO_BA`: the 22000 context-info address (64-bit).
        CSR_CTXT_INFO_BA: u64 = 0x040;
        /// `CSR_GIO_CHICKEN_BITS`.
        CSR_GIO_CHICKEN_BITS: u32 = 0x100, unordered;
        /// `CSR_IPC_STATE`: reset handshake state (Sc and later).
        CSR_IPC_STATE: u32 = 0x110, unordered;
        /// `CSR_CTXT_INFO_ADDR`: the AX210+ context-info (v2) address (64-bit).
        CSR_CTXT_INFO_ADDR: u64 = 0x118;
        /// `CSR_IML_DATA_ADDR`: the image loader's address (64-bit).
        CSR_IML_DATA_ADDR: u64 = 0x120;
        /// `CSR_IML_SIZE_ADDR`: the image loader's length.
        CSR_IML_SIZE_ADDR: u32 = 0x128, unordered;
        /// `CSR_IML_RESP_ADDR`: the image loader's response.
        CSR_IML_RESP_ADDR: u32 = 0x12c, unordered;
        /// `CSR_DOORBELL_VECTOR`: NMI and reset handshake doorbell (Bz).
        CSR_DOORBELL_VECTOR: u32 = 0x130;
        /// `CSR_DBG_HPET_MEM_REG`: FH wait threshold.
        CSR_DBG_HPET_MEM_REG: u32 = 0x240, unordered;
        /// `CSR_DBG_LINK_PWR_MGMT_REG`.
        CSR_DBG_LINK_PWR_MGMT_REG: u32 = 0x250, unordered;
        /// `HBUS_TARG_MEM_RADDR`: device memory read address.
        HBUS_TARG_MEM_RADDR: u32 = 0x40c, unordered;
        /// `HBUS_TARG_MEM_WADDR`: device memory write address.
        HBUS_TARG_MEM_WADDR: u32 = 0x410, unordered;
        /// `HBUS_TARG_MEM_WDAT`: device memory write data.
        HBUS_TARG_MEM_WDAT: u32 = 0x418, unordered;
        /// `HBUS_TARG_MEM_RDAT`: device memory read data (auto-increment).
        HBUS_TARG_MEM_RDAT: u32 = 0x41c, unordered;
        /// `HBUS_TARG_PRPH_WADDR`: periphery write address (`| 3 << 24`).
        HBUS_TARG_PRPH_WADDR: u32 = 0x444, unordered;
        /// `HBUS_TARG_PRPH_RADDR`: periphery read address (`| 3 << 24`).
        HBUS_TARG_PRPH_RADDR: u32 = 0x448, unordered;
        /// `HBUS_TARG_PRPH_WDAT`: periphery write data.
        HBUS_TARG_PRPH_WDAT: u32 = 0x44c;
        /// `HBUS_TARG_PRPH_RDAT`: periphery read data.
        HBUS_TARG_PRPH_RDAT: u32 = 0x450, unordered;
        /// `HBUS_TARG_WRPTR`: TX queue write pointers (`ptr | queue << 16`)
        /// and, on Bz, the RX free-ring write index (`| HBUS_TARG_WRPTR_RX_Q`).
        HBUS_TARG_WRPTR: u32 = 0x460;
        /// `RFH_Q0_FRBDCB_WIDX_TRG`: RX free-ring write index trigger of
        /// queue *q* (9000/22000/AX210), 4 bytes apart.
        RFH_Q0_FRBDCB_WIDX_TRG: u32 = 0x1c80, array(16, 4);
        /// `FH_TFDIB_CTRL0_REG(ch)`: a service-channel transfer's DRAM
        /// address, low 32 bits (8 bytes apart).
        FH_TFDIB_CTRL0_REG: u32 = 0x1900, array(10, 8), unordered;
        /// `FH_TFDIB_CTRL1_REG(ch)`: address bits 35:32 at 31:28, byte count.
        FH_TFDIB_CTRL1_REG: u32 = 0x1904, array(10, 8), unordered;
        /// `FH_KW_MEM_ADDR_REG`: the keep-warm buffer, bits 35:4 (pre-22000).
        FH_KW_MEM_ADDR_REG: u32 = 0x197c;
        /// `FH_SRVC_CHNL_SRAM_ADDR_REG(9)`: where in device memory the
        /// service channel writes.
        FH_SRVC_CHNL_SRAM_ADDR_REG: u32 = 0x19c8, unordered;
        /// `FH_MEM_CBBC_0_15_LOWER_BOUND`: TFD ring base of TX queue 0-15,
        /// bits 35:8 (pre-22000).
        FH_MEM_CBBC_0_15: u32 = 0x19d0, array(16, 4);
        /// `FH_UCODE_LOAD_STATUS`: the secure-boot handshake (8000, 9000):
        /// one bit per loaded section, CPU1 in bits 0-15, CPU2 in 16-31.
        FH_UCODE_LOAD_STATUS: u32 = 0x1af0, unordered;
        /// `FH_MEM_CBBC_20_31_LOWER_BOUND`: TFD ring base of TX queues 20-31.
        FH_MEM_CBBC_20_31: u32 = 0x1b20, array(12, 4);
        /// `FH_RSCSR_CHNL0_STTS_WPTR_REG`: the single RX queue's status
        /// buffer, bits 35:4 (7000, 8000).
        FH_RSCSR_CHNL0_STTS_WPTR_REG: u32 = 0x1bc0;
        /// `FH_RSCSR_CHNL0_RBDCB_BASE_REG`: its RBD ring, bits 35:8.
        FH_RSCSR_CHNL0_RBDCB_BASE_REG: u32 = 0x1bc4;
        /// `FH_RSCSR_CHNL0_RBDCB_WPTR_REG` (`FH_RSCSR_CHNL0_WPTR`): the
        /// free-ring write index.
        FH_RSCSR_CHNL0_WPTR: u32 = 0x1bc8;
        /// `FH_RSCSR_CHNL0_RDPTR`.
        FH_RSCSR_CHNL0_RDPTR: u32 = 0x1bcc, unordered;
        /// `FH_MEM_CBBC_16_19_LOWER_BOUND`: TFD ring base of TX queues 16-19.
        FH_MEM_CBBC_16_19: u32 = 0x1bf0, array(4, 4);
        /// `FH_MEM_RCSR_CHNL0_CONFIG_REG`: RX DMA channel 0 configuration
        /// (0 stops it).
        FH_MEM_RCSR_CHNL0_CONFIG_REG: u32 = 0x1c00;
        /// `FH_MEM_RCSR_CHNL0_RBDCB_WPTR`.
        FH_MEM_RCSR_CHNL0_RBDCB_WPTR: u32 = 0x1c08, unordered;
        /// `FH_MEM_RCSR_CHNL0_FLUSH_RB_REQ`.
        FH_MEM_RCSR_CHNL0_FLUSH_RB_REQ: u32 = 0x1c10, unordered;
        /// `FH_MEM_RSSR_RX_STATUS_REG`: `CHNL_IDLE` at bit 24.
        FH_MEM_RSSR_RX_STATUS_REG: u32 = 0x1c44, unordered;
        /// `FH_TCSR_CHNL_TX_CONFIG_REG(ch)`: TX DMA channel *ch* (0x20
        /// apart; 9 is the service channel the firmware loads through).
        FH_TCSR_CHNL_TX_CONFIG_REG: u32 = 0x1d00, array(10, 0x20);
        /// `FH_TCSR_CHNL_TX_BUF_STS_REG(ch)`.
        FH_TCSR_CHNL_TX_BUF_STS_REG: u32 = 0x1d08, array(10, 0x20), unordered;
        /// `FH_TX_CHICKEN_BITS_REG`.
        FH_TX_CHICKEN_BITS_REG: u32 = 0x1e98, unordered;
        /// `FH_TSSR_TX_STATUS_REG`: channel *ch* idle at bit 16 + *ch*.
        FH_TSSR_TX_STATUS_REG: u32 = 0x1eb0, unordered;
        /// `CSR_MSIX_FH_INT_CAUSES_AD`: MSI-X flow-handler causes (write one
        /// to clear).
        CSR_MSIX_FH_INT_CAUSES_AD: MsixFh = 0x2800, unordered;
        /// `CSR_MSIX_FH_INT_MASK_AD`: MSI-X flow-handler cause mask (set =
        /// masked).
        CSR_MSIX_FH_INT_MASK_AD: MsixFh = 0x2804, unordered;
        /// `CSR_MSIX_HW_INT_CAUSES_AD`: MSI-X hardware causes (write one to
        /// clear).
        CSR_MSIX_HW_INT_CAUSES_AD: MsixHw = 0x2808, unordered;
        /// `CSR_MSIX_HW_INT_MASK_AD`: MSI-X hardware cause mask (set = masked).
        CSR_MSIX_HW_INT_MASK_AD: MsixHw = 0x280c, unordered;
        /// `CSR_MSIX_AUTOMASK_ST_AD`: per-vector automask (write one to
        /// re-enable a vector after its handler).
        CSR_MSIX_AUTOMASK_ST_AD: u32 = 0x2810, unordered;
        /// `CSR_MSIX_RX_IVAR`: RX queue *q*'s vector (one byte each).
        CSR_MSIX_RX_IVAR: u8 = 0x2880, array(16, 1), unordered;
        /// `CSR_MSIX_IVAR`: non-RX cause *n*'s vector (one byte each).
        CSR_MSIX_IVAR: u8 = 0x2890, array(64, 1), unordered;
    }
}

/// `CSR_CTXT_INFO_BOOT_CTRL`: the AX210+ name of offset 0 during boot.
pub const CSR_CTXT_INFO_BOOT_CTRL: hw::Reg<u32> = hw::Reg::new(0x000);
/// `CSR_AUTO_FUNC_BOOT_ENA`: start the context-info v2 self-load.
pub const CSR_AUTO_FUNC_BOOT_ENA: u32 = 1 << 1;
/// `CSR_AUTO_FUNC_INIT`: initiate function boot.
pub const CSR_AUTO_FUNC_INIT: u32 = 1 << 7;

/// `CSR_MBOX_SET_REG_OS_ALIVE`.
pub const CSR_MBOX_SET_REG_OS_ALIVE: u32 = 1 << 5;
/// `CSR_GIO_REG_VAL_L0S_DISABLED`.
pub const CSR_GIO_REG_VAL_L0S_DISABLED: u32 = 0x2;
/// `CSR_GIO_CHICKEN_BITS_REG_BIT_L1A_NO_L0S_RX`.
pub const CSR_GIO_CHICKEN_BITS_REG_BIT_L1A_NO_L0S_RX: u32 = 0x0080_0000;
/// `CSR_GIO_CHICKEN_BITS_REG_BIT_DIS_L0S_EXIT_TIMER`.
pub const CSR_GIO_CHICKEN_BITS_REG_BIT_DIS_L0S_EXIT_TIMER: u32 = 0x2000_0000;
/// `CSR_DBG_HPET_MEM_REG_VAL`: FH wait threshold to maximum.
pub const CSR_DBG_HPET_MEM_REG_VAL: u32 = 0xFFFF_0000;
/// `CSR_RESET_LINK_PWR_MGMT_DISABLED` (in `CSR_DBG_LINK_PWR_MGMT_REG`).
pub const CSR_RESET_LINK_PWR_MGMT_DISABLED: u32 = 0x8000_0000;
/// `CSR_UCODE_SW_BIT_RFKILL`.
pub const CSR_UCODE_SW_BIT_RFKILL: u32 = 0x2;
/// `CSR_UCODE_DRV_GP1_BIT_CMD_BLOCKED`.
pub const CSR_UCODE_DRV_GP1_BIT_CMD_BLOCKED: u32 = 0x4;
/// The value `iwl_pcie_nic_init()` sets in `CSR_MAC_SHADOW_REG_CTRL`.
pub const CSR_MAC_SHADOW_REG_CTRL_ALL: u32 = 0x800F_FFFF;
/// `CSR_FUNC_SCRATCH_INIT_VALUE`.
pub const CSR_FUNC_SCRATCH_INIT_VALUE: u32 = 0x0101_0101;
/// `IWL_HOST_INT_TIMEOUT_DEF`: the default coalescing (64 × 32 µs).
pub const IWL_HOST_INT_TIMEOUT_DEF: u8 = 0x40;
/// `CSR_INT_PERIODIC_DIS`.
pub const CSR_INT_PERIODIC_DIS: u8 = 0x00;
/// `CSR_INT_PERIODIC_ENA`: 255 × 32 µs.
pub const CSR_INT_PERIODIC_ENA: u8 = 0xFF;
/// `CSR_DRAM_INT_TBL_ENABLE`.
pub const CSR_DRAM_INT_TBL_ENABLE: u32 = 1 << 31;
/// `CSR_DRAM_INIT_TBL_WRITE_POINTER`.
pub const CSR_DRAM_INIT_TBL_WRITE_POINTER: u32 = 1 << 28;
/// `CSR_DRAM_INIT_TBL_WRAP_CHECK`.
pub const CSR_DRAM_INIT_TBL_WRAP_CHECK: u32 = 1 << 27;
/// `CSR_FH_INT_RX_MASK`: `HI_PRIOR | RX_CHNL1 | RX_CHNL0`.
pub const CSR_FH_INT_RX_MASK: u32 = (1 << 30) | (1 << 17) | (1 << 16);
/// `CSR_FH_INT_TX_MASK`: `TX_CHNL1 | TX_CHNL0`.
pub const CSR_FH_INT_TX_MASK: u32 = (1 << 1) | 1;
/// `CSR_IPC_STATE_RESET` (bits 4..6 of `CSR_IPC_STATE`).
pub const CSR_IPC_STATE_RESET_SHIFT: u32 = 4;
/// `CSR_IPC_STATE_TOP_RESET_REQ`.
pub const CSR_IPC_STATE_TOP_RESET_REQ: u32 = 1 << 6;

/// `HBUS_TARG_WRPTR_RX_Q(q)`: the Bz RX queue selector in
/// [`HBUS_TARG_WRPTR`].
#[must_use]
pub const fn hbus_targ_wrptr_rx_q(q: u32) -> u32 {
    (q + 512) << 16
}

/// `HBUS_TARG_*_ADDR` "4-byte access" size bits.
pub const HBUS_TARG_PRPH_SIZE_4: u32 = 3 << 24;

/// `FH_MEM_CBBC_QUEUE(trans, q)` before 22000: the register holding TX
/// queue *q*'s TFD ring base (`dma_addr >> 8`), `None` past queue 31.
#[must_use]
pub const fn fh_mem_cbbc_queue(q: u16) -> Option<hw::Reg<u32>> {
    match q {
        0..16 => Some(FH_MEM_CBBC_0_15.at(q as usize, 4)),
        16..20 => Some(FH_MEM_CBBC_16_19.at(q as usize - 16, 4)),
        20..32 => Some(FH_MEM_CBBC_20_31.at(q as usize - 20, 4)),
        _ => None,
    }
}

/// `FH_SRVC_CHNL`: the TX DMA channel firmware sections are pushed through.
pub const FH_SRVC_CHNL: usize = 9;
/// `FH_TCSR_CHNL_NUM`: TX DMA channels the scheduler feeds.
pub const FH_TCSR_CHNL_NUM: usize = 8;
/// `FH_TCSR_TX_CONFIG_REG_VAL_DMA_CHNL_PAUSE`.
pub const FH_TCSR_TX_CONFIG_REG_VAL_DMA_CHNL_PAUSE: u32 = 0;
/// `FH_TCSR_TX_CONFIG_REG_VAL_DMA_CHNL_ENABLE`.
pub const FH_TCSR_TX_CONFIG_REG_VAL_DMA_CHNL_ENABLE: u32 = 0x8000_0000;
/// `FH_TCSR_TX_CONFIG_REG_VAL_DMA_CREDIT_ENABLE`.
pub const FH_TCSR_TX_CONFIG_REG_VAL_DMA_CREDIT_ENABLE: u32 = 0x0000_0008;
/// `FH_TCSR_TX_CONFIG_REG_VAL_DMA_CREDIT_DISABLE`.
pub const FH_TCSR_TX_CONFIG_REG_VAL_DMA_CREDIT_DISABLE: u32 = 0;
/// `FH_TCSR_TX_CONFIG_REG_VAL_CIRQ_HOST_ENDTFD`: interrupt the host at the
/// end of the TFD.
pub const FH_TCSR_TX_CONFIG_REG_VAL_CIRQ_HOST_ENDTFD: u32 = 0x0010_0000;
/// `FH_TCSR_CHNL_TX_BUF_STS_REG_POS_TB_NUM`.
pub const FH_TCSR_CHNL_TX_BUF_STS_REG_POS_TB_NUM: u32 = 20;
/// `FH_TCSR_CHNL_TX_BUF_STS_REG_POS_TB_IDX`.
pub const FH_TCSR_CHNL_TX_BUF_STS_REG_POS_TB_IDX: u32 = 12;
/// `FH_TCSR_CHNL_TX_BUF_STS_REG_VAL_TFDB_VALID`.
pub const FH_TCSR_CHNL_TX_BUF_STS_REG_VAL_TFDB_VALID: u32 = 0x3;
/// `FH_MEM_TFDIB_REG1_ADDR_BITSHIFT`.
pub const FH_MEM_TFDIB_REG1_ADDR_BITSHIFT: u32 = 28;
/// `FH_MEM_TB_MAX_LENGTH`: the largest chunk one service-channel transfer
/// moves.
pub const FH_MEM_TB_MAX_LENGTH: usize = 0x0002_0000;
/// `FH_TSSR_TX_STATUS_REG_MSK_CHNL_IDLE(ch)`.
#[must_use]
pub const fn fh_tssr_tx_status_chnl_idle(ch: usize) -> u32 {
    (1 << ch) << 16
}
/// `FH_TX_CHICKEN_BITS_SCD_AUTO_RETRY_EN`.
pub const FH_TX_CHICKEN_BITS_SCD_AUTO_RETRY_EN: u32 = 0x2;
/// `FH_RSSR_CHNL0_RX_STATUS_CHNL_IDLE`.
pub const FH_RSSR_CHNL0_RX_STATUS_CHNL_IDLE: u32 = 0x0100_0000;
/// `FH_RCSR_RX_CONFIG_CHNL_EN_ENABLE_VAL`.
pub const FH_RCSR_RX_CONFIG_CHNL_EN_ENABLE_VAL: u32 = 0x8000_0000;
/// `FH_RCSR_CHNL0_RX_IGNORE_RXF_EMPTY`.
pub const FH_RCSR_CHNL0_RX_IGNORE_RXF_EMPTY: u32 = 0x0000_0004;
/// `FH_RCSR_CHNL0_RX_CONFIG_IRQ_DEST_INT_HOST_VAL`.
pub const FH_RCSR_CHNL0_RX_CONFIG_IRQ_DEST_INT_HOST_VAL: u32 = 0x0000_1000;
/// `FH_RCSR_RX_CONFIG_REG_IRQ_RBTH_POS`.
pub const FH_RCSR_RX_CONFIG_REG_IRQ_RBTH_POS: u32 = 4;
/// `FH_RCSR_RX_CONFIG_RBDCB_SIZE_POS`.
pub const FH_RCSR_RX_CONFIG_RBDCB_SIZE_POS: u32 = 20;
/// `RX_RB_TIMEOUT`.
pub const RX_RB_TIMEOUT: u32 = 0x11;
/// `RX_QUEUE_SIZE`: the single RX queue's fixed size (7000, 8000).
pub const RX_QUEUE_SIZE: u32 = 256;
/// `RX_QUEUE_SIZE_LOG`.
pub const RX_QUEUE_SIZE_LOG: u32 = 8;

bitfield! {
    /// `CSR_HW_IF_CONFIG_REG` (`iwl-csr.h`).
    pub struct HwIfConfig(u32) {
        /// `CSR_HW_IF_CONFIG_REG_MSK_MAC_STEP_DASH`.
        MAC_STEP_DASH: [0..4],
        /// `CSR_HW_IF_CONFIG_REG_MSK_BOARD_VER`.
        BOARD_VER: [6..8],
        /// `CSR_HW_IF_CONFIG_REG_BIT_MAC_SI`.
        MAC_SI: [8],
        /// `CSR_HW_IF_CONFIG_REG_BIT_RADIO_SI`.
        RADIO_SI: [9],
        /// `CSR_HW_IF_CONFIG_REG_MSK_PHY_TYPE`.
        PHY_TYPE: [10..12],
        /// `CSR_HW_IF_CONFIG_REG_MSK_PHY_DASH`.
        PHY_DASH: [12..14],
        /// `CSR_HW_IF_CONFIG_REG_MSK_PHY_STEP`.
        PHY_STEP: [14..16],
        /// `CSR_HW_IF_CONFIG_REG_HAP_WAKE`: wake the link on a management-bus
        /// interrupt.
        HAP_WAKE: [19],
        /// `CSR_HW_IF_CONFIG_REG_EEPROM_OWN_SEM`.
        EEPROM_OWN_SEM: [21],
        /// `CSR_HW_IF_CONFIG_REG_PCI_OWN_SET`: the host claims the NIC
        /// (reads back set when it owns it).
        PCI_OWN_SET: [22],
        /// `CSR_HW_IF_CONFIG_REG_IAMT_UP`: the ME (AMT) is up.
        IAMT_UP: [24],
        /// `CSR_HW_IF_CONFIG_REG_ME_OWN`: the ME owns the NIC.
        ME_OWN: [25],
        /// `CSR_HW_IF_CONFIG_REG_WAKE_ME`: ask the ME to release the NIC.
        WAKE_ME: [27],
        /// `CSR_HW_IF_CONFIG_REG_WAKE_ME_PCIE_OWNER_EN`.
        WAKE_ME_PCIE_OWNER_EN: [28],
        /// `CSR_HW_IF_CONFIG_REG_PERSISTENCE`.
        PERSISTENCE: [30],
    }
}

bitfield! {
    /// `CSR_INT` / `CSR_INT_MASK` (`iwl-csr.h` `CSR_INT_BIT_*`).
    pub struct CsrInt(u32) {
        /// `CSR_INT_BIT_ALIVE`: the firmware initialised.
        ALIVE: [0],
        /// `CSR_INT_BIT_WAKEUP`: the NIC woke up.
        WAKEUP: [1],
        /// `CSR_INT_BIT_RESET_DONE`: the reset handshake finished.
        RESET_DONE: [2],
        /// `CSR_INT_BIT_SW_RX`: RX, command responses.
        SW_RX: [3],
        /// `CSR_INT_BIT_CT_KILL`: critical temperature.
        CT_KILL: [6],
        /// `CSR_INT_BIT_RF_KILL`: the RF kill switch toggled.
        RF_KILL: [7],
        /// `CSR_INT_BIT_SW_ERR`: firmware error.
        SW_ERR: [25],
        /// `CSR_INT_BIT_SCD`: a TX queue pointer advanced.
        SCD: [26],
        /// `CSR_INT_BIT_FH_TX`: TX DMA (firmware load chunks).
        FH_TX: [27],
        /// `CSR_INT_BIT_RX_PERIODIC`.
        RX_PERIODIC: [28],
        /// `CSR_INT_BIT_HW_ERR`: DMA hardware error.
        HW_ERR: [29],
        /// `CSR_INT_BIT_FH_RX`: RX DMA.
        FH_RX: [31],
    }
}

impl CsrInt {
    /// `CSR_INI_SET_MASK`: every cause the driver enables when the
    /// firmware runs.
    pub const INI_SET_MASK: u32 = (1 << 31)
        | (1 << 29)
        | (1 << 27)
        | (1 << 25)
        | (1 << 7)
        | (1 << 3)
        | (1 << 1)
        | (1 << 2)
        | 1
        | (1 << 28);
}

bitfield! {
    /// `CSR_RESET` (`CSR_RESET_REG_FLAG_*`).
    pub struct CsrReset(u32) {
        /// `CSR_RESET_REG_FLAG_NEVO_RESET`.
        NEVO_RESET: [0],
        /// `CSR_RESET_REG_FLAG_FORCE_NMI`.
        FORCE_NMI: [1],
        /// `CSR_RESET_REG_FLAG_SW_RESET`.
        SW_RESET: [7],
        /// `CSR_RESET_REG_FLAG_MASTER_DISABLED`.
        MASTER_DISABLED: [8],
        /// `CSR_RESET_REG_FLAG_STOP_MASTER`.
        STOP_MASTER: [9],
        /// `CSR_RESET_LINK_PWR_MGMT_DISABLED`.
        LINK_PWR_MGMT_DISABLED: [31],
    }
}

bitfield! {
    /// `CSR_GP_CNTRL` (`CSR_GP_CNTRL_REG_FLAG_*`).
    pub struct GpCntrl(u32) {
        /// `CSR_GP_CNTRL_REG_FLAG_MAC_CLOCK_READY` (also
        /// `CSR_GP_CNTRL_REG_VAL_MAC_ACCESS_EN`).
        MAC_CLOCK_READY: [0],
        /// `CSR_GP_CNTRL_REG_FLAG_INIT_DONE`: move to D0A (pre-Bz).
        INIT_DONE: [2],
        /// `CSR_GP_CNTRL_REG_FLAG_MAC_ACCESS_REQ`: keep the NIC awake (pre-Bz).
        MAC_ACCESS_REQ: [3],
        /// `CSR_GP_CNTRL_REG_FLAG_GOING_TO_SLEEP`.
        GOING_TO_SLEEP: [4],
        /// `CSR_GP_CNTRL_REG_FLAG_MAC_INIT`: move to D0A (Bz).
        MAC_INIT: [6],
        /// `CSR_GP_CNTRL_REG_FLAG_ROM_START`: start the ROM (Bz).
        ROM_START: [7],
        /// `CSR_GP_CNTRL_REG_FLAG_XTAL_ON`.
        XTAL_ON: [10],
        /// `CSR_GP_CNTRL_REG_FLAG_MAC_STATUS`: MAC clock ready / access
        /// granted (Bz).
        MAC_STATUS: [20],
        /// `CSR_GP_CNTRL_REG_FLAG_BZ_MAC_ACCESS_REQ`.
        BZ_MAC_ACCESS_REQ: [21],
        /// `CSR_GP_CNTRL_REG_FLAG_RFKILL_WAKE_L1A_EN`.
        RFKILL_WAKE_L1A_EN: [26],
        /// `CSR_GP_CNTRL_REG_FLAG_HW_RF_KILL_SW`: clear when the radio is
        /// killed by the hardware switch.
        HW_RF_KILL_SW: [27],
        /// `CSR_GP_CNTRL_REG_FLAG_BUS_MASTER_DISABLE_STATUS` (Bz).
        BUS_MASTER_DISABLE_STATUS: [28],
        /// `CSR_GP_CNTRL_REG_FLAG_BUS_MASTER_DISABLE_REQ` (Bz).
        BUS_MASTER_DISABLE_REQ: [29],
        /// `CSR_GP_CNTRL_REG_FLAG_SW_RESET` (Bz).
        SW_RESET: [31],
    }
}

bitfield! {
    /// `CSR_HW_REV` (`CSR_HW_REV_STEP_DASH`, `CSR_HW_REV_TYPE`).
    pub struct HwRev(u32) {
        /// MAC step and dash.
        STEP_DASH: [0..4],
        /// `CSR_HW_REV_TYPE`: the MAC type (`IWL_CFG_MAC_TYPE_*`).
        TYPE: [4..16],
    }
}

bitfield! {
    /// `CSR_HW_RF_ID` (`CSR_HW_RFID_*`).
    pub struct HwRfId(u32) {
        /// `CSR_HW_RFID_FLAVOR`.
        FLAVOR: [0..4],
        /// `CSR_HW_RFID_DASH`.
        DASH: [4..8],
        /// `CSR_HW_RFID_STEP`.
        STEP: [8..12],
        /// `CSR_HW_RFID_TYPE`.
        TYPE: [12..24],
        /// `CSR_HW_RFID_IS_CDB`.
        CDB: [28],
        /// `CSR_HW_RFID_IS_JACKET`.
        JACKET: [29],
    }
}

bitfield! {
    /// `CSR_MSIX_HW_INT_CAUSES_AD` / `_MASK_AD` (`enum msix_hw_int_causes`).
    pub struct MsixHw(u32) {
        /// `MSIX_HW_INT_CAUSES_REG_ALIVE`.
        ALIVE: [0],
        /// `MSIX_HW_INT_CAUSES_REG_WAKEUP` (also `_IML`: the image loader
        /// finished, AX210).
        WAKEUP: [1],
        /// `MSIX_HW_INT_CAUSES_REG_RESET_DONE`.
        RESET_DONE: [2],
        /// `MSIX_HW_INT_CAUSES_REG_TOP_FATAL_ERR`.
        TOP_FATAL_ERR: [3],
        /// `MSIX_HW_INT_CAUSES_REG_SW_ERR_BZ`.
        SW_ERR_BZ: [5],
        /// `MSIX_HW_INT_CAUSES_REG_CT_KILL`.
        CT_KILL: [6],
        /// `MSIX_HW_INT_CAUSES_REG_RF_KILL`.
        RF_KILL: [7],
        /// `MSIX_HW_INT_CAUSES_REG_PERIODIC`.
        PERIODIC: [8],
        /// `MSIX_HW_INT_CAUSES_REG_SW_ERR` (pre-Bz).
        SW_ERR: [25],
        /// `MSIX_HW_INT_CAUSES_REG_SCD`.
        SCD: [26],
        /// `MSIX_HW_INT_CAUSES_REG_FH_TX`.
        FH_TX: [27],
        /// `MSIX_HW_INT_CAUSES_REG_HW_ERR`.
        HW_ERR: [29],
        /// `MSIX_HW_INT_CAUSES_REG_HAP`.
        HAP: [30],
    }
}

bitfield! {
    /// `CSR_MSIX_FH_INT_CAUSES_AD` / `_MASK_AD` (`enum msix_fh_int_causes`).
    pub struct MsixFh(u32) {
        /// `MSIX_FH_INT_CAUSES_Q(q)`: RX queue *q* (bit *q*).
        RXQ: [0..16],
        /// `MSIX_FH_INT_CAUSES_D2S_CH0_NUM`: firmware chunk load done.
        D2S_CH0: [16],
        /// `MSIX_FH_INT_CAUSES_D2S_CH1_NUM`.
        D2S_CH1: [17],
        /// `MSIX_FH_INT_CAUSES_S2D`.
        S2D: [19],
        /// `MSIX_FH_INT_CAUSES_FH_ERR`: a flow-handler error (firmware dead).
        FH_ERR: [21],
    }
}

/// `MSIX_NON_AUTO_CLEAR_CAUSE`: set in an IVAR byte when the vector serves
/// several causes.
pub const MSIX_NON_AUTO_CLEAR_CAUSE: u8 = 1 << 7;

/// One non-RX cause of the MSI-X IVAR table: the mask register it lives in,
/// its bit and its IVAR byte (Linux `struct iwl_causes_list`, `IWL_CAUSE`:
/// an FH cause's IVAR index is its bit − 16, an HW cause's its bit + 16).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Cause {
    /// In `CSR_MSIX_HW_INT_MASK_AD` (else `CSR_MSIX_FH_INT_MASK_AD`).
    pub hw: bool,
    /// The bit in its mask register.
    pub bit: u8,
}

impl Cause {
    /// The cause's byte index in `CSR_MSIX_IVAR`.
    #[must_use]
    pub const fn ivar(self) -> u8 {
        if self.hw {
            self.bit + 16
        } else {
            self.bit - 16
        }
    }
}

/// `causes_list_common` (`trans.c`): every non-RX cause, mapped to the
/// default vector by `iwl_pcie_map_non_rx_causes()`.
pub const CAUSES_COMMON: [Cause; 15] = [
    Cause { hw: false, bit: 16 },
    Cause { hw: false, bit: 17 },
    Cause { hw: false, bit: 19 },
    Cause { hw: false, bit: 21 },
    Cause { hw: true, bit: 0 },
    Cause { hw: true, bit: 1 },
    Cause { hw: true, bit: 2 },
    Cause { hw: true, bit: 3 },
    Cause { hw: true, bit: 6 },
    Cause { hw: true, bit: 7 },
    Cause { hw: true, bit: 8 },
    Cause { hw: true, bit: 26 },
    Cause { hw: true, bit: 27 },
    Cause { hw: true, bit: 29 },
    Cause { hw: true, bit: 30 },
];
/// `causes_list_pre_bz`: `MSIX_HW_INT_CAUSES_REG_SW_ERR`.
pub const CAUSE_SW_ERR: Cause = Cause { hw: true, bit: 25 };
/// `causes_list_bz`: `MSIX_HW_INT_CAUSES_REG_SW_ERR_BZ`.
pub const CAUSE_SW_ERR_BZ: Cause = Cause { hw: true, bit: 5 };

/// Periphery register addresses (`iwl-prph.h`, `iwl-fh.h`), reached
/// through the `HBUS_TARG_PRPH_*` window. Plain addresses, not
/// [`hw::Reg`]s: they are not offsets in BAR0.
pub mod prph {
    /// `APMG_CLK_EN_REG`.
    pub const APMG_CLK_EN_REG: u32 = 0x3004;
    /// `APMG_PCIDEV_STT_REG`.
    pub const APMG_PCIDEV_STT_REG: u32 = 0x3010;
    /// `APMG_RTC_INT_STT_REG`.
    pub const APMG_RTC_INT_STT_REG: u32 = 0x301c;
    /// `APMG_CLK_VAL_DMA_CLK_RQT`.
    pub const APMG_CLK_VAL_DMA_CLK_RQT: u32 = 0x0000_0200;
    /// `APMG_PCIDEV_STT_VAL_L1_ACT_DIS`.
    pub const APMG_PCIDEV_STT_VAL_L1_ACT_DIS: u32 = 0x0000_0800;
    /// `APMG_PCIDEV_STT_VAL_WAKE_ME`.
    pub const APMG_PCIDEV_STT_VAL_WAKE_ME: u32 = 0x0000_4000;
    /// `APMG_RTC_INT_STT_RFKILL`.
    pub const APMG_RTC_INT_STT_RFKILL: u32 = 0x1000_0000;
    /// `DEVICE_SET_NMI_REG` (pre-9000).
    pub const DEVICE_SET_NMI_REG: u32 = 0x00a0_1c30;
    /// `DEVICE_SET_NMI_VAL_DRV`.
    pub const DEVICE_SET_NMI_VAL_DRV: u32 = 1 << 7;
    /// `UREG_NIC_SET_NMI_DRIVER` (UMAC periphery).
    pub const UREG_NIC_SET_NMI_DRIVER: u32 = 0x00a0_5c10;
    /// `UREG_NIC_SET_NMI_DRIVER_NMI_FROM_DRIVER`.
    pub const UREG_NIC_SET_NMI_DRIVER_NMI_FROM_DRIVER: u32 = 1 << 24;
    /// `UREG_NIC_SET_NMI_DRIVER_RESET_HANDSHAKE`.
    pub const UREG_NIC_SET_NMI_DRIVER_RESET_HANDSHAKE: u32 = (1 << 24) | (1 << 25);
    /// `UREG_DOORBELL_TO_ISR6` (UMAC periphery, AX210).
    pub const UREG_DOORBELL_TO_ISR6: u32 = 0x00a0_5c04;
    /// `UREG_DOORBELL_TO_ISR6_NMI_BIT`.
    pub const UREG_DOORBELL_TO_ISR6_NMI_BIT: u32 = 1;
    /// `UREG_DOORBELL_TO_ISR6_RESET_HANDSHAKE`.
    pub const UREG_DOORBELL_TO_ISR6_RESET_HANDSHAKE: u32 = 0b11;
    /// `UREG_CPU_INIT_RUN`: start the CPUs after the self-load is set up.
    pub const UREG_CPU_INIT_RUN: u32 = 0x00a0_5c44;
    /// `UREG_CHICK`: MSI / MSI-X selection.
    pub const UREG_CHICK: u32 = 0x00a0_5c00;
    /// `UREG_CHICK_MSI_ENABLE`.
    pub const UREG_CHICK_MSI_ENABLE: u32 = 1 << 24;
    /// `UREG_CHICK_MSIX_ENABLE`.
    pub const UREG_CHICK_MSIX_ENABLE: u32 = 1 << 25;
    /// `OSC_CLK` (7260/3160 host-interrupt-operation-mode workaround).
    pub const OSC_CLK: u32 = 0x00a0_4068;
    /// `OSC_CLK_FORCE_CONTROL`.
    pub const OSC_CLK_FORCE_CONTROL: u32 = 0x8;
    /// `HPM_MAC_LTR_CSR`.
    pub const HPM_MAC_LTR_CSR: u32 = 0x00a0_348c;
    /// `HPM_MAC_LRT_ENABLE_ALL`.
    pub const HPM_MAC_LRT_ENABLE_ALL: u32 = 0xf;
    /// `HPM_UMAC_LTR`.
    pub const HPM_UMAC_LTR: u32 = 0x00a0_3480;
    /// `HPM_DEBUG` (UMAC periphery).
    pub const HPM_DEBUG: u32 = 0x00a0_3440;
    /// `PERSISTENCE_BIT` in [`HPM_DEBUG`].
    pub const PERSISTENCE_BIT: u32 = 1 << 12;
    /// `PREG_WFPM_ACCESS` in the write-protect registers.
    pub const PREG_WFPM_ACCESS: u32 = 1 << 12;
    /// `PREG_PRPH_WPROT_9000`.
    pub const PREG_PRPH_WPROT_9000: u32 = 0x00a0_4ce0;
    /// `PREG_PRPH_WPROT_22000`.
    pub const PREG_PRPH_WPROT_22000: u32 = 0x00a0_4d00;
    /// `HPM_HIPM_GEN_CFG`.
    pub const HPM_HIPM_GEN_CFG: u32 = 0x00a0_3458;
    /// `HPM_HIPM_GEN_CFG_CR_PG_EN`.
    pub const HPM_HIPM_GEN_CFG_CR_PG_EN: u32 = 1;
    /// `HPM_HIPM_GEN_CFG_CR_SLP_EN`.
    pub const HPM_HIPM_GEN_CFG_CR_SLP_EN: u32 = 1 << 1;
    /// `HPM_HIPM_GEN_CFG_CR_FORCE_ACTIVE`.
    pub const HPM_HIPM_GEN_CFG_CR_FORCE_ACTIVE: u32 = 1 << 10;
    /// `WFPM_CTRL_REG` (UMAC periphery).
    pub const WFPM_CTRL_REG: u32 = 0x00a0_3030;
    /// `WFPM_AUX_CTL_AUX_IF_MAC_OWNER_MSK`.
    pub const WFPM_AUX_CTL_AUX_IF_MAC_OWNER_MSK: u32 = 0x8000_0000;
    /// `CNVI_AUX_MISC_CHIP`.
    pub const CNVI_AUX_MISC_CHIP: u32 = 0x00a2_00b0;
    /// `SD_REG_VER` (CRF id, pre-AX210).
    pub const SD_REG_VER: u32 = 0x00a2_9600;
    /// `SD_REG_VER_GEN2` (CRF id, AX210+).
    pub const SD_REG_VER_GEN2: u32 = 0x00a2_b800;
    /// `RFH_RXF_DMA_CFG` (9000 RX DMA, 0 stops it).
    pub const RFH_RXF_DMA_CFG: u32 = 0x00a0_9820;
    /// `RFH_RXF_DMA_CFG_AX210` (UMAC periphery).
    pub const RFH_RXF_DMA_CFG_AX210: u32 = 0x00a0_7880;
    /// `RFH_GEN_STATUS`.
    pub const RFH_GEN_STATUS: u32 = 0x00a0_9808;
    /// `RFH_GEN_STATUS_AX210` (UMAC periphery).
    pub const RFH_GEN_STATUS_AX210: u32 = 0x00a0_7824;
    /// `RXF_DMA_IDLE` in the RFH status registers.
    pub const RXF_DMA_IDLE: u32 = 1 << 31;
    /// `UMAG_SB_CPU_1_STATUS`: IML/ROM data1 (22000+).
    pub const UMAG_SB_CPU_1_STATUS: u32 = 0x00a0_38c0;
    /// `UMAG_SB_CPU_2_STATUS`: IML/ROM error/state (22000+).
    pub const UMAG_SB_CPU_2_STATUS: u32 = 0x00a0_38c4;
    /// `SB_CPU_1_STATUS` (8000/9000).
    pub const SB_CPU_1_STATUS: u32 = 0x00a0_1e30;
    /// `SB_CPU_2_STATUS` (8000/9000).
    pub const SB_CPU_2_STATUS: u32 = 0x00a0_1e34;

    /// `APMG_CLK_DIS_REG`.
    pub const APMG_CLK_DIS_REG: u32 = 0x3008;
    /// `APMG_PS_CTRL_REG` (7000).
    pub const APMG_PS_CTRL_REG: u32 = 0x300c;
    /// `APMG_PS_CTRL_EARLY_PWR_OFF_RESET_DIS`.
    pub const APMG_PS_CTRL_EARLY_PWR_OFF_RESET_DIS: u32 = 0x0040_0000;
    /// `APMG_PS_CTRL_MSK_PWR_SRC`.
    pub const APMG_PS_CTRL_MSK_PWR_SRC: u32 = 0x0300_0000;
    /// `APMG_PS_CTRL_VAL_PWR_SRC_VMAIN`.
    pub const APMG_PS_CTRL_VAL_PWR_SRC_VMAIN: u32 = 0;
    /// `RELEASE_CPU_RESET` (8000 and later; the address 7000 calls
    /// `APMG_PS_CTRL_REG`).
    pub const RELEASE_CPU_RESET: u32 = 0x300c;
    /// `RELEASE_CPU_RESET_BIT`.
    pub const RELEASE_CPU_RESET_BIT: u32 = 1 << 24;
    /// `LMPM_SECURE_UCODE_LOAD_CPU2_HDR_ADDR` (7000 dual-CPU images).
    pub const LMPM_SECURE_UCODE_LOAD_CPU2_HDR_ADDR: u32 = 0x1e7c;
    /// `LMPM_SECURE_CPU2_HDR_MEM_SPACE`.
    pub const LMPM_SECURE_CPU2_HDR_MEM_SPACE: u32 = 0x0042_0400;
    /// `WFPM_GP2`: a debug word `iwl_pcie_load_given_ucode_8000()` presets.
    pub const WFPM_GP2: u32 = 0x00a0_30b4;
    /// `LMPM_CHICK`.
    pub const LMPM_CHICK: u32 = 0x00a0_1ff8;
    /// `LMPM_CHICK_EXTENDED_ADDR_SPACE`.
    pub const LMPM_CHICK_EXTENDED_ADDR_SPACE: u32 = 1 << 0;
    /// `IWL_FW_MEM_EXTENDED_START` (`trans.c`): sections loaded here need
    /// `LMPM_CHICK_EXTENDED_ADDR_SPACE`.
    pub const IWL_FW_MEM_EXTENDED_START: u32 = 0x0004_0000;
    /// `IWL_FW_MEM_EXTENDED_END`.
    pub const IWL_FW_MEM_EXTENDED_END: u32 = 0x0005_7fff;

    /// `SCD_BASE`: the TX scheduler (pre-22000).
    pub const SCD_BASE: u32 = 0x00a0_2c00;
    /// `SCD_SRAM_BASE_ADDR`: where the scheduler's context lives in device
    /// memory (the firmware sets it).
    pub const SCD_SRAM_BASE_ADDR: u32 = SCD_BASE;
    /// `SCD_DRAM_BASE_ADDR`: the byte-count tables, bits 41:10.
    pub const SCD_DRAM_BASE_ADDR: u32 = SCD_BASE + 0x8;
    /// `SCD_TXFACT`: active TX FIFOs.
    pub const SCD_TXFACT: u32 = SCD_BASE + 0x10;
    /// `SCD_QUEUECHAIN_SEL`.
    pub const SCD_QUEUECHAIN_SEL: u32 = SCD_BASE + 0xe8;
    /// `SCD_AGGR_SEL`.
    pub const SCD_AGGR_SEL: u32 = SCD_BASE + 0x248;
    /// `SCD_GP_CTRL`.
    pub const SCD_GP_CTRL: u32 = SCD_BASE + 0x1a8;
    /// `SCD_EN_CTRL`.
    pub const SCD_EN_CTRL: u32 = SCD_BASE + 0x254;
    /// `SCD_GP_CTRL_ENABLE_31_QUEUES`.
    pub const SCD_GP_CTRL_ENABLE_31_QUEUES: u32 = 1 << 0;
    /// `SCD_GP_CTRL_AUTO_ACTIVE_MODE`.
    pub const SCD_GP_CTRL_AUTO_ACTIVE_MODE: u32 = 1 << 18;
    /// `SCD_QUEUE_STTS_REG_POS_TXF`.
    pub const SCD_QUEUE_STTS_REG_POS_TXF: u32 = 0;
    /// `SCD_QUEUE_STTS_REG_POS_ACTIVE`.
    pub const SCD_QUEUE_STTS_REG_POS_ACTIVE: u32 = 3;
    /// `SCD_QUEUE_STTS_REG_POS_WSL`.
    pub const SCD_QUEUE_STTS_REG_POS_WSL: u32 = 4;
    /// `SCD_QUEUE_STTS_REG_POS_SCD_ACT_EN`.
    pub const SCD_QUEUE_STTS_REG_POS_SCD_ACT_EN: u32 = 19;
    /// `SCD_QUEUE_STTS_REG_MSK`.
    pub const SCD_QUEUE_STTS_REG_MSK: u32 = 0x017f_0000;
    /// `SCD_CONTEXT_MEM_LOWER_BOUND` (device memory, from `SCD_SRAM_BASE_ADDR`).
    pub const SCD_CONTEXT_MEM_LOWER_BOUND: u32 = 0x600;
    /// `SCD_TRANS_TBL_MEM_LOWER_BOUND`.
    pub const SCD_TRANS_TBL_MEM_LOWER_BOUND: u32 = 0x7e0;
    /// `SCD_WIN_SIZE`.
    pub const SCD_WIN_SIZE: u32 = 64;
    /// `SCD_FRAME_LIMIT`.
    pub const SCD_FRAME_LIMIT: u32 = 64;

    /// `SCD_QUEUE_WRPTR(q)`.
    #[must_use]
    pub const fn scd_queue_wrptr(q: u32) -> u32 {
        if q < 20 {
            SCD_BASE + 0x18 + q * 4
        } else {
            SCD_BASE + 0x284 + (q - 20) * 4
        }
    }
    /// `SCD_QUEUE_RDPTR(q)` (Linux's `+ chnl * 4` for queues 20 and up,
    /// not `(chnl - 20) * 4`, kept as is).
    #[must_use]
    pub const fn scd_queue_rdptr(q: u32) -> u32 {
        if q < 20 {
            SCD_BASE + 0x68 + q * 4
        } else {
            SCD_BASE + 0x2b4 + q * 4
        }
    }
    /// `SCD_QUEUE_STATUS_BITS(q)`.
    #[must_use]
    pub const fn scd_queue_status_bits(q: u32) -> u32 {
        if q < 20 {
            SCD_BASE + 0x10c + q * 4
        } else {
            SCD_BASE + 0x334 + q * 4
        }
    }
    /// `SCD_CONTEXT_QUEUE_OFFSET(q)`.
    #[must_use]
    pub const fn scd_context_queue_offset(q: u32) -> u32 {
        SCD_CONTEXT_MEM_LOWER_BOUND + q * 8
    }
    /// `SCD_TRANS_TBL_OFFSET_QUEUE(q)`.
    #[must_use]
    pub const fn scd_trans_tbl_offset_queue(q: u32) -> u32 {
        (SCD_TRANS_TBL_MEM_LOWER_BOUND + q * 2) & 0xfffc
    }
    /// `SCD_QUEUE_CTX_REG2_VAL(WIN_SIZE, w) | SCD_QUEUE_CTX_REG2_VAL(FRAME_LIMIT, f)`.
    #[must_use]
    pub const fn scd_queue_ctx_reg2(win: u32, frame_limit: u32) -> u32 {
        (win & 0x7f) | ((frame_limit & 0x7f) << 16)
    }

    /// `RFH_Q0_FRBDCB_BA_LSB`: RX queue *q*'s free ring (64-bit, 8 apart).
    pub const RFH_Q0_FRBDCB_BA_LSB: u32 = 0x00a0_8000;
    /// `RFH_Q0_FRBDCB_WIDX`.
    pub const RFH_Q0_FRBDCB_WIDX: u32 = 0x00a0_8080;
    /// `RFH_Q0_FRBDCB_RIDX`.
    pub const RFH_Q0_FRBDCB_RIDX: u32 = 0x00a0_80c0;
    /// `RFH_Q0_URBDCB_BA_LSB`: the used ring (64-bit).
    pub const RFH_Q0_URBDCB_BA_LSB: u32 = 0x00a0_8100;
    /// `RFH_Q0_URBDCB_WIDX`.
    pub const RFH_Q0_URBDCB_WIDX: u32 = 0x00a0_8180;
    /// `RFH_Q0_URBD_STTS_WPTR_LSB`: the status word (64-bit).
    pub const RFH_Q0_URBD_STTS_WPTR_LSB: u32 = 0x00a0_8200;
    /// `RFH_RXF_RXQ_ACTIVE`: free (bit *q*) and used (bit 16 + *q*) queues
    /// enabled.
    pub const RFH_RXF_RXQ_ACTIVE: u32 = 0x00a0_980c;
    /// `RFH_GEN_CFG`.
    pub const RFH_GEN_CFG: u32 = 0x00a0_9800;
    /// `RFH_GEN_CFG_SERVICE_DMA_SNOOP`.
    pub const RFH_GEN_CFG_SERVICE_DMA_SNOOP: u32 = 1 << 0;
    /// `RFH_GEN_CFG_RFH_DMA_SNOOP`.
    pub const RFH_GEN_CFG_RFH_DMA_SNOOP: u32 = 1 << 1;
    /// `RFH_GEN_CFG_RB_CHUNK_SIZE` (bit 4: 1 = 128 bytes, 0 = 64).
    pub const RFH_GEN_CFG_RB_CHUNK_SIZE: u32 = 1 << 4;
    /// `RFH_GEN_CFG_DEFAULT_RXQ_NUM` (bits 8-11).
    pub const RFH_GEN_CFG_DEFAULT_RXQ_NUM: u32 = 0xf00;
    /// `RFH_DMA_EN_ENABLE_VAL`.
    pub const RFH_DMA_EN_ENABLE_VAL: u32 = 1 << 31;
    /// `RFH_RXF_DMA_MIN_RB_4_8`.
    pub const RFH_RXF_DMA_MIN_RB_4_8: u32 = 3 << 24;
    /// `RFH_RXF_DMA_DROP_TOO_LARGE_MASK`.
    pub const RFH_RXF_DMA_DROP_TOO_LARGE_MASK: u32 = 0x0400_0000;
    /// `RFH_RXF_DMA_RBDCB_SIZE_POS`.
    pub const RFH_RXF_DMA_RBDCB_SIZE_POS: u32 = 20;
    /// `RFH_RXF_DMA_RB_SIZE_POS`.
    pub const RFH_RXF_DMA_RB_SIZE_POS: u32 = 16;
}

#[cfg(test)]
mod tests {
    use super::*;

    fn m(f: hw::bits::Field<u32>) -> u32 {
        (((1u64 << f.width) - 1) << f.shift) as u32
    }

    /// Field positions against the `#define`s of `iwl-csr.h`.
    #[test]
    fn fields_match_linux_masks() {
        assert_eq!(m(HwIfConfig::PCI_OWN_SET), 0x0040_0000);
        assert_eq!(m(HwIfConfig::HAP_WAKE), 0x0008_0000);
        assert_eq!(m(HwIfConfig::WAKE_ME), 0x0800_0000);
        assert_eq!(m(HwIfConfig::WAKE_ME_PCIE_OWNER_EN), 0x1000_0000);
        assert_eq!(m(HwIfConfig::IAMT_UP), 0x0100_0000);
        assert_eq!(m(HwIfConfig::ME_OWN), 0x0200_0000);
        assert_eq!(m(HwIfConfig::PHY_STEP), 0x0000_C000);
        assert_eq!(m(GpCntrl::MAC_CLOCK_READY), 0x1);
        assert_eq!(m(GpCntrl::INIT_DONE), 0x4);
        assert_eq!(m(GpCntrl::MAC_ACCESS_REQ), 0x8);
        assert_eq!(m(GpCntrl::GOING_TO_SLEEP), 0x10);
        assert_eq!(m(GpCntrl::XTAL_ON), 0x400);
        assert_eq!(m(GpCntrl::HW_RF_KILL_SW), 0x0800_0000);
        assert_eq!(m(GpCntrl::RFKILL_WAKE_L1A_EN), 0x0400_0000);
        assert_eq!(m(GpCntrl::MAC_STATUS), 1 << 20);
        assert_eq!(m(GpCntrl::BZ_MAC_ACCESS_REQ), 1 << 21);
        assert_eq!(m(CsrReset::SW_RESET), 0x80);
        assert_eq!(m(CsrReset::MASTER_DISABLED), 0x100);
        assert_eq!(m(CsrReset::STOP_MASTER), 0x200);
        assert_eq!(m(CsrInt::FH_RX), 1 << 31);
        assert_eq!(m(CsrInt::SW_ERR), 1 << 25);
        assert_eq!(m(HwRev::TYPE), 0xFFF0);
        assert_eq!(m(HwRfId::TYPE), 0x00FF_F000);
        assert_eq!(m(MsixHw::SW_ERR), 1 << 25);
        assert_eq!(m(MsixFh::FH_ERR), 1 << 21);
        assert_eq!(CsrInt::INI_SET_MASK, 0xBA00_008F);
        assert_eq!(CSR_MSIX_IVAR.at(0, 1).offset, 0x2890);
        assert_eq!(RFH_Q0_FRBDCB_WIDX_TRG.at(1, 4).offset, 0x1c84);
        // FH_MEM_CBBC_QUEUE(): three windows.
        assert_eq!(fh_mem_cbbc_queue(0).unwrap().offset, 0x19d0);
        assert_eq!(fh_mem_cbbc_queue(15).unwrap().offset, 0x1a0c);
        assert_eq!(fh_mem_cbbc_queue(16).unwrap().offset, 0x1bf0);
        assert_eq!(fh_mem_cbbc_queue(20).unwrap().offset, 0x1b20);
        assert_eq!(fh_mem_cbbc_queue(31).unwrap().offset, 0x1b4c);
        assert!(fh_mem_cbbc_queue(32).is_none());
        // The service channel (9) and the FH rows iwl-fh.h computes.
        assert_eq!(
            FH_TCSR_CHNL_TX_CONFIG_REG.at(FH_SRVC_CHNL, 0x20).offset,
            0x1e20
        );
        assert_eq!(
            FH_TCSR_CHNL_TX_BUF_STS_REG.at(FH_SRVC_CHNL, 0x20).offset,
            0x1e28
        );
        assert_eq!(FH_TFDIB_CTRL0_REG.at(FH_SRVC_CHNL, 8).offset, 0x1948);
        assert_eq!(FH_TFDIB_CTRL1_REG.at(FH_SRVC_CHNL, 8).offset, 0x194c);
        assert_eq!(fh_tssr_tx_status_chnl_idle(7), 0x0080_0000);
        // The scheduler's per-queue registers and SRAM offsets.
        assert_eq!(prph::scd_queue_status_bits(0), 0x00a0_2d0c);
        assert_eq!(prph::scd_queue_status_bits(20), 0x00a0_2c00 + 0x334 + 80);
        assert_eq!(prph::scd_queue_rdptr(4), 0x00a0_2c78);
        assert_eq!(prph::scd_trans_tbl_offset_queue(31), 0x81c);
        assert_eq!(prph::scd_queue_ctx_reg2(64, 64), 0x0040_0040);
    }

    /// `IWL_CAUSE()`'s address arithmetic: FH bits −16, HW bits +16.
    #[test]
    fn cause_ivar_indices() {
        assert_eq!(CAUSES_COMMON[0].ivar(), 0);
        assert_eq!(CAUSES_COMMON[3].ivar(), 5);
        assert_eq!(CAUSES_COMMON[4].ivar(), 16);
        assert_eq!(CAUSE_SW_ERR.ivar(), 41);
        assert_eq!(CAUSE_SW_ERR_BZ.ivar(), 21);
    }
}
