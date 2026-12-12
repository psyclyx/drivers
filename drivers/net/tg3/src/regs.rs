//! Register maps of the Tigon3 (Linux `tg3.h`).
//!
//! [`TG3`] is BAR0: the first 256 bytes mirror PCI configuration space
//! (`TG3PCI_*`), then the mailboxes, the MAC and every on-chip block
//! (`*_MODE` registers, host coalescing, buffer manager, DMA engines, GRC,
//! NVRAM, CPMU, the PCIe port registers) and, from `0x8000`, a 32 KiB
//! window into NIC SRAM. [`TG3_APE`] is BAR2: the Application Processing
//! Engine's registers and shared memory, present on parts with a
//! management processor (`TG3_FLAG_ENABLE_APE`).
//!
//! Names are Linux's `#define`s. A 64-bit mailbox (`MAILBOX_*`, `HOSTCC_*_HOST_ADDR`)
//! is two dwords, high first (`TG3_64BIT_REG_HIGH` = 0, `TG3_64BIT_REG_LOW`
//! = 4); the driver writes only the low dword of a mailbox, so the map
//! names the mailbox at its low dword (Linux's
//! `MAILBOX_SNDHOST_PROD_IDX_0 + TG3_64BIT_REG_LOW`). Register bits are
//! masks in submodules named after the register, as in `tg3.h`; the few
//! registers a trace decodes field by field are `bitfield!` types.
//!
//! The interrupt mailbox and `TG3PCI_MISC_HOST_CTRL` (whose bit 1 masks
//! the PCI interrupt) are `unordered`: writing them never hands memory to
//! the device (`tg3_disable_ints()`, `tg3_int_reenable()`).

use hw::bitfield;

/// `TG3_64BIT_REG_HIGH`.
pub const TG3_64BIT_REG_HIGH: usize = 0x0;
/// `TG3_64BIT_REG_LOW`.
pub const TG3_64BIT_REG_LOW: usize = 0x4;

hw::regs! {
    /// BAR0 of a Tigon3: the configuration-space mirror, mailboxes, MAC
    /// and block registers, by Linux name.
    pub map TG3 {
        /// `TG3PCI_MSI_DATA` (5704 BX: three hardware fixes live in its
        /// high bits, `tg3_reset_hw()`).
        TG3PCI_MSI_DATA: u32 = 0x64;
        /// `TG3PCI_MISC_HOST_CTRL`: byte/word swap, indirect access, the
        /// PCI interrupt mask, tagged status, and the chip revision in bits
        /// 31:16. Linux reads and writes it through configuration space
        /// (`pci_*_config_dword`) and through this mirror (`tw32`).
        TG3PCI_MISC_HOST_CTRL: u32 = 0x68, unordered;
        /// `TG3PCI_DMA_RW_CTRL`.
        TG3PCI_DMA_RW_CTRL: u32 = 0x6c;
        /// `TG3PCI_PCISTATE`.
        TG3PCI_PCISTATE: u32 = 0x70;
        /// `TG3PCI_CLOCK_CTRL`.
        TG3PCI_CLOCK_CTRL: u32 = 0x74;
        /// `TG3PCI_REG_BASE_ADDR`: the indirect register window's address.
        TG3PCI_REG_BASE_ADDR: u32 = 0x78;
        /// `TG3PCI_MEM_WIN_BASE_ADDR`: the NIC SRAM window's address
        /// (`tg3_read_mem()`/`tg3_write_mem()`).
        TG3PCI_MEM_WIN_BASE_ADDR: u32 = 0x7c;
        /// `TG3PCI_REG_DATA`.
        TG3PCI_REG_DATA: u32 = 0x80;
        /// `TG3PCI_MEM_WIN_DATA`: the dword of NIC SRAM at the window address.
        TG3PCI_MEM_WIN_DATA: u32 = 0x84;
        /// `TG3PCI_MISC_LOCAL_CTRL`.
        TG3PCI_MISC_LOCAL_CTRL: u32 = 0x90;
        /// `TG3PCI_DEV_STATUS_CTRL` (5762: the PCIe read request size).
        TG3PCI_DEV_STATUS_CTRL: u32 = 0xb4;
        /// `TG3PCI_DUAL_MAC_CTRL`.
        TG3PCI_DUAL_MAC_CTRL: u32 = 0xb8;
        /// `TG3PCI_PRODID_ASICREV`: the chip revision on parts whose
        /// `MISC_HOST_CTRL` says `ASIC_REV_USE_PROD_ID_REG`.
        TG3PCI_PRODID_ASICREV: u32 = 0xbc;
        /// `TG3PCI_GEN2_PRODID_ASICREV` (5717/5718/5719/5720/5762/5725/5727/57764/57767/57787).
        TG3PCI_GEN2_PRODID_ASICREV: u32 = 0xf4;
        /// `TG3PCI_GEN15_PRODID_ASICREV` (57761/57765/57781/57785/57791/57795/57762/57766/57782/57786).
        TG3PCI_GEN15_PRODID_ASICREV: u32 = 0xfc;
        /// `TG3_CORR_ERR_STAT`.
        TG3_CORR_ERR_STAT: u32 = 0x110;

        /// `MAILBOX_INTERRUPT_0 + TG3_64BIT_REG_LOW`: write 1 to mask the
        /// vector and deassert INTx, `tag << 24` to say how far the host has
        /// processed and unmask it.
        MAILBOX_INTERRUPT_0: u32 = 0x204, unordered;
        /// The interrupt mailboxes of MSI-X vectors 1..=4 (`tnapi->int_mbox`;
        /// the fifth lands on `MAILBOX_GENERAL_0 + 4`, as Linux's stride gives).
        MAILBOX_INTERRUPT_VEC: u32 = 0x20c, array(4, 8), unordered;
        /// `TG3_RX_STD_PROD_IDX_REG` (`MAILBOX_RCV_STD_PROD_IDX + TG3_64BIT_REG_LOW`):
        /// the standard receive ring's producer index.
        TG3_RX_STD_PROD_IDX_REG: u32 = 0x26c;
        /// `TG3_RX_JMB_PROD_IDX_REG`: the jumbo receive ring's producer index.
        TG3_RX_JMB_PROD_IDX_REG: u32 = 0x274;
        /// `MAILBOX_RCVRET_CON_IDX_0 + TG3_64BIT_REG_LOW`: the receive
        /// return ring's consumer index.
        MAILBOX_RCVRET_CON_IDX_0: u32 = 0x284;
        /// The return-ring consumers of vectors 2..=4 (`tnapi->consmbox`;
        /// vector 1 shares ring 0's).
        MAILBOX_RCVRET_CON_IDX_VEC: u32 = 0x28c, array(3, 8);
        /// `MAILBOX_SNDHOST_PROD_IDX_0 + TG3_64BIT_REG_LOW`: the host send
        /// ring's producer index (the transmit doorbell).
        MAILBOX_SNDHOST_PROD_IDX_0: u32 = 0x304;
        /// `MAILBOX_SNDNIC_PROD_IDX_0..15 + TG3_64BIT_REG_LOW`: the NIC-resident
        /// send rings of the parts before the 5705 (zeroed, never used).
        MAILBOX_SNDNIC_PROD_IDX: u32 = 0x384, array(16, 8);

        /// `MAC_MODE`.
        MAC_MODE: u32 = 0x400;
        /// `MAC_STATUS`.
        MAC_STATUS: u32 = 0x404;
        /// `MAC_EVENT`: which MAC events raise an attention.
        MAC_EVENT: u32 = 0x408;
        /// `MAC_LED_CTRL`.
        MAC_LED_CTRL: u32 = 0x40c;
        /// `MAC_ADDR_0_HIGH`..`MAC_ADDR_3_HIGH` (stride 8): bytes 0..2.
        MAC_ADDR_HIGH: u32 = 0x410, array(4, 8);
        /// `MAC_ADDR_0_LOW`..`MAC_ADDR_3_LOW` (stride 8): bytes 2..6.
        MAC_ADDR_LOW: u32 = 0x414, array(4, 8);
        /// `MAC_TX_BACKOFF_SEED`.
        MAC_TX_BACKOFF_SEED: u32 = 0x438;
        /// `MAC_RX_MTU_SIZE`.
        MAC_RX_MTU_SIZE: u32 = 0x43c;
        /// `MAC_TX_AUTO_NEG`: the 1000BASE-X configuration word the MAC
        /// sends while `MAC_MODE_SEND_CONFIGS` is set (TBI SerDes).
        MAC_TX_AUTO_NEG: u32 = 0x444;
        /// `MAC_RX_AUTO_NEG`: the configuration word last received.
        MAC_RX_AUTO_NEG: u32 = 0x448;
        /// `MAC_MI_COM`: the MDIO frame register.
        MAC_MI_COM: MiCom = 0x44c;
        /// `MAC_MI_STAT`.
        MAC_MI_STAT: u32 = 0x450;
        /// `MAC_MI_MODE`.
        MAC_MI_MODE: u32 = 0x454;
        /// `MAC_TX_MODE`.
        MAC_TX_MODE: u32 = 0x45c;
        /// `MAC_TX_STATUS` (5714 MII SerDes: `TX_STATUS_LINK_UP`).
        MAC_TX_STATUS: u32 = 0x460;
        /// `MAC_TX_LENGTHS`.
        MAC_TX_LENGTHS: u32 = 0x464;
        /// `MAC_RX_MODE`.
        MAC_RX_MODE: u32 = 0x468;
        /// `MAC_HASH_REG_0`..`MAC_HASH_REG_3`: the multicast hash filter.
        MAC_HASH_REG: u32 = 0x470, array(4, 4);
        /// `MAC_RCV_RULE_0`..`MAC_RCV_RULE_15` (stride 8).
        MAC_RCV_RULE: u32 = 0x480, array(16, 8);
        /// `MAC_RCV_VALUE_0`..`MAC_RCV_VALUE_15` (stride 8).
        MAC_RCV_VALUE: u32 = 0x484, array(16, 8);
        /// `MAC_RCV_RULE_CFG`.
        MAC_RCV_RULE_CFG: u32 = 0x500;
        /// `MAC_LOW_WMARK_MAX_RX_FRAME`.
        MAC_LOW_WMARK_MAX_RX_FRAME: u32 = 0x504;
        /// `MAC_EXTADDR_0_HIGH`..`MAC_EXTADDR_11_HIGH` (5703/5704).
        MAC_EXTADDR_HIGH: u32 = 0x530, array(12, 8);
        /// `MAC_EXTADDR_0_LOW`..`MAC_EXTADDR_11_LOW`.
        MAC_EXTADDR_LOW: u32 = 0x534, array(12, 8);
        /// `MAC_SERDES_CFG` (5704S: pre-emphasis, drive level, the
        /// hardware-autonegotiation workaround bits).
        MAC_SERDES_CFG: u32 = 0x590;
        /// `MAC_PHYCFG1` (5785: the RGMII interface timeouts and in-band status).
        MAC_PHYCFG1: u32 = 0x5a0;
        /// `MAC_PHYCFG2` (5785: the external PHY's LED and in-band status masks).
        MAC_PHYCFG2: u32 = 0x5a4;
        /// `MAC_EXT_RGMII_MODE` (5785).
        MAC_EXT_RGMII_MODE: u32 = 0x5a8;
        /// `SG_DIG_CTRL`: the 5704S hardware autonegotiation control; on the
        /// 5714/5780 the same offset is `SERDES_RX_CTRL`.
        SG_DIG_CTRL: u32 = 0x5b0;
        /// `SG_DIG_STATUS` (5717+: `SG_DIG_IS_SERDES` says which PHY address).
        SG_DIG_STATUS: u32 = 0x5b4;
        /// `MAC_RSS_INDIR_TBL_0`..: the RSS indirection table (16 dwords).
        MAC_RSS_INDIR_TBL: u32 = 0x630, array(16, 4);
        /// `MAC_RSS_HASH_KEY_0`..`MAC_RSS_HASH_KEY_9`.
        MAC_RSS_HASH_KEY: u32 = 0x670, array(10, 4);

        /// `MAC_TX_STATS_OCTETS`, the first transmit MAC statistic (the
        /// block runs to `0x87c`, read by [`crate::wire::stats`]).
        MAC_TX_STATS_OCTETS: u32 = 0x800;
        /// `MAC_RX_STATS_OCTETS`, the first receive MAC statistic (to `0x8b8`).
        MAC_RX_STATS_OCTETS: u32 = 0x880;

        /// `SNDDATAI_MODE`.
        SNDDATAI_MODE: u32 = 0xc00;
        /// `SNDDATAI_STATSCTRL`.
        SNDDATAI_STATSCTRL: u32 = 0xc08;
        /// `SNDDATAI_STATSENAB`.
        SNDDATAI_STATSENAB: u32 = 0xc0c;
        /// `ISO_PKT_TX` (5906 A1).
        ISO_PKT_TX: u32 = 0xc20;
        /// `SNDDATAC_MODE`.
        SNDDATAC_MODE: u32 = 0x1000;
        /// `SNDBDS_MODE`.
        SNDBDS_MODE: u32 = 0x1400;
        /// `SNDBDI_MODE`.
        SNDBDI_MODE: u32 = 0x1800;
        /// `SNDBDC_MODE`.
        SNDBDC_MODE: u32 = 0x1c00;
        /// `RCVLPC_MODE`.
        RCVLPC_MODE: u32 = 0x2000;
        /// `RCVLPC_CONFIG`.
        RCVLPC_CONFIG: u32 = 0x2010;
        /// `RCVLPC_STATSCTRL`.
        RCVLPC_STATSCTRL: u32 = 0x2014;
        /// `RCVLPC_STATS_ENABLE`.
        RCVLPC_STATS_ENABLE: u32 = 0x2018;
        /// `RCVLPC_NO_RCV_BD_CNT`.
        RCVLPC_NO_RCV_BD_CNT: u32 = 0x224c;
        /// `RCVLPC_IN_DISCARDS_CNT`.
        RCVLPC_IN_DISCARDS_CNT: u32 = 0x2250;
        /// `RCVLPC_IN_ERRORS_CNT`.
        RCVLPC_IN_ERRORS_CNT: u32 = 0x2254;
        /// `RCVDBDI_MODE`.
        RCVDBDI_MODE: u32 = 0x2400;
        /// `RCVDBDI_JUMBO_BD` + `TG3_BDINFO_*`: the jumbo ring control block.
        RCVDBDI_JUMBO_BD: u32 = 0x2440, region;
        /// `RCVDBDI_STD_BD` + `TG3_BDINFO_*`: the standard ring control block.
        RCVDBDI_STD_BD: u32 = 0x2450, region;
        /// `RCVDBDI_MINI_BD` + `TG3_BDINFO_*`: the mini ring (disabled on
        /// parts before the 5705).
        RCVDBDI_MINI_BD: u32 = 0x2460, region;
        /// `RCVDCC_MODE`.
        RCVDCC_MODE: u32 = 0x2800;
        /// `RCVBDI_MODE`.
        RCVBDI_MODE: u32 = 0x2c00;
        /// `RCVBDI_STD_THRESH`.
        RCVBDI_STD_THRESH: u32 = 0x2c18;
        /// `RCVBDI_JUMBO_THRESH`.
        RCVBDI_JUMBO_THRESH: u32 = 0x2c1c;
        /// `STD_REPLENISH_LWM`.
        STD_REPLENISH_LWM: u32 = 0x2d00;
        /// `JMB_REPLENISH_LWM`.
        JMB_REPLENISH_LWM: u32 = 0x2d04;
        /// `RCVCC_MODE`.
        RCVCC_MODE: u32 = 0x3000;
        /// `RCVLSC_MODE`.
        RCVLSC_MODE: u32 = 0x3400;
        /// `TG3_CPMU_DRV_STATUS`.
        TG3_CPMU_DRV_STATUS: u32 = 0x344c;
        /// `TG3_CPMU_CTRL`.
        TG3_CPMU_CTRL: u32 = 0x3600;
        /// `TG3_CPMU_LSPD_10MB_CLK`.
        TG3_CPMU_LSPD_10MB_CLK: u32 = 0x3604;
        /// `TG3_CPMU_LSPD_1000MB_CLK`.
        TG3_CPMU_LSPD_1000MB_CLK: u32 = 0x360c;
        /// `TG3_CPMU_LNK_AWARE_PWRMD`.
        TG3_CPMU_LNK_AWARE_PWRMD: u32 = 0x3610;
        /// `TG3_CPMU_HST_ACC`.
        TG3_CPMU_HST_ACC: u32 = 0x361c;
        /// `TG3_CPMU_CLCK_ORIDE`.
        TG3_CPMU_CLCK_ORIDE: u32 = 0x3624;
        /// `TG3_CPMU_CLCK_ORIDE_ENABLE`.
        TG3_CPMU_CLCK_ORIDE_ENABLE: u32 = 0x3628;
        /// `TG3_CPMU_STATUS`.
        TG3_CPMU_STATUS: u32 = 0x362c;
        /// `TG3_CPMU_PHY_STRAP`.
        TG3_CPMU_PHY_STRAP: u32 = 0x3664;
        /// `TG3_CPMU_PADRNG_CTL`.
        TG3_CPMU_PADRNG_CTL: u32 = 0x3668;
        /// `TG3_CPMU_EEE_MODE`.
        TG3_CPMU_EEE_MODE: u32 = 0x36b0;
        /// `TG3_CPMU_EEE_DBTMR1`.
        TG3_CPMU_EEE_DBTMR1: u32 = 0x36b4;
        /// `TG3_CPMU_EEE_DBTMR2`.
        TG3_CPMU_EEE_DBTMR2: u32 = 0x36b8;
        /// `TG3_CPMU_EEE_LNKIDL_CTRL`.
        TG3_CPMU_EEE_LNKIDL_CTRL: u32 = 0x36bc;
        /// `TG3_CPMU_EEE_CTRL`.
        TG3_CPMU_EEE_CTRL: u32 = 0x36d0;
        /// `MBFREE_MODE`.
        MBFREE_MODE: u32 = 0x3800;

        /// `HOSTCC_MODE`.
        HOSTCC_MODE: u32 = 0x3c00;
        /// `HOSTCC_RXCOL_TICKS`.
        HOSTCC_RXCOL_TICKS: u32 = 0x3c08;
        /// `HOSTCC_TXCOL_TICKS`.
        HOSTCC_TXCOL_TICKS: u32 = 0x3c0c;
        /// `HOSTCC_RXMAX_FRAMES`.
        HOSTCC_RXMAX_FRAMES: u32 = 0x3c10;
        /// `HOSTCC_TXMAX_FRAMES`.
        HOSTCC_TXMAX_FRAMES: u32 = 0x3c14;
        /// `HOSTCC_RXCOAL_TICK_INT`.
        HOSTCC_RXCOAL_TICK_INT: u32 = 0x3c18;
        /// `HOSTCC_TXCOAL_TICK_INT`.
        HOSTCC_TXCOAL_TICK_INT: u32 = 0x3c1c;
        /// `HOSTCC_RXCOAL_MAXF_INT`.
        HOSTCC_RXCOAL_MAXF_INT: u32 = 0x3c20;
        /// `HOSTCC_TXCOAL_MAXF_INT`.
        HOSTCC_TXCOAL_MAXF_INT: u32 = 0x3c24;
        /// `HOSTCC_STAT_COAL_TICKS`.
        HOSTCC_STAT_COAL_TICKS: u32 = 0x3c28;
        /// `HOSTCC_STATS_BLK_HOST_ADDR + TG3_64BIT_REG_HIGH` (parts before
        /// the 5705 DMA their statistics block here).
        HOSTCC_STATS_BLK_HOST_ADDR_HIGH: u32 = 0x3c30;
        /// `HOSTCC_STATS_BLK_HOST_ADDR + TG3_64BIT_REG_LOW`.
        HOSTCC_STATS_BLK_HOST_ADDR_LOW: u32 = 0x3c34;
        /// `HOSTCC_STATUS_BLK_HOST_ADDR + TG3_64BIT_REG_HIGH`.
        HOSTCC_STATUS_BLK_HOST_ADDR_HIGH: u32 = 0x3c38;
        /// `HOSTCC_STATUS_BLK_HOST_ADDR + TG3_64BIT_REG_LOW`.
        HOSTCC_STATUS_BLK_HOST_ADDR_LOW: u32 = 0x3c3c;
        /// `HOSTCC_STATS_BLK_NIC_ADDR`.
        HOSTCC_STATS_BLK_NIC_ADDR: u32 = 0x3c40;
        /// `HOSTCC_STATUS_BLK_NIC_ADDR`.
        HOSTCC_STATUS_BLK_NIC_ADDR: u32 = 0x3c44;
        /// `HOSTCC_FLOW_ATTN`.
        HOSTCC_FLOW_ATTN: u32 = 0x3c48;
        /// `HOSTCC_RXCOL_TICKS_VEC1` .. (stride `0x18`, per extra vector).
        HOSTCC_RXCOL_TICKS_VEC1: u32 = 0x3d80, array(4, 0x18);
        /// `HOSTCC_TXCOL_TICKS_VEC1` ..
        HOSTCC_TXCOL_TICKS_VEC1: u32 = 0x3d84, array(4, 0x18);
        /// `HOSTCC_RXMAX_FRAMES_VEC1` ..
        HOSTCC_RXMAX_FRAMES_VEC1: u32 = 0x3d88, array(4, 0x18);
        /// `HOSTCC_TXMAX_FRAMES_VEC1` ..
        HOSTCC_TXMAX_FRAMES_VEC1: u32 = 0x3d8c, array(4, 0x18);
        /// `HOSTCC_RXCOAL_MAXF_INT_VEC1` ..
        HOSTCC_RXCOAL_MAXF_INT_VEC1: u32 = 0x3d90, array(4, 0x18);
        /// `HOSTCC_TXCOAL_MAXF_INT_VEC1` ..
        HOSTCC_TXCOAL_MAXF_INT_VEC1: u32 = 0x3d94, array(4, 0x18);

        /// `MEMARB_MODE`.
        MEMARB_MODE: u32 = 0x4000;
        /// `BUFMGR_MODE`.
        BUFMGR_MODE: u32 = 0x4400;
        /// `BUFMGR_MB_POOL_ADDR`.
        BUFMGR_MB_POOL_ADDR: u32 = 0x4408;
        /// `BUFMGR_MB_POOL_SIZE`.
        BUFMGR_MB_POOL_SIZE: u32 = 0x440c;
        /// `BUFMGR_MB_RDMA_LOW_WATER`.
        BUFMGR_MB_RDMA_LOW_WATER: u32 = 0x4410;
        /// `BUFMGR_MB_MACRX_LOW_WATER`.
        BUFMGR_MB_MACRX_LOW_WATER: u32 = 0x4414;
        /// `BUFMGR_MB_HIGH_WATER`.
        BUFMGR_MB_HIGH_WATER: u32 = 0x4418;
        /// `BUFMGR_DMA_DESC_POOL_ADDR`.
        BUFMGR_DMA_DESC_POOL_ADDR: u32 = 0x442c;
        /// `BUFMGR_DMA_DESC_POOL_SIZE`.
        BUFMGR_DMA_DESC_POOL_SIZE: u32 = 0x4430;
        /// `BUFMGR_DMA_LOW_WATER`.
        BUFMGR_DMA_LOW_WATER: u32 = 0x4434;
        /// `BUFMGR_DMA_HIGH_WATER`.
        BUFMGR_DMA_HIGH_WATER: u32 = 0x4438;
        /// `RDMAC_MODE`.
        RDMAC_MODE: u32 = 0x4800;
        /// `RDMAC_STATUS`.
        RDMAC_STATUS: u32 = 0x4804;
        /// `TG3_RDMA_RSRVCTRL_REG2` (5762).
        TG3_RDMA_RSRVCTRL_REG2: u32 = 0x4890;
        /// `TG3_LSO_RD_DMA_CRPTEN_CTRL2` (5762).
        TG3_LSO_RD_DMA_CRPTEN_CTRL2: u32 = 0x48a0;
        /// `TG3_RDMA_RSRVCTRL_REG`.
        TG3_RDMA_RSRVCTRL_REG: u32 = 0x4900;
        /// `TG3_LSO_RD_DMA_CRPTEN_CTRL`.
        TG3_LSO_RD_DMA_CRPTEN_CTRL: u32 = 0x4910;
        /// `TG3_RDMA_LENGTH` + 4 * channel (`TG3_NUM_RDMA_CHANNELS`).
        TG3_RDMA_LENGTH: u32 = 0x4be0, array(4, 4);
        /// `WDMAC_MODE`.
        WDMAC_MODE: u32 = 0x4c00;
        /// `WDMAC_STATUS`.
        WDMAC_STATUS: u32 = 0x4c04;

        /// `RX_CPU_MODE` (`RX_CPU_BASE + CPU_MODE`).
        RX_CPU_MODE: u32 = 0x5000;
        /// `RX_CPU_STATE` (`RX_CPU_BASE + CPU_STATE`).
        RX_CPU_STATE: u32 = 0x5004;
        /// `RX_CPU_PC` (`RX_CPU_BASE + CPU_PC`).
        RX_CPU_PC: u32 = 0x501c;
        /// `RX_CPU_HWBKPT` (`RX_CPU_BASE + CPU_HW_BP`).
        RX_CPU_HWBKPT: u32 = 0x5034;
        /// `VCPU_STATUS` (5906).
        VCPU_STATUS: u32 = 0x5100;
        /// `TX_CPU_MODE` (`TX_CPU_BASE + CPU_MODE`; parts before the 5705).
        TX_CPU_MODE: u32 = 0x5400;
        /// `TX_CPU_STATE`.
        TX_CPU_STATE: u32 = 0x5404;
        /// `TX_CPU_PC`.
        TX_CPU_PC: u32 = 0x541c;
        /// `GRCMBOX_BASE + MAILBOX_INTERRUPT_0 + TG3_64BIT_REG_LOW`: the
        /// 5906's interrupt mailbox (`tg3_write32_mbox_5906()`).
        GRCMBOX_INTERRUPT_0: u32 = 0x5804, unordered;
        /// `GRCMBOX_BASE + TG3_RX_STD_PROD_IDX_REG` (5906).
        GRCMBOX_RX_STD_PROD_IDX: u32 = 0x586c;
        /// `GRCMBOX_BASE + TG3_RX_JMB_PROD_IDX_REG` (5906).
        GRCMBOX_RX_JMB_PROD_IDX: u32 = 0x5874;
        /// `GRCMBOX_BASE + MAILBOX_RCVRET_CON_IDX_0 + TG3_64BIT_REG_LOW` (5906).
        GRCMBOX_RCVRET_CON_IDX_0: u32 = 0x5884;
        /// `GRCMBOX_BASE + MAILBOX_SNDHOST_PROD_IDX_0 + TG3_64BIT_REG_LOW` (5906).
        GRCMBOX_SNDHOST_PROD_IDX_0: u32 = 0x5904;
        /// `FTQ_RESET`.
        FTQ_RESET: u32 = 0x5c00;
        /// `MSGINT_MODE`.
        MSGINT_MODE: u32 = 0x6000;
        /// `MSGINT_STATUS`.
        MSGINT_STATUS: u32 = 0x6004;
        /// `DMAC_MODE`.
        DMAC_MODE: u32 = 0x6400;

        /// `GRC_MODE`.
        GRC_MODE: u32 = 0x6800;
        /// `GRC_MISC_CFG`: the core clock reset, timer prescaler, board id.
        GRC_MISC_CFG: u32 = 0x6804;
        /// `GRC_LOCAL_CTRL`: GPIOs, interrupt on attention, auto SEEPROM.
        GRC_LOCAL_CTRL: u32 = 0x6808;
        /// `GRC_RX_CPU_EVENT`: the driver-to-bootcode event bit.
        GRC_RX_CPU_EVENT: u32 = 0x6810;
        /// `GRC_EEPROM_ADDR`.
        GRC_EEPROM_ADDR: u32 = 0x6838;
        /// `GRC_EEPROM_DATA`.
        GRC_EEPROM_DATA: u32 = 0x683c;
        /// `GRC_VCPU_EXT_CTRL` (5906: the VCPU halt).
        GRC_VCPU_EXT_CTRL: u32 = 0x6890;
        /// `GRC_FASTBOOT_PC` (5752, 5755+).
        GRC_FASTBOOT_PC: u32 = 0x6894;

        /// `NVRAM_CMD`.
        NVRAM_CMD: NvramCmd = 0x7000;
        /// `NVRAM_STAT`.
        NVRAM_STAT: u32 = 0x7004;
        /// `NVRAM_ADDR`.
        NVRAM_ADDR: u32 = 0x700c;
        /// `NVRAM_RDDATA`.
        NVRAM_RDDATA: u32 = 0x7010;
        /// `NVRAM_CFG1`: the flash interface and the strapped vendor.
        NVRAM_CFG1: u32 = 0x7014;
        /// `NVRAM_SWARB`: the software arbitration between driver and bootcode.
        NVRAM_SWARB: u32 = 0x7020;
        /// `NVRAM_ACCESS`.
        NVRAM_ACCESS: u32 = 0x7024;
        /// `NVRAM_AUTOSENSE_STATUS` (5762).
        NVRAM_AUTOSENSE_STATUS: u32 = 0x7038;
        /// `OTP_MODE`.
        OTP_MODE: u32 = 0x7500;
        /// `OTP_CTRL`.
        OTP_CTRL: u32 = 0x7504;
        /// `OTP_STATUS`.
        OTP_STATUS: u32 = 0x7508;
        /// `OTP_ADDRESS`.
        OTP_ADDRESS: u32 = 0x750c;
        /// `OTP_READ_DATA`.
        OTP_READ_DATA: u32 = 0x7514;
        /// `PCIE_TRANSACTION_CFG`.
        PCIE_TRANSACTION_CFG: u32 = 0x7c04;
        /// `TG3_PCIE_TLDLPL_PORT`: the PCIe TL/DL/PL port registers, selected
        /// by `GRC_MODE_PCIE_PORT_MASK`.
        TG3_PCIE_TLDLPL_PORT: u32 = 0x7c00, region;
        /// `PCIE_PWR_MGMT_THRESH`.
        PCIE_PWR_MGMT_THRESH: u32 = 0x7d28;
        /// `TG3_PCIE_LNKCTL`.
        TG3_PCIE_LNKCTL: u32 = 0x7d54;
        /// `TG3_PCIE_PHY_TSTCTL`.
        TG3_PCIE_PHY_TSTCTL: u32 = 0x7e2c;
        /// `TG3_PCIE_EIDLE_DELAY`.
        TG3_PCIE_EIDLE_DELAY: u32 = 0x7e70;
        /// `NIC_SRAM_WIN_BASE`: the 32 KiB window into NIC SRAM.
        NIC_SRAM_WIN_BASE: u32 = 0x8000, region;
    }
}

hw::regs! {
    /// BAR2 of a Tigon3 with an APE (`tp->aperegs`): the lock registers,
    /// the event doorbell and the shared memory the management firmware
    /// reads, by Linux name.
    pub map TG3_APE {
        /// `TG3_APE_GPIO_MSG` (5717/5719: the per-function driver presence).
        TG3_APE_GPIO_MSG: u32 = 0x8;
        /// `TG3_APE_EVENT`: write `APE_EVENT_1` to ring the APE.
        TG3_APE_EVENT: u32 = 0xc;
        /// `TG3_APE_LOCK_REQ` + 4 * lock (5761).
        TG3_APE_LOCK_REQ: u32 = 0x2c, array(8, 4);
        /// `TG3_APE_LOCK_GRANT` + 4 * lock (5761).
        TG3_APE_LOCK_GRANT: u32 = 0x4c, array(8, 4);
        /// `TG3_APE_SEG_SIG`.
        TG3_APE_SEG_SIG: u32 = 0x4000;
        /// `TG3_APE_FW_STATUS`.
        TG3_APE_FW_STATUS: u32 = 0x400c;
        /// `TG3_APE_FW_FEATURES`.
        TG3_APE_FW_FEATURES: u32 = 0x4010;
        /// `TG3_APE_FW_VERSION`.
        TG3_APE_FW_VERSION: u32 = 0x4018;
        /// `TG3_APE_HOST_SEG_SIG`.
        TG3_APE_HOST_SEG_SIG: u32 = 0x4200;
        /// `TG3_APE_HOST_SEG_LEN`.
        TG3_APE_HOST_SEG_LEN: u32 = 0x4204;
        /// `TG3_APE_HOST_INIT_COUNT`.
        TG3_APE_HOST_INIT_COUNT: u32 = 0x4208;
        /// `TG3_APE_HOST_DRIVER_ID`.
        TG3_APE_HOST_DRIVER_ID: u32 = 0x420c;
        /// `TG3_APE_HOST_BEHAVIOR`.
        TG3_APE_HOST_BEHAVIOR: u32 = 0x4210;
        /// `TG3_APE_HOST_HEARTBEAT_INT_MS`.
        TG3_APE_HOST_HEARTBEAT_INT_MS: u32 = 0x4214;
        /// `TG3_APE_HOST_HEARTBEAT_COUNT`.
        TG3_APE_HOST_HEARTBEAT_COUNT: u32 = 0x4218;
        /// `TG3_APE_HOST_DRVR_STATE`.
        TG3_APE_HOST_DRVR_STATE: u32 = 0x421c;
        /// `TG3_APE_HOST_WOL_SPEED`.
        TG3_APE_HOST_WOL_SPEED: u32 = 0x4224;
        /// `TG3_APE_EVENT_STATUS`.
        TG3_APE_EVENT_STATUS: u32 = 0x4300;
        /// `TG3_APE_PER_LOCK_REQ` + 4 * lock (5717 and later).
        TG3_APE_PER_LOCK_REQ: u32 = 0x8400, array(8, 4);
        /// `TG3_APE_PER_LOCK_GRANT` + 4 * lock.
        TG3_APE_PER_LOCK_GRANT: u32 = 0x8420, array(8, 4);
    }
}

bitfield! {
    /// `MAC_MI_COM`: one clause-22 MDIO frame.
    pub struct MiCom(u32) {
        /// `MI_COM_DATA_MASK`.
        DATA: [0..16],
        /// `MI_COM_REG_ADDR_MASK`.
        REG_ADDR: [16..21],
        /// `MI_COM_PHY_ADDR_MASK`.
        PHY_ADDR: [21..26],
        /// `MI_COM_CMD_MASK`: `MI_COM_CMD_WRITE` (1) or `MI_COM_CMD_READ` (2).
        CMD: [26..28],
        /// `MI_COM_READ_FAILED`.
        READ_FAILED: [28],
        /// `MI_COM_START` / `MI_COM_BUSY`.
        BUSY: [29],
    }
}

bitfield! {
    /// `NVRAM_CMD`.
    pub struct NvramCmd(u32) {
        /// `NVRAM_CMD_RESET`.
        RESET: [0],
        /// `NVRAM_CMD_DONE`.
        DONE: [3],
        /// `NVRAM_CMD_GO`.
        GO: [4],
        /// `NVRAM_CMD_WR`.
        WR: [5],
        /// `NVRAM_CMD_ERASE`.
        ERASE: [6],
        /// `NVRAM_CMD_FIRST`.
        FIRST: [7],
        /// `NVRAM_CMD_LAST`.
        LAST: [8],
        /// `NVRAM_CMD_WREN`.
        WREN: [16],
        /// `NVRAM_CMD_WRDI`.
        WRDI: [17],
    }
}

/// `MI_COM_CMD_WRITE` in [`MiCom::CMD`].
pub const MI_COM_CMD_WRITE: u32 = 1;
/// `MI_COM_CMD_READ` in [`MiCom::CMD`].
pub const MI_COM_CMD_READ: u32 = 2;

/// `TG3_BDINFO_*`: a ring control block (in a register block or NIC SRAM).
pub mod bdinfo {
    /// `TG3_BDINFO_HOST_ADDR` (64-bit, high dword first).
    pub const HOST_ADDR: u32 = 0x0;
    /// `TG3_BDINFO_MAXLEN_FLAGS`.
    pub const MAXLEN_FLAGS: u32 = 0x8;
    /// `TG3_BDINFO_NIC_ADDR`.
    pub const NIC_ADDR: u32 = 0xc;
    /// `TG3_BDINFO_SIZE`.
    pub const SIZE: u32 = 0x10;
    /// `BDINFO_FLAGS_USE_EXT_RECV`.
    pub const FLAGS_USE_EXT_RECV: u32 = 0x1;
    /// `BDINFO_FLAGS_DISABLED`.
    pub const FLAGS_DISABLED: u32 = 0x2;
    /// `BDINFO_FLAGS_MAXLEN_SHIFT`.
    pub const FLAGS_MAXLEN_SHIFT: u32 = 16;
}

/// `TG3PCI_MISC_HOST_CTRL` bits.
pub mod misc_host_ctrl {
    /// `MISC_HOST_CTRL_CLEAR_INT`.
    pub const CLEAR_INT: u32 = 0x0000_0001;
    /// `MISC_HOST_CTRL_MASK_PCI_INT`.
    pub const MASK_PCI_INT: u32 = 0x0000_0002;
    /// `MISC_HOST_CTRL_BYTE_SWAP`.
    pub const BYTE_SWAP: u32 = 0x0000_0004;
    /// `MISC_HOST_CTRL_WORD_SWAP`.
    pub const WORD_SWAP: u32 = 0x0000_0008;
    /// `MISC_HOST_CTRL_PCISTATE_RW`.
    pub const PCISTATE_RW: u32 = 0x0000_0010;
    /// `MISC_HOST_CTRL_CLKREG_RW`.
    pub const CLKREG_RW: u32 = 0x0000_0020;
    /// `MISC_HOST_CTRL_REGWORD_SWAP`.
    pub const REGWORD_SWAP: u32 = 0x0000_0040;
    /// `MISC_HOST_CTRL_INDIR_ACCESS`.
    pub const INDIR_ACCESS: u32 = 0x0000_0080;
    /// `MISC_HOST_CTRL_IRQ_MASK_MODE`.
    pub const IRQ_MASK_MODE: u32 = 0x0000_0100;
    /// `MISC_HOST_CTRL_TAGGED_STATUS`.
    pub const TAGGED_STATUS: u32 = 0x0000_0200;
    /// `MISC_HOST_CTRL_CHIPREV`.
    pub const CHIPREV: u32 = 0xffff_0000;
    /// `MISC_HOST_CTRL_CHIPREV_SHIFT`.
    pub const CHIPREV_SHIFT: u32 = 16;
}

/// `TG3PCI_DMA_RW_CTRL` bits.
pub mod dma_rwctrl {
    /// `DMA_RWCTRL_DIS_CACHE_ALIGNMENT`.
    pub const DIS_CACHE_ALIGNMENT: u32 = 0x0000_0001;
    /// `DMA_RWCTRL_TAGGED_STAT_WA`.
    pub const TAGGED_STAT_WA: u32 = 0x0000_0080;
    /// `DMA_RWCTRL_CRDRDR_RDMA_MRRS_MSK`.
    pub const CRDRDR_RDMA_MRRS_MSK: u32 = 0x0000_0380;
    /// `DMA_RWCTRL_PCI_READ_CMD_SHIFT`.
    pub const PCI_READ_CMD_SHIFT: u32 = 24;
    /// `DMA_RWCTRL_PCI_WRITE_CMD_SHIFT`.
    pub const PCI_WRITE_CMD_SHIFT: u32 = 28;
}

/// `TG3PCI_PCISTATE` bits.
pub mod pcistate {
    /// `PCISTATE_FORCE_RESET`.
    pub const FORCE_RESET: u32 = 0x0000_0001;
    /// `PCISTATE_INT_NOT_ACTIVE`: the line is not asserted by this function.
    pub const INT_NOT_ACTIVE: u32 = 0x0000_0002;
    /// `PCISTATE_CONV_PCI_MODE`.
    pub const CONV_PCI_MODE: u32 = 0x0000_0004;
    /// `PCISTATE_BUS_SPEED_HIGH`.
    pub const BUS_SPEED_HIGH: u32 = 0x0000_0008;
    /// `PCISTATE_BUS_32BIT`.
    pub const BUS_32BIT: u32 = 0x0000_0010;
    /// `PCISTATE_ROM_ENABLE`.
    pub const ROM_ENABLE: u32 = 0x0000_0020;
    /// `PCISTATE_ROM_RETRY_ENABLE`.
    pub const ROM_RETRY_ENABLE: u32 = 0x0000_0040;
    /// `PCISTATE_RETRY_SAME_DMA`.
    pub const RETRY_SAME_DMA: u32 = 0x0000_2000;
    /// `PCISTATE_ALLOW_APE_CTLSPC_WR`.
    pub const ALLOW_APE_CTLSPC_WR: u32 = 0x0001_0000;
    /// `PCISTATE_ALLOW_APE_SHMEM_WR`.
    pub const ALLOW_APE_SHMEM_WR: u32 = 0x0002_0000;
    /// `PCISTATE_ALLOW_APE_PSPACE_WR`.
    pub const ALLOW_APE_PSPACE_WR: u32 = 0x0004_0000;
    /// The three `ALLOW_APE_*` bits.
    pub const ALLOW_APE: u32 = ALLOW_APE_CTLSPC_WR | ALLOW_APE_SHMEM_WR | ALLOW_APE_PSPACE_WR;
}

/// `TG3PCI_CLOCK_CTRL` bits.
pub mod clock_ctrl {
    /// `CLOCK_CTRL_ALTCLK`.
    pub const ALTCLK: u32 = 0x0000_1000;
    /// `CLOCK_CTRL_44MHZ_CORE`.
    pub const CORE_44MHZ: u32 = 0x0004_0000;
    /// `CLOCK_CTRL_625_CORE`.
    pub const CORE_625: u32 = 0x0010_0000;
    /// `CLOCK_CTRL_FORCE_CLKRUN`.
    pub const FORCE_CLKRUN: u32 = 0x0020_0000;
    /// `CLOCK_CTRL_CLKRUN_OENABLE`.
    pub const CLKRUN_OENABLE: u32 = 0x0040_0000;
    /// `CLOCK_CTRL_DELAY_PCI_GRANT`.
    pub const DELAY_PCI_GRANT: u32 = 0x8000_0000;
}

/// `MAC_MODE` bits.
pub mod mac_mode {
    /// `MAC_MODE_RESET`.
    pub const RESET: u32 = 0x0000_0001;
    /// `MAC_MODE_HALF_DUPLEX`.
    pub const HALF_DUPLEX: u32 = 0x0000_0002;
    /// `MAC_MODE_PORT_MODE_MASK`.
    pub const PORT_MODE_MASK: u32 = 0x0000_000c;
    /// `MAC_MODE_PORT_MODE_TBI`.
    pub const PORT_MODE_TBI: u32 = 0x0000_000c;
    /// `MAC_MODE_PORT_MODE_GMII`.
    pub const PORT_MODE_GMII: u32 = 0x0000_0008;
    /// `MAC_MODE_PORT_MODE_MII`.
    pub const PORT_MODE_MII: u32 = 0x0000_0004;
    /// `MAC_MODE_PORT_INT_LPBACK`.
    pub const PORT_INT_LPBACK: u32 = 0x0000_0010;
    /// `MAC_MODE_LINK_POLARITY`.
    pub const LINK_POLARITY: u32 = 0x0000_0400;
    /// `MAC_MODE_SEND_CONFIGS`: send 1000BASE-X configuration words (TBI).
    pub const SEND_CONFIGS: u32 = 0x0002_0000;
    /// `MAC_MODE_RXSTAT_ENABLE`.
    pub const RXSTAT_ENABLE: u32 = 0x0000_0800;
    /// `MAC_MODE_RXSTAT_CLEAR`.
    pub const RXSTAT_CLEAR: u32 = 0x0000_1000;
    /// `MAC_MODE_TXSTAT_ENABLE`.
    pub const TXSTAT_ENABLE: u32 = 0x0000_4000;
    /// `MAC_MODE_TXSTAT_CLEAR`.
    pub const TXSTAT_CLEAR: u32 = 0x0000_8000;
    /// `MAC_MODE_TDE_ENABLE`.
    pub const TDE_ENABLE: u32 = 0x0020_0000;
    /// `MAC_MODE_RDE_ENABLE`.
    pub const RDE_ENABLE: u32 = 0x0040_0000;
    /// `MAC_MODE_FHDE_ENABLE`.
    pub const FHDE_ENABLE: u32 = 0x0080_0000;
    /// `MAC_MODE_APE_RX_EN`.
    pub const APE_RX_EN: u32 = 0x0800_0000;
    /// `MAC_MODE_APE_TX_EN`.
    pub const APE_TX_EN: u32 = 0x1000_0000;
}

/// `MAC_STATUS` bits.
pub mod mac_status {
    /// `MAC_STATUS_PCS_SYNCED`.
    pub const PCS_SYNCED: u32 = 0x0000_0001;
    /// `MAC_STATUS_SIGNAL_DET`.
    pub const SIGNAL_DET: u32 = 0x0000_0002;
    /// `MAC_STATUS_RCVD_CFG`: configuration words are being received.
    pub const RCVD_CFG: u32 = 0x0000_0004;
    /// `MAC_STATUS_CFG_CHANGED`.
    pub const CFG_CHANGED: u32 = 0x0000_0008;
    /// `MAC_STATUS_SYNC_CHANGED`.
    pub const SYNC_CHANGED: u32 = 0x0000_0010;
    /// `MAC_STATUS_LNKSTATE_CHANGED`.
    pub const LNKSTATE_CHANGED: u32 = 0x0000_1000;
    /// `MAC_STATUS_MI_COMPLETION`.
    pub const MI_COMPLETION: u32 = 0x0040_0000;
    /// `MAC_STATUS_MI_INTERRUPT`.
    pub const MI_INTERRUPT: u32 = 0x0080_0000;
}

/// `MAC_EVENT` bits.
pub mod mac_event {
    /// `MAC_EVENT_LNKSTATE_CHANGED`.
    pub const LNKSTATE_CHANGED: u32 = 0x0000_1000;
}

/// `MAC_LED_CTRL` values (`led_ctrl`).
pub mod led_ctrl {
    /// `LED_CTRL_LNKLED_OVERRIDE`.
    pub const LNKLED_OVERRIDE: u32 = 0x0000_0001;
    /// `LED_CTRL_1000MBPS_ON`.
    pub const MBPS_1000_ON: u32 = 0x0000_0002;
    /// `LED_CTRL_TRAFFIC_OVERRIDE`.
    pub const TRAFFIC_OVERRIDE: u32 = 0x0000_0010;
    /// `LED_CTRL_MODE_MAC`.
    pub const MODE_MAC: u32 = 0x0000_0000;
    /// `LED_CTRL_MODE_PHY_1`.
    pub const MODE_PHY_1: u32 = 0x0000_0800;
    /// `LED_CTRL_MODE_PHY_2`.
    pub const MODE_PHY_2: u32 = 0x0000_1000;
    /// `LED_CTRL_MODE_SHASTA_MAC`.
    pub const MODE_SHASTA_MAC: u32 = 0x0000_2000;
    /// `LED_CTRL_MODE_SHARED`.
    pub const MODE_SHARED: u32 = 0x0000_4000;
    /// `LED_CTRL_MODE_COMBO`.
    pub const MODE_COMBO: u32 = 0x0000_8000;
    /// `LED_CTRL_BLINK_RATE_MASK`.
    pub const BLINK_RATE_MASK: u32 = 0x7ff8_0000;
    /// `LED_CTRL_BLINK_RATE_OVERRIDE`.
    pub const BLINK_RATE_OVERRIDE: u32 = 0x8000_0000;
}

/// `MAC_MI_STAT` / `MAC_MI_MODE` bits.
pub mod mi {
    /// `MAC_MI_STAT_LNKSTAT_ATTN_ENAB`.
    pub const STAT_LNKSTAT_ATTN_ENAB: u32 = 0x0000_0001;
    /// `MAC_MI_STAT_10MBPS_MODE` (5785: the external PHY runs at 10 Mb/s).
    pub const STAT_10MBPS_MODE: u32 = 0x0000_0002;
    /// `MAC_MI_MODE_AUTO_POLL`.
    pub const MODE_AUTO_POLL: u32 = 0x0000_0010;
    /// `MAC_MI_MODE_500KHZ_CONST`.
    pub const MODE_500KHZ_CONST: u32 = 0x0000_8000;
    /// `MAC_MI_MODE_BASE`.
    pub const MODE_BASE: u32 = 0x000c_0000;
}

/// `MAC_TX_MODE` bits.
pub mod tx_mode {
    /// `TX_MODE_RESET`.
    pub const RESET: u32 = 0x0000_0001;
    /// `TX_MODE_ENABLE`.
    pub const ENABLE: u32 = 0x0000_0002;
    /// `TX_MODE_FLOW_CTRL_ENABLE`.
    pub const FLOW_CTRL_ENABLE: u32 = 0x0000_0010;
    /// `TX_MODE_MBUF_LOCKUP_FIX`.
    pub const MBUF_LOCKUP_FIX: u32 = 0x0000_0100;
    /// `TX_MODE_JMB_FRM_LEN`.
    pub const JMB_FRM_LEN: u32 = 0x0040_0000;
    /// `TX_MODE_CNT_DN_MODE`.
    pub const CNT_DN_MODE: u32 = 0x0080_0000;
}

/// `MAC_TX_LENGTHS` fields.
pub mod tx_lengths {
    /// `TX_LENGTHS_SLOT_TIME_SHIFT`.
    pub const SLOT_TIME_SHIFT: u32 = 0;
    /// `TX_LENGTHS_IPG_SHIFT`.
    pub const IPG_SHIFT: u32 = 8;
    /// `TX_LENGTHS_IPG_CRS_SHIFT`.
    pub const IPG_CRS_SHIFT: u32 = 12;
    /// `TX_LENGTHS_JMB_FRM_LEN_MSK`.
    pub const JMB_FRM_LEN_MSK: u32 = 0x00ff_0000;
    /// `TX_LENGTHS_CNT_DWN_VAL_MSK`.
    pub const CNT_DWN_VAL_MSK: u32 = 0xff00_0000;
}

/// `MAC_RX_MODE` bits.
pub mod rx_mode {
    /// `RX_MODE_RESET`.
    pub const RESET: u32 = 0x0000_0001;
    /// `RX_MODE_ENABLE`.
    pub const ENABLE: u32 = 0x0000_0002;
    /// `RX_MODE_FLOW_CTRL_ENABLE`.
    pub const FLOW_CTRL_ENABLE: u32 = 0x0000_0004;
    /// `RX_MODE_PROMISC`.
    pub const PROMISC: u32 = 0x0000_0100;
    /// `RX_MODE_KEEP_VLAN_TAG`.
    pub const KEEP_VLAN_TAG: u32 = 0x0000_0400;
    /// `RX_MODE_IPV6_CSUM_ENABLE`.
    pub const IPV6_CSUM_ENABLE: u32 = 0x0100_0000;
    /// `RX_MODE_IPV4_FRAG_FIX`.
    pub const IPV4_FRAG_FIX: u32 = 0x0200_0000;
}

/// `*_MODE` enable bits shared by the blocks `tg3_stop_block()` stops.
pub mod mode {
    /// `*_MODE_RESET`.
    pub const RESET: u32 = 0x1;
    /// `*_MODE_ENABLE`.
    pub const ENABLE: u32 = 0x2;
    /// `*_MODE_ATTN_ENABLE`.
    pub const ATTN_ENABLE: u32 = 0x4;
    /// `SNDBDI_MODE_MULTI_TXQ_EN`.
    pub const SNDBDI_MULTI_TXQ_EN: u32 = 0x20;
    /// `RCVDBDI_MODE_INV_RING_SZ`.
    pub const RCVDBDI_INV_RING_SZ: u32 = 0x10;
    /// `RCVDBDI_MODE_LRG_RING_SZ`.
    pub const RCVDBDI_LRG_RING_SZ: u32 = 0x0001_0000;
    /// `SNDDATAC_MODE_CDELAY`.
    pub const SNDDATAC_CDELAY: u32 = 0x10;
    /// `BUFMGR_MODE_MBLOW_ATTN_ENAB`.
    pub const BUFMGR_MBLOW_ATTN_ENAB: u32 = 0x10;
    /// `BUFMGR_MODE_NO_TX_UNDERRUN`.
    pub const BUFMGR_NO_TX_UNDERRUN: u32 = 0x8000_0000;
}

/// `HOSTCC_MODE` bits.
pub mod hostcc {
    /// `HOSTCC_MODE_ENABLE`.
    pub const ENABLE: u32 = 0x0000_0002;
    /// `HOSTCC_MODE_ATTN`.
    pub const ATTN: u32 = 0x0000_0004;
    /// `HOSTCC_MODE_NOW`.
    pub const NOW: u32 = 0x0000_0008;
    /// `HOSTCC_MODE_32BYTE`.
    pub const BYTE32: u32 = 0x0000_0100;
    /// `HOSTCC_MODE_CLRTICK_RXBD`.
    pub const CLRTICK_RXBD: u32 = 0x0000_0200;
    /// `HOSTCC_MODE_CLRTICK_TXBD`.
    pub const CLRTICK_TXBD: u32 = 0x0000_0400;
    /// `HOSTCC_FLOW_ATTN_MBUF_LWM`.
    pub const FLOW_ATTN_MBUF_LWM: u32 = 0x0000_0040;
}

/// `RDMAC_MODE` bits.
pub mod rdmac {
    /// The error-attention enables every mode word carries
    /// (`TGTABORT`..`LNGREAD`).
    pub const ENABLES: u32 = 0x0000_03fc;
    /// `RDMAC_MODE_BD_SBD_CRPT_ENAB`.
    pub const BD_SBD_CRPT_ENAB: u32 = 0x0000_0800;
    /// `RDMAC_MODE_MBUF_RBD_CRPT_ENAB`.
    pub const MBUF_RBD_CRPT_ENAB: u32 = 0x0000_1000;
    /// `RDMAC_MODE_MBUF_SBD_CRPT_ENAB`.
    pub const MBUF_SBD_CRPT_ENAB: u32 = 0x0000_2000;
    /// `RDMAC_MODE_FIFO_SIZE_128`.
    pub const FIFO_SIZE_128: u32 = 0x0002_0000;
    /// `RDMAC_MODE_FIFO_LONG_BURST`.
    pub const FIFO_LONG_BURST: u32 = 0x0003_0000;
    /// `RDMAC_MODE_JMB_2K_MMRR`.
    pub const JMB_2K_MMRR: u32 = 0x0080_0000;
    /// `RDMAC_MODE_MULT_DMA_RD_DIS`.
    pub const MULT_DMA_RD_DIS: u32 = 0x0100_0000;
    /// `RDMAC_MODE_IPV4_LSO_EN`.
    pub const IPV4_LSO_EN: u32 = 0x0800_0000;
    /// `RDMAC_MODE_IPV6_LSO_EN`.
    pub const IPV6_LSO_EN: u32 = 0x1000_0000;
    /// `RDMAC_MODE_H2BNC_VLAN_DET`.
    pub const H2BNC_VLAN_DET: u32 = 0x2000_0000;
}

/// `WDMAC_MODE` bits.
pub mod wdmac {
    /// The error-attention enables (`TGTABORT`..`LNGREAD`).
    pub const ENABLES: u32 = 0x0000_03fc;
    /// `WDMAC_MODE_RX_ACCEL`.
    pub const RX_ACCEL: u32 = 0x0000_0400;
    /// `WDMAC_MODE_STATUS_TAG_FIX`.
    pub const STATUS_TAG_FIX: u32 = 0x2000_0000;
    /// `WDMAC_MODE_BURST_ALL_DATA`.
    pub const BURST_ALL_DATA: u32 = 0xc000_0000;
}

/// `TG3_RDMA_RSRVCTRL_*`, `TG3_LSO_RD_DMA_*`.
pub mod rdma_rsrv {
    /// `TG3_RDMA_RSRVCTRL_FIFO_OFLW_FIX`.
    pub const FIFO_OFLW_FIX: u32 = 0x0000_0004;
    /// `TG3_RDMA_RSRVCTRL_FIFO_LWM_1_5K`.
    pub const FIFO_LWM_1_5K: u32 = 0x0000_0c00;
    /// `TG3_RDMA_RSRVCTRL_FIFO_LWM_MASK`.
    pub const FIFO_LWM_MASK: u32 = 0x0000_0ff0;
    /// `TG3_RDMA_RSRVCTRL_FIFO_HWM_1_5K`.
    pub const FIFO_HWM_1_5K: u32 = 0x000c_0000;
    /// `TG3_RDMA_RSRVCTRL_FIFO_HWM_MASK`.
    pub const FIFO_HWM_MASK: u32 = 0x000f_f000;
    /// `TG3_RDMA_RSRVCTRL_TXMRGN_320B`.
    pub const TXMRGN_320B: u32 = 0x2800_0000;
    /// `TG3_RDMA_RSRVCTRL_TXMRGN_MASK`.
    pub const TXMRGN_MASK: u32 = 0xffe0_0000;
    /// `TG3_LSO_RD_DMA_CRPTEN_CTRL_BLEN_BD_4K`.
    pub const BLEN_BD_4K: u32 = 0x0003_0000;
    /// `TG3_LSO_RD_DMA_CRPTEN_CTRL_BLEN_LSO_4K`.
    pub const BLEN_LSO_4K: u32 = 0x000c_0000;
    /// `TG3_LSO_RD_DMA_TX_LENGTH_WA_5719`.
    pub const TX_LENGTH_WA_5719: u32 = 0x0200_0000;
    /// `TG3_LSO_RD_DMA_TX_LENGTH_WA_5720`.
    pub const TX_LENGTH_WA_5720: u32 = 0x0020_0000;
}

/// `MSGINT_MODE` bits.
pub mod msgint {
    /// `MSGINT_MODE_ENABLE`.
    pub const ENABLE: u32 = 0x0000_0002;
    /// `MSGINT_MODE_ONE_SHOT_DISABLE`.
    pub const ONE_SHOT_DISABLE: u32 = 0x0000_0020;
    /// `MSGINT_MODE_MULTIVEC_EN`.
    pub const MULTIVEC_EN: u32 = 0x0000_0080;
    /// `MSGINT_STATUS_MSI_REQ`.
    pub const STATUS_MSI_REQ: u32 = 0x0000_0001;
}

/// `GRC_MODE` bits.
pub mod grc_mode {
    /// `GRC_MODE_BSWAP_NONFRM_DATA`.
    pub const BSWAP_NONFRM_DATA: u32 = 0x0000_0002;
    /// `GRC_MODE_WSWAP_NONFRM_DATA`.
    pub const WSWAP_NONFRM_DATA: u32 = 0x0000_0004;
    /// `GRC_MODE_BSWAP_DATA`.
    pub const BSWAP_DATA: u32 = 0x0000_0010;
    /// `GRC_MODE_WSWAP_DATA`.
    pub const WSWAP_DATA: u32 = 0x0000_0020;
    /// `GRC_MODE_BYTE_SWAP_B2HRX_DATA`.
    pub const BYTE_SWAP_B2HRX_DATA: u32 = 0x0000_0040;
    /// `GRC_MODE_WORD_SWAP_B2HRX_DATA`.
    pub const WORD_SWAP_B2HRX_DATA: u32 = 0x0000_0080;
    /// `GRC_MODE_B2HRX_ENABLE`.
    pub const B2HRX_ENABLE: u32 = 0x0000_8000;
    /// `GRC_MODE_HOST_STACKUP`.
    pub const HOST_STACKUP: u32 = 0x0001_0000;
    /// `GRC_MODE_HOST_SENDBDS`.
    pub const HOST_SENDBDS: u32 = 0x0002_0000;
    /// `GRC_MODE_HTX2B_ENABLE`.
    pub const HTX2B_ENABLE: u32 = 0x0004_0000;
    /// `GRC_MODE_TIME_SYNC_ENABLE`.
    pub const TIME_SYNC_ENABLE: u32 = 0x0008_0000;
    /// `GRC_MODE_NO_TX_PHDR_CSUM`.
    pub const NO_TX_PHDR_CSUM: u32 = 0x0010_0000;
    /// `GRC_MODE_PCIE_PL_SEL`.
    pub const PCIE_PL_SEL: u32 = 0x0040_0000;
    /// `GRC_MODE_NO_RX_PHDR_CSUM`.
    pub const NO_RX_PHDR_CSUM: u32 = 0x0080_0000;
    /// `GRC_MODE_IRQ_ON_MAC_ATTN`.
    pub const IRQ_ON_MAC_ATTN: u32 = 0x0400_0000;
    /// `GRC_MODE_IRQ_ON_FLOW_ATTN`.
    pub const IRQ_ON_FLOW_ATTN: u32 = 0x1000_0000;
    /// `GRC_MODE_4X_NIC_SEND_RINGS`.
    pub const NIC_SEND_RINGS_4X: u32 = 0x2000_0000;
    /// `GRC_MODE_PCIE_DL_SEL`.
    pub const PCIE_DL_SEL: u32 = 0x2000_0000;
    /// `GRC_MODE_PCIE_HI_1K_EN`.
    pub const PCIE_HI_1K_EN: u32 = 0x8000_0000;
    /// `GRC_MODE_PCIE_PORT_MASK`.
    pub const PCIE_PORT_MASK: u32 = PCIE_PL_SEL | PCIE_DL_SEL | PCIE_HI_1K_EN;
}

/// `GRC_MISC_CFG` bits.
pub mod grc_misc_cfg {
    /// `GRC_MISC_CFG_CORECLK_RESET`: reset the core clock (the chip).
    pub const CORECLK_RESET: u32 = 0x0000_0001;
    /// `GRC_MISC_CFG_PRESCALAR_MASK`.
    pub const PRESCALAR_MASK: u32 = 0x0000_00fe;
    /// `GRC_MISC_CFG_PRESCALAR_SHIFT`.
    pub const PRESCALAR_SHIFT: u32 = 1;
    /// `GRC_MISC_CFG_BOARD_ID_MASK`.
    pub const BOARD_ID_MASK: u32 = 0x0001_e000;
    /// `GRC_MISC_CFG_BOARD_ID_5788`.
    pub const BOARD_ID_5788: u32 = 0x0001_0000;
    /// `GRC_MISC_CFG_BOARD_ID_5788M`.
    pub const BOARD_ID_5788M: u32 = 0x0001_8000;
    /// `GRC_MISC_CFG_EPHY_IDDQ` (5906: the integrated PHY powered down).
    pub const EPHY_IDDQ: u32 = 0x0020_0000;
    /// `GRC_MISC_CFG_KEEP_GPHY_POWER`.
    pub const KEEP_GPHY_POWER: u32 = 0x0400_0000;
    /// Bit 29, set with the reset on PCI Express parts other than 5750 A0
    /// (`tg3_chip_reset()`: "Force PCIe 1.0a mode").
    pub const PCIE_RESET_BIT29: u32 = 1 << 29;
}

/// `GRC_LOCAL_CTRL` bits.
pub mod grc_lcl {
    /// `GRC_LCLCTRL_USE_SIG_DETECT` (5714/5780).
    pub const USE_SIG_DETECT: u32 = 0x0000_0010;
    /// `GRC_LCLCTRL_USE_EXT_SIG_DETECT` (5714/5780).
    pub const USE_EXT_SIG_DETECT: u32 = 0x0000_0020;
    /// `GRC_LCLCTRL_CLEARINT`.
    pub const CLEARINT: u32 = 0x0000_0002;
    /// `GRC_LCLCTRL_SETINT`.
    pub const SETINT: u32 = 0x0000_0004;
    /// `GRC_LCLCTRL_INT_ON_ATTN`.
    pub const INT_ON_ATTN: u32 = 0x0000_0008;
    /// `GRC_LCLCTRL_GPIO_UART_SEL`.
    pub const GPIO_UART_SEL: u32 = 0x0000_0010;
    /// `GRC_LCLCTRL_GPIO_OE3`.
    pub const GPIO_OE3: u32 = 0x0000_0040;
    /// `GRC_LCLCTRL_GPIO_OUTPUT3`.
    pub const GPIO_OUTPUT3: u32 = 0x0000_0080;
    /// `GRC_LCLCTRL_GPIO_OE0`.
    pub const GPIO_OE0: u32 = 0x0000_0800;
    /// `GRC_LCLCTRL_GPIO_OE1`.
    pub const GPIO_OE1: u32 = 0x0000_1000;
    /// `GRC_LCLCTRL_GPIO_OE2`.
    pub const GPIO_OE2: u32 = 0x0000_2000;
    /// `GRC_LCLCTRL_GPIO_OUTPUT0`.
    pub const GPIO_OUTPUT0: u32 = 0x0000_4000;
    /// `GRC_LCLCTRL_GPIO_OUTPUT1`.
    pub const GPIO_OUTPUT1: u32 = 0x0000_8000;
    /// `GRC_LCLCTRL_GPIO_OUTPUT2`.
    pub const GPIO_OUTPUT2: u32 = 0x0001_0000;
    /// `GRC_LCLCTRL_AUTO_SEEPROM`.
    pub const AUTO_SEEPROM: u32 = 0x0100_0000;
}

/// `GRC_RX_CPU_EVENT` bits.
pub mod rx_cpu_event {
    /// `GRC_RX_CPU_DRIVER_EVENT`.
    pub const DRIVER_EVENT: u32 = 0x0000_4000;
}

/// `GRC_EEPROM_ADDR` fields.
pub mod eeprom {
    /// `EEPROM_ADDR_READ`.
    pub const ADDR_READ: u32 = 0x8000_0000;
    /// `EEPROM_ADDR_COMPLETE`.
    pub const ADDR_COMPLETE: u32 = 0x4000_0000;
    /// `EEPROM_ADDR_FSM_RESET`.
    pub const ADDR_FSM_RESET: u32 = 0x2000_0000;
    /// `EEPROM_ADDR_DEVID_MASK`.
    pub const ADDR_DEVID_MASK: u32 = 0x1c00_0000;
    /// `EEPROM_ADDR_START`.
    pub const ADDR_START: u32 = 0x0200_0000;
    /// `EEPROM_ADDR_CLKPERD_SHIFT`.
    pub const ADDR_CLKPERD_SHIFT: u32 = 16;
    /// `EEPROM_ADDR_ADDR_MASK`.
    pub const ADDR_ADDR_MASK: u32 = 0x0000_ffff;
    /// `EEPROM_DEFAULT_CLOCK_PERIOD`.
    pub const DEFAULT_CLOCK_PERIOD: u32 = 0x60;
    /// `EEPROM_CHIP_SIZE`.
    pub const CHIP_SIZE: u32 = 64 * 1024;
}

/// `NVRAM_SWARB` / `NVRAM_ACCESS` bits.
pub mod nvram {
    /// `SWARB_REQ_SET1`: request arbitration slot 1 (the driver's).
    pub const SWARB_REQ_SET1: u32 = 0x0000_0002;
    /// `SWARB_REQ_CLR0`: clear the bootcode's arbitration request (`tg3_halt_cpu()`).
    pub const SWARB_REQ_CLR0: u32 = 0x0000_0010;
    /// `SWARB_REQ_CLR1`.
    pub const SWARB_REQ_CLR1: u32 = 0x0000_0020;
    /// `SWARB_GNT1`.
    pub const SWARB_GNT1: u32 = 0x0000_0200;
    /// `ACCESS_ENABLE`.
    pub const ACCESS_ENABLE: u32 = 0x0000_0001;
    /// `ACCESS_WR_ENABLE`.
    pub const ACCESS_WR_ENABLE: u32 = 0x0000_0002;
    /// `NVRAM_ADDR_MSK`.
    pub const ADDR_MSK: u32 = 0x07ff_ffff;
    /// `NVRAM_CFG1_FLASHIF_ENAB`.
    pub const CFG1_FLASHIF_ENAB: u32 = 0x0000_0001;
    /// `NVRAM_CFG1_BUFFERED_MODE`.
    pub const CFG1_BUFFERED_MODE: u32 = 0x0000_0002;
    /// `NVRAM_CFG1_COMPAT_BYPASS`.
    pub const CFG1_COMPAT_BYPASS: u32 = 0x8000_0000;
}

/// CPMU bits.
pub mod cpmu {
    /// `CPMU_CTRL_LINK_IDLE_MODE`.
    pub const CTRL_LINK_IDLE_MODE: u32 = 0x0000_0200;
    /// `CPMU_CTRL_LINK_AWARE_MODE`.
    pub const CTRL_LINK_AWARE_MODE: u32 = 0x0000_0400;
    /// `CPMU_CTRL_GPHY_10MB_RXONLY`.
    pub const CTRL_GPHY_10MB_RXONLY: u32 = 0x0001_0000;
    /// `CPMU_LSPD_10MB_MACCLK_MASK`.
    pub const LSPD_10MB_MACCLK_MASK: u32 = 0x001f_0000;
    /// `CPMU_LSPD_10MB_MACCLK_6_25`.
    pub const LSPD_10MB_MACCLK_6_25: u32 = 0x0013_0000;
    /// `CPMU_LSPD_1000MB_MACCLK_12_5`.
    pub const LSPD_1000MB_MACCLK_12_5: u32 = 0x0011_0000;
    /// `CPMU_LSPD_1000MB_MACCLK_MASK`.
    pub const LSPD_1000MB_MACCLK_MASK: u32 = 0x001f_0000;
    /// `CPMU_LNK_AWARE_MACCLK_MASK`.
    pub const LNK_AWARE_MACCLK_MASK: u32 = 0x001f_0000;
    /// `CPMU_LNK_AWARE_MACCLK_6_25`.
    pub const LNK_AWARE_MACCLK_6_25: u32 = 0x0013_0000;
    /// `CPMU_HST_ACC_MACCLK_MASK`.
    pub const HST_ACC_MACCLK_MASK: u32 = 0x001f_0000;
    /// `CPMU_HST_ACC_MACCLK_6_25`.
    pub const HST_ACC_MACCLK_6_25: u32 = 0x0013_0000;
    /// `CPMU_CLCK_ORIDE_MAC_ORIDE_EN`.
    pub const CLCK_ORIDE_MAC_ORIDE_EN: u32 = 0x8000_0000;
    /// `TG3_CPMU_MAC_ORIDE_ENABLE`.
    pub const MAC_ORIDE_ENABLE: u32 = 1 << 13;
    /// `TG3_CPMU_STATUS_FMSK_5717`.
    pub const STATUS_FMSK_5717: u32 = 0x2000_0000;
    /// `TG3_CPMU_STATUS_FMSK_5719`.
    pub const STATUS_FMSK_5719: u32 = 0xc000_0000;
    /// `TG3_CPMU_STATUS_FSHFT_5719`.
    pub const STATUS_FSHFT_5719: u32 = 30;
    /// `TG3_CPMU_PHY_STRAP_IS_SERDES`.
    pub const PHY_STRAP_IS_SERDES: u32 = 0x0000_0020;
    /// `TG3_CPMU_PADRNG_CTL_RDIV2`.
    pub const PADRNG_CTL_RDIV2: u32 = 0x0004_0000;
    /// `TG3_CPMU_EEEMD_APE_TX_DET_EN`.
    pub const EEEMD_APE_TX_DET_EN: u32 = 0x0000_0004;
    /// `TG3_CPMU_EEEMD_ERLY_L1_XIT_DET`.
    pub const EEEMD_ERLY_L1_XIT_DET: u32 = 0x0000_0008;
    /// `TG3_CPMU_EEEMD_SND_IDX_DET_EN`.
    pub const EEEMD_SND_IDX_DET_EN: u32 = 0x0000_0040;
    /// `TG3_CPMU_EEEMD_LPI_ENABLE`.
    pub const EEEMD_LPI_ENABLE: u32 = 0x0000_0080;
    /// `TG3_CPMU_EEEMD_LPI_IN_TX`.
    pub const EEEMD_LPI_IN_TX: u32 = 0x0000_0100;
    /// `TG3_CPMU_EEEMD_LPI_IN_RX`.
    pub const EEEMD_LPI_IN_RX: u32 = 0x0000_0200;
    /// `TG3_CPMU_EEEMD_EEE_ENABLE`.
    pub const EEEMD_EEE_ENABLE: u32 = 0x0010_0000;
    /// `TG3_CPMU_DBTMR1_PCIEXIT_2047US`.
    pub const DBTMR1_PCIEXIT_2047US: u32 = 0x07ff_0000;
    /// `TG3_CPMU_DBTMR1_LNKIDLE_2047US`.
    pub const DBTMR1_LNKIDLE_2047US: u32 = 0x0000_07ff;
    /// `TG3_CPMU_DBTMR2_APE_TX_2047US`.
    pub const DBTMR2_APE_TX_2047US: u32 = 0x07ff_0000;
    /// `TG3_CPMU_DBTMR2_TXIDXEQ_2047US`.
    pub const DBTMR2_TXIDXEQ_2047US: u32 = 0x0000_07ff;
    /// `TG3_CPMU_EEE_LNKIDL_PCIE_NL0`.
    pub const EEE_LNKIDL_PCIE_NL0: u32 = 0x0100_0000;
    /// `TG3_CPMU_EEE_LNKIDL_UART_IDL`.
    pub const EEE_LNKIDL_UART_IDL: u32 = 0x0000_0004;
    /// `TG3_CPMU_EEE_LNKIDL_APE_TX_MT`.
    pub const EEE_LNKIDL_APE_TX_MT: u32 = 0x0000_0002;
    /// `TG3_CPMU_EEE_CTRL_EXIT_20_1_US`.
    pub const EEE_CTRL_EXIT_20_1_US: u32 = 0x0000_01f8;
}

/// PCIe port register bits (`TG3_PCIE_*`).
pub mod pcie {
    /// `TG3_PCIE_LNKCTL_L1_PLL_PD_EN`.
    pub const LNKCTL_L1_PLL_PD_EN: u32 = 0x0000_0008;
    /// `TG3_PCIE_LNKCTL_L1_PLL_PD_DIS`.
    pub const LNKCTL_L1_PLL_PD_DIS: u32 = 0x0000_0080;
    /// `TG3_PCIE_PHY_TSTCTL_PCIE10`.
    pub const PHY_TSTCTL_PCIE10: u32 = 0x0000_0040;
    /// `TG3_PCIE_PHY_TSTCTL_PSCRAM`.
    pub const PHY_TSTCTL_PSCRAM: u32 = 0x0000_0020;
    /// `TG3_PCIE_EIDLE_DELAY_MASK`.
    pub const EIDLE_DELAY_MASK: u32 = 0x0000_001f;
    /// `TG3_PCIE_EIDLE_DELAY_13_CLKS`.
    pub const EIDLE_DELAY_13_CLKS: u32 = 0x0000_000c;
    /// `PCIE_PWR_MGMT_L1_THRESH_MSK`.
    pub const PWR_MGMT_L1_THRESH_MSK: u32 = 0x0000_ff00;
    /// `PCIE_PWR_MGMT_L1_THRESH_4MS`.
    pub const PWR_MGMT_L1_THRESH_4MS: u32 = 0x0000_ff00;
    /// `PCIE_PWR_MGMT_EXT_ASPM_TMR_EN`.
    pub const PWR_MGMT_EXT_ASPM_TMR_EN: u32 = 0x0100_0000;
    /// `TG3_PCIE_DL_LO_FTSMAX`.
    pub const DL_LO_FTSMAX: u32 = 0x0000_000c;
    /// `TG3_PCIE_DL_LO_FTSMAX_MSK`.
    pub const DL_LO_FTSMAX_MSK: u32 = 0x0000_00ff;
    /// `TG3_PCIE_DL_LO_FTSMAX_VAL`.
    pub const DL_LO_FTSMAX_VAL: u32 = 0x0000_002c;
    /// `TG3_PCIE_PL_LO_PHYCTL1`.
    pub const PL_LO_PHYCTL1: u32 = 0x0000_0004;
    /// `TG3_PCIE_PL_LO_PHYCTL1_L1PLLPD_EN`.
    pub const PL_LO_PHYCTL1_L1PLLPD_EN: u32 = 0x0000_1000;
    /// `TG3_PCIE_PL_LO_PHYCTL5`.
    pub const PL_LO_PHYCTL5: u32 = 0x0000_0014;
    /// `TG3_PCIE_PL_LO_PHYCTL5_DIS_L2CLKREQ`.
    pub const PL_LO_PHYCTL5_DIS_L2CLKREQ: u32 = 0x8000_0000;
    /// `PCIE_TRANS_CFG_1SHOT_MSI`.
    pub const TRANS_CFG_1SHOT_MSI: u32 = 0x2000_0000;
    /// Bit 25 of `TG3_PCIE_TLDLPL_PORT`, set after the reset on PCIe parts
    /// before the 57765 (`tg3_chip_reset()`: `tw32(0x7c00, val | (1 << 25))`).
    pub const TLDLPL_BIT25: u32 = 1 << 25;
}

/// OTP access (`tg3_issue_otp_command()`, `tg3_read_otp_phycfg()`).
pub mod otp {
    /// `OTP_MODE_OTP_THRU_GRC`.
    pub const MODE_OTP_THRU_GRC: u32 = 0x1;
    /// `OTP_CTRL_OTP_CMD_READ`.
    pub const CTRL_CMD_READ: u32 = 0x0;
    /// `OTP_CTRL_OTP_CMD_INIT`.
    pub const CTRL_CMD_INIT: u32 = 0x8;
    /// `OTP_CTRL_OTP_CMD_START`.
    pub const CTRL_CMD_START: u32 = 0x1;
    /// `OTP_STATUS_CMD_DONE`.
    pub const STATUS_CMD_DONE: u32 = 0x1;
    /// `OTP_ADDRESS_MAGIC1`.
    pub const ADDRESS_MAGIC1: u32 = 0xa0;
    /// `OTP_ADDRESS_MAGIC2`.
    pub const ADDRESS_MAGIC2: u32 = 0x80;
    /// `TG3_OTP_DEFAULT`.
    pub const DEFAULT: u32 = 0x286c_1640;
}

/// Offsets in NIC SRAM, reached through the memory window
/// (`tg3_read_mem()`/`tg3_write_mem()`), and the bootcode's magic values.
pub mod sram {
    /// `NIC_SRAM_SEND_RCB`: 16 send ring control blocks.
    pub const SEND_RCB: u32 = 0x100;
    /// `NIC_SRAM_RCV_RET_RCB`: 16 receive return ring control blocks.
    pub const RCV_RET_RCB: u32 = 0x200;
    /// `NIC_SRAM_STATS_BLK`.
    pub const STATS_BLK: u32 = 0x300;
    /// `NIC_SRAM_STATUS_BLK`.
    pub const STATUS_BLK: u32 = 0xb00;
    /// `NIC_SRAM_FIRMWARE_MBOX`: the driver writes `MAGIC1` before a reset,
    /// the bootcode writes its complement when it has initialised.
    pub const FIRMWARE_MBOX: u32 = 0xb50;
    /// `NIC_SRAM_FIRMWARE_MBOX_MAGIC1`.
    pub const FIRMWARE_MBOX_MAGIC1: u32 = 0x4b65_7654;
    /// `NIC_SRAM_FIRMWARE_MBOX_MAGIC2`.
    pub const FIRMWARE_MBOX_MAGIC2: u32 = 0x4861_764b;
    /// `NIC_SRAM_DATA_SIG`: valid bootcode configuration follows.
    pub const DATA_SIG: u32 = 0xb54;
    /// `NIC_SRAM_DATA_SIG_MAGIC` ("KevT").
    pub const DATA_SIG_MAGIC: u32 = 0x4b65_7654;
    /// `NIC_SRAM_DATA_CFG`.
    pub const DATA_CFG: u32 = 0xb58;
    /// `NIC_SRAM_DATA_VER`.
    pub const DATA_VER: u32 = 0xb5c;
    /// `NIC_SRAM_DATA_VER_SHIFT`.
    pub const DATA_VER_SHIFT: u32 = 16;
    /// `NIC_SRAM_DATA_PHY_ID`.
    pub const DATA_PHY_ID: u32 = 0xb74;
    /// `NIC_SRAM_FW_CMD_MBOX`.
    pub const FW_CMD_MBOX: u32 = 0xb78;
    /// `NIC_SRAM_FW_CMD_LEN_MBOX`.
    pub const FW_CMD_LEN_MBOX: u32 = 0xb7c;
    /// `NIC_SRAM_FW_CMD_DATA_MBOX`.
    pub const FW_CMD_DATA_MBOX: u32 = 0xb80;
    /// `NIC_SRAM_FW_DRV_STATE_MBOX`.
    pub const FW_DRV_STATE_MBOX: u32 = 0xc04;
    /// `NIC_SRAM_MAC_ADDR_HIGH_MBOX`.
    pub const MAC_ADDR_HIGH_MBOX: u32 = 0xc14;
    /// `NIC_SRAM_MAC_ADDR_LOW_MBOX`.
    pub const MAC_ADDR_LOW_MBOX: u32 = 0xc18;
    /// The signature in the high half of [`MAC_ADDR_HIGH_MBOX`] ("HK",
    /// `tg3_get_device_address()`).
    pub const MAC_ADDR_SIG: u32 = 0x484b;
    /// `NIC_SRAM_DATA_CFG_2`.
    pub const DATA_CFG_2: u32 = 0xd38;
    /// `NIC_SRAM_DATA_CFG_3`.
    pub const DATA_CFG_3: u32 = 0xd3c;
    /// `NIC_SRAM_DATA_CFG_4`.
    pub const DATA_CFG_4: u32 = 0xd60;
    /// `NIC_SRAM_CPMU_STATUS`.
    pub const CPMU_STATUS: u32 = 0xe00;
    /// `NIC_SRAM_CPMUSTAT_SIG`.
    pub const CPMUSTAT_SIG: u32 = 0x362c;
    /// `NIC_SRAM_CPMUSTAT_SIG_MSK`.
    pub const CPMUSTAT_SIG_MSK: u32 = 0xffff;
    /// `NIC_SRAM_DATA_CFG_5`.
    pub const DATA_CFG_5: u32 = 0xe0c;
    /// `NIC_SRAM_TX_BUFFER_DESC`.
    pub const TX_BUFFER_DESC: u32 = 0x4000;
    /// `NIC_SRAM_RX_BUFFER_DESC`.
    pub const RX_BUFFER_DESC: u32 = 0x6000;
    /// `NIC_SRAM_DMA_DESC_POOL_BASE` (parts before the 5705).
    pub const DMA_DESC_POOL_BASE: u32 = 0x2000;
    /// `NIC_SRAM_DMA_DESC_POOL_SIZE`.
    pub const DMA_DESC_POOL_SIZE: u32 = 0x2000;
    /// `NIC_SRAM_RX_JUMBO_BUFFER_DESC`.
    pub const RX_JUMBO_BUFFER_DESC: u32 = 0x7000;
    /// `NIC_SRAM_MBUF_POOL_BASE` (parts before the 5705).
    pub const MBUF_POOL_BASE: u32 = 0x8000;
    /// `NIC_SRAM_MBUF_POOL_SIZE96`.
    pub const MBUF_POOL_SIZE96: u32 = 0x18000;
    /// `NIC_SRAM_MBUF_POOL_SIZE64` (5704).
    pub const MBUF_POOL_SIZE64: u32 = 0x10000;
    /// `NIC_SRAM_MBUF_POOL_BASE5705`.
    pub const MBUF_POOL_BASE5705: u32 = 0x10000;
    /// `NIC_SRAM_MBUF_POOL_SIZE5705`.
    pub const MBUF_POOL_SIZE5705: u32 = 0xe000;

    /// `NIC_SRAM_DATA_CFG` bits.
    pub mod cfg {
        /// `NIC_SRAM_RGMII_INBAND_DISABLE` (in `NIC_SRAM_DATA_CFG_4`, 5785).
        pub const CFG_4_RGMII_INBAND_DISABLE: u32 = 0x0000_0004;
        /// `NIC_SRAM_RGMII_EXT_IBND_RX_EN`.
        pub const CFG_4_RGMII_EXT_IBND_RX_EN: u32 = 0x0000_0008;
        /// `NIC_SRAM_RGMII_EXT_IBND_TX_EN`.
        pub const CFG_4_RGMII_EXT_IBND_TX_EN: u32 = 0x0000_0010;
        /// `NIC_SRAM_DATA_CFG_LED_MODE_MASK`.
        pub const LED_MODE_MASK: u32 = 0x0000_000c;
        /// `NIC_SRAM_DATA_CFG_LED_MODE_MAC`.
        pub const LED_MODE_MAC: u32 = 0x0000_0000;
        /// `NIC_SRAM_DATA_CFG_LED_MODE_PHY_1`.
        pub const LED_MODE_PHY_1: u32 = 0x0000_0004;
        /// `NIC_SRAM_DATA_CFG_LED_MODE_PHY_2`.
        pub const LED_MODE_PHY_2: u32 = 0x0000_0008;
        /// `NIC_SRAM_DATA_CFG_PHY_TYPE_MASK`.
        pub const PHY_TYPE_MASK: u32 = 0x0000_0030;
        /// `NIC_SRAM_DATA_CFG_PHY_TYPE_COPPER`.
        pub const PHY_TYPE_COPPER: u32 = 0x0000_0010;
        /// `NIC_SRAM_DATA_CFG_PHY_TYPE_FIBER`.
        pub const PHY_TYPE_FIBER: u32 = 0x0000_0020;
        /// `NIC_SRAM_DATA_CFG_WOL_ENABLE`.
        pub const WOL_ENABLE: u32 = 0x0000_0040;
        /// `NIC_SRAM_DATA_CFG_ASF_ENABLE`.
        pub const ASF_ENABLE: u32 = 0x0000_0080;
        /// `NIC_SRAM_DATA_CFG_EEPROM_WP`.
        pub const EEPROM_WP: u32 = 0x0000_0100;
        /// `NIC_SRAM_DATA_CFG_MINI_PCI`.
        pub const MINI_PCI: u32 = 0x0000_1000;
        /// `NIC_SRAM_DATA_CFG_FIBER_WOL`.
        pub const FIBER_WOL: u32 = 0x0000_4000;
        /// `NIC_SRAM_DATA_CFG_APE_ENABLE`.
        pub const APE_ENABLE: u32 = 0x0020_0000;
        /// `NIC_SRAM_DATA_CFG_2_APD_EN`.
        pub const CFG_2_APD_EN: u32 = 0x0000_4000;
        /// `SHASTA_EXT_LED_MODE_MASK`.
        pub const SHASTA_EXT_LED_MODE_MASK: u32 = 0x0001_8000;
        /// `SHASTA_EXT_LED_SHARED`.
        pub const SHASTA_EXT_LED_SHARED: u32 = 0x0000_8000;
        /// `SHASTA_EXT_LED_MAC`.
        pub const SHASTA_EXT_LED_MAC: u32 = 0x0001_0000;
        /// `SHASTA_EXT_LED_COMBO`.
        pub const SHASTA_EXT_LED_COMBO: u32 = 0x0001_8000;
        /// `NIC_SRAM_ASPM_DEBOUNCE`.
        pub const CFG_3_ASPM_DEBOUNCE: u32 = 0x0000_0002;
        /// `NIC_SRAM_LNK_FLAP_AVOID`.
        pub const CFG_3_LNK_FLAP_AVOID: u32 = 0x0040_0000;
        /// `NIC_SRAM_1G_ON_VAUX_OK`.
        pub const CFG_3_1G_ON_VAUX_OK: u32 = 0x0080_0000;
        /// `NIC_SRAM_DISABLE_1G_HALF_ADV`.
        pub const CFG_5_DISABLE_1G_HALF_ADV: u32 = 0x0000_0002;
    }

    /// `FWCMD_NICDRV_*` in [`FW_CMD_MBOX`].
    pub mod fwcmd {
        /// `FWCMD_NICDRV_PAUSE_FW`.
        pub const PAUSE_FW: u32 = 0x2;
        /// `FWCMD_NICDRV_LINK_UPDATE`.
        pub const LINK_UPDATE: u32 = 0xc;
    }

    /// `DRV_STATE_*` in [`FW_DRV_STATE_MBOX`].
    pub mod drv_state {
        /// `DRV_STATE_START`.
        pub const START: u32 = 0x0000_0001;
        /// `DRV_STATE_START_DONE`.
        pub const START_DONE: u32 = 0x8000_0001;
        /// `DRV_STATE_UNLOAD`.
        pub const UNLOAD: u32 = 0x0000_0002;
        /// `DRV_STATE_UNLOAD_DONE`.
        pub const UNLOAD_DONE: u32 = 0x8000_0002;
        /// `DRV_STATE_SUSPEND`.
        pub const SUSPEND: u32 = 0x0000_0004;
    }
}

/// APE constants (`tg3.h`, BAR2).
pub mod ape {
    /// `APE_LOCK_REQ_DRIVER` / `APE_LOCK_GRANT_DRIVER`.
    pub const LOCK_DRIVER: u32 = 0x0000_1000;
    /// `APE_EVENT_1`.
    pub const EVENT_1: u32 = 0x1;
    /// `APE_SEG_SIG_MAGIC` ("APE!").
    pub const SEG_SIG_MAGIC: u32 = 0x4150_4521;
    /// `APE_FW_STATUS_READY`.
    pub const FW_STATUS_READY: u32 = 0x0000_0100;
    /// `TG3_APE_FW_FEATURE_NCSI`.
    pub const FW_FEATURE_NCSI: u32 = 0x0000_0002;
    /// `APE_HOST_SEG_SIG_MAGIC` ("HOST").
    pub const HOST_SEG_SIG_MAGIC: u32 = 0x484f_5354;
    /// `APE_HOST_SEG_LEN_MAGIC`.
    pub const HOST_SEG_LEN_MAGIC: u32 = 0x20;
    /// `APE_HOST_DRIVER_ID_LINUX`.
    pub const HOST_DRIVER_ID_LINUX: u32 = 0xf000_0000;
    /// `APE_HOST_BEHAV_NO_PHYLOCK`.
    pub const HOST_BEHAV_NO_PHYLOCK: u32 = 0x1;
    /// `APE_HOST_HEARTBEAT_INT_5SEC`.
    pub const HOST_HEARTBEAT_INT_5SEC: u32 = 5000;
    /// `TG3_APE_HOST_DRVR_STATE_START`.
    pub const HOST_DRVR_STATE_START: u32 = 1;
    /// `TG3_APE_HOST_DRVR_STATE_UNLOAD`.
    pub const HOST_DRVR_STATE_UNLOAD: u32 = 2;
    /// `TG3_APE_HOST_DRVR_STATE_WOL`.
    pub const HOST_DRVR_STATE_WOL: u32 = 3;
    /// `TG3_APE_HOST_WOL_SPEED_AUTO`.
    pub const HOST_WOL_SPEED_AUTO: u32 = 0x8000;
    /// `APE_EVENT_STATUS_DRIVER_EVNT`.
    pub const EVENT_STATUS_DRIVER_EVNT: u32 = 0x0000_0010;
    /// `APE_EVENT_STATUS_STATE_CHNGE`.
    pub const EVENT_STATUS_STATE_CHNGE: u32 = 0x0000_0500;
    /// `APE_EVENT_STATUS_STATE_START`.
    pub const EVENT_STATUS_STATE_START: u32 = 0x0001_0000;
    /// `APE_EVENT_STATUS_STATE_UNLOAD`.
    pub const EVENT_STATUS_STATE_UNLOAD: u32 = 0x0002_0000;
    /// `APE_EVENT_STATUS_EVENT_PENDING`.
    pub const EVENT_STATUS_EVENT_PENDING: u32 = 0x8000_0000;
    /// `TG3_APE_GPIO_MSG_SHIFT`.
    pub const GPIO_MSG_SHIFT: u32 = 4;
    /// `TG3_GPIO_MSG_DRVR_PRES`.
    pub const GPIO_MSG_DRVR_PRES: u32 = 0x1;
    /// `TG3_GPIO_MSG_MASK`.
    pub const GPIO_MSG_MASK: u32 = 0x3;
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A few offsets against `tg3.h`, and the mailboxes at their low dword.
    #[test]
    fn offsets_match_tg3_h() {
        assert_eq!(MAILBOX_INTERRUPT_0.offset, 0x200 + TG3_64BIT_REG_LOW);
        assert_eq!(MAILBOX_SNDHOST_PROD_IDX_0.offset, 0x300 + TG3_64BIT_REG_LOW);
        assert_eq!(MAILBOX_RCVRET_CON_IDX_0.offset, 0x280 + TG3_64BIT_REG_LOW);
        assert_eq!(TG3_RX_STD_PROD_IDX_REG.offset, 0x268 + TG3_64BIT_REG_LOW);
        assert_eq!(MAC_ADDR_LOW.at(3, 8).offset, 0x42c);
        assert_eq!(MAC_RCV_VALUE.at(15, 8).offset, 0x4fc);
        assert_eq!(HOSTCC_TXCOAL_MAXF_INT_VEC1.at(1, 0x18).offset, 0x3dac);
        assert_eq!(TG3_APE_PER_LOCK_GRANT.at(7, 4).offset, 0x843c);
        assert_eq!(MiCom(0).with(MiCom::BUSY, 1).0, 0x2000_0000);
        assert_eq!(MiCom(0).with(MiCom::PHY_ADDR, 1).0, 0x0020_0000);
        assert_eq!(MiCom(0).with(MiCom::CMD, MI_COM_CMD_READ).0, 0x0800_0000);
    }

    #[test]
    fn maps_resolve() {
        let hit = hw::regmap::lookup(TG3, 0x304).expect("doorbell named");
        assert_eq!(hit.reg.name, "MAILBOX_SNDHOST_PROD_IDX_0");
        let hit = hw::regmap::lookup(TG3, 0x204).expect("int mailbox");
        assert!(!hit.reg.ordered);
        assert!(hw::regmap::lookup(TG3_APE, 0x8424).is_some());
    }
}

/// `SG_DIG_CTRL`/`SG_DIG_STATUS` bits (the 5704S hardware autonegotiation).
pub mod sg_dig {
    /// `SG_DIG_USING_HW_AUTONEG`.
    pub const USING_HW_AUTONEG: u32 = 0x8000_0000;
    /// `SG_DIG_SOFT_RESET`.
    pub const SOFT_RESET: u32 = 0x4000_0000;
    /// `SG_DIG_CRC16_CLEAR_N`.
    pub const CRC16_CLEAR_N: u32 = 0x0100_0000;
    /// `SG_DIG_LOCAL_DUPLEX_STATUS`.
    pub const LOCAL_DUPLEX_STATUS: u32 = 0x0020_0000;
    /// `SG_DIG_LOCAL_LINK_STATUS`.
    pub const LOCAL_LINK_STATUS: u32 = 0x0010_0000;
    /// `SG_DIG_SPEED_STATUS_SHIFT`.
    pub const SPEED_STATUS_SHIFT: u32 = 18;
    /// `SG_DIG_FIBER_MODE`.
    pub const FIBER_MODE: u32 = 0x0000_8000;
    /// `SG_DIG_PAUSE_CAP`.
    pub const PAUSE_CAP: u32 = 0x0000_0800;
    /// `SG_DIG_ASYM_PAUSE`.
    pub const ASYM_PAUSE: u32 = 0x0000_1000;
    /// `SG_DIG_GBIC_ENABLE`.
    pub const GBIC_ENABLE: u32 = 0x0000_0400;
    /// `SG_DIG_COMMON_SETUP`.
    pub const COMMON_SETUP: u32 = CRC16_CLEAR_N
        | LOCAL_DUPLEX_STATUS
        | LOCAL_LINK_STATUS
        | (0x2 << SPEED_STATUS_SHIFT)
        | FIBER_MODE
        | GBIC_ENABLE;
    /// `SG_DIG_PARTNER_ASYM_PAUSE` (status).
    pub const PARTNER_ASYM_PAUSE: u32 = 0x0010_0000;
    /// `SG_DIG_PARTNER_PAUSE_CAPABLE` (status).
    pub const PARTNER_PAUSE_CAPABLE: u32 = 0x0008_0000;
    /// `SG_DIG_IS_SERDES` (status, 5717+).
    pub const IS_SERDES: u32 = 0x0000_0100;
    /// `SG_DIG_AUTONEG_COMPLETE` (status).
    pub const AUTONEG_COMPLETE: u32 = 0x0000_0002;
    /// `SERDES_RX_SIG_DETECT` (`SERDES_RX_CTRL`, the same offset on 5714/5780).
    pub const SERDES_RX_SIG_DETECT: u32 = 0x0000_0400;
    /// `TX_STATUS_LINK_UP` (`MAC_TX_STATUS`, 5714).
    pub const TX_STATUS_LINK_UP: u32 = 0x0000_0008;
    /// `DUAL_MAC_CTRL_ID` (`TG3PCI_DUAL_MAC_CTRL`: this is port B).
    pub const DUAL_MAC_CTRL_ID: u32 = 0x0000_0004;
}

/// `VCPU_STATUS` and `GRC_VCPU_EXT_CTRL` bits (5906).
pub mod vcpu {
    /// `VCPU_STATUS_INIT_DONE`: the VCPU finished its boot.
    pub const STATUS_INIT_DONE: u32 = 0x0400_0000;
    /// `VCPU_STATUS_DRV_RESET`: the driver is resetting the chip.
    pub const STATUS_DRV_RESET: u32 = 0x0800_0000;
    /// `GRC_VCPU_EXT_CTRL_HALT_CPU`.
    pub const EXT_CTRL_HALT_CPU: u32 = 0x0040_0000;
}

/// The mailboxes of the one vector this driver drives, where the chip has
/// them: at their BAR0 offsets, or on the 5906 behind `GRCMBOX_BASE`
/// (`tg3_write32_mbox_5906()`: `writel(val, tp->regs + off + GRCMBOX_BASE)`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mailboxes {
    /// `MAILBOX_INTERRUPT_0`.
    pub interrupt: hw::Reg<u32>,
    /// `TG3_RX_STD_PROD_IDX_REG`.
    pub std_prod: hw::Reg<u32>,
    /// `TG3_RX_JMB_PROD_IDX_REG`.
    pub jmb_prod: hw::Reg<u32>,
    /// `MAILBOX_RCVRET_CON_IDX_0`.
    pub ret_con: hw::Reg<u32>,
    /// `MAILBOX_SNDHOST_PROD_IDX_0`.
    pub snd_prod: hw::Reg<u32>,
}

impl Mailboxes {
    /// Every part but the 5906.
    pub const DIRECT: Self = Self {
        interrupt: MAILBOX_INTERRUPT_0,
        std_prod: TG3_RX_STD_PROD_IDX_REG,
        jmb_prod: TG3_RX_JMB_PROD_IDX_REG,
        ret_con: MAILBOX_RCVRET_CON_IDX_0,
        snd_prod: MAILBOX_SNDHOST_PROD_IDX_0,
    };
    /// The 5906.
    pub const GRCMBOX: Self = Self {
        interrupt: GRCMBOX_INTERRUPT_0,
        std_prod: GRCMBOX_RX_STD_PROD_IDX,
        jmb_prod: GRCMBOX_RX_JMB_PROD_IDX,
        ret_con: GRCMBOX_RCVRET_CON_IDX_0,
        snd_prod: GRCMBOX_SNDHOST_PROD_IDX_0,
    };
}

/// The PCI-X and power-management capability fields Linux touches on the
/// PCI-X parts (`include/uapi/linux/pci_regs.h`).
pub mod pcix {
    /// `PCI_CAP_ID_PCIX`.
    pub const CAP_ID: u8 = 0x07;
    /// `PCI_CAP_ID_PM`.
    pub const CAP_ID_PM: u8 = 0x01;
    /// `PCI_X_CMD` (16 bits).
    pub const CMD: u16 = 2;
    /// `PCI_X_CMD_ERO`: enable relaxed ordering.
    pub const CMD_ERO: u16 = 0x0002;
    /// `PCI_X_CMD_READ_2K`.
    pub const CMD_READ_2K: u16 = 0x0008;
    /// `PCI_X_CMD_MAX_READ`.
    pub const CMD_MAX_READ: u16 = 0x000c;
    /// `PCI_X_CMD_MAX_SPLIT`.
    pub const CMD_MAX_SPLIT: u16 = 0x0070;
    /// `PCI_X_STATUS` (32 bits; the function number in bits 2:0).
    pub const STATUS: u16 = 4;
    /// `PCI_PM_CTRL`.
    pub const PM_CTRL: u16 = 4;
    /// `PCI_PM_CTRL_STATE_MASK`.
    pub const PM_CTRL_STATE_MASK: u32 = 0x0003;
    /// `PCI_PM_CTRL_PME_ENABLE`.
    pub const PM_CTRL_PME_ENABLE: u32 = 0x0100;
    /// `PCI_COMMAND_PARITY`.
    pub const COMMAND_PARITY: u16 = 0x0040;
    /// `PCI_COMMAND_SERR`.
    pub const COMMAND_SERR: u16 = 0x0100;
    /// `PCI_MSI_FLAGS`.
    pub const MSI_FLAGS: u16 = 2;
    /// `PCI_MSI_FLAGS_ENABLE`.
    pub const MSI_FLAGS_ENABLE: u16 = 0x0001;
}

/// `RCVLPC_STATS_ENABLE` bits.
pub mod rcvlpc {
    /// `RCVLPC_STATSENAB_DACK_FIX` (cleared on the 5750 and later).
    pub const STATSENAB_DACK_FIX: u32 = 0x0004_0000;
    /// `RCVLPC_STATSENAB_LNGBRST_RFIX` (cleared on a 5705 running firmware
    /// TSO with `RDMAC_MODE_FIFO_SIZE_128`).
    pub const STATSENAB_LNGBRST_RFIX: u32 = 0x0040_0000;
}

/// The on-chip MIPS CPUs (`RX_CPU_BASE`, `TX_CPU_BASE`; `CPU_*` offsets
/// and bits) and the scratch memory firmware is loaded into.
pub mod cpu {
    /// `RX_CPU_BASE`.
    pub const RX_CPU_BASE: u32 = 0x5000;
    /// `TX_CPU_BASE` (parts before the 5705 only).
    pub const TX_CPU_BASE: u32 = 0x5400;
    /// `CPU_MODE`.
    pub const MODE: u32 = 0x00;
    /// `CPU_STATE`.
    pub const STATE: u32 = 0x04;
    /// `CPU_PC`.
    pub const PC: u32 = 0x1c;
    /// `CPU_MODE_HALT`.
    pub const MODE_HALT: u32 = 0x0000_0400;
    /// `RX_CPU_SCRATCH_BASE`: the RX CPU's scratch memory (an indirect
    /// register address).
    pub const RX_SCRATCH_BASE: u32 = 0x30000;
    /// `RX_CPU_SCRATCH_SIZE`.
    pub const RX_SCRATCH_SIZE: u32 = 0x4000;
    /// `TX_CPU_SCRATCH_BASE`.
    pub const TX_SCRATCH_BASE: u32 = 0x34000;
    /// `TX_CPU_SCRATCH_SIZE`.
    pub const TX_SCRATCH_SIZE: u32 = 0x4000;
}

/// `MAC_PHYCFG1`, `MAC_PHYCFG2` and `MAC_EXT_RGMII_MODE` bits (5785,
/// `tg3_mdio_config_5785()`).
pub mod phycfg {
    /// `MAC_PHYCFG1_RGMII_INT`.
    pub const CFG1_RGMII_INT: u32 = 0x0000_0001;
    /// `MAC_PHYCFG1_RXCLK_TO_MASK`.
    pub const CFG1_RXCLK_TO_MASK: u32 = 0x0000_1ff0;
    /// `MAC_PHYCFG1_RXCLK_TIMEOUT`.
    pub const CFG1_RXCLK_TIMEOUT: u32 = 0x0000_1000;
    /// `MAC_PHYCFG1_TXCLK_TO_MASK`.
    pub const CFG1_TXCLK_TO_MASK: u32 = 0x01ff_0000;
    /// `MAC_PHYCFG1_TXCLK_TIMEOUT`.
    pub const CFG1_TXCLK_TIMEOUT: u32 = 0x0100_0000;
    /// `MAC_PHYCFG1_RGMII_EXT_RX_DEC`.
    pub const CFG1_RGMII_EXT_RX_DEC: u32 = 0x0200_0000;
    /// `MAC_PHYCFG1_RGMII_SND_STAT_EN`.
    pub const CFG1_RGMII_SND_STAT_EN: u32 = 0x0400_0000;
    /// `MAC_PHYCFG1_TXC_DRV`.
    pub const CFG1_TXC_DRV: u32 = 0x2000_0000;
    /// `MAC_PHYCFG2_INBAND_ENABLE`.
    pub const CFG2_INBAND_ENABLE: u32 = 0x0000_0001;
    /// `MAC_PHYCFG2_EMODE_MASK_MASK`.
    pub const CFG2_EMODE_MASK_MASK: u32 = 0x0000_01c0;
    /// `MAC_PHYCFG2_FMODE_MASK_MASK`.
    pub const CFG2_FMODE_MASK_MASK: u32 = 0x0000_7000;
    /// `MAC_PHYCFG2_GMODE_MASK_MASK`.
    pub const CFG2_GMODE_MASK_MASK: u32 = 0x001c_0000;
    /// `MAC_PHYCFG2_ACT_MASK_MASK`.
    pub const CFG2_ACT_MASK_MASK: u32 = 0x0300_0000;
    /// `MAC_PHYCFG2_QUAL_MASK_MASK`.
    pub const CFG2_QUAL_MASK_MASK: u32 = 0x3000_0000;
    /// `MAC_PHYCFG2_50610_LED_MODES`.
    pub const CFG2_50610_LED_MODES: u32 = 0x0000_0100
        | 0x0000_0400
        | 0x0000_4000
        | 0x0000_8000
        | 0x0010_0000
        | 0x0100_0000
        | 0x3000_0000;
    /// `MAC_PHYCFG2_AC131_LED_MODES`.
    pub const CFG2_AC131_LED_MODES: u32 = 0x0000_00c0
        | 0x0000_0600
        | 0x0000_6000
        | 0x0003_0000
        | 0x001c_0000
        | 0x00e0_0000
        | 0x0300_0000
        | 0x3000_0000;
    /// `MAC_PHYCFG2_RTL8211C_LED_MODES`.
    pub const CFG2_RTL8211C_LED_MODES: u32 =
        0x0000_0800 | 0x0003_8000 | 0x0020_0000 | 0x0300_0000 | 0x3000_0000;
    /// `MAC_PHYCFG2_RTL8201E_LED_MODES`.
    pub const CFG2_RTL8201E_LED_MODES: u32 =
        0x0000_01c0 | 0x0000_7000 | 0x001c_0000 | 0x0100_0000 | 0x0800_0000 | 0x3000_0000;
    /// `MAC_RGMII_MODE_TX_ENABLE`.
    pub const RGMII_TX_ENABLE: u32 = 0x0000_0001;
    /// `MAC_RGMII_MODE_TX_LOWPWR`.
    pub const RGMII_TX_LOWPWR: u32 = 0x0000_0002;
    /// `MAC_RGMII_MODE_TX_RESET`.
    pub const RGMII_TX_RESET: u32 = 0x0000_0004;
    /// `MAC_RGMII_MODE_RX_INT_B`.
    pub const RGMII_RX_INT_B: u32 = 0x0000_0100;
    /// `MAC_RGMII_MODE_RX_QUALITY`.
    pub const RGMII_RX_QUALITY: u32 = 0x0000_0200;
    /// `MAC_RGMII_MODE_RX_ACTIVITY`.
    pub const RGMII_RX_ACTIVITY: u32 = 0x0000_0400;
    /// `MAC_RGMII_MODE_RX_ENG_DET`.
    pub const RGMII_RX_ENG_DET: u32 = 0x0000_0800;
}
