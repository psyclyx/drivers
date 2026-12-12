//! The control path: [`Controller`], [`Config`], [`Timeouts`], the
//! lifecycle of `tg3.c` (`tg3_init_one()`/`tg3_get_invariants()`,
//! `tg3_get_device_address()`, `tg3_halt()`/`tg3_chip_reset()`,
//! `tg3_start()`/`tg3_reset_hw()`, `tg3_stop()`, `tg3_reset_task()`,
//! `tg3_setup_copper_phy()`, `tg3_timer()`), and what the driver learns
//! from the running chip ([`Detected`]).
//!
//! The controller owns the register handles, the resolved [`Chip`], the
//! [`Detected`] findings, the [`Phy`], the register shadows
//! ([`Modes`]) and the link. It never owns a ring or the status block:
//! the methods that program or reset them take them `&mut`, so they
//! cannot race the data path; and the interrupt context gets its own
//! [`IrqHandle`].

use core::time::Duration;

use eth::mii::{
    BMCR_ANENABLE, BMSR_LSTATUS, MII_BMCR, MII_BMSR, MII_LPA, MII_PHYSID1, MII_PHYSID2,
};
use eth::mmd::{MDIO_AN_EEE_ADV, MDIO_MMD_AN};
use eth::pause::{self, FcMode};
use eth::{Duplex, Speed};
use hw::pci::pcie::{ExpCap, PCI_EXP_DEVSTA};
use hw::pci::{PCI_COMMAND, PciKey};
use hw::time::{ms, us};
use hw::wait::{self, Bound};
use hw::{Diag, DmaBuffer, Fence, Hal, Instant, Mmio, PciConfig, Reg, Sleep, lifecycle, log};

use crate::ape::{self, Ape, Lock, ResetKind};
use crate::chip::{self, Asic, Chip, ChipRevId, Class, DMA_HIGH_WATER, DMA_LOW_WATER};
use crate::ctx::Hw;
use crate::error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use crate::fw::{self, Firmware};
use crate::irq::IrqHandle;
use crate::mac::{self, Bus, Coalesce, Modes};
use crate::nvram::{self, Nvram};
use crate::phy::{self, Link, LinkConfig, Phy, PhyFlags};
use crate::quirks::{self, Quirks};
use crate::regs::{
    BUFMGR_DMA_HIGH_WATER, BUFMGR_DMA_LOW_WATER, BUFMGR_MB_HIGH_WATER, BUFMGR_MB_MACRX_LOW_WATER,
    BUFMGR_MB_RDMA_LOW_WATER, BUFMGR_MODE, FTQ_RESET, GRC_FASTBOOT_PC, GRC_LOCAL_CTRL,
    GRC_MISC_CFG, GRC_MODE, HOSTCC_FLOW_ATTN, HOSTCC_MODE, HOSTCC_RXCOAL_MAXF_INT,
    HOSTCC_RXCOAL_MAXF_INT_VEC1, HOSTCC_RXCOL_TICKS, HOSTCC_RXCOL_TICKS_VEC1, HOSTCC_RXMAX_FRAMES,
    HOSTCC_RXMAX_FRAMES_VEC1, HOSTCC_STATUS_BLK_HOST_ADDR_HIGH, HOSTCC_STATUS_BLK_HOST_ADDR_LOW,
    HOSTCC_TXCOAL_MAXF_INT, HOSTCC_TXCOAL_MAXF_INT_VEC1, HOSTCC_TXCOL_TICKS,
    HOSTCC_TXCOL_TICKS_VEC1, HOSTCC_TXMAX_FRAMES, HOSTCC_TXMAX_FRAMES_VEC1, JMB_REPLENISH_LWM,
    MAC_ADDR_HIGH, MAC_ADDR_LOW, MAC_EVENT, MAC_HASH_REG, MAC_LED_CTRL, MAC_LOW_WMARK_MAX_RX_FRAME,
    MAC_MI_MODE, MAC_MI_STAT, MAC_MODE, MAC_RCV_RULE, MAC_RCV_RULE_CFG, MAC_RCV_VALUE, MAC_RX_MODE,
    MAC_RX_MTU_SIZE, MAC_STATUS, MAC_TX_BACKOFF_SEED, MAC_TX_LENGTHS, MAC_TX_MODE,
    MAILBOX_INTERRUPT_0, MAILBOX_INTERRUPT_VEC, MAILBOX_RCVRET_CON_IDX_0,
    MAILBOX_RCVRET_CON_IDX_VEC, MAILBOX_SNDHOST_PROD_IDX_0, MEMARB_MODE, MSGINT_MODE,
    MSGINT_STATUS, OTP_ADDRESS, OTP_CTRL, OTP_MODE, OTP_READ_DATA, OTP_STATUS,
    PCIE_PWR_MGMT_THRESH, RCVBDI_JUMBO_THRESH, RCVBDI_MODE, RCVBDI_STD_THRESH, RCVCC_MODE,
    RCVDBDI_JUMBO_BD, RCVDBDI_MODE, RCVDBDI_STD_BD, RCVDCC_MODE, RCVLPC_CONFIG, RCVLPC_MODE,
    RCVLPC_STATS_ENABLE, RCVLPC_STATSCTRL, RDMAC_MODE, RDMAC_STATUS, RX_CPU_MODE, SG_DIG_STATUS,
    SNDBDC_MODE, SNDBDI_MODE, SNDBDS_MODE, SNDDATAC_MODE, SNDDATAI_MODE, SNDDATAI_STATSCTRL,
    SNDDATAI_STATSENAB, STD_REPLENISH_LWM, TG3_APE_GPIO_MSG, TG3_APE_HOST_HEARTBEAT_INT_MS,
    TG3_CPMU_CLCK_ORIDE, TG3_CPMU_CLCK_ORIDE_ENABLE, TG3_CPMU_CTRL, TG3_CPMU_DRV_STATUS,
    TG3_CPMU_EEE_CTRL, TG3_CPMU_EEE_DBTMR1, TG3_CPMU_EEE_MODE, TG3_CPMU_HST_ACC,
    TG3_CPMU_LNK_AWARE_PWRMD, TG3_CPMU_LSPD_10MB_CLK, TG3_CPMU_PADRNG_CTL, TG3_CPMU_PHY_STRAP,
    TG3_CPMU_STATUS, TG3_LSO_RD_DMA_CRPTEN_CTRL, TG3_LSO_RD_DMA_CRPTEN_CTRL2, TG3_PCIE_PHY_TSTCTL,
    TG3_PCIE_TLDLPL_PORT, TG3_RDMA_LENGTH, TG3_RDMA_RSRVCTRL_REG, TG3_RDMA_RSRVCTRL_REG2,
    TG3_RX_JMB_PROD_IDX_REG, TG3PCI_CLOCK_CTRL, TG3PCI_DEV_STATUS_CTRL, TG3PCI_DMA_RW_CTRL,
    TG3PCI_MEM_WIN_BASE_ADDR, TG3PCI_MISC_HOST_CTRL, TG3PCI_PCISTATE, TG3PCI_REG_BASE_ADDR,
    WDMAC_MODE, WDMAC_STATUS, bdinfo, clock_ctrl, cpmu, grc_lcl, grc_misc_cfg, grc_mode, hostcc,
    led_ctrl, mac_event, mac_mode, mac_status, mi, misc_host_ctrl, mode, msgint, pcie, pcistate,
    rdma_rsrv, rx_mode, sram, tx_mode,
};
use crate::rx::RxQueue;
use crate::status::StatusBlock;
use crate::tx::TxQueue;
use crate::wire::nvram as wn;
use crate::wire::rx::{DEF_RX_PENDING, RX_STD_DMA_SZ};
use crate::wire::stats::{self, Stats};
use crate::wire::tx::{DEF_TX_PENDING, TX_RING_SIZE, TxCaps, TxOffload, TxOpts};

/// Every bounded wait and fixed delay of the control path, with Linux's
/// values (a loop of `n` looks `d` apart is `Bound::new(n * d, d)`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `MI_COM_BUSY`: `PHY_BUSY_LOOPS` (5000) × 10 µs.
    pub mdio: Bound,
    /// `udelay(5)` after `MI_COM_BUSY` clears, before reading the data.
    pub mdio_settle: Duration,
    /// `udelay(80)` around turning MDIO auto-polling off and on.
    pub mi_autopoll: Duration,
    /// `BMCR_RESET`: 5000 × 10 µs (`tg3_bmcr_reset()`).
    pub bmcr_reset: Bound,
    /// `udelay(40)` after the PHY reset clears (and after forced-speed writes).
    pub bmcr_reset_settle: Duration,
    /// APE lock grant: 100 × 10 µs (`tg3_ape_lock()`).
    pub ape_lock: Bound,
    /// APE event slot: 20 ms in 10 µs steps (`tg3_ape_send_event()`).
    pub ape_event: Bound,
    /// `GRC_RX_CPU_DRIVER_EVENT` acknowledge: `TG3_FW_EVENT_TIMEOUT_USEC`
    /// (2500 µs) in 8 µs steps.
    pub fw_event_ack: Bound,
    /// The bootcode's `~MAGIC1`: 100000 × 10 µs (`tg3_poll_fw()`).
    pub bootcode: Bound,
    /// `mdelay(10)` more on a 57765 A0.
    pub bootcode_57765_a0: Duration,
    /// `SWARB_GNT1`: 8000 × 20 µs (`tg3_nvram_lock()`).
    pub nvram_lock: Bound,
    /// `NVRAM_CMD_DONE`: `NVRAM_CMD_TIMEOUT` (10000) × 10 µs (`usleep_range(10, 40)`).
    pub nvram_cmd: Bound,
    /// `udelay(10)` after `NVRAM_CMD_DONE`.
    pub nvram_cmd_settle: Duration,
    /// `EEPROM_ADDR_COMPLETE`: 1000 × 1 ms.
    pub eeprom: Bound,
    /// `msleep(1)` after resetting the EEPROM state machine (`tg3_nvram_init()`).
    pub eeprom_fsm_reset: Duration,
    /// `udelay(100)` after enabling SEEPROM access.
    pub seeprom_enable: Duration,
    /// A block's enable bit: `MAX_WAIT_CNT` (1000) × 100 µs (`tg3_stop_block()`),
    /// also `TX_MODE_ENABLE` in `tg3_abort_hw()`.
    pub stop_block: Bound,
    /// `HOSTCC_MODE_ENABLE` to clear, and `BUFMGR_MODE_ENABLE` to set: 2000 × 10 µs.
    pub hostcc_bufmgr: Bound,
    /// `udelay(120)` either side of the reset's configuration read-back.
    pub core_reset: Duration,
    /// "Wait for link training to complete": 5000 × 100 µs on a 5750 A0.
    pub link_training_5750_a0: Duration,
    /// `udelay(40)` after `MAC_MODE`, `WDMAC_MODE`, `RDMAC_MODE` writes and
    /// the MAC status clear.
    pub mac_mode_settle: Duration,
    /// `udelay(10)` after `MAC_RX_MODE`.
    pub rx_mode_settle: Duration,
    /// `udelay(100)` after `MAC_TX_MODE` and `GRC_LOCAL_CTRL`.
    pub tx_mode_settle: Duration,
    /// `TG3_GRC_LCLCTL_PWRSW_DELAY` (100 µs): GPIO power switching.
    pub pwrsw: Duration,
    /// `udelay(40)` around `TG3PCI_CLOCK_CTRL` changes (`tg3_switch_clocks()`).
    pub clock_switch: Duration,
    /// `udelay(50)` before `tg3_nvram_init()` in `tg3_get_invariants()`.
    pub invariants_settle: Duration,
    /// `BMSR_LSTATUS` in `tg3_setup_copper_phy()`: 100 × 40 µs.
    pub link_status: Bound,
    /// A non-zero `AUX_STAT`: 2000 × 10 µs.
    pub aux_stat: Bound,
    /// A sane `BMCR`: 200 × 10 µs.
    pub bmcr_sane: Bound,
    /// The link to drop in loopback before forcing speed: 1500 × 10 µs.
    pub forced_link_down: Bound,
    /// OTP command done: 100 × 10 µs (`tg3_issue_otp_command()`).
    pub otp: Bound,
    /// `tg3_timer()`'s once-a-second work.
    pub timer: Duration,
    /// `TG3_APE_HB_INTERVAL` (5 s; `tg3_poll()` sends at twice it).
    pub ape_heartbeat: Duration,
}

impl Timeouts {
    /// Linux's values.
    pub const LINUX: Self = Self {
        mdio: Bound::new(us(5000 * 10), us(10)),
        mdio_settle: us(5),
        mi_autopoll: us(80),
        bmcr_reset: Bound::new(us(5000 * 10), us(10)),
        bmcr_reset_settle: us(40),
        ape_lock: Bound::new(us(100 * 10), us(10)),
        ape_event: Bound::new(us(20_000), us(10)),
        fw_event_ack: Bound::new(us(2500), us(8)),
        bootcode: Bound::new(us(100_000 * 10), us(10)),
        bootcode_57765_a0: ms(10),
        nvram_lock: Bound::new(us(8000 * 20), us(20)),
        nvram_cmd: Bound::new(us(10_000 * 10), us(10)),
        nvram_cmd_settle: us(10),
        eeprom: Bound::new(ms(1000), ms(1)),
        eeprom_fsm_reset: ms(1),
        seeprom_enable: us(100),
        stop_block: Bound::new(us(1000 * 100), us(100)),
        hostcc_bufmgr: Bound::new(us(2000 * 10), us(10)),
        core_reset: us(120),
        link_training_5750_a0: us(5000 * 100),
        mac_mode_settle: us(40),
        rx_mode_settle: us(10),
        tx_mode_settle: us(100),
        pwrsw: us(100),
        clock_switch: us(40),
        invariants_settle: us(50),
        link_status: Bound::new(us(100 * 40), us(40)),
        aux_stat: Bound::new(us(2000 * 10), us(10)),
        bmcr_sane: Bound::new(us(200 * 10), us(10)),
        forced_link_down: Bound::new(us(1500 * 10), us(10)),
        otp: Bound::new(us(100 * 10), us(10)),
        timer: ms(1000),
        ape_heartbeat: ms(5000),
    };
}

/// How the function interrupts (`tg3_ints_init()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IrqMode {
    /// INTx: [`IrqHandle::take_irq`].
    Intx,
    /// One MSI vector: [`IrqHandle::take_msi`] (`MSGINT_MODE` enabled at `up`).
    Msi,
}

/// Everything the caller decides before attaching, filled with Linux's
/// defaults by [`Config::for_pci`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The function's identity.
    pub key: PciKey,
    /// The `tg3_pci_tbl` row's `driver_data`.
    pub quirks: Quirks,
    /// `PCI_FUNC(devfn) & 3` (`tp->pci_fn`); the 5717 class reads its own.
    pub func: u8,
    /// The interface MTU (`ETH_DATA_LEN`; the jumbo ring is not driven,
    /// so at most 1500).
    pub mtu: u32,
    /// `tp->rx_pending`: standard ring buffers the caller posts.
    pub rx_pending: u32,
    /// `tp->tx_pending`: send BDs that may be in flight.
    pub tx_pending: u32,
    /// The link wanted.
    pub link: LinkConfig,
    /// Interrupt coalescing (`None`: [`Coalesce::linux`] for the status mode).
    pub coalesce: Option<Coalesce>,
    /// INTx or MSI.
    pub irq: IrqMode,
    /// Wake-on-LAN armed at shutdown (`device_may_wakeup() && WOL_ENABLE`).
    pub wol: bool,
    /// Bounds and delays.
    pub timeouts: Timeouts,
}

impl Config {
    /// Linux's defaults for a function `tg3_pci_tbl` binds, `None` for one
    /// it does not. Read the key with `PciKey::read_from(&pci_config)`.
    #[must_use]
    pub fn for_pci(key: PciKey) -> Option<Self> {
        let quirks = quirks::quirks_for(key)?;
        Some(Self {
            key,
            quirks,
            func: 0,
            mtu: 1500,
            rx_pending: DEF_RX_PENDING,
            tx_pending: DEF_TX_PENDING,
            link: LinkConfig::LINUX,
            coalesce: None,
            irq: IrqMode::Intx,
            wol: false,
            timeouts: Timeouts::LINUX,
        })
    }
}

/// What the driver learned from the running chip at probe and since:
/// configuration space, the bootcode's settings in NIC SRAM, the NVRAM
/// part, the APE. Never mixed into [`Config`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Detected {
    /// Bus facts.
    pub bus: Bus,
    /// The bootcode and ASF firmware.
    pub fw: Firmware,
    /// The APE, when the bootcode enabled it (`TG3_FLAG_ENABLE_APE`).
    pub ape: Option<Ape>,
    /// The NVRAM part.
    pub nvram: Nvram,
    /// `tp->pci_fn`.
    pub pci_fn: u8,
    /// `tp->nic_sram_data_cfg`.
    pub nic_cfg: u32,
    /// `TG3_FLAG_EEPROM_WRITE_PROT`.
    pub eeprom_wp: bool,
    /// `TG3_FLAG_IS_NIC` (an add-in card, not LAN-on-motherboard).
    pub is_nic: bool,
    /// `TG3_FLAG_WOL_CAP`.
    pub wol_cap: bool,
    /// `TG3_FLAG_TAGGED_STATUS`.
    pub tagged: bool,
    /// `TG3_FLAG_CLKREQ_BUG`.
    pub clkreq_bug: bool,
    /// `TG3_FLAG_L1PLLPD_EN`.
    pub l1pllpd: bool,
    /// `TG3_FLAG_ASPM_WORKAROUND`, with `tp->pwrmgmt_thresh`.
    pub aspm_workaround: Option<u32>,
    /// `TG3_FLAG_5719_5720_RDMA_BUG`: the LSO read-DMA length workaround
    /// is on until 4 frames have gone out.
    pub rdma_bug: bool,
    /// `tp->pci_clock_ctrl`.
    pub pci_clock_ctrl: u32,
    /// `PCI_CACHE_LINE_SIZE` and `PCI_LATENCY_TIMER` at probe (restored
    /// after a reset on conventional PCI).
    pub cacheline_latency: (u8, u8),
    /// The PHY id the bootcode recorded (`NIC_SRAM_DATA_PHY_ID`), or
    /// [`phy::id::INVALID`].
    pub eeprom_phy_id: u32,
    /// The bootcode says the PHY is a SerDes.
    pub eeprom_serdes: bool,
    /// The PHY flags the bootcode's configuration sets.
    pub phy_flags: PhyFlags,
}

/// Where the controller is in its lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Attached; nothing written.
    New,
    /// [`Controller::probe`] ran: the chip is identified, its bootcode
    /// configuration read, the PHY probed.
    Probed,
    /// [`Controller::reset`] ran (`tg3_halt()`): engines stopped, chip reset.
    Halted,
    /// [`Controller::up`] ran: rings live, interrupts on.
    Up,
    /// [`Controller::down`] ran.
    Down,
    /// A sequence failed part-way; reset before use.
    Failed,
}

hw::staged! {
    State {
        New => Attached,
        Probed => Handoff,
        Halted => Reset,
        Up => Running,
        Down => Stopped,
        Failed => Failed,
    }
}

/// What [`Controller::check_link`] saw change.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkEvent {
    /// Nothing changed.
    NoChange,
    /// The link came up.
    Up {
        /// Speed.
        speed: Option<Speed>,
        /// Duplex.
        duplex: Option<Duplex>,
        /// PAUSE in effect.
        flowctrl: FcMode,
    },
    /// The link went down.
    Down,
}

/// The receive filter (`__tg3_set_rx_mode()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RxFilter {
    /// `IFF_PROMISC`.
    pub promisc: bool,
    /// `IFF_ALLMULTI`.
    pub allmulti: bool,
    /// The multicast hash ([`mac::mc_hash`]); all zero rejects multicast.
    pub mc_hash: [u32; 4],
}

/// The driver half of one Tigon3 function.
pub struct Controller<M> {
    regs: M,
    ape_regs: Option<M>,
    cfg: Config,
    chip: Chip,
    det: Detected,
    phy: Option<Phy>,
    modes: Modes,
    coalesce: Coalesce,
    link: Link,
    mac: [u8; 6],
    filter: RxFilter,
    state: State,
    heartbeat_at: Option<Instant>,
}

/// The control-path context over a controller's disjoint fields (so the
/// shadows in `det`/`modes`/`phy` stay writable while it lives).
macro_rules! hw {
    ($s:ident, $hal:expr) => {
        Hw::new(
            $hal,
            &$s.regs,
            if $s.det.ape.is_some() {
                $s.ape_regs.as_ref()
            } else {
                None
            },
            &$s.cfg.timeouts,
        )
    };
}

/// The register handle a probe reads first.
fn chip_of<M: Mmio>(regs: &M, device: u16) -> Result<(Chip, bool)> {
    let misc = regs.read(TG3PCI_MISC_HOST_CTRL);
    if misc == u32::MAX {
        return Err(Error::Gone);
    }
    let (rev, alt) = chip::detect(misc, device, |off| regs.read32(usize::from(off)));
    if rev.0 == u32::MAX {
        return Err(Error::Gone);
    }
    Ok((Chip::resolve(rev)?, alt))
}

impl<M: Mmio> Controller<M> {
    /// Attach (`tg3_init_one()` up to `tg3_detect_asic_rev()`): read the
    /// chip revision from `TG3PCI_MISC_HOST_CTRL`'s BAR0 mirror (and the
    /// product-id register it points at); write nothing. `ape` is BAR2,
    /// needed when the bootcode enables the APE.
    pub fn new(regs: M, ape: Option<M>, cfg: Config) -> Result<Self> {
        let (chip, _alt) = chip_of(&regs, cfg.key.id.device)?;
        if cfg.mtu < 60 || cfg.mtu > 1500 {
            return Err(Invalid::Mtu(cfg.mtu).into());
        }
        if cfg.rx_pending == 0 || cfg.rx_pending >= chip.rings.std {
            return Err(Invalid::Pending(cfg.rx_pending).into());
        }
        if cfg.tx_pending <= crate::wire::tx::STOP_THRESHOLD || cfg.tx_pending >= TX_RING_SIZE {
            return Err(Invalid::Pending(cfg.tx_pending).into());
        }
        if cfg.coalesce.is_some_and(|c| !c.valid()) {
            return Err(Invalid::Coalesce.into());
        }
        Ok(Self {
            regs,
            ape_regs: ape,
            cfg,
            chip,
            det: Detected {
                eeprom_phy_id: phy::id::INVALID,
                pci_fn: cfg.func & 3,
                ..Detected::default()
            },
            phy: None,
            modes: Modes {
                misc_host_ctrl: mac::MISC_HOST_CTRL_INIT,
                grc_mode: mac::GRC_MODE_INIT,
                mi_mode: chip.mi_mode(),
                ..Modes::default()
            },
            coalesce: Coalesce::linux(false),
            link: Link::default(),
            mac: [0; 6],
            filter: RxFilter::default(),
            state: State::New,
            heartbeat_at: None,
        })
    }

    // ------------------------------------------------------------------
    // Accessors
    // ------------------------------------------------------------------

    /// The configuration.
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The resolved chip.
    pub const fn chip(&self) -> &Chip {
        &self.chip
    }
    /// What the driver detected.
    pub const fn detected(&self) -> &Detected {
        &self.det
    }
    /// The PHY, once probed.
    pub const fn phy(&self) -> Option<&Phy> {
        self.phy.as_ref()
    }
    /// The register shadows.
    pub const fn modes(&self) -> &Modes {
        &self.modes
    }
    /// The link as last set up.
    pub const fn link(&self) -> &Link {
        &self.link
    }
    /// The lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// The station address in use.
    pub const fn mac_addr(&self) -> [u8; 6] {
        self.mac
    }
    /// The receive filter.
    pub const fn rx_filter(&self) -> RxFilter {
        self.filter
    }
    /// The register handle.
    pub const fn mmio(&self) -> &M {
        &self.regs
    }
    /// The transmit rules of this chip at the configured MTU.
    pub const fn tx_caps(&self) -> TxCaps {
        self.chip.tx_caps(self.cfg.mtu)
    }
    /// [`TxOpts::new`] for this chip.
    pub fn tx_opts(
        &self,
        offload: TxOffload,
        vlan: Option<u16>,
        len: u32,
    ) -> Result<TxOpts, Invalid> {
        TxOpts::new(&self.tx_caps(), offload, vlan, len)
    }
    /// A second handle on BAR0 (for a [`TxQueue`] or [`RxQueue`]).
    pub fn mmio_handle(&self) -> M
    where
        M: Clone,
    {
        self.regs.clone()
    }
    /// The interrupt context's handle.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle::new(
            self.regs.clone(),
            self.modes.misc_host_ctrl,
            self.det.tagged,
            matches!(self.cfg.irq, IrqMode::Msi) && self.chip.one_shot_msi(),
        )
    }
    /// A send ring over `buf` for this controller.
    pub fn tx_queue<D: DmaBuffer>(&self, buf: D) -> Result<TxQueue<D, M>>
    where
        M: Clone,
    {
        TxQueue::new(buf, self.regs.clone(), self.tx_caps(), self.cfg.tx_pending)
    }
    /// A receive queue over `std` and `ret` for this controller.
    pub fn rx_queue<D: DmaBuffer>(&self, std: D, ret: D) -> Result<RxQueue<D, M>>
    where
        M: Clone,
    {
        RxQueue::new(
            std,
            ret,
            self.regs.clone(),
            self.chip.rings,
            self.chip.rx_std_max_post(),
        )
    }

    fn fail<H: Diag + ?Sized, R>(&mut self, hal: &H, r: Result<R>) -> Result<R> {
        if r.is_err() {
            lifecycle::enter(hal, &mut self.state, State::Failed);
        }
        r
    }

    fn need_probe(&self) -> Result<Phy> {
        self.phy.ok_or(Error::Invalid(Invalid::NotProbed))
    }

    // ------------------------------------------------------------------
    // attach: configuration space
    // ------------------------------------------------------------------

    /// What `tg3_get_invariants()` does to configuration space: clear
    /// `PCI_COMMAND_INVALIDATE`, write `MISC_HOST_CTRL` (swap, indirect
    /// access, the PCI interrupt masked, the revision bits), find PCI
    /// Express and its `CLKREQ` (the 5784/5761/57780 A0-A1 `CLKREQ_BUG`,
    /// the 5717 A0 `L1PLLPD_EN`), and keep the cache-line size and
    /// latency timer for after a reset.
    pub fn init_pci<C: PciConfig + ?Sized>(&mut self, pci: &C) -> Result<()> {
        let cmd = pci.read16(PCI_COMMAND);
        if cmd == u16::MAX {
            return Err(Error::Gone);
        }
        // linux: "Force memory write invalidate off."
        pci.write16(PCI_COMMAND, cmd & !0x0010);
        let misc = pci.read32(0x68);
        self.modes.misc_host_ctrl |= misc & misc_host_ctrl::CHIPREV;
        pci.write32(0x68, self.modes.misc_host_ctrl);
        self.det.bus.pcie = false;
        if let Some(exp) = ExpCap::find(pci) {
            self.det.bus.pcie = true;
            let lnk = exp.lnkctl(pci);
            if lnk.is_set(hw::pci::pcie::Lnkctl::CLKREQ_EN) {
                self.det.clkreq_bug = self.chip.is(Asic::A5784)
                    || self.chip.is(Asic::A5761)
                    || self.chip.rev == ChipRevId::CHIPREV_ID_57780_A0
                    || self.chip.rev == ChipRevId::CHIPREV_ID_57780_A1;
            } else if self.chip.rev == ChipRevId::CHIPREV_ID_5717_A0 {
                self.det.l1pllpd = true;
            }
        }
        let st = pci.read32(0x70);
        self.det.bus.high_speed = st & pcistate::BUS_SPEED_HIGH != 0;
        self.det.cacheline_latency = (pci.read8(0x0c), pci.read8(0x0d));
        Ok(())
    }

    // ------------------------------------------------------------------
    // handoff: what the bootcode configured, the NVRAM, the PHY
    // ------------------------------------------------------------------

    /// The register half of `tg3_get_invariants()` and the rest of
    /// `tg3_init_one()`'s hardware work: enable the memory arbiter; the
    /// 5717-class function number; the bootcode's configuration in NIC
    /// SRAM (`tg3_get_eeprom_hw_cfg()`: PHY id and type, LEDs, ASF, APE,
    /// Wake-on-LAN, write protection); the APE windows and locks; GPIO
    /// power (`tg3_pwrsrc_switch_to_vmain()`); the PHY flags of the
    /// family; `GRC_MODE` and clocks; NVRAM (`tg3_nvram_init()`); tagged
    /// status (not on a 5788); the PHY (`tg3_phy_probe()`); a halt if
    /// UNDI or EFI left the chip running; and `TG3PCI_DMA_RW_CTRL`.
    /// Call [`init_pci`](Self::init_pci) first.
    pub async fn probe<H: Sleep + Diag + ?Sized, C: PciConfig + ?Sized>(
        &mut self,
        hal: &H,
        pci: &C,
    ) -> Result<()> {
        let r = self.probe_inner(hal, pci).await;
        if r.is_ok() {
            lifecycle::enter(hal, &mut self.state, State::Probed);
        }
        self.fail(hal, r)
    }

    async fn probe_inner<H: Sleep + Diag + ?Sized, C: PciConfig + ?Sized>(
        &mut self,
        hal: &H,
        pci: &C,
    ) -> Result<()> {
        let chip = self.chip;
        {
            let hw = hw!(self, hal);
            hw.present()?;
            // "The memory arbiter has to be enabled in order for SRAM
            // accesses to succeed."
            hw.rmw(MEMARB_MODE, 0, mode::ENABLE);
            if chip.is(Asic::A5717) || chip.is(Asic::A5719) || chip.is(Asic::A5720) {
                let mut v = hw.read_mem_checked(sram::CPMU_STATUS)?;
                if v & sram::CPMUSTAT_SIG_MSK != sram::CPMUSTAT_SIG {
                    v = hw.r(TG3_CPMU_STATUS);
                }
                self.det.pci_fn = if chip.is(Asic::A5717) {
                    u8::from(v & cpmu::STATUS_FMSK_5717 != 0)
                } else {
                    ((v & cpmu::STATUS_FMSK_5719) >> cpmu::STATUS_FSHFT_5719) as u8
                };
            }
        }
        self.eeprom_hw_cfg(hal)?;
        if self.det.ape.is_some() {
            if self.ape_regs.is_none() {
                return Err(Invalid::NoApeWindow.into());
            }
            let st = pci.read32(0x70);
            pci.write32(0x70, st | pcistate::ALLOW_APE);
            let hw = hw!(self, hal);
            if let Some(a) = self.det.ape.as_ref() {
                ape::lock_init(&hw, a);
            }
        }
        // linux: tp->grc_local_ctrl
        let uart_5762 = if chip.is(Asic::A5762) {
            self.regs.read(GRC_LOCAL_CTRL)
        } else {
            0
        };
        self.modes.grc_local_ctrl = mac::grc_local_ctrl(
            &chip,
            self.cfg.key.id.device,
            self.det.eeprom_wp,
            self.det.is_nic,
            uart_5762,
        );
        // linux: tg3_pwrsrc_switch_to_vmain()'s -EIO (the APE GPIO lock
        // not granted) is ignored by tg3_get_invariants().
        match self.switch_to_vmain(hal).await {
            Err(Error::Gone) => return Err(Error::Gone),
            r => hw::ignore(hal, Wait::ApeLock, r),
        }

        let mut flags = self.det.phy_flags;
        if (chip.is(Asic::A5705)
            && chip.rev != ChipRevId::CHIPREV_ID_5705_A0
            && chip.rev != ChipRevId::CHIPREV_ID_5705_A1)
            || flags.intersects(PhyFlags::ANY_SERDES)
        {
            flags = flags.with(PhyFlags::NO_ETH_WIRE_SPEED);
        }
        if chip.has(Class::PLUS_5705)
            && !chip.is(Asic::A5785)
            && !chip.is(Asic::A57780)
            && !chip.has(Class::PLUS_57765)
        {
            if chip.is(Asic::A5755)
                || chip.is(Asic::A5787)
                || chip.is(Asic::A5784)
                || chip.is(Asic::A5761)
            {
                let d = self.cfg.key.id.device;
                if d != quirks::dev::TIGON3_5756 && d != quirks::dev::TIGON3_5722 {
                    flags = flags.with(PhyFlags::JITTER_BUG);
                }
                if d == quirks::dev::TIGON3_5755M {
                    flags = flags.with(PhyFlags::ADJUST_TRIM);
                }
            } else {
                flags = flags.with(PhyFlags::BER_BUG);
            }
        }
        let otp = if chip.is(Asic::A5784) && !chip.cpmu_5784_ax {
            match self.read_otp_phycfg(hal).await? {
                0 => crate::regs::otp::DEFAULT,
                v => v,
            }
        } else {
            0
        };
        self.modes.coalesce_mode = mac::coalesce_mode(&chip, false);
        if chip.stats_attn {
            self.modes.grc_mode |= grc_mode::IRQ_ON_FLOW_ATTN;
        }
        // linux: tg3_mdio_init(): the PHY address.
        let mut phy_addr = 1u8;
        if chip.has(Class::PLUS_5717) {
            phy_addr = self.det.pci_fn + 1;
            let serdes = if chip.rev == ChipRevId::CHIPREV_ID_5717_A0 {
                self.regs.read(TG3_CPMU_PHY_STRAP) & cpmu::PHY_STRAP_IS_SERDES != 0
            } else {
                self.regs.read(SG_DIG_STATUS) & 0x100 != 0
            };
            if serdes {
                phy_addr += 7;
            }
        }
        {
            // linux: "Initialize data/descriptor byte/word swapping."
            let hw = hw!(self, hal);
            let cur = hw.r(GRC_MODE);
            hw.w(
                GRC_MODE,
                mac::grc_mode_keep(&chip, cur) | self.modes.grc_mode,
            );
        }
        self.switch_clocks(hal).await;
        {
            let hw = hw!(self, hal);
            hw.w(TG3PCI_MEM_WIN_BASE_ADDR, 0);
            hw.w(TG3PCI_REG_BASE_ADDR, 0);
            hw.delay(hw.t.invariants_settle).await;
            self.det.nvram = nvram::init(&hw, &chip).await?;
            let board = hw.r(GRC_MISC_CFG) & grc_misc_cfg::BOARD_ID_MASK;
            self.det.bus.is_5788 = chip.is(Asic::A5705)
                && (board == grc_misc_cfg::BOARD_ID_5788 || board == grc_misc_cfg::BOARD_ID_5788M);
        }
        self.det.tagged = !self.det.bus.is_5788 && !chip.is(Asic::A5700);
        self.modes.coalesce_mode = mac::coalesce_mode(&chip, self.det.tagged);
        if self.det.tagged {
            self.modes.misc_host_ctrl |= misc_host_ctrl::TAGGED_STATUS;
            pci.write32(0x68, self.modes.misc_host_ctrl);
        }
        self.coalesce = self
            .cfg
            .coalesce
            .unwrap_or(Coalesce::linux(self.det.tagged));
        self.modes.mac_mode = if self.det.ape.is_some() {
            mac_mode::APE_TX_EN | mac_mode::APE_RX_EN
        } else {
            0
        };
        if quirks::ten_100_only(
            self.cfg.quirks,
            chip.is(Asic::A5705),
            flags.contains(PhyFlags::IS_FET),
        ) {
            flags = flags.with(PhyFlags::TEN_100_ONLY);
        }
        let lock = Lock::phy(self.det.pci_fn);
        self.phy = Some(Phy {
            addr: phy_addr,
            id: phy::id::INVALID,
            flags,
            mi_mode: self.modes.mi_mode,
            lock,
            otp,
            setlpicnt: 0,
        });
        self.phy_probe(hal).await?;
        if let Some(thresh) = self.det.aspm_workaround.as_mut() {
            *thresh = self.regs.read(PCIE_PWR_MGMT_THRESH) & pcie::PWR_MGMT_L1_THRESH_MSK;
        }
        // linux: tg3_init_one(): "Reset chip in case UNDI or EFI driver
        // did not shutdown DMA self test will enable WDMAC and we'll see
        // (spurious) pending DMA on the PCI bus at that point."
        let running = self.regs.read(HOSTCC_MODE) & hostcc::ENABLE != 0
            || self.regs.read(WDMAC_MODE) & mode::ENABLE != 0;
        if running {
            self.regs.write(MEMARB_MODE, mode::ENABLE);
            self.halt(hal, pci, ResetKind::Shutdown).await?;
        }
        // linux: tg3_test_dma(): the DMA control word (no test on these parts).
        self.modes.dma_rwctrl = mac::dma_rwctrl(&chip, &self.det.bus);
        if !chip.has(Class::PLUS_57765) {
            self.regs.write(TG3PCI_DMA_RW_CTRL, self.modes.dma_rwctrl);
        }
        // A device that left part-way gives all-ones reads somewhere above.
        hw!(self, hal).present()?;
        log!(
            hal,
            Info,
            "{} rev {:#x}, PHY {:#010x} at {}, {}{}NVRAM {} KiB",
            chip.info.name,
            chip.rev.0,
            self.phy.map_or(0, |p| p.id),
            phy_addr,
            if self.det.ape.is_some() { "APE, " } else { "" },
            if self.det.fw.asf { "ASF, " } else { "" },
            self.det.nvram.size / 1024
        );
        Ok(())
    }

    /// `tg3_get_eeprom_hw_cfg()`.
    fn eeprom_hw_cfg<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let chip = self.chip;
        let hw = hw!(self, hal);
        self.det.eeprom_phy_id = phy::id::INVALID;
        self.modes.led_ctrl = led_ctrl::MODE_PHY_1;
        self.det.eeprom_wp = true;
        self.det.wol_cap = true;
        let sig = hw.read_mem_checked(sram::DATA_SIG)?;
        if sig != sram::DATA_SIG_MAGIC {
            return Ok(());
        }
        let nic_cfg = hw.read_mem_checked(sram::DATA_CFG)?;
        self.det.nic_cfg = nic_cfg;
        let ver = hw.read_mem_checked(sram::DATA_VER)? >> sram::DATA_VER_SHIFT;
        let cfg2 = if ver > 0 && ver < 0x100 {
            hw.read_mem_checked(sram::DATA_CFG_2)?
        } else {
            0
        };
        let cfg5 = if chip.is(Asic::A5717) || chip.is(Asic::A5719) || chip.is(Asic::A5720) {
            hw.read_mem_checked(sram::DATA_CFG_5)?
        } else {
            0
        };
        self.det.eeprom_serdes = nic_cfg & sram::cfg::PHY_TYPE_MASK == sram::cfg::PHY_TYPE_FIBER;
        let id = hw.read_mem_checked(sram::DATA_PHY_ID)?;
        self.det.eeprom_phy_id = phy::id_from_sram(id);
        let mut flags = PhyFlags::NONE;
        if self.det.eeprom_serdes {
            flags = flags.with(PhyFlags::MII_SERDES);
        }
        let led = if chip.has(Class::PLUS_5750) {
            cfg2 & (sram::cfg::LED_MODE_MASK | sram::cfg::SHASTA_EXT_LED_MODE_MASK)
        } else {
            nic_cfg & sram::cfg::LED_MODE_MASK
        };
        self.modes.led_ctrl = match led {
            sram::cfg::LED_MODE_PHY_2 => led_ctrl::MODE_PHY_2,
            sram::cfg::LED_MODE_MAC => led_ctrl::MODE_MAC,
            sram::cfg::SHASTA_EXT_LED_SHARED => {
                let mut v = led_ctrl::MODE_SHARED;
                if chip.rev != ChipRevId::CHIPREV_ID_5750_A0
                    && chip.rev != ChipRevId::CHIPREV_ID_5750_A1
                {
                    v |= led_ctrl::MODE_PHY_1 | led_ctrl::MODE_PHY_2;
                }
                if chip.has(Class::PLUS_5717) || chip.is(Asic::A5762) {
                    v |= led_ctrl::BLINK_RATE_OVERRIDE | led_ctrl::BLINK_RATE_MASK;
                }
                v
            }
            sram::cfg::SHASTA_EXT_LED_MAC => led_ctrl::MODE_SHASTA_MAC,
            sram::cfg::SHASTA_EXT_LED_COMBO => {
                let mut v = led_ctrl::MODE_COMBO;
                if chip.rev != ChipRevId::CHIPREV_ID_5750_A0 {
                    v |= led_ctrl::MODE_PHY_1 | led_ctrl::MODE_PHY_2;
                }
                v
            }
            _ => led_ctrl::MODE_PHY_1,
        };
        if chip.cpmu_5784_ax {
            self.modes.led_ctrl = led_ctrl::MODE_PHY_1;
        }
        if nic_cfg & sram::cfg::EEPROM_WP != 0 {
            self.det.eeprom_wp = true;
            let sub = self.cfg.key.subsystem;
            if sub.vendor == quirks::vendor_ids::ARIMA
                && (sub.device == 0x205a || sub.device == 0x2063)
            {
                self.det.eeprom_wp = false;
            }
        } else {
            self.det.eeprom_wp = false;
            self.det.is_nic = true;
        }
        if nic_cfg & sram::cfg::ASF_ENABLE != 0 {
            self.det.fw.asf = true;
            self.det.fw.new_handshake = chip.has(Class::PLUS_5750);
        }
        if nic_cfg & sram::cfg::APE_ENABLE != 0 && chip.has(Class::PLUS_5750) {
            self.det.ape = Some(Ape {
                locks: chip.info.ape_locks,
                pci_fn: self.det.pci_fn,
                heartbeat: 0,
            });
        }
        if flags.intersects(PhyFlags::ANY_SERDES) && nic_cfg & sram::cfg::FIBER_WOL == 0 {
            self.det.wol_cap = false;
        }
        if cfg2 & (1 << 17) != 0 {
            flags = flags.with(PhyFlags::CAPACITIVE_COUPLING);
        }
        if cfg2 & (1 << 18) != 0 {
            flags = flags.with(PhyFlags::SERDES_PREEMPHASIS);
        }
        if (chip.has(Class::PLUS_57765) || (chip.is(Asic::A5784) && !chip.cpmu_5784_ax))
            && cfg2 & sram::cfg::CFG_2_APD_EN != 0
        {
            flags = flags.with(PhyFlags::ENABLE_APD);
        }
        if self.det.bus.pcie {
            let cfg3 = hw.read_mem_checked(sram::DATA_CFG_3)?;
            if !chip.is(Asic::A5785)
                && !chip.has(Class::PLUS_57765)
                && cfg3 & sram::cfg::CFG_3_ASPM_DEBOUNCE != 0
            {
                self.det.aspm_workaround = Some(0);
            }
            if cfg3 & sram::cfg::CFG_3_LNK_FLAP_AVOID != 0 {
                flags = flags.with(PhyFlags::KEEP_LINK_ON_PWRDN);
            }
            if cfg3 & sram::cfg::CFG_3_1G_ON_VAUX_OK != 0 {
                flags = flags.with(PhyFlags::G1_ON_VAUX_OK);
            }
        }
        if cfg5 & sram::cfg::CFG_5_DISABLE_1G_HALF_ADV != 0 {
            flags = flags.with(PhyFlags::DISABLE_1G_HD_ADV);
        }
        self.det.phy_flags = flags;
        Ok(())
    }

    /// `tg3_pwrsrc_switch_to_vmain()`: on an add-in card, drive the GPIOs
    /// to main power (5717/5719/5720 under the APE GPIO lock, announcing
    /// the driver through `tg3_set_function_status()`).
    async fn switch_to_vmain<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        if !self.det.is_nic {
            return Ok(());
        }
        let chip = self.chip;
        let hw = hw!(self, hal);
        let grc = self.modes.grc_local_ctrl;
        if chip.is(Asic::A5717) || chip.is(Asic::A5719) || chip.is(Asic::A5720) {
            let a = self.det.ape;
            ape::lock(&hw, a.as_ref(), Lock::Gpio).await?;
            // linux: tg3_set_function_status(tp, TG3_GPIO_MSG_DRVR_PRES)
            let shift = crate::regs::ape::GPIO_MSG_SHIFT + 4 * u32::from(self.det.pci_fn);
            let on_ape = chip.is(Asic::A5717) || chip.is(Asic::A5719);
            let status = match (on_ape, hw.ape) {
                (true, Some(regs)) => regs.read(TG3_APE_GPIO_MSG),
                (true, None) => 0,
                (false, _) => hw.r(TG3_CPMU_DRV_STATUS),
            };
            let status = (status & !(crate::regs::ape::GPIO_MSG_MASK << shift))
                | (crate::regs::ape::GPIO_MSG_DRVR_PRES << shift);
            match (on_ape, hw.ape) {
                (true, Some(regs)) => regs.write(TG3_APE_GPIO_MSG, status),
                (true, None) => {}
                (false, _) => hw.w(TG3_CPMU_DRV_STATUS, status),
            }
            hw.wf_wait(GRC_LOCAL_CTRL, grc, hw.t.pwrsw).await;
            ape::unlock(&hw, a.as_ref(), Lock::Gpio);
        } else {
            hw.wf_wait(GRC_LOCAL_CTRL, grc, hw.t.pwrsw).await;
        }
        Ok(())
    }

    /// `tg3_switch_clocks()` (parts without a CPMU).
    async fn switch_clocks<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) {
        if self.chip.has(Class::CPMU_PRESENT) || self.chip.has(Class::CLASS_5780) {
            return;
        }
        let hw = hw!(self, hal);
        let orig = hw.r(TG3PCI_CLOCK_CTRL);
        let clock = orig & (clock_ctrl::FORCE_CLKRUN | clock_ctrl::CLKRUN_OENABLE | 0x1f);
        if self.chip.has(Class::PLUS_5705) {
            if orig & clock_ctrl::CORE_625 != 0 {
                hw.wf_wait(
                    TG3PCI_CLOCK_CTRL,
                    clock | clock_ctrl::CORE_625,
                    hw.t.clock_switch,
                )
                .await;
            }
        } else if orig & clock_ctrl::CORE_44MHZ != 0 {
            hw.wf_wait(
                TG3PCI_CLOCK_CTRL,
                clock | clock_ctrl::CORE_44MHZ | clock_ctrl::ALTCLK,
                hw.t.clock_switch,
            )
            .await;
            hw.wf_wait(
                TG3PCI_CLOCK_CTRL,
                clock | clock_ctrl::ALTCLK,
                hw.t.clock_switch,
            )
            .await;
        }
        hw.wf_wait(TG3PCI_CLOCK_CTRL, clock, hw.t.clock_switch)
            .await;
        self.det.pci_clock_ctrl = clock;
    }

    /// `tg3_read_otp_phycfg()`: the 5784's PHY trims, two OTP reads
    /// straddling a dword (0 when a command does not finish).
    async fn read_otp_phycfg<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<u32> {
        let hw = hw!(self, hal);
        hw.w(OTP_MODE, crate::regs::otp::MODE_OTP_THRU_GRC);
        let cmd = async |c: u32| -> Result<bool> {
            hw.w(OTP_CTRL, c | crate::regs::otp::CTRL_CMD_START);
            hw.w(OTP_CTRL, c);
            match wait::field(
                hw.hal,
                Wait::PhyStep,
                hw.regs,
                OTP_STATUS,
                hw::bits::Field::bit(0),
                1,
                hw.t.otp,
            )
            .await
            {
                Ok(_) => Ok(true),
                Err(wait::Waited::Gone { .. }) => Err(Error::Gone),
                Err(_) => Ok(false),
            }
        };
        if !cmd(crate::regs::otp::CTRL_CMD_INIT).await? {
            return Ok(0);
        }
        hw.w(OTP_ADDRESS, crate::regs::otp::ADDRESS_MAGIC1);
        if !cmd(crate::regs::otp::CTRL_CMD_READ).await? {
            return Ok(0);
        }
        let top = hw.r(OTP_READ_DATA);
        hw.w(OTP_ADDRESS, crate::regs::otp::ADDRESS_MAGIC2);
        if !cmd(crate::regs::otp::CTRL_CMD_READ).await? {
            return Ok(0);
        }
        let bottom = hw.r(OTP_READ_DATA);
        Ok(((top & 0xffff) << 16) | (bottom >> 16))
    }

    /// `tg3_phy_probe()`.
    async fn phy_probe<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let chip = self.chip;
        let mut phy = self.need_probe()?;
        let a = self.det.ape;
        let asf = self.det.fw.asf;
        if !asf
            && !phy.flags.intersects(PhyFlags::ANY_SERDES)
            && !phy.flags.contains(PhyFlags::TEN_100_ONLY)
        {
            phy.flags = phy
                .flags
                .without(PhyFlags::G1_ON_VAUX_OK)
                .without(PhyFlags::KEEP_LINK_ON_PWRDN);
        }
        let hw = hw!(self, hal);
        // "Reading the PHY ID register can conflict with ASF firmware
        // access to the PHY hardware."
        let hw_id = if asf || a.is_some() {
            None
        } else {
            let id1 = phy.read(&hw, a.as_ref(), MII_PHYSID1).await;
            let id2 = phy.read(&hw, a.as_ref(), MII_PHYSID2).await;
            match (id1, id2) {
                (Err(Error::Gone), _) | (_, Err(Error::Gone)) => return Err(Error::Gone),
                (Ok(i1), Ok(i2)) => Some(phy::compose_id(i1, i2)),
                _ => None,
            }
        };
        match hw_id {
            Some(id) if phy::known(id & phy::id::MASK) => {
                phy.id = id;
                if id & phy::id::MASK == phy::id::BCM8002 {
                    phy.flags = phy.flags.with(PhyFlags::PHY_SERDES);
                }
            }
            _ => {
                if self.det.eeprom_phy_id == phy::id::INVALID {
                    let Some(id) = quirks::phy_id_by_subsys(self.cfg.key.subsystem) else {
                        return Err(Unsupported::NoPhy.into());
                    };
                    phy.id = id;
                    if id == 0 || id == phy::id::BCM8002 {
                        phy.flags = phy.flags.with(PhyFlags::PHY_SERDES);
                    }
                } else {
                    phy.id = self.det.eeprom_phy_id;
                }
            }
        }
        if phy.flags.intersects(PhyFlags::ANY_SERDES) {
            return Err(Unsupported::Serdes.into());
        }
        if chip.eee {
            phy.flags = phy.flags.with(PhyFlags::EEE_CAP);
        }
        self.phy = Some(phy);
        let link = self.cfg.link;
        if !phy.flags.contains(PhyFlags::KEEP_LINK_ON_PWRDN) && a.is_none() && !asf {
            phy.read(&hw, None, MII_BMSR).await?;
            let bmsr = phy.read(&hw, None, MII_BMSR).await?;
            if bmsr & BMSR_LSTATUS == 0 {
                phy.reset(&hw, None, &chip).await?;
                phy.set_wirespeed(&hw, None).await?;
                if phy.an_config_ok(&hw, None, &link, false).await?.is_none() {
                    phy.autoneg_cfg(&hw, None, &chip, link.advertising, link.flowctrl, link.eee)
                        .await?;
                    phy.write(
                        &hw,
                        None,
                        MII_BMCR,
                        BMCR_ANENABLE | eth::mii::BMCR_ANRESTART,
                    )
                    .await?;
                }
            }
        }
        Ok(())
    }

    // ------------------------------------------------------------------
    // MAC address
    // ------------------------------------------------------------------

    /// `tg3_get_device_address()` without the platform lookup: the address
    /// the bootcode left in the NIC SRAM mailbox (signature `0x484b`),
    /// else the NVRAM image (at `0x7c`, or per function on the 5717
    /// class), else `MAC_ADDR_0`. `None` when none is a valid unicast
    /// address (Linux then picks a random one; so does the caller, and
    /// passes it to [`set_mac_addr`](Self::set_mac_addr)). Linux treats
    /// `00:10:18:00:00:00` as "ask the platform"; it is returned here.
    pub async fn read_mac_addr<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
    ) -> Result<Option<[u8; 6]>> {
        let hw = hw!(self, hal);
        // "First try to get it from MAC address mailbox."
        let hi = hw.read_mem_checked(sram::MAC_ADDR_HIGH_MBOX)?;
        if hi >> 16 == sram::MAC_ADDR_SIG {
            let lo = hw.read_mem_checked(sram::MAC_ADDR_LOW_MBOX)?;
            // "Some old bootcode may report a 0 MAC address in SRAM"
            if let Some(addr) = wn::mac_from_mailbox(hi, lo).filter(|a| eth::MacAddr(*a).is_valid())
            {
                hw.present()?;
                return Ok(Some(addr));
            }
        }
        let n = &self.det.nvram;
        let off = wn::mac_offset(self.chip.has(Class::PLUS_5717), self.det.pci_fn);
        let from_nvram = if n.absent() {
            None
        } else {
            match (
                nvram::read(&hw, n, off).await,
                nvram::read(&hw, n, off + 4).await,
            ) {
                (Ok(h), Ok(l)) => Some(wn::mac_from_nvram(h, l)),
                (Err(Error::Gone), _) | (_, Err(Error::Gone)) => return Err(Error::Gone),
                _ => None,
            }
        };
        let addr = match from_nvram {
            Some(a) => a,
            None => wn::mac_from_regs(hw.r(MAC_ADDR_HIGH), hw.r(MAC_ADDR_LOW)),
        };
        // A device that left part-way through gives a mix of real and
        // all-ones words: confirm it is still here.
        hw.present()?;
        Ok(eth::MacAddr(addr).is_valid().then_some(addr))
    }

    /// Remember `addr` and program it (`__tg3_set_mac_addr()`): all four
    /// address slots and the transmit backoff seed.
    pub fn set_mac_addr(&mut self, addr: [u8; 6]) {
        self.mac = addr;
        self.write_mac();
    }

    fn write_mac(&self) {
        let (h, l) = wn::mac_words(&self.mac);
        for i in 0..4 {
            self.regs.write(MAC_ADDR_HIGH.at(i, 8), h);
            self.regs.write(MAC_ADDR_LOW.at(i, 8), l);
        }
        self.regs
            .write(MAC_TX_BACKOFF_SEED, wn::backoff_seed(&self.mac));
    }

    // ------------------------------------------------------------------
    // reset
    // ------------------------------------------------------------------

    /// `tg3_halt()`: pause ASF firmware, post the pre-reset signature,
    /// stop every engine (`tg3_abort_hw()`, failures ignored as Linux
    /// does), reset the chip (`tg3_chip_reset()`), restore the station
    /// address, post the post-reset signatures. The rings' memory is the
    /// caller's to reset (`up` does).
    pub async fn reset<H: Sleep + Diag + ?Sized, C: PciConfig + ?Sized>(
        &mut self,
        hal: &H,
        pci: &C,
        kind: ResetKind,
    ) -> Result<()> {
        self.need_probe()?;
        let r = self.halt(hal, pci, kind).await;
        if r.is_ok() {
            lifecycle::enter(hal, &mut self.state, State::Halted);
        }
        self.fail(hal, r)
    }

    async fn halt<H: Sleep + Diag + ?Sized, C: PciConfig + ?Sized>(
        &mut self,
        hal: &H,
        pci: &C,
        kind: ResetKind,
    ) -> Result<()> {
        {
            let hw = hw!(self, hal);
            fw::stop(&hw, &mut self.det.fw, self.det.ape.is_some()).await?;
            fw::write_sig_pre_reset(&hw, &self.det.fw, kind);
        }
        match self.abort_hw(hal).await {
            Err(Error::Gone) => return Err(Error::Gone),
            r => hw::ignore(hal, Wait::Abort, r),
        }
        self.chip_reset(hal, pci).await?;
        self.write_mac();
        let hw = hw!(self, hal);
        fw::write_sig_legacy(&hw, &self.det.fw, kind);
        fw::write_sig_post_reset(&hw, &self.det.fw, kind);
        hw.present()?;
        Ok(())
    }

    /// `tg3_disable_ints()`.
    fn disable_ints(&self) {
        self.regs.write(
            TG3PCI_MISC_HOST_CTRL,
            self.modes.misc_host_ctrl | misc_host_ctrl::MASK_PCI_INT,
        );
        self.regs.write(MAILBOX_INTERRUPT_0, 1);
        let _ = self.regs.read(MAILBOX_INTERRUPT_0);
    }

    /// `tg3_stop_block()`: clear `bit` in `reg` and wait for it to read
    /// clear (blocks the 5705 and later cannot stop are skipped by the
    /// caller).
    async fn stop_block<H: Sleep + Diag + ?Sized>(
        &self,
        hw: &Hw<'_, H, M>,
        reg: Reg<u32>,
        bit: u32,
    ) -> Result<()> {
        let v = hw.r(reg);
        if v == u32::MAX {
            hw.present()?;
        }
        hw.wf(reg, v & !bit);
        wait::field(
            hw.hal,
            Wait::StopBlock(reg.offset as u32),
            hw.regs,
            reg,
            hw::bits::Field::new(bit.trailing_zeros(), 1),
            0,
            hw.t.stop_block,
        )
        .await?;
        Ok(())
    }

    /// `tg3_abort_hw()`: stop the receive blocks, the send blocks, the MAC
    /// transmitter, host coalescing and write DMA, and reset the flow
    /// queues. Every failure is collected; the first is returned after all
    /// blocks were asked.
    async fn abort_hw<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.disable_ints();
        let hw = hw!(self, hal);
        hw.present()?;
        self.modes.rx_mode &= !rx_mode::ENABLE;
        hw.wf(MAC_RX_MODE, self.modes.rx_mode);
        hw.delay(hw.t.rx_mode_settle).await;
        let mut first: Result<()> = Ok(());
        let mut note = |r: Result<()>| -> Result<()> {
            match r {
                Err(Error::Gone) => Err(Error::Gone),
                Err(e) => {
                    if first.is_ok() {
                        first = Err(e);
                    }
                    Ok(())
                }
                Ok(()) => Ok(()),
            }
        };
        // RCVLSC, DMAC, MBFREE, BUFMGR and MEMARB cannot be stopped on
        // the 5705 and later ("just say success").
        for reg in [
            RCVBDI_MODE,
            RCVLPC_MODE,
            RCVDBDI_MODE,
            RCVDCC_MODE,
            RCVCC_MODE,
            SNDBDS_MODE,
            SNDBDI_MODE,
            SNDDATAI_MODE,
            RDMAC_MODE,
            SNDDATAC_MODE,
            SNDBDC_MODE,
        ] {
            note(self.stop_block(&hw, reg, mode::ENABLE).await)?;
        }
        self.modes.mac_mode &= !mac_mode::TDE_ENABLE;
        hw.wf(MAC_MODE, self.modes.mac_mode);
        hw.delay(hw.t.mac_mode_settle).await;
        self.modes.tx_mode &= !tx_mode::ENABLE;
        hw.wf(MAC_TX_MODE, self.modes.tx_mode);
        let r = wait::field(
            hw.hal,
            Wait::TxModeStop,
            hw.regs,
            MAC_TX_MODE,
            hw::bits::Field::bit(1),
            0,
            hw.t.stop_block,
        )
        .await
        .map(|_| ())
        .map_err(Error::from);
        note(r)?;
        note(self.stop_block(&hw, HOSTCC_MODE, hostcc::ENABLE).await)?;
        note(self.stop_block(&hw, WDMAC_MODE, mode::ENABLE).await)?;
        hw.w(FTQ_RESET, 0xffff_ffff);
        hw.w(FTQ_RESET, 0);
        first
    }

    /// `tg3_chip_reset()`: take the NVRAM and APE GRC locks, reset the core
    /// clock (`GRC_MISC_CFG_CORECLK_RESET`, with the PCIe 1.0a bit and
    /// `KEEP_GPHY_POWER` where Linux sets them, the MAC clock overridden on
    /// 5717/5719/5720 so the bootcode finishes quickly), flush through
    /// configuration space, clear PCIe relaxed ordering/no snoop (and the
    /// payload size before the CPMU parts) and the error status, restore
    /// configuration space, wait for the bootcode (`tg3_poll_fw()`), and
    /// re-read whether ASF is enabled.
    async fn chip_reset<H: Sleep + Diag + ?Sized, C: PciConfig + ?Sized>(
        &mut self,
        hal: &H,
        pci: &C,
    ) -> Result<()> {
        let chip = self.chip;
        let a = self.det.ape;
        let hw = hw!(self, hal);
        hw.present()?;
        // "No matching tg3_nvram_unlock() after this because chip reset
        // below will undo the nvram lock."
        if self.det.nvram.interface {
            match nvram::lock(&hw).await {
                Err(Error::Gone) => return Err(Error::Gone),
                r => hw::ignore(hal, Wait::NvramLock, r),
            }
        }
        match ape::lock(&hw, a.as_ref(), Lock::Grc).await {
            Err(Error::Gone) => return Err(Error::Gone),
            r => hw::ignore(hal, Wait::ApeLock, r),
        }
        let pci_cmd = pci.read16(PCI_COMMAND);
        if chip.is(Asic::A5752) || chip.has(Class::PLUS_5755) {
            hw.w(GRC_FASTBOOT_PC, 0);
        }
        let mut val = grc_misc_cfg::CORECLK_RESET;
        if self.det.bus.pcie {
            // "Force PCIe 1.0a mode"
            if !chip.is(Asic::A5785)
                && !chip.has(Class::PLUS_57765)
                && hw.r(TG3_PCIE_PHY_TSTCTL) == (pcie::PHY_TSTCTL_PCIE10 | pcie::PHY_TSTCTL_PSCRAM)
            {
                hw.w(TG3_PCIE_PHY_TSTCTL, pcie::PHY_TSTCTL_PSCRAM);
            }
            if chip.rev != ChipRevId::CHIPREV_ID_5750_A0 {
                hw.w(GRC_MISC_CFG, grc_misc_cfg::PCIE_RESET_BIT29);
                val |= grc_misc_cfg::PCIE_RESET_BIT29;
            }
        }
        // linux: tg3_override_clk()
        if chip.is(Asic::A5717) {
            hw.rmw(TG3_CPMU_CLCK_ORIDE_ENABLE, 0, cpmu::MAC_ORIDE_ENABLE);
        } else if chip.is(Asic::A5719) || chip.is(Asic::A5720) {
            hw.w(TG3_CPMU_CLCK_ORIDE, cpmu::CLCK_ORIDE_MAC_ORIDE_EN);
        }
        // "Manage gphy power for all CPMU absent PCIe devices."
        if chip.has(Class::PLUS_5705) && !chip.has(Class::CPMU_PRESENT) {
            val |= grc_misc_cfg::KEEP_GPHY_POWER;
        }
        hw.w(GRC_MISC_CFG, val);
        hw.delay(hw.t.core_reset).await;
        // "Flush PCI posted writes. The normal MMIO registers are
        // inaccessible at this time so this is the only way to make this
        // reliably."
        let _ = pci.read32(PCI_COMMAND);
        hw.delay(hw.t.core_reset).await;
        if self.det.bus.pcie
            && let Some(exp) = ExpCap::find(pci)
        {
            if chip.rev == ChipRevId::CHIPREV_ID_5750_A0 {
                hw.delay(hw.t.link_training_5750_a0).await;
                let v = pci.read32(0xc4);
                pci.write32(0xc4, v | (1 << 15));
            }
            // "Clear the "no snoop" and "relaxed ordering" bits."; "Older
            // PCIe devices only support the 128 byte MPS setting."
            let cpmu_present = chip.has(Class::CPMU_PRESENT);
            exp.modify_devctl(pci, |d| {
                let d = d
                    .with(hw::pci::pcie::Devctl::RELAX_EN, 0)
                    .with(hw::pci::pcie::Devctl::NOSNOOP_EN, 0);
                if cpmu_present {
                    d
                } else {
                    d.with(hw::pci::pcie::Devctl::PAYLOAD, 0)
                }
            });
            // Clear error status: CED | NFED | FED | URD.
            exp.write16(pci, PCI_EXP_DEVSTA, 0x000f);
        }
        // linux: tg3_restore_pci_state()
        pci.write32(0x68, self.modes.misc_host_ctrl);
        let mut st = pcistate::ROM_ENABLE | pcistate::ROM_RETRY_ENABLE;
        if a.is_some() {
            st |= pcistate::ALLOW_APE;
        }
        pci.write32(0x70, st);
        pci.write16(PCI_COMMAND, pci_cmd);
        if !self.det.bus.pcie {
            pci.write8(0x0c, self.det.cacheline_latency.0);
            pci.write8(0x0d, self.det.cacheline_latency.1);
        }
        hw.w(MEMARB_MODE, mode::ENABLE);
        if chip.rev == ChipRevId::CHIPREV_ID_5750_A3 {
            fw::stop(&hw, &mut self.det.fw, a.is_some()).await?;
            hw.w(RX_CPU_MODE, 0x400);
        }
        fw::poll(&hw, &mut self.det.fw, chip.poll_fw_extra).await?;
        hw.w(GRC_MODE, self.modes.grc_mode);
        if chip.rev == ChipRevId::CHIPREV_ID_5705_A0 {
            let r = Reg::<u32>::new(0xc4);
            hw.w(r, hw.r(r) | (1 << 15));
        }
        if self.det.nic_cfg & sram::cfg::MINI_PCI != 0 && chip.is(Asic::A5705) {
            self.det.pci_clock_ctrl |= clock_ctrl::CLKRUN_OENABLE;
            if chip.rev == ChipRevId::CHIPREV_ID_5705_A0 {
                self.det.pci_clock_ctrl |= clock_ctrl::FORCE_CLKRUN;
            }
            hw.w(TG3PCI_CLOCK_CTRL, self.det.pci_clock_ctrl);
        }
        // Copper: MAC_MODE 0.
        hw.wf(MAC_MODE, 0);
        hw.delay(hw.t.mac_mode_settle).await;
        ape::unlock(&hw, a.as_ref(), Lock::Grc);
        // linux: tg3_mdio_start()
        self.modes.mi_mode &= !mi::MODE_AUTO_POLL;
        hw.wf(MAC_MI_MODE, self.modes.mi_mode);
        hw.delay(hw.t.mi_autopoll).await;
        if self.det.bus.pcie
            && chip.rev != ChipRevId::CHIPREV_ID_5750_A0
            && !chip.is(Asic::A5785)
            && !chip.has(Class::PLUS_57765)
        {
            hw.rmw(TG3_PCIE_TLDLPL_PORT, 0, pcie::TLDLPL_BIT25);
        }
        // linux: tg3_restore_clk()
        if chip.is(Asic::A5717) {
            hw.rmw(TG3_CPMU_CLCK_ORIDE_ENABLE, cpmu::MAC_ORIDE_ENABLE, 0);
        } else if chip.is(Asic::A5719) || chip.is(Asic::A5720) {
            hw.rmw(TG3_CPMU_CLCK_ORIDE, cpmu::CLCK_ORIDE_MAC_ORIDE_EN, 0);
        }
        // "Increase the core clock speed to fix tx timeout issue for 5762
        // with 100Mbps link speed."
        if chip.is(Asic::A5762) {
            hw.rmw(TG3_CPMU_CLCK_ORIDE_ENABLE, 0, cpmu::MAC_ORIDE_ENABLE);
        }
        // "Reprobe ASF enable state."
        self.det.fw.asf = false;
        self.det.fw.new_handshake = false;
        if let Some(p) = self.phy.as_mut() {
            p.flags = p
                .flags
                .without(PhyFlags::G1_ON_VAUX_OK)
                .without(PhyFlags::KEEP_LINK_ON_PWRDN);
        }
        if hw.read_mem_checked(sram::DATA_SIG)? == sram::DATA_SIG_MAGIC {
            let nic_cfg = hw.read_mem_checked(sram::DATA_CFG)?;
            if nic_cfg & sram::cfg::ASF_ENABLE != 0 {
                self.det.fw.asf = true;
                self.det.fw.last_event = Some(hal.now());
                self.det.fw.new_handshake = chip.has(Class::PLUS_5750);
                let cfg3 = hw.read_mem_checked(sram::DATA_CFG_3)?;
                if let Some(p) = self.phy.as_mut() {
                    if cfg3 & sram::cfg::CFG_3_1G_ON_VAUX_OK != 0 {
                        p.flags = p.flags.with(PhyFlags::G1_ON_VAUX_OK);
                    }
                    if cfg3 & sram::cfg::CFG_3_LNK_FLAP_AVOID != 0 {
                        p.flags = p.flags.with(PhyFlags::KEEP_LINK_ON_PWRDN);
                    }
                }
            }
        }
        Ok(())
    }

    // ------------------------------------------------------------------
    // configure / start
    // ------------------------------------------------------------------

    /// `tg3_start()`: announce the driver to the APE, program the chip
    /// around the caller's rings (`tg3_init_hw()`/`tg3_reset_hw()`, with
    /// a PHY reset), and enable interrupts (`tg3_enable_ints()`). `rx`
    /// must hold the buffers to post ([`RxQueue::fill`]); `tx` and the
    /// status block are reset here.
    pub async fn up<H: Hal + ?Sized, C: PciConfig + ?Sized, D: DmaBuffer>(
        &mut self,
        hal: &H,
        pci: &C,
        status: &mut StatusBlock<D>,
        tx: &mut TxQueue<D, M>,
        rx: &mut RxQueue<D, M>,
    ) -> Result<()> {
        self.need_probe()?;
        let r = self.up_inner(hal, pci, status, tx, rx).await;
        if r.is_ok() {
            lifecycle::enter(hal, &mut self.state, State::Up);
        }
        self.fail(hal, r)
    }

    async fn up_inner<H: Hal + ?Sized, C: PciConfig + ?Sized, D: DmaBuffer>(
        &mut self,
        hal: &H,
        pci: &C,
        status: &mut StatusBlock<D>,
        tx: &mut TxQueue<D, M>,
        rx: &mut RxQueue<D, M>,
    ) -> Result<()> {
        // The caller's rings and status block (zeroed, buffers posted) are
        // visible before the chip is pointed at them.
        hal.fence(Fence::DmaWrite);
        if matches!(self.cfg.irq, IrqMode::Msi) {
            // linux: tg3_ints_init()
            let mut m = self.regs.read(MSGINT_MODE);
            if !self.chip.one_shot_msi() {
                m |= msgint::ONE_SHOT_DISABLE;
            }
            self.regs.write(MSGINT_MODE, m | msgint::ENABLE);
        }
        if let Some(mut a) = self.det.ape {
            let hw = hw!(self, hal);
            let r = ape::driver_state_change(&hw, &mut a, ResetKind::Init, false).await;
            self.det.ape = Some(a);
            match r {
                Err(Error::Gone) => return Err(Error::Gone),
                r => hw::ignore(hal, Wait::ApeStateChange, r),
            }
        }
        self.init_hw(hal, pci, status, tx, rx, true).await?;
        self.enable_ints(hal);
        hw!(self, hal).present()?;
        Ok(())
    }

    /// `tg3_enable_ints()`.
    fn enable_ints<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) {
        let hw = hw!(self, hal);
        self.modes.misc_host_ctrl &= !misc_host_ctrl::MASK_PCI_INT;
        hw.w(TG3PCI_MISC_HOST_CTRL, self.modes.misc_host_ctrl);
        let coal_now = self.modes.coalesce_mode | hostcc::ENABLE | hostcc::NOW;
        hw.wf(MAILBOX_INTERRUPT_0, 0);
        if matches!(self.cfg.irq, IrqMode::Msi) && self.chip.one_shot_msi() {
            hw.wf(MAILBOX_INTERRUPT_0, 0);
        }
        // "Force an initial interrupt": with tagged status, a coalescing
        // pass now (without, the status block was just cleared).
        if self.det.tagged {
            hw.w(HOSTCC_MODE, coal_now);
        } else {
            hw.w(GRC_LOCAL_CTRL, self.modes.grc_local_ctrl | grc_lcl::SETINT);
        }
    }

    /// `tg3_init_hw()`: re-enable register access, wait for the bootcode,
    /// switch clocks, then `tg3_reset_hw()`.
    async fn init_hw<H: Hal + ?Sized, C: PciConfig + ?Sized, D: DmaBuffer>(
        &mut self,
        hal: &H,
        pci: &C,
        status: &mut StatusBlock<D>,
        tx: &mut TxQueue<D, M>,
        rx: &mut RxQueue<D, M>,
        reset_phy: bool,
    ) -> Result<()> {
        pci.write32(0x68, self.modes.misc_host_ctrl);
        {
            let hw = hw!(self, hal);
            fw::poll(&hw, &mut self.det.fw, self.chip.poll_fw_extra).await?;
        }
        self.switch_clocks(hal).await;
        self.regs.write(TG3PCI_MEM_WIN_BASE_ADDR, 0);
        self.reset_hw(hal, pci, status, tx, rx, reset_phy).await
    }

    /// `tg3_reset_hw()`: the whole programming sequence, in Linux's order.
    async fn reset_hw<H: Hal + ?Sized, C: PciConfig + ?Sized, D: DmaBuffer>(
        &mut self,
        hal: &H,
        pci: &C,
        status: &mut StatusBlock<D>,
        tx: &mut TxQueue<D, M>,
        rx: &mut RxQueue<D, M>,
        reset_phy: bool,
    ) -> Result<()> {
        let chip = self.chip;
        let phy = self.need_probe()?;
        let a = self.det.ape;
        self.disable_ints();
        {
            let hw = hw!(self, hal);
            fw::stop(&hw, &mut self.det.fw, a.is_some()).await?;
            fw::write_sig_pre_reset(&hw, &self.det.fw, ResetKind::Init);
        }
        if self.state == State::Up {
            match self.abort_hw(hal).await {
                Err(Error::Gone) => return Err(Error::Gone),
                r => hw::ignore(hal, Wait::Abort, r),
            }
        }
        if phy.flags.contains(PhyFlags::EEE_CAP) {
            let hw = hw!(self, hal);
            Phy::setup_eee(&hw, &chip, &self.cfg.link, a.is_some());
        }
        if reset_phy {
            let hw = hw!(self, hal);
            match phy.reset(&hw, a.as_ref(), &chip).await {
                Err(Error::Gone) => return Err(Error::Gone),
                r => hw::ignore(hal, Wait::PhyStep, r),
            }
        }
        self.chip_reset(hal, pci).await?;
        let hw = hw!(self, hal);
        fw::write_sig_legacy(&hw, &self.det.fw, ResetKind::Init);
        if chip.cpmu_5784_ax {
            hw.rmw(
                TG3_CPMU_CTRL,
                cpmu::CTRL_LINK_AWARE_MODE | cpmu::CTRL_LINK_IDLE_MODE,
                0,
            );
            hw.rmw(
                TG3_CPMU_LSPD_10MB_CLK,
                cpmu::LSPD_10MB_MACCLK_MASK,
                cpmu::LSPD_10MB_MACCLK_6_25,
            );
            hw.rmw(
                TG3_CPMU_LNK_AWARE_PWRMD,
                cpmu::LNK_AWARE_MACCLK_MASK,
                cpmu::LNK_AWARE_MACCLK_6_25,
            );
            hw.rmw(
                TG3_CPMU_HST_ACC,
                cpmu::HST_ACC_MACCLK_MASK,
                cpmu::HST_ACC_MACCLK_6_25,
            );
        }
        if self.det.l1pllpd {
            // "Access the lower 1K of PL PCIE block registers."
            let grc = hw.r(GRC_MODE);
            hw.w(
                GRC_MODE,
                (grc & !grc_mode::PCIE_PORT_MASK) | grc_mode::PCIE_PL_SEL,
            );
            let r = TG3_PCIE_TLDLPL_PORT.at(1, pcie::PL_LO_PHYCTL1 as usize);
            hw.rmw(r, 0, pcie::PL_LO_PHYCTL1_L1PLLPD_EN);
            hw.w(GRC_MODE, grc);
        }
        if chip.has(Class::CLASS_57765) {
            if chip.rev == ChipRevId::CHIPREV_ID_57765_A0 {
                let grc = hw.r(GRC_MODE);
                hw.w(
                    GRC_MODE,
                    (grc & !grc_mode::PCIE_PORT_MASK) | grc_mode::PCIE_PL_SEL,
                );
                let r = TG3_PCIE_TLDLPL_PORT.at(1, pcie::PL_LO_PHYCTL5 as usize);
                hw.rmw(r, 0, pcie::PL_LO_PHYCTL5_DIS_L2CLKREQ);
                hw.w(GRC_MODE, grc);
            }
            if chip.rev.chip_rev() != chip::chiprev::CHIPREV_57765_AX {
                // "Fix transmit hangs"
                hw.rmw(TG3_CPMU_PADRNG_CTL, 0, cpmu::PADRNG_CTL_RDIV2);
                let grc = hw.r(GRC_MODE);
                hw.w(
                    GRC_MODE,
                    (grc & !grc_mode::PCIE_PORT_MASK) | grc_mode::PCIE_DL_SEL,
                );
                let r = TG3_PCIE_TLDLPL_PORT.at(1, pcie::DL_LO_FTSMAX as usize);
                hw.rmw(r, pcie::DL_LO_FTSMAX_MSK, pcie::DL_LO_FTSMAX_VAL);
                hw.w(GRC_MODE, grc);
            }
            hw.rmw(
                TG3_CPMU_LSPD_10MB_CLK,
                cpmu::LSPD_10MB_MACCLK_MASK,
                cpmu::LSPD_10MB_MACCLK_6_25,
            );
        }
        if !chip.has(Class::CPMU_PRESENT) {
            if !self.det.bus.pcie {
                self.det.pci_clock_ctrl |= clock_ctrl::DELAY_PCI_GRANT;
            }
            hw.wf(TG3PCI_CLOCK_CTRL, self.det.pci_clock_ctrl);
        }
        if a.is_some() {
            hw.rmw(TG3PCI_PCISTATE, 0, pcistate::ALLOW_APE);
        }

        // linux: tg3_init_rings(): the status block and send ring cleared,
        // the receive buffers the caller posted are the rings' content.
        status.zero();
        tx.reset();
        // Every later register write is ordered after the zeroed memory
        // and the posted BDs (Linux: writel()'s barrier).
        hal.fence(Fence::DmaWrite);

        if let Some(v) =
            mac::dma_rwctrl_at_reset(&chip, hw.r(TG3PCI_DMA_RW_CTRL), self.modes.dma_rwctrl)
        {
            hw.w(TG3PCI_DMA_RW_CTRL, v);
        }
        self.modes.grc_mode = mac::grc_mode_rings(self.modes.grc_mode);
        hw.w(
            GRC_MODE,
            self.modes.grc_mode | grc_mode::IRQ_ON_MAC_ATTN | grc_mode::HOST_STACKUP,
        );
        // "On one of the AMD platform, MRRS is restricted to 4000 because
        // of south bridge limitation."
        if self.cfg.key.subsystem.vendor == hw::pci::vendor::DELL
            && self.cfg.key.subsystem.device == quirks::dev::SUB_DELL_5762
        {
            hw.rmw(TG3PCI_DEV_STATUS_CTRL, 0x0000_7000, 0x0000_4000);
        }
        // "Setup the timer prescalar register. Clock is always 66Mhz."
        hw.rmw(GRC_MISC_CFG, 0xff, 65 << grc_misc_cfg::PRESCALAR_SHIFT);
        let b = chip.info.bufmgr;
        hw.w(BUFMGR_MB_RDMA_LOW_WATER, b.rdma_low);
        hw.w(BUFMGR_MB_MACRX_LOW_WATER, b.macrx_low);
        hw.w(BUFMGR_MB_HIGH_WATER, b.high);
        hw.w(BUFMGR_DMA_LOW_WATER, DMA_LOW_WATER);
        hw.w(BUFMGR_DMA_HIGH_WATER, DMA_HIGH_WATER);
        let mut bm = mode::ENABLE | mode::ATTN_ENABLE;
        if chip.is(Asic::A5719) {
            bm |= mode::BUFMGR_NO_TX_UNDERRUN;
        }
        if chip.stats_attn {
            bm |= mode::BUFMGR_MBLOW_ATTN_ENAB;
        }
        hw.w(BUFMGR_MODE, bm);
        wait::field(
            hw.hal,
            Wait::BufmgrEnable,
            hw.regs,
            BUFMGR_MODE,
            hw::bits::Field::bit(1),
            1,
            hw.t.hostcc_bufmgr,
        )
        .await?;

        // linux: tg3_setup_rxbd_thresholds()
        let (std_thresh, std_lwm) = mac::rxbd_thresholds(&chip, rx.posted());
        hw.w(RCVBDI_STD_THRESH, std_thresh);
        if let Some(lwm) = std_lwm {
            hw.w(STD_REPLENISH_LWM, lwm);
        }
        if chip.jumbo_capable && !chip.has(Class::CLASS_5780) {
            hw.w(RCVBDI_JUMBO_THRESH, 1);
            if chip.has(Class::PLUS_57765) {
                hw.w(JMB_REPLENISH_LWM, 16 * 4);
            }
        }
        let std_addr = rx.std_bus_addr().0;
        hw.w(RCVDBDI_STD_BD.at(0, 4), (std_addr >> 32) as u32);
        hw.w(RCVDBDI_STD_BD.at(1, 4), std_addr as u32);
        if !chip.has(Class::PLUS_5717) {
            hw.w(RCVDBDI_STD_BD.at(3, 4), sram::RX_BUFFER_DESC);
        }
        let std_maxlen = if chip.rev == ChipRevId::CHIPREV_ID_5719_A0
            || (chip.jumbo_capable && !chip.has(Class::CLASS_5780))
        {
            // The jumbo ring is not driven.
            hw.w(RCVDBDI_JUMBO_BD.at(2, 4), bdinfo::FLAGS_DISABLED);
            if chip.has(Class::PLUS_57765) {
                (chip.rings.std << bdinfo::FLAGS_MAXLEN_SHIFT) | (RX_STD_DMA_SZ << 2)
            } else {
                RX_STD_DMA_SZ << bdinfo::FLAGS_MAXLEN_SHIFT
            }
        } else {
            512 << bdinfo::FLAGS_MAXLEN_SHIFT
        };
        hw.w(RCVDBDI_STD_BD.at(2, 4), std_maxlen);
        rx.publish(hal);
        hw.w(TG3_RX_JMB_PROD_IDX_REG, 0);

        self.rings_reset(&hw, status, tx, rx);
        self.write_mac();
        hw.w(MAC_RX_MTU_SIZE, self.cfg.mtu + 14 + 4 + 4);
        let cur = if chip.is(Asic::A5720) || chip.is(Asic::A5762) {
            hw.r(MAC_TX_LENGTHS)
        } else {
            0
        };
        hw.w(MAC_TX_LENGTHS, mac::tx_lengths(&chip, cur, false));
        hw.w(MAC_RCV_RULE_CFG, 0x8);
        hw.w(RCVLPC_CONFIG, 0x0181);
        let h2bnc = if chip.is(Asic::A5720) || chip.is(Asic::A5762) {
            hw.r(RDMAC_MODE)
        } else {
            0
        };
        let rdmac_mode = mac::rdmac_mode(&chip, &self.det.bus, self.cfg.mtu, h2bnc);
        if chip.is(Asic::A5761)
            || chip.is(Asic::A5784)
            || chip.is(Asic::A5785)
            || chip.is(Asic::A57780)
            || chip.has(Class::PLUS_57765)
        {
            let tgt = if chip.is(Asic::A5762) {
                TG3_RDMA_RSRVCTRL_REG2
            } else {
                TG3_RDMA_RSRVCTRL_REG
            };
            let mut v = hw.r(tgt);
            if chip.rdma_rsrv_1_5k {
                v &=
                    !(rdma_rsrv::TXMRGN_MASK | rdma_rsrv::FIFO_LWM_MASK | rdma_rsrv::FIFO_HWM_MASK);
                v |= rdma_rsrv::TXMRGN_320B | rdma_rsrv::FIFO_LWM_1_5K | rdma_rsrv::FIFO_HWM_1_5K;
            }
            hw.w(tgt, v | rdma_rsrv::FIFO_OFLW_FIX);
        }
        if chip.is(Asic::A5719) || chip.is(Asic::A5720) || chip.is(Asic::A5762) {
            let tgt = if chip.is(Asic::A5762) {
                TG3_LSO_RD_DMA_CRPTEN_CTRL2
            } else {
                TG3_LSO_RD_DMA_CRPTEN_CTRL
            };
            hw.rmw(tgt, 0, rdma_rsrv::BLEN_BD_4K | rdma_rsrv::BLEN_LSO_4K);
        }
        // Receive/send statistics.
        if chip.has(Class::PLUS_5750) {
            hw.rmw(RCVLPC_STATS_ENABLE, 0x0004_0000, 0);
        } else {
            hw.w(RCVLPC_STATS_ENABLE, 0x00ff_ffff);
        }
        hw.w(RCVLPC_STATSCTRL, 0x1);
        hw.w(SNDDATAI_STATSENAB, 0x00ff_ffff);
        hw.w(SNDDATAI_STATSCTRL, 0x3);
        // Setup host coalescing engine.
        hw.w(HOSTCC_MODE, 0);
        match wait::field(
            hw.hal,
            Wait::HostccStop,
            hw.regs,
            HOSTCC_MODE,
            hw::bits::Field::bit(1),
            0,
            hw.t.hostcc_bufmgr,
        )
        .await
        {
            Err(wait::Waited::Gone { .. }) => return Err(Error::Gone),
            r => hw::ignore(hal, Wait::HostccStop, r),
        }
        self.set_coalesce(&hw);
        hw.w(HOSTCC_MODE, hostcc::ENABLE | self.modes.coalesce_mode);
        hw.w(RCVCC_MODE, mode::ENABLE | mode::ATTN_ENABLE);
        hw.w(RCVLPC_MODE, mode::ENABLE);
        self.modes.mac_mode |= mac::mac_mode_enables(a.is_some());
        hw.wf(
            MAC_MODE,
            self.modes.mac_mode | mac_mode::RXSTAT_CLEAR | mac_mode::TXSTAT_CLEAR,
        );
        hw.delay(hw.t.mac_mode_settle).await;
        if !self.det.is_nic {
            let mut mask = grc_lcl::GPIO_OE0
                | grc_lcl::GPIO_OE1
                | grc_lcl::GPIO_OE2
                | grc_lcl::GPIO_OUTPUT0
                | grc_lcl::GPIO_OUTPUT1
                | grc_lcl::GPIO_OUTPUT2;
            if chip.is(Asic::A5752) {
                mask |= grc_lcl::GPIO_OE3 | grc_lcl::GPIO_OUTPUT3;
            }
            if chip.is(Asic::A5755) {
                mask |= grc_lcl::GPIO_UART_SEL;
            }
            self.modes.grc_local_ctrl =
                (self.modes.grc_local_ctrl & !mask) | (hw.r(GRC_LOCAL_CTRL) & mask);
            if self.det.eeprom_wp {
                self.modes.grc_local_ctrl |= grc_lcl::GPIO_OE1 | grc_lcl::GPIO_OUTPUT1;
            }
        }
        hw.wf(GRC_LOCAL_CTRL, self.modes.grc_local_ctrl);
        hw.delay(hw.t.tx_mode_settle).await;
        hw.wf(WDMAC_MODE, mac::wdmac_mode(&chip, &self.det.bus));
        hw.delay(hw.t.mac_mode_settle).await;
        hw.wf(RDMAC_MODE, rdmac_mode);
        hw.delay(hw.t.mac_mode_settle).await;
        if chip.is(Asic::A5719) || chip.is(Asic::A5720) {
            let over = (0..4).any(|i| hw.r(TG3_RDMA_LENGTH.at(i, 4)) > chip.max_mtu());
            if over {
                let bit = if chip.is(Asic::A5719) {
                    rdma_rsrv::TX_LENGTH_WA_5719
                } else {
                    rdma_rsrv::TX_LENGTH_WA_5720
                };
                hw.rmw(TG3_LSO_RD_DMA_CRPTEN_CTRL, 0, bit);
                self.det.rdma_bug = true;
            }
        }
        hw.w(RCVDCC_MODE, mode::ENABLE | mode::ATTN_ENABLE);
        hw.w(
            SNDDATAC_MODE,
            mode::ENABLE
                | if chip.is(Asic::A5761) {
                    mode::SNDDATAC_CDELAY
                } else {
                    0
                },
        );
        hw.w(SNDBDC_MODE, mode::ENABLE | mode::ATTN_ENABLE);
        hw.w(RCVBDI_MODE, mode::ENABLE | mode::ATTN_ENABLE);
        hw.w(
            RCVDBDI_MODE,
            mode::ENABLE
                | mode::RCVDBDI_INV_RING_SZ
                | if chip.info.lrg_prod_ring {
                    mode::RCVDBDI_LRG_RING_SZ
                } else {
                    0
                },
        );
        hw.w(SNDDATAI_MODE, mode::ENABLE);
        if chip.tso.is_hw() {
            hw.w(SNDDATAI_MODE, mode::ENABLE | 0x8);
        }
        hw.w(SNDBDI_MODE, mode::ENABLE | mode::ATTN_ENABLE);
        hw.w(SNDBDS_MODE, mode::ENABLE | mode::ATTN_ENABLE);
        let cur_tx = hw.r(MAC_TX_MODE);
        self.modes.tx_mode = mac::tx_mode(&chip, cur_tx);
        hw.wf(MAC_TX_MODE, self.modes.tx_mode);
        hw.delay(hw.t.tx_mode_settle).await;
        self.modes.rx_mode = mac::rx_mode(&chip);
        hw.wf(MAC_RX_MODE, self.modes.rx_mode);
        hw.delay(hw.t.rx_mode_settle).await;
        hw.w(MAC_LED_CTRL, self.modes.led_ctrl);
        hw.w(MAC_MI_STAT, mi::STAT_LNKSTAT_ATTN_ENAB);
        hw.wf(MAC_RX_MODE, self.modes.rx_mode);
        hw.delay(hw.t.rx_mode_settle).await;
        // "Prevent chip from dropping frames when flow control is enabled."
        hw.wf(
            MAC_LOW_WMARK_MAX_RX_FRAME,
            if chip.has(Class::CLASS_57765) { 1 } else { 2 },
        );

        self.setup_phy(hal, pci, false).await?;
        let hw = hw!(self, hal);
        // "Clear CRC stats."
        if let Ok(t) = phy
            .read(&hw, a.as_ref(), crate::phy::reg::MII_TG3_TEST1)
            .await
        {
            phy.write(
                &hw,
                a.as_ref(),
                crate::phy::reg::MII_TG3_TEST1,
                t | crate::phy::reg::MII_TG3_TEST1_CRC_EN,
            )
            .await?;
            phy.read(&hw, a.as_ref(), crate::phy::reg::MII_TG3_RXR_COUNTERS)
                .await?;
        }
        Self::write_rx_filter(&hw, &mut self.modes, self.filter);
        // "Initialize receive rules."
        hw.w(MAC_RCV_RULE.at(0, 8), 0xc200_0000 & 0x7fff_ffff);
        hw.w(MAC_RCV_VALUE.at(0, 8), 0x7fff_ffff);
        hw.w(MAC_RCV_RULE.at(1, 8), 0x8600_0004 & 0x7fff_ffff);
        hw.w(MAC_RCV_VALUE.at(1, 8), 0x7fff_ffff);
        let limit = mac::rcv_rules_to_clear(&chip, self.det.fw.asf);
        let mut i = limit;
        while i > 4 {
            i -= 1;
            hw.w(MAC_RCV_RULE.at(i as usize, 8), 0);
            hw.w(MAC_RCV_VALUE.at(i as usize, 8), 0);
        }
        if let Some(regs) = hw.ape {
            // "Write our heartbeat update interval to APE."
            regs.write(
                TG3_APE_HOST_HEARTBEAT_INT_MS,
                crate::regs::ape::HOST_HEARTBEAT_INT_5SEC,
            );
        }
        fw::write_sig_post_reset(&hw, &self.det.fw, ResetKind::Init);
        Ok(())
    }

    /// `tg3_rings_reset()` with one vector: disable the other send and
    /// return ring control blocks, the interrupt mailbox, zero the
    /// mailboxes, point host coalescing at the status block, and program
    /// the first send and return ring control blocks in NIC SRAM.
    fn rings_reset<H: Sleep + Diag + ?Sized, D: DmaBuffer>(
        &self,
        hw: &Hw<'_, H, M>,
        status: &StatusBlock<D>,
        tx: &TxQueue<D, M>,
        rx: &RxQueue<D, M>,
    ) {
        let chip = self.chip;
        for i in 1..chip.info.tx_rcbs {
            hw.write_mem(
                sram::SEND_RCB + i * bdinfo::SIZE + bdinfo::MAXLEN_FLAGS,
                bdinfo::FLAGS_DISABLED,
            );
        }
        for i in 1..chip.info.ret_rcbs {
            hw.write_mem(
                sram::RCV_RET_RCB + i * bdinfo::SIZE + bdinfo::MAXLEN_FLAGS,
                bdinfo::FLAGS_DISABLED,
            );
        }
        hw.wf(MAILBOX_INTERRUPT_0, 1);
        if chip.msix {
            // linux: the other vectors' consumer and interrupt mailboxes
            // (vector 1 shares ring 0's consumer; the fifth vector's
            // interrupt mailbox falls on MAILBOX_GENERAL_0).
            for v in 1..chip::MSIX_VECTORS as usize {
                let cons = if v == 1 {
                    MAILBOX_RCVRET_CON_IDX_0
                } else {
                    MAILBOX_RCVRET_CON_IDX_VEC.at(v - 2, 8)
                };
                hw.w(cons, 0);
                hw.wf(MAILBOX_INTERRUPT_VEC.at(v - 1, 8), 1);
            }
            hw.w(MAILBOX_SNDHOST_PROD_IDX_0, 0);
        } else {
            hw.w(MAILBOX_SNDHOST_PROD_IDX_0, 0);
            hw.w(MAILBOX_RCVRET_CON_IDX_0, 0);
        }
        let sb = status.bus_addr().0;
        hw.w(HOSTCC_STATUS_BLK_HOST_ADDR_HIGH, (sb >> 32) as u32);
        hw.w(HOSTCC_STATUS_BLK_HOST_ADDR_LOW, sb as u32);
        let set_bdinfo = |at: u32, addr: u64, maxlen: u32, nic: u32| {
            hw.write_mem(at + bdinfo::HOST_ADDR, (addr >> 32) as u32);
            hw.write_mem(at + bdinfo::HOST_ADDR + 4, addr as u32);
            hw.write_mem(at + bdinfo::MAXLEN_FLAGS, maxlen);
            if !chip.has(Class::PLUS_5705) {
                hw.write_mem(at + bdinfo::NIC_ADDR, nic);
            }
        };
        set_bdinfo(
            sram::SEND_RCB,
            tx.bus_addr().0,
            TX_RING_SIZE << bdinfo::FLAGS_MAXLEN_SHIFT,
            sram::TX_BUFFER_DESC,
        );
        set_bdinfo(
            sram::RCV_RET_RCB,
            rx.ret_bus_addr().0,
            rx.ret_size() << bdinfo::FLAGS_MAXLEN_SHIFT,
            0,
        );
    }

    /// `__tg3_set_coalesce()` for one vector (5705 and later).
    fn set_coalesce<H: Sleep + Diag + ?Sized>(&self, hw: &Hw<'_, H, M>) {
        let c = self.coalesce;
        hw.w(HOSTCC_TXCOL_TICKS, c.tx_usecs);
        hw.w(HOSTCC_TXMAX_FRAMES, c.tx_frames);
        hw.w(HOSTCC_TXCOAL_MAXF_INT, c.tx_frames_irq);
        let extra = if self.chip.msix {
            chip::MSIX_VECTORS as usize - 1
        } else {
            0
        };
        for i in 0..extra {
            hw.w(HOSTCC_TXCOL_TICKS_VEC1.at(i, 0x18), 0);
            hw.w(HOSTCC_TXMAX_FRAMES_VEC1.at(i, 0x18), 0);
            hw.w(HOSTCC_TXCOAL_MAXF_INT_VEC1.at(i, 0x18), 0);
        }
        hw.w(HOSTCC_RXCOL_TICKS, c.rx_usecs);
        hw.w(HOSTCC_RXMAX_FRAMES, c.rx_frames);
        hw.w(HOSTCC_RXCOAL_MAXF_INT, c.rx_frames_irq);
        for i in 0..extra {
            hw.w(HOSTCC_RXCOL_TICKS_VEC1.at(i, 0x18), 0);
            hw.w(HOSTCC_RXMAX_FRAMES_VEC1.at(i, 0x18), 0);
            hw.w(HOSTCC_RXCOAL_MAXF_INT_VEC1.at(i, 0x18), 0);
        }
    }

    /// The coalescing in effect.
    pub const fn coalesce(&self) -> Coalesce {
        self.coalesce
    }

    /// `tg3_set_coalesce()`: validate and program new coalescing.
    pub fn set_coalesce_params<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        c: Coalesce,
    ) -> Result<()> {
        if !c.valid() {
            return Err(Invalid::Coalesce.into());
        }
        self.coalesce = c;
        let hw = hw!(self, hal);
        self.set_coalesce(&hw);
        Ok(())
    }

    fn write_rx_filter<H: Sleep + Diag + ?Sized>(
        hw: &Hw<'_, H, M>,
        modes: &mut Modes,
        f: RxFilter,
    ) {
        let mut rx = modes.rx_mode & !(rx_mode::PROMISC | rx_mode::KEEP_VLAN_TAG);
        if f.promisc {
            rx |= rx_mode::PROMISC;
        } else {
            let hash = if f.allmulti { [u32::MAX; 4] } else { f.mc_hash };
            for (i, w) in hash.iter().enumerate() {
                hw.w(MAC_HASH_REG.at(i, 4), *w);
            }
        }
        if rx != modes.rx_mode {
            modes.rx_mode = rx;
            hw.wf(MAC_RX_MODE, rx);
        }
    }

    /// `__tg3_set_rx_mode()` (the delay after `MAC_RX_MODE` is the caller's).
    pub fn set_rx_filter<H: Sleep + Diag + ?Sized>(&mut self, hal: &H, f: RxFilter) {
        self.filter = f;
        let hw = hw!(self, hal);
        Self::write_rx_filter(&hw, &mut self.modes, self.filter);
    }

    // ------------------------------------------------------------------
    // link
    // ------------------------------------------------------------------

    /// `tg3_setup_phy()` for copper: `tg3_setup_copper_phy()` and the MAC
    /// side (port mode, duplex, the link attention, flow control, the
    /// slot time, the 5784 AX timer prescaler, the ASPM threshold, the
    /// `CLKREQ` bug). Reports what changed.
    pub async fn check_link<H: Sleep + Diag + ?Sized, C: PciConfig + ?Sized>(
        &mut self,
        hal: &H,
        pci: &C,
    ) -> Result<LinkEvent> {
        self.need_probe()?;
        let before = self.link.up;
        self.setup_phy(hal, pci, false).await?;
        let l = self.link;
        Ok(match (before, l.up) {
            (false, true) => LinkEvent::Up {
                speed: l.speed,
                duplex: l.duplex,
                flowctrl: l.flowctrl,
            },
            (true, false) => LinkEvent::Down,
            _ => LinkEvent::NoChange,
        })
    }

    async fn setup_phy<H: Sleep + Diag + ?Sized, C: PciConfig + ?Sized>(
        &mut self,
        hal: &H,
        pci: &C,
        force_reset: bool,
    ) -> Result<()> {
        self.setup_copper(hal, pci, force_reset).await?;
        let chip = self.chip;
        let hw = hw!(self, hal);
        if chip.cpmu_5784_ax {
            let v = hw.r(Reg::new(0x3630)) & 0x001f_0000;
            let scale = match v {
                0x0000_0000 => 65,
                0x0013_0000 => 6,
                _ => 12,
            };
            hw.rmw(
                GRC_MISC_CFG,
                grc_misc_cfg::PRESCALAR_MASK,
                scale << grc_misc_cfg::PRESCALAR_SHIFT,
            );
        }
        let cur = if chip.is(Asic::A5720) || chip.is(Asic::A5762) {
            hw.r(MAC_TX_LENGTHS)
        } else {
            0
        };
        let gig_half =
            self.link.speed == Some(Speed::M1000) && self.link.duplex == Some(Duplex::Half);
        hw.w(MAC_TX_LENGTHS, mac::tx_lengths(&chip, cur, gig_half));
        if let Some(thresh) = self.det.aspm_workaround {
            let v = hw.r(PCIE_PWR_MGMT_THRESH);
            let v = if self.link.up {
                v | pcie::PWR_MGMT_L1_THRESH_MSK
            } else {
                (v & !pcie::PWR_MGMT_L1_THRESH_MSK) | thresh
            };
            hw.w(PCIE_PWR_MGMT_THRESH, v);
        }
        hw.present()?;
        Ok(())
    }

    /// `tg3_setup_copper_phy()`.
    async fn setup_copper<H: Sleep + Diag + ?Sized, C: PciConfig + ?Sized>(
        &mut self,
        hal: &H,
        pci: &C,
        mut force_reset: bool,
    ) -> Result<()> {
        use crate::phy::reg::{
            MII_TG3_AUX_STAT, MII_TG3_AUXCTL_SHDWSEL_MISCTEST, MII_TG3_AUXCTL_SHDWSEL_PWRCTL,
            MII_TG3_EXT_STAT, MII_TG3_EXT_STAT_MDIX, MII_TG3_FET_GEN_STAT,
            MII_TG3_FET_GEN_STAT_MDIXSTAT, MII_TG3_IMASK, MII_TG3_ISTAT,
        };
        let chip = self.chip;
        let mut phy = self.need_probe()?;
        let a = self.det.ape;
        let a = a.as_ref();
        let cfg = self.cfg.link;
        let hw = hw!(self, hal);
        // linux: tg3_clear_mac_status()
        hw.w(MAC_EVENT, 0);
        hw.wf(
            MAC_STATUS,
            mac_status::SYNC_CHANGED
                | mac_status::CFG_CHANGED
                | mac_status::MI_COMPLETION
                | mac_status::LNKSTATE_CHANGED,
        );
        hw.delay(hw.t.mac_mode_settle).await;
        phy.auxctl_write(&hw, a, MII_TG3_AUXCTL_SHDWSEL_PWRCTL, 0)
            .await?;
        // "Some third-party PHYs need to be reset on link going down."
        if chip.is(Asic::A5705) && self.link.up {
            phy.read(&hw, a, MII_BMSR).await?;
            if phy.read(&hw, a, MII_BMSR).await? & BMSR_LSTATUS == 0 {
                force_reset = true;
            }
        }
        if force_reset {
            phy.reset(&hw, a, &chip).await?;
        }
        // "Clear pending interrupts..."
        phy.read(&hw, a, MII_TG3_ISTAT).await?;
        phy.read(&hw, a, MII_TG3_ISTAT).await?;
        if !phy.flags.contains(PhyFlags::IS_FET) {
            phy.write(&hw, a, MII_TG3_IMASK, !0).await?;
        }
        let mut up = false;
        let mut speed = None;
        let mut duplex = None;
        let mut lpa = 0u16;
        let mut mdix = false;
        let mut flowctrl = FcMode::None;
        phy.flags = phy.flags.without(PhyFlags::MDIX_STATE);

        let mut relink = false;
        if phy.flags.contains(PhyFlags::CAPACITIVE_COUPLING) {
            let v = phy
                .auxctl_read(&hw, a, MII_TG3_AUXCTL_SHDWSEL_MISCTEST)
                .await?;
            if v & (1 << 10) == 0 {
                phy.auxctl_write(&hw, a, MII_TG3_AUXCTL_SHDWSEL_MISCTEST, v | (1 << 10))
                    .await?;
                relink = true;
            }
        }
        if !relink {
            let mut bmsr;
            let mut w = wait::Paced::start(hw.hal, Wait::LinkStatus, hw.t.link_status);
            loop {
                phy.read(&hw, a, MII_BMSR).await?;
                bmsr = phy.read(&hw, a, MII_BMSR).await?;
                if bmsr & BMSR_LSTATUS != 0 {
                    w.ready(());
                    break;
                }
                if w.not_yet(bmsr).await.is_err() {
                    break;
                }
            }
            if bmsr & BMSR_LSTATUS != 0 {
                let mut aux = phy.read(&hw, a, MII_TG3_AUX_STAT).await?;
                if aux == 0 {
                    let mut w = wait::Paced::start(hw.hal, Wait::AuxStat, hw.t.aux_stat);
                    loop {
                        if w.not_yet(aux).await.is_err() {
                            break;
                        }
                        aux = phy.read(&hw, a, MII_TG3_AUX_STAT).await?;
                        if aux != 0 {
                            w.ready(());
                            break;
                        }
                    }
                }
                if let Some((s, d)) =
                    phy::aux_stat_speed_duplex(aux, phy.flags.contains(PhyFlags::IS_FET))
                {
                    speed = Some(s);
                    duplex = Some(d);
                }
                let mut bmcr;
                let mut w = wait::Paced::start(hw.hal, Wait::BmcrSane, hw.t.bmcr_sane);
                loop {
                    phy.read(&hw, a, MII_BMCR).await?;
                    bmcr = phy.read(&hw, a, MII_BMCR).await?;
                    if bmcr != 0 && bmcr != 0x7fff {
                        w.ready(());
                        break;
                    }
                    if w.not_yet(bmcr).await.is_err() {
                        break;
                    }
                }
                let full = duplex == Some(Duplex::Full);
                let mut lcl = 0;
                if cfg.autoneg {
                    let eee_ok = self.eee_config_ok(&hw, &phy, a).await?;
                    if bmcr & BMCR_ANENABLE != 0
                        && eee_ok
                        && let Some(l) = phy.an_config_ok(&hw, a, &cfg, full).await?
                    {
                        lcl = l;
                        // linux: tg3_phy_copper_fetch_rmtadv()
                        if !phy.flags.contains(PhyFlags::TEN_100_ONLY) {
                            phy.read(&hw, a, eth::mii::MII_STAT1000).await?;
                        }
                        lpa = phy.read(&hw, a, MII_LPA).await?;
                        up = true;
                    }
                    // "EEE settings changes take effect only after a phy
                    // reset. If we have skipped a reset due to Link Flap
                    // Avoidance being enabled, do it now."
                    if !eee_ok && phy.flags.contains(PhyFlags::KEEP_LINK_ON_PWRDN) && !force_reset {
                        Phy::setup_eee(&hw, &chip, &cfg, a.is_some());
                        phy.reset(&hw, a, &chip).await?;
                    }
                } else if bmcr & BMCR_ANENABLE == 0
                    && speed == Some(cfg.speed)
                    && duplex == Some(cfg.duplex)
                {
                    up = true;
                }
                if up && full {
                    let (reg, bit) = if phy.flags.contains(PhyFlags::IS_FET) {
                        (MII_TG3_FET_GEN_STAT, MII_TG3_FET_GEN_STAT_MDIXSTAT)
                    } else {
                        (MII_TG3_EXT_STAT, MII_TG3_EXT_STAT_MDIX)
                    };
                    if phy.read(&hw, a, reg).await? & bit != 0 {
                        mdix = true;
                        phy.flags = phy.flags.with(PhyFlags::MDIX_STATE);
                    }
                    // linux: tg3_setup_flow_control()
                    flowctrl = if cfg.autoneg && cfg.pause_autoneg {
                        pause::resolve_ieee(lcl, lpa)
                    } else {
                        cfg.flowctrl
                    };
                    let rx = if flowctrl.rx_pause() {
                        self.modes.rx_mode | rx_mode::FLOW_CTRL_ENABLE
                    } else {
                        self.modes.rx_mode & !rx_mode::FLOW_CTRL_ENABLE
                    };
                    if rx != self.modes.rx_mode {
                        self.modes.rx_mode = rx;
                        hw.wf(MAC_RX_MODE, rx);
                    }
                    let tx = if flowctrl.tx_pause() {
                        self.modes.tx_mode | tx_mode::FLOW_CTRL_ENABLE
                    } else {
                        self.modes.tx_mode & !tx_mode::FLOW_CTRL_ENABLE
                    };
                    if tx != self.modes.tx_mode {
                        self.modes.tx_mode = tx;
                        hw.wf(MAC_TX_MODE, tx);
                    }
                }
            }
        }
        // relink:
        if !up {
            phy.copper_begin(&hw, a, &chip, &cfg).await?;
            if !cfg.autoneg {
                speed = Some(cfg.speed);
                duplex = Some(cfg.duplex);
            }
            phy.read(&hw, a, MII_BMSR).await?;
            if phy.read(&hw, a, MII_BMSR).await? & BMSR_LSTATUS != 0 {
                up = true;
            }
        }
        self.modes.mac_mode &= !mac_mode::PORT_MODE_MASK;
        self.modes.mac_mode |= if up {
            match speed {
                Some(Speed::M10 | Speed::M100) => mac_mode::PORT_MODE_MII,
                _ => mac_mode::PORT_MODE_GMII,
            }
        } else if phy.flags.contains(PhyFlags::IS_FET) {
            mac_mode::PORT_MODE_MII
        } else {
            mac_mode::PORT_MODE_GMII
        };
        self.modes.mac_mode &= !mac_mode::HALF_DUPLEX;
        if duplex == Some(Duplex::Half) {
            self.modes.mac_mode |= mac_mode::HALF_DUPLEX;
        }
        hw.wf(MAC_MODE, self.modes.mac_mode);
        hw.delay(hw.t.mac_mode_settle).await;
        self.eee_adjust(&hw, &mut phy, a, up, speed, duplex).await?;
        hw.wf(MAC_EVENT, mac_event::LNKSTATE_CHANGED);
        hw.delay(hw.t.mac_mode_settle).await;
        // "Prevent send BD corruption."
        if self.det.clkreq_bug
            && let Some(exp) = ExpCap::find(pci)
        {
            let slow = matches!(speed, Some(Speed::M10 | Speed::M100));
            exp.modify_lnkctl(pci, |l| {
                l.with(hw::pci::pcie::Lnkctl::CLKREQ_EN, u16::from(!slow))
            });
        }
        if up != self.link.up {
            log!(hal, Info, "Link is {}", if up { "up" } else { "down" });
        }
        self.link = Link {
            up,
            speed: if up { speed } else { None },
            duplex: if up { duplex } else { None },
            flowctrl,
            mdix,
            lpa,
        };
        self.phy = Some(phy);
        Ok(())
    }

    /// `tg3_phy_eee_config_ok()`: on an EEE PHY, does what the PHY and CPMU
    /// hold (`tg3_eee_pull_config()`) match the configuration?
    async fn eee_config_ok<H: Sleep + Diag + ?Sized>(
        &self,
        hw: &Hw<'_, H, M>,
        phy: &Phy,
        a: Option<&Ape>,
    ) -> Result<bool> {
        if !phy.flags.contains(PhyFlags::EEE_CAP) {
            return Ok(true);
        }
        let cfg = &self.cfg.link;
        let adv = phy.cl45_read(hw, a, MDIO_MMD_AN, MDIO_AN_EEE_ADV).await?;
        let mode = hw.r(TG3_CPMU_EEE_MODE);
        let timer = hw.r(TG3_CPMU_EEE_DBTMR1) & 0xffff;
        Ok(if cfg.eee {
            let want = cfg.advertising.eee();
            adv == want
                && timer == cfg.eee_lpi_timer & 0xffff
                && (mode & cpmu::EEEMD_LPI_IN_TX != 0) == cfg.eee_tx_lpi
        } else {
            adv == 0
        })
    }

    /// `tg3_phy_eee_adjust()`.
    async fn eee_adjust<H: Sleep + Diag + ?Sized>(
        &self,
        hw: &Hw<'_, H, M>,
        phy: &mut Phy,
        a: Option<&Ape>,
        up: bool,
        speed: Option<Speed>,
        duplex: Option<Duplex>,
    ) -> Result<()> {
        use crate::phy::reg::MII_TG3_DSP_TAP26;
        if !phy.flags.contains(PhyFlags::EEE_CAP) {
            return Ok(());
        }
        phy.setlpicnt = 0;
        let fast = matches!(speed, Some(Speed::M100 | Speed::M1000));
        if self.cfg.link.autoneg && up && duplex == Some(Duplex::Full) && fast {
            let exit = if speed == Some(Speed::M1000) {
                phy::EEE_CTRL_EXIT_16_5_US
            } else {
                phy::EEE_CTRL_EXIT_36_US
            };
            hw.w(TG3_CPMU_EEE_CTRL, exit);
            let res = phy
                .cl45_read(hw, a, MDIO_MMD_AN, phy::TG3_CL45_D7_EEERES_STAT)
                .await?;
            if res == phy::EEERES_LP_1000T || res == phy::EEERES_LP_100TX {
                phy.setlpicnt = 2;
            }
        }
        if phy.setlpicnt == 0 {
            if up && phy.smdsp(hw, a, true).await.is_ok() {
                phy.dsp_write(hw, a, MII_TG3_DSP_TAP26, 0).await?;
                phy.smdsp(hw, a, false).await?;
            }
            hw.rmw(TG3_CPMU_EEE_MODE, cpmu::EEEMD_LPI_ENABLE, 0);
        }
        Ok(())
    }

    /// `tg3_phy_eee_enable()`.
    async fn eee_enable<H: Sleep + Diag + ?Sized>(
        &self,
        hw: &Hw<'_, H, M>,
        phy: &Phy,
    ) -> Result<()> {
        use crate::phy::reg::{
            MII_TG3_DSP_TAP26, MII_TG3_DSP_TAP26_ALNOKO, MII_TG3_DSP_TAP26_RMRXSTO,
        };
        let a = self.det.ape;
        let chip = self.chip;
        if self.link.speed == Some(Speed::M1000)
            && (chip.is(Asic::A5717) || chip.is(Asic::A5719) || chip.has(Class::CLASS_57765))
            && phy.smdsp(hw, a.as_ref(), true).await.is_ok()
        {
            phy.dsp_write(
                hw,
                a.as_ref(),
                MII_TG3_DSP_TAP26,
                MII_TG3_DSP_TAP26_ALNOKO | MII_TG3_DSP_TAP26_RMRXSTO,
            )
            .await?;
            phy.smdsp(hw, a.as_ref(), false).await?;
        }
        hw.rmw(TG3_CPMU_EEE_MODE, 0, cpmu::EEEMD_LPI_ENABLE);
        Ok(())
    }

    // ------------------------------------------------------------------
    // stop / recover
    // ------------------------------------------------------------------

    /// `tg3_stop()` and the APE half of `tg3_power_down_prepare()`:
    /// disable interrupts, halt for shutdown, tell the APE the driver is
    /// unloading (or arming Wake-on-LAN). The rings stay the caller's.
    pub async fn down<H: Sleep + Diag + ?Sized, C: PciConfig + ?Sized>(
        &mut self,
        hal: &H,
        pci: &C,
    ) -> Result<()> {
        self.need_probe()?;
        let r = async {
            self.disable_ints();
            self.halt(hal, pci, ResetKind::Shutdown).await?;
            if let Some(mut a) = self.det.ape {
                let hw = hw!(self, hal);
                let wol = self.cfg.wol && self.det.wol_cap;
                let r = ape::driver_state_change(&hw, &mut a, ResetKind::Shutdown, wol).await;
                self.det.ape = Some(a);
                match r {
                    Err(Error::Gone) => return Err(Error::Gone),
                    r => hw::ignore(hal, Wait::ApeStateChange, r),
                }
            }
            hw!(self, hal).present()?;
            Ok(())
        }
        .await;
        if r.is_ok() {
            self.link = Link::default();
            lifecycle::enter(hal, &mut self.state, State::Down);
        }
        self.fail(hal, r)
    }

    /// `tg3_reset_task()`: halt for shutdown and program the chip again
    /// around the rings (`tg3_init_hw(tp, true)`), then re-enable
    /// interrupts. For a transmit timeout, a chip error
    /// ([`process_error`](Self::process_error)) or [`Error::Timeout`].
    /// `rx` must be re-filled ([`RxQueue::reset`] then
    /// [`RxQueue::fill`]) as Linux re-allocates every buffer.
    pub async fn recover<H: Hal + ?Sized, C: PciConfig + ?Sized, D: DmaBuffer>(
        &mut self,
        hal: &H,
        pci: &C,
        status: &mut StatusBlock<D>,
        tx: &mut TxQueue<D, M>,
        rx: &mut RxQueue<D, M>,
    ) -> Result<()> {
        self.need_probe()?;
        let r = async {
            // The refilled rings are visible before anything else is written.
            hal.fence(Fence::DmaWrite);
            self.disable_ints();
            self.halt(hal, pci, ResetKind::Shutdown).await?;
            self.state = State::Halted;
            self.link = Link::default();
            self.init_hw(hal, pci, status, tx, rx, true).await?;
            self.enable_ints(hal);
            hw!(self, hal).present()?;
            Ok(())
        }
        .await;
        if r.is_ok() {
            lifecycle::enter(hal, &mut self.state, State::Up);
        }
        self.fail(hal, r)
    }

    /// `tg3_process_error()` for a status block with `SD_STATUS_ERROR`: a
    /// flow attention other than the MBUF low-water mark, an MSI status
    /// error or a DMA engine error is [`Fault::Chip`] (Linux: "Resetting
    /// chip" through [`recover`](Self::recover)); anything else is not an
    /// error.
    pub fn process_error(&self) -> Result<()> {
        let flow = self.regs.read(HOSTCC_FLOW_ATTN);
        let msi = self.regs.read(MSGINT_STATUS);
        let rdmac = self.regs.read(RDMAC_STATUS);
        let wdmac = self.regs.read(WDMAC_STATUS);
        if flow == u32::MAX && msi == u32::MAX {
            return Err(Error::Gone);
        }
        let real = flow & !hostcc::FLOW_ATTN_MBUF_LWM != 0
            || msi & !msgint::STATUS_MSI_REQ != 0
            || rdmac != 0
            || wdmac != 0;
        if real {
            return Err(Fault::Chip {
                flow,
                msi,
                rdmac,
                wdmac,
            }
            .into());
        }
        Ok(())
    }

    // ------------------------------------------------------------------
    // timer-shaped work
    // ------------------------------------------------------------------

    /// `tg3_periodic_fetch_stats()`: add every statistics register into
    /// `stats` (nothing while the link is down), turning the 5719/5720
    /// RDMA length workaround off once four frames went out.
    pub fn fetch_stats(&mut self, stats: &mut Stats) {
        if !self.link.up {
            return;
        }
        for (i, (off, field)) in stats::FETCH.iter().enumerate() {
            let v = self.regs.read32(*off);
            let t = field(stats);
            *t = stats::add32(*t, v);
            if i + 1 == stats::TX_DONE && self.det.rdma_bug && stats.tx_packets() > 4 {
                let bit = if self.chip.is(Asic::A5719) {
                    rdma_rsrv::TX_LENGTH_WA_5719
                } else {
                    rdma_rsrv::TX_LENGTH_WA_5720
                };
                let v = self.regs.read(TG3_LSO_RD_DMA_CRPTEN_CTRL);
                self.regs.write(TG3_LSO_RD_DMA_CRPTEN_CTRL, v & !bit);
                self.det.rdma_bug = false;
            }
        }
        if self.chip.stats_attn {
            let v = self.regs.read(HOSTCC_FLOW_ATTN);
            if v & hostcc::FLOW_ATTN_MBUF_LWM != 0 {
                self.regs
                    .write(HOSTCC_FLOW_ATTN, hostcc::FLOW_ATTN_MBUF_LWM);
                stats.rx_discards = stats::add32(stats.rx_discards, 1);
            }
        } else {
            let v = self.regs.read32(stats::RCVLPC_IN_DISCARDS_CNT);
            stats.rx_discards = stats::add32(stats.rx_discards, v);
        }
        let v = self.regs.read32(stats::RCVLPC_IN_ERRORS_CNT);
        stats.rx_errors = stats::add32(stats.rx_errors, v);
    }

    /// `tg3_timer()`'s once-a-second work: fetch statistics, count down to
    /// enabling EEE's LPI, and send the APE heartbeat when it is due.
    /// Returns when it wants to run next.
    pub async fn tick<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        stats: &mut Stats,
    ) -> Result<Instant> {
        self.fetch_stats(stats);
        if let Some(mut p) = self.phy
            && p.setlpicnt > 0
        {
            p.setlpicnt -= 1;
            if p.setlpicnt == 0 {
                let hw = hw!(self, hal);
                self.eee_enable(&hw, &p).await?;
            }
            self.phy = Some(p);
        }
        let now = hal.now();
        if let Some(mut a) = self.det.ape {
            let due = self.heartbeat_at.is_none_or(|t| now >= t);
            if due {
                let hw = hw!(self, hal);
                ape::heartbeat(&hw, &mut a);
                self.det.ape = Some(a);
                self.heartbeat_at = Some(now + self.cfg.timeouts.ape_heartbeat);
            }
        }
        Ok(now + self.cfg.timeouts.timer)
    }

    /// Give the register handles back.
    pub fn into_regs(self) -> (M, Option<M>) {
        (self.regs, self.ape_regs)
    }
}
