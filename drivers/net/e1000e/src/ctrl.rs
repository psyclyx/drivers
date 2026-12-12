//! The control path: probe, reset, configuration, link watchdog, interrupt
//! setup (Linux `netdev.c`: `e1000_probe()`, `e1000e_reset()`,
//! `e1000_configure()`, `e1000_configure_tx()`, `e1000_setup_rctl()`,
//! `e1000_configure_rx()`, `e1000e_set_rx_mode()`, `e1000e_up()`,
//! `e1000e_down()`, `e1000_watchdog_task()`, `e1000e_has_link()`,
//! `e1000_set_mac()`, `e1000e_get_hw_control()`).
//!
//! Every `async fn` yields only through `Sleep::sleep`, mostly inside the
//! labelled `hw::wait::{until, bit}`; every bound is a [`Bound`] in
//! [`Timeouts`] and every retry count is in [`Retries`].
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | `e1000_probe()` up to `get_variants` (register reads only) |
//! | [`Controller::reset`] | `e1000e_reset()` (with the probe-time PHY identification on first use) |
//! | [`Controller::read_mac_addr`] / [`Controller::set_mac_addr`] | `e1000e_read_mac_addr()` / `e1000_set_mac()` |
//! | [`Controller::validate_nvm_checksum`] | `e1000_validate_nvm_checksum()` |
//! | [`Controller::configure`] | `e1000_configure()` |
//! | [`Controller::configure_tx`] / [`Controller::configure_rx`] | `e1000_configure_tx()` / `e1000_setup_rctl()` + `e1000_configure_rx()` |
//! | [`Controller::set_rx_mode`] | `e1000e_set_rx_mode()` |
//! | [`Controller::up`] / [`Controller::down`] | `e1000e_up()` / `e1000e_down(reset = false)` |
//! | [`Controller::watchdog`] | the link half of `e1000_watchdog_task()` |
//! | [`Controller::irq_enable`] / [`irq_disable`](Controller::irq_disable) / [`configure_msix`](Controller::configure_msix) | `e1000_irq_enable()` / `e1000_irq_disable()` / `e1000_configure_msix()` |
//! | [`Controller::irq_handle`] + [`IrqHandle::take_irq`](crate::irq::IrqHandle::take_irq) + [`Controller::on_irq`] | `e1000_intr()` / `e1000_intr_msi()` / `e1000_msix_other()` |

use core::time::Duration;
use hw::Hal;

use hw::lifecycle;
use hw::pci::PciKey;
use hw::time::{ms, s, us};
use hw::{Barrier, Bound, Diag, Fence, Instant, Mmio, PciConfig, PciId, Sleep, log};

use crate::chip::{Chip, D0Lplu, MngMode, SmbiInit};
use crate::ctx::{Hw, flush};
use crate::error::{Error, Fault, Step, Unsupported, Wait};
use crate::irq::{self, IntMode, Irq, IrqHandle, Itr, MsixVectors};
use crate::lan;
use crate::mac::{self, Duplex, FcMode, Mac, Speed};
use crate::nvm::Nvm;
use crate::pch::{self, IchState};
use crate::phy::{self, Phy, SmartSpeed, reg as pr};
use crate::quirks::{self, BoardInfo, Family, MacType, MediaType, PhyType, Probe, Quirks};
use crate::regs::{
    self, CTRL, CTRL_EXT, Ctrl, CtrlExt, EECD, Eecd, FWSM, Fwsm, IAM, ICR, IOSFPC, Icr, PBA,
    PBECCSTS, Pba, RADV, RCTL, RDTR, RFCTL, RXCSUM, Rctl, Rfctl, Rxcsum, STATUS, SWSM, Status,
    Swsm, TADV, TCTL, TIDV, Tctl, VET, WUC, rah, ral, rdbah, rdbal, rdh, rdlen, rdt, rxdctl, tarc,
    tdbah, tdbal, tdh, tdlen, tdt, txdctl, vfta,
};
use crate::rx::{RxBufferSize, RxFormat, RxOptions, RxQueue};
use crate::sem::Semaphore;
use crate::stats::{self, Collisions, Deltas, EccErrors, HwStats};
use crate::tx::{TxLimits, TxQueue};

/// `ETH_DATA_LEN`.
pub const ETH_DATA_LEN: u32 = 1500;
/// `VLAN_ETH_HLEN`.
pub const VLAN_ETH_HLEN: u32 = 18;
/// `ETH_FCS_LEN`.
pub const ETH_FCS_LEN: u32 = 4;
/// `ETH_FRAME_LEN`.
pub const ETH_FRAME_LEN: u32 = 1514;
/// `adapter->eee_advert` default: `MDIO_EEE_100TX | MDIO_EEE_1000T`.
pub const EEE_ADVERT_DEFAULT: u16 = 0x0006;

/// Every bounded wait (a [`Bound`]: limit and poll interval) and every
/// fixed delay in the control path, with Linux's values. Tests shorten
/// them; kernels use [`Timeouts::LINUX`]. A bound is written as Linux's
/// loop count times its per-iteration sleep so the derivation can be
/// checked against the source.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `MDIC.READY`: `E1000_GEN_POLL_TIMEOUT * 3` iterations of `udelay(50)`
    /// (`e1000e_read_phy_reg_mdic()`, "Increasing the time out as testing
    /// showed failures with the lower time out").
    pub mdic_ready: Bound,
    /// `mdelay(10)` between MDIC retries when retries are enabled.
    pub mdic_retry_delay: Duration,
    /// `udelay(100)` after every MDIC transaction on 82579 ("avoid reading
    /// duplicate data in the next MDIC transaction").
    pub mdic_pch2lan_gap: Duration,
    /// `EERD/EEWR.DONE`: 100000 iterations of `udelay(5)`
    /// (`e1000e_poll_eerd_eewr_done()`).
    pub eerd_done: Bound,
    /// `EECD.GNT`: `E1000_NVM_GRANT_ATTEMPTS` (1000) iterations of `udelay(5)`
    /// (`e1000e_acquire_nvm()`).
    pub nvm_grant: Bound,
    /// `STATUS.GIO_MASTER_ENABLE` clear: `MASTER_DISABLE_TIMEOUT` (800)
    /// iterations of `usleep_range(100, 200)` (`e1000e_disable_pcie_master()`).
    pub master_disable: Bound,
    /// `EECD.AUTO_RD`: `AUTO_READ_DONE_TIMEOUT` (10) iterations of
    /// `usleep_range(1000, 2000)` (`e1000e_get_auto_rd_done()`).
    pub auto_rd_done: Bound,
    /// `EEMNGCTL` config done: `PHY_CFG_TIMEOUT` (100) iterations of
    /// `usleep_range(1000, 2000)` (`e1000_get_cfg_done_82571()`).
    pub phy_cfg_done: Bound,
    /// Per-attempt sleep while polling `SWSM.SMBI`/`SWESMBI`:
    /// `usleep_range(50, 100)`; the bound is `word_size + 1` attempts
    /// ([`Timeouts::swsm`]).
    pub swsm_poll: Duration,
    /// `EXTCNF_CTRL.MDIO_SW_OWNERSHIP`: `MDIO_OWNERSHIP_TIMEOUT` (10)
    /// iterations of `usleep_range(2000, 4000)` (`e1000_get_hw_semaphore_82573()`).
    pub mdio_ownership: Bound,
    /// `EXTCNF_CTRL.SWFLAG` clear: `PHY_CFG_TIMEOUT` (100) × `mdelay(1)`
    /// (`e1000_acquire_swflag_ich8lan()`).
    pub swflag_clear: Bound,
    /// `EXTCNF_CTRL.SWFLAG` latched: `SW_FLAG_TIMEOUT` (1000) × `mdelay(1)`.
    pub swflag_set: Bound,
    /// `STATUS.LAN_INIT_DONE`: `E1000_ICH8_LAN_INIT_TIMEOUT` (1500) ×
    /// `usleep_range(100, 200)` (`e1000_lan_init_done_ich8lan()`).
    pub lan_init_done: Bound,
    /// `FWSM.RSPCIPHY`: 30 × `usleep_range(10000, 11000)`
    /// (`e1000_check_reset_block_ich8lan()`).
    pub reset_block: Bound,
    /// Flash cycle done and flash idle: `ICH_FLASH_READ_COMMAND_TIMEOUT`
    /// (10 000 000) × `udelay(1)` ("Requires up to 10 seconds when MNG
    /// might be accessing part", `ich8lan.h`).
    pub flash_cycle: Bound,
    /// `STATUS.LU` on fiber/serdes: `FIBER_LINK_UP_LIMIT` (50) ×
    /// `usleep_range(10000, 11000)` (`e1000_poll_fiber_serdes_link_generic()`).
    pub fiber_link_up: Bound,
    /// PHY link after autoneg restart: `COPPER_LINK_UP_LIMIT` (10) ×
    /// `udelay(10)` (`e1000e_setup_copper_link()`).
    pub copper_link_up: Bound,
    /// PHY link after forcing speed/duplex: `PHY_FORCE_LIMIT` (20) ×
    /// 100 ms (`e1000e_phy_force_speed_duplex_m88()`).
    pub phy_force_link: Bound,
    /// Autoneg complete: `PHY_AUTO_NEG_LIMIT` (45) × `msleep(100)`
    /// (`e1000_wait_autoneg()`).
    pub autoneg_complete: Bound,
    /// `FWSM.ULP_CFG_DONE` clear: 250 × `usleep_range(10000, 11000)`
    /// (`e1000_disable_ulp_lpt_lp()`).
    pub ulp_cfg_done: Bound,
    /// `CTRL_EXT.LPCD` after a LANPHYPC toggle: 20 × `usleep_range(5000, 6000)`
    /// (`e1000_toggle_lanphypc_pch_lpt()`).
    pub lanphypc_done: Bound,
    /// `STATUS.PCIM_STATE` clear: 100 × `usleep_range(10000, 20000)`
    /// (`e1000_watchdog_task()` DMoff exit).
    pub dmoff_exit: Bound,
    /// `FEXT.PHY_CABLE_DISCONNECTED`: 100 × `msleep(50)` (`e1000_enable_ulp_lpt_lp()`).
    pub cable_disconnected: Bound,
    /// `EECD.FLUPD` clear: `E1000_FLASH_UPDATES` (2000) × `usleep_range(1000, 2000)`.
    pub flash_update: Bound,

    // Fixed delays and schedules.
    /// The watchdog period: `mod_timer(&adapter->watchdog_timer,
    /// round_jiffies(jiffies + 2 * HZ))` (`e1000_watchdog_task()`).
    pub watchdog_interval: Duration,
    /// After disabling Tx and Rx before a MAC reset: `usleep_range(10000, 11000)`
    /// (`e1000_reset_hw_82571()`, `e1000_reset_hw_ich8lan()`).
    pub after_tx_rx_disable: Duration,
    /// After the global reset on 82573/82574/82583: `msleep(25)`.
    pub after_mac_reset_82573: Duration,
    /// After the global reset on ICH: `msleep(20)` ("cannot issue a flush
    /// here because it hangs the hardware").
    pub after_mac_reset_ich: Duration,
    /// Before `CTRL_EXT.EE_RST` on flash parts: `usleep_range(10, 20)`.
    pub before_ee_rst: Duration,
    /// `CTRL.PHY_RST` held: `phy->reset_delay_us` (100 µs).
    pub phy_reset_assert: Duration,
    /// After releasing `PHY_RST`: `usleep_range(150, 300)`.
    pub phy_reset_settle: Duration,
    /// `e1000e_get_cfg_done_generic()`: `mdelay(10)`.
    pub phy_cfg_done_generic: Duration,
    /// After an IGP PHY reset before touching it: `msleep(100)` ("Wait 100ms
    /// for MAC to configure PHY from NVM settings", `e1000e_copper_link_setup_igp()`).
    pub after_igp_phy_reset: Duration,
    /// "Allow time for h/w to get to quiescent state after reset":
    /// `usleep_range(10000, 11000)` (`e1000_post_phy_reset_ich8lan()`).
    pub post_phy_reset_quiesce: Duration,
    /// Between the two PHY id reads: `usleep_range(20, 40)`.
    pub phy_id_gap: Duration,
    /// After writing `CTRL` with `LRST` clear on fiber: `usleep_range(1000, 2000)`.
    pub link_reset_settle: Duration,
    /// After clearing `RCTL.EN` in `e1000_configure_rx()`: `usleep_range(10000, 11000)`.
    pub rctl_disable_settle: Duration,
    /// Around the K1 speed-bypass dance: `usleep_range(20, 40)`.
    pub k1_settle: Duration,
    /// LANPHYPC override pulse: `usleep_range(10, 20)`.
    pub lanphypc_pulse: Duration,
    /// After LANPHYPC toggle, pre-LPT: `msleep(50)`.
    pub lanphypc_settle_pre_lpt: Duration,
    /// After LANPHYPC toggle, LPT+: `msleep(30)`.
    pub lanphypc_settle_lpt: Duration,
    /// "Wait 50 milliseconds for MAC to finish any retries" after forcing
    /// SMBus mode.
    pub smbus_settle: Duration,
    /// After a Kumeran access: `udelay(2)`.
    pub kmrn_access: Duration,
    /// After `BMCR.PDOWN`: `usleep_range(1000, 2000)`.
    pub power_down_settle: Duration,
    /// Before re-reading the sticky `RXCW` bits: `usleep_range(10, 20)`.
    pub rxcw_sticky: Duration,
    /// Before each flash cycle attempt: `udelay(1)`.
    pub flash_cycle_gap: Duration,
    /// After the flush descriptor in `e1000_flush_tx_ring()`: `usleep_range(200, 250)`.
    pub flush_tx: Duration,
    /// Around `e1000_flush_rx_ring()`: `usleep_range(100, 150)`.
    pub flush_rx: Duration,
    /// "Wait for basic configuration completes" after ULP disable with
    /// force: `msleep(50)`.
    pub ulp_force_settle: Duration,
    /// `e1000_link_stall_workaround_hv()`: `msleep(200)`.
    pub link_stall: Duration,
    /// Kumeran lock-loss retry: `mdelay(5)`.
    pub kmrn_lock_loss_retry: Duration,
    /// Gate/ungate automatic PHY configuration on 82579: `usleep_range(10000, 11000)`.
    pub gate_phy_cfg: Duration,
    /// `e1000e_determine_phy_address()`: `usleep_range(1000, 2000)` between tries.
    pub phy_addr_probe_gap: Duration,
    /// Between PHY id retries in `e1000_init_phy_params_ich8lan()`: `usleep_range(1000, 1100)`.
    pub phy_id_retry_gap: Duration,
    /// Before requesting the PLL clock with K1 off at gigabit:
    /// `usleep_range(10, 20)` (`e1000_k1_workaround_lpt_lp()`).
    pub k1_pll_settle: Duration,
    /// After moving the Kumeran K1 power-down state to P1:
    /// `usleep_range(1000, 1100)` (`e1000_k1_workaround_lpt_lp()`).
    pub k1_phypd_settle: Duration,
    /// After `BMCR.RESET`: `udelay(1)` (`e1000e_phy_sw_reset()`).
    pub phy_sw_reset_settle: Duration,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        mdic_ready: Bound::new(us(1920 * 50), us(50)),
        mdic_retry_delay: ms(10),
        mdic_pch2lan_gap: us(100),
        eerd_done: Bound::new(us(100_000 * 5), us(5)),
        nvm_grant: Bound::new(us(1000 * 5), us(5)),
        master_disable: Bound::new(us(800 * 100), us(100)),
        auto_rd_done: Bound::new(ms(10), ms(1)),
        phy_cfg_done: Bound::new(ms(100), ms(1)),
        swsm_poll: us(50),
        mdio_ownership: Bound::new(ms(10 * 2), ms(2)),
        swflag_clear: Bound::new(ms(100), ms(1)),
        swflag_set: Bound::new(ms(1000), ms(1)),
        lan_init_done: Bound::new(us(1500 * 100), us(100)),
        reset_block: Bound::new(ms(30 * 10), ms(10)),
        flash_cycle: Bound::new(s(10), us(1)),
        fiber_link_up: Bound::new(ms(50 * 10), ms(10)),
        copper_link_up: Bound::new(us(10 * 10), us(10)),
        phy_force_link: Bound::new(ms(20 * 100), ms(100)),
        autoneg_complete: Bound::new(ms(45 * 100), ms(100)),
        ulp_cfg_done: Bound::new(ms(250 * 10), ms(10)),
        lanphypc_done: Bound::new(ms(20 * 5), ms(5)),
        dmoff_exit: Bound::new(ms(100 * 10), ms(10)),
        cable_disconnected: Bound::new(ms(100 * 50), ms(50)),
        flash_update: Bound::new(ms(2000), ms(1)),

        watchdog_interval: s(2),
        after_tx_rx_disable: ms(10),
        after_mac_reset_82573: ms(25),
        after_mac_reset_ich: ms(20),
        before_ee_rst: us(10),
        phy_reset_assert: us(100),
        phy_reset_settle: us(150),
        phy_cfg_done_generic: ms(10),
        after_igp_phy_reset: ms(100),
        post_phy_reset_quiesce: ms(10),
        phy_id_gap: us(20),
        link_reset_settle: ms(1),
        rctl_disable_settle: ms(10),
        k1_settle: us(20),
        lanphypc_pulse: us(10),
        lanphypc_settle_pre_lpt: ms(50),
        lanphypc_settle_lpt: ms(30),
        smbus_settle: ms(50),
        kmrn_access: us(2),
        power_down_settle: ms(1),
        rxcw_sticky: us(10),
        flash_cycle_gap: us(1),
        flush_tx: us(200),
        flush_rx: us(100),
        ulp_force_settle: ms(50),
        link_stall: ms(200),
        kmrn_lock_loss_retry: ms(5),
        gate_phy_cfg: ms(10),
        phy_addr_probe_gap: ms(1),
        phy_id_retry_gap: ms(1),
        k1_pll_settle: us(10),
        k1_phypd_settle: ms(1),
        phy_sw_reset_settle: us(1),
    };

    /// The `SWSM` semaphore bound: `word_size + 1` attempts of
    /// [`swsm_poll`](Self::swsm_poll) (`e1000e_get_hw_semaphore()`,
    /// `timeout = hw->nvm.word_size + 1`). With a 2048-word NVM and the
    /// Linux poll this is about 100 ms.
    #[must_use]
    pub fn swsm(&self, word_size: u16) -> Bound {
        Bound::new(self.swsm_poll * (u32::from(word_size) + 1), self.swsm_poll)
    }
}

/// Every retry count in the control path, with Linux's values
/// (`docs/cohesion-pass-4.md` D8.2: a tunable is `Config`, never a
/// literal loop bound).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// `e1000e_get_phy_id()`: read the id twice if the first read is 0 or
    /// all ones.
    pub phy_id: u32,
    /// `e1000e_determine_phy_address()`: id reads per MDIO address.
    pub phy_address: u32,
    /// `e1000_init_phy_params_ich8lan()`: id reads until the type is known.
    pub phy_id_ich8: u32,
    /// `e1000_phy_is_accessible_pchlan()`: id reads before giving up.
    pub phy_accessible: u32,
    /// `ICH_FLASH_CYCLE_REPEAT_COUNT`: flash cycles repeated on `FLCERR`.
    pub flash_cycle: u32,
    /// `e1000_kmrn_lock_loss_workaround_ich8lan()`: PHY resets while the
    /// PCS lock is lost.
    pub kmrn_lock_loss: u32,
    /// `AN_RETRY_COUNT`: consistent `RXCW` reads before ignoring `IV`
    /// (`e1000_check_for_serdes_link_82571()`).
    pub serdes_an: u32,
}

impl Retries {
    /// The Linux values.
    pub const LINUX: Self = Self {
        phy_id: 2,
        phy_address: 10,
        phy_id_ich8: 100,
        phy_accessible: 2,
        flash_cycle: crate::regs::flash::CYCLE_REPEAT_COUNT,
        kmrn_lock_loss: 10,
        serdes_an: 5, // AN_RETRY_COUNT
    };
}

/// Caller-supplied configuration (Linux module parameters and
/// `e1000_sw_init()` defaults).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The PCI identity.
    pub pci_id: PciId,
    /// The board table entry (before register-driven refinement).
    pub board: BoardInfo,
    /// Wait bounds (tests shorten them).
    pub timeouts: Timeouts,
    /// Retry counts.
    pub retries: Retries,
    /// MTU in bytes (`netdev->mtu`, 1500).
    pub mtu: u32,
    /// Rx buffer size (`rx_buffer_len`, 2048).
    pub rx_buffer_len: RxBufferSize,
    /// Rx descriptor format (Linux: extended).
    pub rx_format: RxFormat,
    /// `InterruptThrottleRate` (3).
    pub itr_setting: u32,
    /// `TxIntDelay` (8).
    pub tx_int_delay: u32,
    /// `TxAbsIntDelay` (32).
    pub tx_abs_int_delay: u32,
    /// `RxIntDelay` (0).
    pub rx_int_delay: u32,
    /// `RxAbsIntDelay` (8).
    pub rx_abs_int_delay: u32,
    /// Requested flow control (`fc.requested_mode`; `None` = from NVM /
    /// family default).
    pub fc: Option<FcMode>,
    /// Autonegotiate (vs. force `forced_speed_duplex`).
    pub autoneg: bool,
    /// Advertisement (`ADVERTISE_*` bits; 0 = everything the PHY can).
    pub autoneg_advertised: u16,
    /// Forced speed/duplex when `autoneg` is off.
    pub forced_speed_duplex: u16,
    /// `SmartPowerDownEnable` (off).
    pub smart_power_down: bool,
    /// `CrcStripping` (on).
    pub crc_stripping: bool,
    /// Interrupt mode (`IntMode`: MSI-X where available, else MSI).
    pub int_mode: IntMode,
    /// `KumeranLockLoss` (on).
    pub kumeran_lock_loss: bool,
    /// Disable EEE.
    pub eee_disable: bool,
    /// EEE advertisement (`eee_advert`).
    pub eee_advert: u16,
    /// `FLAG2_DISABLE_K1`.
    pub disable_k1: bool,
    /// Rx checksum offload wanted (`NETIF_F_RXCSUM`).
    pub rx_checksum: bool,
    /// Deliver bad frames (`NETIF_F_RXALL`).
    pub rx_all: bool,
    /// Is this the first quad port seen (Linux `global_quad_port_a`)?
    pub quad_port_a: bool,
}

impl Config {
    /// Linux's defaults for a device in `e1000_pci_tbl` (`e1000_sw_init()`,
    /// `e1000e_check_options()`), or `None` if Linux would not bind it.
    /// Callers holding configuration space write
    /// `Config::for_pci(PciKey::read_from(cfg))`.
    #[must_use]
    pub fn for_pci(key: PciKey) -> Option<Self> {
        let pci_id = key.id;
        let board = quirks::board_for(key)?;
        let info = board.info();
        Some(Self {
            pci_id,
            board: info,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
            mtu: ETH_DATA_LEN,
            rx_buffer_len: RxBufferSize::B2048,
            rx_format: RxFormat::Extended,
            itr_setting: 3,
            tx_int_delay: 8,
            tx_abs_int_delay: 32,
            rx_int_delay: 0,
            rx_abs_int_delay: 8,
            fc: None,
            autoneg: true,
            autoneg_advertised: 0,
            forced_speed_duplex: 0,
            smart_power_down: false,
            crc_stripping: true,
            int_mode: if info.quirks.contains(Quirks::HAS_MSIX) {
                IntMode::MsiX
            } else {
                IntMode::Msi
            },
            kumeran_lock_loss: true,
            eee_disable: false,
            eee_advert: EEE_ADVERT_DEFAULT,
            disable_k1: false,
            rx_checksum: true,
            rx_all: false,
            quad_port_a: false,
        })
    }

    /// `adapter->max_frame_size = mtu + VLAN_ETH_HLEN + ETH_FCS_LEN`.
    #[must_use]
    pub const fn max_frame_size(&self) -> u32 {
        self.mtu + VLAN_ETH_HLEN + ETH_FCS_LEN
    }
    /// Jumbo frames in use (`mtu > ETH_DATA_LEN`).
    #[must_use]
    pub const fn jumbo(&self) -> bool {
        self.mtu > ETH_DATA_LEN
    }
}

/// Where the controller is in its life.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Constructed; registers only read.
    New,
    /// Reset and initialised; rings not configured.
    Reset,
    /// Rings configured and the receiver/transmitter enabled.
    Up,
    /// Quiesced by [`Controller::down`].
    Down,
    /// A sequence failed; reset again.
    Failed,
}

hw::staged! {
    State {
        New => Attached,
        Reset => Reset,
        Up => Running,
        Down => Stopped,
        Failed => Failed,
    }
}

/// What the driver has observed at run time (Linux keeps these in
/// `adapter->flags`/`flags2` beside the configuration quirks:
/// `FLAG_RESTART_NOW`, `FLAG2_DISABLE_AIM`, the LAA state, the PHY hang
/// counter). Kept apart from [`Quirks`] so a caller can always tell
/// configuration from observation (`docs/cohesion-pass-4.md` D8.3a).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Detected {
    /// The receiver must be restarted or the controller reset
    /// (`FLAG_RESTART_NOW`).
    pub restart_now: bool,
    /// Adaptive moderation was turned off because two frames do not fit
    /// the Rx packet buffer (`FLAG2_DISABLE_AIM`).
    pub aim_disabled: bool,
    /// A locally administered address is installed and must be
    /// re-written after the other port resets (`e1000e_set_laa_state_82571()`).
    pub laa_present: bool,
    /// Consecutive watchdog ticks the 82574 PHY looked hung.
    pub phy_hang_count: u32,
}

/// Link state as the watchdog last saw it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct LinkState {
    /// Carrier on.
    pub up: bool,
    /// Speed when up.
    pub speed: Option<Speed>,
    /// Duplex when up.
    pub duplex: Option<Duplex>,
    /// SmartSpeed downgraded the link.
    pub downgraded: bool,
}

/// What a watchdog tick found.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkEvent {
    /// Nothing changed.
    NoChange,
    /// Link came up (`netif_carrier_on`).
    Up {
        /// Speed.
        speed: Speed,
        /// Duplex.
        duplex: Duplex,
    },
    /// Link went down (`netif_carrier_off`).
    Down,
    /// The controller needs a reset (`FLAG_RESTART_NOW`, PHY hang).
    ResetRequired,
}

/// Receive filtering request (`e1000e_set_rx_mode()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RxMode<'a> {
    /// `IFF_PROMISC`.
    pub promiscuous: bool,
    /// `IFF_ALLMULTI`.
    pub all_multicast: bool,
    /// Multicast addresses for the MTA.
    pub multicast: &'a [[u8; 6]],
    /// Secondary unicast addresses for the spare RARs.
    pub unicast: &'a [[u8; 6]],
    /// Hardware VLAN tag stripping (`NETIF_F_HW_VLAN_CTAG_RX`).
    pub vlan_strip: bool,
    /// Hardware VLAN filtering (`NETIF_F_HW_VLAN_CTAG_FILTER`).
    pub vlan_filter: bool,
}

/// The e1000e controller: registers, the MAC/PHY/NVM components and the
/// control-path state. See the [crate docs](crate) for ownership.
pub struct Controller<M> {
    regs: M,
    flash: Option<M>,
    cfg: Config,
    chip: Chip,
    quirks: Quirks,
    max_hw_frame_size: u32,
    mac: Mac,
    phy: Phy,
    nvm: Nvm,
    sem: Semaphore,
    ich: IchState,
    itr: Itr,
    eiac_mask: Icr,
    pba_rx_kb: u32,
    tx_fifo_limit: u32,
    link: LinkState,
    state: State,
    phy_identified: bool,
    clear_aupden: bool,
    detected: Detected,
    tx_timeout_factor: u8,
    smbi_cleared: bool,
    stats: HwStats,
    ecc: EccErrors,
}

impl<M: Mmio> Controller<M> {
    /// Attach: read `STATUS`, `EECD`, `CTRL_EXT`, `FWSM` to refine the
    /// board info and size the NVM; validate nothing else. Changes
    /// nothing on the device. `flash` is the ICH flash register window
    /// (BAR1) for pre-SPT ICH/PCH parts; `None` otherwise.
    pub fn new(regs: M, flash: Option<M>, cfg: Config) -> Result<Self, Error> {
        let status: Status = regs.read(STATUS);
        if status.0 == u32::MAX {
            return Err(Error::Gone);
        }
        let mac_type = cfg.board.mac;
        let chip = Chip::of(mac_type);
        if chip.family == Family::Es2lan {
            return Err(Error::Unsupported(Unsupported::Es2lan));
        }
        let probe = Probe {
            is_port_b: status.get(Status::FUNC) == 1,
            lseccck: regs.read(CTRL_EXT).is_set(CtrlExt::LSECCK),
            fw_valid: regs.read(FWSM).is_set(Fwsm::FW_VALID),
            phy: PhyType::Unknown,
            quad_port_a: cfg.quad_port_a,
        };
        let board = cfg.board.refine(cfg.pci_id.device, probe);
        let media = quirks::media_for(cfg.pci_id.device);
        let (nvm, clear_aupden) = match chip.family {
            Family::I82571 => Nvm::geometry_from_eecd(regs.read(EECD), mac_type),
            Family::Ich8lan => (
                Nvm::geometry_from_flash(&regs, flash.as_ref(), mac_type)?,
                false,
            ),
            Family::Es2lan => unreachable!("rejected above"),
        };
        let mut mac = Mac::new(mac_type, media);
        mac.port_b = probe.is_port_b;
        mac.autoneg = cfg.autoneg;
        mac.forced_speed_duplex = cfg.forced_speed_duplex;
        mac.fc.requested_mode = cfg.fc;
        let mut phy = Phy::new(mac_type);
        phy.autoneg_advertised = cfg.autoneg_advertised;
        if !cfg.smart_power_down {
            phy.smart_speed = SmartSpeed::Default;
        }
        let mut sem = Semaphore::new(mac_type, nvm.word_size, &cfg.timeouts);
        sem.set_nvm(nvm.word_size, nvm.is_spi());
        let mut ich = IchState::new(cfg.pci_id.device, cfg.max_frame_size());
        ich.kmrn_lock_loss_workaround_enabled = cfg.kumeran_lock_loss && chip.kmrn_lock_loss;
        ich.eee_disable = cfg.eee_disable;
        ich.disable_k1 = cfg.disable_k1;
        // e1000e_check_options(): module parameters that become flags.
        let mut quirks = board.quirks;
        if cfg.crc_stripping {
            quirks |= Quirks::CRC_STRIPPING | Quirks::DFLT_CRC_STRIPPING;
        }
        // Everything above is computed from reads; a device that left the
        // bus part-way through gave all ones for some of them.
        if regs.read(STATUS).0 == u32::MAX {
            return Err(Error::Gone);
        }
        Ok(Self {
            regs,
            flash,
            chip,
            quirks,
            max_hw_frame_size: board.max_hw_frame_size,
            cfg,
            mac,
            phy,
            nvm,
            sem,
            ich,
            itr: Itr::from_setting(cfg.itr_setting),
            eiac_mask: Icr(0),
            pba_rx_kb: board.pba,
            tx_fifo_limit: 0,
            link: LinkState::default(),
            state: State::New,
            phy_identified: media != MediaType::Copper,
            clear_aupden,
            detected: Detected::default(),
            tx_timeout_factor: 1,
            smbi_cleared: false,
            stats: HwStats::default(),
            ecc: EccErrors::default(),
        })
    }

    // ------------------------------------------------------------------
    // Accessors
    // ------------------------------------------------------------------

    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// Quirks in effect (refined from the device).
    #[must_use]
    pub const fn quirks(&self) -> Quirks {
        self.quirks
    }
    /// The MAC component.
    #[must_use]
    pub const fn mac(&self) -> &Mac {
        &self.mac
    }
    /// The PHY component.
    #[must_use]
    pub const fn phy(&self) -> &Phy {
        &self.phy
    }
    /// The NVM component.
    #[must_use]
    pub const fn nvm(&self) -> &Nvm {
        &self.nvm
    }
    /// ICH-specific state.
    #[must_use]
    pub const fn ich(&self) -> &IchState {
        &self.ich
    }
    /// Mutable ICH state (the caller supplies the LTR capability here).
    pub fn ich_mut(&mut self) -> &mut IchState {
        &mut self.ich
    }
    /// Current state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Link state.
    #[must_use]
    pub const fn link(&self) -> LinkState {
        self.link
    }
    /// The register region (BAR0).
    pub fn mmio(&self) -> &M {
        &self.regs
    }
    /// A second register handle for a [`TxQueue`]/[`RxQueue`].
    pub fn mmio_handle(&self) -> M
    where
        M: Clone,
    {
        self.regs.clone()
    }
    /// Wait bounds.
    #[must_use]
    pub const fn timeouts(&self) -> &Timeouts {
        &self.cfg.timeouts
    }
    /// `adapter->max_frame_size`.
    #[must_use]
    pub const fn max_frame_size(&self) -> u32 {
        self.cfg.max_frame_size()
    }
    /// Largest frame the hardware takes (`max_hw_frame_size`).
    #[must_use]
    pub const fn max_hw_frame_size(&self) -> u32 {
        self.max_hw_frame_size
    }
    /// The limits a [`TxQueue`] needs, valid after [`reset`](Self::reset).
    #[must_use]
    pub fn tx_limits(&self) -> TxLimits {
        TxLimits {
            max_per_txd: self.tx_fifo_limit,
            interrupt_delay: self.cfg.tx_int_delay != 0,
            verify_tail: self.quirks.contains(Quirks::PCIM2PCI_ARBITER_WA),
        }
    }
    /// The options an [`RxQueue`] needs.
    #[must_use]
    pub fn rx_options(&self) -> RxOptions {
        RxOptions {
            format: self.cfg.rx_format,
            crc_stripped: self.quirks.contains(Quirks::CRC_STRIPPING),
            accept_errors: self.cfg.rx_all,
            verify_tail: self.quirks.contains(Quirks::PCIM2PCI_ARBITER_WA),
        }
    }
    /// Interrupt moderation state.
    #[must_use]
    pub const fn itr(&self) -> Itr {
        self.itr
    }
    /// `eiac_mask` after [`configure_msix`](Self::configure_msix).
    #[must_use]
    pub const fn eiac_mask(&self) -> Icr {
        self.eiac_mask
    }
    /// `tx_timeout_factor` for the caller's Tx hang timer (1, 10 or 16).
    #[must_use]
    pub const fn tx_timeout_factor(&self) -> u8 {
        self.tx_timeout_factor
    }
    /// The MSI-X vector layout.
    #[must_use]
    pub const fn msix_vectors(&self) -> MsixVectors {
        MsixVectors::LINUX
    }

    #[inline(always)]
    fn hw<'a, H: ?Sized>(
        regs: &'a M,
        flash: Option<&'a M>,
        cfg: &'a Config,
        hal: &'a H,
    ) -> Hw<'a, H, M> {
        Hw::new(hal, regs, flash, &cfg.timeouts, &cfg.retries)
    }

    // ------------------------------------------------------------------
    // Reset
    // ------------------------------------------------------------------

    /// `e1000e_reset()`: bring the hardware into a known good state. On the
    /// first call also performs the probe-time steps Linux does in
    /// `get_variants` that write registers or need the PHY: clearing the
    /// inter-port `SMBI` lock, clearing `EECD.AUPDEN` on flash parts, and
    /// identifying the PHY.
    ///
    /// On SPT+ Linux first calls `e1000_flush_desc_rings()`; call
    /// [`flush_desc_rings`](Self::flush_desc_rings) with the function's
    /// configuration space before this if the device may be in the faulty
    /// state.
    pub async fn reset<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<(), Error> {
        let r = self.reset_inner(hal).await;
        let to = if r.is_ok() {
            State::Reset
        } else {
            State::Failed
        };
        lifecycle::enter(hal, &mut self.state, to);
        r
    }

    async fn reset_inner<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<(), Error> {
        let Self {
            regs,
            flash,
            cfg,
            quirks,
            mac,
            phy,
            nvm,
            sem,
            ich,
            ..
        } = self;
        let hw = Self::hw(regs, flash.as_ref(), cfg, hal);
        if hw.is_gone() {
            return Err(Error::Gone);
        }
        // Probe-time register writes (e1000_init_mac_params_82571 /
        // e1000_init_nvm_params_82571).
        if !self.smbi_cleared && self.chip.smbi_init != SmbiInit::None {
            lan::clear_smbi_on_init(&hw, mac.mac_type);
            self.smbi_cleared = true;
        }
        if self.clear_aupden {
            hw.modify(EECD, |e| e.without(Eecd::AUPDEN));
            self.clear_aupden = false;
        }
        if !self.phy_identified {
            match self.chip.family {
                Family::I82571 => lan::get_phy_id(&hw, phy, sem).await?,
                Family::Ich8lan => {
                    if mac.mac_type >= MacType::Pchlan {
                        pch::identify_phy_pch(&hw, phy, sem, ich).await?;
                    } else {
                        pch::identify_phy_ich8(&hw, phy, sem).await?;
                    }
                    // get_variants_ich8lan: refine with the PHY type.
                    let probe = Probe {
                        is_port_b: mac.port_b,
                        lseccck: hw.read(CTRL_EXT).is_set(CtrlExt::LSECCK),
                        fw_valid: hw.read(FWSM).is_set(Fwsm::FW_VALID),
                        phy: phy.kind,
                        quad_port_a: cfg.quad_port_a,
                    };
                    let refined = cfg.board.refine(cfg.pci_id.device, probe);
                    *quirks = refined.quirks;
                    self.max_hw_frame_size = refined.max_hw_frame_size;
                }
                Family::Es2lan => return Err(Error::Unsupported(Unsupported::Es2lan)),
            }
            self.phy_identified = true;
            log!(
                hal,
                Info,
                "{} {:?} media {:?} PHY {:?} id {:#010x} rev {} NVM {:?} {} words quirks {:?}",
                cfg.pci_id,
                mac.mac_type,
                mac.media,
                phy.kind,
                phy.id,
                phy.revision,
                nvm.kind,
                nvm.word_size,
                quirks
            );
        }

        // --- e1000e_reset() proper ---
        let max_frame = cfg.max_frame_size();
        // reset Packet Buffer Allocation to default
        hw.write(PBA, Pba(cfg.board.pba));
        let mut pba_rx = cfg.board.pba;
        if let Some(rx) = mac::pba_for_frame(hw.read(PBA).0, max_frame) {
            pba_rx = rx;
            hw.write(PBA, Pba(rx));
        }
        // flow control settings
        let th = mac::fc_thresholds(
            mac.mac_type,
            pba_rx,
            max_frame,
            cfg.jumbo(),
            quirks.contains(Quirks::DISABLE_FC_PAUSE_TIME),
        );
        if let Some(p) = th.pba_rx_kb {
            pba_rx = p;
            hw.write(PBA, Pba(p));
        }
        mac.fc.high_water = th.high_water;
        mac.fc.low_water = th.low_water;
        mac.fc.pause_time = th.pause_time;
        mac.fc.refresh_time = th.refresh_time;
        mac.fc.send_xon = true;
        if let Some(m) = mac.fc.requested_mode {
            mac.fc.current_mode = m;
        }
        self.pba_rx_kb = pba_rx;
        // Alignment of Tx data is on an arbitrary byte boundary with the
        // maximum size per Tx descriptor limited only to the transmit
        // allocation of the packet buffer minus 96 bytes with an upper
        // limit of 24KB due to receive synchronization limitations.
        self.tx_fifo_limit = mac::tx_fifo_limit(hw.read(PBA).0);
        // Disable Adaptive Interrupt Moderation if 2 full packets cannot fit
        // in receive buffer.
        let msix = cfg.int_mode == IntMode::MsiX;
        if self.itr.is_adaptive() {
            if max_frame * 2 > (pba_rx << 10) {
                if !self.detected.aim_disabled {
                    log!(hal, Info, "Interrupt Throttle Rate off");
                    self.detected.aim_disabled = true;
                    irq::write_itr(hw.regs, msix, 0);
                }
            } else if self.detected.aim_disabled {
                log!(hal, Info, "Interrupt Throttle Rate on");
                self.detected.aim_disabled = false;
                self.itr.itr = 20000;
                irq::write_itr(hw.regs, msix, 20000);
            }
        }
        // Allow time for pending master requests to run: mac.ops.reset_hw
        match self.chip.family {
            Family::I82571 => {
                if let Some(alt) = lan::reset_hw(&hw, mac, nvm, sem).await? {
                    mac.addr = alt;
                }
                self.detected.laa_present = self.chip.laa_copy;
            }
            Family::Ich8lan => pch::reset_hw(&hw, mac, phy, nvm, sem, ich).await?,
            Family::Es2lan => return Err(Error::Unsupported(Unsupported::Es2lan)),
        }
        // e1000_probe() reads the MAC address between reset_hw and the first
        // init_hw (e1000e_read_mac_addr); do the same the first time through so
        // init_rx_addrs() does not clear RAR[0] with an unknown address.
        if mac.addr == [0; 6] {
            if self.chip.laa_copy
                && let Some(alt) = nvm.check_alt_mac_addr(&hw, sem, mac.port_b).await?
            {
                Mac::rar_set(hw.regs, &alt, 0);
            }
            let addr = Nvm::read_mac_addr_rar0(&hw);
            mac.perm_addr = addr;
            mac.addr = addr;
        }
        // For parts with AMT enabled, let the firmware know that the
        // network interface is in control
        if quirks.contains(Quirks::HAS_AMT) {
            Self::get_hw_control_regs(hw.regs, *quirks);
        }
        hw.write(WUC, 0);
        // mac.ops.init_hw
        let init = match self.chip.family {
            Family::I82571 => {
                lan::init_hw(&hw, mac, phy, nvm, sem, self.detected.laa_present, 0).await
            }
            Family::Ich8lan => pch::init_hw(&hw, mac, phy, nvm, sem, ich).await,
            Family::Es2lan => Err(Error::Unsupported(Unsupported::Es2lan)),
        };
        if let Err(e) = init {
            log!(hal, Error, "hardware error: {e}");
        }
        // e1000_update_mng_vlan(): manageability VLAN is a gap.
        // Enable h/w to recognize an 802.1Q VLAN Ethernet packet
        hw.write(VET, regs::ETH_P_8021Q);
        mac.reset_adaptive(&hw);
        // e1000e_systim_reset(): PTP is a gap.
        // Set EEE advertisement as appropriate
        if quirks.contains(Quirks::HAS_EEE) {
            let adv_addr = match phy.kind {
                PhyType::I82579 => Some(pr::I82579_EEE_ADVERTISEMENT),
                PhyType::I217 => Some(pr::I217_EEE_ADVERTISEMENT),
                _ => None,
            };
            if let Some(a) = adv_addr {
                sem.acquire_phy(&hw).await?;
                let v = if ich.eee_disable { 0 } else { cfg.eee_advert };
                let r = pch::write_emi_reg_locked(&hw, phy, a, v).await;
                sem.release_phy(&hw);
                r?;
            } else {
                log!(hal, Error, "invalid PHY type setting EEE advertisement");
            }
        }
        // speed up time to link by disabling smart power down
        if quirks.contains(Quirks::HAS_SMART_POWER_DOWN)
            && !cfg.smart_power_down
            && mac.media == MediaType::Copper
        {
            // ignore the return value: nothing different we would do if it failed
            hw::ignore(
                hal,
                Step::SmartPowerDown,
                phy.modify(&hw, sem, pr::IGP02E1000_PHY_POWER_MGMT, |v| {
                    v & !pr::IGP02E1000_PM_SPD
                })
                .await,
            );
        }
        if mac.mac_type >= MacType::PchSpt && cfg.int_mode == IntMode::Legacy {
            hw.modify(regs::FEXTNVM7, |v| v | regs::ich::FEXTNVM7_SIDE_CLK_UNGATE);
            hw.modify(regs::FEXTNVM9, |v| {
                v | regs::ich::FEXTNVM9_IOSFSB_CLKGATE_DIS | regs::ich::FEXTNVM9_IOSFSB_CLKREQ_DIS
            });
        }
        self.link = LinkState::default();
        self.detected.restart_now = false;
        mac.get_link_status = true;
        // The steps above discard some results the way Linux does (hw::ignore)
        // and read others without a wait that would notice all ones.
        if hw.is_gone() {
            return Err(Error::Gone);
        }
        Ok(())
    }

    /// `e1000_flush_desc_rings()` (SPT+): read `PCICFG_DESC_RING_STATUS`
    /// from the function's configuration space; if `FLUSH_DESC_REQUIRED` is
    /// set and the Tx ring is programmed, flush the Tx ring, read the word
    /// again, and flush the Rx ring too if the bit is still set. Call it
    /// before [`reset`](Self::reset) when the device may be in the faulty
    /// state.
    pub async fn flush_desc_rings<H, C, Q, D>(
        &mut self,
        hal: &H,
        tx: &mut TxQueue<Q, D>,
        pci: &C,
    ) -> Result<(), Error>
    where
        H: Hal + ?Sized,
        C: PciConfig + ?Sized,
        Q: Mmio,
        D: hw::DmaBuffer,
    {
        let hw = Self::hw(&self.regs, self.flash.as_ref(), &self.cfg, hal);
        // First, disable MULR fix in FEXTNVM11
        hw.modify(regs::FEXTNVM11, |v| {
            v | regs::ich::FEXTNVM11_DISABLE_MULR_FIX
        });
        // do nothing if we're not in faulty state, or if the queue is empty
        let tdlen_v = hw.read(tdlen(0));
        let hang_state = pci.read16(regs::PCICFG_DESC_RING_STATUS);
        if hang_state & regs::FLUSH_DESC_REQUIRED == 0 || tdlen_v == 0 {
            return Ok(());
        }
        // e1000_flush_tx_ring(): enable Tx, queue one descriptor pointing
        // at the ring itself, kick, wait.
        hw.modify(TCTL, |t| t.with(Tctl::EN, 1));
        let ring_addr = tx.bus_addr();
        let flushed = tx
            .transmit(
                hal,
                core::iter::once(crate::tx::Segment::new(ring_addr, 512)),
                crate::tx::TxFlags::default(),
            )
            .map_err(Error::from);
        hw::ignore(hal, Step::FlushTx, flushed);
        hw.sleep(self.cfg.timeouts.flush_tx).await;
        // recheck, maybe the fault is caused by the rx ring
        if pci.read16(regs::PCICFG_DESC_RING_STATUS) & regs::FLUSH_DESC_REQUIRED != 0 {
            // e1000_flush_rx_ring()
            let rctl = hw.read(RCTL);
            hw.write(RCTL, rctl.without(Rctl::EN));
            hw.flush();
            hw.sleep(self.cfg.timeouts.flush_rx).await;
            hw.modify(rxdctl(0), |v| {
                (v & 0xFFFF_C000) | 0x1F | (1 << 8) | regs::RXDCTL_THRESH_UNIT_DESC
            });
            hw.write(RCTL, rctl.with(Rctl::EN, 1));
            hw.flush();
            hw.sleep(self.cfg.timeouts.flush_rx).await;
            hw.write(RCTL, rctl.without(Rctl::EN));
        }
        Ok(())
    }

    // ------------------------------------------------------------------
    // MAC address, NVM
    // ------------------------------------------------------------------

    /// `e1000e_read_mac_addr()`: on 82571 install the alternate address if
    /// present, then read `RAR[0]`. Records `perm_addr` and `addr`.
    pub async fn read_mac_addr<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
    ) -> Result<[u8; 6], Error> {
        let hw = Self::hw(&self.regs, self.flash.as_ref(), &self.cfg, hal);
        if self.chip.laa_copy
            && let Some(alt) = self
                .nvm
                .check_alt_mac_addr(&hw, &mut self.sem, self.mac.port_b)
                .await?
        {
            Mac::rar_set(hw.regs, &alt, 0);
        }
        let addr = Nvm::read_mac_addr_rar0(&hw);
        if hw.is_gone() {
            return Err(Error::Gone);
        }
        self.mac.perm_addr = addr;
        self.mac.addr = addr;
        Ok(addr)
    }

    /// The MAC address words of the NVM (what the hardware loaded into
    /// `RAR[0]` at reset); independent of the RAR contents.
    pub async fn read_mac_addr_from_nvm<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
    ) -> Result<[u8; 6], Error> {
        let hw = Self::hw(&self.regs, self.flash.as_ref(), &self.cfg, hal);
        self.nvm.read_mac_addr_words(&hw, &mut self.sem).await
    }

    /// `e1000_set_mac()`: program a locally administered address into
    /// `RAR[0]` (and `RAR[14]` on 82571, `FLAG_RESET_OVERWRITES_LAA`).
    pub fn set_mac_addr(&mut self, addr: [u8; 6]) {
        let regs = &self.regs;
        self.mac.addr = addr;
        Mac::rar_set(regs, &addr, 0);
        if self.quirks.contains(Quirks::RESET_OVERWRITES_LAA) {
            // e1000e_set_laa_state_82571(hw, true)
            self.detected.laa_present = true;
            Mac::rar_set(regs, &addr, usize::from(self.mac.rar_entry_count) - 1);
        }
    }

    /// `e1000_validate_nvm_checksum()`.
    pub async fn validate_nvm_checksum<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
    ) -> Result<(), Error> {
        let hw = Self::hw(&self.regs, self.flash.as_ref(), &self.cfg, hal);
        let r = self.nvm.validate_checksum(&hw, &mut self.sem).await;
        if r.is_err() {
            // e1000_probe(): "The NVM Checksum Is Not Valid" (fatal there; a
            // caller here may choose to continue, as the e1000e_eeprom_checks
            // warning path does).
            log!(hal, Error, "The NVM Checksum Is Not Valid");
        }
        r
    }

    /// Read NVM words (`e1000_read_nvm()`).
    pub async fn read_nvm<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        offset: u16,
        data: &mut [u16],
    ) -> Result<(), Error> {
        let hw = Self::hw(&self.regs, self.flash.as_ref(), &self.cfg, hal);
        self.nvm.read(&hw, &mut self.sem, offset, data).await
    }

    /// Read a PHY register (`e1e_rphy()`).
    pub async fn read_phy<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        offset: u32,
    ) -> Result<u16, Error> {
        let hw = Self::hw(&self.regs, self.flash.as_ref(), &self.cfg, hal);
        self.phy.read(&hw, &mut self.sem, offset).await
    }

    /// Write a PHY register (`e1e_wphy()`).
    pub async fn write_phy<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        offset: u32,
        data: u16,
    ) -> Result<(), Error> {
        let hw = Self::hw(&self.regs, self.flash.as_ref(), &self.cfg, hal);
        self.phy.write(&hw, &mut self.sem, offset, data).await
    }

    // ------------------------------------------------------------------
    // Hardware control (firmware handshake)
    // ------------------------------------------------------------------

    fn get_hw_control_regs(regs: &M, quirks: Quirks) {
        if quirks.contains(Quirks::HAS_SWSM_ON_LOAD) {
            regs.modify(SWSM, |s| s.with(Swsm::DRV_LOAD, 1));
        } else if quirks.contains(Quirks::HAS_CTRLEXT_ON_LOAD) {
            regs.modify(CTRL_EXT, |c| c.with(CtrlExt::DRV_LOAD, 1));
        }
    }

    /// `e1000e_get_hw_control()`: tell firmware the driver has taken over.
    pub fn get_hw_control(&self) {
        let regs = &self.regs;
        Self::get_hw_control_regs(regs, self.quirks);
    }

    /// `e1000e_release_hw_control()`.
    pub fn release_hw_control(&self) {
        let regs = &self.regs;
        if self.quirks.contains(Quirks::HAS_SWSM_ON_LOAD) {
            regs.modify(SWSM, |s| s.without(Swsm::DRV_LOAD));
        } else if self.quirks.contains(Quirks::HAS_CTRLEXT_ON_LOAD) {
            regs.modify(CTRL_EXT, |c| c.without(CtrlExt::DRV_LOAD));
        }
    }

    // ------------------------------------------------------------------
    // Rings
    // ------------------------------------------------------------------

    /// `e1000_configure()`: filters, Tx, `RCTL`, Rx. The caller then posts
    /// Rx buffers (`refill` + `kick`) and calls [`up`](Self::up).
    pub async fn configure<H, Q, D>(
        &mut self,
        hal: &H,
        tx: &mut TxQueue<Q, D>,
        rx: &mut RxQueue<Q, D>,
        mode: RxMode<'_>,
    ) -> Result<(), Error>
    where
        H: Hal + ?Sized,
        Q: Mmio,
        D: hw::DmaBuffer,
    {
        // The rings the caller built (zeroed by `TxQueue::new`/`RxQueue::new`)
        // are visible before the first register write (linux: writel()).
        hal.fence(Fence::DmaWrite);
        self.set_rx_mode(mode);
        // e1000_restore_vlan(), e1000_init_manageability_pt(): gaps.
        self.configure_tx(hal, tx);
        self.configure_rx(hal, rx).await
    }

    /// `e1000_configure_tx()`. Zeroes the ring and fences before
    /// programming its registers.
    pub fn configure_tx<B: Barrier + ?Sized, Q: Mmio, D: hw::DmaBuffer>(
        &mut self,
        hal: &B,
        tx: &mut TxQueue<Q, D>,
    ) {
        let regs = &self.regs;
        let n = usize::from(tx.index());
        let base = tx.bus_addr().0;
        // The zeroed ring is visible before the device learns where it is
        // (linux: the wmb() in the writel() of TDBAL).
        tx.reset();
        hal.fence(Fence::DmaWrite);
        regs.write(tdbal(n), base as u32);
        regs.write(tdbah(n), (base >> 32) as u32);
        regs.write(tdlen(n), tx.len_bytes());
        regs.write(tdh(n), 0);
        regs.write(tdt(n), 0);
        tx.set_limits(self.tx_limits());
        // Set the Tx Interrupt Delay register; Tx irq moderation
        regs.write(TIDV, self.cfg.tx_int_delay);
        regs.write(TADV, self.cfg.tx_abs_int_delay);
        if self.quirks.contains(Quirks::DMA_BURST) {
            regs.modify(txdctl(n), |t| {
                let keep = t
                    .without(regs::Txdctl::PTHRESH)
                    .without(regs::Txdctl::HTHRESH)
                    .without(regs::Txdctl::WTHRESH);
                regs::Txdctl(keep.0 | regs::TXDCTL_DMA_BURST_ENABLE)
            });
        }
        // erratum work around: set txdctl the same for both queues
        let same = regs.read(txdctl(0));
        regs.write(txdctl(1), same);
        // Program the Transmit Control Register
        let mut tctl = regs
            .read(TCTL)
            .with(Tctl::CT, regs::COLLISION_THRESHOLD)
            .with(Tctl::PSP, 1)
            .with(Tctl::RTLC, 1);
        if self.quirks.contains(Quirks::TARC_SPEED_MODE_BIT) {
            // set the speed mode bit, we'll clear it if we're not at gigabit link later
            regs.modify(tarc(0), |t| t | lan::TARC0_SPEED_MODE_BIT);
        }
        // errata: program both queues to unweighted RR
        if self.quirks.contains(Quirks::TARC_SET_BIT_ZERO) {
            regs.modify(tarc(0), |t| t | 1);
            regs.modify(tarc(1), |t| t | 1);
        }
        tctl = Tctl(tctl.0);
        regs.write(TCTL, tctl);
        Mac::config_collision_dist(regs);
        // SPT and KBL Si errata workaround to avoid data corruption
        if self.chip.tx_corruption_errata {
            regs.modify(IOSFPC, |v| v | Rctl(0).with(Rctl::RDMTS, 1).0);
            regs.modify(tarc(0), |t| {
                (t & !regs::ich::TARC0_CB_MULTIQ_3_REQ) | regs::ich::TARC0_CB_MULTIQ_2_REQ
            });
        }
    }

    /// `e1000_setup_rctl()` + `e1000_configure_rx()`: `RCTL` (without
    /// packet split), `RFCTL.EXTEN`, `RXDCTL` bursting, delay timers, ITR,
    /// auto-mask, the ring registers, `RXCSUM`, then `RCTL.EN`.
    pub async fn configure_rx<H: Hal + ?Sized, Q: Mmio, D: hw::DmaBuffer>(
        &mut self,
        hal: &H,
        rx: &mut RxQueue<Q, D>,
    ) -> Result<(), Error> {
        let Self {
            regs,
            flash,
            cfg,
            quirks,
            mac,
            phy,
            sem,
            ..
        } = self;
        let hw = Self::hw(regs, flash.as_ref(), cfg, hal);
        // Workaround Si errata on PCHx - configure jumbo frame flow.
        if mac.mac_type >= MacType::Pch2lan
            && let Err(e) = pch::lv_jumbo_workaround(&hw, mac, phy, sem, cfg.jumbo()).await
        {
            log!(
                hal,
                Debug,
                "failed to enable|disable jumbo frame workaround mode: {e}"
            );
        }
        // --- e1000_setup_rctl() ---
        let mut rctl = hw.read(RCTL);
        rctl = rctl
            .with(Rctl::MO, mac.mc_filter_type)
            .with(Rctl::EN, 1)
            .with(Rctl::BAM, 1)
            .with(Rctl::LBM, 0)
            .with(Rctl::RDMTS, 0)
            .without(Rctl::SBP)
            .with(Rctl::LPE, u32::from(cfg.jumbo()))
            .with(
                Rctl::SECRC,
                u32::from(quirks.contains(Quirks::CRC_STRIPPING)),
            );
        // Workaround Si errata on 82577 PHY - configure IPG for jumbos
        if phy.kind == PhyType::I82577 && rctl.is_set(Rctl::LPE) {
            hw::ignore(
                hal,
                Step::JumboIpg,
                phy.modify(&hw, sem, phy::PhyReg::new(770, 26), |v| {
                    (v & 0xfff8) | (1 << 2)
                })
                .await,
            );
            let v22 = phy.read(&hw, sem, 22u32).await.unwrap_or(0);
            hw::ignore(
                hal,
                Step::JumboIpg,
                phy.write(&hw, sem, 0x10u32, 0x2823).await,
            );
            hw::ignore(
                hal,
                Step::JumboIpg,
                phy.write(&hw, sem, 0x11u32, 0x0003).await,
            );
            hw::ignore(
                hal,
                Step::JumboIpg,
                phy.write(&hw, sem, 22u32, (v22 & 0x0fff) | (1 << 14)).await,
            );
        }
        let (bsize, bsex) = cfg.rx_buffer_len.rctl_encoding();
        rctl = rctl
            .with(Rctl::BSIZE, bsize)
            .with(Rctl::BSEX, bsex)
            .with(Rctl::DTYP, 0);
        // Enable Extended Status in all Receive Descriptors
        hw.modify(RFCTL, |r| {
            r.with(Rfctl::EXTEN, u32::from(cfg.rx_format == RxFormat::Extended))
        });
        // Packet split (e1000_alloc_rx_buffers_ps) is a gap; rx_ps_pages = 0.
        if cfg.rx_all {
            rctl = rctl
                .with(Rctl::SBP, 1)
                .with(Rctl::BAM, 1)
                .with(Rctl::PMCF, 1)
                .without(Rctl::VFE)
                .without(Rctl::DPF)
                .without(Rctl::CFIEN);
        }
        hw.write(RCTL, rctl);
        self.detected.restart_now = false;
        // --- e1000_configure_rx() ---
        // disable receives while setting up the descriptors
        let rctl = hw.read(RCTL);
        if !quirks.contains(Quirks::NO_DISABLE_RX) {
            hw.write(RCTL, rctl.without(Rctl::EN));
        }
        hw.flush();
        hw.sleep(cfg.timeouts.rctl_disable_settle).await;
        if quirks.contains(Quirks::DMA_BURST) {
            hw.write(rxdctl(0), regs::RXDCTL_DMA_BURST_ENABLE);
            hw.write(rxdctl(1), regs::RXDCTL_DMA_BURST_ENABLE);
        }
        hw.write(RDTR, cfg.rx_int_delay);
        hw.write(RADV, cfg.rx_abs_int_delay);
        if cfg.itr_setting != 0 && self.itr.itr != 0 {
            irq::write_itr(hw.regs, cfg.int_mode == IntMode::MsiX, self.itr.itr);
        }
        // Auto-Mask interrupts upon ICR access
        hw.modify(CTRL_EXT, |c| c.with(CtrlExt::IAME, 1));
        hw.write(IAM, u32::MAX);
        hw.flush();
        let n = usize::from(rx.index());
        let base = rx.bus_addr().0;
        // The zeroed ring is visible before the device learns where it is
        // (linux: the wmb() in the writel() of RDBAL).
        rx.reset();
        hal.fence(Fence::DmaWrite);
        hw.write(rdbal(n), base as u32);
        hw.write(rdbah(n), (base >> 32) as u32);
        hw.write(rdlen(n), rx.len_bytes());
        hw.write(rdh(n), 0);
        hw.write(rdt(n), 0);
        rx.set_options(RxOptions {
            format: cfg.rx_format,
            crc_stripped: quirks.contains(Quirks::CRC_STRIPPING),
            accept_errors: cfg.rx_all,
            verify_tail: quirks.contains(Quirks::PCIM2PCI_ARBITER_WA),
        });
        // Enable Receive Checksum Offload for TCP and UDP
        hw.modify(RXCSUM, |r| {
            r.with(Rxcsum::TUOFL, u32::from(cfg.rx_checksum))
        });
        // With jumbo frames, excessive C-state transition latencies result
        // in dropped transactions (the pm_qos request is the caller's).
        if cfg.jumbo() && quirks.contains(Quirks::IS_ICH) {
            hw.modify(rxdctl(0), |v| v | 0x3 | (1 << 8));
        }
        // Enable Receives
        hw.write(RCTL, rctl);
        if hw.is_gone() {
            return Err(Error::Gone);
        }
        Ok(())
    }

    /// `e1000e_set_rx_mode()`: promiscuous/multicast bits, the MTA, the
    /// spare RARs, VLAN filter and strip.
    pub fn set_rx_mode(&mut self, mode: RxMode<'_>) {
        let regs = &self.regs;
        let mut rctl = regs.read(RCTL).without(Rctl::UPE).without(Rctl::MPE);
        if mode.promiscuous {
            rctl = rctl.with(Rctl::UPE, 1).with(Rctl::MPE, 1);
            // Do not hardware filter VLANs in promisc mode
            rctl = rctl.without(Rctl::VFE).without(Rctl::CFIEN);
        } else {
            if mode.all_multicast {
                rctl = rctl.with(Rctl::MPE, 1);
            } else {
                self.mac.update_mc_addr_list(regs, mode.multicast);
            }
            if self.quirks.contains(Quirks::HAS_HW_VLAN_FILTER) && mode.vlan_filter {
                rctl = rctl.with(Rctl::VFE, 1).with(Rctl::CFIEN, 1);
            }
            // e1000e_write_uc_addr_list(): spare RARs, written in reverse
            // order; the leftovers zeroed. Insufficient space -> UPE.
            let mut spare = usize::from(self.mac.rar_entry_count) - 1;
            if self.quirks.contains(Quirks::RESET_OVERWRITES_LAA) {
                spare -= 1;
            }
            if mode.unicast.len() > spare {
                rctl = rctl.with(Rctl::UPE, 1);
            } else {
                let mut idx = spare;
                for a in mode.unicast {
                    Mac::rar_set(regs, a, idx);
                    idx -= 1;
                }
                while idx > 0 {
                    regs.write(rah(idx), regs::Rah(0));
                    regs.write(ral(idx), 0);
                    idx -= 1;
                }
                flush(regs);
            }
        }
        regs.write(RCTL, rctl);
        regs.modify(CTRL, |c| c.with(Ctrl::VME, u32::from(mode.vlan_strip)));
    }

    /// `e1000_vlan_rx_add_vid()` / `e1000_vlan_rx_kill_vid()`: set or clear
    /// a VLAN id in the filter table.
    pub fn set_vlan_filter(&self, vid: u16, on: bool) {
        let regs = &self.regs;
        let index = usize::from((vid >> 5) & 0x7F);
        let bit = 1u32 << (vid & 0x1F);
        let v = regs.read(vfta(index));
        Mac::write_vfta(regs, index, if on { v | bit } else { v & !bit });
    }

    // ------------------------------------------------------------------
    // Up / down
    // ------------------------------------------------------------------

    /// `e1000e_up()` after `e1000_configure()`: MSI-X vectors if in use,
    /// enable interrupts, and trigger an LSC so the watchdog runs.
    pub fn up<H: Diag + ?Sized>(&mut self, hal: &H) {
        if self.cfg.int_mode == IntMode::MsiX {
            self.configure_msix();
        }
        self.irq_enable();
        self.trigger_lsc();
        lifecycle::enter(hal, &mut self.state, State::Up);
    }

    /// `e1000e_down(reset = false)`: stop Rx/Tx, mask interrupts, flush
    /// partial descriptor writebacks, forget link. The caller resets its
    /// queues (`TxQueue::reset`, `RxQueue::reset`) afterwards.
    pub async fn down<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) {
        let hw = Self::hw(&self.regs, self.flash.as_ref(), &self.cfg, hal);
        let rctl = hw.read(RCTL);
        if !self.quirks.contains(Quirks::NO_DISABLE_RX) {
            hw.write(RCTL, rctl.without(Rctl::EN));
        }
        hw.modify(TCTL, |t| t.without(Tctl::EN));
        hw.flush();
        hw.sleep(self.cfg.timeouts.after_tx_rx_disable).await;
        irq::irq_disable(hw.regs, self.cfg.int_mode == IntMode::MsiX);
        self.flush_descriptors();
        self.link = LinkState::default();
        if self.mac.mac_type >= MacType::Pch2lan && self.cfg.jumbo() {
            let Self { mac, phy, sem, .. } = self;
            if let Err(e) = pch::lv_jumbo_workaround(&hw, mac, phy, sem, false).await {
                log!(
                    hal,
                    Debug,
                    "failed to disable jumbo frame workaround mode: {e}"
                );
            }
        }
        lifecycle::enter(hal, &mut self.state, State::Down);
    }

    /// `e1000e_flush_descriptors()`: on `DMA_BURST` parts, force pending
    /// descriptor writebacks with `TIDV.FPD`/`RDTR.FPD` (written twice).
    pub fn flush_descriptors(&self) {
        if !self.quirks.contains(Quirks::DMA_BURST) {
            return;
        }
        let regs = &self.regs;
        for _ in 0..2 {
            regs.write(TIDV, self.cfg.tx_int_delay | regs::FPD);
            regs.write(RDTR, self.cfg.rx_int_delay | regs::FPD);
            flush(regs);
        }
    }

    // ------------------------------------------------------------------
    // Interrupts
    // ------------------------------------------------------------------

    /// `e1000_configure_msix()`. Records `eiac_mask`.
    pub fn configure_msix(&mut self) {
        self.eiac_mask = irq::configure_msix(
            &self.regs,
            self.mac.mac_type,
            MsixVectors::LINUX,
            self.itr.itr,
            self.itr.itr,
        );
    }
    /// `e1000_irq_enable()`.
    pub fn irq_enable(&self) {
        irq::irq_enable(
            &self.regs,
            self.cfg.int_mode,
            self.eiac_mask,
            self.mac.mac_type,
        );
    }
    /// `e1000_irq_disable()`.
    pub fn irq_disable(&self) {
        irq::irq_disable(&self.regs, self.cfg.int_mode == IntMode::MsiX);
    }
    /// `e1000e_trigger_lsc()`: fire a link status change interrupt to start
    /// the watchdog.
    pub fn trigger_lsc(&self) {
        let mut c = Icr(0).with(Icr::LSC, 1);
        if self.cfg.int_mode == IntMode::MsiX {
            c = c.with(Icr::OTHER, 1);
        }
        irq::set_causes(&self.regs, c);
    }
    /// The interrupt context for this controller: a clone of the register
    /// handle and the masks fixed at attach (`docs/cohesion-pass-4.md`
    /// D5.2). Hand it to the interrupt handler; it never needs the
    /// controller, so a long control operation cannot hold it up.
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle::new(
            self.regs.clone(),
            self.mac.mac_type,
            self.cfg.int_mode,
            self.quirks.contains(Quirks::RX_NEEDS_RESTART),
        )
    }

    /// [`IrqHandle::take_irq`] through the controller's own register
    /// handle, for a caller that polls from the control context.
    pub fn take_irq(&self) -> Irq {
        IrqHandle::new(
            &self.regs,
            self.mac.mac_type,
            self.cfg.int_mode,
            self.quirks.contains(Quirks::RX_NEEDS_RESTART),
        )
        .take_irq()
    }

    /// Apply what the interrupt context read (the rest of `e1000_intr()`):
    /// an LSC or Rx sequence error sets `get_link_status` so the next
    /// [`watchdog`](Self::watchdog) re-checks the link; a receiver the
    /// handle stopped is restarted by the watchdog.
    pub fn on_irq(&mut self, irq: &Irq) {
        if irq.events.link_change || irq.events.rx_seq_error {
            self.mac.get_link_status = true;
        }
        if irq.rx_stopped {
            self.detected.restart_now = true;
        }
    }

    /// Re-arm the "other" vector after its handler in MSI-X mode
    /// (`e1000_msix_other()`).
    pub fn rearm_other(&self) {
        IrqHandle::new(&self.regs, self.mac.mac_type, self.cfg.int_mode, false).rearm_other();
    }
    /// Re-arm a queue vector after its handler (`ew32(IMS, ring->ims_val)`).
    pub fn rearm_queue(&self, causes: Icr) {
        irq::unmask(&self.regs, causes);
    }

    /// `e1000_set_itr()` + `e1000e_write_itr()`: feed this interrupt's
    /// traffic to the moderation algorithm and program the result.
    pub fn update_itr(&mut self, tx_packets: u32, tx_bytes: u32, rx_packets: u32, rx_bytes: u32) {
        let gigabit = self.link.speed == Some(Speed::M1000);
        if let Some(itr) = self.itr.step(
            gigabit,
            self.detected.aim_disabled,
            tx_packets,
            tx_bytes,
            rx_packets,
            rx_bytes,
        ) {
            irq::write_itr(&self.regs, self.cfg.int_mode == IntMode::MsiX, itr);
        }
    }

    /// The watchdog's "simple mode" throttle (`itr_setting == 4`) from
    /// the good-octet deltas since the last tick.
    pub fn update_simple_itr(&self, gotc: u32, gorc: u32) {
        if self.cfg.itr_setting == 4 {
            irq::write_itr(
                &self.regs,
                self.cfg.int_mode == IntMode::MsiX,
                irq::simple_itr(gotc, gorc),
            );
        }
    }

    // ------------------------------------------------------------------
    // Link
    // ------------------------------------------------------------------

    /// `e1000e_has_link()`: run the media's link check.
    pub async fn has_link<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<bool, Error> {
        let Self {
            chip,
            regs,
            flash,
            cfg,
            mac,
            phy,
            sem,
            ich,
            ..
        } = self;
        let hw = Self::hw(regs, flash.as_ref(), cfg, hal);
        let r = match mac.media {
            MediaType::Copper => {
                if !mac.get_link_status {
                    return Ok(true);
                }
                match chip.family {
                    Family::Ich8lan => pch::check_for_copper_link(&hw, mac, phy, sem, ich).await,
                    Family::I82571 | Family::Es2lan => {
                        mac.check_for_copper_link(&hw, phy, sem).await
                    }
                }
            }
            MediaType::Fiber => mac.check_for_fiber_link(&hw),
            MediaType::InternalSerdes => match chip.family {
                Family::I82571 => lan::check_serdes_link(&hw, mac).await,
                Family::Ich8lan | Family::Es2lan => mac.check_for_serdes_link(&hw).await,
            },
        };
        match r {
            Ok(up) => Ok(up),
            Err(Error::Device(Fault::ForcedLink)) if mac.media == MediaType::Copper => {
                // -E1000_ERR_CONFIG from a forced link: link is up.
                Ok(!mac.get_link_status)
            }
            Err(e) => {
                if phy.kind == PhyType::Igp3
                    && hw.read(CTRL).0 & regs::PhyCtrl(0).with(regs::PhyCtrl::GBE_DISABLE, 1).0 != 0
                {
                    log!(hal, Info, "gigabit has been disabled, downgrading speed");
                }
                Err(e)
            }
        }
    }

    /// The link half of `e1000_watchdog_task()`: detect transitions,
    /// program speed-dependent bits, enable the transmitter on link up,
    /// run the 82574 PHY hang check, keep the LAA in `RAR[0]`.
    ///
    /// Timer-shaped work returns its schedule instead of sleeping: the
    /// result carries what changed and when the watchdog wants to run
    /// next (`now` plus [`Timeouts::watchdog_interval`], Linux's
    /// `mod_timer(.., jiffies + 2 * HZ)`). Run it then, or earlier after
    /// an [`Irq`] with a link change.
    pub async fn watchdog<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        now: Instant,
    ) -> Result<(LinkEvent, Instant), Error> {
        let ev = match self.watchdog_tick(hal).await {
            Err(Error::Gone) => {
                self.mark_failed(hal);
                return Err(Error::Gone);
            }
            r => r?,
        };
        Ok((ev, now.saturating_add(self.cfg.timeouts.watchdog_interval)))
    }

    async fn watchdog_tick<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
    ) -> Result<LinkEvent, Error> {
        let link = self.has_link(hal).await?;
        let hw = Self::hw(&self.regs, self.flash.as_ref(), &self.cfg, hal);
        let mut event = LinkEvent::NoChange;
        if link && self.link.up {
            // make sure the receive unit is started
            if self.quirks.contains(Quirks::RX_NEEDS_RESTART) && self.detected.restart_now {
                hw.modify(RCTL, |r| r.with(Rctl::EN, 1));
                self.detected.restart_now = false;
            }
        } else if link {
            // Checking if MAC is in DMoff state (FW_VALID parts)
            if hw.read(FWSM).is_set(Fwsm::FW_VALID) && hw.read(STATUS).is_set(Status::PCIM_STATE) {
                let t = self.cfg.timeouts;
                let r = hw::wait::bit(
                    hw.hal,
                    Wait::DmoffExit,
                    hw.regs,
                    STATUS,
                    Status::PCIM_STATE,
                    false,
                    t.dmoff_exit,
                )
                .await;
                if r.is_ok() {
                    let Self { mac, phy, sem, .. } = self;
                    hw::ignore(
                        hal,
                        Step::PhyReset,
                        phy.hw_reset_generic(&hw, sem, Chip::of(mac.mac_type).cfg_done, mac.port_b)
                            .await,
                    );
                } else {
                    log!(hal, Debug, "error in exiting dmoff");
                }
            }
            let (speed, duplex) = {
                let Self {
                    chip,
                    mac,
                    phy,
                    nvm,
                    sem,
                    ich,
                    ..
                } = self;
                match chip.family {
                    Family::Ich8lan => pch::get_link_up_info(&hw, mac, phy, nvm, sem, ich).await?,
                    Family::I82571 | Family::Es2lan => mac.get_speed_and_duplex(&hw),
                }
            };
            log!(
                hal,
                Info,
                "NIC Link is Up {} Mbps {:?} Duplex, Flow Control: {:?}",
                speed.mbps(),
                duplex,
                self.mac.fc.current_mode
            );
            // check if SmartSpeed worked
            {
                let Self { phy, sem, .. } = self;
                hw::ignore(hal, Step::Downshift, phy.check_downshift(&hw, sem).await);
            }
            if self.phy.speed_downgraded {
                log!(hal, Warn, "link speed was downgraded by SmartSpeed");
            }
            // adjust timeout factor according to speed/duplex
            let txb2b = speed == Speed::M1000;
            self.tx_timeout_factor = match speed {
                Speed::M10 => 16,
                Speed::M100 => 10,
                _ => 1,
            };
            // workaround: re-program speed mode bit after link-up event
            if self.quirks.contains(Quirks::TARC_SPEED_MODE_BIT) && !txb2b {
                hw.modify(tarc(0), |t| t & !lan::TARC0_SPEED_MODE_BIT);
            }
            // enable transmits in the hardware, need to do this after setting TARC(0)
            hw.modify(TCTL, |t| t.with(Tctl::EN, 1));
            self.link = LinkState {
                up: true,
                speed: Some(speed),
                duplex: Some(duplex),
                downgraded: self.phy.speed_downgraded,
            };
            event = LinkEvent::Up { speed, duplex };
        } else if self.link.up {
            log!(hal, Info, "NIC Link is Down");
            self.link = LinkState::default();
            event = LinkEvent::Down;
            // 8000ES2LAN requires a Rx packet buffer work-around on link
            // down event; reset the controller to flush the Rx packet buffer.
            if self.quirks.contains(Quirks::RX_NEEDS_RESTART) {
                self.detected.restart_now = true;
            }
        }
        if self.detected.restart_now {
            return Ok(LinkEvent::ResetRequired);
        }
        // With 82571 controllers, LAA may be overwritten due to controller
        // reset from the other port. Set the appropriate LAA in RAR[0]
        if self.detected.laa_present && self.chip.laa_copy {
            Mac::rar_set(hw.regs, &self.mac.addr, 0);
        }
        if self.quirks.contains(Quirks::CHECK_PHY_HANG) {
            let Self { phy, sem, .. } = self;
            if lan::check_phy_hang(&hw, phy, sem).await {
                self.detected.phy_hang_count += 1;
            } else {
                self.detected.phy_hang_count = 0;
            }
            if self.detected.phy_hang_count > 1 {
                self.detected.phy_hang_count = 0;
                log!(hal, Debug, "PHY appears hung - resetting");
                return Err(Error::Device(Fault::PhyHung));
            }
        }
        // Everything above may have read all ones from a device that left
        // the bus mid-run (speed and duplex from STATUS, discarded PHY
        // errors): one last look before reporting what it saw.
        // linux: igb_rd32()/igc_rd32() "PCIe link lost" (e1000e has no check)
        if hw.is_gone() {
            return Err(Error::Gone);
        }
        Ok(event)
    }

    /// Accumulated hardware counters ([`update_stats`](Self::update_stats));
    /// the derived interface counters are [`HwStats::net`].
    #[must_use]
    pub const fn stats(&self) -> &HwStats {
        &self.stats
    }

    /// Accumulated packet buffer ECC errors (PCH-LPT and later).
    #[must_use]
    pub const fn ecc_errors(&self) -> EccErrors {
        self.ecc
    }

    /// The register half of `e1000e_update_stats()`, by the family's
    /// [`Plan`](stats::Plan): [`HEAD`](stats::HEAD), the half-duplex
    /// collision counters (from the MAC, or from the PHY statistics page
    /// under the PHY semaphore on PCH), [`TAIL`](stats::TAIL) and
    /// `PBECCSTS` on PCH-LPT and later, accumulated into
    /// [`stats`](Self::stats). Only with a link, as Linux. Returns what the
    /// update added ([`Deltas`]), which the watchdog feeds to
    /// [`update_adaptive`](Self::update_adaptive) and
    /// [`update_simple_itr`](Self::update_simple_itr).
    ///
    /// A failed PHY read adds nothing (Linux skips the counter; for `COLC`
    /// it re-adds the previous update's delta, which this driver does not).
    ///
    /// [`Error::Gone`] (and the counters untouched) if `STATUS` reads all
    /// ones before or after the reads: a block read while the device left
    /// is all ones and would corrupt every total (Linux's
    /// `pci_channel_offline()` check).
    // linux: e1000e_update_stats(), e1000e_update_phy_stats()
    pub async fn update_stats<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
    ) -> Result<Deltas, Error> {
        if !self.link.up {
            return Ok(Deltas::default());
        }
        let hw = Self::hw(&self.regs, self.flash.as_ref(), &self.cfg, hal);
        if hw.is_gone() {
            return Err(Error::Gone);
        }
        let plan = self.chip.stats.plan();
        let read = |o| self.regs.read32(o);
        let mut s = self.stats;
        s.accumulate(stats::HEAD, read);
        if self.link.duplex == Some(Duplex::Half) {
            match plan.collisions {
                Collisions::Mac(list) => s.accumulate(list, read),
                Collisions::Phy(list) => {
                    let mut values = [None; stats::PHY_MAX];
                    read_phy_stats(&hw, &mut self.phy, &mut self.sem, list, &mut values).await;
                    stats::add_phy(&mut s, list, &values);
                }
            }
        }
        s.accumulate(stats::TAIL, read);
        let ecc = if plan.ecc {
            self.ecc.add(hw.read(PBECCSTS))
        } else {
            self.ecc
        };
        if hw.is_gone() {
            return Err(Error::Gone);
        }
        let d = Deltas::between(&self.stats, &s);
        self.stats = s;
        self.ecc = ecc;
        Ok(d)
    }

    /// `e1000e_update_adaptive()` from the watchdog's statistics deltas.
    pub fn update_adaptive(&mut self, collision_delta: u32, tx_packet_delta: u32) {
        let regs = &self.regs;
        self.mac
            .update_adaptive(regs, collision_delta, tx_packet_delta);
    }

    /// `e1000_watchdog_task()`'s "cause software interrupt to ensure Rx
    /// ring is cleaned".
    pub fn poke_rx(&self) {
        let c = if self.cfg.int_mode == IntMode::MsiX {
            Icr(0).with(Icr::RXQ0, 1)
        } else {
            Icr(0).with(Icr::RXDMT0, 1)
        };
        irq::set_causes(&self.regs, c);
    }

    /// `e1000e_power_up_phy()`: clear `BMCR.PDOWN` and set up the link
    /// again. Must be followed by [`reset`](Self::reset).
    pub async fn power_up_phy<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<(), Error> {
        let Self {
            regs,
            flash,
            cfg,
            mac,
            phy,
            nvm,
            sem,
            ich,
            ..
        } = self;
        let hw = Self::hw(regs, flash.as_ref(), cfg, hal);
        if mac.media == MediaType::Copper {
            phy.power_up(&hw, sem).await?;
        }
        match Chip::of(mac.mac_type).family {
            Family::I82571 => lan::setup_link(&hw, mac, phy, nvm, sem).await,
            Family::Ich8lan => pch::setup_link(&hw, mac, phy, nvm, sem, ich).await,
            Family::Es2lan => Err(Error::Unsupported(Unsupported::Es2lan)),
        }
    }

    /// `e1000_power_down_phy()`: power the PHY down unless manageability
    /// or a firmware reset block needs it (`e1000_power_down_phy_copper_82571()`,
    /// `e1000_power_down_phy_copper_ich8lan()`).
    pub async fn power_down_phy<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<(), Error> {
        let Self {
            chip,
            regs,
            flash,
            cfg,
            mac,
            phy,
            nvm,
            sem,
            ..
        } = self;
        if mac.media != MediaType::Copper {
            return Ok(());
        }
        let hw = Self::hw(regs, flash.as_ref(), cfg, hal);
        let mng = match chip.mng_mode {
            MngMode::Nvm82574 => nvm.mng_mode_nvm(&hw, sem).await?,
            MngMode::Ich => pch::check_mng_mode(&hw, mac.mac_type),
            MngMode::Fwsm => lan::check_mng_mode_fwsm(&hw),
        };
        if !(mng || phy.check_reset_block(&hw).await) {
            phy.power_down(&hw, sem).await?;
        }
        Ok(())
    }

    /// `e1000e_set_d0_lplu_state` for the family (used by the caller's
    /// power management).
    pub async fn set_d0_lplu<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        active: bool,
    ) -> Result<(), Error> {
        let Self {
            chip,
            regs,
            flash,
            cfg,
            phy,
            sem,
            ..
        } = self;
        let hw = Self::hw(regs, flash.as_ref(), cfg, hal);
        match chip.d0_lplu {
            D0Lplu::Poemb => {
                lan::set_d0_lplu_poemb(&hw, active);
                Ok(())
            }
            D0Lplu::Igp => lan::set_d0_lplu_igp(&hw, phy, sem, active).await,
            D0Lplu::PchOem => pch::set_lplu_state_pchlan(&hw, phy, sem, active).await,
            D0Lplu::IchPhyCtrl => pch::set_d0_lplu_state(&hw, phy, sem, active).await,
        }
    }

    /// Current `ICR` without side effects is impossible (read clears); this
    /// reads `STATUS` for callers that want a liveness check.
    #[must_use]
    pub fn status(&self) -> Status {
        self.regs.read(STATUS)
    }

    /// Mark the controller failed (the caller saw a Tx hang or a
    /// `Fault::DoorbellRejected`); the next step is [`reset`](Self::reset).
    pub fn mark_failed<H: Diag + ?Sized>(&mut self, hal: &H) {
        lifecycle::enter(hal, &mut self.state, State::Failed);
    }

    /// `ICR` as last read is not kept; expose the raw read for handlers
    /// that want the register value itself.
    pub fn read_icr_raw(&self) -> Icr {
        self.regs.read(ICR)
    }

    /// The DMA buffer alignment the rings need.
    pub const RING_ALIGN: u64 = crate::tx::RING_ALIGN;

    /// Suggested ring sizes (`E1000_DEFAULT_TXD`/`RXD`).
    pub const DEFAULT_RING: u32 = crate::tx::DEFAULT_RING;

    /// Bytes of descriptor memory for `count` descriptors.
    #[must_use]
    pub const fn ring_bytes(count: u32) -> usize {
        count as usize * crate::wire::DESC_SIZE
    }

    /// Does `buf` satisfy the ring requirements?
    pub fn check_ring_buffer<D: hw::DmaBuffer>(buf: &D, count: u32) -> Result<(), Error> {
        crate::tx::check_ring_buffer(buf, count).map_err(Error::from)
    }

    /// The poll interval a polled (interrupt-less) caller might use for
    /// the data path; purely advisory.
    pub const POLL_INTERVAL: Duration = Duration::from_micros(50);
}

/// `e1000e_update_phy_stats()`: read `list` from the PHY statistics page
/// under the PHY semaphore into `out` (`None` where a read failed or the
/// semaphore or page could not be had: Linux adds nothing then). "A page
/// set is expensive so check if already on desired page."
async fn read_phy_stats<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    phy: &mut Phy,
    sem: &mut Semaphore,
    list: &[stats::Read],
    out: &mut [Option<u16>],
) {
    if let Err(e) = sem.acquire_phy(hw).await {
        hw::ignore(hw.hal, Step::HvStats, Err::<(), _>(e));
        return;
    }
    let page = stats::HV_STATS_PAGE << 5;
    phy.addr = 1;
    let on_page = match phy.mdic_read(hw, pr::IGP01E1000_PHY_PAGE_SELECT).await {
        Ok(p) if p == page => Ok(()),
        Ok(_) => phy.set_page_igp(hw, page).await,
        Err(e) => Err(e),
    };
    match on_page {
        Ok(()) => {
            for (r, o) in list.iter().zip(out) {
                #[allow(clippy::cast_possible_truncation)] // a register of the page
                let reg = phy::PhyReg::new(stats::HV_STATS_PAGE, r.offset as u32);
                match phy.read_page_hv(hw, reg).await {
                    Ok(v) => *o = Some(v),
                    Err(e) => hw::ignore(hw.hal, Step::HvStats, Err::<(), _>(e)),
                }
            }
        }
        Err(e) => hw::ignore(hw.hal, Step::HvStats, Err::<(), _>(e)),
    }
    sem.release_phy(hw);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn config_defaults_match_param_c() {
        let c = Config::for_pci(PciId::new(hw::pci::vendor::INTEL, quirks::dev_id::I82574L).into())
            .unwrap();
        assert_eq!(c.max_frame_size(), 1522);
        assert!(!c.jumbo());
        assert_eq!(
            (
                c.tx_int_delay,
                c.tx_abs_int_delay,
                c.rx_int_delay,
                c.rx_abs_int_delay
            ),
            (8, 32, 0, 8)
        );
        assert_eq!(c.itr_setting, 3);
        assert_eq!(c.int_mode, IntMode::MsiX);
        assert!(c.crc_stripping);
        let c = Config::for_pci(
            PciId::new(hw::pci::vendor::INTEL, quirks::dev_id::I82571EB_COPPER).into(),
        )
        .unwrap();
        assert_eq!(c.int_mode, IntMode::Msi);
        assert!(Config::for_pci(PciId::new(0x1b36, 0x10).into()).is_none());
    }

    /// The control futures are `Send` whenever the caller's register,
    /// buffer and environment types are (D5.4), and their sizes are what
    /// an embedder that pins them in statics needs (recorded in the README).
    #[test]
    fn control_futures_are_send() {
        use hw::NopHal;
        use hw::dma::HostDma;
        use hw::testing::assert_send;
        // A `Sync` register block (`ArrayMmio` is a `Cell` array): reads
        // zero, drops writes. Only the types matter here.
        use hw::testing::ZeroMmio as Bar0;
        type D = HostDma<std::vec::Vec<u8>>;
        let hal = NopHal::new();
        let cfg =
            Config::for_pci(PciId::new(hw::pci::vendor::INTEL, quirks::dev_id::I82574L).into())
                .unwrap();
        let mut ctrl = Controller::new(Bar0, None, cfg).unwrap();
        let reset = ctrl.reset(&hal);
        assert_send(&reset);
        std::println!("reset future: {} bytes", core::mem::size_of_val(&reset));
        drop(reset);
        let wd = ctrl.watchdog(&hal, hw::Instant::ZERO);
        assert_send(&wd);
        std::println!("watchdog future: {} bytes", core::mem::size_of_val(&wd));
        drop(wd);
        let st = ctrl.update_stats(&hal);
        assert_send(&st);
        std::println!("update_stats future: {} bytes", core::mem::size_of_val(&st));
        drop(st);
        let mut tx =
            TxQueue::new(D::new(std::vec![0; 4096], hw::BusAddr(0x1000)), Bar0, 0, 64).unwrap();
        let mut rx = RxQueue::new(
            D::new(std::vec![0; 4096], hw::BusAddr(0x2000)),
            Bar0,
            0,
            64,
            ctrl.rx_options(),
        )
        .unwrap();
        let conf = ctrl.configure(&hal, &mut tx, &mut rx, RxMode::default());
        assert_send(&conf);
        std::println!("configure future: {} bytes", core::mem::size_of_val(&conf));
    }
}
