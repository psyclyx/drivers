//! The control path: reset, the Admin Queue's `async` wrapper, firmware
//! discovery, the HMC, the switch and main VSI, LAN queue configuration,
//! interrupts and link (Linux `i40e_main.c`: `i40e_probe()`,
//! `i40e_handle_resets()`, `i40e_pf_loop_reset()`, `i40e_check_fw_empr()`,
//! `i40e_check_recovery_mode()`, `i40e_get_capabilities()`,
//! `i40e_setup_pf_switch()`, `i40e_add_vsi()`, `i40e_vsi_config_tc()`,
//! `i40e_configure_tx_ring()`, `i40e_configure_rx_ring()`,
//! `i40e_up_complete()`, `i40e_down()`, `i40e_clean_adminq_subtask()`,
//! `i40e_link_event()`; `i40e_common.c`: `i40e_pf_reset()`,
//! `i40e_clear_hw()`, `i40e_clear_pxe_mode()`, `i40e_init_shared_code()`,
//! `i40e_pre_tx_queue_cfg()`; `i40e_adminq.c`: `i40e_init_adminq()`,
//! `i40e_shutdown_adminq()`).
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | `i40e_probe()` before the first register access |
//! | [`Controller::reset`] | `i40e_clear_hw()`, `i40e_handle_resets()`, `i40e_check_recovery_mode()`, `i40e_init_shared_code()` |
//! | [`Controller::init_adminq`] | `i40e_init_adminq()`: rings, `get_version` (retried), `i40e_set_hw_caps()`, NVM version words, the pre-emptive NVM release |
//! | [`Controller::discover`] / [`Controller::read_mac_addr`] | `i40e_get_capabilities(list_func_capabilities)` / `i40e_get_mac_addr()`, `i40e_get_port_mac_addr()` |
//! | [`Controller::init_hmc`] | `i40e_init_lan_hmc()` + `i40e_configure_lan_hmc(DIRECT_ONLY)` |
//! | [`Controller::setup_switch`] | `i40e_setup_pf_switch()`: switch config, main VSI, its queue map, VLAN stripping off, `set_phy_int_mask`, link with LSE |
//! | [`Controller::configure_tx_ring`] / [`Controller::configure_rx_ring`] | `i40e_configure_tx_ring()` / `i40e_configure_rx_ring()` |
//! | [`Controller::up`] / [`Controller::down`] | `i40e_up_complete()` / `i40e_down()` |
//! | [`IrqHandle::take_irq`](crate::irq::IrqHandle::take_irq), [`Controller::on_irq`], [`Controller::service`] | `i40e_intr()`, `i40e_service_task()` → `i40e_clean_adminq_subtask()` |
//! | [`Controller::shutdown`] | `i40e_shutdown_adminq()` + `i40e_shutdown_lan_hmc()` |

use core::time::Duration;

use hw::time::{ms, s, us};
use hw::wait::Paced;
use hw::{
    Barrier, Bound, Diag, DmaBuffer, Fence, Hal, Instant, Mmio, PciKey, Sleep, lifecycle, log, wait,
};

use crate::adminq::{AdminQueue, Completion, Indirect, LINUX_BUF_LEN, LINUX_LEN};
use crate::error::{Error, Fault, Invalid, Result, Step, Unsupported, Wait};
use crate::hmc::{HmcLayout, HmcSizes, LanHmc, layout};
use crate::irq::{
    ICR0_ENA_DEFAULT, ITR_8K, ITR_20K, IntMode, Irq, IrqHandle, ResetType, SW_ITR, dyn_ctl_enable,
    lnklst, rqctl, tqctl,
};
use crate::quirks::{self, BoardInfo, FW_API_VERSION_MAJOR, HwCaps, MacType, hw_caps};
use crate::regs::{
    AqLen, Capsup, Cnf2, DynCtl, Fla, Fwsts, GL_FWSTS, GLGEN_RSTAT, GLGEN_RSTCTL, GLGEN_STAT,
    GLLAN_RCTL_0, GLNVM_FLA, GLNVM_GENS, GLNVM_ULD, GLPCI_CAPSUP, GLPCI_CNF2, Gens, Icr0,
    MSS_64BYTE, PF_ARQLEN, PF_ATQLEN, PF_FUNC_RID, PF_VT_PFALLOC, PFGEN_CTRL, PFGEN_PORTNUM,
    PFINT_DYN_CTL0, PFINT_ICR0, PFINT_ICR0_ENA, PFINT_LNKLST0, PFINT_STAT_CTL0, PFLAN_QALLOC,
    Pfalloc, PfgenCtrl, Portnum, QTX_CTL_PF_QUEUE, Qalloc, Qena, QtxCtl, REG_MSS, REG_MSS_MIN_MASK,
    RctlZero, Rstat, Rstctl, TxpreQdis, Uld, gllan_txpre_qdis, pfint_dyn_ctln, pfint_itr0,
    pfint_itrn, pfint_lnklstn, pfint_raten, qint_rqctl, qint_tqctl, qrx_ena, qrx_tail, qtx_ctl,
    qtx_ena, qtx_head,
};
use crate::rx::{RxOptions, RxQueue, dbuff};
use crate::tx::TxQueue;
use crate::wire::aq::{AqRc, opc};
use crate::wire::cmd::{
    self, CAPS_BUF_LEN, FuncCaps, FwVersion, LinkSpeed, LinkStatus, MacAddrs, PROBE_PHY_INT_MASK,
    PROBE_SWITCH_TAGS, SET_SWITCH_CFG_PROMISC, SWITCH_CONFIG_BUF_LEN, SWITCH_ELEM_SIZE,
    SwitchElement, SwitchSeids, VSI_PROP_VLAN_VALID, VSI_PROPS_LEN, VSI_PVLAN_EMOD_NOTHING,
    VSI_PVLAN_MODE_ALL, VsiCompletion, VsiProperties, main_vsi_queue_map, switch_config_header,
};
use crate::wire::hmc::{RXQ_CTX_DBUFF_SHIFT, RxqContext, TxqContext};
use crate::wire::tx::DESC_SIZE as TX_DESC_SIZE;

mod filter;
mod rss;

pub use filter::{Filter, FilterMode, FilterState, FilterSync, MacAddr, RxMode, default_filters};
pub use rss::{DEFAULT_RSS_KEY, Lut, RssInfo};

/// Every bounded wait and fixed delay of the control path, with Linux's
/// values (loop count times per-iteration sleep). Tests shorten them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// The poll interval of a global reset wait; the bound itself comes
    /// from `GLGEN_RSTCTL.GRSTDEL` ([`grst_bound`]): `msleep(100)`.
    pub global_reset_poll: Duration,
    /// `GLNVM_ULD` done: `I40E_PF_RESET_WAIT_COUNT` (200) ×
    /// `usleep_range(10000, 20000)`.
    pub firmware_ready: Bound,
    /// `PFGEN_CTRL.PFSWR` to clear: 200 × `usleep_range(1000, 2000)`.
    pub pf_reset: Bound,
    /// `i40e_pf_loop_reset()`: retry for 10 s, `usleep_range(10000, 20000)`
    /// between attempts.
    pub pf_reset_retry: Bound,
    /// An Admin Queue write-back: `I40E_ASQ_CMD_TIMEOUT` (250 ms),
    /// `usleep_range(40, 60)` between looks.
    pub asq_cmd: Bound,
    /// `i40e_init_adminq()`'s `get_version` retries: 10 tries, each a
    /// command timeout plus `msleep(100)`.
    pub aq_ready: Bound,
    /// The NVM resource while another owner holds it: `I40E_MAX_NVM_TIMEOUT`
    /// (18 s) of device time, `usleep_range(10000, 20000)` between asks.
    pub nvm_resource: Bound,
    /// `i40e_release_nvm()`: retried while it fails, `usleep_range(1000,
    /// 2000)` between tries, for `asq_cmd_timeout` *iterations* (Linux
    /// counts the 1 ms sleeps against a microsecond constant: 250 s).
    pub nvm_release: Bound,
    /// `GLNVM_SRCTL.DONE`: `I40E_SRRD_SRCTL_ATTEMPTS` (100000) × `udelay(5)`.
    pub srctl_done: Bound,
    /// `QENA_REQ` = `QENA_STAT` before a change: `I40E_QTX_ENA_WAIT_COUNT`
    /// (50) × `usleep_range(1000, 2000)`.
    pub queue_settle: Bound,
    /// `QENA_STAT` to follow: `I40E_QUEUE_WAIT_RETRY_LIMIT` (10) ×
    /// `usleep_range(10, 20)`.
    pub queue_enable: Bound,
    /// After warning the Tx unit of a disable: `usleep_range(10, 20)`.
    pub pre_tx_disable: Duration,
    /// `I40E_DISABLE_TX_GAP_MSEC`: between Rx disable and Tx disable.
    pub tx_disable_gap: Duration,
    /// `i40e_clear_hw()`: after warning of the Tx disables, `udelay(400)`.
    pub clear_hw_pre_disable: Duration,
    /// `i40e_clear_hw()`: after stopping the queues, `udelay(50)`.
    pub clear_hw_settle: Duration,
    /// The service timer (`service_timer_period = HZ`).
    pub service: Duration,
    /// An Rx-control register command answered `EAGAIN`
    /// (`i40e_read_rx_ctl()`, `i40e_write_rx_ctl()`): five retries,
    /// `usleep_range(1000, 2000)` apart.
    pub rx_ctl_eagain: Bound,
}

impl Timeouts {
    /// Linux's values.
    pub const LINUX: Self = Self {
        global_reset_poll: ms(100),
        firmware_ready: Bound::new(ms(200 * 10), ms(10)),
        pf_reset: Bound::new(ms(200), ms(1)),
        pf_reset_retry: Bound::new(s(10), ms(10)),
        asq_cmd: Bound::new(us(250_000), us(50)),
        aq_ready: Bound::new(ms(10 * 350), ms(100)),
        nvm_resource: Bound::new(ms(18_000), ms(10)),
        nvm_release: Bound::new(s(250), ms(1)),
        srctl_done: Bound::new(us(100_000 * 5), us(5)),
        queue_settle: Bound::new(ms(50), ms(1)),
        queue_enable: Bound::new(us(100), us(10)),
        pre_tx_disable: us(10),
        tx_disable_gap: ms(50),
        clear_hw_pre_disable: us(400),
        clear_hw_settle: us(50),
        service: s(1),
        rx_ctl_eagain: Bound::new(ms(5), ms(1)),
    };
}

/// `i40e_pf_reset()`'s global reset bound: `GRSTDEL` (100 ms units) × 20
/// looks ("it can take up to 15 secs for GRST steady state. Bump it to 16
/// secs max to be safe"), at `poll`.
#[inline]
#[must_use]
pub const fn grst_bound(grstdel: u32, poll: Duration) -> Bound {
    let looks = grstdel * 20;
    Bound::new(
        Duration::from_nanos(poll.as_nanos() as u64 * looks as u64),
        poll,
    )
}

/// `i40e_check_fw_empr()`: `FWS1B` says firmware is past its first EMP
/// reset (`(EMPR_0, EMPR_10]`).
#[inline]
#[must_use]
pub const fn fw_empr(fws1b: u32) -> bool {
    fws1b > crate::regs::FWS1B_EMPR_0 && fws1b <= crate::regs::FWS1B_EMPR_10
}

/// `ETH_DATA_LEN`.
pub const ETH_DATA_LEN: u32 = 1500;
/// `I40E_MAX_RXBUFFER`: the largest frame (`rxmax`).
pub const MAX_RXBUFFER: u32 = 9728;
/// The most queue pairs this driver configures (one `u64` of ring flags).
pub const MAX_QUEUE_PAIRS: u16 = 64;
/// `I40E_AQ_WORK_LIMIT`: ARQ events per service run.
pub const AQ_WORK_LIMIT: u16 = 66;

/// Caller configuration (Linux module defaults, `i40e_sw_init()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// What `i40e_pci_tbl` matched on.
    pub key: PciKey,
    /// The board the id selects.
    pub board: BoardInfo,
    /// Wait bounds and delays.
    pub timeouts: Timeouts,
    /// Admin Queue descriptors per ring (`I40E_AQ_LEN`, 256).
    pub aq_len: u16,
    /// Admin Queue buffer bytes (`I40E_MAX_AQ_BUF_SIZE`, 4096).
    pub aq_buf_len: u16,
    /// LAN queue pairs on the main VSI (`num_lan_msix`; one queue vector
    /// each in MSI-X mode).
    pub queue_pairs: u16,
    /// How interrupts are wired.
    pub int_mode: IntMode,
    /// Rx buffer bytes (`I40E_RXBUFFER_2048`; legacy Rx).
    pub rx_buffer_len: u32,
    /// The initial Rx/Tx interrupt interval in µs (`I40E_ITR_20K`).
    pub itr: u32,
    /// The RSS hash key (`vsi->rss_hkey_user`, else Linux's random
    /// `netdev_rss_key_fill()`; [`DEFAULT_RSS_KEY`] by default).
    pub rss_key: [u8; crate::wire::rss::HKEY_ARRAY_SIZE],
}

impl Config {
    /// Linux's defaults for a device in `i40e_pci_tbl`; `None` when Linux
    /// would not bind it.
    #[must_use]
    pub fn for_pci(key: PciKey) -> Option<Self> {
        let board = quirks::board_for(key)?;
        Some(Self {
            key,
            board,
            timeouts: Timeouts::LINUX,
            aq_len: LINUX_LEN,
            aq_buf_len: LINUX_BUF_LEN,
            queue_pairs: 1,
            int_mode: IntMode::MsiX,
            rx_buffer_len: crate::rx::DEFAULT_BUFFER_LEN,
            itr: ITR_20K,
            rss_key: DEFAULT_RSS_KEY,
        })
    }

    /// `i40e_max_vsi_frame_size()`: `rx_buf_len` × 5 chained buffers, at
    /// most `I40E_MAX_RXBUFFER`.
    #[must_use]
    pub const fn max_frame(&self) -> u32 {
        let f = self.rx_buffer_len * cmd::MAX_CHAINED_RX_BUFFERS;
        if f < MAX_RXBUFFER { f } else { MAX_RXBUFFER }
    }

    /// The options the Rx rings must be built with.
    #[must_use]
    pub const fn rx_options(&self) -> RxOptions {
        RxOptions {
            buffer_len: self.rx_buffer_len,
            rx_csum: true,
            rx_hash: true,
        }
    }
}

/// The caller memory the Admin Queue lives in (see [`AdminQueue::new`]).
pub struct AqMemory<D> {
    /// The send ring: `aq_len * 32` bytes.
    pub asq: D,
    /// The send queue's indirect buffer: `aq_buf_len` bytes.
    pub asq_buf: D,
    /// The receive ring: `aq_len * 32` bytes.
    pub arq: D,
    /// The receive buffers: `aq_len * aq_buf_len` bytes.
    pub arq_bufs: D,
}

/// Where the controller is in its life.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Constructed; nothing touched.
    New,
    /// PF reset done; Admin Queue may be up.
    Reset,
    /// HMC and main VSI set up; rings may be configured.
    Configured,
    /// Rings and interrupts on.
    Up,
    /// Rings stopped by [`Controller::down`].
    Down,
    /// Admin Queue and HMC shut down for a reset or detach.
    Shutdown,
    /// A sequence failed.
    Failed,
}

hw::staged! {
    State {
        New => Attached,
        Reset => Reset,
        Configured => Configured,
        Up => Running,
        Down => Stopped,
        Shutdown => Stopped,
        Failed => Failed,
    }
}

/// The NVM's identity (`hw->nvm`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct NvmInfo {
    /// Shadow RAM words (`sr_size`).
    pub sr_words: u32,
    /// `I40E_SR_NVM_DEV_STARTER_VERSION`.
    pub version: u16,
    /// `eetrack`.
    pub eetrack: u32,
    /// `oem_ver`.
    pub oem_ver: u32,
}

/// The main VSI as firmware reported and this driver updated it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Vsi {
    /// `seid`.
    pub seid: u16,
    /// `vsi_number` (`vsi->id`).
    pub id: u16,
    /// The uplink (the MAC's or the main VEB's seid).
    pub uplink: u16,
    /// Its properties (`vsi->info`) with the queue map as updated.
    pub info: VsiProperties,
}

/// What the driver learned from the device at run time.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Detected {
    /// `hw->port`.
    pub port: u8,
    /// `hw->pf_id` (also the HMC function id).
    pub pf_id: u8,
    /// PCI revision (Linux treats revision 0 specially).
    pub revision: u8,
    /// MSI-X vectors per PF (`GLPCI_CNF2.MSI_X_PF_N`).
    pub num_pf_int: u32,
    /// The PF's absolute queue range from `PFLAN_QALLOC` (first, count).
    pub queues: (u32, u32),
    /// VFs allocated to the PF (`PF_VT_PFALLOC`).
    pub num_vfs: u32,
    /// A global reset was in progress at the last PF reset (no PFR issued).
    pub global_reset_seen: bool,
    /// Firmware versions.
    pub fw: FwVersion,
    /// `hw->caps` (`i40e_set_hw_caps()`).
    pub caps: HwCaps,
    /// NVM identity.
    pub nvm: NvmInfo,
    /// Function capabilities.
    pub func_caps: FuncCaps,
    /// The switch's SEIDs.
    pub seids: SwitchSeids,
    /// The PF's LAN address (`hw->mac.addr`).
    pub mac_addr: Option<[u8; 6]>,
    /// The port address (`hw->mac.port_addr`).
    pub port_addr: Option<[u8; 6]>,
}

/// A link transition seen by [`Controller::service`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkChange {
    /// Link came up at this speed (`None`: unknown).
    Up(Option<LinkSpeed>),
    /// Link went down.
    Down,
}

/// What a service run found.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ServiceReport {
    /// ARQ events taken.
    pub events: u16,
    /// A link transition.
    pub link: Option<LinkChange>,
    /// An event with `ERR` (the run stops there, as Linux's does).
    pub event_error: Option<(u16, AqRc)>,
    /// `ARQLEN`/`ATQLEN` error latches found (and cleared):
    /// `(arq, atq)` as `AqLen` raw values of the `VFE|OVFL|CRIT` bits.
    pub queue_errors: (u32, u32),
    /// LAN queue overflow events (`i40e_handle_lan_overflow_event()`).
    pub lan_overflows: u16,
    /// Other events (VF mailbox, LLDP, NVM): counted, not handled.
    pub other: u16,
    /// More events may be waiting (the work limit was reached).
    pub more: bool,
}

/// Run-time flags the interrupt context hands the owner (`pf->state`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Pending {
    /// `__I40E_ADMINQ_EVENT_PENDING`.
    pub adminq: bool,
    /// `__I40E_MDD_EVENT_PENDING`.
    pub mdd: bool,
    /// `__I40E_VFLR_EVENT_PENDING`.
    pub vflr: bool,
    /// `__I40E_RESET_INTR_RECEIVED` with its kind.
    pub reset: Option<ResetType>,
    /// `__I40E_PF_RESET_REQUESTED`.
    pub pf_reset: bool,
}

/// The i40e PF: BAR0, the Admin Queue, the HMC and the switch state.
pub struct Controller<M, D> {
    regs: M,
    cfg: Config,
    state: State,
    aq: AdminQueue<D>,
    hmc: Option<LanHmc<D>>,
    vsi: Option<Vsi>,
    link: LinkStatus,
    detected: Detected,
    pending: Pending,
    filters: FilterMode,
    tx_ready: u64,
    rx_ready: u64,
}

impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// Attach: validate the configuration and the Admin Queue memory.
    /// Touches nothing.
    pub fn new(regs: M, mem: AqMemory<D>, cfg: Config) -> Result<Self> {
        if cfg.queue_pairs == 0 || cfg.queue_pairs > MAX_QUEUE_PAIRS {
            return Err(Invalid::QueueIndex(cfg.queue_pairs).into());
        }
        dbuff(cfg.rx_buffer_len).ok_or(Invalid::RxBufferSize(cfg.rx_buffer_len))?;
        let aq = AdminQueue::new(
            mem.asq,
            mem.asq_buf,
            mem.arq,
            mem.arq_bufs,
            cfg.aq_len,
            cfg.aq_buf_len,
        )?;
        Ok(Self {
            regs,
            cfg,
            state: State::New,
            aq,
            hmc: None,
            vsi: None,
            link: LinkStatus::default(),
            detected: Detected {
                revision: cfg.key.revision,
                ..Detected::default()
            },
            pending: Pending::default(),
            filters: FilterMode::default(),
            tx_ready: 0,
            rx_ready: 0,
        })
    }

    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Run-time findings.
    #[must_use]
    pub const fn detected(&self) -> &Detected {
        &self.detected
    }
    /// The main VSI, once set up.
    #[must_use]
    pub const fn vsi(&self) -> Option<&Vsi> {
        self.vsi.as_ref()
    }
    /// The last link status firmware reported.
    #[must_use]
    pub const fn link(&self) -> LinkStatus {
        self.link
    }
    /// The register handle.
    pub fn mmio(&self) -> &M {
        &self.regs
    }
    /// A copy of the register handle for a queue or the IRQ context.
    pub fn mmio_handle(&self) -> M
    where
        M: Clone,
    {
        self.regs.clone()
    }
    /// The Admin Queue (its sync primitives, for an embedder that drives
    /// commands itself).
    pub fn admin_queue(&mut self) -> &mut AdminQueue<D> {
        &mut self.aq
    }
    /// The HMC, once set up.
    pub fn hmc(&self) -> Option<&LanHmc<D>> {
        self.hmc.as_ref()
    }
    /// The largest ring this MAC takes.
    #[must_use]
    pub const fn max_ring(&self) -> u32 {
        self.cfg.board.max_ring
    }
    /// What the interrupt context has reported and the owner not yet
    /// handled.
    #[must_use]
    pub const fn pending(&self) -> Pending {
        self.pending
    }

    fn enter<H: Diag + ?Sized>(&mut self, hal: &H, to: State) {
        lifecycle::enter(hal, &mut self.state, to);
    }

    /// Mark the controller failed (a caller-detected fatal condition).
    pub fn mark_failed<H: Diag + ?Sized>(&mut self, hal: &H) {
        self.enter(hal, State::Failed);
    }

    fn fail<H: Diag + ?Sized>(&mut self, hal: &H, e: Error) -> Error {
        self.enter(hal, State::Failed);
        e
    }

    /// `i40e_flush()`: a `GLGEN_STAT` read forcing posted writes out. All
    /// ones is a departed device.
    fn flush(&self) -> Result<()> {
        if self.regs.read(GLGEN_STAT) == u32::MAX {
            return Err(Error::Gone);
        }
        Ok(())
    }

    // -----------------------------------------------------------------
    // Reset
    // -----------------------------------------------------------------

    /// The probe-time reset: `i40e_clear_hw()` (stop every interrupt and
    /// queue left from a previous owner), `i40e_handle_resets()` (PF reset,
    /// retried for 10 s; refuse firmware that is past its EMP resets),
    /// `i40e_check_recovery_mode()`, and `i40e_init_shared_code()`'s port
    /// and PF number. Ends in [`State::Reset`].
    pub async fn reset<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        match self.reset_inner(hal).await {
            Ok(()) => {
                self.enter(hal, State::Reset);
                Ok(())
            }
            Err(e) => Err(self.fail(hal, e)),
        }
    }

    async fn reset_inner<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.clear_hw(hal).await?;
        self.pf_loop_reset(hal).await?;
        let fws: Fwsts = self.regs.read(GL_FWSTS);
        if fws.0 == u32::MAX {
            return Err(Error::Gone);
        }
        let fws1b = fws.get(Fwsts::FWS1B);
        if fw_empr(fws1b) || fws1b != 0 {
            // i40e_handle_resets() / i40e_check_recovery_mode()
            log!(
                hal,
                Error,
                "Firmware recovery mode detected (FWS1B {:#x})",
                fws1b
            );
            return Err(Unsupported::RecoveryMode.into());
        }
        // i40e_init_shared_code()
        let port: Portnum = self.regs.read(PFGEN_PORTNUM);
        let ari: Capsup = self.regs.read(GLPCI_CAPSUP);
        let rid = self.regs.read(PF_FUNC_RID);
        if port.0 == u32::MAX || ari.0 == u32::MAX || rid == u32::MAX {
            return Err(Error::Gone);
        }
        self.detected.port = port.get(Portnum::PORT_NUM) as u8;
        self.detected.pf_id = if ari.is_set(Capsup::ARI_EN) {
            rid as u8
        } else {
            (rid & 0x7) as u8
        };
        // i40e_init_nvm()
        let gens: Gens = self.regs.read(GLNVM_GENS);
        if gens.0 == u32::MAX {
            return Err(Error::Gone);
        }
        self.detected.nvm.sr_words = (1u32 << gens.get(Gens::SR_SIZE)) * 512;
        let fla: Fla = self.regs.read(GLNVM_FLA);
        if fla.0 == u32::MAX {
            return Err(Error::Gone);
        }
        if !fla.is_set(Fla::LOCKED) {
            return Err(Unsupported::BlankNvm.into());
        }
        Ok(())
    }

    /// `i40e_clear_hw()`.
    async fn clear_hw<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let t = self.cfg.timeouts;
        let cnf2: Cnf2 = self.regs.read(GLPCI_CNF2);
        let qalloc: Qalloc = self.regs.read(PFLAN_QALLOC);
        let pfalloc: Pfalloc = self.regs.read(PF_VT_PFALLOC);
        if cnf2.0 == u32::MAX || qalloc.0 == u32::MAX || pfalloc.0 == u32::MAX {
            return Err(Error::Gone);
        }
        let num_pf_int = cnf2.get(Cnf2::MSI_X_PF_N);
        let num_vf_int = cnf2.get(Cnf2::MSI_X_VF_N);
        let base_queue = qalloc.get(Qalloc::FIRSTQ);
        let last = qalloc.get(Qalloc::LASTQ);
        let num_queues = if qalloc.is_set(Qalloc::VALID) && last >= base_queue {
            last - base_queue + 1
        } else {
            0
        };
        let (fv, lv) = (pfalloc.get(Pfalloc::FIRSTVF), pfalloc.get(Pfalloc::LASTVF));
        let num_vfs = if pfalloc.is_set(Pfalloc::VALID) && lv >= fv {
            lv - fv + 1
        } else {
            0
        };
        self.detected.num_pf_int = num_pf_int;
        self.detected.queues = (base_queue, num_queues);
        self.detected.num_vfs = num_vfs;
        // "stop all the interrupts"
        self.regs.write(PFINT_ICR0_ENA, Icr0(0));
        let itr_none = DynCtl(0).with(DynCtl::ITR_INDX, 3);
        for i in 0..num_pf_int.saturating_sub(2) as usize {
            self.regs.write(pfint_dyn_ctln(i), itr_none);
        }
        // "Set the FIRSTQ_INDX field to 0x7FF in PFINT_LNKLSTx"
        self.regs.write(PFINT_LNKLST0, lnklst(None));
        for i in 0..num_pf_int.saturating_sub(2) as usize {
            self.regs.write(pfint_lnklstn(i), lnklst(None));
        }
        for i in 0..num_vfs as usize {
            self.regs.write(crate::regs::vpint_lnklst0(i), lnklst(None));
        }
        for i in 0..num_vf_int.saturating_sub(2) as usize {
            self.regs.write(crate::regs::vpint_lnklstn(i), lnklst(None));
        }
        // "warn the HW of the coming Tx disables"
        for i in 0..num_queues {
            self.pre_tx_queue_cfg_abs(base_queue + i, false);
        }
        hal.sleep(t.clear_hw_pre_disable).await;
        // "stop all the queues"
        for i in 0..num_queues as usize {
            self.regs.write(qint_tqctl(i), crate::regs::Qint(0));
            self.regs.write(qtx_ena(i), Qena(0));
            self.regs.write(qint_rqctl(i), crate::regs::Qint(0));
            self.regs.write(qrx_ena(i), Qena(0));
        }
        hal.sleep(t.clear_hw_settle).await;
        Ok(())
    }

    /// `i40e_pre_tx_queue_cfg()` for an absolute queue.
    fn pre_tx_queue_cfg_abs(&self, abs: u32, enable: bool) {
        let block = (abs / 128) as usize;
        let idx = abs % 128;
        let reg = gllan_txpre_qdis(block);
        let v: TxpreQdis = self.regs.read(reg);
        let mut v = v.with(TxpreQdis::QINDX, idx);
        v = if enable {
            v.with(TxpreQdis::CLEAR_QDIS, 1)
        } else {
            v.with(TxpreQdis::SET_QDIS, 1)
        };
        self.regs.write(reg, v);
    }

    /// `i40e_pf_loop_reset()`: [`pf_reset`](Self::pf_reset) until it
    /// succeeds, for at most `pf_reset_retry`.
    async fn pf_loop_reset<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let mut w = Paced::start(hal, Wait::PfResetRetry, self.cfg.timeouts.pf_reset_retry);
        loop {
            match self.pf_reset(hal).await {
                Ok(()) => {
                    w.ready(());
                    return Ok(());
                }
                Err(Error::Gone) => return Err(Error::Gone),
                Err(_) => w.not_yet_unread().await?,
            }
        }
    }

    /// `i40e_pf_reset()`: wait out a global reset if one is running, wait
    /// for firmware's configuration to load, then (if no global reset was
    /// seen) request a PF reset and wait for it, then `i40e_clear_pxe_mode()`.
    pub async fn pf_reset<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let t = self.cfg.timeouts;
        let rstctl: Rstctl = self.regs.read(GLGEN_RSTCTL);
        if rstctl.0 == u32::MAX {
            return Err(Error::Gone);
        }
        let grst = grst_bound(rstctl.get(Rstctl::GRSTDEL), t.global_reset_poll);
        let first: Rstat = self.regs.read(GLGEN_RSTAT);
        if first.0 == u32::MAX {
            return Err(Error::Gone);
        }
        let global = first.get(Rstat::DEVSTATE) != 0;
        if global {
            wait::field(
                hal,
                Wait::GlobalReset,
                &self.regs,
                GLGEN_RSTAT,
                Rstat::DEVSTATE,
                0,
                grst,
            )
            .await?;
        }
        self.detected.global_reset_seen = global;
        // "Now Wait for the FW to be ready"
        let both = Uld::CONF_CORE_DONE.mask() | Uld::CONF_GLOBAL_DONE.mask();
        let r = wait::until(hal, Wait::FirmwareReady, t.firmware_ready, || {
            let v: Uld = self.regs.read(GLNVM_ULD);
            if v.0 == u32::MAX {
                return Some(Err(Error::Gone));
            }
            (v.0 & both == both).then_some(Ok(()))
        })
        .await;
        match r {
            Ok(r) => r?,
            Err(w) => {
                // Linux fails only if neither bit is set.
                let v: Uld = self.regs.read(GLNVM_ULD);
                if v.0 & both == 0 {
                    return Err(w.into());
                }
                // linux: i40e_pf_reset() fails only when neither ULD bit is set.
                hw::ignore(hal, Wait::FirmwareReady, Err::<(), _>(w));
            }
        }
        if !global {
            let c: PfgenCtrl = self.regs.read(PFGEN_CTRL);
            self.regs.write(PFGEN_CTRL, c.with(PfgenCtrl::PFSWR, 1));
            let r = wait::until(hal, Wait::PfReset, t.pf_reset, || {
                let c: PfgenCtrl = self.regs.read(PFGEN_CTRL);
                if c.0 == u32::MAX {
                    return Some(Err(Error::Gone));
                }
                if !c.is_set(PfgenCtrl::PFSWR) {
                    return Some(Ok(false));
                }
                let s: Rstat = self.regs.read(GLGEN_RSTAT);
                (s.get(Rstat::DEVSTATE) != 0).then_some(Ok(true))
            })
            .await;
            match r {
                Ok(Ok(false)) => {}
                Ok(Ok(true)) => {
                    // i40e_poll_globr()
                    wait::field(
                        hal,
                        Wait::GlobalReset,
                        &self.regs,
                        GLGEN_RSTAT,
                        Rstat::DEVSTATE,
                        0,
                        grst,
                    )
                    .await?;
                }
                Ok(Err(e)) => return Err(e),
                Err(w) => return Err(w.into()),
            }
        }
        self.clear_pxe_mode();
        Ok(())
    }

    /// `i40e_clear_pxe_mode()` without the AQ half (the Admin Queue is
    /// not up at reset): single descriptor fetch/write-back mode off.
    fn clear_pxe_mode(&self) {
        let r: RctlZero = self.regs.read(GLLAN_RCTL_0);
        let v = if self.detected.revision == 0 {
            // "As a work around clear PXE_MODE instead of setting it"
            r.without(RctlZero::PXE_MODE)
        } else {
            r.with(RctlZero::PXE_MODE, 1)
        };
        self.regs.write(GLLAN_RCTL_0, v);
    }

    // -----------------------------------------------------------------
    // Admin Queue
    // -----------------------------------------------------------------

    /// One Admin Queue command: [`AdminQueue::submit`], then
    /// [`AdminQueue::poll`] under `asq_cmd`. Returns the write-back
    /// whatever firmware's return code ([`Completion::ok`] checks it). On
    /// a timeout the command is abandoned and the error is
    /// [`Fault::AdminCritical`] if `ATQLEN.ATQCRIT` is set
    /// (`i40e_asq_send_command()`).
    pub async fn admin<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        desc: crate::wire::aq::Desc,
        buf: Indirect<'_>,
    ) -> Result<Completion> {
        let opcode = desc.opcode;
        self.aq.submit(hal, &self.regs, desc, buf)?;
        let bound = self.cfg.timeouts.asq_cmd;
        let (aq, regs) = (&mut self.aq, &self.regs);
        let r = wait::until(hal, Wait::AdminCommand { opcode }, bound, || {
            aq.poll(hal, regs)
        })
        .await;
        match r {
            Ok(Ok(c)) => Ok(c),
            Ok(Err(e)) => {
                self.aq.abandon();
                Err(e)
            }
            Err(w) => {
                self.aq.abandon();
                let l: AqLen = self.regs.read(PF_ATQLEN);
                if l.0 == u32::MAX {
                    Err(Error::Gone)
                } else if l.is_set(AqLen::CRIT) {
                    Err(Fault::AdminCritical.into())
                } else {
                    Err(w.into())
                }
            }
        }
    }

    /// [`admin`](Self::admin) and require firmware's `OK`.
    pub async fn command<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        desc: crate::wire::aq::Desc,
        buf: Indirect<'_>,
    ) -> Result<Completion> {
        self.admin(hal, desc, buf).await?.ok()
    }

    /// `i40e_init_adminq()`: program both rings, ask firmware its version
    /// (retrying with `i40e_resume_aq()` while it does not answer),
    /// derive `hw->caps`, read the NVM version words, refuse a newer major
    /// API, and release the NVM resource pre-emptively.
    pub async fn init_adminq<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<FwVersion> {
        match self.init_adminq_inner(hal).await {
            Ok(v) => Ok(v),
            Err(e) => {
                // init_adminq_free_arq / _asq
                self.aq.shutdown(&self.regs);
                Err(e)
            }
        }
    }

    async fn init_adminq_inner<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<FwVersion> {
        if self.state == State::New {
            return Err(Invalid::NotReady(Step::AdminQueue).into());
        }
        self.aq.configure(hal, &self.regs)?;
        let mut w = Paced::start(hal, Wait::AdminReady, self.cfg.timeouts.aq_ready);
        let fw = loop {
            match self.command(hal, cmd::get_version(), Indirect::None).await {
                Ok(c) => break w.ready(FwVersion::decode(&c.desc)),
                // "if (ret_code != -EIO) break": a write-back timeout, a
                // critical error or a firmware error other than EBUSY.
                Err(e @ (Error::Timeout { .. } | Error::Device(_)))
                    if !matches!(
                        e,
                        Error::Device(Fault::Admin {
                            rc: AqRc::Ebusy,
                            ..
                        })
                    ) =>
                {
                    w.not_yet_unread().await?;
                    self.aq.configure(hal, &self.regs)?;
                }
                Err(e) => return Err(e),
            }
        };
        self.detected.fw = fw;
        self.detected.caps = hw_caps(self.cfg.board.mac, &fw);
        log!(
            hal,
            Info,
            "fw {}.{}.{:05} api {}.{}",
            fw.fw_major,
            fw.fw_minor,
            fw.fw_build,
            fw.api_major,
            fw.api_minor
        );
        // NVM version words (i40e_init_adminq()).
        let version = self
            .read_nvm_word(hal, crate::nvm::SR_NVM_DEV_STARTER_VERSION)
            .await?;
        let lo = self
            .read_nvm_word(hal, crate::nvm::SR_NVM_EETRACK_LO)
            .await?;
        let hi = self
            .read_nvm_word(hal, crate::nvm::SR_NVM_EETRACK_HI)
            .await?;
        let cfg_ptr = self
            .read_nvm_word(hal, crate::nvm::SR_BOOT_CONFIG_PTR)
            .await?;
        let oem_hi = self
            .read_nvm_word(hal, cfg_ptr.wrapping_add(crate::nvm::NVM_OEM_VER_OFF))
            .await
            .unwrap_or(0);
        let oem_lo = self
            .read_nvm_word(hal, cfg_ptr.wrapping_add(crate::nvm::NVM_OEM_VER_OFF + 1))
            .await
            .unwrap_or(0);
        self.detected.nvm.version = version;
        self.detected.nvm.eetrack = (u32::from(hi) << 16) | u32::from(lo);
        self.detected.nvm.oem_ver = (u32::from(oem_hi) << 16) | u32::from(oem_lo);
        if fw.api_ge(FW_API_VERSION_MAJOR + 1, 0) {
            return Err(Unsupported::ApiVersion {
                major: fw.api_major,
                minor: fw.api_minor,
            }
            .into());
        }
        if fw.api_major == FW_API_VERSION_MAJOR && fw.api_minor > self.cfg.board.api_minor {
            log!(
                hal,
                Debug,
                "NVM image v{}.{} newer than expected v{}.{}",
                fw.api_major,
                fw.api_minor,
                FW_API_VERSION_MAJOR,
                self.cfg.board.api_minor
            );
        } else if !fw.api_ge(1, 4) {
            log!(
                hal,
                Info,
                "NVM image v{}.{} older than expected; update the NVM image",
                fw.api_major,
                fw.api_minor
            );
        }
        // "pre-emptive resource lock release"
        let r = self
            .admin(
                hal,
                cmd::release_resource(cmd::NVM_RESOURCE_ID, 0),
                Indirect::None,
            )
            .await;
        match r {
            Err(Error::Gone) => return Err(Error::Gone),
            // linux: i40e_init_adminq() ignores the pre-emptive release.
            r => hw::ignore(hal, Wait::NvmRelease, r.and_then(Completion::ok)),
        }
        Ok(fw)
    }

    // -----------------------------------------------------------------
    // Discovery
    // -----------------------------------------------------------------

    /// `i40e_get_capabilities(pf, list_func_capabilities)`: list the
    /// function's capabilities into the indirect buffer (40 records; once
    /// more with firmware's size on `ENOMEM`), then the clear-PXE command
    /// Linux sends after it (`i40e_clear_pxe_mode()` with the queue alive).
    pub async fn discover<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<FuncCaps> {
        if !self.aq.is_live() {
            return Err(Invalid::NotReady(Step::AdminQueue).into());
        }
        let mut len = CAPS_BUF_LEN.min(self.aq.buf_len());
        let mut resized = false;
        let caps = loop {
            let c = self
                .admin(
                    hal,
                    cmd::list_caps(opc::LIST_FUNC_CAPABILITIES, len),
                    Indirect::Recv(len),
                )
                .await?;
            match c.rc() {
                AqRc::Ok => {
                    let count = cmd::caps_count(&c.desc);
                    break FuncCaps::parse(
                        &LimitedBytes(self.aq.response(), usize::from(len)),
                        count,
                    );
                }
                // "retry with a larger buffer"
                AqRc::Enomem if !resized && c.desc.datalen <= self.aq.buf_len() => {
                    len = c.desc.datalen;
                    resized = true;
                }
                _ => return Err(Fault::Capabilities.into()),
            }
        };
        self.detected.func_caps = caps;
        // i40e_probe(): i40e_clear_pxe_mode() after capabilities.
        let r = self.admin(hal, cmd::clear_pxe_mode(), Indirect::None).await;
        if matches!(r, Err(Error::Gone)) {
            return Err(Error::Gone);
        }
        // linux: i40e_clear_pxe_mode() ignores the AQ result.
        hw::ignore(
            hal,
            Wait::AdminCommand {
                opcode: opc::CLEAR_PXE_MODE,
            },
            r.and_then(Completion::ok),
        );
        self.regs.write(GLLAN_RCTL_0, RctlZero(1));
        Ok(caps)
    }

    /// `i40e_get_mac_addr()` and `i40e_get_port_mac_addr()`: firmware's
    /// LAN address for this PF (validated as `i40e_probe()` does) and the
    /// port address if firmware has one.
    pub async fn read_mac_addr<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<[u8; 6]> {
        let c = self
            .command(
                hal,
                cmd::mac_address_read(),
                Indirect::Recv(cmd::MAC_ADDRESS_READ_LEN),
            )
            .await?;
        let a = MacAddrs::read(&c.desc, &self.aq.response());
        self.detected.port_addr = a.port;
        let addr = a.lan.unwrap_or([0; 6]);
        if addr == [0; 6] || addr[0] & 1 != 0 {
            return Err(Fault::InvalidMacAddr { addr }.into());
        }
        self.detected.mac_addr = Some(addr);
        Ok(addr)
    }

    // -----------------------------------------------------------------
    // HMC
    // -----------------------------------------------------------------

    /// The FPM layout for the function's queues (`i40e_init_lan_hmc(hw,
    /// num_tx_qp, num_rx_qp, 0, 0)`): reads the object sizes. The backing
    /// buffer [`init_hmc`](Self::init_hmc) wants is `fpm_size` bytes.
    pub fn hmc_layout(&self) -> Result<HmcLayout> {
        let c = &self.detected.func_caps;
        if c.num_tx_qp == 0 && c.num_rx_qp == 0 {
            return Err(Invalid::NotReady(Step::Capabilities).into());
        }
        let sizes = HmcSizes::read(&self.regs)?;
        Ok(layout(&sizes, c.num_tx_qp, c.num_rx_qp)?)
    }

    /// `i40e_init_lan_hmc()` + `i40e_configure_lan_hmc(DIRECT_ONLY)` over
    /// `backing` (at least [`hmc_layout`](Self::hmc_layout)`.fpm_size`
    /// bytes, page aligned). On error the buffer is lost with the
    /// error; call [`hmc_layout`](Self::hmc_layout) first to size it.
    pub fn init_hmc<B: Barrier + ?Sized>(&mut self, b: &B, backing: D) -> Result<()> {
        let l = self.hmc_layout()?;
        let mut h = LanHmc::new(backing, l, self.detected.pf_id)?;
        h.program(b, &self.regs);
        self.hmc = Some(h);
        Ok(())
    }

    // -----------------------------------------------------------------
    // Switch and VSI
    // -----------------------------------------------------------------

    /// `i40e_setup_pf_switch()` for the first time after a reset:
    /// fetch the switch configuration (the MAC's and main VSI's SEIDs);
    /// on PF 0 set the switch's promiscuous mode bit (an `ESRCH` from old
    /// firmware is tolerated); read the main VSI's parameters
    /// (`i40e_add_vsi()` for `I40E_VSI_MAIN`); give it `queue_pairs`
    /// contiguous queues on TC0 (`i40e_vsi_config_tc()` →
    /// `i40e_vsi_setup_queue_map()`); remove the NVM's default
    /// filter for the station address (`i40e_rm_default_mac_filter()`; the
    /// caller installs its own with [`sync_filters`](Self::sync_filters));
    /// turn VLAN stripping off (`i40e_vlan_stripping_disable()`); program
    /// RSS when the function has it ([`configure_rss`](Self::configure_rss),
    /// its failure ignored as Linux does); then, as `i40e_probe()` does
    /// next, unmask only link, media and module events
    /// (`set_phy_int_mask`) and read the link with status events on
    /// (`i40e_link_event()`). Ends in [`State::Configured`].
    pub async fn setup_switch<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<Vsi> {
        if self.hmc.is_none() {
            return Err(Invalid::NotReady(Step::Hmc).into());
        }
        let r = self.setup_switch_inner(hal).await;
        match r {
            Ok(v) => {
                self.enter(hal, State::Configured);
                Ok(v)
            }
            Err(e @ Error::Gone) => Err(self.fail(hal, e)),
            Err(e) => Err(e),
        }
    }

    async fn setup_switch_inner<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<Vsi> {
        // i40e_fetch_switch_configuration()
        let mut seids = SwitchSeids::default();
        let mut next = 0u16;
        let len = SWITCH_CONFIG_BUF_LEN.min(self.aq.buf_len());
        let mut rounds = 0u32;
        loop {
            let c = self
                .command(hal, cmd::get_switch_config(next, len), Indirect::Recv(len))
                .await?;
            let resp = LimitedBytes(self.aq.response(), usize::from(len));
            let (reported, _total) = switch_config_header(&resp);
            let fit = (usize::from(len) / SWITCH_ELEM_SIZE).saturating_sub(1);
            for i in 0..usize::from(reported).min(fit) {
                let e = SwitchElement::read(&resp, SWITCH_ELEM_SIZE * (i + 1));
                seids.apply(e, reported);
            }
            next = cmd::next_seid(&c.desc);
            rounds += 1;
            // A device that keeps answering with a continuation never ends
            // the walk; Linux trusts it, this bounds it by the SEID space.
            if next == 0 || rounds > 1024 {
                break;
            }
        }
        self.detected.seids = seids;
        let (Some(main), Some(mac)) = (seids.main_vsi, seids.mac) else {
            return Err(Fault::NoMainVsi.into());
        };
        if self.detected.pf_id == 0 {
            let tags = self
                .detected
                .caps
                .contains(HwCaps::DOT1AD)
                .then_some(PROBE_SWITCH_TAGS);
            let d = cmd::set_switch_config(SET_SWITCH_CFG_PROMISC, SET_SWITCH_CFG_PROMISC, 0, tags);
            let r = self.admin(hal, d, Indirect::None).await?;
            if !matches!(r.rc(), AqRc::Ok | AqRc::Esrch) {
                // "not a fatal problem, just keep going"
                // linux: i40e_setup_pf_switch(): "not a fatal problem, just keep going".
                hw::ignore(
                    hal,
                    Wait::AdminCommand {
                        opcode: opc::SET_SWITCH_CONFIG,
                    },
                    r.ok(),
                );
            }
        }
        // i40e_add_vsi(): the main VSI already exists; read its context.
        let c = self
            .command(
                hal,
                cmd::get_vsi_params(main),
                Indirect::Recv(VSI_PROPS_LEN),
            )
            .await?;
        let comp = VsiCompletion::decode(&c.desc);
        let info = VsiProperties::read(&LimitedBytes(
            self.aq.response(),
            usize::from(VSI_PROPS_LEN),
        ));
        let uplink = seids.veb.unwrap_or(mac);
        let mut vsi = Vsi {
            seid: comp.seid,
            id: comp.vsi_number,
            uplink,
            info,
        };
        vsi.info.valid_sections = 0;
        // i40e_vsi_config_tc(vsi, 1) → i40e_vsi_setup_queue_map()
        let q = main_vsi_queue_map(&vsi.info, 0, self.cfg.queue_pairs);
        self.command(
            hal,
            cmd::update_vsi_params(vsi.seid),
            Indirect::Send(&q.encode()),
        )
        .await?;
        vsi.info.mapping_flags = q.mapping_flags;
        vsi.info.queue_mapping = q.queue_mapping;
        vsi.info.tc_mapping = q.tc_mapping;
        // i40e_vsi_setup() → i40e_config_netdev(): "remove the default
        // filter and install one specific to the MAC address" (the caller's
        // list installs it: default_filters(), sync_filters()).
        self.filters = FilterMode::default();
        if let Some(addr) = self.detected.mac_addr {
            self.rm_default_mac_filter(hal, vsi.seid, MacAddr(addr))
                .await?;
        }
        // i40e_vlan_stripping_disable()
        let mut v = vsi.info;
        v.valid_sections = VSI_PROP_VLAN_VALID;
        v.port_vlan_flags = VSI_PVLAN_MODE_ALL | VSI_PVLAN_EMOD_NOTHING;
        self.command(
            hal,
            cmd::update_vsi_params(vsi.seid),
            Indirect::Send(&v.encode()),
        )
        .await?;
        vsi.info.port_vlan_flags = v.port_vlan_flags;
        self.vsi = Some(vsi);
        // i40e_setup_pf_switch(): "enable RSS in the HW, even for only one
        // queue, as the stack can use the hash"
        if self.detected.func_caps.rss {
            let r = self.configure_rss(hal).await;
            if matches!(r, Err(Error::Gone)) {
                return Err(Error::Gone);
            }
            // linux: i40e_setup_pf_switch() ignores i40e_pf_config_rss()'s result.
            hw::ignore(hal, Wait::RssConfig, r);
        }
        // i40e_probe(): "The driver only wants link up/down and module
        // qualification reports from firmware."
        let r = self
            .admin(
                hal,
                cmd::set_phy_int_mask(PROBE_PHY_INT_MASK),
                Indirect::None,
            )
            .await?;
        // linux: i40e_probe() only logs a set_phy_int_mask failure.
        hw::ignore(
            hal,
            Wait::AdminCommand {
                opcode: opc::SET_PHY_INT_MASK,
            },
            r.ok(),
        );
        self.update_link(hal).await?;
        Ok(vsi)
    }

    /// `i40e_aq_get_link_info(hw, true, ..)`: read the link and keep
    /// status events on. Returns the old and new status.
    pub async fn update_link<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
    ) -> Result<(LinkStatus, LinkStatus)> {
        let c = self
            .command(hal, cmd::get_link_status(true), Indirect::None)
            .await?;
        let old = self.link;
        self.link = LinkStatus::decode(&c.desc);
        Ok((old, self.link))
    }

    // -----------------------------------------------------------------
    // LAN queues
    // -----------------------------------------------------------------

    /// `i40e_configure_tx_ring()`: the queue's HMC context (base, length,
    /// head write-back to the word after the ring, the VSI's TC0 queue
    /// set), then `QTX_CTL` binding the queue to this PF.
    pub fn configure_tx_ring<B: Barrier + ?Sized, M2: Mmio, D2: DmaBuffer>(
        &mut self,
        b: &B,
        tx: &TxQueue<M2, D2>,
    ) -> Result<()> {
        let q = tx.index();
        let vsi = self.vsi.ok_or(Invalid::NotReady(Step::Switch))?;
        if q >= self.cfg.queue_pairs {
            return Err(Invalid::QueueIndex(q).into());
        }
        let hmc = self.hmc.as_mut().ok_or(Invalid::NotReady(Step::Hmc))?;
        let base = tx.bus_addr().0;
        let ctx = TxqContext {
            new_context: true,
            base: base / 128,
            qlen: tx.count() as u16,
            head_wb_ena: true,
            head_wb_addr: base + u64::from(tx.count()) * TX_DESC_SIZE as u64,
            rdylist: vsi.info.qs_handle[0],
            ..TxqContext::default()
        };
        hmc.set_tx_context(q, &ctx)?;
        // The context is read at the queue enable; QTX_CTL is ordered.
        b.fence(Fence::DmaWrite);
        let ctl = QtxCtl(0)
            .with(QtxCtl::PFVF_Q, QTX_CTL_PF_QUEUE)
            .with(QtxCtl::PF_INDX, u32::from(self.detected.pf_id));
        self.regs.write(qtx_ctl(usize::from(q)), ctl);
        self.flush()?;
        self.tx_ready |= 1 << q;
        Ok(())
    }

    /// `i40e_configure_rx_ring()`: the queue's HMC context (16-byte
    /// descriptors, one buffer, CRC strip, stripped tags to `l2tag1`,
    /// prefetch on, `rxmax`), and `QRX_TAIL` cleared. The caller then
    /// posts buffers and rings the tail.
    pub fn configure_rx_ring<B: Barrier + ?Sized, M2: Mmio, D2: DmaBuffer>(
        &mut self,
        b: &B,
        rx: &RxQueue<M2, D2>,
    ) -> Result<()> {
        let q = rx.index();
        if self.vsi.is_none() {
            return Err(Invalid::NotReady(Step::Switch).into());
        }
        if q >= self.cfg.queue_pairs {
            return Err(Invalid::QueueIndex(q).into());
        }
        let buf_len = rx.options().buffer_len;
        let d = dbuff(buf_len).ok_or(Invalid::RxBufferSize(buf_len))?;
        let chain = self.detected.func_caps.rx_buf_chain_len.max(1);
        let rxmax = self.cfg.max_frame().min(chain * buf_len);
        let revision = self.detected.revision;
        let hmc = self.hmc.as_mut().ok_or(Invalid::NotReady(Step::Hmc))?;
        let ctx = RxqContext {
            dbuff: d,
            base: rx.bus_addr().0 / 128,
            qlen: rx.count() as u16,
            dsize: false,
            hsplit_0: 0,
            rxmax: rxmax as u16,
            lrxqthresh: u8::from(revision != 0),
            crcstrip: true,
            l2tsel: true,
            showiv: false,
            prefena: true,
            ..RxqContext::default()
        };
        debug_assert!(u32::from(d) << RXQ_CTX_DBUFF_SHIFT >= buf_len);
        hmc.set_rx_context(q, &ctx)?;
        b.fence(Fence::DmaWrite);
        // "cache tail for quicker writes, and clear the reg before use"
        self.regs.write(qrx_tail(usize::from(q)), 0);
        self.rx_ready |= 1 << q;
        Ok(())
    }

    /// `i40e_up_complete()`: the misc vector and the queue vectors (or
    /// the MSI/legacy list), the minimum TSO MSS, every ring started (Rx
    /// first), interrupts enabled. Every ring of `queue_pairs` must have
    /// been configured.
    pub async fn up<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let n = self.cfg.queue_pairs;
        let all = if n == 64 { u64::MAX } else { (1u64 << n) - 1 };
        if self.tx_ready & all != all || self.rx_ready & all != all {
            return Err(Invalid::NotReady(Step::Switch).into());
        }
        match self.up_inner(hal).await {
            Ok(()) => {
                self.enter(hal, State::Up);
                Ok(())
            }
            Err(e) => Err(self.fail(hal, e)),
        }
    }

    async fn up_inner<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let n = u32::from(self.cfg.queue_pairs);
        // Linux sets the minimum TSO MSS in probe; it is a register of the
        // function's that survives a down/up.
        let mss = self.regs.read(REG_MSS);
        if mss == u32::MAX {
            return Err(Error::Gone);
        }
        if mss & REG_MSS_MIN_MASK > MSS_64BYTE {
            self.regs
                .write(REG_MSS, (mss & !REG_MSS_MIN_MASK) | MSS_64BYTE);
        }
        self.enable_misc_int_causes();
        let itr = self.cfg.itr >> 1;
        match self.cfg.int_mode {
            IntMode::MsiX => {
                // i40e_setup_misc_vector()
                self.regs.write(PFINT_LNKLST0, lnklst(None));
                self.regs
                    .write(pfint_itr0(crate::irq::RX_ITR as usize), ITR_8K >> 1);
                // i40e_vsi_configure_msix(): vector v = q + 1 serves pair q.
                for q in 0..n {
                    let v = q + 1;
                    let i = q as usize;
                    self.regs
                        .write(pfint_itrn(crate::irq::RX_ITR as usize, i), itr);
                    self.regs
                        .write(pfint_itrn(crate::irq::TX_ITR as usize, i), itr);
                    self.regs.write(pfint_itrn(SW_ITR, i), ITR_20K);
                    self.regs.write(pfint_raten(i), 0);
                    self.regs.write(pfint_lnklstn(i), lnklst(Some(q)));
                    self.regs.write(qint_rqctl(i), rqctl(v, q));
                    self.regs.write(qint_tqctl(i), tqctl(v, None));
                }
            }
            IntMode::Msi | IntMode::Legacy => {
                // i40e_configure_msi_and_legacy(): pair 0 on vector 0.
                self.regs
                    .write(pfint_itr0(crate::irq::RX_ITR as usize), itr);
                self.regs
                    .write(pfint_itr0(crate::irq::TX_ITR as usize), itr);
                self.regs.write(PFINT_LNKLST0, lnklst(Some(0)));
                self.regs.write(qint_rqctl(0), rqctl(0, 0));
                self.regs.write(qint_tqctl(0), tqctl(0, None));
            }
        }
        self.flush()?;
        // i40e_vsi_start_rings(): "do rx first for enable and last for disable"
        for q in 0..n {
            self.control_wait_rx_q(hal, q, true).await?;
        }
        for q in 0..n {
            self.control_wait_tx_q(hal, q, true).await?;
        }
        // i40e_vsi_enable_irq()
        match self.cfg.int_mode {
            IntMode::MsiX => {
                for q in 0..n as usize {
                    self.regs.write(pfint_dyn_ctln(q), dyn_ctl_enable());
                }
                self.regs.write(PFINT_DYN_CTL0, dyn_ctl_enable());
            }
            IntMode::Msi | IntMode::Legacy => self.regs.write(PFINT_DYN_CTL0, dyn_ctl_enable()),
        }
        self.flush()?;
        Ok(())
    }

    /// `i40e_enable_misc_int_causes()`.
    fn enable_misc_int_causes(&self) {
        self.regs.write(PFINT_ICR0_ENA, Icr0(0));
        let _ = self.regs.read(PFINT_ICR0);
        self.regs.write(PFINT_ICR0_ENA, ICR0_ENA_DEFAULT);
        // "SW_ITR_IDX = 0, but don't change INTENA"
        self.regs.write(
            PFINT_DYN_CTL0,
            DynCtl(0)
                .with(DynCtl::SW_ITR_INDX, 3)
                .with(DynCtl::INTENA_MSK, 1),
        );
        // "OTHER_ITR_IDX = 0"
        self.regs.write(PFINT_STAT_CTL0, 0);
    }

    /// `i40e_control_tx_q()` + `i40e_pf_txq_wait()` for PF queue `q`.
    async fn control_wait_tx_q<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        q: u32,
        enable: bool,
    ) -> Result<()> {
        let t = self.cfg.timeouts;
        let abs = self.detected.func_caps.base_queue + q;
        self.pre_tx_queue_cfg_abs(abs, enable);
        if !enable {
            hal.sleep(t.pre_tx_disable).await;
        }
        let reg = qtx_ena(q as usize);
        let cur = self.settle(hal, reg, t.queue_settle).await?;
        if enable == cur.is_set(Qena::QENA_STAT) {
            return Ok(());
        }
        let v = if enable {
            self.regs.write(qtx_head(q as usize), 0);
            cur.with(Qena::QENA_REQ, 1)
        } else {
            cur.without(Qena::QENA_REQ)
        };
        self.regs.write(reg, v);
        wait::bit(
            hal,
            Wait::TxQueueEnable,
            &self.regs,
            reg,
            Qena::QENA_STAT,
            enable,
            t.queue_enable,
        )
        .await?;
        Ok(())
    }

    /// `i40e_control_rx_q()` + `i40e_pf_rxq_wait()`.
    async fn control_wait_rx_q<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        q: u32,
        enable: bool,
    ) -> Result<()> {
        let t = self.cfg.timeouts;
        let reg = qrx_ena(q as usize);
        let cur = self.settle(hal, reg, t.queue_settle).await?;
        if enable == cur.is_set(Qena::QENA_STAT) {
            return Ok(());
        }
        let v = if enable {
            cur.with(Qena::QENA_REQ, 1)
        } else {
            cur.without(Qena::QENA_REQ)
        };
        self.regs.write(reg, v);
        wait::bit(
            hal,
            Wait::RxQueueEnable,
            &self.regs,
            reg,
            Qena::QENA_STAT,
            enable,
            t.queue_enable,
        )
        .await?;
        Ok(())
    }

    /// The `QENA_REQ == QENA_STAT` loop of `i40e_control_*_q()`. Linux
    /// goes on with the last value when it never settles.
    async fn settle<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        reg: hw::Reg<Qena>,
        bound: Bound,
    ) -> Result<Qena> {
        let r = wait::until(hal, Wait::QueueSettle, bound, || {
            let v: Qena = self.regs.read(reg);
            if v.0 == u32::MAX {
                return Some(Err(Error::Gone));
            }
            (v.get(Qena::QENA_REQ) == v.get(Qena::QENA_STAT)).then_some(Ok(v))
        })
        .await;
        match r {
            Ok(v) => v,
            Err(w) => {
                // linux: i40e_control_tx_q()/_rx_q() go on with the last value.
                hw::ignore(hal, Wait::QueueSettle, Err::<(), _>(w));
                let v: Qena = self.regs.read(reg);
                if v.0 == u32::MAX {
                    return Err(Error::Gone);
                }
                Ok(v)
            }
        }
    }

    /// `i40e_down()` without the ring cleanup (the caller resets its
    /// queue values): queue causes and vectors off, then
    /// `i40e_vsi_stop_rings()` (warn the Tx unit, Rx off, a 50 ms gap, Tx
    /// off, wait for both). Timeouts are reported and ignored, as Linux
    /// does.
    pub async fn down<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) {
        let n = u32::from(self.cfg.queue_pairs);
        // i40e_vsi_disable_irq()
        for q in 0..n as usize {
            let v: crate::regs::Qint = self.regs.read(qint_tqctl(q));
            self.regs
                .write(qint_tqctl(q), v.without(crate::regs::Qint::CAUSE_ENA));
            let v: crate::regs::Qint = self.regs.read(qint_rqctl(q));
            self.regs
                .write(qint_rqctl(q), v.without(crate::regs::Qint::CAUSE_ENA));
        }
        match self.cfg.int_mode {
            IntMode::MsiX => {
                for q in 0..n as usize {
                    self.regs.write(pfint_dyn_ctln(q), DynCtl(0));
                }
            }
            IntMode::Msi | IntMode::Legacy => self.regs.write(PFINT_ICR0_ENA, Icr0(0)),
        }
        if self.flush().is_err() {
            // Gone: nothing to stop.
            self.tx_ready = 0;
            self.rx_ready = 0;
            self.enter(hal, State::Failed);
            return;
        }
        // i40e_vsi_stop_rings()
        let base = self.detected.func_caps.base_queue;
        for q in 0..n {
            self.pre_tx_queue_cfg_abs(base + q, false);
        }
        for q in 0..n {
            let r = self.control_rx_off(hal, q).await;
            // linux: i40e_vsi_stop_rings() does not check the Rx disables.
            hw::ignore(hal, Wait::RxQueueEnable, r);
        }
        hal.sleep(self.cfg.timeouts.tx_disable_gap).await;
        for q in 0..n as usize {
            self.regs.write(qtx_ena(q), Qena(0));
        }
        // i40e_vsi_wait_queues_disabled()
        let t = self.cfg.timeouts;
        for q in 0..n as usize {
            let r = wait::bit(
                hal,
                Wait::TxQueueEnable,
                &self.regs,
                qtx_ena(q),
                Qena::QENA_STAT,
                false,
                t.queue_enable,
            )
            .await;
            // linux: i40e_vsi_wait_queues_disabled() only logs, i40e_down() goes on.
            hw::ignore(hal, Wait::TxQueueEnable, r);
            let r = wait::bit(
                hal,
                Wait::RxQueueEnable,
                &self.regs,
                qrx_ena(q),
                Qena::QENA_STAT,
                false,
                t.queue_enable,
            )
            .await;
            hw::ignore(hal, Wait::RxQueueEnable, r);
        }
        self.tx_ready = 0;
        self.rx_ready = 0;
        self.enter(hal, State::Down);
    }

    async fn control_rx_off<H: Sleep + Diag + ?Sized>(&self, hal: &H, q: u32) -> Result<()> {
        let reg = qrx_ena(q as usize);
        let cur = self
            .settle(hal, reg, self.cfg.timeouts.queue_settle)
            .await?;
        if cur.is_set(Qena::QENA_STAT) {
            self.regs.write(reg, cur.without(Qena::QENA_REQ));
        }
        Ok(())
    }

    // -----------------------------------------------------------------
    // Interrupts and the service task
    // -----------------------------------------------------------------

    /// The interrupt context's handle.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle::new(self.regs.clone(), self.cfg.int_mode)
    }

    /// Apply what [`IrqHandle::take_irq`] found; `true` if the service
    /// task should run now (an Admin Queue event, a reset, an MDD or VF
    /// event).
    pub fn on_irq(&mut self, irq: Irq) -> bool {
        if !irq.asserted {
            return false;
        }
        let p = &mut self.pending;
        p.adminq |= irq.adminq;
        p.mdd |= irq.mdd;
        p.vflr |= irq.vflr;
        p.pf_reset |= irq.pf_reset_requested;
        if irq.reset.is_some() {
            p.reset = irq.reset;
        }
        irq.adminq || irq.mdd || irq.vflr || irq.reset.is_some() || irq.pf_reset_requested
    }

    /// `i40e_service_task()`'s Admin Queue part,
    /// `i40e_clean_adminq_subtask()`: clear the queues' error latches,
    /// take up to `I40E_AQ_WORK_LIMIT` events (a link event re-reads the
    /// link with status events on, `i40e_handle_link_event()`), then
    /// re-enable the `ADMINQ` cause. Returns the report and when to run
    /// again (`service_timer_period`).
    pub async fn service<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<(ServiceReport, Instant)> {
        let mut rep = ServiceReport::default();
        if !self.aq.is_live() {
            return Ok((rep, hal.now() + self.cfg.timeouts.service));
        }
        let errs = AqLen::VFE.mask() | AqLen::OVFL.mask() | AqLen::CRIT.mask();
        for (i, reg) in [PF_ARQLEN, PF_ATQLEN].into_iter().enumerate() {
            let v: AqLen = self.regs.read(reg);
            if v.0 == u32::MAX {
                return Err(Error::Gone);
            }
            if v.0 & errs != 0 {
                if i == 0 {
                    rep.queue_errors.0 = v.0 & errs;
                } else {
                    rep.queue_errors.1 = v.0 & errs;
                }
                self.regs.write(reg, AqLen(v.0 & !errs));
            }
        }
        let mut link_event = false;
        let mut taken = 0u16;
        while taken < AQ_WORK_LIMIT {
            let Some(ev) = self.aq.next_event(hal, &self.regs, &mut [])? else {
                break;
            };
            taken += 1;
            if ev.desc.flags.is_set(crate::wire::aq::Flags::ERR) {
                rep.event_error = Some((ev.desc.opcode, ev.desc.rc()));
                break;
            }
            match ev.desc.opcode {
                opc::GET_LINK_STATUS => {
                    let s = LinkStatus::decode(&ev.desc);
                    if s.phy_type == cmd::PHY_TYPE_NOT_SUPPORTED_HIGH_TEMP {
                        log!(
                            hal,
                            Error,
                            "Rx/Tx is disabled: the module does not meet thermal requirements"
                        );
                    } else if s.unqualified_module() {
                        log!(hal, Error, "Rx/Tx is disabled: unsupported SFP module type");
                    }
                    link_event = true;
                }
                opc::EVENT_LAN_OVERFLOW => rep.lan_overflows += 1,
                _ => rep.other += 1,
            }
        }
        rep.events = taken;
        rep.more = taken >= AQ_WORK_LIMIT;
        if link_event {
            // i40e_link_event(): "Do a new status request to re-enable LSE"
            let (old, new) = self.update_link(hal).await?;
            if old.up() != new.up() || (new.up() && old.link_speed != new.link_speed) {
                rep.link = Some(if new.up() {
                    LinkChange::Up(new.speed())
                } else {
                    LinkChange::Down
                });
            }
        }
        if !rep.more {
            self.pending.adminq = false;
        }
        // "re-enable Admin queue interrupt cause"
        let ena: Icr0 = self.regs.read(PFINT_ICR0_ENA);
        if ena.0 == u32::MAX {
            return Err(Error::Gone);
        }
        self.regs.write(PFINT_ICR0_ENA, ena.with(Icr0::ADMINQ, 1));
        self.flush()?;
        Ok((rep, hal.now() + self.cfg.timeouts.service))
    }

    // -----------------------------------------------------------------
    // Shutdown
    // -----------------------------------------------------------------

    /// `i40e_shutdown_adminq()` (telling firmware the driver unloads, if
    /// the send queue is still alive) and `i40e_shutdown_lan_hmc()`: the
    /// state a reset or detach starts from. The rings must be down.
    pub async fn shutdown<H: Hal + ?Sized>(&mut self, hal: &H) {
        if self.aq.is_alive(&self.regs) {
            let r = self
                .admin(hal, cmd::queue_shutdown(true), Indirect::None)
                .await;
            // linux: i40e_shutdown_adminq() ignores i40e_aq_queue_shutdown().
            hw::ignore(
                hal,
                Wait::AdminCommand {
                    opcode: opc::QUEUE_SHUTDOWN,
                },
                r.and_then(Completion::ok),
            );
        }
        self.aq.shutdown(&self.regs);
        if let Some(h) = self.hmc.as_mut() {
            h.shutdown(&self.regs);
        }
        self.filters = FilterMode::default();
        self.vsi = None;
        self.tx_ready = 0;
        self.rx_ready = 0;
        self.enter(hal, State::Shutdown);
    }

    /// Take back the HMC backing pages (after [`shutdown`](Self::shutdown)).
    pub fn take_hmc(&mut self) -> Option<D> {
        self.hmc.take().map(LanHmc::into_buffer)
    }

    /// Hand back the Admin Queue memory and the HMC backing pages.
    pub fn into_buffers(self) -> (AqMemory<D>, Option<D>) {
        let (asq, asq_buf, arq, arq_bufs) = self.aq.into_buffers();
        (
            AqMemory {
                asq,
                asq_buf,
                arq,
                arq_bufs,
            },
            self.hmc.map(LanHmc::into_buffer),
        )
    }

    /// The MAC type.
    #[must_use]
    pub const fn mac(&self) -> MacType {
        self.cfg.board.mac
    }

    pub(crate) fn regs(&self) -> &M {
        &self.regs
    }

    pub(crate) fn aq_mut(&mut self) -> &mut AdminQueue<D> {
        &mut self.aq
    }
}

/// A `ByteSource` limited to the first `n` bytes (the indirect buffer is
/// as long as the queue's buffers; a response is as long as its command).
pub(crate) struct LimitedBytes<S>(pub S, pub usize);

impl<S: hw::ByteSource> hw::ByteSource for LimitedBytes<S> {
    fn len(&self) -> usize {
        self.1.min(self.0.len())
    }
    fn read_into(&self, offset: usize, dst: &mut [u8]) {
        self.0.read_into(offset, dst);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn grst_bound_is_twenty_looks_per_unit() {
        let b = grst_bound(10, ms(100));
        assert_eq!((b.limit, b.poll), (ms(20_000), ms(100)));
        assert_eq!(grst_bound(0, ms(100)).limit, Duration::ZERO);
    }

    #[test]
    fn empr_window() {
        assert!(!fw_empr(0x20));
        assert!(fw_empr(0x21) && fw_empr(0x2A));
        assert!(!fw_empr(0x2B));
    }

    #[test]
    fn max_frame_follows_i40e_max_vsi_frame_size() {
        let mut c =
            Config::for_pci(PciKey::new(quirks::pci_id(quirks::dev_id::SFP_XL710))).unwrap();
        assert_eq!(c.max_frame(), 9728);
        c.rx_buffer_len = 1536;
        assert_eq!(c.max_frame(), 7680);
    }
}
