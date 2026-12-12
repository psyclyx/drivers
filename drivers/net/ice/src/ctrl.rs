//! The control path: attach, reset, the admin queue, discovery, the DDP
//! package, the PF VSI with its scheduler branch and MAC filters, LAN
//! queues, interrupts and link events (Linux `ice_main.c` `ice_probe()`,
//! `ice_init_dev()`, `ice_init_link_events()`, `__ice_clean_ctrlq()`,
//! `ice_handle_link_event()`, `ice_misc_intr()`; `ice_common.c`
//! `ice_init_hw()`, `ice_reset()`, `ice_pf_reset()`, `ice_check_reset()`,
//! `ice_get_caps()`, `ice_aq_get_fw_ver()`, `ice_acquire_res()`,
//! `ice_release_res()`, `ice_ena_vsi_txq()`, `ice_dis_vsi_txq()`;
//! `ice_controlq.c` `ice_init_all_ctrlq()`, `ice_init_check_adminq()`,
//! `ice_shutdown_ctrlq()`; `ice_ddp.c` `ice_init_pkg()`; `ice_sched.c`
//! `ice_sched_init_port()`, `ice_sched_add_vsi_to_topo()`;
//! `ice_base.c` `ice_setup_rx_ctx()`, `ice_setup_tx_ctx()`,
//! `ice_vsi_ctrl_one_rx_ring()`; `ice_nvm.c` `ice_init_nvm()`,
//! `ice_read_flat_nvm()`).
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | `ice_probe()` to `ice_set_mac_type()` (reads `PF_FUNC_RID`) |
//! | [`Controller::reset`] | `ice_init_hw()` up to `ice_clear_pxe_mode()`: PF reset, admin queue, version check, clear PF configuration |
//! | [`Controller::discover`] | the rest of `ice_init_hw()`: NVM, capabilities, switch, scheduler, link, MAC, PHY firmware |
//! | [`Controller::load_package`] | `ice_copy_and_init_pkg()`, then `ice_set_vlan_mode()` under the lock and `ice_post_pkg_dwnld_vlan_mode_cfg()` (`ctrl::vlan`) |
//! | [`Controller::add_vsi`] | `ice_vsi_init()` + `ice_sched_cfg_vsi()` + `ice_fltr_add_mac_and_broadcast()` + `ice_vsi_cfg_rss_lut_key()` |
//! | [`Controller::configure_rss`], [`Controller::set_rss_lut`], [`Controller::set_rss_key`], [`Controller::read_rss_lut`], [`Controller::read_rss_key`] | `ice_vsi_cfg_rss_lut_key()`, `ice_set_rss_lut()`, `ice_set_rss_key()`, `ice_get_rss_lut()`, `ice_get_rss_key()` (`ctrl::rss`) |
//! | [`Controller::configure_link`], [`Controller::init_phy_user_cfg`], [`Controller::phy_cfg`], [`Controller::set_link`] | `ice_init_link()` / `ice_open_internal()`, `ice_init_phy_user_cfg()`, `ice_phy_cfg()`, `ice_set_link()` (`ctrl::phy`) |
//! | [`Controller::start_tx_queue`] / [`Controller::stop_tx_queue`] | `ice_vsi_cfg_txq()` / `ice_vsi_stop_tx_ring()` |
//! | [`Controller::configure_rx_queue`], [`Controller::enable_rx_queue`] | `ice_vsi_cfg_rxq()`, `ice_vsi_ctrl_one_rx_ring()` |
//! | [`Controller::enable_misc_irq`], [`Controller::map_queue_irq`] | `ice_req_irq_msix_misc()`, `ice_vsi_map_rings_to_vectors()` |
//! | [`Controller::enable_link_events`] | `ice_init_link_events()` |
//! | [`Controller::service`] | `ice_clean_adminq_subtask()` / `__ice_clean_ctrlq()` |
//! | [`Controller::global_reset`] | `ice_reset(hw, ICE_RESET_CORER / _GLOBR)` |
//! | [`Controller::shutdown`] | `ice_deinit_hw()`'s `ice_destroy_all_ctrlq()` |

use core::time::Duration;

use hw::time::{ms, s, us};
use hw::{
    Barrier, Bound, ByteSource, Diag, DmaBuffer, Fence, Hal, Mmio, PciKey, lifecycle, log, wait,
};

use crate::cq::{Completion, ControlQueue, Data, QueueErrors};
use crate::error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use crate::irq::{
    self, ITR_20K, Irq, IrqEvents, IrqHandle, RX_ITR, TX_ITR, dyn_ena, dyn_misc_init, itr_reg,
};
use crate::quirks::{Board, MacInfo, board_for};
use crate::regs::{
    ADMINQ, CauseCtl, FuncRid, GL_MNG_FWSM, GL_PWR_MODE_CTL, GLGEN_RSTAT, GLGEN_RSTCTL,
    GLGEN_RTRIG, GLINT_CTL, GLNVM_FLA, GLNVM_GENS, GLNVM_ULD, IntCtl, MngFwsm, NvmFla, NvmGens,
    OICR_ENA_DEFAULT, Oicr, PF_FUNC_RID, PFGEN_CTRL, PFINT_FW_CTL, PFINT_MBX_CTL, PFINT_OICR,
    PFINT_OICR_CTL, PFINT_OICR_ENA, PfgenCtrl, PwrModeCtl, QrxCtrl, QrxFlxp, RESET_DONE_MASK,
    RXQ_CTX_DWORDS, Rstat, Rstctl, Rtrig, glint_dyn_ctl, glint_itr, qint_rqctl, qint_tqctl,
    qrx_context, qrx_ctrl, qrx_tail, qrxflxp_cntxt,
};
use crate::rx::{RxQueue, dbuf};
use crate::tx::{TxNode, TxQueue};
use crate::wire::aq::{self, ApiCheck, Desc, ResGrant, Version, api_check, opc, res};
use crate::wire::caps::{self, DevCaps, FuncCaps};
use crate::wire::ctx::{BASE_SHIFT, RxqCtx, TxqCtx, VMVF_TYPE_PF};
use crate::wire::ddp::{Package, PkgInfo, PkgList, PkgState, PkgVer, fw_compatible, pkg_state};
use crate::wire::desc::RXDID_FLEX_NIC;
use crate::wire::link::{self, LinkStatus, Speed};
use crate::wire::nvm::{self, NvmVersion};
use crate::wire::rss::RssKey;
use crate::wire::sched::{self, DefaultTopology, MAX_LAYERS, Resources};
use crate::wire::txq;
use crate::wire::vsi::{self, PortInfo, SwCfgElem, VsiAdded, VsiProps};

mod phy;
mod rss;
mod vlan;

pub use phy::{LinkPolicy, LinkSetup, PhyInfo};
pub use rss::RssInfo;
pub use vlan::VlanInfo;

/// Every bounded wait and fixed delay of the control path, with Linux's
/// values. Tests shorten them; kernels use [`Timeouts::LINUX`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `PFGEN_CTRL.PFSWR` to clear: `ICE_GLOBAL_CFG_LOCK_TIMEOUT +
    /// ICE_PF_RESET_WAIT_COUNT` (5300) × `mdelay(1)`.
    pub pf_reset: Bound,
    /// `GLGEN_RSTAT.DEVSTATE` poll interval (`mdelay(100)`); the limit is
    /// computed from `GLGEN_RSTCTL` ([`device_active_bound`]).
    pub device_active_poll: Duration,
    /// `GLNVM_ULD` loads: `ICE_PF_RESET_WAIT_COUNT` (300) × `mdelay(10)`.
    pub reset_loads: Bound,
    /// A control queue command: `ICE_CTL_Q_SQ_CMD_TIMEOUT` (1 s), polled
    /// every 20 µs (`rd32_poll_timeout(.., 20, ..)` in `ice_sq_done()`).
    pub command: Bound,
    /// Between admin queue init attempts: `ICE_CTL_Q_ADMIN_INIT_MSEC`.
    pub admin_init_retry: Duration,
    /// Between resource requests: `ICE_RES_POLLING_DELAY_MS`.
    pub resource_poll: Duration,
    /// The global configuration lock: `ICE_GLOBAL_CFG_LOCK_TIMEOUT` (5 s),
    /// also the hold time asked of firmware.
    pub global_cfg_lock: Duration,
    /// The NVM lock wait (`ICE_NVM_TIMEOUT` is the hold time asked; Linux
    /// polls at most that long too).
    pub nvm_lock: Duration,
    /// Releasing a resource: 10 × `ICE_CTL_Q_SQ_CMD_TIMEOUT`, retried
    /// every `usleep_range(1000, 2000)` while it times out.
    pub release: Bound,
    /// Between download attempts refused for the signature: `msleep(20)`.
    pub pkg_retry_delay: Duration,
    /// `QRX_CTRL.QENA_STAT`: `ICE_Q_WAIT_MAX_RETRY` (50) × `usleep_range(20, 40)`.
    pub rx_queue: Bound,
    /// `GL_MNG_FWSM.FW_LOADING`: `ice_wait_fw_load(hw, 30000)`, polled
    /// every 10 ms.
    pub phy_fw_load: Bound,
}

impl Timeouts {
    /// Linux's values.
    pub const LINUX: Self = Self {
        pf_reset: Bound::new(ms(5300), ms(1)),
        device_active_poll: ms(100),
        reset_loads: Bound::new(ms(3000), ms(10)),
        command: Bound::new(s(1), us(20)),
        admin_init_retry: ms(100),
        resource_poll: ms(10),
        global_cfg_lock: ms(5000),
        nvm_lock: ms(nvm::NVM_TIMEOUT_MS as u64),
        release: Bound::new(s(10), ms(1)),
        pkg_retry_delay: ms(20),
        rx_queue: Bound::new(us(50 * 40), us(20)),
        phy_fw_load: Bound::new(s(30), ms(10)),
    };
}

/// `ice_check_reset()`'s bound: `GLGEN_RSTCTL.GRSTDEL` (100 ms units)
/// plus one second "for outstanding AQ commands".
#[must_use]
pub const fn device_active_bound(rstctl: Rstctl, poll: Duration) -> Bound {
    Bound::new(ms((rstctl.get(Rstctl::GRSTDEL) as u64 + 10) * 100), poll)
}

/// Retry counts Linux hard-codes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// Admin queue init attempts after a firmware critical error
    /// (`ICE_CTL_Q_ADMIN_INIT_TIMEOUT` + 1).
    pub admin_init: u32,
    /// Download Package attempts while firmware refuses the signature
    /// (`ice_ddp_send_hunk()`: 5).
    pub pkg_download: u32,
}

impl Retries {
    /// Linux's values.
    pub const LINUX: Self = Self {
        admin_init: 11,
        pkg_download: 5,
    };
}

/// Caller configuration (`ice_probe()` and `ice_sw_init()` defaults).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// What `ice_pci_tbl` matched on.
    pub key: PciKey,
    /// The board the id selects.
    pub board: Board,
    /// Wait bounds and delays.
    pub timeouts: Timeouts,
    /// Retry counts.
    pub retries: Retries,
    /// Largest frame the VSI's queues accept (`vsi->max_frame`):
    /// `ICE_MAX_FRAME_LEGACY_RX`-free default of MTU 1500 + 18 + VLAN.
    pub max_frame: u16,
    /// Frame size given to Set MAC Configuration (`ICE_AQ_SET_MAC_FRAME_SIZE_MAX`).
    pub mac_max_frame: u16,
    /// The RSS hash key (`vsi->rss_hkey_user`; Linux fills it from
    /// `netdev_rss_key_fill()`, random per boot: kernels should do the same).
    pub rss_key: RssKey,
    /// Queues RSS spreads over (0: every Rx queue of the VSI, as
    /// `netif_get_num_default_rss_queues()` allows).
    pub rss_queues: u16,
    /// Link speeds, FEC and flow control to request.
    pub link: LinkPolicy,
}

impl Config {
    /// Linux's defaults for a device in `ice_pci_tbl`; `None` when the
    /// table does not bind it.
    #[must_use]
    pub const fn for_pci(key: PciKey) -> Option<Self> {
        let Some(board) = board_for(key) else {
            return None;
        };
        Some(Self {
            key,
            board,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
            max_frame: 1500 + 14 + 4 + 4,
            mac_max_frame: link::MAX_FRAME_SIZE,
            rss_key: DEFAULT_RSS_KEY,
            rss_queues: 0,
            link: LinkPolicy::LINUX,
        })
    }
}

/// A fixed RSS key (the Microsoft verification key, its first 12 bytes
/// again as the extended hash key) for [`Config::for_pci`]; a kernel
/// replaces it with random bytes as `netdev_rss_key_fill()` does.
pub const DEFAULT_RSS_KEY: RssKey = [
    0x6d, 0x5a, 0x56, 0xda, 0x25, 0x5b, 0x0e, 0xc2, 0x41, 0x67, 0x25, 0x3d, 0x43, 0xa3, 0x8f, 0xb0,
    0xd0, 0xca, 0x2b, 0xcb, 0xae, 0x7b, 0x30, 0xb4, 0x77, 0xcb, 0x2d, 0xa3, 0x80, 0x30, 0xf2, 0x0c,
    0x6a, 0x42, 0xb7, 0x3b, 0xbe, 0xac, 0x01, 0xfa, 0x6d, 0x5a, 0x56, 0xda, 0x25, 0x5b, 0x0e, 0xc2,
    0x41, 0x67, 0x25, 0x3d,
];

/// Where the controller is in its life.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Constructed; registers only read.
    New,
    /// PF reset done, admin queue up, PF configuration cleared.
    Reset,
    /// Capabilities, switch, scheduler and port discovered.
    Discovered,
    /// The PF VSI exists: queues can start.
    Ready,
    /// The admin queue is shut down.
    Stopped,
    /// A sequence failed or a reset warning arrived: reset again.
    Failed,
}

hw::staged! {
    State {
        New => Attached,
        Reset => Reset,
        Discovered => Configured,
        Ready => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}

/// The scheduler's shape as discovered (`hw->num_tx_sched_layers`,
/// `hw->max_children`, `hw->sw_entry_point_layer`, the TC 0 node).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SchedInfo {
    /// Query Scheduler Resources.
    pub res: Resources,
    /// The root's TEID.
    pub root: u32,
    /// TC 0's TEID and layer.
    pub tc0: (u32, u8),
    /// The software entry point layer.
    pub sw_entry_layer: u8,
    /// The VSI layer (`ice_sched_get_vsi_layer()`).
    pub vsi_layer: u8,
    /// The queue-group layer (`ice_sched_get_qgrp_layer()`).
    pub qgrp_layer: u8,
}

/// A downloaded (or already active) package.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PkgLoad {
    /// How it ended (`enum ice_ddp_state`'s successes).
    pub state: PkgState,
    /// The package offered.
    pub ours: PkgVer,
    /// The package active in firmware.
    pub active: PkgInfo,
    /// Buffers sent.
    pub buffers: u32,
}

/// What the driver learned from the device at run time; kept apart from
/// [`Config`] and the id-keyed [`Board`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Detected {
    /// `PF_FUNC_RID.FUNC_NUM` (`hw->pf_id`).
    pub pf_id: u8,
    /// `hw->logical_pf_id`.
    pub logical_pf_id: u8,
    /// Get Version.
    pub fw: Version,
    /// `ice_aq_ver_check()`'s verdict (`None` before the admin queue).
    pub api: Option<ApiCheck>,
    /// `hw->itr_gran` in µs (`ice_get_itr_intrl_gran()`).
    pub itr_gran: u8,
    /// Shadow RAM words (`flash->sr_words`).
    pub sr_words: u32,
    /// NVM version words.
    pub nvm: NvmVersion,
    /// Device capabilities.
    pub dev_caps: DevCaps,
    /// Function capabilities.
    pub func_caps: FuncCaps,
    /// The physical port.
    pub port: PortInfo,
    /// The scheduler.
    pub sched: SchedInfo,
    /// The LAN MAC address (`port_info->mac.perm_addr`).
    pub mac: [u8; 6],
    /// The last link status.
    pub link: LinkStatus,
    /// The package (`None`: not loaded, or safe mode).
    pub pkg: Option<PkgLoad>,
    /// Admin queue init attempts the last reset took.
    pub admin_init_attempts: u32,
    /// A reset warning arrived (`hw->reset_ongoing`).
    pub reset_warning: Option<irq::ResetType>,
    /// The VLAN mode (single or double) and how it was chosen.
    pub vlan: VlanInfo,
    /// The PHY: NVM types, user configuration, lenient mode.
    pub phy: PhyInfo,
    /// RSS on the PF VSI, once configured.
    pub rss: Option<RssInfo>,
}

/// The PF VSI: its number, queues and scheduler branch.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Vsi {
    /// Hardware VSI number.
    pub num: u16,
    /// First Rx queue (function-relative) and count.
    pub rxq: (u16, u16),
    /// First Tx queue (function-relative) and count.
    pub txq: (u16, u16),
    /// Scheduler nodes added for it, by layer (0: none).
    pub nodes: [u32; MAX_LAYERS],
    /// The queue-group node Tx queues hang under.
    pub qgrp: u32,
    /// Switch rule indices of the unicast and broadcast filters.
    pub rules: [u16; 2],
}

/// A link transition.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkEvent {
    /// Nothing changed.
    NoChange,
    /// Carrier on.
    Up {
        /// The speed firmware reports.
        speed: Option<Speed>,
    },
    /// Carrier off.
    Down,
}

/// What one [`Controller::service`] pass did (`__ice_clean_ctrlq()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Service {
    /// The last link transition seen.
    pub link: LinkEvent,
    /// Events consumed.
    pub events: u32,
    /// Events with `ERR`.
    pub errors: u32,
    /// Events the driver does not handle (logged, as Linux's "unknown event").
    pub unhandled: u32,
    /// Error indications cleared from the length registers.
    pub queue_errors: QueueErrors,
    /// `ICE_DFLT_IRQ_WORK` events were consumed and more wait.
    pub more: bool,
}

/// `ICE_DFLT_IRQ_WORK`: events per service pass.
pub const IRQ_WORK: u32 = 256;

/// The E800 PF: registers, the admin queue and the control-path state.
pub struct Controller<M, D> {
    regs: M,
    cfg: Config,
    info: MacInfo,
    aq: ControlQueue<D>,
    state: State,
    detected: Detected,
    vsi: Option<Vsi>,
}

impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// Attach: read `PF_FUNC_RID`. `aq` must be over the admin queue
    /// registers. Writes nothing.
    pub fn new(regs: M, aq: ControlQueue<D>, cfg: Config) -> Result<Self> {
        if aq.regs() != ADMINQ {
            return Err(Invalid::QueueGeometry {
                len: aq.geometry().sq_len,
                buf: aq.geometry().sq_buf,
            }
            .into());
        }
        if matches!(cfg.board.info.mac, crate::quirks::MacType::Unknown) {
            return Err(Unsupported::MacType.into());
        }
        let rid = regs.read(PF_FUNC_RID);
        if rid.is_all_ones() {
            return Err(Error::Gone);
        }
        Ok(Self {
            regs,
            info: cfg.board.info,
            cfg,
            aq,
            state: State::New,
            detected: Detected {
                pf_id: rid.get(FuncRid::FUNC_NUM) as u8,
                ..Detected::default()
            },
            vsi: None,
        })
    }

    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The MAC generation's row.
    #[must_use]
    pub const fn info(&self) -> &MacInfo {
        &self.info
    }
    /// The lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// What discovery found.
    #[must_use]
    pub const fn detected(&self) -> &Detected {
        &self.detected
    }
    /// The PF VSI.
    #[must_use]
    pub const fn vsi(&self) -> Option<&Vsi> {
        self.vsi.as_ref()
    }
    /// The register handle (a data-path queue or the mailbox takes a clone).
    pub const fn mmio(&self) -> &M {
        &self.regs
    }
    /// The admin queue.
    pub const fn adminq(&self) -> &ControlQueue<D> {
        &self.aq
    }
    /// The largest ring this MAC takes.
    #[must_use]
    pub const fn max_ring(&self) -> u32 {
        self.info.max_ring
    }

    /// A clone of the register handle for a data-path queue.
    #[must_use]
    pub fn mmio_handle(&self) -> M
    where
        M: Clone,
    {
        self.regs.clone()
    }

    /// The interrupt handle for misc vector `misc`.
    #[must_use]
    pub fn irq_handle(&self, misc: u16) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle::new(self.regs.clone(), misc)
    }

    fn require(&self, ok: bool) -> Result<()> {
        if ok {
            Ok(())
        } else {
            Err(Invalid::NotReady { state: self.state }.into())
        }
    }

    fn fail<H: Diag + ?Sized>(&mut self, hal: &H, e: Error) -> Error {
        lifecycle::enter(hal, &mut self.state, State::Failed);
        e
    }

    // ------------------------------------------------------------------
    // The command channel
    // ------------------------------------------------------------------

    /// Post one admin command (the sync primitive under [`command`](Self::command)).
    pub fn submit_command<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        desc: Desc,
        data: Data<'_>,
    ) -> Result<crate::cq::Ticket> {
        self.aq.submit(b, &self.regs, desc, data)
    }

    /// Look for its completion (the sync primitive under [`command`](Self::command)).
    pub fn poll_command<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<Option<Completion>> {
        self.aq.poll(b, &self.regs)
    }

    /// The last completion's response buffer.
    #[must_use]
    pub fn response(&self) -> crate::cq::Window<'_, D> {
        self.aq.response()
    }

    /// Issue one admin command and wait for it (`ice_sq_send_cmd()`):
    /// submit, poll under `Timeouts::command`, and on a timeout tell a
    /// firmware critical error from a slow command. Returns the completion
    /// whatever its return code.
    pub async fn command_raw<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        desc: Desc,
        data: Data<'_>,
    ) -> Result<Completion> {
        let opcode = desc.opcode;
        self.aq.submit(hal, &self.regs, desc, data)?;
        let t = self.cfg.timeouts.command;
        let (aq, regs) = (&mut self.aq, &self.regs);
        let r = wait::until(hal, Wait::Command { opcode }, t, || {
            match aq.poll(hal, regs) {
                Ok(None) => None,
                Ok(Some(c)) => Some(Ok(c)),
                Err(e) => Some(Err(e)),
            }
        })
        .await;
        match r {
            Ok(Ok(c)) => Ok(c),
            Ok(Err(e)) => {
                // gone, or a response that overran its buffer: the command is over
                self.aq.abandon();
                Err(e)
            }
            Err(w) => {
                self.aq.abandon();
                // linux: "Critical FW error" vs "Writeback timeout", both -EIO
                Err(match self.aq.critical(&self.regs) {
                    None => Error::Gone,
                    Some(true) => Fault::QueueCritical.into(),
                    Some(false) => w.into(),
                })
            }
        }
    }

    /// [`command_raw`](Self::command_raw), with a non-zero return code an
    /// error (`sq_last_status` → `-EIO`).
    pub async fn command<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        desc: Desc,
        data: Data<'_>,
    ) -> Result<Desc> {
        let c = self.command_raw(hal, desc, data).await?;
        let rc = c.desc.rc();
        if rc == aq::AqRc::Ok {
            Ok(c.desc)
        } else {
            Err(Fault::Command {
                opcode: desc.opcode,
                rc,
            }
            .into())
        }
    }

    // ------------------------------------------------------------------
    // Reset
    // ------------------------------------------------------------------

    /// `ice_check_reset()`: wait for the device to be active after a
    /// global reset, then for every reset-time load.
    async fn check_reset<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let t = self.cfg.timeouts;
        let rstctl = self.regs.read(GLGEN_RSTCTL);
        if rstctl.is_all_ones() {
            return Err(Error::Gone);
        }
        let bound = device_active_bound(rstctl, t.device_active_poll);
        wait::field(
            hal,
            Wait::DeviceActive,
            &self.regs,
            GLGEN_RSTAT,
            Rstat::DEVSTATE,
            0,
            bound,
        )
        .await?;
        let regs = &self.regs;
        wait::until(hal, Wait::ResetLoads, t.reset_loads, || {
            let v = regs.read(GLNVM_ULD).0;
            if v == u32::MAX {
                return Some(Err(Error::Gone));
            }
            (v & RESET_DONE_MASK == RESET_DONE_MASK).then_some(Ok(()))
        })
        .await??;
        Ok(())
    }

    /// `ice_pf_reset()`: if a global reset is in progress wait it out,
    /// otherwise set `PFGEN_CTRL.PFSWR` and wait for it to clear. (Linux
    /// polls `ICE_GLOBAL_CFG_LOCK_TIMEOUT + ICE_PF_RESET_WAIT_COUNT` times
    /// but compares against the second alone, so a PF reset that never
    /// completes is reported as success; here the bound is the sum and
    /// expiry is an error.)
    async fn pf_reset<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let rstat = self.regs.read(GLGEN_RSTAT);
        let uld = self.regs.read(GLNVM_ULD).0;
        if rstat.is_all_ones() || uld == u32::MAX {
            return Err(Error::Gone);
        }
        if rstat.get(Rstat::DEVSTATE) != 0 || uld & RESET_DONE_MASK != RESET_DONE_MASK {
            return self.check_reset(hal).await;
        }
        let ctrl = self.regs.read(PFGEN_CTRL);
        self.regs.write(PFGEN_CTRL, ctrl.with(PfgenCtrl::PFSWR, 1));
        wait::bit(
            hal,
            Wait::PfReset,
            &self.regs,
            PFGEN_CTRL,
            PfgenCtrl::PFSWR,
            false,
            self.cfg.timeouts.pf_reset,
        )
        .await?;
        Ok(())
    }

    /// `ice_get_itr_intrl_gran()`.
    fn itr_gran(&mut self) -> Result<()> {
        let v = self.regs.read(GL_PWR_MODE_CTL);
        if v.is_all_ones() {
            return Err(Error::Gone);
        }
        // linux: ICE_MAX_AGG_BW_200G/100G/50G -> ICE_ITR_GRAN_ABOVE_25 (2),
        // ICE_MAX_AGG_BW_25G -> ICE_ITR_GRAN_MAX_25 (4)
        self.detected.itr_gran = if v.get(PwrModeCtl::CAR_MAX_BW) == 3 {
            4
        } else {
            2
        };
        Ok(())
    }

    /// `ice_init_check_adminq()`: Get Version and `ice_aq_ver_check()`.
    async fn check_adminq<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let d = self
            .command(hal, Desc::direct(opc::GET_VER), Data::None)
            .await?;
        let v = Version::from_desc(&d);
        self.detected.fw = v;
        let (maj, min) = self.info.api;
        let verdict = api_check(v.api_major, v.api_minor, maj, min);
        self.detected.api = Some(verdict);
        match verdict {
            ApiCheck::NewerMajor => Err(Unsupported::FirmwareApi {
                major: v.api_major,
                minor: v.api_minor,
            }
            .into()),
            ApiCheck::NewerMinor => {
                log!(
                    hal,
                    Info,
                    "firmware API {}.{} newer than expected {maj}.{min}; please update the driver",
                    v.api_major,
                    v.api_minor
                );
                Ok(())
            }
            ApiCheck::Older => {
                log!(
                    hal,
                    Info,
                    "firmware API {}.{} older than expected {maj}.{min}; please update the NVM",
                    v.api_major,
                    v.api_minor
                );
                Ok(())
            }
            ApiCheck::Expected => Ok(()),
        }
    }

    /// `ice_shutdown_ctrlq(hw, ICE_CTL_Q_ADMIN, unloading)`: Queue Shutdown
    /// if the queue is alive (result ignored, as Linux does), then the
    /// register teardown.
    async fn shutdown_adminq<H: Hal + ?Sized>(&mut self, hal: &H, unloading: bool) {
        if self.aq.is_started() && self.aq.is_alive(&self.regs) {
            let d = Desc::direct(opc::Q_SHUTDOWN).with_p8(0, u8::from(unloading));
            // linux: ice_shutdown_ctrlq() ignores ice_aq_q_shutdown()'s status
            let r = self.command(hal, d, Data::None).await;
            hw::ignore(hal, Wait::QueueShutdown, r);
        }
        self.aq.stop(&self.regs);
    }

    /// `ice_init_hw()`'s first half: PF reset (`ice_reset(hw,
    /// ICE_RESET_PFR)`), ITR granularity, the admin queue with
    /// `ice_init_all_ctrlq()`'s retry ladder on firmware errors, the API
    /// check, Clear PF Configuration and Clear PXE Mode.
    pub async fn reset<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        match self.reset_inner(hal).await {
            Ok(()) => {
                lifecycle::enter(hal, &mut self.state, State::Reset);
                Ok(())
            }
            Err(e) => Err(self.fail(hal, e)),
        }
    }

    async fn reset_inner<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.vsi = None;
        self.detected.rss = None;
        self.detected.reset_warning = None;
        if self.aq.is_started() {
            self.aq.stop(&self.regs);
        }
        self.pf_reset(hal).await?;
        self.itr_gran()?;
        let t = self.cfg.timeouts;
        let mut attempt = 0;
        loop {
            attempt += 1;
            self.aq.start(hal, &self.regs)?;
            match self.check_adminq(hal).await {
                Ok(()) => break,
                // linux: only -EIO (a dead or critical queue, a failed
                // command) retries; the API check's refusal does too in
                // Linux, pointlessly, and not here.
                Err(e @ (Error::Timeout { .. } | Error::Device(_)))
                    if attempt < self.cfg.retries.admin_init =>
                {
                    log!(hal, Debug, "retry admin queue init after {e}");
                    self.shutdown_adminq(hal, true).await;
                    hal.sleep(t.admin_init_retry).await;
                }
                Err(e) => {
                    self.aq.stop(&self.regs);
                    return Err(e);
                }
            }
        }
        self.detected.admin_init_attempts = attempt;
        self.command(hal, Desc::direct(opc::CLEAR_PF_CFG), Data::None)
            .await?;
        if self.aq.is_alive(&self.regs) {
            // linux: ice_clear_pxe_mode() ignores the result
            let d = Desc::direct(opc::CLEAR_PXE_MODE).with_p8(0, 0x2);
            let r = self.command(hal, d, Data::None).await;
            hw::ignore(
                hal,
                Wait::Command {
                    opcode: opc::CLEAR_PXE_MODE,
                },
                r,
            );
        }
        Ok(())
    }

    /// `ice_reset(hw, ICE_RESET_CORER / ICE_RESET_GLOBR)`: trigger a core
    /// (or global) reset and wait for the device (`ice_check_reset()`).
    /// The admin queue is gone afterwards: [`reset`](Self::reset) again.
    pub async fn global_reset<H: Hal + ?Sized>(&mut self, hal: &H, global: bool) -> Result<()> {
        self.aq.abandon();
        let v = self.regs.read(GLGEN_RTRIG);
        if v.is_all_ones() {
            return Err(self.fail(hal, Error::Gone));
        }
        let bit = if global { Rtrig::GLOBR } else { Rtrig::CORER };
        self.regs.write(GLGEN_RTRIG, v.with(bit, 1));
        let _ = self.regs.read(GLGEN_RSTAT); // ice_flush()
        lifecycle::enter(hal, &mut self.state, State::New);
        self.vsi = None;
        match self.check_reset(hal).await {
            Ok(()) => {
                self.aq.stop(&self.regs);
                Ok(())
            }
            Err(e) => Err(self.fail(hal, e)),
        }
    }

    /// Queue Shutdown and tear the admin queue down (`ice_deinit_hw()`'s
    /// `ice_destroy_all_ctrlq()`).
    pub async fn shutdown<H: Hal + ?Sized>(&mut self, hal: &H) {
        self.shutdown_adminq(hal, true).await;
        self.vsi = None;
        lifecycle::enter(hal, &mut self.state, State::Stopped);
    }

    // ------------------------------------------------------------------
    // Resources
    // ------------------------------------------------------------------

    /// `ice_acquire_res()`: request `id`; while another function holds it,
    /// ask again every `resource_poll` for as long as firmware says the
    /// owner may keep it (at most `limit`). `Ok(false)`: someone already
    /// did the work (`-EALREADY`, global config lock only).
    async fn acquire<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        id: u16,
        access: u16,
        hold: u32,
        limit: Duration,
    ) -> Result<bool> {
        let d = aq::req_res(id, access, hold);
        let c = self.command_raw(hal, d, Data::None).await?;
        let first = match aq::res_grant(id, &c.desc) {
            ResGrant::Granted { .. } => return Ok(true),
            ResGrant::AlreadyDone => return Ok(false),
            ResGrant::Refused(rc) => {
                return Err(Fault::Command {
                    opcode: opc::REQ_RES,
                    rc,
                }
                .into());
            }
            ResGrant::Busy { timeout_ms } => timeout_ms,
        };
        let bound = Bound::new(
            ms(u64::from(first)).min(limit),
            self.cfg.timeouts.resource_poll,
        );
        let mut w = wait::Paced::start(hal, Wait::Resource { id }, bound);
        loop {
            w.not_yet(u64::from(first)).await?;
            let c = self.command_raw(hal, d, Data::None).await?;
            match aq::res_grant(id, &c.desc) {
                ResGrant::Granted { .. } => return Ok(w.ready(true)),
                ResGrant::AlreadyDone => return Ok(w.ready(false)),
                ResGrant::Refused(rc) => {
                    return Err(Fault::Command {
                        opcode: opc::REQ_RES,
                        rc,
                    }
                    .into());
                }
                ResGrant::Busy { .. } => {}
            }
        }
    }

    /// `ice_release_res()`: Release Resource, retried while it times out
    /// (for up to `Timeouts::release`); the outcome is ignored, as Linux's
    /// `void` function does.
    async fn release<H: Hal + ?Sized>(&mut self, hal: &H, id: u16) {
        let mut w = wait::Paced::start(hal, Wait::ReleaseResource, self.cfg.timeouts.release);
        let r: Result<()> = loop {
            match self.command(hal, aq::release_res(id), Data::None).await {
                Err(Error::Timeout { .. }) => {
                    if let Err(e) = w.not_yet_unread().await {
                        break Err(e.into());
                    }
                }
                Ok(_) => {
                    w.ready(());
                    break Ok(());
                }
                Err(e) => break Err(e),
            }
        };
        hw::ignore(hal, Wait::ReleaseResource, r);
    }

    /// `ice_read_sr_word()` for consecutive words: NVM Read of Shadow RAM
    /// under the NVM resource, one sector at a time.
    pub async fn read_sr<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        word: u16,
        out: &mut [u16],
    ) -> Result<()> {
        let mut off = u32::from(word) * 2;
        let end = off + out.len() as u32 * 2;
        if self.detected.sr_words != 0 && end > self.detected.sr_words * 2 {
            return Err(Invalid::BufferTooSmall {
                need: end as usize,
                have: self.detected.sr_words as usize * 2,
            }
            .into());
        }
        let mut i = 0usize;
        while off < end {
            let n = nvm::chunk(off, end - off);
            let last = off + n == end;
            let d = nvm::read(off, n as u16, last).ok_or(Invalid::BufferTooSmall {
                need: end as usize,
                have: nvm::MAX_OFFSET as usize,
            })?;
            let limit = self.cfg.timeouts.nvm_lock;
            self.acquire(hal, res::NVM, res::READ, nvm::NVM_TIMEOUT_MS, limit)
                .await?;
            let r = self.command(hal, d, Data::Read(n as u16)).await;
            if r.is_ok() {
                let resp = self.aq.response();
                for k in 0..(n as usize / 2) {
                    out[i + k] = resp.u16_at(2 * k);
                }
            }
            self.release(hal, res::NVM).await;
            r?;
            i += n as usize / 2;
            off += n;
        }
        Ok(())
    }

    // ------------------------------------------------------------------
    // Discovery
    // ------------------------------------------------------------------

    /// The rest of `ice_init_hw()`: NVM mode and version (`ice_init_nvm()`),
    /// device and function capabilities (`ice_get_caps()`), the physical
    /// port (`ice_get_initial_sw_cfg()`), the scheduler
    /// (`ice_sched_query_res_alloc()`, `ice_sched_init_port()` with the
    /// default nodes removed), link status (`ice_aq_get_link_info()`), the
    /// LAN address (`ice_aq_manage_mac_read()`), the MAC frame size
    /// (`ice_aq_set_mac_cfg()`) and the PHY firmware (`ice_wait_fw_load()`).
    pub async fn discover<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.require(self.state == State::Reset)?;
        match self.discover_inner(hal).await {
            Ok(()) => {
                lifecycle::enter(hal, &mut self.state, State::Discovered);
                Ok(())
            }
            Err(e) => Err(self.fail(hal, e)),
        }
    }

    async fn discover_inner<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        // ice_init_nvm()
        let gens = self.regs.read(GLNVM_GENS);
        let fla = self.regs.read(GLNVM_FLA);
        if gens.is_all_ones() || fla.is_all_ones() {
            return Err(Error::Gone);
        }
        self.detected.sr_words = nvm::sr_words(gens.get(NvmGens::SR_SIZE));
        if !fla.is_set(NvmFla::LOCKED) {
            return Err(Unsupported::BlankNvm.into());
        }
        let mut w = [0u16; 1];
        self.read_sr(hal, nvm::SR_NVM_DEV_STARTER_VER, &mut w)
            .await?;
        let mut e = [0u16; 2];
        self.read_sr(hal, nvm::SR_NVM_EETRACK_LO, &mut e).await?;
        self.detected.nvm = NvmVersion {
            dev_starter: w[0],
            eetrack: u32::from(e[0]) | (u32::from(e[1]) << 16),
        };

        // ice_get_caps(): device first, then function.
        let full = aq::MAX_BUF_LEN as u16;
        let d = self
            .command(hal, Desc::direct(opc::LIST_DEV_CAPS), Data::Read(full))
            .await?;
        let dev = DevCaps::parse(&self.aq.response(), d.p32(4));
        self.detected.dev_caps = dev;
        self.detected.logical_pf_id =
            caps::logical_pf_id(dev.common.valid_functions, self.detected.pf_id);
        let d = self
            .command(hal, Desc::direct(opc::LIST_FUNC_CAPS), Data::Read(full))
            .await?;
        self.detected.func_caps = FuncCaps::parse(&self.aq.response(), d.p32(4), &dev);

        // ice_get_initial_sw_cfg()
        let mut port = None;
        let mut next = 0u16;
        loop {
            let d = self
                .command(
                    hal,
                    vsi::get_sw_cfg(next),
                    Data::Read(vsi::SW_CFG_BUF_LEN as u16),
                )
                .await?;
            let (n, count) = vsi::sw_cfg_counts(&d);
            let resp = self.aq.response();
            let count = usize::from(count).min(resp.len() / vsi::SW_CFG_ELEM_SIZE);
            for i in 0..count {
                port = vsi::port_from(&SwCfgElem::read(&resp, i), port);
            }
            if n == 0 || n == next {
                break;
            }
            next = n;
        }
        self.detected.port = port.ok_or(Fault::NoPort)?;

        self.init_sched(hal).await?;

        // ice_aq_get_link_info(pi, false, ..)
        self.get_link(hal, false).await?;

        // ice_aq_manage_mac_read(): up to two entries.
        let d = self
            .command(
                hal,
                link::manage_mac_read(),
                Data::Read(2 * link::MAC_READ_ENTRY as u16),
            )
            .await?;
        let mac = link::lan_mac(&d, &self.aq.response()).ok_or(Fault::NoMacAddress)?;
        self.detected.mac = mac;

        self.command(hal, link::set_mac_cfg(self.cfg.mac_max_frame), Data::None)
            .await?;

        // ice_wait_fw_load(hw, 30000)
        let fwsm = self.regs.read(GL_MNG_FWSM);
        if fwsm.is_all_ones() {
            return Err(Error::Gone);
        }
        if fwsm.is_set(MngFwsm::FW_LOADING) {
            log!(
                hal,
                Info,
                "link initialization is blocked by PHY firmware initialization"
            );
            let t = self.cfg.timeouts.phy_fw_load;
            wait::bit(
                hal,
                Wait::PhyFirmware,
                &self.regs,
                GL_MNG_FWSM,
                MngFwsm::FW_LOADING,
                false,
                t,
            )
            .await?;
        }
        Ok(())
    }

    /// `ice_sched_query_res_alloc()` + `ice_sched_init_port()`.
    async fn init_sched<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let d = Desc::direct(opc::QUERY_SCHED_RES);
        self.command(hal, d, Data::Read(sched::QUERY_RES_SIZE as u16))
            .await?;
        let res = Resources::read(&self.aq.response());
        let Some(qgl) = res.qgrp_layer() else {
            return Err(Unsupported::SchedLayers(res.layers).into());
        };
        let d = sched::get_dflt_topo(self.detected.port.lport);
        let d = self
            .command(hal, d, Data::Read(aq::MAX_BUF_LEN as u16))
            .await?;
        let topo = DefaultTopology::read(&self.aq.response(), d.p8(1))
            .map_err(|why| Fault::Topology { why })?;
        let Some((tc_layer, tc)) = topo.tc0() else {
            return Err(Fault::Protocol {
                opcode: opc::GET_DFLT_TOPO,
            }
            .into());
        };
        // linux: "need a valid SW entry point to build a Tx tree"
        if topo.sw_entry_layer == 0 || topo.sw_entry_layer <= tc_layer {
            return Err(Unsupported::NoEntryPoint.into());
        }
        let vsil = sched::vsi_layer(res.layers, topo.sw_entry_layer);
        if vsil < topo.sw_entry_layer || vsil > qgl {
            return Err(Unsupported::SchedLayers(res.layers).into());
        }
        // ice_sched_rm_dflt_nodes()
        let (removals, n) = topo.removals();
        for &(parent, teid) in &removals[..n] {
            let buf = sched::delete_elem(parent, teid);
            let d = Desc::direct(opc::DELETE_SCHED_ELEMS)
                .with_p16(0, 1)
                .reads_buffer();
            let d = self.command(hal, d, Data::Write(&buf)).await?;
            if d.p16(2) != 1 {
                return Err(Fault::Protocol {
                    opcode: opc::DELETE_SCHED_ELEMS,
                }
                .into());
            }
        }
        self.detected.sched = SchedInfo {
            res,
            root: topo.root().node_teid,
            tc0: (tc.node_teid, tc_layer),
            sw_entry_layer: topo.sw_entry_layer,
            vsi_layer: vsil,
            qgrp_layer: qgl,
        };
        Ok(())
    }

    /// Get Link Status (`ice_aq_get_link_info()`), enabling or disabling
    /// link status events.
    async fn get_link<H: Hal + ?Sized>(&mut self, hal: &H, lse: bool) -> Result<LinkStatus> {
        let d = link::get_link_status(self.detected.port.lport, lse);
        let len = self.info.link_status_len as u16;
        self.command(hal, d, Data::Read(len)).await?;
        let s = LinkStatus::read(&self.aq.response());
        self.detected.link = s;
        Ok(s)
    }

    /// `ice_init_link_events()`: unmask link up/down, media, module
    /// qualification and PHY firmware events, and enable link status
    /// events. Returns the link as it stands.
    pub async fn enable_link_events<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<LinkStatus> {
        self.require(matches!(self.state, State::Discovered | State::Ready))?;
        let lport = self.detected.port.lport;
        self.command(
            hal,
            link::set_event_mask(lport, link::LINK_EVENT_MASK),
            Data::None,
        )
        .await?;
        self.get_link(hal, true).await
    }

    // ------------------------------------------------------------------
    // The package
    // ------------------------------------------------------------------

    /// `ice_copy_and_init_pkg()` without the copy: verify the package,
    /// find this MAC's segment and metadata, check it against the NVM's
    /// package (`ice_chk_pkg_compat()`), take the global configuration
    /// lock, download its buffers in order (retrying a signature refusal
    /// as `ice_ddp_send_hunk()` does), release the lock and compare what
    /// firmware reports active (`ice_get_ddp_pkg_state()`).
    pub async fn load_package<H: Hal + ?Sized>(&mut self, hal: &H, blob: &[u8]) -> Result<PkgLoad> {
        self.require(matches!(self.state, State::Discovered | State::Ready))?;
        let pkg = Package::parse(blob).map_err(Invalid::from)?;
        let (seg, meta) = pkg.info(self.info.pkg_segment).map_err(Invalid::from)?;
        let plan = pkg
            .plan(self.info.pkg_segment, self.info.pkg_sign)
            .map_err(Invalid::from)?;

        let list = self.pkg_list(hal).await?;
        if !fw_compatible(seg.format, list.in_nvm()) {
            return Err(Fault::PackageMismatch.into());
        }

        let mut buffers = 0u32;
        let mut already = false;
        if plan.clone().next().is_some() {
            let t = self.cfg.timeouts;
            let hold = t.global_cfg_lock.as_millis() as u32;
            if self
                .acquire(hal, res::GLBL_LOCK, res::WRITE, hold, t.global_cfg_lock)
                .await?
            {
                let mut r = self.download(hal, plan, &mut buffers).await;
                if r.is_ok() {
                    // ice_post_dwnld_pkg_actions(), still under the lock
                    let bufs = seg.ice_buffers().map_err(Invalid::from)?;
                    r = self.set_vlan_mode(hal, bufs).await;
                }
                self.release(hal, res::GLBL_LOCK).await;
                r?;
            } else {
                already = true;
            }
        }

        // ice_download_pkg() → ice_post_pkg_dwnld_vlan_mode_cfg()
        self.cache_vlan_mode(hal).await?;

        let list = self.pkg_list(hal).await?;
        let active = *list.active().ok_or(Fault::PackageNotSupported)?;
        let state = pkg_state(&meta, &active, already);
        if !state.is_usable() {
            return Err(Fault::PackageNotSupported.into());
        }
        let load = PkgLoad {
            state,
            ours: meta.ver,
            active,
            buffers,
        };
        self.detected.pkg = Some(load);
        Ok(load)
    }

    async fn pkg_list<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<PkgList> {
        let d = Desc::direct(opc::GET_PKG_INFO_LIST);
        self.command(hal, d, Data::Read(PkgInfo::RESPONSE as u16))
            .await?;
        Ok(PkgList::read(&self.aq.response()))
    }

    /// The download loop (`ice_dwnld_cfg_bufs_no_lock()` and
    /// `ice_ddp_send_hunk()`).
    async fn download<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        plan: crate::wire::ddp::Plan<'_>,
        sent: &mut u32,
    ) -> Result<()> {
        let t = self.cfg.timeouts;
        for hunk in plan {
            let mut d = Desc::direct(opc::DOWNLOAD_PKG).reads_buffer();
            if hunk.last {
                d = d.with_p8(0, 1);
            }
            let mut attempt = 0;
            loop {
                attempt += 1;
                let c = self.command_raw(hal, d, Data::Write(hunk.buf)).await?;
                let rc = c.desc.rc();
                if rc == aq::AqRc::Ok {
                    break;
                }
                let retry = matches!(rc, aq::AqRc::Enosec | aq::AqRc::Ebadsig);
                if !retry || attempt >= self.cfg.retries.pkg_download {
                    let resp = self.aq.response();
                    return Err(Fault::PackageDownload {
                        rc,
                        offset: resp.u32_at(0),
                        info: resp.u32_at(4),
                    }
                    .into());
                }
                hal.sleep(t.pkg_retry_delay).await;
            }
            *sent += 1;
        }
        Ok(())
    }

    // ------------------------------------------------------------------
    // The VSI
    // ------------------------------------------------------------------

    /// Create the PF VSI for `queues` queue pairs starting at
    /// function-relative queue `first`: Add VSI (`ice_vsi_init()`), its
    /// scheduler branch on TC 0 (`ice_sched_add_vsi_to_topo()` and
    /// `ice_sched_add_vsi_child_nodes()`: one node per layer from the
    /// software entry point to the queue-group layer), and the unicast
    /// and broadcast MAC filters (`ice_fltr_add_mac_and_broadcast()`).
    pub async fn add_vsi<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        first: u16,
        queues: u16,
    ) -> Result<Vsi> {
        self.require(self.state == State::Discovered)?;
        let c = self.detected.func_caps.common;
        if queues == 0
            || u32::from(first) + u32::from(queues) > c.num_rxq
            || u32::from(first) + u32::from(queues) > c.num_txq
        {
            return Err(Invalid::QueueIndex(first.saturating_add(queues)).into());
        }
        let si = self.detected.sched;
        let max = si.res.max_children[usize::from(si.qgrp_layer)];
        if max != 0 && queues > max {
            return Err(Invalid::TooManyQueues { want: queues, max }.into());
        }
        match self.add_vsi_inner(hal, first, queues).await {
            Ok(v) => {
                self.vsi = Some(v);
                lifecycle::enter(hal, &mut self.state, State::Ready);
                if self.rss_enabled() {
                    // linux: ice_vsi_cfg_def() ignores ice_vsi_cfg_rss_lut_key()
                    let r = self.configure_rss(hal).await;
                    if let Err(Error::Gone) = r {
                        return Err(self.fail(hal, Error::Gone));
                    }
                    hw::ignore(hal, Wait::RssConfig, r);
                }
                Ok(v)
            }
            Err(e) => Err(self.fail(hal, e)),
        }
    }

    async fn add_vsi_inner<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        first: u16,
        queues: u16,
    ) -> Result<Vsi> {
        let sw_id = self.detected.port.sw_id as u8;
        let props = VsiProps::pf(sw_id, first, queues, self.detected.vlan.dvm).encode();
        let d = self
            .command(hal, vsi::add_vsi(), Data::Write(&props))
            .await?;
        let added = VsiAdded::from_desc(&d);
        let si = self.detected.sched;
        let mut nodes = [0u32; MAX_LAYERS];
        let mut parent = si.tc0.0;
        for layer in si.sw_entry_layer..=si.qgrp_layer {
            let buf = sched::add_elem(parent);
            let d = Desc::direct(opc::ADD_SCHED_ELEMS)
                .with_p16(0, 1)
                .reads_buffer();
            let d = self.command(hal, d, Data::Write(&buf)).await?;
            let node = sched::Node::read(&self.aq.response(), sched::GRP_HDR_SIZE);
            if d.p16(2) != 1 || node.node_teid == 0 {
                return Err(Fault::Protocol {
                    opcode: opc::ADD_SCHED_ELEMS,
                }
                .into());
            }
            nodes[usize::from(layer)] = node.node_teid;
            parent = node.node_teid;
        }
        let mac = self.detected.mac;
        let mut rules = [0u16; 2];
        for (i, addr) in [mac, [0xff; 6]].into_iter().enumerate() {
            let buf = vsi::mac_rule(addr, added.vsi_num);
            self.command(hal, vsi::add_sw_rules(1), Data::Write(&buf))
                .await?;
            rules[i] = vsi::Rule::read(&self.aq.response(), 0).index;
        }
        Ok(Vsi {
            num: added.vsi_num,
            rxq: (first, queues),
            txq: (first, queues),
            nodes,
            qgrp: parent,
            rules,
        })
    }

    fn vsi_ready(&self) -> Result<Vsi> {
        match (self.state, self.vsi) {
            (State::Ready, Some(v)) => Ok(v),
            _ => Err(Invalid::NotReady { state: self.state }.into()),
        }
    }

    // ------------------------------------------------------------------
    // LAN queues
    // ------------------------------------------------------------------

    /// `ice_vsi_cfg_txq()`: pack the Tx context (`ice_setup_tx_ctx()`) and
    /// have firmware create the queue under the VSI's queue group
    /// (`ice_ena_vsi_txq()`); the queue records the TEID firmware returns.
    pub async fn start_tx_queue<H: Hal + ?Sized, M2: Mmio, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        q: &mut TxQueue<M2, D2>,
    ) -> Result<TxNode> {
        let v = self.vsi_ready()?;
        if q.index() < v.txq.0 || q.index() >= v.txq.0 + v.txq.1 {
            return Err(Invalid::QueueIndex(q.index()).into());
        }
        let ctx = TxqCtx {
            base: q.bus_addr().0 >> BASE_SHIFT,
            port_num: self.detected.port.lport,
            pf_num: self.detected.pf_id,
            vmvf_type: VMVF_TYPE_PF,
            src_vsi: v.num,
            tsyn_ena: 1,
            qlen: q.count() as u16,
            tso_ena: 1,
            tso_qnum: q.index(),
            legacy_int: 1,
            ..TxqCtx::default()
        };
        // ice_vsi_alloc_rings(): the ring's VLAN tag location
        q.set_vlan_l2tag2(self.detected.vlan.dvm);
        let buf = txq::add_txq(v.qgrp, q.index(), &ctx);
        self.command(hal, txq::add_txqs(), Data::Write(&buf))
            .await?;
        let resp = self.aq.response();
        let teid = resp.u32_at(txq::Q_TEID_OFFSET);
        if resp.u16_at(txq::GRP_HDR) != q.index() || teid == 0 {
            return Err(Fault::Protocol {
                opcode: opc::ADD_TXQS,
            }
            .into());
        }
        let node = TxNode {
            parent: v.qgrp,
            teid,
        };
        q.set_node(Some(node));
        Ok(node)
    }

    /// `ice_vsi_stop_tx_ring()` → `ice_dis_vsi_txq()`: Disable Tx LAN
    /// Queues for one queue, then forget its node.
    pub async fn stop_tx_queue<H: Hal + ?Sized, M2: Mmio, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        q: &mut TxQueue<M2, D2>,
    ) -> Result<()> {
        let Some(node) = q.node() else {
            return Ok(());
        };
        let buf = txq::dis_txq(node.parent, q.index());
        self.command(hal, txq::dis_txqs(), Data::Write(&buf))
            .await?;
        q.set_node(None);
        Ok(())
    }

    /// `ice_vsi_cfg_rxq()` / `ice_setup_rx_ctx()`: the flexible descriptor
    /// profile (`ice_write_qrxflxp_cntxt(hw, pf_q, ICE_RXDID_FLEX_NIC, 3,
    /// true)`), the packed Rx context into `QRX_CONTEXT(0..8, q)`, the
    /// tail to 0. Post buffers next, then [`enable_rx_queue`](Self::enable_rx_queue).
    pub fn configure_rx_queue<B: Barrier + ?Sized, M2: Mmio, D2: DmaBuffer>(
        &mut self,
        b: &B,
        q: &RxQueue<M2, D2>,
    ) -> Result<RxqCtx> {
        let v = self.vsi_ready()?;
        let i = q.index();
        if i < v.rxq.0 || i >= v.rxq.0 + v.rxq.1 {
            return Err(Invalid::QueueIndex(i).into());
        }
        let opts = q.options();
        let dbuf = dbuf(opts.buffer_len).ok_or(Invalid::RxBufferSize(opts.buffer_len))?;
        let ctx = RxqCtx {
            base: q.bus_addr().0 >> BASE_SHIFT,
            qlen: q.count() as u16,
            dbuf,
            dsize: 1,
            crcstrip: 1,
            // linux: L2TSEL 0 in double VLAN mode (the outer tag in
            // L2TAG2_2ND), 1 otherwise
            l2tsel: u8::from(!self.detected.vlan.dvm),
            // linux: min(max_frame, ICE_MAX_CHAINED_RX_BUFS * rx_buf_len)
            rxmax: u32::from(self.cfg.max_frame).min(5 * opts.buffer_len) as u16,
            lrxqthresh: 1,
            prefena: 1,
            ..RxqCtx::default()
        };
        let qi = usize::from(i);
        // The ring was zeroed when the queue was made: visible before the
        // device is pointed at it (Linux: wr32() orders after memory writes).
        b.fence(Fence::DmaWrite);
        let flxp = self.regs.read(qrxflxp_cntxt(qi));
        if flxp.is_all_ones() {
            return Err(Error::Gone);
        }
        self.regs.write(
            qrxflxp_cntxt(qi),
            flxp.with(QrxFlxp::RXDID_IDX, u32::from(RXDID_FLEX_NIC))
                .with(QrxFlxp::RXDID_PRIO, 3)
                .with(QrxFlxp::TS, 1),
        );
        for (k, w) in ctx.dwords().iter().enumerate().take(RXQ_CTX_DWORDS) {
            self.regs.write(qrx_context(k, qi), *w);
        }
        self.regs.write(qrx_tail(qi), 0);
        Ok(ctx)
    }

    /// `ice_vsi_ctrl_one_rx_ring(vsi, true, ..)` + `ice_pf_rxq_wait()`:
    /// request the queue on and wait for `QENA_STAT`.
    pub async fn enable_rx_queue<H: Hal + ?Sized>(&mut self, hal: &H, queue: u16) -> Result<()> {
        self.ctrl_rx_queue(hal, queue, true).await
    }

    /// The same, off.
    pub async fn disable_rx_queue<H: Hal + ?Sized>(&mut self, hal: &H, queue: u16) -> Result<()> {
        self.ctrl_rx_queue(hal, queue, false).await
    }

    async fn ctrl_rx_queue<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        queue: u16,
        on: bool,
    ) -> Result<()> {
        let v = self.vsi_ready()?;
        if queue < v.rxq.0 || queue >= v.rxq.0 + v.rxq.1 {
            return Err(Invalid::QueueIndex(queue).into());
        }
        let r = qrx_ctrl(usize::from(queue));
        let cur = self.regs.read(r);
        if cur.is_all_ones() {
            return Err(Error::Gone);
        }
        if cur.is_set(QrxCtrl::QENA_STAT) == on {
            return Ok(());
        }
        let want = if on {
            cur.with(QrxCtrl::QENA_REQ, 1)
        } else {
            cur.without(QrxCtrl::QENA_REQ)
        };
        // linux: wr32() after the buffers were posted with a fenced tail
        hal.fence(Fence::DmaWrite);
        self.regs.write(r, want);
        let t = self.cfg.timeouts.rx_queue;
        wait::bit(
            hal,
            Wait::RxQueue { queue },
            &self.regs,
            r,
            QrxCtrl::QENA_STAT,
            on,
            t,
        )
        .await?;
        Ok(())
    }

    // ------------------------------------------------------------------
    // Interrupts
    // ------------------------------------------------------------------

    fn check_vector(&self, v: u16) -> Result<()> {
        let n = self.detected.func_caps.common.num_msix_vectors;
        if n != 0 && u32::from(v) >= n {
            return Err(Invalid::VectorIndex(v).into());
        }
        Ok(())
    }

    /// `ice_req_irq_msix_misc()`: `ice_ena_misc_vector()` (clear and
    /// enable the "other" causes), `ice_ena_ctrlq_interrupts()` (route the
    /// admin queue, mailbox and other causes to `vector`), its Rx ITR, and
    /// `ice_irq_dynamic_ena()`.
    pub fn enable_misc_irq(&mut self, vector: u16) -> Result<()> {
        self.check_vector(vector)?;
        let r = &self.regs;
        let v = usize::from(vector);
        r.write(PFINT_OICR_ENA, Oicr(0));
        if r.read(PFINT_OICR).is_all_ones() {
            return Err(Error::Gone);
        }
        r.write(PFINT_OICR_ENA, Oicr(OICR_ENA_DEFAULT));
        r.write(glint_dyn_ctl(v), dyn_misc_init());
        let route = CauseCtl(0)
            .with(CauseCtl::MSIX_INDX, u32::from(vector))
            .with(CauseCtl::CAUSE_ENA, 1);
        r.write(PFINT_OICR_CTL, route);
        r.write(PFINT_FW_CTL, route);
        r.write(PFINT_MBX_CTL, route);
        r.write(glint_itr(RX_ITR as usize, v), itr_reg(ITR_20K));
        r.write(glint_dyn_ctl(v), dyn_ena());
        Ok(())
    }

    /// `ice_cfg_itr_gran()`, `ice_cfg_txq_interrupt()`,
    /// `ice_cfg_rxq_interrupt()`, `ice_cfg_itr()` and
    /// `ice_irq_dynamic_ena()` for one queue pair on `vector`.
    pub fn map_queue_irq(&mut self, txq: u16, rxq: u16, vector: u16) -> Result<()> {
        self.check_vector(vector)?;
        let r = &self.regs;
        let g = r.read(GLINT_CTL);
        if g.is_all_ones() {
            return Err(Error::Gone);
        }
        let gran = irq::ITR_GRAN_US;
        let want = IntCtl(0)
            .with(IntCtl::ITR_GRAN_200, gran)
            .with(IntCtl::ITR_GRAN_100, gran)
            .with(IntCtl::ITR_GRAN_50, gran)
            .with(IntCtl::ITR_GRAN_25, gran);
        if g != want {
            r.write(GLINT_CTL, want);
        }
        let v = usize::from(vector);
        let tq = CauseCtl(0)
            .with(CauseCtl::MSIX_INDX, u32::from(vector))
            .with(CauseCtl::ITR_INDX, TX_ITR)
            .with(CauseCtl::CAUSE_ENA, 1);
        r.write(qint_tqctl(usize::from(txq)), tq);
        r.write(
            qint_rqctl(usize::from(rxq)),
            tq.with(CauseCtl::ITR_INDX, RX_ITR),
        );
        r.write(glint_itr(RX_ITR as usize, v), itr_reg(ITR_20K));
        r.write(glint_itr(TX_ITR as usize, v), itr_reg(ITR_20K));
        r.write(glint_dyn_ctl(v), dyn_ena());
        Ok(())
    }

    /// Apply an [`Irq`] (`ice_misc_intr()`): a reset warning fails the
    /// controller until it is reset (`hw->reset_ongoing`).
    pub fn on_irq(&mut self, irq: Irq) -> IrqEvents {
        let ev = irq::classify(&irq);
        if let Some(r) = ev.reset {
            self.detected.reset_warning = Some(r);
            self.state = State::Failed;
        }
        if ev.gone {
            self.state = State::Failed;
        }
        ev
    }

    /// `__ice_clean_ctrlq()` for the admin queue: clear the error
    /// indications, then consume up to [`IRQ_WORK`] events, folding link
    /// status events into the link state (`ice_handle_link_event()`).
    /// Never waits.
    pub fn service<H: Barrier + Diag + ?Sized>(&mut self, hal: &H) -> Result<Service> {
        let queue_errors = self.aq.take_errors(&self.regs)?;
        let mut s = Service {
            link: LinkEvent::NoChange,
            events: 0,
            errors: 0,
            unhandled: 0,
            queue_errors,
            more: false,
        };
        let was = self.detected.link.up();
        while s.events < IRQ_WORK {
            let got = self.aq.receive(hal, &self.regs, |ev, msg| {
                let status =
                    (ev.desc.opcode == opc::GET_LINK_STATUS).then(|| LinkStatus::read(msg));
                (*ev, status)
            })?;
            let Some((ev, status)) = got else {
                break;
            };
            s.events += 1;
            if ev.is_error() {
                s.errors += 1;
                continue;
            }
            if let Some(l) = status {
                self.detected.link = l;
                s.link = if l.up() == was {
                    LinkEvent::NoChange
                } else if l.up() {
                    LinkEvent::Up { speed: l.speed() }
                } else {
                    LinkEvent::Down
                };
            } else {
                s.unhandled += 1;
                log!(
                    hal,
                    Debug,
                    "admin queue event {:#06x} ignored",
                    ev.desc.opcode
                );
            }
        }
        s.more = s.events == IRQ_WORK && self.aq.has_event(&self.regs) == Some(true);
        Ok(s)
    }

    /// Hand back the register handle and the admin queue's buffers.
    pub fn into_buffers(self) -> (M, D, D) {
        let (sq, rq) = self.aq.into_buffers();
        (self.regs, sq, rq)
    }
}
