//! The control path: host controller enable/stop, UIC commands (DME
//! get/set, link startup, hibernate, power mode change), list start-up,
//! device management requests (NOP OUT, query), task management, and the
//! device initialisation sequence.
//!
//! Every function here that waits is `async` and yields only through
//! `Hal::sleep` inside [`wait_for`] or directly. The sequences and bounds
//! are Linux's:
//!
//! | Here | Linux (`drivers/ufs/core/ufshcd.c`) |
//! |------|-------|
//! | [`Controller::new`] | `ufshcd_hba_capabilities()`, `ufshcd_get_ufs_version()` |
//! | [`Controller::stop`] | `ufshcd_hba_stop()` |
//! | [`Controller::enable`] | `ufshcd_hba_enable()` → `ufshcd_hba_execute_hce()` (or the `BROKEN_HCE` DME reset/enable) |
//! | [`Controller::uic_command`] | `ufshcd_send_uic_cmd()` (`ufshcd_ready_for_uic_cmd()`, `ufshcd_dispatch_uic_cmd()`, `ufshcd_wait_for_uic_cmd()`) |
//! | [`Controller::uic_pwr_ctrl`] | `ufshcd_uic_pwr_ctrl()` |
//! | [`Controller::dme_get`] / [`dme_set`](Controller::dme_set) | `ufshcd_dme_get_attr()` / `ufshcd_dme_set_attr()` |
//! | [`Controller::hibern8_enter`] / [`hibern8_exit`](Controller::hibern8_exit) | `ufshcd_uic_hibern8_enter()` / `_exit()` |
//! | [`Controller::link_startup`] | `ufshcd_link_startup()` |
//! | [`Controller::make_operational`] | `ufshcd_make_hba_operational()` + `ufshcd_config_mcq()` + `ufshcd_mcq_enable()` |
//! | [`Controller::verify_dev_init`] | `ufshcd_verify_dev_init()` |
//! | [`Controller::query`] and wrappers | `ufshcd_exec_dev_cmd()`, `ufshcd_query_flag()`, `ufshcd_query_attr()`, `__ufshcd_query_descriptor()` and their `_retry` forms |
//! | [`Controller::complete_dev_init`] | `ufshcd_complete_dev_init()` |
//! | [`Controller::read_device_info`] | `ufshcd_device_params_init()` (geometry, device descriptor, product name, device quirks, max power mode) |
//! | [`Controller::config_pwr_mode`] | `ufshcd_config_pwr_mode()` → `ufshcd_dme_change_power_mode()` |
//! | [`Controller::init_device`] | `ufshcd_device_init()` + `ufshcd_post_device_init()` |
//! | [`Controller::task_management`] | `ufshcd_issue_tm_cmd()` |

use core::time::Duration;

use pure_hw::wait::{wait_bit, wait_for};
use pure_hw::{BusAddr, Hal, Mmio, PciConfig, PciId, WaitError, log};

use crate::eh::ErrorState;
use crate::error::{Error, Invalid, Unsupported, Wait};
use crate::list::ListConfig;
use crate::mcq::{HwQueue, McqConfig, McqRegs};
use crate::queue::{Completion, Queue, Tag, TagSet};
use crate::quirks::{Board, DevQuirks, McqOpr, Quirks, board_for, dev_quirks};
use crate::regs::{
    self, Cap, Hce, Hcs, Intr, McqCap, REG_CONTROLLER_CAPABILITIES, REG_CONTROLLER_ENABLE,
    REG_CONTROLLER_STATUS, REG_INTERRUPT_ENABLE, REG_INTERRUPT_STATUS, REG_MCQCAP, REG_UFS_MCQ_CFG,
    REG_UFS_MEM_CFG, REG_UFS_VERSION, REG_UIC_COMMAND, REG_UIC_COMMAND_ARG_1,
    REG_UIC_COMMAND_ARG_2, REG_UIC_COMMAND_ARG_3, REG_UIC_ERROR_CODE_PHY_ADAPTER_LAYER,
    REG_UTP_TASK_REQ_LIST_BASE_H, REG_UTP_TASK_REQ_LIST_BASE_L, REG_UTP_TASK_REQ_LIST_RUN_STOP,
    REG_UTP_TRANSFER_REQ_INT_AGG_CONTROL, REG_UTP_TRANSFER_REQ_LIST_BASE_H,
    REG_UTP_TRANSFER_REQ_LIST_BASE_L, REG_UTP_TRANSFER_REQ_LIST_RUN_STOP, mcq_cfg, upmcrs,
};
use crate::tmf::TaskList;
use crate::wire::desc::{
    self, DeviceDesc, GeometryDesc, QUERY_DESC_MAX_SIZE, UnitDesc, desc_idn, flag_idn,
    query_function, query_opcode, query_result,
};
use crate::wire::uic::{self, PaLayerAttr, UicCommand, attr, mib, mib_sel, pwr_mode};
use crate::wire::upiu::{self, Query, TaskRequest, tm_function, trans};
use crate::wire::utrd::{DataDirection, ocs};

/// `QUERY_REQ_RETRIES`.
pub const QUERY_REQ_RETRIES: u32 = 3;
/// `UFS_UIC_COMMAND_RETRIES`: peer DME accesses are retried this often.
pub const UFS_UIC_COMMAND_RETRIES: u32 = 3;
/// `DME_LINKSTARTUP_RETRIES`.
pub const DME_LINKSTARTUP_RETRIES: u32 = 3;
/// `MAX_HOST_RESET_RETRIES`.
pub const MAX_HOST_RESET_RETRIES: u32 = 5;
/// `MAX_ERR_HANDLER_RETRIES`.
pub const MAX_ERR_HANDLER_RETRIES: u32 = 5;
/// `NOP_OUT_RETRIES`.
pub const NOP_OUT_RETRIES: u32 = 10;
/// `ufshcd_hba_execute_hce()`'s attempts.
pub const HCE_RETRIES: u32 = 3;
/// `ufshcd_try_to_abort_task()`'s QUERY TASK polls.
pub const ABORT_QUERY_POLLS: u32 = 100;

/// Every bounded wait and fixed delay of the control path, with Linux's
/// values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `HCE` to read back 1 (`ufshcd_hba_execute_hce()`: 50 ms).
    pub hce: Duration,
    /// Poll interval for `HCE` (1000 µs).
    pub hce_poll: Duration,
    /// Delay between writing `HCE` and the first read-back
    /// (`hba->vps->hba_enable_delay_us`, 1000 µs: "without this delay the
    /// value HCE = 1, set in the previous instruction might be read back").
    pub hce_delay: Duration,
    /// `HCE` to read back 0 (`ufshcd_hba_stop()`: 1 ms).
    pub hba_stop: Duration,
    /// Poll interval for that (10 µs).
    pub hba_stop_poll: Duration,
    /// A UIC command's completion, and `UCRDY` before it (`uic_cmd_timeout`,
    /// `UIC_CMD_TIMEOUT_DEFAULT` 500 ms).
    pub uic_cmd: Duration,
    /// Poll interval for `UCRDY` (`ufshcd_ready_for_uic_cmd()`: 500 µs).
    pub uic_ready_poll: Duration,
    /// Poll interval for `IS.UCCS`/`UPMS`. Not from Linux, which takes the
    /// interrupt; a caller with interrupts wakes the sleeping future early.
    pub uic_poll: Duration,
    /// Minimum gap between DME commands with `DELAY_BEFORE_DME_CMDS`
    /// (`MIN_DELAY_BEFORE_DME_CMDS_US`, 1000 µs).
    pub dme_gap: Duration,
    /// NOP OUT completion (`NOP_OUT_TIMEOUT` 50 ms; 200 ms on Intel LKF/ADL).
    pub nop_out: Duration,
    /// A query request's completion (`dev_cmd_timeout`,
    /// `QUERY_REQ_TIMEOUT_DEFAULT` 1500 ms).
    pub query: Duration,
    /// Poll interval for device management completions (ours).
    pub dev_cmd_poll: Duration,
    /// `fDeviceInit` to clear (`FDEVICEINIT_COMPL_TIMEOUT`, 1500 ms).
    pub fdeviceinit: Duration,
    /// Between `fDeviceInit` reads (`usleep_range(500, 1000)`).
    pub fdeviceinit_poll: Duration,
    /// A task management request (`TM_CMD_TIMEOUT`, 100 ms).
    pub tm_cmd: Duration,
    /// Poll interval for that (ours).
    pub tm_poll: Duration,
    /// A doorbell bit to drop after `UTRLCLR`/`UTMRLCLR` (1 s).
    pub clear_cmd: Duration,
    /// Poll interval for that (1000 µs).
    pub clear_cmd_poll: Duration,
    /// MCQ SQ run-time state changes (`MCQ_POLL_US`, 500 ms).
    pub mcq: Duration,
    /// Poll interval for that (20 µs).
    pub mcq_poll: Duration,
    /// How long `ufshcd_quirk_dl_nac_errors()` waits for further errors
    /// (50 ms).
    pub dl_nac_wait: Duration,
    /// Between QUERY TASK polls in `ufshcd_try_to_abort_task()`
    /// (`usleep_range(100, 200)`).
    pub abort_poll: Duration,
    /// The I/O deadline the caller should give a SCSI command before
    /// running the error handler (SCSI disk default, 30 s). The data path
    /// never waits.
    pub io: Duration,
}

impl Timeouts {
    /// Linux's values.
    pub const LINUX: Self = Self {
        hce: Duration::from_millis(50),
        hce_poll: Duration::from_micros(1000),
        hce_delay: Duration::from_micros(1000),
        hba_stop: Duration::from_millis(1),
        hba_stop_poll: Duration::from_micros(10),
        uic_cmd: Duration::from_millis(500),
        uic_ready_poll: Duration::from_micros(500),
        uic_poll: Duration::from_micros(10),
        dme_gap: Duration::from_micros(1000),
        nop_out: Duration::from_millis(50),
        query: Duration::from_millis(1500),
        dev_cmd_poll: Duration::from_micros(20),
        fdeviceinit: Duration::from_millis(1500),
        fdeviceinit_poll: Duration::from_micros(500),
        tm_cmd: Duration::from_millis(100),
        tm_poll: Duration::from_micros(20),
        clear_cmd: Duration::from_secs(1),
        clear_cmd_poll: Duration::from_micros(1000),
        mcq: Duration::from_millis(500),
        mcq_poll: Duration::from_micros(20),
        dl_nac_wait: Duration::from_millis(50),
        abort_poll: Duration::from_micros(100),
        io: Duration::from_secs(30),
    };
}

impl Default for Timeouts {
    fn default() -> Self {
        Self::LINUX
    }
}

/// Caller-supplied configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Controller quirks (`hba->quirks`).
    pub quirks: Quirks,
    /// Variant behaviour (`ufshcd_pci_tbl[]` driver data).
    pub board: Board,
    /// The wait bounds (tests shorten them).
    pub timeouts: Timeouts,
    /// Use MCQ if the controller and board support it (`use_mcq_mode`
    /// module parameter, default on).
    pub use_mcq: bool,
    /// After device initialisation, switch to the fastest gear both sides
    /// report (`ufshcd_post_device_init()`); Linux always does.
    pub gear_up: bool,
    /// `hba->lanes_per_direction`: 0 skips `ufshcd_validate_link_params()`
    /// (PCI glue leaves it unset).
    pub lanes_per_direction: u8,
}

impl Config {
    /// Linux's defaults for `board`.
    #[must_use]
    pub const fn for_board(board: Board) -> Self {
        let mut timeouts = Timeouts::LINUX;
        timeouts.nop_out = board.nop_out_timeout;
        Self {
            quirks: board.quirks,
            board,
            timeouts,
            use_mcq: true,
            gear_up: true,
            lanes_per_direction: 0,
        }
    }
    /// Linux's defaults for a PCI function, or `None` if `ufshcd-pci`
    /// would not bind it ([`board_for`]).
    #[must_use]
    pub fn for_pci(id: PciId) -> Option<Self> {
        board_for(id).map(Self::for_board)
    }
    /// [`for_pci`](Self::for_pci) with the id read from configuration
    /// space.
    pub fn for_pci_config<C: PciConfig + ?Sized>(cfg: &C) -> Option<Self> {
        Self::for_pci(PciId::read_from(cfg))
    }
}

/// The host's lifecycle state (`enum ufshcd_state`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum State {
    /// Link not operational; SCSI commands wait.
    Reset,
    /// Operational.
    Operational,
    /// Error handler scheduled for a non-fatal error; commands may still
    /// be issued.
    EhScheduledNonFatal,
    /// Error handler scheduled for a fatal error; new commands fail.
    EhScheduledFatal,
    /// Recovery failed; every command fails.
    Error,
}

/// The UniPro link state (`enum uic_link_state`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum LinkState {
    /// Off (after a controller enable, before link startup).
    Off,
    /// Active.
    Active,
    /// In hibernate.
    Hibern8,
    /// Broken: only a reset brings it back.
    Broken,
}

/// What [`Controller::read_device_info`] learned (`struct ufs_dev_info`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DeviceInfo {
    /// The device descriptor.
    pub device: DeviceDesc,
    /// The geometry descriptor.
    pub geometry: GeometryDesc,
    /// The product name (string descriptor `iProductName`), ASCII.
    pub model: [u8; 32],
    /// Bytes of `model` used.
    pub model_len: usize,
    /// `ufs_fixups[]` for this device.
    pub quirks: DevQuirks,
    /// `fPowerOnWPEn`.
    pub power_on_wp: bool,
}

impl DeviceInfo {
    /// The product name as text.
    #[must_use]
    pub fn model(&self) -> &str {
        core::str::from_utf8(&self.model[..self.model_len]).unwrap_or("?")
    }
}

/// Where requests go, as the controller's start-up and recovery see it:
/// the legacy [`TransferList`](crate::list::TransferList) or a set of MCQ
/// queues ([`McqQueues`]).
pub trait Transport<H: Hal>: Queue<H> {
    /// `UTRLBA` to program, if this is the legacy list.
    fn utrl_addr(&self) -> Option<BusAddr>;
    /// Is this MCQ? Then the queues are programmed and MCQ mode selected
    /// after the lists are started.
    fn is_mcq(&self) -> bool;
    /// Total tags across queues (MCQ `MAC` programming).
    fn total_depth(&self) -> u32;
    /// The lists were started: legacy marks itself running, MCQ programs
    /// every queue.
    fn on_operational(&mut self);
    /// The controller was stopped: forget everything outstanding and stop
    /// issuing. Returns what was outstanding.
    fn on_stop(&mut self) -> TagSet;
}

impl<H: Hal> Transport<H> for crate::list::TransferList<H> {
    fn utrl_addr(&self) -> Option<BusAddr> {
        Some(crate::list::TransferList::utrl_addr(self))
    }
    fn is_mcq(&self) -> bool {
        false
    }
    fn total_depth(&self) -> u32 {
        u32::from(self.config().nutrs)
    }
    fn on_operational(&mut self) {
        self.set_running(true);
    }
    fn on_stop(&mut self) -> TagSet {
        self.set_running(false);
        self.abort_all()
    }
}

/// A set of MCQ hardware queues as one [`Transport`]: start-up and
/// recovery program all of them; device management uses `queues[0]`.
pub struct McqQueues<'a, H: Hal> {
    /// The queues; index 0 carries device management.
    pub queues: &'a mut [HwQueue<H>],
}

impl<H: Hal> Queue<H> for McqQueues<'_, H> {
    fn tags(&self) -> core::ops::Range<u16> {
        self.queues[0].tags()
    }
    fn reserve(&mut self) -> Option<Tag> {
        self.queues[0].reserve()
    }
    fn reserve_devman(&mut self) -> Option<Tag> {
        self.queues[0].reserve_devman()
    }
    fn release(&mut self, tag: Tag) {
        self.queues[0].release(tag);
    }
    fn issue_upiu(
        &mut self,
        hal: &H,
        tag: Tag,
        upiu: &upiu::RequestUpiu,
        data: &[u8],
        dir: DataDirection,
        segments: &[pure_hw::Segment],
    ) -> Result<(), crate::error::IssueError> {
        self.queues[0].issue_upiu(hal, tag, upiu, data, dir, segments)
    }
    fn take(&mut self, hal: &H, tag: Tag) -> Option<Completion> {
        self.queues[0].take(hal, tag)
    }
    fn read_response(&self, tag: Tag, off: usize, dst: &mut [u8]) {
        self.queues[0].read_response(tag, off, dst);
    }
    fn lun(&self, tag: Tag) -> u8 {
        self.queues[0].lun(tag)
    }
    fn outstanding(&self) -> TagSet {
        self.queues[0].outstanding()
    }
    async fn clear(&mut self, hal: &H, timeouts: &Timeouts, tag: Tag) -> Result<(), Error> {
        self.queues[0].clear(hal, timeouts, tag).await
    }
    fn abort_all(&mut self) -> TagSet {
        let mut first = TagSet::default();
        for (i, q) in self.queues.iter_mut().enumerate() {
            let s = q.abort_all();
            if i == 0 {
                first = s;
            }
        }
        first
    }
}

impl<H: Hal> Transport<H> for McqQueues<'_, H> {
    fn utrl_addr(&self) -> Option<BusAddr> {
        None
    }
    fn is_mcq(&self) -> bool {
        true
    }
    fn total_depth(&self) -> u32 {
        self.queues
            .iter()
            .map(|q| u32::from(q.config().depth))
            .sum()
    }
    fn on_operational(&mut self) {
        for q in self.queues.iter_mut() {
            q.make_operational();
        }
    }
    fn on_stop(&mut self) -> TagSet {
        for q in self.queues.iter_mut() {
            q.set_stopped();
        }
        self.abort_all()
    }
}

/// The host controller: its register block, capabilities, lifecycle state
/// and error state. See the [crate docs](crate) for the ownership contract.
pub struct Controller<M: Mmio> {
    mmio: M,
    cfg: Config,
    cap: Cap,
    mcq_cap: McqCap,
    version: u32,
    nutrs: u8,
    nutmrs: u8,
    pub(crate) state: State,
    pub(crate) link: LinkState,
    pub(crate) errors: ErrorState,
    /// The device is assumed active at probe (`ufshcd_init()` sets it before
    /// the first link startup); a reset without a device reset clears it so
    /// link startup runs twice.
    device_active: bool,
    pwr_info: PaLayerAttr,
    max_pwr_info: Option<PaLayerAttr>,
    dev_quirks: DevQuirks,
    last_dme: Option<pure_hw::Instant>,
    /// Base offsets of queue 0's MCQ operation/runtime blocks.
    mcq_opr: Option<(McqRegs, u32)>,
}

impl<M: Mmio> Controller<M> {
    /// Attach: read `CAP`, `MCQCAP`, `VER` and `HCS`; write nothing
    /// (`ufshcd_hba_capabilities()`, `ufshcd_get_ufs_version()`).
    pub fn new(mmio: M, cfg: Config) -> Result<Self, Error> {
        let cap: Cap = mmio.read(REG_CONTROLLER_CAPABILITIES);
        let hcs: Hcs = mmio.read(REG_CONTROLLER_STATUS);
        if cap.is_all_ones() || hcs.is_all_ones() {
            return Err(Error::ControllerGone);
        }
        let version = regs::normalize_version(mmio.read(REG_UFS_VERSION));
        let mcq_cap: McqCap = mmio.read(REG_MCQCAP);
        let mut c = Self {
            mmio,
            cfg,
            cap,
            mcq_cap,
            version,
            nutrs: cap.nutrs_sdb() as u8,
            nutmrs: cap.nutmrs() as u8,
            state: State::Reset,
            link: LinkState::Off,
            errors: ErrorState::default(),
            device_active: true,
            pwr_info: PaLayerAttr::AFTER_LINK_STARTUP,
            max_pwr_info: None,
            dev_quirks: DevQuirks::NONE,
            last_dme: None,
            mcq_opr: None,
        };
        if c.use_mcq() {
            c.mcq_opr = c.read_mcq_opr();
        }
        Ok(c)
    }

    // ---------------------------------------------------------------------
    // Accessors
    // ---------------------------------------------------------------------

    /// `CAP`.
    #[must_use]
    pub const fn cap(&self) -> Cap {
        self.cap
    }
    /// `MCQCAP`.
    #[must_use]
    pub const fn mcq_cap(&self) -> McqCap {
        self.mcq_cap
    }
    /// The version as Linux compares it ([`regs::ufshci_version`]).
    #[must_use]
    pub const fn version(&self) -> u32 {
        self.version
    }
    /// Legacy transfer request slots (`hba->nutrs`).
    #[must_use]
    pub const fn nutrs(&self) -> u8 {
        self.nutrs
    }
    /// Task management slots (`hba->nutmrs`).
    #[must_use]
    pub const fn nutmrs(&self) -> u8 {
        self.nutmrs
    }
    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The quirks.
    #[must_use]
    pub const fn quirks(&self) -> Quirks {
        self.cfg.quirks
    }
    /// The wait bounds.
    #[must_use]
    pub const fn timeouts(&self) -> &Timeouts {
        &self.cfg.timeouts
    }
    /// The register region.
    pub fn mmio(&self) -> &M {
        &self.mmio
    }
    /// Lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Link state.
    #[must_use]
    pub const fn link(&self) -> LinkState {
        self.link
    }
    /// The current power configuration (`hba->pwr_info`).
    #[must_use]
    pub const fn pwr_info(&self) -> &PaLayerAttr {
        &self.pwr_info
    }
    /// The best power configuration found (`hba->max_pwr_info`).
    #[must_use]
    pub const fn max_pwr_info(&self) -> Option<PaLayerAttr> {
        self.max_pwr_info
    }
    /// The error state.
    #[must_use]
    pub const fn errors(&self) -> &ErrorState {
        &self.errors
    }
    /// Device quirks found by [`read_device_info`](Self::read_device_info).
    #[must_use]
    pub const fn dev_quirks(&self) -> DevQuirks {
        self.dev_quirks
    }
    /// Mark whether the device is in the active power mode (a caller that
    /// powered it down sets false so the next link startup runs twice).
    pub fn set_device_active(&mut self, active: bool) {
        self.device_active = active;
    }

    /// Is MCQ supported by the controller (`hba->mcq_sup`)?
    #[must_use]
    pub const fn mcq_supported(&self) -> bool {
        self.cap.is_set(Cap::MCQS)
    }
    /// Is legacy single-doorbell mode available (`hba->lsdb_sup`)?
    #[must_use]
    pub const fn lsdb_supported(&self) -> bool {
        self.cfg.quirks.contains(Quirks::BROKEN_LSDBS_CAP) || self.cap.lsdb_supported()
    }
    /// Will this driver run MCQ (`is_mcq_supported()` with a board layout
    /// for the operation/runtime registers)?
    #[must_use]
    pub const fn use_mcq(&self) -> bool {
        self.mcq_supported() && self.cfg.use_mcq && !matches!(self.cfg.board.mcq, McqOpr::None)
    }
    /// The MCQ maximum active commands (`ufshcd_get_hba_mac()`, or the
    /// board's override).
    #[must_use]
    pub const fn mac(&self) -> u32 {
        match self.cfg.board.mac {
            Some(m) => m,
            None => self.cap.mac(),
        }
    }

    /// The legacy list configuration for `prdt_entries` PRDT entries per
    /// command (Linux uses 128, `SG_ALL`). Errors with
    /// `Unsupported::LegacyDoorbell` if the controller removed legacy mode.
    pub fn list_config(&self, prdt_entries: u16) -> Result<ListConfig, Error> {
        if !self.lsdb_supported() {
            return Err(Unsupported::LegacyDoorbell.into());
        }
        Ok(ListConfig {
            nutrs: self.nutrs,
            prdt_entries,
            s64: self.cap.is_set(Cap::S64AS),
            quirks: self.cfg.quirks,
            interrupt: true,
        })
    }

    fn read_mcq_opr(&self) -> Option<(McqRegs, u32)> {
        let cfg0 = self.mcq_cap.queue_cfg_addr();
        match self.cfg.board.mcq {
            McqOpr::None => None,
            McqOpr::FromConfig { stride } => {
                let rd = |r: pure_hw::Reg<u32>| self.mmio.read32(cfg0 + r.offset) as usize;
                Some((
                    McqRegs {
                        cfg: cfg0,
                        sqd: rd(mcq_cfg::REG_SQDAO),
                        sqis: rd(mcq_cfg::REG_SQISAO),
                        cqd: rd(mcq_cfg::REG_CQDAO),
                        cqis: rd(mcq_cfg::REG_CQISAO),
                    },
                    stride,
                ))
            }
            McqOpr::Fixed {
                sqd,
                sqis,
                cqd,
                cqis,
                stride,
            } => Some((
                McqRegs {
                    cfg: cfg0,
                    sqd: sqd as usize,
                    sqis: sqis as usize,
                    cqd: cqd as usize,
                    cqis: cqis as usize,
                },
                stride,
            )),
        }
    }

    /// The configuration of hardware queue `id` owning tags
    /// `base..base + depth` (`ufshcd_mcq_init()`, `mcq_opr_base()`,
    /// `ufshcd_mcq_cfg_offset()`).
    pub fn mcq_queue_config(
        &self,
        id: u8,
        base: u8,
        depth: u8,
        prdt_entries: u16,
    ) -> Result<McqConfig, Error> {
        let Some((r0, stride)) = self.mcq_opr.filter(|_| self.use_mcq()) else {
            return Err(Unsupported::Mcq.into());
        };
        if u32::from(id) >= self.mcq_cap.max_queues() {
            return Err(Invalid::Queue(id).into());
        }
        if u32::from(depth) > self.mac() {
            return Err(Invalid::Depth {
                depth: u32::from(depth),
                max: self.mac(),
            }
            .into());
        }
        let s = stride as usize * usize::from(id);
        Ok(McqConfig {
            id,
            base,
            depth,
            prdt_entries,
            s64: self.cap.is_set(Cap::S64AS),
            quirks: self.cfg.quirks,
            tag_in_cqe: self.version >= regs::ufshci_version(4, 1),
            cq_interrupt: true,
            interrupt: true,
            regs: McqRegs {
                cfg: r0.cfg + regs::MCQ_QCFG_SIZE * usize::from(id),
                sqd: r0.sqd + s,
                sqis: r0.sqis + s,
                cqd: r0.cqd + s,
                cqis: r0.cqis + s,
            },
        })
    }

    // ---------------------------------------------------------------------
    // Interrupts (sync)
    // ---------------------------------------------------------------------

    /// `IS`.
    #[inline]
    #[must_use]
    pub fn irq_status(&self) -> Intr {
        self.mmio.read(REG_INTERRUPT_STATUS)
    }
    /// Clear `IS` bits (RW1C).
    #[inline]
    pub fn ack(&self, is: Intr) {
        self.mmio.write(REG_INTERRUPT_STATUS, is);
    }
    /// `ufshcd_enable_intr()`: set bits in `IE`.
    pub fn enable_intr(&self, mask: u32) {
        let ie: Intr = self.mmio.read(REG_INTERRUPT_ENABLE);
        self.mmio.write(REG_INTERRUPT_ENABLE, Intr(ie.0 | mask));
    }
    /// `ufshcd_disable_intr()`: clear bits in `IE`.
    pub fn disable_intr(&self, mask: u32) {
        let ie: Intr = self.mmio.read(REG_INTERRUPT_ENABLE);
        self.mmio.write(REG_INTERRUPT_ENABLE, Intr(ie.0 & !mask));
    }

    /// `ufshcd_check_errors()` for an `IS` value the caller's interrupt
    /// handler read: record the error bits (reading the UIC error code
    /// registers for `UE`) and say whether the error handler must run.
    /// Moves the state to `EhScheduled*` when it must.
    pub fn check_errors(&mut self, is: Intr) -> bool {
        let uic = if is.0 & regs::UIC_ERROR != 0 {
            Some(crate::eh::UicErrors::read(&self.mmio))
        } else {
            None
        };
        let nac = self
            .dev_quirks
            .contains(DevQuirks::RECOVERY_FROM_DL_NAC_ERRORS);
        let queue = self.errors.record(is.0, uic.as_ref(), nac, false);
        if queue {
            self.schedule_eh();
        }
        queue
    }

    /// `ufshcd_schedule_eh_work()`: pick the scheduled state.
    pub(crate) fn schedule_eh(&mut self) {
        if self.state != State::Error {
            self.state = if self.errors.needs_reset_now() {
                State::EhScheduledFatal
            } else {
                State::EhScheduledNonFatal
            };
        }
    }

    /// Ask for a full reset on the next error handler run
    /// (`ufshcd_force_error_recovery()`).
    pub fn force_reset(&mut self) {
        self.errors.force_reset = true;
        self.schedule_eh();
    }

    // ---------------------------------------------------------------------
    // Enable / stop
    // ---------------------------------------------------------------------

    /// Is `HCE` set (`ufshcd_is_hba_active()`)?
    #[must_use]
    pub fn is_active(&self) -> bool {
        let h: Hce = self.mmio.read(REG_CONTROLLER_ENABLE);
        h.is_set(Hce::HCE)
    }

    /// `ufshcd_hba_stop()`: clear `HCE` and wait (1 ms) for it to read 0.
    /// Linux only logs a failure; it is returned here.
    pub async fn stop<H: Hal>(&mut self, hal: &H) -> Result<(), Error> {
        self.mmio.write(REG_CONTROLLER_ENABLE, Hce(0));
        self.link = LinkState::Off;
        let t = self.cfg.timeouts;
        match wait_bit(
            hal,
            &self.mmio,
            REG_CONTROLLER_ENABLE,
            Hce::HCE,
            false,
            t.hba_stop,
            t.hba_stop_poll,
        )
        .await
        {
            Ok(_) => Ok(()),
            Err(e) => {
                log!(hal, Error, "ufs: controller disable failed");
                Err(wait_err(e, Wait::HceDisable))
            }
        }
    }

    /// `ufshcd_hba_enable()`: bring the controller out of reset. With
    /// `BROKEN_HCE`: enable the UIC interrupts, `DME_RESET`, `DME_ENABLE`.
    /// Otherwise `ufshcd_hba_execute_hce()`: up to three times, stop if
    /// active, write `HCE`, wait `hce_delay`, wait for `HCE` to read 1;
    /// then enable the UIC interrupts.
    pub async fn enable<H: Hal>(&mut self, hal: &H) -> Result<(), Error> {
        self.link = LinkState::Off;
        if self.cfg.quirks.contains(Quirks::BROKEN_HCE) {
            self.enable_intr(regs::UFSHCD_UIC_MASK);
            self.uic_command(hal, UicCommand::RESET).await?;
            self.uic_command(hal, UicCommand::ENABLE).await?;
            return Ok(());
        }
        let t = self.cfg.timeouts;
        let mut ok = false;
        for _ in 0..HCE_RETRIES {
            if self.is_active() {
                let _ = self.stop(hal).await;
            }
            self.mmio
                .write(REG_CONTROLLER_ENABLE, Hce(0).with(Hce::HCE, 1));
            hal.sleep(t.hce_delay).await;
            match wait_bit(
                hal,
                &self.mmio,
                REG_CONTROLLER_ENABLE,
                Hce::HCE,
                true,
                t.hce,
                t.hce_poll,
            )
            .await
            {
                Ok(_) => {
                    ok = true;
                    break;
                }
                Err(WaitError::Gone) => return Err(Error::ControllerGone),
                Err(WaitError::Timeout(_)) => {
                    log!(hal, Error, "ufs: Enabling the controller failed");
                }
            }
        }
        if !ok {
            return Err(Error::EnableFailed);
        }
        self.enable_intr(regs::UFSHCD_UIC_MASK);
        Ok(())
    }

    // ---------------------------------------------------------------------
    // UIC commands
    // ---------------------------------------------------------------------

    /// `ufshcd_add_delay_before_dme_cmd()` (only with
    /// `DELAY_BEFORE_DME_CMDS`).
    async fn dme_gap<H: Hal>(&mut self, hal: &H) {
        if !self.cfg.quirks.contains(Quirks::DELAY_BEFORE_DME_CMDS) {
            return;
        }
        let gap = self.cfg.timeouts.dme_gap;
        let wait = match self.last_dme {
            None => gap,
            Some(t) => gap.saturating_sub(hal.now().since(t)),
        };
        if !wait.is_zero() {
            hal.sleep(wait).await;
        }
        self.last_dme = Some(hal.now());
    }

    /// Wait for `UCRDY`, clear stale `UCCS` (and, for power control, the
    /// power-mode status bits), write the arguments and the opcode
    /// (`__ufshcd_send_uic_cmd()`, `ufshcd_dispatch_uic_cmd()`).
    async fn dispatch_uic<H: Hal>(&mut self, hal: &H, cmd: &UicCommand) -> Result<(), Error> {
        let t = self.cfg.timeouts;
        match wait_bit(
            hal,
            &self.mmio,
            REG_CONTROLLER_STATUS,
            Hcs::UCRDY,
            true,
            t.uic_cmd,
            t.uic_ready_poll,
        )
        .await
        {
            Ok(_) => {}
            Err(e) => {
                log!(
                    hal,
                    Error,
                    "ufs: Controller not ready to accept UIC commands"
                );
                return Err(wait_err(e, Wait::UicReady));
            }
        }
        self.ack(Intr(regs::UIC_COMMAND_COMPL | regs::UFSHCD_UIC_PWR_MASK));
        self.mmio.write(REG_UIC_COMMAND_ARG_1, cmd.arg1);
        self.mmio.write(
            REG_UIC_COMMAND_ARG_2,
            cmd.arg2 & !uic::MASK_UIC_COMMAND_RESULT,
        );
        self.mmio.write(REG_UIC_COMMAND_ARG_3, cmd.arg3);
        self.mmio.write(REG_UIC_COMMAND, cmd.command_reg());
        Ok(())
    }

    /// Wait for any of `bits` in `IS`, recording error bits seen on the
    /// way.
    async fn wait_is<H: Hal>(&mut self, hal: &H, bits: u32, waiting: Wait) -> Result<Intr, Error> {
        let t = self.cfg.timeouts;
        let mmio = &self.mmio;
        let r = wait_for(hal, t.uic_cmd, t.uic_poll, || {
            let is: Intr = mmio.read(REG_INTERRUPT_STATUS);
            if is.is_all_ones() {
                return Some(Err(Error::ControllerGone));
            }
            (is.0 & bits != 0).then_some(Ok(is))
        })
        .await;
        match r {
            Ok(Ok(is)) => {
                self.ack(Intr(is.0 & bits));
                Ok(is)
            }
            Ok(Err(e)) => Err(e),
            Err(timeout) => Err(Error::Timeout {
                waiting_for: waiting,
                timeout,
            }),
        }
    }

    /// Send a UIC command and wait for `UCCS` (`ufshcd_send_uic_cmd()`).
    /// Returns `ARG3` (the attribute value of a DME get). A nonzero result
    /// code is [`Error::Uic`]. With `BROKEN_UIC_CMD` nothing is sent and 0
    /// is returned.
    pub async fn uic_command<H: Hal>(&mut self, hal: &H, cmd: UicCommand) -> Result<u32, Error> {
        if self.cfg.quirks.contains(Quirks::BROKEN_UIC_CMD) {
            return Ok(0);
        }
        self.dme_gap(hal).await;
        self.enable_intr(regs::UIC_COMMAND_COMPL);
        self.dispatch_uic(hal, &cmd).await?;
        if let Err(e) = self
            .wait_is(
                hal,
                regs::UIC_COMMAND_COMPL,
                Wait::UicCompletion { opcode: cmd.opcode },
            )
            .await
        {
            log!(
                hal,
                Error,
                "ufs: uic cmd {:#x} with arg3 {:#x} completion timeout",
                cmd.opcode,
                cmd.arg3
            );
            return Err(e);
        }
        let result = uic::result_code(self.mmio.read(REG_UIC_COMMAND_ARG_2));
        let value = self.mmio.read(REG_UIC_COMMAND_ARG_3);
        if result != uic::result::SUCCESS {
            return Err(Error::Uic {
                opcode: cmd.opcode,
                result,
            });
        }
        Ok(value)
    }

    /// `ufshcd_uic_pwr_ctrl()`: a UIC command whose effect is a link power
    /// change (hibernate enter/exit, `DME_SET(PA_PWRMODE)`): refuse on a
    /// broken link, dispatch, wait for `UPMS`/`UHES`/`UHXS`, then require
    /// `HCS.UPMCRS == PWR_LOCAL`. A failure marks the link broken and
    /// schedules the error handler, as Linux does outside power
    /// management.
    pub async fn uic_pwr_ctrl<H: Hal>(&mut self, hal: &H, cmd: UicCommand) -> Result<(), Error> {
        if self.link == LinkState::Broken {
            return Err(Error::LinkBroken);
        }
        self.dme_gap(hal).await;
        self.disable_intr(regs::UIC_COMMAND_COMPL);
        let r = async {
            self.dispatch_uic(hal, &cmd).await?;
            self.wait_is(
                hal,
                regs::UFSHCD_UIC_PWR_MASK,
                Wait::PowerModeChange { opcode: cmd.opcode },
            )
            .await?;
            let hcs: Hcs = self.mmio.read(REG_CONTROLLER_STATUS);
            let status = hcs.get(Hcs::UPMCRS);
            if status != upmcrs::PWR_LOCAL {
                log!(
                    hal,
                    Error,
                    "ufs: pwr ctrl cmd {:#x} with mode {:#x} failed, host upmcrs:{:#x}",
                    cmd.opcode,
                    cmd.arg3,
                    status
                );
                return Err(Error::PowerMode {
                    opcode: cmd.opcode,
                    upmcrs: status as u8,
                });
            }
            Ok(())
        }
        .await;
        // The UCCS that accompanies the power status is not wanted.
        self.ack(Intr(regs::UIC_COMMAND_COMPL));
        if r.is_err() {
            self.link = LinkState::Broken;
            self.errors.link_broken = true;
            self.schedule_eh();
        }
        r
    }

    /// `DME_GET` / `DME_PEER_GET` (`ufshcd_dme_get_attr()`): peer accesses
    /// are retried `UFS_UIC_COMMAND_RETRIES` times.
    pub async fn dme_get_attr<H: Hal>(
        &mut self,
        hal: &H,
        attr_sel: u32,
        peer: bool,
    ) -> Result<u32, Error> {
        let cmd = UicCommand::dme_get(attr_sel, peer);
        let mut tries = if peer { UFS_UIC_COMMAND_RETRIES } else { 1 };
        loop {
            match self.uic_command(hal, cmd).await {
                Ok(v) => return Ok(v),
                Err(e) => {
                    tries -= 1;
                    if tries == 0 {
                        log!(
                            hal,
                            Error,
                            "ufs: dme-{}get: attr-id {:#x} failed: {}",
                            if peer { "peer-" } else { "" },
                            uic::attr_id(attr_sel),
                            e
                        );
                        return Err(e);
                    }
                }
            }
        }
    }

    /// `DME_SET` / `DME_PEER_SET` (`ufshcd_dme_set_attr()`).
    pub async fn dme_set_attr<H: Hal>(
        &mut self,
        hal: &H,
        attr_sel: u32,
        attr_set: u8,
        value: u32,
        peer: bool,
    ) -> Result<(), Error> {
        let cmd = UicCommand::dme_set(attr_sel, attr_set, value, peer);
        let mut tries = if peer { UFS_UIC_COMMAND_RETRIES } else { 1 };
        loop {
            match self.uic_command(hal, cmd).await {
                Ok(_) => return Ok(()),
                Err(e) => {
                    tries -= 1;
                    if tries == 0 {
                        log!(
                            hal,
                            Error,
                            "ufs: dme-{}set: attr-id {:#x} val {:#x} failed: {}",
                            if peer { "peer-" } else { "" },
                            uic::attr_id(attr_sel),
                            value,
                            e
                        );
                        return Err(e);
                    }
                }
            }
        }
    }

    /// `ufshcd_dme_get()`.
    pub async fn dme_get<H: Hal>(&mut self, hal: &H, attr: u16) -> Result<u32, Error> {
        self.dme_get_attr(hal, mib(attr), false).await
    }
    /// `ufshcd_dme_peer_get()`.
    pub async fn dme_peer_get<H: Hal>(&mut self, hal: &H, attr: u16) -> Result<u32, Error> {
        self.dme_get_attr(hal, mib(attr), true).await
    }
    /// `ufshcd_dme_set()`.
    pub async fn dme_set<H: Hal>(&mut self, hal: &H, attr: u16, value: u32) -> Result<(), Error> {
        self.dme_set_attr(hal, mib(attr), 0, value, false).await
    }
    /// `ufshcd_dme_peer_set()`.
    pub async fn dme_peer_set<H: Hal>(
        &mut self,
        hal: &H,
        attr: u16,
        value: u32,
    ) -> Result<(), Error> {
        self.dme_set_attr(hal, mib(attr), 0, value, true).await
    }

    /// `ufshcd_uic_hibern8_enter()`.
    pub async fn hibern8_enter<H: Hal>(&mut self, hal: &H) -> Result<(), Error> {
        let r = self.uic_pwr_ctrl(hal, UicCommand::HIBER_ENTER).await;
        match r {
            Ok(()) => self.link = LinkState::Hibern8,
            Err(e) => log!(hal, Error, "ufs: hibern8 enter failed: {}", e),
        }
        r
    }

    /// `ufshcd_uic_hibern8_exit()`.
    pub async fn hibern8_exit<H: Hal>(&mut self, hal: &H) -> Result<(), Error> {
        let r = self.uic_pwr_ctrl(hal, UicCommand::HIBER_EXIT).await;
        match r {
            Ok(()) => self.link = LinkState::Active,
            Err(e) => log!(hal, Error, "ufs: hibern8 exit failed: {}", e),
        }
        r
    }

    /// `ufshcd_disable_tx_lcc()`: write 0 to `TX_LCC_ENABLE` of every
    /// connected TX lane, locally or on the peer.
    pub async fn disable_tx_lcc<H: Hal>(&mut self, hal: &H, peer: bool) -> Result<(), Error> {
        let lanes = self
            .dme_get_attr(hal, mib(attr::PA_CONNECTEDTXDATALANES), peer)
            .await
            .unwrap_or(0);
        for lane in 0..lanes {
            self.dme_set_attr(hal, mib_sel(attr::TX_LCC_ENABLE, lane as u16), 0, 0, peer)
                .await?;
        }
        Ok(())
    }

    /// `ufshcd_link_startup()`: `DME_LINK_STARTUP` with up to three
    /// retries (re-enabling the controller between attempts), twice if
    /// the device was not active, then `HCS.DP`, the LCC and lane checks,
    /// and the UECPA read that clears the LINERESET of link startup. The
    /// lists are started separately ([`make_operational`](Self::make_operational)).
    pub async fn link_startup<H: Hal>(&mut self, hal: &H) -> Result<(), Error> {
        let mut again =
            !self.cfg.quirks.contains(Quirks::PERFORM_LINK_STARTUP_ONCE) && !self.device_active;
        loop {
            let mut retries = DME_LINKSTARTUP_RETRIES;
            let mut ret;
            loop {
                if self.cfg.board.disable_host_lcc {
                    // ufs_intel_link_startup_notify(PRE_CHANGE)
                    if self
                        .dme_get(hal, attr::PA_LOCAL_TX_LCC_ENABLE)
                        .await
                        .unwrap_or(0)
                        != 0
                    {
                        let _ = self.disable_tx_lcc(hal, false).await;
                    }
                }
                ret = self
                    .uic_command(hal, UicCommand::LINK_STARTUP)
                    .await
                    .map(|_| ());
                if ret.is_ok() {
                    let hcs: Hcs = self.mmio.read(REG_CONTROLLER_STATUS);
                    if !hcs.is_set(Hcs::DP) {
                        log!(hal, Error, "ufs: link startup: Device not present");
                        return Err(Error::NoDevice);
                    }
                    break;
                }
                if matches!(ret, Err(Error::ControllerGone)) {
                    return ret;
                }
                if retries == 0 {
                    break;
                }
                retries -= 1;
                // "reset the local Uni-Pro and try again"
                if let Err(e) = self.enable(hal).await {
                    log!(hal, Error, "ufs: link startup failed {}", e);
                    return Err(e);
                }
            }
            if let Err(e) = ret {
                log!(hal, Error, "ufs: link startup failed {}", e);
                return Err(e);
            }
            if !again {
                break;
            }
            again = false;
        }
        self.pwr_info = PaLayerAttr::AFTER_LINK_STARTUP;
        if self.cfg.quirks.contains(Quirks::BROKEN_LCC) {
            self.disable_tx_lcc(hal, true).await?;
        }
        if self.cfg.lanes_per_direction != 0 {
            let want = u32::from(self.cfg.lanes_per_direction);
            let tx = self.dme_get(hal, attr::PA_CONNECTEDTXDATALANES).await?;
            let rx = self.dme_get(hal, attr::PA_CONNECTEDRXDATALANES).await?;
            if tx != want || rx != want {
                log!(
                    hal,
                    Error,
                    "ufs: lane mismatch: want {}, tx {}, rx {}",
                    want,
                    tx,
                    rx
                );
                return Err(Error::LinkBroken);
            }
        }
        // "Clear UECPA once due to LINERESET has happened during LINK_STARTUP"
        let _ = self.mmio.read(REG_UIC_ERROR_CODE_PHY_ADAPTER_LAYER);
        self.link = LinkState::Active;
        Ok(())
    }

    // ---------------------------------------------------------------------
    // Lists
    // ---------------------------------------------------------------------

    /// `ufshcd_make_hba_operational()`: enable the transfer, task and
    /// error interrupts, disable interrupt aggregation (PCI hosts do not
    /// set `UFSHCD_CAP_INTR_AGGR`), program `UTRLBA` (legacy) and
    /// `UTMRLBA`, require `UCRDY`/`UTRLRDY`/`UTMRLRDY`, set both run-stop
    /// registers. For MCQ then `ufshcd_config_mcq()` (queue programming,
    /// `MAC`) and `ufshcd_mcq_enable()`.
    pub fn make_operational<H: Hal, T: Transport<H>>(
        &mut self,
        hal: &H,
        t: &mut T,
        tasks: &mut TaskList<H>,
    ) -> Result<(), Error> {
        self.enable_intr(regs::UFSHCD_ENABLE_INTRS);
        self.mmio
            .write(REG_UTP_TRANSFER_REQ_INT_AGG_CONTROL, regs::Utriacr(0));
        if let Some(a) = t.utrl_addr() {
            self.mmio
                .write(REG_UTP_TRANSFER_REQ_LIST_BASE_L, a.0 as u32);
            self.mmio
                .write(REG_UTP_TRANSFER_REQ_LIST_BASE_H, (a.0 >> 32) as u32);
        }
        let tm = tasks.utmrl_addr();
        self.mmio.write(REG_UTP_TASK_REQ_LIST_BASE_L, tm.0 as u32);
        self.mmio
            .write(REG_UTP_TASK_REQ_LIST_BASE_H, (tm.0 >> 32) as u32);
        let hcs: Hcs = self.mmio.read(REG_CONTROLLER_STATUS);
        if hcs.is_all_ones() {
            return Err(Error::ControllerGone);
        }
        if !hcs.lists_ready() {
            log!(
                hal,
                Error,
                "ufs: Host controller not ready to process requests"
            );
            return Err(Error::NotReady { hcs: hcs.0 });
        }
        self.mmio.write(
            REG_UTP_TASK_REQ_LIST_RUN_STOP,
            regs::UTP_TASK_REQ_LIST_RUN_STOP_BIT,
        );
        self.mmio.write(
            REG_UTP_TRANSFER_REQ_LIST_RUN_STOP,
            regs::UTP_TRANSFER_REQ_LIST_RUN_STOP_BIT,
        );
        tasks.set_running(true);
        if t.is_mcq() {
            let mut intrs = regs::UFSHCD_ENABLE_MCQ_INTRS;
            if self.cfg.quirks.contains(Quirks::MCQ_BROKEN_INTR) {
                intrs &= !regs::MCQ_CQ_EVENT_STATUS;
            }
            self.enable_intr(intrs);
            t.on_operational();
            // ufshcd_mcq_config_mac()
            let mac = t.total_depth().clamp(1, 512);
            let v = self.mmio.read(REG_UFS_MCQ_CFG);
            self.mmio.write(
                REG_UFS_MCQ_CFG,
                (v & !regs::MCQ_CFG_MAC_MASK) | (((mac - 1) << 8) & regs::MCQ_CFG_MAC_MASK),
            );
            // ufshcd_mcq_enable()
            let v = self.mmio.read(REG_UFS_MEM_CFG);
            self.mmio.write(REG_UFS_MEM_CFG, v | regs::MCQ_MODE_SELECT);
        } else {
            t.on_operational();
        }
        Ok(())
    }

    // ---------------------------------------------------------------------
    // Device management requests
    // ---------------------------------------------------------------------

    /// `ufshcd_exec_dev_cmd()`: on the device-management tag, issue
    /// `upiu` (built for that tag) with `data` after it, wait `timeout` for
    /// its completion, and require OCS success. On timeout the request is
    /// cleared from the controller. The completion's response UPIU stays in
    /// the tag's descriptor for the caller to read.
    async fn exec_dev_cmd<H: Hal, Q: Queue<H>>(
        &self,
        hal: &H,
        q: &mut Q,
        build: impl FnOnce(u8) -> upiu::RequestUpiu,
        data: &[u8],
        timeout: Duration,
    ) -> Result<Completion, Error> {
        let tag = q.reserve_devman().ok_or(Error::Busy)?;
        let u = build(tag.0);
        if let Err(e) = q.issue_upiu(hal, tag, &u, data, DataDirection::None, &[]) {
            q.release(tag);
            return Err(e.into());
        }
        let t = self.cfg.timeouts;
        match wait_for(hal, timeout, t.dev_cmd_poll, || q.take(hal, tag)).await {
            Ok(c) => {
                if c.ocs != ocs::SUCCESS {
                    return Err(Error::Ocs { ocs: c.ocs });
                }
                Ok(c)
            }
            Err(timeout) => {
                let _ = q.clear(hal, &t, tag).await;
                let _ = q.take(hal, tag);
                q.release(tag);
                Err(Error::Timeout {
                    waiting_for: Wait::DeviceCommand {
                        transaction_code: u[0],
                    },
                    timeout,
                })
            }
        }
    }

    /// `ufshcd_verify_dev_init()`: NOP OUT until a NOP IN comes back, up
    /// to `NOP_OUT_RETRIES` times; a timeout ends the retries.
    pub async fn verify_dev_init<H: Hal, Q: Queue<H>>(
        &self,
        hal: &H,
        q: &mut Q,
    ) -> Result<(), Error> {
        let mut err = Ok(());
        for _ in 0..NOP_OUT_RETRIES {
            err = self.nop_out(hal, q).await;
            match err {
                Ok(()) | Err(Error::Timeout { .. }) => break,
                Err(_) => {}
            }
        }
        if let Err(e) = err {
            log!(hal, Error, "ufs: NOP OUT failed {}", e);
        }
        err
    }

    /// One NOP OUT / NOP IN exchange.
    pub async fn nop_out<H: Hal, Q: Queue<H>>(&self, hal: &H, q: &mut Q) -> Result<(), Error> {
        let c = self
            .exec_dev_cmd(hal, q, upiu::nop_out, &[], self.cfg.timeouts.nop_out)
            .await?;
        if c.header.transaction_code != trans::NOP_IN {
            return Err(Error::UnexpectedResponse {
                transaction_code: c.header.transaction_code,
            });
        }
        Ok(())
    }

    /// One query request (`ufshcd_exec_dev_cmd(DEV_CMD_TYPE_QUERY)` +
    /// `ufshcd_dev_cmd_completion()` + `ufshcd_copy_query_response()`).
    /// `data_out` follows the UPIU (WRITE DESCRIPTOR); for READ DESCRIPTOR
    /// the descriptor is copied into `data_in` (at most `req.length`
    /// bytes, which must be no more than `data_in.len()`). Returns the
    /// response's query fields.
    pub async fn query<H: Hal, Q: Queue<H>>(
        &self,
        hal: &H,
        q: &mut Q,
        req: Query,
        data_out: &[u8],
        data_in: Option<&mut [u8]>,
    ) -> Result<Query, Error> {
        let function = query_function::for_opcode(req.opcode);
        let c = self
            .exec_dev_cmd(
                hal,
                q,
                |tag| upiu::query_request(tag, function, &req),
                data_out,
                self.cfg.timeouts.query,
            )
            .await?;
        let tc = c.header.transaction_code;
        if tc != trans::QUERY_RSP {
            log!(hal, Error, "ufs: unexpected response {:#x}", tc);
            return Err(Error::UnexpectedResponse {
                transaction_code: tc,
            });
        }
        if c.header.response != query_result::SUCCESS {
            if c.header.response != query_result::INVALID_IDN {
                log!(
                    hal,
                    Error,
                    "ufs: unexpected response in Query RSP: {:#x}",
                    c.header.response
                );
            }
            return Err(Error::Query {
                opcode: req.opcode,
                idn: req.idn,
                response: c.header.response,
            });
        }
        let mut b = [0u8; upiu::GENERAL_UPIU_REQUEST_SIZE];
        q.read_response(c.tag, 0, &mut b);
        let rsp = Query::read(&b[..], 0);
        if req.opcode == query_opcode::READ_DESC
            && let Some(buf) = data_in
        {
            let resp_len = usize::from(c.header.data_segment_length);
            let buf_len = usize::from(req.length).min(buf.len());
            if resp_len > buf_len {
                log!(
                    hal,
                    Warn,
                    "ufs: rsp size {} is bigger than buffer size {}",
                    resp_len,
                    buf_len
                );
                return Err(Error::Invalid(Invalid::DescriptorLength(resp_len)));
            }
            q.read_response(c.tag, upiu::GENERAL_UPIU_REQUEST_SIZE, &mut buf[..resp_len]);
        }
        Ok(rsp)
    }

    /// `ufshcd_query_flag()`: read, set, clear or toggle a flag. Returns
    /// the flag value the device reports.
    pub async fn query_flag<H: Hal, Q: Queue<H>>(
        &self,
        hal: &H,
        q: &mut Q,
        opcode: u8,
        idn: u8,
        index: u8,
    ) -> Result<bool, Error> {
        let r = self
            .query(
                hal,
                q,
                Query {
                    opcode,
                    idn,
                    index,
                    ..Query::default()
                },
                &[],
                None,
            )
            .await?;
        Ok(desc::flag_value(r.value))
    }

    /// `ufshcd_query_flag_retry()`: up to `QUERY_REQ_RETRIES` attempts,
    /// stopping on `INVALID_IDN`.
    pub async fn query_flag_retry<H: Hal, Q: Queue<H>>(
        &self,
        hal: &H,
        q: &mut Q,
        opcode: u8,
        idn: u8,
        index: u8,
    ) -> Result<bool, Error> {
        let mut r = Err(Error::Busy);
        for _ in 0..QUERY_REQ_RETRIES {
            r = self.query_flag(hal, q, opcode, idn, index).await;
            match &r {
                Ok(_) => break,
                Err(e) if e.is_query_unsupported() => return r,
                Err(_) => {}
            }
        }
        if let Err(e) = &r {
            log!(
                hal,
                Error,
                "ufs: query flag, opcode {}, idn {}, failed: {}",
                opcode,
                idn,
                e
            );
        }
        r
    }

    /// `ufshcd_query_attr()`: read or write an attribute; returns the value
    /// the device reports.
    pub async fn query_attr<H: Hal, Q: Queue<H>>(
        &self,
        hal: &H,
        q: &mut Q,
        opcode: u8,
        attr: Idn,
        value: u32,
    ) -> Result<u32, Error> {
        let r = self
            .query(
                hal,
                q,
                Query {
                    opcode,
                    idn: attr.idn,
                    index: attr.index,
                    selector: attr.selector,
                    length: 0,
                    value: if opcode == query_opcode::WRITE_ATTR {
                        value
                    } else {
                        0
                    },
                },
                &[],
                None,
            )
            .await?;
        Ok(r.value)
    }

    /// `ufshcd_query_attr_retry()`.
    pub async fn query_attr_retry<H: Hal, Q: Queue<H>>(
        &self,
        hal: &H,
        q: &mut Q,
        opcode: u8,
        attr: Idn,
        value: u32,
    ) -> Result<u32, Error> {
        let mut r = Err(Error::Busy);
        for _ in 0..QUERY_REQ_RETRIES {
            r = self.query_attr(hal, q, opcode, attr, value).await;
            match &r {
                Ok(_) => break,
                Err(e) if e.is_query_unsupported() => return r,
                Err(_) => {}
            }
        }
        r
    }

    /// `ufshcd_query_descriptor_retry(READ_DESC)`: read descriptor `idn`
    /// (`index`, `selector`) into `buf` (2..=255 bytes; the length asked
    /// for is `buf.len()`). Retries timeouts and OCS errors up to
    /// `QUERY_REQ_RETRIES` times. Returns the length field of the
    /// response.
    pub async fn read_descriptor<H: Hal, Q: Queue<H>>(
        &self,
        hal: &H,
        q: &mut Q,
        idn: u8,
        index: u8,
        selector: u8,
        buf: &mut [u8],
    ) -> Result<usize, Error> {
        if buf.len() < desc::QUERY_DESC_MIN_SIZE || buf.len() > QUERY_DESC_MAX_SIZE {
            return Err(Invalid::DescriptorLength(buf.len()).into());
        }
        let req = Query {
            opcode: query_opcode::READ_DESC,
            idn,
            index,
            selector,
            length: buf.len() as u16,
            value: 0,
        };
        let mut r = Err(Error::Busy);
        for _ in 0..QUERY_REQ_RETRIES {
            r = self.query(hal, q, req, &[], Some(&mut *buf)).await;
            if !r.as_ref().is_err_and(retry_descriptor) {
                break;
            }
        }
        r.map(|rsp| usize::from(rsp.length))
    }

    /// `ufshcd_query_descriptor_retry(WRITE_DESC)`: write `data` as
    /// descriptor `idn`.
    pub async fn write_descriptor<H: Hal, Q: Queue<H>>(
        &self,
        hal: &H,
        q: &mut Q,
        idn: u8,
        index: u8,
        selector: u8,
        data: &[u8],
    ) -> Result<(), Error> {
        if data.len() < desc::QUERY_DESC_MIN_SIZE || data.len() > QUERY_DESC_MAX_SIZE {
            return Err(Invalid::DescriptorLength(data.len()).into());
        }
        let req = Query {
            opcode: query_opcode::WRITE_DESC,
            idn,
            index,
            selector,
            length: data.len() as u16,
            value: 0,
        };
        let mut r = Err(Error::Busy);
        for _ in 0..QUERY_REQ_RETRIES {
            r = self.query(hal, q, req, data, None).await.map(|_| ());
            if !r.as_ref().is_err_and(retry_descriptor) {
                break;
            }
        }
        r
    }

    /// The device descriptor (`ufshcd_read_desc_param(QUERY_DESC_IDN_DEVICE)`).
    pub async fn read_device_desc<H: Hal, Q: Queue<H>>(
        &self,
        hal: &H,
        q: &mut Q,
    ) -> Result<DeviceDesc, Error> {
        let mut b = [0u8; QUERY_DESC_MAX_SIZE];
        self.read_descriptor(hal, q, desc_idn::DEVICE, 0, 0, &mut b)
            .await?;
        Ok(DeviceDesc::parse(&b[..])?)
    }

    /// The geometry descriptor.
    pub async fn read_geometry_desc<H: Hal, Q: Queue<H>>(
        &self,
        hal: &H,
        q: &mut Q,
    ) -> Result<GeometryDesc, Error> {
        let mut b = [0u8; QUERY_DESC_MAX_SIZE];
        self.read_descriptor(hal, q, desc_idn::GEOMETRY, 0, 0, &mut b)
            .await?;
        Ok(GeometryDesc::parse(&b[..])?)
    }

    /// The unit descriptor of `lun`.
    pub async fn read_unit_desc<H: Hal, Q: Queue<H>>(
        &self,
        hal: &H,
        q: &mut Q,
        lun: u8,
    ) -> Result<UnitDesc, Error> {
        let mut b = [0u8; QUERY_DESC_MAX_SIZE];
        self.read_descriptor(hal, q, desc_idn::UNIT, lun, 0, &mut b)
            .await?;
        Ok(UnitDesc::parse(&b[..])?)
    }

    /// String descriptor `index` as ASCII into `dst`
    /// (`ufshcd_read_string_desc(SD_ASCII_STD)`). Returns the bytes
    /// written.
    pub async fn read_string<H: Hal, Q: Queue<H>>(
        &self,
        hal: &H,
        q: &mut Q,
        index: u8,
        dst: &mut [u8],
    ) -> Result<usize, Error> {
        let mut b = [0u8; QUERY_DESC_MAX_SIZE];
        self.read_descriptor(hal, q, desc_idn::STRING, index, 0, &mut b)
            .await?;
        Ok(desc::string_ascii(&b[..], dst)?)
    }

    /// `ufshcd_complete_dev_init()`: set `fDeviceInit`, then read it every
    /// `fdeviceinit_poll` until the device clears it, for at most
    /// `fdeviceinit`.
    pub async fn complete_dev_init<H: Hal, Q: Queue<H>>(
        &self,
        hal: &H,
        q: &mut Q,
    ) -> Result<(), Error> {
        let t = self.cfg.timeouts;
        if let Err(e) = self
            .query_flag_retry(hal, q, query_opcode::SET_FLAG, flag_idn::FDEVICEINIT, 0)
            .await
        {
            log!(hal, Error, "ufs: setting fDeviceInit flag failed: {}", e);
            return Err(e);
        }
        let deadline = hal.now() + t.fdeviceinit;
        let mut last;
        loop {
            last = self
                .query_flag(hal, q, query_opcode::READ_FLAG, flag_idn::FDEVICEINIT, 0)
                .await;
            if matches!(last, Ok(false)) || hal.now() >= deadline {
                break;
            }
            hal.sleep(t.fdeviceinit_poll).await;
        }
        match last {
            Ok(false) => Ok(()),
            Ok(true) => {
                log!(hal, Error, "ufs: fDeviceInit was not cleared by the device");
                Err(Error::DeviceInitPending)
            }
            Err(e) => {
                log!(hal, Error, "ufs: reading fDeviceInit flag failed: {}", e);
                Err(e)
            }
        }
    }

    /// `ufshcd_device_params_init()`: geometry, device descriptor, product
    /// name, device quirks (`ufs_fixup_device_setup()`), `fPowerOnWPEn`,
    /// and the maximum power mode (`ufshcd_get_max_pwr_mode()`, whose
    /// failure Linux only logs).
    pub async fn read_device_info<H: Hal, Q: Queue<H>>(
        &mut self,
        hal: &H,
        q: &mut Q,
    ) -> Result<DeviceInfo, Error> {
        let geometry = self.read_geometry_desc(hal, q).await?;
        let device = self.read_device_desc(hal, q).await?;
        let mut model = [0u8; 32];
        let model_len = self
            .read_string(hal, q, device.product_name, &mut model)
            .await?;
        let quirks = dev_quirks(device.manufacturer_id, &model[..model_len]);
        self.dev_quirks = quirks;
        let power_on_wp = self
            .query_flag_retry(hal, q, query_opcode::READ_FLAG, flag_idn::PWR_ON_WPE, 0)
            .await
            .unwrap_or(false);
        match self.get_max_pwr_mode(hal).await {
            Ok(m) => self.max_pwr_info = Some(m),
            Err(e) => log!(
                hal,
                Error,
                "ufs: Failed getting max supported power mode: {}",
                e
            ),
        }
        Ok(DeviceInfo {
            device,
            geometry,
            model,
            model_len,
            quirks,
            power_on_wp,
        })
    }

    /// `ufshcd_get_max_pwr_mode()`: FAST (FASTAUTO with `HIBERN_FASTAUTO`)
    /// at HS series B with the connected lanes (1 or 2, symmetric) and the
    /// highest HS gear each side reports, falling back to PWM (SLOW) gears.
    pub async fn get_max_pwr_mode<H: Hal>(&mut self, hal: &H) -> Result<PaLayerAttr, Error> {
        if let Some(m) = self.max_pwr_info {
            return Ok(m);
        }
        let fast = if self.cfg.quirks.contains(Quirks::HIBERN_FASTAUTO) {
            pwr_mode::FASTAUTO_MODE
        } else {
            pwr_mode::FAST_MODE
        };
        let mut p = PaLayerAttr {
            pwr_rx: fast,
            pwr_tx: fast,
            hs_rate: attr::PA_HS_MODE_B,
            ..PaLayerAttr::default()
        };
        p.lane_rx = self.dme_get(hal, attr::PA_CONNECTEDRXDATALANES).await?;
        p.lane_tx = self.dme_get(hal, attr::PA_CONNECTEDTXDATALANES).await?;
        if p.lane_rx == 0
            || p.lane_tx == 0
            || p.lane_rx > attr::UFS_MAX_LANES
            || p.lane_tx > attr::UFS_MAX_LANES
            || p.lane_rx != p.lane_tx
        {
            return Err(Unsupported::Lanes {
                rx: p.lane_rx,
                tx: p.lane_tx,
            }
            .into());
        }
        p.gear_rx = self.dme_get(hal, attr::PA_MAXRXHSGEAR).await?;
        if p.gear_rx == 0 {
            p.gear_rx = self.dme_get(hal, attr::PA_MAXRXPWMGEAR).await?;
            if p.gear_rx == 0 {
                return Err(Unsupported::Gear.into());
            }
            p.pwr_rx = pwr_mode::SLOW_MODE;
        }
        p.gear_tx = self.dme_peer_get(hal, attr::PA_MAXRXHSGEAR).await?;
        if p.gear_tx == 0 {
            p.gear_tx = self.dme_peer_get(hal, attr::PA_MAXRXPWMGEAR).await?;
            if p.gear_tx == 0 {
                return Err(Unsupported::Gear.into());
            }
            p.pwr_tx = pwr_mode::SLOW_MODE;
        }
        self.max_pwr_info = Some(p);
        Ok(p)
    }

    /// `ufshcd_config_pwr_mode()` → `ufshcd_dme_change_power_mode()`:
    /// unless `force` and already there, the DME_SET sequence of
    /// [`PaLayerAttr::dme_sets`], then `PA_PWRMODE` through
    /// [`uic_pwr_ctrl`](Self::uic_pwr_ctrl) (with `PA_RXHSUNTERMCAP` set
    /// first under `BROKEN_PA_RXHSUNTERMCAP`).
    pub async fn config_pwr_mode<H: Hal>(
        &mut self,
        hal: &H,
        p: &PaLayerAttr,
        force: bool,
    ) -> Result<(), Error> {
        if !force && *p == self.pwr_info {
            return Ok(());
        }
        let (sets, n) = p.dme_sets(
            self.cfg
                .quirks
                .contains(Quirks::SKIP_DEF_UNIPRO_TIMEOUT_SETTING),
        );
        for (a, v) in &sets[..n] {
            // Linux ignores the result of each of these sets.
            let _ = self.dme_set(hal, *a, *v).await;
        }
        if self.cfg.quirks.contains(Quirks::BROKEN_PA_RXHSUNTERMCAP) {
            self.dme_set_attr(hal, mib_sel(attr::PA_RXHSUNTERMCAP, 0), 0, 1, false)
                .await?;
        }
        let cmd = UicCommand::dme_set(mib(attr::PA_PWRMODE), 0, p.pwr_mode(), false);
        match self.uic_pwr_ctrl(hal, cmd).await {
            Ok(()) => {
                self.pwr_info = *p;
                Ok(())
            }
            Err(e) => {
                log!(hal, Error, "ufs: power mode change failed {}", e);
                Err(e)
            }
        }
    }

    /// `ufshcd_device_init()` from the NOP OUT on, plus
    /// `ufshcd_post_device_init()`: verify the device's UTP layer, finish
    /// its initialisation (`fDeviceInit`), read its descriptors when
    /// `read_info` (first probe), and gear up. Returns what was read.
    pub async fn init_device<H: Hal, Q: Queue<H>>(
        &mut self,
        hal: &H,
        q: &mut Q,
        read_info: bool,
    ) -> Result<Option<DeviceInfo>, Error> {
        self.verify_dev_init(hal, q).await?;
        self.complete_dev_init(hal, q).await?;
        let info = if read_info {
            Some(self.read_device_info(hal, q).await?)
        } else {
            None
        };
        self.device_active = true;
        if self.cfg.gear_up
            && let Some(m) = self.max_pwr_info
        {
            self.config_pwr_mode(hal, &m, false).await?;
        }
        self.state = State::Operational;
        Ok(info)
    }

    /// The whole first bring-up (`ufshcd_init()` → `ufshcd_hba_enable()`,
    /// `ufshcd_link_startup()`, `ufshcd_make_hba_operational()`,
    /// `ufshcd_device_init()`): enable, link up, start the lists, then
    /// [`init_device`](Self::init_device) with descriptors.
    pub async fn bring_up<H: Hal, T: Transport<H>>(
        &mut self,
        hal: &H,
        t: &mut T,
        tasks: &mut TaskList<H>,
    ) -> Result<DeviceInfo, Error> {
        if t.is_mcq() && !self.use_mcq() {
            return Err(Unsupported::Mcq.into());
        }
        if !t.is_mcq() && !self.lsdb_supported() {
            return Err(Unsupported::LegacyDoorbell.into());
        }
        self.state = State::Reset;
        self.enable(hal).await?;
        self.link_startup(hal).await?;
        self.make_operational(hal, t, tasks)?;
        let info = self.init_device(hal, t, true).await?;
        Ok(info.expect("read_info"))
    }

    // ---------------------------------------------------------------------
    // Task management
    // ---------------------------------------------------------------------

    /// `ufshcd_issue_tm_cmd()`: issue task management `function` for
    /// `lun` acting on `target` and wait `TM_CMD_TIMEOUT` for it; on a
    /// timeout the slot is cleared. Returns the service response
    /// ([`upiu::tm_response`]).
    pub async fn task_management<H: Hal>(
        &self,
        hal: &H,
        tasks: &mut TaskList<H>,
        lun: u8,
        target: Tag,
        function: u8,
    ) -> Result<u8, Error> {
        let t = self.cfg.timeouts;
        let slot = tasks.issue(
            hal,
            TaskRequest {
                lun,
                task_tag: 0,
                function,
                target_tag: u32::from(target.0),
                param3: 0,
            },
        )?;
        match wait_for(hal, t.tm_cmd, t.tm_poll, || tasks.take(hal, slot)).await {
            Ok((o, rsp)) => {
                if o != ocs::SUCCESS {
                    log!(hal, Error, "ufs: task management failed, ocs = {:#x}", o);
                    return Err(Error::Ocs { ocs: o });
                }
                Ok(rsp.service_response())
            }
            Err(timeout) => {
                log!(
                    hal,
                    Error,
                    "ufs: task management cmd {:#x} timed-out",
                    function
                );
                if tasks.clear(hal, &t, slot).await.is_err() {
                    log!(
                        hal,
                        Error,
                        "ufs: unable to clear tm cmd (slot {}) after timeout",
                        slot
                    );
                }
                Err(Error::Timeout {
                    waiting_for: Wait::TaskManagement { function },
                    timeout,
                })
            }
        }
    }

    /// `ufshcd_eh_device_reset_handler()`'s request: LOGICAL UNIT RESET of
    /// `lun`. Returns the service response.
    pub async fn lu_reset<H: Hal>(
        &self,
        hal: &H,
        tasks: &mut TaskList<H>,
        lun: u8,
    ) -> Result<u8, Error> {
        self.task_management(hal, tasks, lun, Tag(0), tm_function::LOGICAL_RESET)
            .await
    }
}

/// Does `ufshcd_query_descriptor_retry()` try again after `e`? Linux
/// stops on success, `-EINVAL` (a query response code, an unexpected
/// response, a too-long descriptor) and `-EOPNOTSUPP`; it retries
/// timeouts, OCS errors and the `-EPERM` of a REJECT UPIU.
fn retry_descriptor(e: &Error) -> bool {
    match e {
        Error::Timeout { .. } | Error::Ocs { .. } | Error::Busy => true,
        Error::UnexpectedResponse { transaction_code } => *transaction_code == trans::REJECT_UPIU,
        _ => false,
    }
}

/// An attribute (or descriptor) address: id, index, selector.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Idn {
    /// The IDN ([`desc::attr_idn`], [`desc::desc_idn`]).
    pub idn: u8,
    /// Index (a LUN for per-LU attributes).
    pub index: u8,
    /// Selector.
    pub selector: u8,
}

impl Idn {
    /// `idn` with index and selector 0.
    #[must_use]
    pub const fn new(idn: u8) -> Self {
        Self {
            idn,
            index: 0,
            selector: 0,
        }
    }
}

/// A `WaitError` as this crate's error.
pub(crate) fn wait_err(e: WaitError, what: Wait) -> Error {
    match e {
        WaitError::Gone => Error::ControllerGone,
        WaitError::Timeout(t) => Error::Timeout {
            waiting_for: what,
            timeout: t,
        },
    }
}
