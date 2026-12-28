//! The control path: host controller enable/stop, UIC commands (DME
//! get/set, link startup, hibernate, power mode change), list start-up,
//! device management requests (NOP OUT, query), task management, and the
//! device initialisation sequence.
//!
//! Every function here that waits is `async` and yields only through
//! [`Sleep::sleep`] inside [`hw::wait`] or directly. The sequences and
//! bounds are Linux's:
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
use hw::Hal;

use hw::time::{ms, s, us};
use hw::{Barrier, BusAddr, Diag, DmaBuffer, Mmio, PciKey, Sleep, lifecycle, log, wait};

use crate::eh::ErrorState;
use crate::error::{Error, Fault, Invalid, Unsupported, Wait, is_query_unsupported};
use crate::irq::{self, Irq, IrqHandle};
use crate::list::ListConfig;
use crate::mcq::{HwQueue, McqConfig, McqRegs};
use crate::platform::{Host, Platform, Standard};
use crate::queue::{Completion, DevCmdSlot, Queue, Tag, Tags};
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
use crate::wire::utrd::ocs;

/// Every retry count of the control path, with Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// Attempts per query (`QUERY_REQ_RETRIES`).
    pub query: u32,
    /// Attempts per peer DME access (`UFS_UIC_COMMAND_RETRIES`).
    pub uic_peer: u32,
    /// Extra `DME_LINK_STARTUP` attempts (`DME_LINKSTARTUP_RETRIES`).
    pub link_startup: u32,
    /// Attempts of `ufshcd_host_reset_and_restore()` (`MAX_HOST_RESET_RETRIES`).
    pub host_reset: u32,
    /// Rounds of the error handler (`MAX_ERR_HANDLER_RETRIES`).
    pub err_handler: u32,
    /// NOP OUT attempts (`NOP_OUT_RETRIES`).
    pub nop_out: u32,
    /// `HCE` write attempts (`ufshcd_hba_execute_hce()`'s `retry = 3`).
    pub hce: u32,
    /// QUERY TASK polls before an abort (`ufshcd_try_to_abort_task()`: 100).
    pub abort_query: u32,
}

impl Retries {
    /// Linux's values.
    pub const LINUX: Self = Self {
        query: 3,
        uic_peer: 3,
        link_startup: 3,
        host_reset: 5,
        err_handler: 5,
        nop_out: 10,
        hce: 3,
        abort_query: 100,
    };
}

/// Who runs the error handler's escalation ladder.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Recovery {
    /// [`err_handler`](Controller::err_handler) climbs it itself, up to
    /// [`Retries::err_handler`] rounds, as `ufshcd_err_handler()` does.
    Linux,
    /// `err_handler` takes one step and returns the next
    /// ([`Escalation`](crate::eh::Escalation)); the caller decides
    /// whether and when to take it.
    Manual,
}

/// Every bounded wait and fixed delay of the control path, with Linux's
/// values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `HCE` to read back 1 (`ufshcd_hba_execute_hce()`: 50 ms, polled
    /// every 1000 µs).
    pub hce: hw::Bound,
    /// Delay between writing `HCE` and the first read-back
    /// (`hba->vps->hba_enable_delay_us`, 1000 µs: "without this delay the
    /// value HCE = 1, set in the previous instruction might be read back").
    pub hce_delay: Duration,
    /// `HCE` to read back 0 (`ufshcd_hba_stop()`: 1 ms, every 10 µs).
    pub hba_stop: hw::Bound,
    /// `UCRDY` before a UIC command (`uic_cmd_timeout`,
    /// `UIC_CMD_TIMEOUT_DEFAULT` 500 ms; `ufshcd_ready_for_uic_cmd()`
    /// polls every 500 µs).
    pub uic_ready: hw::Bound,
    /// A UIC command's completion (`UIC_CMD_TIMEOUT_DEFAULT` 500 ms). The
    /// 10 µs poll is ours: Linux takes the interrupt, and a caller with
    /// interrupts wakes the sleeping future early.
    pub uic_cmd: hw::Bound,
    /// Minimum gap between DME commands with `DELAY_BEFORE_DME_CMDS`
    /// (`MIN_DELAY_BEFORE_DME_CMDS_US`, 1000 µs).
    pub dme_gap: Duration,
    /// NOP OUT completion (`NOP_OUT_TIMEOUT` 50 ms; 200 ms on Intel
    /// LKF/ADL). The 20 µs poll is ours.
    pub nop_out: hw::Bound,
    /// A query request's completion (`dev_cmd_timeout`,
    /// `QUERY_REQ_TIMEOUT_DEFAULT` 1500 ms; 20 µs poll, ours).
    pub query: hw::Bound,
    /// `fDeviceInit` to clear (`FDEVICEINIT_COMPL_TIMEOUT`, 1500 ms; read
    /// every 500 µs, `usleep_range(500, 1000)`).
    pub fdeviceinit: hw::Bound,
    /// A task management request (`TM_CMD_TIMEOUT`, 100 ms; 20 µs poll,
    /// ours).
    pub tm_cmd: hw::Bound,
    /// A doorbell bit to drop after `UTRLCLR`/`UTMRLCLR` (1 s, every
    /// 1000 µs).
    pub clear_cmd: hw::Bound,
    /// MCQ SQ run-time state changes (`MCQ_POLL_US`, 500 ms, every 20 µs).
    pub mcq: hw::Bound,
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
        hce: hw::Bound::new(ms(50), us(1000)),
        hce_delay: us(1000),
        hba_stop: hw::Bound::new(ms(1), us(10)),
        uic_ready: hw::Bound::new(ms(500), us(500)),
        uic_cmd: hw::Bound::new(ms(500), us(10)),
        dme_gap: us(1000),
        nop_out: hw::Bound::new(ms(50), us(20)),
        query: hw::Bound::new(ms(1500), us(20)),
        fdeviceinit: hw::Bound::new(ms(1500), us(500)),
        tm_cmd: hw::Bound::new(ms(100), us(20)),
        clear_cmd: hw::Bound::new(s(1), us(1000)),
        mcq: hw::Bound::new(ms(500), us(20)),
        dl_nac_wait: ms(50),
        abort_poll: us(100),
        io: s(30),
    };
}

/// Caller-supplied configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Controller quirks (`hba->quirks`), resolved from the board at
    /// attach and never changed.
    pub quirks: Quirks,
    /// Variant behaviour (`ufshcd_pci_tbl[]` driver data).
    pub board: Board,
    /// The wait bounds (tests shorten them).
    pub timeouts: Timeouts,
    /// The retry counts.
    pub retries: Retries,
    /// Who climbs the error handler's escalation ladder.
    pub recovery: Recovery,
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
        timeouts.nop_out = timeouts.nop_out.with_limit(board.nop_out_timeout);
        Self {
            quirks: board.quirks,
            board,
            timeouts,
            retries: Retries::LINUX,
            recovery: Recovery::Linux,
            use_mcq: true,
            gear_up: true,
            lanes_per_direction: 0,
        }
    }
    /// Linux's defaults for a PCI function, or `None` if `ufshcd-pci`
    /// would not bind it ([`board_for`]). Read the key with
    /// `PciKey::read_from(&cfg)`.
    #[must_use]
    pub fn for_pci(key: PciKey) -> Option<Self> {
        board_for(key).map(Self::for_board)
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

hw::staged! {
    State {
        Reset => Reset,
        Operational => Running,
        EhScheduledNonFatal => Running,
        EhScheduledFatal => Failed,
        Error => Failed,
    }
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
    /// `fPowerOnWPEn` at enumeration. Linux-compatible discovery
    /// defaults this to false when the flag cannot be read. For
    /// protection-sensitive I/O, refresh it through
    /// [crate::maintenance::Maintenance::probe_io].
    pub power_on_wp: bool,
}

impl DeviceInfo {
    pub(crate) fn normal_lun(&self, lun: u8) -> bool {
        self.geometry
            .max_lu_supported()
            .is_some_and(|max| lun < max)
    }

    /// The product name as text.
    #[must_use]
    pub fn model(&self) -> &str {
        core::str::from_utf8(&self.model[..self.model_len]).unwrap_or("?")
    }
}

/// Where requests go, as the controller's start-up and recovery see it:
/// the legacy [`TransferList`](crate::list::TransferList) or a set of MCQ
/// queues ([`McqQueues`]).
pub trait Transport: Queue {
    /// Verify the descriptor format before programming a list base.
    /// The queues also receive the host's ICE capabilities.
    fn platform_config(
        &mut self,
        quirks: Quirks,
        ice: Option<qcom_ice::Profile>,
    ) -> Result<(), Error> {
        if quirks.contains(Quirks::EXYNOS) {
            return Err(Invalid::DescriptorMode.into());
        }
        if ice.is_some() {
            return Err(Unsupported::Crypto.into());
        }
        Ok(())
    }
    /// `UTRLBA` to program, if this is the legacy list.
    fn utrl_addr(&self) -> Option<BusAddr>;
    /// Is this MCQ? Then the queues are programmed and MCQ mode selected
    /// after the lists are started.
    fn is_mcq(&self) -> bool;
    /// Total tags across queues (MCQ `MAC` programming).
    fn total_depth(&self) -> u32;
    /// The lists were started: legacy marks itself running, MCQ programs
    /// every queue.
    fn on_operational<B: Barrier + ?Sized>(&mut self, b: &B);
    /// The controller was stopped: forget everything outstanding and stop
    /// issuing. Returns what was outstanding.
    fn on_stop(&mut self) -> Tags;
}

impl<M: Mmio, D: DmaBuffer> Transport for crate::list::TransferList<M, D> {
    fn platform_config(
        &mut self,
        quirks: Quirks,
        ice: Option<qcom_ice::Profile>,
    ) -> Result<(), Error> {
        self.install_profile(quirks, ice)
    }
    fn utrl_addr(&self) -> Option<BusAddr> {
        Some(crate::list::TransferList::utrl_addr(self))
    }
    fn is_mcq(&self) -> bool {
        false
    }
    fn total_depth(&self) -> u32 {
        u32::from(self.config().nutrs)
    }
    fn on_operational<B: Barrier + ?Sized>(&mut self, _: &B) {
        self.set_running(true);
    }
    fn on_stop(&mut self) -> Tags {
        self.set_running(false);
        self.abort_all()
    }
}

/// A set of MCQ hardware queues as one [`Transport`]: start-up and
/// recovery program all of them; device management uses `queues[0]`.
pub struct McqQueues<'a, M, D> {
    /// The queues; index 0 carries device management.
    pub queues: &'a mut [HwQueue<M, D>],
}

impl<M: Mmio, D: DmaBuffer> Queue for McqQueues<'_, M, D> {
    fn tags(&self) -> core::ops::Range<u16> {
        self.queues[0].tags()
    }
    fn dev_tag(&self) -> Tag {
        self.queues[0].dev_tag()
    }
    fn reserve(&mut self) -> Option<Tag> {
        self.queues[0].reserve()
    }
    fn release(&mut self, tag: Tag) {
        self.queues[0].release(tag);
    }
    fn issue_upiu<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        tag: Tag,
        upiu: &upiu::RequestUpiu,
        data: &[u8],
        dir: crate::wire::utrd::DataDirection,
        segments: &[hw::Segment],
    ) -> Result<(), crate::error::IssueError> {
        self.queues[0].issue_upiu(b, tag, upiu, data, dir, segments)
    }
    fn take<B: Barrier + ?Sized>(&mut self, b: &B, tag: Tag) -> Option<Completion> {
        self.queues[0].take(b, tag)
    }
    fn lun(&self, tag: Tag) -> u8 {
        self.queues[0].lun(tag)
    }
    fn outstanding(&self) -> Tags {
        self.queues[0].outstanding()
    }
    async fn try_nullify<H: Sleep + Diag + Barrier + ?Sized>(
        &mut self,
        hal: &H,
        timeouts: &Timeouts,
        tag: Tag,
    ) -> Result<bool, Error> {
        self.queues[0].try_nullify(hal, timeouts, tag).await
    }
    async fn clear<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        timeouts: &Timeouts,
        tag: Tag,
    ) -> Result<(), Error> {
        self.queues[0].clear(hal, timeouts, tag).await
    }
    fn abort_all(&mut self) -> Tags {
        let mut first = Tags::default();
        for (i, q) in self.queues.iter_mut().enumerate() {
            let s = q.abort_all();
            if i == 0 {
                first = s;
            }
        }
        first
    }
    fn submit_dev<B: Barrier + ?Sized, D2: DmaBuffer>(
        &mut self,
        b: &B,
        slot: &mut DevCmdSlot<D2>,
        upiu: &upiu::RequestUpiu,
        data: &[u8],
    ) -> Result<Tag, crate::error::IssueError> {
        self.queues[0].submit_dev(b, slot, upiu, data)
    }
    fn take_dev<B: Barrier + ?Sized, D2: DmaBuffer>(
        &mut self,
        b: &B,
        slot: &mut DevCmdSlot<D2>,
    ) -> Option<Completion> {
        self.queues[0].take_dev(b, slot)
    }
}

impl<M: Mmio, D: DmaBuffer> Transport for McqQueues<'_, M, D> {
    fn platform_config(
        &mut self,
        quirks: Quirks,
        ice: Option<qcom_ice::Profile>,
    ) -> Result<(), Error> {
        if quirks.contains(Quirks::EXYNOS) {
            return Err(Invalid::DescriptorMode.into());
        }
        for q in self.queues.iter_mut() {
            q.install_profile(ice);
        }
        Ok(())
    }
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
    fn on_operational<B: Barrier + ?Sized>(&mut self, b: &B) {
        for q in self.queues.iter_mut() {
            q.make_operational(b);
        }
    }
    fn on_stop(&mut self) -> Tags {
        for q in self.queues.iter_mut() {
            q.set_stopped();
        }
        self.abort_all()
    }
}

/// The host controller: its register block, capabilities, lifecycle state
/// and error state. See the [crate docs](crate) for the ownership contract.
pub struct Controller<M: Mmio, P = Standard> {
    pub(crate) platform: P,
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
    last_dme: Option<hw::Instant>,
    /// Armed when the link is active, suspended across explicit hibernation.
    ahit: u32,
    pub(crate) ref_gate_wait_us: u8,
    /// Base offsets of queue 0's MCQ operation/runtime blocks.
    mcq_opr: Option<(McqRegs, u32)>,
}

impl<M: Mmio> Controller<M> {
    /// Attach: read `CAP`, `MCQCAP`, `VER` and `HCS`; write nothing
    /// (`ufshcd_hba_capabilities()`, `ufshcd_get_ufs_version()`).
    pub fn new(mmio: M, cfg: Config) -> Result<Self, Error> {
        if cfg.quirks.intersects(Quirks::EXYNOS | Quirks::FMP_PRDT) {
            return Err(Invalid::DescriptorMode.into());
        }
        Self::attach(mmio, &cfg, Standard, None)
    }
}

impl<M: Mmio, P> Controller<M, P> {
    pub(crate) fn attach(
        mmio: M,
        cfg: &Config,
        platform: P,
        version_override: Option<u32>,
    ) -> Result<Self, Error> {
        let cap: Cap = mmio.read(REG_CONTROLLER_CAPABILITIES);
        let hcs: Hcs = mmio.read(REG_CONTROLLER_STATUS);
        if cap.is_all_ones() || hcs.is_all_ones() {
            return Err(Error::Gone);
        }
        let version =
            version_override.unwrap_or_else(|| regs::normalize_version(mmio.read(REG_UFS_VERSION)));
        let mcq_cap: McqCap = mmio.read(REG_MCQCAP);
        let mut c = Self {
            platform,
            mmio,
            cfg: *cfg,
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
            ahit: 0,
            ref_gate_wait_us: 0,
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

    pub(crate) fn regions(&mut self) -> (&M, &mut P) {
        (&self.mmio, &mut self.platform)
    }

    /// Host-specific hardware discovered at attach and while training.
    #[must_use]
    pub const fn platform(&self) -> &P {
        &self.platform
    }

    /// Release the controller register mapping and platform resources.
    /// Quiesce the hardware and DMA lists first.
    pub fn into_parts(self) -> (M, P) {
        (self.mmio, self.platform)
    }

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

    /// The device-management slot over `buf` ([`DevCmdSlot::BYTES`],
    /// 128-byte aligned): Linux's `devman_ucd`.
    pub fn dev_cmd_slot<D: DmaBuffer>(&self, buf: D) -> Result<DevCmdSlot<D>, Error> {
        crate::list::check_reach(&buf, self.cap.is_set(Cap::S64AS))?;
        Ok(DevCmdSlot::new(
            buf,
            self.cfg.quirks,
            self.cap.is_set(Cap::S64AS),
        )?)
    }

    fn read_mcq_opr(&self) -> Option<(McqRegs, u32)> {
        let cfg0 = self.mcq_cap.queue_cfg_addr();
        match self.cfg.board.mcq {
            McqOpr::None => None,
            McqOpr::FromConfig { stride } => {
                let rd = |r: hw::Reg<u32>| self.mmio.read32(cfg0 + r.offset) as usize;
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

    /// The interrupt side: a register-only handle whose
    /// [`take_irq`](IrqHandle::take_irq) reads and acknowledges `IS`.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle::new(self.mmio.clone())
    }

    /// `IS`, without acknowledging anything.
    #[inline]
    #[must_use]
    pub fn irq_status(&self) -> Intr {
        self.mmio.read(REG_INTERRUPT_STATUS)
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
    /// Clear `IS` bits (RW1C).
    #[inline]
    fn ack(&self, bits: u32) {
        self.mmio.write(REG_INTERRUPT_STATUS, Intr(bits));
    }

    /// Apply an interrupt the [`IrqHandle`] took: `ufshcd_check_errors()`
    /// records the error bits and the UIC error codes, and says whether
    /// the error handler must run. Moves the state to `EhScheduled*` when
    /// it must.
    pub fn on_irq(&mut self, irq: Irq) -> bool {
        if irq.is_gone() {
            return false;
        }
        // linux: ufshcd_is_auto_hibern8_error(). An explicit UIC command
        // consumes its own status before handing control back. Only an
        // unconsumed UHES/UHXS while the automatic timer is armed is fatal.
        let mut auto_error = false;
        if self.ahit != 0
            && self.link == LinkState::Active
            && irq.is.0 & regs::UFSHCD_UIC_HIBERN8_MASK != 0
        {
            let live = self.irq_status();
            let flags = live.0 & irq.is.0 & regs::UFSHCD_UIC_HIBERN8_MASK;
            if !live.is_all_ones() && flags != 0 {
                self.ack(flags);
                self.link = LinkState::Broken;
                self.errors.link_broken = true;
                self.errors.saved_err |= flags;
                auto_error = true;
            }
        }
        if !auto_error && !irq.errors() {
            return false;
        }
        let nac = self
            .dev_quirks
            .contains(DevQuirks::RECOVERY_FROM_DL_NAC_ERRORS);
        let queue = self.errors.record(irq.is.0, irq.uic.as_ref(), nac, false) || auto_error;
        if queue {
            self.schedule_eh();
        }
        queue
    }

    /// Take only the error bits of `IS` (the control path polls instead
    /// of taking the interrupt) and apply them.
    pub(crate) fn poll_errors(&mut self) {
        let irq = irq::take(&self.mmio, regs::UFSHCD_ERROR_MASK);
        self.on_irq(irq);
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

    /// Enter `to`, reporting the transition to an observing caller.
    #[inline]
    pub(crate) fn enter<H: Diag + ?Sized>(&mut self, hal: &H, to: State) {
        lifecycle::enter(hal, &mut self.state, to);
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

    /// Does `HCS` read all ones (the controller left the bus)?
    pub(crate) fn hcs_gone(&self) -> bool {
        let hcs: Hcs = self.mmio.read(REG_CONTROLLER_STATUS);
        hcs.is_all_ones()
    }

    /// Is `HCE` set (`ufshcd_is_hba_active()`)?
    #[must_use]
    pub fn is_active(&self) -> bool {
        let h: Hce = self.mmio.read(REG_CONTROLLER_ENABLE);
        h.is_set(Hce::HCE)
    }

    /// `ufshcd_hba_stop()`: clear `HCE` and wait (1 ms) for it to read 0.
    /// Linux only logs a failure; it is returned here.
    pub async fn stop<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<(), Error> {
        self.ahit = 0;
        self.mmio.write(REG_CONTROLLER_ENABLE, Hce(0));
        self.link = LinkState::Off;
        let t = self.cfg.timeouts;
        wait::bit(
            hal,
            Wait::HceDisable,
            &self.mmio,
            REG_CONTROLLER_ENABLE,
            Hce::HCE,
            false,
            t.hba_stop,
        )
        .await?;
        Ok(())
    }

    /// Reconcile a dropped platform resource operation. Quiesce
    /// submissions and retain provider handles until this succeeds.
    /// This repairs the provider. The interrupted host operation can
    /// still require reset, queue recovery or a new power cycle.
    /// Enable, reset, shutdown and PM session transitions call it
    /// automatically before accessing hardware.
    pub async fn recover_resources<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
    ) -> Result<(), Error>
    where
        P: Platform<H>,
    {
        self.platform.recover_resources(hal).await
    }

    /// `ufshcd_hba_enable()`: bring the controller out of reset. With
    /// `BROKEN_HCE`: enable the UIC interrupts, `DME_RESET`, `DME_ENABLE`.
    /// Otherwise `ufshcd_hba_execute_hce()`: up to [`Retries::hce`] times,
    /// stop if active, write `HCE`, wait `hce_delay`, wait for `HCE` to
    /// read 1; then enable the UIC interrupts.
    pub async fn enable<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<(), Error>
    where
        P: Platform<H>,
    {
        self.recover_resources(hal).await?;
        self.link = LinkState::Off;
        if self.cfg.quirks.contains(Quirks::BROKEN_HCE) {
            P::prepare(self, hal).await?;
            self.enable_intr(regs::UFSHCD_UIC_MASK);
            self.uic_command(hal, UicCommand::RESET).await?;
            self.uic_command(hal, UicCommand::ENABLE).await?;
            return P::enabled(self, hal).await;
        }
        let t = self.cfg.timeouts;
        let mut ok = false;
        for _ in 0..self.cfg.retries.hce {
            if self.is_active() {
                // linux: ufshcd_hba_stop() logs and carries on.
                let r = self.stop(hal).await;
                hw::ignore(hal, Wait::HceDisable, r);
            }
            P::prepare(self, hal).await?;
            let crypto = self.platform.ice_profile().is_some();
            let value = Hce(0).with(Hce::HCE, 1).with(Hce::CGE, u32::from(crypto));
            self.mmio.write(REG_CONTROLLER_ENABLE, value);
            wait::delay(hal, t.hce_delay).await;
            match wait::bit(
                hal,
                Wait::HceEnable,
                &self.mmio,
                REG_CONTROLLER_ENABLE,
                Hce::HCE,
                true,
                t.hce,
            )
            .await
            {
                Ok(v) => {
                    if crypto && !v.is_set(Hce::CGE) {
                        return Err(Fault::CryptoEnable.into());
                    }
                    ok = true;
                    break;
                }
                Err(wait::Waited::Gone { .. }) => return Err(Error::Gone),
                Err(wait::Waited::TimedOut { .. }) => {}
            }
        }
        if !ok {
            log!(hal, Error, "Enabling the controller failed");
            return Err(Fault::EnableFailed.into());
        }
        self.enable_intr(regs::UFSHCD_UIC_MASK);
        P::enabled(self, hal).await
    }

    // ---------------------------------------------------------------------
    // UIC commands
    // ---------------------------------------------------------------------

    /// `ufshcd_add_delay_before_dme_cmd()` (only with
    /// `DELAY_BEFORE_DME_CMDS`).
    async fn dme_gap<H: Sleep + ?Sized>(&mut self, hal: &H) {
        if !self.cfg.quirks.contains(Quirks::DELAY_BEFORE_DME_CMDS) {
            return;
        }
        let gap = self.cfg.timeouts.dme_gap;
        let wait = match self.last_dme {
            None => gap,
            Some(t) => gap.saturating_sub(hal.now().since(t)),
        };
        if !wait.is_zero() {
            wait::delay(hal, wait).await;
        }
        self.last_dme = Some(hal.now());
    }

    /// Wait for `UCRDY`, clear stale `UCCS` (and, for power control, the
    /// power-mode status bits), write the arguments and the opcode
    /// (`__ufshcd_send_uic_cmd()`, `ufshcd_dispatch_uic_cmd()`).
    async fn dispatch_uic<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        cmd: &UicCommand,
    ) -> Result<(), Error> {
        wait::bit(
            hal,
            Wait::UicReady,
            &self.mmio,
            REG_CONTROLLER_STATUS,
            Hcs::UCRDY,
            true,
            self.cfg.timeouts.uic_ready,
        )
        .await?;
        // The interrupt task can be queued behind this control operation.
        // Keep a failed automatic transition from being consumed as stale
        // completion of our previous command.
        if self.ahit != 0 && self.link == LinkState::Active {
            let status = self.irq_status();
            if status.is_all_ones() {
                return Err(Error::Gone);
            }
            let flags = status.0 & regs::UFSHCD_UIC_HIBERN8_MASK;
            if flags != 0
                && self.on_irq(Irq {
                    is: Intr(flags),
                    uic: None,
                })
            {
                return Err(Fault::LinkBroken.into());
            }
        }
        self.ack(regs::UIC_COMMAND_COMPL | regs::UFSHCD_UIC_PWR_MASK);
        self.mmio.write(REG_UIC_COMMAND_ARG_1, cmd.arg1);
        self.mmio.write(
            REG_UIC_COMMAND_ARG_2,
            cmd.arg2 & !uic::MASK_UIC_COMMAND_RESULT,
        );
        self.mmio.write(REG_UIC_COMMAND_ARG_3, cmd.arg3);
        self.mmio.write(REG_UIC_COMMAND, cmd.command_reg());
        Ok(())
    }

    /// Wait for any of `bits` in `IS` and acknowledge them.
    async fn wait_is<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        bits: u32,
        what: Wait,
    ) -> Result<Intr, Error> {
        let mmio = &self.mmio;
        let is = wait::until(hal, what, self.cfg.timeouts.uic_cmd, || {
            let is: Intr = mmio.read(REG_INTERRUPT_STATUS);
            if is.is_all_ones() {
                return Some(Err(Error::Gone));
            }
            (is.0 & bits != 0).then_some(Ok(is))
        })
        .await??;
        self.ack(is.0 & bits);
        Ok(is)
    }

    /// Send a UIC command and wait for `UCCS` (`ufshcd_send_uic_cmd()`).
    /// Returns `ARG3` (the attribute value of a DME get). A nonzero result
    /// code is [`Fault::Uic`]. With `BROKEN_UIC_CMD` nothing is sent and 0
    /// is returned.
    pub async fn uic_command<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        cmd: UicCommand,
    ) -> Result<u32, Error> {
        if self.cfg.quirks.contains(Quirks::BROKEN_UIC_CMD) {
            return Ok(0);
        }
        self.dme_gap(hal).await;
        self.enable_intr(regs::UIC_COMMAND_COMPL);
        self.dispatch_uic(hal, &cmd).await?;
        self.wait_is(
            hal,
            regs::UIC_COMMAND_COMPL,
            Wait::UicCompletion { opcode: cmd.opcode },
        )
        .await?;
        let arg2: u32 = self.mmio.read(REG_UIC_COMMAND_ARG_2);
        let value: u32 = self.mmio.read(REG_UIC_COMMAND_ARG_3);
        // ARG2 all ones (reserved bits set) is a removal, not result 0xff;
        // an ARG3 of all ones is a legal attribute value only if `HCS` still
        // answers.
        if arg2 == u32::MAX || (value == u32::MAX && self.hcs_gone()) {
            return Err(Error::Gone);
        }
        let result = uic::result_code(arg2);
        if result != uic::result::SUCCESS {
            return Err(Fault::Uic {
                opcode: cmd.opcode,
                result,
            }
            .into());
        }
        Ok(value)
    }

    /// `ufshcd_uic_pwr_ctrl()`: a UIC command whose effect is a link power
    /// change (hibernate enter/exit, `DME_SET(PA_PWRMODE)`): refuse on a
    /// broken link, dispatch, wait for `UPMS`/`UHES`/`UHXS`, then require
    /// `HCS.UPMCRS == PWR_LOCAL`. A failure marks the link broken and
    /// schedules the error handler, as Linux does outside power
    /// management.
    pub async fn uic_pwr_ctrl<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        cmd: UicCommand,
    ) -> Result<(), Error> {
        if self.link == LinkState::Broken {
            return Err(Fault::LinkBroken.into());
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
            if hcs.is_all_ones() {
                return Err(Error::Gone);
            }
            let status = hcs.get(Hcs::UPMCRS);
            if status != upmcrs::PWR_LOCAL {
                log!(
                    hal,
                    Error,
                    "pwr ctrl cmd {:#x} with mode {:#x} failed, host upmcrs:{:#x}",
                    cmd.opcode,
                    cmd.arg3,
                    status
                );
                return Err(Fault::PowerMode {
                    opcode: cmd.opcode,
                    upmcrs: status as u8,
                }
                .into());
            }
            Ok(())
        }
        .await;
        // The UCCS that accompanies the power status is not wanted.
        self.ack(regs::UIC_COMMAND_COMPL);
        if r.is_err() {
            self.link = LinkState::Broken;
            self.errors.link_broken = true;
            let to = if self.state == State::Error {
                State::Error
            } else {
                State::EhScheduledFatal
            };
            self.enter(hal, to);
        }
        r
    }

    /// `DME_GET` / `DME_PEER_GET` (`ufshcd_dme_get_attr()`): peer accesses
    /// are tried [`Retries::uic_peer`] times.
    pub async fn dme_get_attr<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        attr_sel: u32,
        peer: bool,
    ) -> Result<u32, Error> {
        let cmd = UicCommand::dme_get(attr_sel, peer);
        let tries = if peer { self.cfg.retries.uic_peer } else { 1 };
        let mut r = Err(Fault::Busy.into());
        for _ in 0..tries.max(1) {
            r = self.uic_command(hal, cmd).await;
            if r.is_ok() {
                return r;
            }
        }
        if let Err(e) = &r {
            log!(
                hal,
                Error,
                "dme-{}get: attr-id {:#x} failed: {}",
                if peer { "peer-" } else { "" },
                uic::attr_id(attr_sel),
                e
            );
        }
        r
    }

    /// `DME_SET` / `DME_PEER_SET` (`ufshcd_dme_set_attr()`).
    pub async fn dme_set_attr<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        attr_sel: u32,
        attr_set: u8,
        value: u32,
        peer: bool,
    ) -> Result<(), Error> {
        let cmd = UicCommand::dme_set(attr_sel, attr_set, value, peer);
        let tries = if peer { self.cfg.retries.uic_peer } else { 1 };
        let mut r = Err(Fault::Busy.into());
        for _ in 0..tries.max(1) {
            r = self.uic_command(hal, cmd).await.map(drop);
            if r.is_ok() {
                return r;
            }
        }
        if let Err(e) = &r {
            log!(
                hal,
                Error,
                "dme-{}set: attr-id {:#x} val {:#x} failed: {}",
                if peer { "peer-" } else { "" },
                uic::attr_id(attr_sel),
                value,
                e
            );
        }
        r
    }

    /// `ufshcd_dme_get()`.
    pub async fn dme_get<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        attr: u16,
    ) -> Result<u32, Error> {
        self.dme_get_attr(hal, mib(attr), false).await
    }
    /// `ufshcd_dme_peer_get()`.
    pub async fn dme_peer_get<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        attr: u16,
    ) -> Result<u32, Error> {
        self.dme_get_attr(hal, mib(attr), true).await
    }
    /// `ufshcd_dme_set()`.
    pub async fn dme_set<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        attr: u16,
        value: u32,
    ) -> Result<(), Error> {
        self.dme_set_attr(hal, mib(attr), 0, value, false).await
    }
    /// `ufshcd_dme_peer_set()`.
    pub async fn dme_peer_set<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        attr: u16,
        value: u32,
    ) -> Result<(), Error> {
        self.dme_set_attr(hal, mib(attr), 0, value, true).await
    }

    /// `ufshcd_uic_hibern8_enter()`.
    pub async fn hibern8_enter<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<(), Error>
    where
        P: Platform<H>,
    {
        if self.ahit != 0 {
            self.mmio.write(regs::REG_AUTO_HIBERNATE_IDLE_TIMER, 0);
        }
        self.uic_pwr_ctrl(hal, UicCommand::HIBER_ENTER).await?;
        self.link = LinkState::Hibern8;
        P::sleep(self, hal).await
    }

    /// `ufshcd_uic_hibern8_exit()`.
    pub async fn hibern8_exit<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<(), Error>
    where
        P: Platform<H>,
    {
        P::wake(self, hal).await?;
        self.uic_pwr_ctrl(hal, UicCommand::HIBER_EXIT).await?;
        if self.ahit != 0 {
            self.mmio
                .write(regs::REG_AUTO_HIBERNATE_IDLE_TIMER, self.ahit);
        }
        self.link = LinkState::Active;
        Ok(())
    }

    /// `ufshcd_disable_tx_lcc()`: write 0 to `TX_LCC_ENABLE` of every
    /// connected TX lane, locally or on the peer.
    pub async fn disable_tx_lcc<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        peer: bool,
    ) -> Result<(), Error> {
        let lanes = self
            .dme_get_attr(hal, mib(attr::PA_CONNECTEDTXDATALANES), peer)
            .await
            .unwrap_or(0);
        if lanes > attr::UFS_MAX_LANES {
            return Err(Fault::LinkBroken.into());
        }
        for lane in 0..lanes {
            self.dme_set_attr(hal, mib_sel(attr::TX_LCC_ENABLE, lane as u16), 0, 0, peer)
                .await?;
        }
        Ok(())
    }

    /// `ufshcd_link_startup()`: `DME_LINK_STARTUP` with up to
    /// [`Retries::link_startup`] retries (re-enabling the controller
    /// between attempts), twice if the device was not active, then
    /// `HCS.DP`, the LCC and lane checks, and the UECPA read that clears
    /// the LINERESET of link startup. The lists are started separately
    /// ([`make_operational`](Self::make_operational)).
    pub async fn link_startup<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<(), Error>
    where
        P: Platform<H>,
    {
        let mut again =
            !self.cfg.quirks.contains(Quirks::PERFORM_LINK_STARTUP_ONCE) && !self.device_active;
        loop {
            let mut retries = self.cfg.retries.link_startup;
            let mut ret;
            loop {
                P::train(self, hal).await?;
                if self.cfg.board.disable_host_lcc {
                    // ufs_intel_link_startup_notify(PRE_CHANGE)
                    if self
                        .dme_get(hal, attr::PA_LOCAL_TX_LCC_ENABLE)
                        .await
                        .unwrap_or(0)
                        != 0
                    {
                        let r = self.disable_tx_lcc(hal, false).await;
                        hw::ignore(hal, Wait::LccDisable, r);
                    }
                }
                ret = self
                    .uic_command(hal, UicCommand::LINK_STARTUP)
                    .await
                    .map(|_| ());
                if ret.is_ok() {
                    let hcs: Hcs = self.mmio.read(REG_CONTROLLER_STATUS);
                    if hcs.is_all_ones() {
                        return Err(Error::Gone);
                    }
                    if !hcs.is_set(Hcs::DP) {
                        log!(hal, Error, "link startup: Device not present");
                        return Err(Fault::NoDevice.into());
                    }
                    break;
                }
                if matches!(ret, Err(Error::Gone)) || retries == 0 {
                    break;
                }
                retries -= 1;
                // "reset the local Uni-Pro and try again"
                self.enable(hal).await?;
            }
            if let Err(e) = ret {
                log!(hal, Error, "link startup failed {}", e);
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
                    "lane mismatch: want {}, tx {}, rx {}",
                    want,
                    tx,
                    rx
                );
                return Err(Fault::LinkBroken.into());
            }
        }
        // "Clear UECPA once due to LINERESET has happened during LINK_STARTUP"
        P::linked(self, hal).await?;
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
    pub fn make_operational<H: Barrier + Diag + ?Sized, T: Transport, TM: Mmio, TD: DmaBuffer>(
        &mut self,
        hal: &H,
        t: &mut T,
        tasks: &mut TaskList<TM, TD>,
    ) -> Result<(), Error>
    where
        P: Host,
    {
        if tasks.has_nexus() != self.cfg.quirks.contains(Quirks::EXYNOS) {
            return Err(Invalid::Nexus.into());
        }
        crate::list::check_reach(tasks.buffer(), self.cap.is_set(Cap::S64AS))?;
        t.platform_config(self.cfg.quirks, self.platform.ice_profile())?;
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
            return Err(Error::Gone);
        }
        if !hcs.lists_ready() {
            log!(hal, Error, "Host controller not ready to process requests");
            return Err(Fault::NotReady { hcs: hcs.0 }.into());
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
            t.on_operational(hal);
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
            t.on_operational(hal);
        }
        Ok(())
    }

    // ---------------------------------------------------------------------
    // Device management requests
    // ---------------------------------------------------------------------

    /// `ufshcd_exec_dev_cmd()`: issue `upiu` (built for the
    /// device-management tag) with `data` after it from `dev` on `q`, wait
    /// `bound` for its completion, and require OCS success. On timeout the
    /// request is cleared from the controller. The response UPIU stays in
    /// `dev` for the caller to read.
    ///
    /// The thin wrapper over [`Queue::submit_dev`] / [`Queue::take_dev`];
    /// an embedder that must keep issuing I/O on `q` during a long query
    /// drives those itself (each borrows `q` for one call).
    async fn exec_dev_cmd<H, Q, D>(
        &self,
        hal: &H,
        dev: &mut DevCmdSlot<D>,
        q: &mut Q,
        build: impl FnOnce(u8) -> upiu::RequestUpiu,
        data: &[u8],
        bound: hw::Bound,
    ) -> Result<Completion, Error>
    where
        H: Hal + ?Sized,
        Q: Queue,
        D: DmaBuffer,
    {
        let request = build(q.dev_tag().0);
        if let Err(e) = q.submit_dev(hal, dev, &request, data) {
            return Err(if self.hcs_gone() {
                Error::Gone
            } else {
                e.into()
            });
        }
        let what = Wait::DeviceCommand {
            transaction_code: request[0],
        };
        match wait::until(hal, what, bound, || q.take_dev(hal, dev)).await {
            Ok(done) if done.ocs != ocs::SUCCESS => Err(Fault::Ocs { ocs: done.ocs }.into()),
            Ok(done) => Ok(done),
            Err(e) => {
                self.clear_device_command(hal, dev, q).await?;
                Err(e.into())
            }
        }
    }

    /// Clear a cancelled device command using its original queue.
    /// A successful return permits reuse of the command descriptor.
    /// On error its pending tag stays live. Retry cleanup, finish the
    /// completion, or use controller reset before any reuse. A successful
    /// clear does not establish whether the device applied a write.
    pub async fn clear_device_command<H: Hal + ?Sized, Q: Queue, D: DmaBuffer>(
        &self,
        hal: &H,
        dev: &mut DevCmdSlot<D>,
        q: &mut Q,
    ) -> Result<(), Error> {
        let Some(tag) = dev.pending() else {
            return Ok(());
        };
        if tag != q.dev_tag() {
            return Err(crate::IssueError::TagOutOfRange.into());
        }
        let t = &self.cfg.timeouts;
        if !q.try_nullify(hal, t, tag).await? {
            q.clear(hal, t, tag).await?;
        }
        dev.forget();
        Ok(())
    }

    /// `ufshcd_verify_dev_init()`: NOP OUT until a NOP IN comes back, up
    /// to [`Retries::nop_out`] times; a timeout ends the retries.
    pub async fn verify_dev_init<H, Q, D>(
        &self,
        hal: &H,
        dev: &mut DevCmdSlot<D>,
        q: &mut Q,
    ) -> Result<(), Error>
    where
        H: Hal + ?Sized,
        Q: Queue,
        D: DmaBuffer,
    {
        let mut err = Ok(());
        for _ in 0..self.cfg.retries.nop_out {
            err = self.nop_out(hal, dev, q).await;
            match err {
                // A removal is final: retrying only hides it.
                Ok(()) | Err(Error::Timeout { .. } | Error::Gone) => break,
                Err(_) => {}
            }
        }
        if let Err(e) = err {
            log!(hal, Error, "NOP OUT failed {}", e);
        }
        err
    }

    /// One NOP OUT / NOP IN exchange.
    pub async fn nop_out<H, Q, D>(
        &self,
        hal: &H,
        dev: &mut DevCmdSlot<D>,
        q: &mut Q,
    ) -> Result<(), Error>
    where
        H: Hal + ?Sized,
        Q: Queue,
        D: DmaBuffer,
    {
        let c = self
            .exec_dev_cmd(hal, dev, q, upiu::nop_out, &[], self.cfg.timeouts.nop_out)
            .await?;
        if c.header.transaction_code != trans::NOP_IN {
            return Err(Fault::UnexpectedResponse {
                transaction_code: c.header.transaction_code,
            }
            .into());
        }
        Ok(())
    }

    /// One query request (`ufshcd_exec_dev_cmd(DEV_CMD_TYPE_QUERY)` +
    /// `ufshcd_dev_cmd_completion()` + `ufshcd_copy_query_response()`).
    /// `data_out` follows the UPIU (WRITE DESCRIPTOR); for READ DESCRIPTOR
    /// the descriptor is copied into `data_in` (at most `req.length`
    /// bytes, which must be no more than `data_in.len()`). Returns the
    /// response's query fields.
    #[allow(clippy::too_many_arguments)]
    pub async fn query<H, Q, D>(
        &self,
        hal: &H,
        dev: &mut DevCmdSlot<D>,
        q: &mut Q,
        req: Query,
        data_out: &[u8],
        data_in: Option<&mut [u8]>,
    ) -> Result<Query, Error>
    where
        H: Hal + ?Sized,
        Q: Queue,
        D: DmaBuffer,
    {
        let function = query_function::for_opcode(req.opcode);
        let c = self
            .exec_dev_cmd(
                hal,
                dev,
                q,
                |tag| upiu::query_request(tag, function, &req),
                data_out,
                self.cfg.timeouts.query,
            )
            .await?;
        let b = query_reply(hal, dev, req, c)?;
        let rsp = Query::read(&b[..], 0);
        if req.opcode == query_opcode::READ_DESC
            && let Some(buf) = data_in
        {
            if rsp.length != c.header.data_segment_length {
                return Err(Fault::QueryEcho.into());
            }
            let resp_len = usize::from(c.header.data_segment_length);
            let buf_len = usize::from(req.length).min(buf.len());
            if resp_len > buf_len {
                log!(
                    hal,
                    Warn,
                    "rsp size {} is bigger than buffer size {}",
                    resp_len,
                    buf_len
                );
                return Err(Invalid::DescriptorLength(resp_len).into());
            }
            dev.read_response(upiu::GENERAL_UPIU_REQUEST_SIZE, &mut buf[..resp_len]);
        }
        Ok(rsp)
    }

    /// `ufshcd_query_flag()`: read, set, clear or toggle a flag. Returns
    /// the flag value the device reports.
    #[allow(clippy::too_many_arguments)]
    pub async fn query_flag<H, Q, D>(
        &self,
        hal: &H,
        dev: &mut DevCmdSlot<D>,
        q: &mut Q,
        opcode: u8,
        idn: u8,
        index: u8,
    ) -> Result<bool, Error>
    where
        H: Hal + ?Sized,
        Q: Queue,
        D: DmaBuffer,
    {
        let req = Query {
            opcode,
            idn,
            index,
            ..Query::default()
        };
        let r = self.query(hal, dev, q, req, &[], None).await?;
        Ok(desc::flag_value(r.value))
    }

    /// `ufshcd_query_flag_retry()`: up to [`Retries::query`] attempts,
    /// stopping on `INVALID_IDN`.
    #[allow(clippy::too_many_arguments)]
    pub async fn query_flag_retry<H, Q, D>(
        &self,
        hal: &H,
        dev: &mut DevCmdSlot<D>,
        q: &mut Q,
        opcode: u8,
        idn: u8,
        index: u8,
    ) -> Result<bool, Error>
    where
        H: Hal + ?Sized,
        Q: Queue,
        D: DmaBuffer,
    {
        let mut r = Err(Fault::Busy.into());
        for _ in 0..self.cfg.retries.query {
            r = self.query_flag(hal, dev, q, opcode, idn, index).await;
            match &r {
                Ok(_) => break,
                Err(e)
                    if matches!(e, Error::Gone)
                        || dev.pending().is_some()
                        || is_query_unsupported(e) =>
                {
                    return r;
                }
                Err(_) => {}
            }
        }
        if let Err(e) = &r {
            log!(
                hal,
                Error,
                "query flag, opcode {}, idn {}, failed: {}",
                opcode,
                idn,
                e
            );
        }
        r
    }

    /// `ufshcd_query_attr()`: read or write an attribute; returns the value
    /// the device reports.
    #[allow(clippy::too_many_arguments)]
    pub async fn query_attr<H, Q, D>(
        &self,
        hal: &H,
        dev: &mut DevCmdSlot<D>,
        q: &mut Q,
        opcode: u8,
        attr: Idn,
        value: u32,
    ) -> Result<u32, Error>
    where
        H: Hal + ?Sized,
        Q: Queue,
        D: DmaBuffer,
    {
        let req = Query {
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
        };
        let r = self.query(hal, dev, q, req, &[], None).await?;
        Ok(r.value)
    }

    /// UFS 4.0 quad-word attribute operation. `None` reads, `Some`
    /// writes. The caller checks support in the device descriptor.
    /// No implicit retry is made for a write with uncertain delivery.
    pub async fn query_attr_qword<H: Hal + ?Sized, Q: Queue, D: DmaBuffer>(
        &self,
        hal: &H,
        dev: &mut DevCmdSlot<D>,
        q: &mut Q,
        attr: Idn,
        value: Option<u64>,
    ) -> Result<u64, Error> {
        let req = Query {
            opcode: if value.is_some() {
                query_opcode::WRITE_ATTR
            } else {
                query_opcode::READ_ATTR
            },
            idn: attr.idn,
            index: attr.index,
            selector: attr.selector,
            length: 0,
            value: 0,
        };
        let c = self
            .exec_dev_cmd(
                hal,
                dev,
                q,
                |tag| upiu::query_qword(tag, &req, value.unwrap_or(0)),
                &[],
                self.cfg.timeouts.query,
            )
            .await?;
        let b = query_reply(hal, dev, req, c)?;
        Ok(upiu::qword_value(&b))
    }

    /// `ufshcd_query_attr_retry()`.
    #[allow(clippy::too_many_arguments)]
    pub async fn query_attr_retry<H, Q, D>(
        &self,
        hal: &H,
        dev: &mut DevCmdSlot<D>,
        q: &mut Q,
        opcode: u8,
        attr: Idn,
        value: u32,
    ) -> Result<u32, Error>
    where
        H: Hal + ?Sized,
        Q: Queue,
        D: DmaBuffer,
    {
        let mut r = Err(Fault::Busy.into());
        for _ in 0..self.cfg.retries.query {
            r = self.query_attr(hal, dev, q, opcode, attr, value).await;
            match &r {
                Ok(_) => break,
                Err(e)
                    if matches!(e, Error::Gone)
                        || dev.pending().is_some()
                        || is_query_unsupported(e) =>
                {
                    return r;
                }
                Err(_) => {}
            }
        }
        r
    }

    /// `ufshcd_query_descriptor_retry(READ_DESC)`: read descriptor `idn`
    /// (`index`, `selector`) into `buf` (2..=255 bytes; the length asked
    /// for is `buf.len()`). Retries timeouts and OCS errors up to
    /// [`Retries::query`] times. Returns the length field of the response.
    #[allow(clippy::too_many_arguments)]
    pub async fn read_descriptor<H, Q, D>(
        &self,
        hal: &H,
        dev: &mut DevCmdSlot<D>,
        q: &mut Q,
        idn: u8,
        index: u8,
        selector: u8,
        buf: &mut [u8],
    ) -> Result<usize, Error>
    where
        H: Hal + ?Sized,
        Q: Queue,
        D: DmaBuffer,
    {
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
        let mut r = Err(Fault::Busy.into());
        for _ in 0..self.cfg.retries.query {
            r = self.query(hal, dev, q, req, &[], Some(&mut *buf)).await;
            if dev.pending().is_some() || !r.as_ref().is_err_and(retry_descriptor) {
                break;
            }
        }
        r.map(|rsp| usize::from(rsp.length))
    }

    /// `ufshcd_query_descriptor_retry(WRITE_DESC)`: write `data` as
    /// descriptor `idn`.
    #[allow(clippy::too_many_arguments)]
    pub async fn write_descriptor<H, Q, D>(
        &self,
        hal: &H,
        dev: &mut DevCmdSlot<D>,
        q: &mut Q,
        idn: u8,
        index: u8,
        selector: u8,
        data: &[u8],
    ) -> Result<(), Error>
    where
        H: Hal + ?Sized,
        Q: Queue,
        D: DmaBuffer,
    {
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
        let mut r = Err(Fault::Busy.into());
        for _ in 0..self.cfg.retries.query {
            r = self.query(hal, dev, q, req, data, None).await.map(drop);
            if dev.pending().is_some() || !r.as_ref().is_err_and(retry_descriptor) {
                break;
            }
        }
        r
    }

    /// The device descriptor (`ufshcd_read_desc_param(QUERY_DESC_IDN_DEVICE)`).
    pub async fn read_device_desc<H, Q, D>(
        &self,
        hal: &H,
        dev: &mut DevCmdSlot<D>,
        q: &mut Q,
    ) -> Result<DeviceDesc, Error>
    where
        H: Hal + ?Sized,
        Q: Queue,
        D: DmaBuffer,
    {
        let mut b = [0u8; QUERY_DESC_MAX_SIZE];
        let n = self
            .read_descriptor(hal, dev, q, desc_idn::DEVICE, 0, 0, &mut b)
            .await?;
        let data = desc::complete(&b[..n], desc_idn::DEVICE)?;
        Ok(DeviceDesc::parse(data)?)
    }

    /// The geometry descriptor.
    pub async fn read_geometry_desc<H, Q, D>(
        &self,
        hal: &H,
        dev: &mut DevCmdSlot<D>,
        q: &mut Q,
    ) -> Result<GeometryDesc, Error>
    where
        H: Hal + ?Sized,
        Q: Queue,
        D: DmaBuffer,
    {
        let mut b = [0u8; QUERY_DESC_MAX_SIZE];
        let n = self
            .read_descriptor(hal, dev, q, desc_idn::GEOMETRY, 0, 0, &mut b)
            .await?;
        let data = desc::complete(&b[..n], desc_idn::GEOMETRY)?;
        Ok(GeometryDesc::parse(data)?)
    }

    /// The unit descriptor of `lun`.
    pub async fn read_unit_desc<H, Q, D>(
        &self,
        hal: &H,
        dev: &mut DevCmdSlot<D>,
        q: &mut Q,
        lun: u8,
    ) -> Result<UnitDesc, Error>
    where
        H: Hal + ?Sized,
        Q: Queue,
        D: DmaBuffer,
    {
        let mut b = [0u8; QUERY_DESC_MAX_SIZE];
        let n = self
            .read_descriptor(hal, dev, q, desc_idn::UNIT, lun, 0, &mut b)
            .await?;
        let data = desc::complete(&b[..n], desc_idn::UNIT)?;
        let unit = UnitDesc::parse(data)?;
        if unit.lu_enable != 0 && unit.unit_index != lun {
            return Err(Fault::QueryEcho.into());
        }
        Ok(unit)
    }

    /// String descriptor `index` as ASCII into `dst`
    /// (`ufshcd_read_string_desc(SD_ASCII_STD)`). Returns the bytes
    /// written.
    pub async fn read_string<H, Q, D>(
        &self,
        hal: &H,
        dev: &mut DevCmdSlot<D>,
        q: &mut Q,
        index: u8,
        dst: &mut [u8],
    ) -> Result<usize, Error>
    where
        H: Hal + ?Sized,
        Q: Queue,
        D: DmaBuffer,
    {
        let mut b = [0u8; QUERY_DESC_MAX_SIZE];
        let n = self
            .read_descriptor(hal, dev, q, desc_idn::STRING, index, 0, &mut b)
            .await?;
        let data = desc::complete(&b[..n], desc_idn::STRING)?;
        Ok(desc::string_ascii(data, dst)?)
    }

    /// `ufshcd_complete_dev_init()`: set `fDeviceInit`, then read it every
    /// `fdeviceinit.poll` until the device clears it, for at most
    /// `fdeviceinit.limit`. (Each read is itself a query, so this is the
    /// one wait that is not a `hw::wait` call: its probe is `async`.)
    pub async fn complete_dev_init<H, Q, D>(
        &self,
        hal: &H,
        dev: &mut DevCmdSlot<D>,
        q: &mut Q,
    ) -> Result<(), Error>
    where
        H: Hal + ?Sized,
        Q: Queue,
        D: DmaBuffer,
    {
        let bound = self.cfg.timeouts.fdeviceinit;
        if let Err(e) = self
            .query_flag_retry(
                hal,
                dev,
                q,
                query_opcode::SET_FLAG,
                flag_idn::FDEVICEINIT,
                0,
            )
            .await
        {
            log!(hal, Error, "setting fDeviceInit flag failed: {}", e);
            return Err(e);
        }
        // linux: the do { READ_FLAG; if (!flag_res) break; usleep } while
        // loop, paced by `wait::Paced` so it reports one wait event. A
        // vanished device ends it at once.
        let mut w = wait::Paced::start(hal, Wait::DeviceInit, bound);
        let mut last;
        loop {
            last = self
                .query_flag(
                    hal,
                    dev,
                    q,
                    query_opcode::READ_FLAG,
                    flag_idn::FDEVICEINIT,
                    0,
                )
                .await;
            match last {
                Ok(false) => {
                    w.ready(());
                    break;
                }
                Err(Error::Gone) => break,
                _ => {}
            }
            if w.not_yet(u64::from(matches!(last, Ok(true))))
                .await
                .is_err()
            {
                break;
            }
        }
        match last {
            Ok(false) => Ok(()),
            Ok(true) => {
                log!(hal, Error, "fDeviceInit was not cleared by the device");
                Err(Fault::DeviceInitPending.into())
            }
            Err(e) => {
                log!(hal, Error, "reading fDeviceInit flag failed: {}", e);
                Err(e)
            }
        }
    }

    /// `ufshcd_device_params_init()`: geometry, device descriptor, product
    /// name, device quirks (`ufs_fixup_device_setup()`), `fPowerOnWPEn`,
    /// and the maximum power mode (`ufshcd_get_max_pwr_mode()`, whose
    /// failure Linux only logs).
    pub async fn read_device_info<H, Q, D>(
        &mut self,
        hal: &H,
        dev: &mut DevCmdSlot<D>,
        q: &mut Q,
    ) -> Result<DeviceInfo, Error>
    where
        P: Host,
        H: Hal + ?Sized,
        Q: Queue,
        D: DmaBuffer,
    {
        let geometry = self.read_geometry_desc(hal, dev, q).await?;
        let device = self.read_device_desc(hal, dev, q).await?;
        let mut model = [0u8; 32];
        let model_len = self
            .read_string(hal, dev, q, device.product_name, &mut model)
            .await?;
        let name = &model[..model_len];
        let quirks = self.platform.fixups(
            device.manufacturer_id,
            name,
            dev_quirks(device.manufacturer_id, name),
        );
        self.dev_quirks = quirks;
        // linux: ufshcd_get_ref_clk_gating_wait(). Reserve the full
        // 255 µs on a UFS 3.x or newer device that omits the attribute.
        if P::GATES_REFERENCE && device.spec_version >= 0x300 {
            let id = Idn::new(desc::attr_idn::REF_CLK_GATING_WAIT_TIME);
            self.ref_gate_wait_us = match self
                .query_attr_retry(hal, dev, q, query_opcode::READ_ATTR, id, 0)
                .await
            {
                Ok(n @ 1..=255) => n as u8,
                Ok(_) => u8::MAX,
                Err(Error::Gone) => return Err(Error::Gone),
                Err(e) => {
                    hw::ignore(hal, Wait::ReferenceGating, Err::<(), _>(e));
                    u8::MAX
                }
            };
        }
        let power_on_wp = self
            .query_flag_retry(
                hal,
                dev,
                q,
                query_opcode::READ_FLAG,
                flag_idn::PWR_ON_WPE,
                0,
            )
            .await
            // Linux treats a failed read as "not set"; a device that left the
            // bus is not a device without write protection.
            .or_else(|e| if e == Error::Gone { Err(e) } else { Ok(false) })?;
        match self.get_max_pwr_mode(hal).await {
            Ok(m) => self.max_pwr_info = Some(m),
            // Linux only logs this; a removal still ends the bring-up.
            Err(Error::Gone) => return Err(Error::Gone),
            Err(e) => log!(hal, Error, "Failed getting max supported power mode: {}", e),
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
    pub async fn get_max_pwr_mode<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
    ) -> Result<PaLayerAttr, Error> {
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
    pub async fn config_pwr_mode<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        p: &PaLayerAttr,
        force: bool,
    ) -> Result<(), Error>
    where
        P: Platform<H>,
    {
        let requested = match self.platform.limits() {
            Some(limits) => limits.negotiate(*p)?,
            None => *p,
        };
        let p = &requested;
        if !force && *p == self.pwr_info {
            return Ok(());
        }
        P::prepare_mode(self, hal, *p).await?;
        let (sets, n) = p.dme_sets(
            self.cfg
                .quirks
                .contains(Quirks::SKIP_DEF_UNIPRO_TIMEOUT_SETTING),
        );
        for (a, v) in &sets[..n] {
            // linux: ufshcd_change_power_mode() ignores each of these.
            let r = self.dme_set(hal, *a, *v).await;
            hw::ignore(hal, Wait::DmeSet, r);
        }
        if self.cfg.quirks.contains(Quirks::BROKEN_PA_RXHSUNTERMCAP) {
            self.dme_set_attr(hal, mib_sel(attr::PA_RXHSUNTERMCAP, 0), 0, 1, false)
                .await?;
        }
        let cmd = UicCommand::dme_set(mib(attr::PA_PWRMODE), 0, p.pwr_mode(), false);
        self.uic_pwr_ctrl(hal, cmd).await?;
        if let Err(e) = P::finish_mode(self, hal, *p).await {
            // PA_PWRMODE changed on the wire but the PHY failed to lock.
            self.link = LinkState::Broken;
            self.errors.link_broken = true;
            self.enter(hal, State::EhScheduledFatal);
            return Err(e);
        }
        self.pwr_info = *p;
        Ok(())
    }

    /// `ufshcd_device_init()` from the NOP OUT on, plus
    /// `ufshcd_post_device_init()`: verify the device's UTP layer, finish
    /// its initialisation (`fDeviceInit`), read its descriptors when
    /// `read_info` (first probe), and gear up. Returns what was read.
    pub async fn init_device<H, Q, D>(
        &mut self,
        hal: &H,
        dev: &mut DevCmdSlot<D>,
        q: &mut Q,
        read_info: bool,
    ) -> Result<Option<DeviceInfo>, Error>
    where
        P: Platform<H>,
        H: Hal + ?Sized,
        Q: Queue,
        D: DmaBuffer,
    {
        self.verify_dev_init(hal, dev, q).await?;
        self.complete_dev_init(hal, dev, q).await?;
        let info = if read_info {
            Some(self.read_device_info(hal, dev, q).await?)
        } else {
            None
        };
        self.device_active = true;
        P::tune(self, hal).await?;
        if self.cfg.gear_up
            && let Some(m) = self.max_pwr_info
        {
            // linux: ufshcd_set_dev_ref_clk() before entering high speed.
            if m.any_fast()
                && let Some(want) = self.platform.reference()
            {
                let id = Idn::new(desc::attr_idn::REF_CLK_FREQ);
                if self
                    .query_attr_retry(hal, dev, q, query_opcode::READ_ATTR, id, 0)
                    .await?
                    != want
                {
                    self.query_attr_retry(hal, dev, q, query_opcode::WRITE_ATTR, id, want)
                        .await?;
                }
            }
            self.config_pwr_mode(hal, &m, false).await?;
        }
        if let Some(timer) = self.platform.idle()
            && self.cap.is_set(Cap::AUTOH8)
            && !self.cfg.quirks.contains(Quirks::BROKEN_AUTO_HIBERN8)
        {
            self.ahit = timer.raw();
            self.mmio
                .write(regs::REG_AUTO_HIBERNATE_IDLE_TIMER, self.ahit);
        }
        self.enter(hal, State::Operational);
        Ok(info)
    }

    /// The whole first bring-up (`ufshcd_init()` → `ufshcd_hba_enable()`,
    /// `ufshcd_link_startup()`, `ufshcd_make_hba_operational()`,
    /// `ufshcd_device_init()`): enable, link up, start the lists, then
    /// [`init_device`](Self::init_device) with descriptors.
    pub async fn bring_up<H, T, D, TM, TD>(
        &mut self,
        hal: &H,
        t: &mut T,
        dev: &mut DevCmdSlot<D>,
        tasks: &mut TaskList<TM, TD>,
    ) -> Result<DeviceInfo, Error>
    where
        P: Platform<H>,
        H: Hal + ?Sized,
        T: Transport,
        D: DmaBuffer,
        TM: Mmio,
        TD: DmaBuffer,
    {
        if t.is_mcq() && !self.use_mcq() {
            return Err(Unsupported::Mcq.into());
        }
        if !t.is_mcq() && !self.lsdb_supported() {
            return Err(Unsupported::LegacyDoorbell.into());
        }
        self.enter(hal, State::Reset);
        self.enable(hal).await?;
        self.link_startup(hal).await?;
        self.make_operational(hal, t, tasks)?;
        let info = self.init_device(hal, dev, t, true).await?;
        Ok(info.expect("read_info"))
    }

    // ---------------------------------------------------------------------
    // Task management
    // ---------------------------------------------------------------------

    /// `ufshcd_issue_tm_cmd()`: issue task management `function` for
    /// `lun` acting on `target` and wait `TM_CMD_TIMEOUT` for it; on a
    /// timeout the slot is cleared. Returns the service response
    /// ([`upiu::tm_response`]).
    pub async fn task_management<H, TM, TD>(
        &self,
        hal: &H,
        tasks: &mut TaskList<TM, TD>,
        lun: u8,
        target: Tag,
        function: u8,
    ) -> Result<u8, Error>
    where
        H: Hal + ?Sized,
        TM: Mmio,
        TD: DmaBuffer,
    {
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
        let what = Wait::TaskManagement { function };
        match wait::until(hal, what, t.tm_cmd, || tasks.take(hal, slot)).await {
            Ok((o, _)) if o != ocs::SUCCESS => {
                log!(hal, Error, "task management failed, ocs = {:#x}", o);
                Err(Fault::Ocs { ocs: o }.into())
            }
            Ok((_, rsp)) => Ok(rsp.service_response()),
            Err(e) => {
                tasks.clear(hal, &t, slot).await?;
                Err(e.into())
            }
        }
    }

    /// `ufshcd_eh_device_reset_handler()`'s request: LOGICAL UNIT RESET of
    /// `lun`. Returns the service response.
    pub async fn lu_reset<H, TM, TD>(
        &self,
        hal: &H,
        tasks: &mut TaskList<TM, TD>,
        lun: u8,
    ) -> Result<u8, Error>
    where
        H: Hal + ?Sized,
        TM: Mmio,
        TD: DmaBuffer,
    {
        self.task_management(hal, tasks, lun, Tag(0), tm_function::LOGICAL_RESET)
            .await
    }
}

fn query_reply<H: Diag + ?Sized, D: DmaBuffer>(
    hal: &H,
    dev: &DevCmdSlot<D>,
    req: Query,
    c: Completion,
) -> Result<upiu::RequestUpiu, Error> {
    let tc = c.header.transaction_code;
    if tc != trans::QUERY_RSP {
        log!(hal, Error, "unexpected response {:#x}", tc);
        return Err(Fault::UnexpectedResponse {
            transaction_code: tc,
        }
        .into());
    }
    if c.header.response != query_result::SUCCESS {
        if c.header.response != query_result::INVALID_IDN {
            log!(
                hal,
                Error,
                "unexpected response in Query RSP: {:#x}",
                c.header.response
            );
        }
        return Err(Fault::Query {
            opcode: req.opcode,
            idn: req.idn,
            response: c.header.response,
        }
        .into());
    }
    let mut b = [0u8; upiu::GENERAL_UPIU_REQUEST_SIZE];
    dev.read_response(0, &mut b);

    if c.tag.0 != c.header.task_tag || b[12..16] != [req.opcode, req.idn, req.index, req.selector] {
        return Err(Fault::QueryEcho.into());
    }
    Ok(b)
}

/// Does `ufshcd_query_descriptor_retry()` try again after `e`? Linux
/// stops on success, `-EINVAL` (a query response code, an unexpected
/// response, a too-long descriptor) and `-EOPNOTSUPP`; it retries
/// timeouts, OCS errors and the `-EPERM` of a REJECT UPIU.
fn retry_descriptor(e: &Error) -> bool {
    match e {
        Error::Timeout { .. } | Error::Device(Fault::Ocs { .. } | Fault::Busy) => true,
        Error::Device(Fault::UnexpectedResponse { transaction_code }) => {
            *transaction_code == trans::REJECT_UPIU
        }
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
