//! The control path: firmware bring-up, the command channel, firmware
//! pages, the device objects an Ethernet queue pair needs, teardown and
//! recovery.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | `mlx5_pci_init()` up to the first write (reads `fw_rev`) |
//! | [`Controller::enable`] | `mlx5_function_enable()`: `wait_fw_init()`, `mlx5_cmd_enable()`, `mlx5_tout_query_iseg()`, ENABLE_HCA, `mlx5_core_set_issi()`, boot pages |
//! | [`Controller::open`] | `mlx5_function_open()`: `set_hca_cap()`, init pages, INIT_HCA, `mlx5_query_hca_caps()` |
//! | [`Controller::alloc_uar`], [`start_async_events`](Controller::start_async_events), [`create_eq`](Controller::create_eq) | `mlx5_load()`: `mlx5_alloc_bfreg()`, `create_async_eqs()`, `create_comp_eq()` |
//! | [`Controller::create_eth_resources`] | `mlx5e_create_mdev_resources()`: PD, transport domain, mkey, TIS |
//! | [`create_tx_queue`](Controller::create_tx_queue), [`create_rx_queue`](Controller::create_rx_queue), [`create_tir`](Controller::create_tir) | `mlx5e_open_txqsq()`, `mlx5e_open_rq()`, `mlx5e_create_direct_tirs()` |
//! | [`Controller::teardown`] | `mlx5_function_teardown()`: TEARDOWN_HCA, `mlx5_reclaim_startup_pages()`, DISABLE_HCA |
//! | [`Controller::recover`] | `mlx5_health_try_recover()`: `mlx5_error_sw_reset()`, `mlx5_health_wait_pci_up()` |
//!
//! ## The command channel
//!
//! [`submit`](Controller::submit) puts a command in the ordinary slot and
//! rings the doorbell; [`poll_command`](Controller::poll_command) reports
//! its result once the firmware hands the entry back. Neither waits.
//! [`service`](Controller::service) drains the async EQ and moves the
//! outstanding page request one step (a MANAGE_PAGES in the page slot);
//! it never waits either. [`exec`](Controller::exec) is the `async`
//! convenience over all three: submit, then poll under
//! [`Timeouts::cmd`] while servicing pages (the firmware may hold a
//! command until it gets them) and checking every
//! [`Timeouts::fatal_check`] that the device is still there. Commands are
//! polled, as Linux does until its command EQ exists
//! (`CMD_MODE_POLLING`); the interrupt only shortens the wait.

use core::time::Duration;

use hw::time::{ms, s, us};
use hw::wait::Paced;
use hw::{
    Barrier, Bound, BusAddr, Diag, DmaBuffer, Fence, Hal, Kind, Mmio, PciKey, lifecycle, log, wait,
};

use crate::cmdq::{CmdQueue, Inflight, Slot};
use crate::eq::Eq;
use crate::error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use crate::health::{HealthInfo, HealthMonitor, Sensor};
use crate::pages::{OPTIMAL_RECLAIM, PagePool, PageWork, chunk};
use crate::quirks::{self, Board, Quirks};
use crate::regs::{
    Be, CMD_EXEC_TO, CMD_IF_REV, CMD_Q_INIT_TO, CMDIF_REV_FW_SUB, CMDQ_ADDR_H, CMDQ_ADDR_L_SZ,
    CmdifRev, CmdqAddrLSz, FW_REV, FwRev, HEALTH_FW_VER, INITIALIZING, Initializing, health_synd,
    iseg_timeout_ms, nic_interface,
};
use crate::rx::RxQueue;
use crate::tx::TxQueue;
use crate::wire::caps::{EthCaps, HcaCaps, HostCaps, apply_linux_edits};
use crate::wire::cmd::{CmdStatus, Delivery};
use crate::wire::commands::{
    AllocPd, AllocTransportDomain, AllocUar, CapMode, Command, CreateCq, CreateEq, CreateMkeyPa,
    CreateRq, CreateSq, CreateTir, CreateTis, DeallocPd, DeallocTransportDomain, DeallocUar,
    DestroyCq, DestroyEq, DestroyMkey, DestroyRq, DestroySq, DestroyTir, DestroyTis, DisableHca,
    EnableHca, InitHca, ManagePages, ModifyRq, ModifySq, NicVport, PageKind, PageOp, QueryEthCaps,
    QueryGeneralCaps, QueryIssi, QueryNicVportContext, QueryPages, QueryVportState, SetHcaCap,
    SetIssi, TeardownHca, VportState, WqParams, read_status,
};
use crate::wire::eqe::{Event, event_type};
use crate::wire::ifc::{eth_cap, hca_cap, manage_pages, rqc, sqc, teardown_hca};
use crate::wire::prm::{get_u64_at, set_u64_at};
use crate::wire::reg::{Dtor, QueryDtor, SetHostEndianness, host_endianness};
use crate::wire::wqe::{RECV_WQE_SHIFT, SEND_WQE_SHIFT};

/// Every bound and interval of the control path, with Linux's values
/// (`lib/tout.c` `tout_def_sw_val[]`). The two the firmware may
/// override from the initialization segment (`FW_INIT`, `CMD`) are
/// replaced by [`iseg_bound`] at [`Controller::enable`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `initializing` to clear before the command queue is programmed:
    /// `MLX5_TO_FW_PRE_INIT_TIMEOUT_MS` (120 s), looked at every
    /// `MLX5_TO_FW_PRE_INIT_WAIT_MS` (2 ms).
    pub fw_pre_init: Bound,
    /// `initializing` to clear after it: `MLX5_TO_FW_INIT_MS` (2 s),
    /// every 2 ms.
    pub fw_init: Bound,
    /// A command's ownership bit: `MLX5_TO_CMD_MS` + 1 s
    /// (`poll_timeout()`), polled every 10 µs (Linux spins with
    /// `cond_resched()`; a caller with the async interrupt wakes the
    /// wait earlier).
    pub cmd: Bound,
    /// How often a command wait reads `cmdq_addr_l_sz` to notice a
    /// vanished device or a NIC interface the firmware took back before
    /// the full timeout. Not Linux's, which learns it from the health
    /// timer.
    pub fatal_check: Duration,
    /// The firmware returning pages at teardown without progress:
    /// `MLX5_TO_RECLAIM_PAGES_MS` (5 s), retried every 1 ms.
    pub reclaim: Bound,
    /// `nic_interface` reading DISABLED after a software reset:
    /// `MLX5_TO_PCI_TOGGLE_MS` (2 s), every 20 ms (`msleep(20)`).
    pub pci_toggle: Bound,
    /// The health buffer reading something other than all ones:
    /// `MLX5_TO_FW_RESET_MS` (60 s), every 100 ms (`msleep(100)`).
    pub fw_reset: Bound,
    /// Between health polls: `MLX5_TO_HEALTH_POLL_INTERVAL_MS` (2 s).
    pub health_poll: Duration,
}

impl Timeouts {
    /// Linux's values.
    pub const LINUX: Self = Self {
        fw_pre_init: Bound::new(s(120), ms(2)),
        fw_init: Bound::new(s(2), ms(2)),
        cmd: Bound::new(s(61), us(10)),
        fatal_check: ms(10),
        reclaim: Bound::new(s(5), ms(1)),
        pci_toggle: Bound::new(s(2), ms(20)),
        fw_reset: Bound::new(s(60), ms(100)),
        health_poll: s(2),
    };
}

/// A bound the initialization segment may override: `word` is
/// `cmd_q_init_to` or `cmd_exec_to`; zero keeps `b`, anything else is
/// converted (`mlx5_tout_query_iseg()`) and `extra` added (Linux polls a
/// command for `CMD + 1000` ms).
#[must_use]
pub const fn iseg_bound(b: Bound, word: u32, extra: Duration) -> Bound {
    if word == 0 || word == u32::MAX {
        b
    } else {
        let limit = Duration::from_millis(iseg_timeout_ms(word));
        Bound::new(
            Duration::from_nanos((limit.as_nanos() as u64).saturating_add(extra.as_nanos() as u64)),
            b.poll,
        )
    }
}

/// The timeouts after the firmware's DTOR register (`tout_query_dtor()`):
/// every field the firmware sets replaces the limit of the bound it
/// names (the poll interval stays); `fw_reset` gets the PCIe toggle
/// added, as Linux adds it.
#[must_use]
pub const fn apply_dtor(mut t: Timeouts, d: &Dtor) -> Timeouts {
    if d.pcie_toggle_ms != 0 {
        t.pci_toggle = Bound::new(Duration::from_millis(d.pcie_toggle_ms), t.pci_toggle.poll);
    }
    if d.fw_reset_ms != 0 {
        t.fw_reset = Bound::new(
            Duration::from_millis(d.fw_reset_ms.saturating_add(d.pcie_toggle_ms)),
            t.fw_reset.poll,
        );
    }
    if d.health_poll_ms != 0 {
        t.health_poll = Duration::from_millis(d.health_poll_ms);
    }
    if d.reclaim_pages_ms != 0 {
        t.reclaim = Bound::new(Duration::from_millis(d.reclaim_pages_ms), t.reclaim.poll);
    }
    t
}

/// The largest LSO send Linux makes (`GSO_MAX_SIZE`).
pub const GSO_MAX_SIZE: u32 = 65536;

/// What to do on a fatal health sensor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Recovery {
    /// Linux's ladder: on `FW_SYND_RFR` with `fw_reset_supported`, reset
    /// the firmware through `nic_interface`, wait for the NIC interface to
    /// disable and PCI reads to work, then the caller reloads.
    Linux,
    /// Never issue the firmware reset (another function owns it: Linux
    /// takes the VSC semaphore first, `lock_sem_sw_reset()`); only wait.
    NoSoftwareReset,
}

/// Caller configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The `mlx5_core_pci_table` row.
    pub board: Board,
    /// Its flags.
    pub quirks: Quirks,
    /// What `handle_hca_cap()` needs to know about the host (`PAGE_SHIFT`,
    /// `cache_line_size()`, the profile's `log_max_qp`).
    pub host: HostCaps,
    /// INIT_HCA `sw_owner_id` (Linux generates one random id per boot,
    /// `sw_owner_id` in `main.c`), written when the device takes one.
    pub sw_owner_id: [u32; 4],
    /// The recovery policy.
    pub recovery: Recovery,
    /// Bounds.
    pub timeouts: Timeouts,
}

impl Config {
    /// Linux's defaults for a function `mlx5_core_pci_table` binds:
    /// 4 KiB pages, 64-byte cache lines, profile 2's `log_max_qp` 18,
    /// [`Timeouts::LINUX`]. `None` for any other function.
    #[must_use]
    pub fn for_pci(key: PciKey) -> Option<Self> {
        let board = quirks::board_for(key)?;
        Some(Self {
            board,
            quirks: board.quirks,
            host: HostCaps {
                page_shift: 12,
                cache_line: 64,
                log_max_qp: 18,
            },
            sw_owner_id: [0; 4],
            recovery: Recovery::Linux,
            timeouts: Timeouts::LINUX,
        })
    }
}

/// Where the device is in its life.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Attached (or recovered): only read.
    New,
    /// The command interface is up, the HCA enabled, the ISSI set and the
    /// boot pages given.
    Enabled,
    /// Capabilities set, init pages given, INIT_HCA done: objects can be
    /// created.
    Initialized,
    /// A recovery is resetting the firmware.
    Resetting,
    /// TEARDOWN_HCA and DISABLE_HCA done, pages reclaimed.
    TornDown,
    /// A wait timed out, the device vanished or the firmware took the
    /// interface back: [`Controller::recover`] or give up.
    Failed,
}

hw::staged! {
    State {
        New => Attached,
        Enabled => Handoff,
        Initialized => Configured,
        Resetting => Reset,
        TornDown => Stopped,
        Failed => Failed,
    }
}

/// The firmware's version (`fw_rev_maj`/`_min`/`_sub`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FwVersion {
    /// Major.
    pub major: u16,
    /// Minor.
    pub minor: u16,
    /// Sub-minor.
    pub subminor: u16,
}

/// What the driver learned from the device at run time.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Detected {
    /// Firmware version.
    pub fw: FwVersion,
    /// `log_cmdq_size`.
    pub log_cmdq_size: u8,
    /// `log_cmdq_stride`.
    pub log_cmdq_stride: u8,
    /// `cmd_exec_to` in milliseconds, when the firmware sets one.
    pub cmd_exec_ms: Option<u64>,
    /// `cmd_q_init_to` in milliseconds, when the firmware sets one.
    pub fw_init_ms: Option<u64>,
    /// `embedded_cpu` (`mlx5_read_embedded_cpu()`).
    pub embedded_cpu: bool,
    /// The firmware can be reset through `nic_interface`.
    pub fw_reset_supported: bool,
    /// The ISSI in use.
    pub issi: u16,
    /// Pages QUERY_PAGES asked for at boot and at init.
    pub boot_pages: i32,
    /// See [`boot_pages`](Self::boot_pages).
    pub init_pages: i32,
    /// The DTOR register (`mlx5_tout_query_dtor()`), when the firmware
    /// advertises timeouts.
    pub dtor: Option<Dtor>,
}

/// The objects every Ethernet queue of a function shares
/// (`mlx5e_create_mdev_resources()`): plain numbers, destroyed with
/// [`Controller::destroy_eth_resources`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EthResources {
    /// Protection domain.
    pub pd: u32,
    /// Transport domain.
    pub td: u32,
    /// The physical-address memory key (`mkey_index << 8`), every data
    /// segment's `lkey`.
    pub mkey: u32,
    /// The transport interface send of traffic class 0.
    pub tisn: u32,
}

/// The event mask of the async EQ: Linux's `MLX5_ASYNC_EVENT_MASK`, plus
/// page requests (Linux's separate pages EQ) and vport changes for a vport
/// group manager (`gather_async_events_mask()`). Commands are polled, so
/// no command EQ.
#[must_use]
pub const fn async_event_mask(caps: &HcaCaps) -> u64 {
    let mut m: u64 = (1 << 0x01) // PATH_MIG
        | (1 << 0x02) // COMM_EST
        | (1 << 0x03) // SQ_DRAINED
        | (1 << event_type::CQ_ERROR)
        | (1 << event_type::WQ_CATAS_ERROR)
        | (1 << 0x07) // PATH_MIG_FAILED
        | (1 << 0x10) // WQ_INVAL_REQ_ERROR
        | (1 << 0x11) // WQ_ACCESS_ERROR
        | (1 << event_type::PORT_CHANGE)
        | (1 << 0x12) // SRQ_CATAS_ERROR
        | (1 << 0x13) // SRQ_LAST_WQE
        | (1 << 0x14); // SRQ_RQ_LIMIT
    if caps.vport_group_manager {
        m |= 1 << event_type::NIC_VPORT_CHANGE;
    }
    if !caps.page_request_disable {
        m |= 1 << event_type::PAGE_REQUEST;
    }
    m
}

/// Events the async EQ delivered that are the caller's (port changes,
/// CQ and WQ errors), oldest first; page requests and command
/// completions the controller handles itself.
#[derive(Debug, Clone, Copy)]
struct Events {
    buf: [Event; 8],
    head: usize,
    len: usize,
    lost: u32,
}

impl Events {
    const EMPTY: Event = Event::Other {
        event_type: 0,
        sub_type: 0,
    };
    const fn new() -> Self {
        Self {
            buf: [Self::EMPTY; 8],
            head: 0,
            len: 0,
            lost: 0,
        }
    }
    fn push(&mut self, e: Event) {
        if self.len == self.buf.len() {
            self.lost = self.lost.saturating_add(1);
            return;
        }
        self.buf[(self.head + self.len) % self.buf.len()] = e;
        self.len += 1;
    }
    fn pop(&mut self) -> Option<Event> {
        if self.len == 0 {
            return None;
        }
        let e = self.buf[self.head];
        self.head = (self.head + 1) % self.buf.len();
        self.len -= 1;
        Some(e)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct PageCmd {
    op: PageOp,
    n: u32,
}

/// The device: its registers, command queue, firmware pages, async EQ
/// and lifecycle.
///
/// Generic over BAR0 (`M`), the memory of the command queue, mailboxes
/// and async EQ (`D`), and the firmware page pool (`P`). See the
/// [crate docs](crate) for the ownership and concurrency contract.
pub struct Controller<M, D, P> {
    regs: M,
    cfg: Config,
    cmd: CmdQueue<D>,
    pool: P,
    state: State,
    detected: Detected,
    cmd_bound: Bound,
    tout: Timeouts,
    caps: Option<HcaCaps>,
    eth_caps: Option<EthCaps>,
    async_eq: Option<Eq<M, D>>,
    uar: Option<u32>,
    pages: PageWork,
    pages_given: u32,
    page_cmd: Option<PageCmd>,
    page_strict: bool,
    page_error: Option<Error>,
    events: Events,
}

impl<M: Mmio, D: DmaBuffer, P: PagePool> Controller<M, D, P> {
    /// Attach: read `fw_rev` (all ones: [`Error::Gone`]) and take the
    /// command queue page (4 KiB, 4 KiB aligned), the mailbox arena
    /// ([`mailbox_bytes`](crate::cmdq::mailbox_bytes)`(`[`MIN_BLOCKS_PER_SLOT`](crate::cmdq::MIN_BLOCKS_PER_SLOT)`)`
    /// or more, 1 KiB aligned) and the firmware page pool. Writes no
    /// register.
    pub fn new(regs: M, cmd_page: D, mailboxes: D, pool: P, cfg: Config) -> Result<Self> {
        let fw: Be<FwRev> = regs.read(FW_REV);
        if fw.0.is_all_ones() {
            return Err(Error::Gone);
        }
        let cmd = CmdQueue::new(cmd_page, mailboxes)?;
        if cmd.blocks_per_slot() < crate::cmdq::MIN_BLOCKS_PER_SLOT {
            return Err(Invalid::MailboxTooSmall {
                need: crate::cmdq::MIN_BLOCKS_PER_SLOT,
                have: cmd.blocks_per_slot(),
            }
            .into());
        }
        Ok(Self {
            regs,
            cfg,
            cmd,
            pool,
            state: State::New,
            detected: Detected {
                fw: FwVersion {
                    major: fw.0.get(FwRev::MAJOR) as u16,
                    minor: fw.0.get(FwRev::MINOR) as u16,
                    subminor: 0,
                },
                ..Detected::default()
            },
            cmd_bound: cfg.timeouts.cmd,
            tout: cfg.timeouts,
            caps: None,
            eth_caps: None,
            async_eq: None,
            uar: None,
            pages: PageWork::default(),
            pages_given: 0,
            page_cmd: None,
            page_strict: false,
            page_error: None,
            events: Events::new(),
        })
    }

    /// Give back the command queue page, the mailbox arena, the async EQ
    /// (if attached) and the page pool. Tear down first: an enabled HCA
    /// still owns them.
    pub fn into_parts(self) -> (D, D, Option<Eq<M, D>>, P) {
        let (page, mbox) = self.cmd.into_buffers();
        (page, mbox, self.async_eq, self.pool)
    }

    // ----------------------------------------------------------------
    // Accessors
    // ----------------------------------------------------------------

    /// Lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// What the device reported.
    #[must_use]
    pub const fn detected(&self) -> &Detected {
        &self.detected
    }
    /// The general capabilities in effect (after [`open`](Self::open)).
    #[must_use]
    pub const fn caps(&self) -> Option<&HcaCaps> {
        self.caps.as_ref()
    }
    /// The Ethernet capabilities in effect.
    #[must_use]
    pub const fn eth_caps(&self) -> Option<&EthCaps> {
        self.eth_caps.as_ref()
    }
    /// The UAR page, once allocated.
    #[must_use]
    pub const fn uar(&self) -> Option<u32> {
        self.uar
    }
    /// Pages the firmware holds.
    #[must_use]
    pub const fn pages_given(&self) -> u32 {
        self.pages_given
    }
    /// Is a page request outstanding?
    #[must_use]
    pub fn pages_pending(&self) -> bool {
        !self.pages.is_idle() || self.cmd.is_busy(Slot::Pages)
    }
    /// The page pool.
    pub fn pool(&mut self) -> &mut P {
        &mut self.pool
    }
    /// BAR0.
    pub const fn mmio(&self) -> &M {
        &self.regs
    }
    /// A second BAR0 handle for an EQ or a queue.
    pub fn mmio_handle(&self) -> M
    where
        M: Clone,
    {
        self.regs.clone()
    }
    /// The command bound in effect (`cmd_exec_to` + 1 s, or Linux's).
    #[must_use]
    pub const fn command_bound(&self) -> Bound {
        self.cmd_bound
    }
    /// The bounds in effect: [`Config::timeouts`] with what the
    /// initialization segment and DTOR replaced at [`enable`](Self::enable).
    #[must_use]
    pub const fn timeouts(&self) -> &Timeouts {
        &self.tout
    }
    /// A health monitor polling every [`Timeouts::health_poll`] in effect
    /// (`mlx5_start_health_poll()`, which Linux starts after ENABLE_HCA).
    #[must_use]
    pub const fn health_monitor(&self) -> HealthMonitor {
        HealthMonitor::new(self.tout.health_poll)
    }
    /// An event the async EQ delivered for the caller (port change, CQ
    /// or WQ error), oldest first.
    pub fn take_event(&mut self) -> Option<Event> {
        self.events.pop()
    }
    /// Events dropped because eight were already waiting.
    #[must_use]
    pub const fn events_lost(&self) -> u32 {
        self.events.lost
    }

    fn fail<H: Diag + ?Sized>(&mut self, hal: &H, e: Error) -> Error {
        lifecycle::enter(hal, &mut self.state, State::Failed);
        e
    }

    /// The device as `cmdq_addr_l_sz` sees it: all ones is gone; a NIC
    /// interface the firmware disabled or is resetting is not the driver's.
    fn alive(&self) -> Result<()> {
        let l: Be<CmdqAddrLSz> = self.regs.read(CMDQ_ADDR_L_SZ);
        if l.0.is_all_ones() {
            return Err(Error::Gone);
        }
        match l.0.get(CmdqAddrLSz::NIC_INTERFACE) {
            s @ (nic_interface::DISABLED | nic_interface::SW_RESET) => {
                Err(Fault::NicInterface { state: s as u8 }.into())
            }
            _ => Ok(()),
        }
    }

    fn fatal_or(&self, e: Error) -> Error {
        self.alive().err().unwrap_or(e)
    }

    fn require_cmd(&self) -> Result<()> {
        if self.cmd.is_configured() && self.state != State::Failed {
            Ok(())
        } else {
            Err(Invalid::NotReady { state: self.state }.into())
        }
    }

    // ----------------------------------------------------------------
    // The command channel
    // ----------------------------------------------------------------

    /// Put `cmd` in the ordinary slot and ring the doorbell. Never waits.
    pub fn submit<B: Barrier + ?Sized, C: Command>(&mut self, b: &B, cmd: &C) -> Result<()> {
        self.require_cmd()?;
        let mut m = self.cmd.prepare(
            Slot::Regular,
            C::OPCODE,
            cmd.op_mod(),
            cmd.in_len(),
            cmd.out_len(),
            C::PRESERVES_INPUT,
        )?;
        cmd.encode(&mut m);
        self.cmd.ring(b, &self.regs, Slot::Regular);
        Ok(())
    }

    /// The result of the command in the ordinary slot, once the firmware
    /// has handed it back: its output, or what failed (`Fault::Delivery`,
    /// `Fault::Command` with status and syndrome). Never waits.
    pub fn poll_command<B: Barrier + ?Sized, C: Command>(
        &mut self,
        b: &B,
        cmd: &C,
    ) -> Option<Result<C::Output>> {
        let (f, d) = self.cmd.poll(b, Slot::Regular)?;
        Some(self.finish(Slot::Regular, &f, d, cmd))
    }

    fn finish<C: Command>(
        &self,
        slot: Slot,
        f: &Inflight,
        d: Delivery,
        cmd: &C,
    ) -> Result<C::Output> {
        if !d.is_ok() {
            return Err(Fault::Delivery {
                opcode: f.opcode,
                status: d,
            }
            .into());
        }
        let out = self.cmd.outbox(slot, f);
        let (status, syndrome) = read_status(&out);
        if status != 0 {
            return Err(Fault::Command {
                opcode: f.opcode,
                status: CmdStatus(status),
                syndrome,
            }
            .into());
        }
        Ok(cmd.decode(&out))
    }

    /// Run `cmd` and wait for its result (Linux `mlx5_cmd_exec()` in
    /// polling mode). A timeout, a vanished device or a NIC interface the
    /// firmware took back leaves the device [`State::Failed`]; a status
    /// the firmware returned does not.
    pub async fn exec<H: Hal + ?Sized, C: Command>(
        &mut self,
        hal: &H,
        cmd: &C,
    ) -> Result<C::Output> {
        self.submit(hal, cmd)?;
        self.wait_command(hal, cmd).await
    }

    async fn wait_command<H: Hal + ?Sized, C: Command>(
        &mut self,
        hal: &H,
        cmd: &C,
    ) -> Result<C::Output> {
        let bound = self.cmd_bound;
        let check = self.cfg.timeouts.fatal_check;
        let mut last = hal.now();
        let r = wait::until(hal, Wait::Command { opcode: C::OPCODE }, bound, || {
            if let Some(r) = self.poll_command(hal, cmd) {
                return Some(r);
            }
            self.service(hal);
            let now = hal.now();
            if now - last >= check {
                last = now;
                if let Err(e) = self.alive() {
                    return Some(Err(e));
                }
            }
            None
        })
        .await;
        match r {
            Ok(Ok(v)) => Ok(v),
            Ok(Err(e @ (Error::Gone | Error::Device(Fault::NicInterface { .. })))) => {
                Err(self.fail(hal, e))
            }
            Ok(Err(e)) => Err(e),
            Err(w) => {
                let e = self.fatal_or(w.into());
                Err(self.fail(hal, e))
            }
        }
    }

    /// Drain the async EQ (page requests become page work, port changes
    /// and errors wait in [`take_event`](Self::take_event)) and move the
    /// page work one step: reap the MANAGE_PAGES in the page slot, or
    /// start the next one. Never waits and never logs: the async
    /// vector's handler may call it with the controller owner's exclusion.
    pub fn service<B: Barrier + ?Sized>(&mut self, b: &B) {
        if let Some(eq) = self.async_eq.as_mut()
            && eq.eqn().is_some()
        {
            let mut n = 0;
            while n < crate::eq::POLLING_BUDGET {
                let Some(e) = eq.next(b) else { break };
                n += 1;
                match e {
                    Event::PageRequest {
                        function_id,
                        npages,
                        ec_function,
                        release_all,
                    } => self
                        .pages
                        .request(function_id, npages, ec_function, release_all),
                    Event::Command { .. } => {}
                    other => self.events.push(other),
                }
            }
            if n > 0 {
                eq.update_ci(true);
            }
        }
        if self.cmd.is_busy(Slot::Pages) {
            match self.cmd.poll(b, Slot::Pages) {
                Some((f, d)) => self.finish_pages(&f, d),
                None => return,
            }
        }
        if self.pages.release_all {
            // release_all_pages(): the firmware has let go of every page
            self.pool.release_all();
            self.pages_given = 0;
            self.pages.release_all = false;
        }
        self.start_pages(b);
    }

    fn start_pages<B: Barrier + ?Sized>(&mut self, b: &B) {
        if self.cmd.is_busy(Slot::Pages) || self.require_cmd().is_err() {
            return;
        }
        let cap = self.cmd.page_capacity();
        let (op, count) = if self.pages.give > 0 {
            (PageOp::Give, chunk(self.pages.give, cap))
        } else if self.pages.take > 0 {
            (PageOp::Take, chunk(self.pages.take, cap))
        } else {
            return;
        };
        let hdr = ManagePages {
            op,
            function_id: self.pages.function_id,
            embedded_cpu: self.pages.ec_function,
            entries: count,
        };
        let Ok(mut m) = self.cmd.prepare(
            Slot::Pages,
            ManagePages::OPCODE,
            hdr.op_mod(),
            hdr.in_len(),
            hdr.out_len(),
            false,
        ) else {
            return;
        };
        hdr.encode(&mut m);
        if op == PageOp::Give {
            let mut k = 0;
            while k < count {
                let Some(page) = self.pool.take() else { break };
                set_u64_at(&mut m, manage_pages::PAS, k as usize, page.0);
                k += 1;
            }
            if k < count {
                // give_pages(): an allocation failure frees what was
                // taken and, for a firmware request, says so
                // (page_notify_fail()); at start-up it is an error.
                for i in 0..k as usize {
                    let addr = get_u64_at(&m, manage_pages::PAS, i);
                    self.pool.give_back(BusAddr(addr));
                }
                self.cmd.abandon(Slot::Pages);
                let wanted = self.pages.give;
                self.pages.give = 0;
                if self.page_strict {
                    self.page_error = Some(Fault::NoPages { wanted }.into());
                    return;
                }
                let fail = ManagePages {
                    op: PageOp::CantGive,
                    entries: 0,
                    ..hdr
                };
                let Ok(mut m) = self.cmd.prepare(
                    Slot::Pages,
                    ManagePages::OPCODE,
                    fail.op_mod(),
                    fail.in_len(),
                    fail.out_len(),
                    false,
                ) else {
                    return;
                };
                fail.encode(&mut m);
                self.cmd.ring(b, &self.regs, Slot::Pages);
                self.page_cmd = Some(PageCmd {
                    op: PageOp::CantGive,
                    n: 0,
                });
                return;
            }
        }
        self.cmd.ring(b, &self.regs, Slot::Pages);
        self.page_cmd = Some(PageCmd { op, n: count });
    }

    fn finish_pages(&mut self, flight: &Inflight, delivery: Delivery) {
        let Some(pc) = self.page_cmd.take() else {
            return;
        };
        let hdr = ManagePages {
            op: pc.op,
            function_id: 0,
            embedded_cpu: false,
            entries: pc.n,
        };
        let res = self.finish(Slot::Pages, flight, delivery, &hdr);
        match pc.op {
            PageOp::Give => match res {
                Ok(_) => {
                    self.pages_given = self.pages_given.saturating_add(pc.n);
                    self.pages.give = self.pages.give.saturating_sub(pc.n);
                }
                Err(e) => {
                    // The pages stay the host's: read them back where they
                    // were written and return them.
                    let inbox = self.cmd.inbox(Slot::Pages, flight);
                    for i in 0..pc.n as usize {
                        let addr = get_u64_at(&inbox, manage_pages::PAS, i);
                        self.pool.give_back(BusAddr(addr));
                    }
                    self.pages.give = 0;
                    // "if triggered by FW and failed by FW ignore"
                    if self.page_strict {
                        self.page_error = Some(e);
                    }
                }
            },
            PageOp::Take => match res {
                Ok(got) if got > pc.n => {
                    self.pages.take = 0;
                    self.page_error = Some(Fault::PageCount { asked: pc.n, got }.into());
                }
                Ok(got) => {
                    let out = self.cmd.outbox(Slot::Pages, flight);
                    for i in 0..got as usize {
                        let addr = get_u64_at(&out, manage_pages::PAS, i);
                        self.pool.give_back(BusAddr(addr));
                    }
                    self.pages_given = self.pages_given.saturating_sub(got);
                    self.pages.take = self.pages.take.saturating_sub(pc.n);
                }
                Err(e) => {
                    self.pages.take = 0;
                    if self.page_strict {
                        self.page_error = Some(e);
                    }
                }
            },
            PageOp::CantGive => {}
        }
    }

    /// Drive the outstanding page work to completion: what the caller
    /// runs after an async-EQ interrupt when no command is waiting (Linux
    /// `pages_work_handler()`). Firmware failures of a firmware-initiated
    /// request are ignored, as Linux ignores them.
    pub async fn settle_pages<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.settle(hal, false).await
    }

    async fn settle<H: Hal + ?Sized>(&mut self, hal: &H, strict: bool) -> Result<()> {
        self.page_strict = strict;
        self.page_error = None;
        let check = self.cfg.timeouts.fatal_check;
        let mut last = hal.now();
        let r = wait::until(hal, Wait::Pages, self.cmd_bound, || {
            self.service(hal);
            if let Some(e) = self.page_error.take() {
                return Some(Err(e));
            }
            if self.pages.is_idle() && !self.cmd.is_busy(Slot::Pages) {
                return Some(Ok(()));
            }
            let now = hal.now();
            if now - last >= check {
                last = now;
                if let Err(e) = self.alive() {
                    return Some(Err(e));
                }
            }
            None
        })
        .await;
        self.page_strict = false;
        match r {
            Ok(Ok(())) => Ok(()),
            Ok(Err(e)) if e.kind() == Kind::Gone => Err(self.fail(hal, e)),
            Ok(Err(e)) => Err(e),
            Err(w) => {
                let e = self.fatal_or(w.into());
                Err(self.fail(hal, e))
            }
        }
    }

    /// `mlx5_satisfy_startup_pages()`: ask how many pages the firmware
    /// needs at this stage and give them, every failure an error.
    async fn satisfy_startup_pages<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        kind: PageKind,
    ) -> Result<()> {
        let embedded = self.detected.embedded_cpu;
        let need = self
            .exec(
                hal,
                &QueryPages {
                    kind,
                    embedded_cpu: embedded,
                },
            )
            .await?;
        match kind {
            PageKind::Boot => self.detected.boot_pages = need.npages,
            _ => self.detected.init_pages = need.npages,
        }
        if need.npages <= 0 {
            return Ok(());
        }
        self.pages
            .request(need.function_id, need.npages, embedded, false);
        self.settle(hal, true).await
    }

    // ----------------------------------------------------------------
    // Bring-up
    // ----------------------------------------------------------------

    /// `mlx5_function_enable()`: wait for the firmware, program the
    /// command queue, enable the HCA, agree on an ISSI and give the boot
    /// pages. From [`State::New`] (attached or recovered) or
    /// [`State::TornDown`]; a failed device goes through
    /// [`recover`](Self::recover) first.
    pub async fn enable<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        if !matches!(self.state, State::New | State::TornDown) {
            return Err(Invalid::NotReady { state: self.state }.into());
        }
        let t = self.cfg.timeouts;
        let fw: Be<FwRev> = self.regs.read(FW_REV);
        let sub: Be<CmdifRev> = self.regs.read(CMDIF_REV_FW_SUB);
        if fw.0.is_all_ones() || sub.0.is_all_ones() {
            return Err(self.fail(hal, Error::Gone));
        }
        self.detected.fw = FwVersion {
            major: fw.0.get(FwRev::MAJOR) as u16,
            minor: fw.0.get(FwRev::MINOR) as u16,
            subminor: sub.0.get(CmdifRev::FW_REV_SUBMINOR) as u16,
        };
        let v = self.detected.fw;
        log!(
            hal,
            Info,
            "firmware version: {}.{}.{}",
            v.major,
            v.minor,
            v.subminor
        );
        // "wait for firmware to accept initialization segments configurations"
        if let Err(w) = wait::bit(
            hal,
            Wait::FwPreInit,
            &self.regs,
            INITIALIZING,
            Initializing::INITIALIZING,
            false,
            t.fw_pre_init,
        )
        .await
        {
            return Err(self.fail(hal, w.into()));
        }

        // mlx5_cmd_enable()
        let sub: Be<CmdifRev> = self.regs.read(CMDIF_REV_FW_SUB);
        let l: Be<CmdqAddrLSz> = self.regs.read(CMDQ_ADDR_L_SZ);
        if sub.0.is_all_ones() || l.0.is_all_ones() {
            return Err(self.fail(hal, Error::Gone));
        }
        let rev = sub.0.get(CmdifRev::CMD_INTERFACE_REV);
        if rev != CMD_IF_REV {
            return Err(Unsupported::CmdIfRev { rev }.into());
        }
        let (log_size, log_stride) = (
            l.0.get(CmdqAddrLSz::LOG_CMDQ_SIZE) as u8,
            l.0.get(CmdqAddrLSz::LOG_CMDQ_STRIDE) as u8,
        );
        self.cmd.reset();
        self.cmd.configure(log_size, log_stride)?;
        self.detected.log_cmdq_size = log_size;
        self.detected.log_cmdq_stride = log_stride;
        // The zeroed queue page is the firmware's to read from here on.
        hal.fence(Fence::DmaWrite);
        let addr = self.cmd.bus_addr().0;
        self.regs.write(CMDQ_ADDR_H, Be((addr >> 32) as u32));
        // nic_interface = FULL_DRIVER (0), the low byte read-only
        self.regs
            .write(CMDQ_ADDR_L_SZ, Be(CmdqAddrLSz(addr as u32 & !0xfff)));

        // mlx5_tout_query_iseg()
        let init_to: Be<u32> = self.regs.read(CMD_Q_INIT_TO);
        let exec_to: Be<u32> = self.regs.read(CMD_EXEC_TO);
        let mut fw_init = t.fw_init;
        self.cmd_bound = t.cmd;
        self.tout = t;
        self.detected.dtor = None;
        let tout_supported = init_to.0 != 0 && init_to.0 != u32::MAX;
        if tout_supported {
            fw_init = iseg_bound(t.fw_init, init_to.0, Duration::ZERO);
            self.cmd_bound = iseg_bound(t.cmd, exec_to.0, s(1));
            self.detected.fw_init_ms = Some(iseg_timeout_ms(init_to.0));
            self.detected.cmd_exec_ms = (exec_to.0 != 0).then(|| iseg_timeout_ms(exec_to.0));
        }
        if let Err(w) = wait::bit(
            hal,
            Wait::FwInit,
            &self.regs,
            INITIALIZING,
            Initializing::INITIALIZING,
            false,
            fw_init,
        )
        .await
        {
            return Err(self.fail(hal, w.into()));
        }
        let init: Be<Initializing> = self.regs.read(INITIALIZING);
        self.detected.embedded_cpu = init.0.is_set(Initializing::EMBEDDED_CPU);
        self.detected.fw_reset_supported = init.0.is_set(Initializing::FW_RESET_SUPPORTED);
        self.pages = PageWork::default();
        self.pages_given = 0;
        self.page_cmd = None;

        self.exec(
            hal,
            &EnableHca {
                function_id: 0,
                embedded_cpu: self.detected.embedded_cpu,
            },
        )
        .await?;
        self.set_issi(hal).await?;
        self.satisfy_startup_pages(hal, PageKind::Boot).await?;
        if tout_supported {
            // mlx5_tout_query_dtor(): "failed to read dtor" fails the load
            let d = self.exec(hal, &QueryDtor).await?;
            self.tout = apply_dtor(self.tout, &d);
            self.detected.dtor = Some(d);
        }
        lifecycle::enter(hal, &mut self.state, State::Enabled);
        Ok(())
    }

    /// `mlx5_core_set_issi()`: ISSI 1 when the firmware offers it, else 0.
    async fn set_issi<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        match self.exec(hal, &QueryIssi).await {
            Ok(issi) => {
                if issi.supported & (1 << 1) != 0 {
                    self.exec(hal, &SetIssi(1)).await?;
                    self.detected.issi = 1;
                } else if issi.supported & 1 != 0 || issi.supported == 0 {
                    self.detected.issi = 0;
                } else {
                    return Err(Unsupported::Issi {
                        supported: issi.supported,
                    }
                    .into());
                }
                Ok(())
            }
            Err(Error::Device(Fault::Command { .. })) => {
                log!(hal, Warn, "Query ISSI is not supported by FW, ISSI is 0");
                self.detected.issi = 0;
                Ok(())
            }
            Err(e) => Err(e),
        }
    }

    /// `mlx5_function_open()`: set the general capabilities Linux sets,
    /// give the init pages, INIT_HCA, and read the capabilities in effect.
    /// The Ethernet capabilities are read when the device has them.
    pub async fn open<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        if self.state != State::Enabled {
            return Err(Invalid::NotReady { state: self.state }.into());
        }
        // set_hca_ctrl(): physical functions tell the firmware the host's
        // byte order
        if !self.cfg.quirks.contains(Quirks::IS_VF) {
            self.exec(hal, &SetHostEndianness(host_endianness()))
                .await?;
        }
        // handle_hca_cap(): MAX for the limits, then CUR, whose capability
        // stays in the mailbox blocks SET_HCA_CAP sends back.
        let max = self.exec(hal, &QueryGeneralCaps(CapMode::Max)).await?;
        let cur = self.exec(hal, &QueryGeneralCaps(CapMode::Cur)).await?;
        if !cur.is_eth() {
            return Err(Unsupported::PortType {
                port_type: cur.port_type,
            }
            .into());
        }
        let set = SetHcaCap {
            cap: hca_cap::GENERAL,
        };
        self.require_cmd()?;
        let mut m = self.cmd.prepare(
            Slot::Regular,
            SetHcaCap::OPCODE,
            set.op_mod(),
            set.in_len(),
            set.out_len(),
            true,
        )?;
        apply_linux_edits(&mut m, &max, self.cfg.host);
        self.cmd.ring(hal, &self.regs, Slot::Regular);
        self.wait_command(hal, &set).await?;

        self.satisfy_startup_pages(hal, PageKind::Init).await?;
        self.exec(
            hal,
            &InitHca {
                sw_owner_id: cur.sw_owner_id.then_some(self.cfg.sw_owner_id),
            },
        )
        .await?;
        // mlx5_query_hca_caps()
        let caps = self.exec(hal, &QueryGeneralCaps(CapMode::Cur)).await?;
        self.caps = Some(caps);
        self.eth_caps = if caps.eth_net_offloads {
            Some(self.exec(hal, &QueryEthCaps(CapMode::Cur)).await?)
        } else {
            None
        };
        lifecycle::enter(hal, &mut self.state, State::Initialized);
        log!(
            hal,
            Info,
            "initialized: {} ports, log_max_cq_sz {}, log_max_wq_sz {}, {} firmware pages",
            caps.num_ports,
            caps.log_max_cq_sz,
            caps.log_max_wq_sz,
            self.pages_given
        );
        Ok(())
    }

    pub(crate) fn require_init(&self) -> Result<HcaCaps> {
        if self.state != State::Initialized {
            return Err(Invalid::NotReady { state: self.state }.into());
        }
        self.caps.ok_or(Invalid::NoCaps.into())
    }

    // ----------------------------------------------------------------
    // UAR and event queues
    // ----------------------------------------------------------------

    /// Allocate the UAR page the EQs, CQs and send doorbells use
    /// (`mlx5_alloc_bfreg()` → ALLOC_UAR).
    pub async fn alloc_uar<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<u32> {
        self.require_init()?;
        if let Some(u) = self.uar {
            return Ok(u);
        }
        let u = self.exec(hal, &AllocUar).await?;
        self.uar = Some(u);
        Ok(u)
    }

    /// Hand the controller the EQ that will carry the async events
    /// (`Eq::new(buf, ctrl.mmio_handle(), log)`; Linux sizes it for
    /// `MLX5_NUM_ASYNC_EQE` events with [`log_size_for`](crate::eq::log_size_for)).
    pub fn attach_async_eq(&mut self, eq: Eq<M, D>) {
        self.async_eq = Some(eq);
    }

    /// Take the async EQ back (after [`teardown`](Self::teardown)).
    pub fn take_async_eq(&mut self) -> Option<Eq<M, D>> {
        self.async_eq.take()
    }

    /// Create the attached async EQ on interrupt `vector` with
    /// [`async_event_mask`] and arm it (`create_async_eqs()`,
    /// `setup_async_eq()`). From here page requests are served while
    /// commands wait.
    pub async fn start_async_events<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        vector: u16,
    ) -> Result<u8> {
        let caps = self.require_init()?;
        let uar = self.uar.ok_or(Invalid::NoUar)?;
        let Some(eq) = self.async_eq.as_ref() else {
            return Err(Invalid::NotCreated.into());
        };
        let cmd = CreateEq {
            log_size: eq.log_size(),
            uar_page: uar,
            intr: vector,
            mask: [async_event_mask(&caps), 0, 0, 0],
            pas: eq.pas(),
        };
        let eqn = self.exec(hal, &cmd).await?;
        if let Some(eq) = self.async_eq.as_mut() {
            eq.activate(eqn, uar);
            // mlx5_eq_enable(): eq_update_ci(eq, 1)
            eq.update_ci(true);
        }
        Ok(eqn)
    }

    /// Create `eq` on the device as a completion EQ on interrupt `vector`
    /// and arm it (`create_comp_eq()`). The EQ then belongs to the
    /// context that handles `vector`.
    pub async fn create_eq<H, M2, D2>(
        &mut self,
        hal: &H,
        eq: &mut Eq<M2, D2>,
        vector: u16,
    ) -> Result<u8>
    where
        H: Hal + ?Sized,
        M2: Mmio,
        D2: DmaBuffer,
    {
        self.require_init()?;
        let uar = self.uar.ok_or(Invalid::NoUar)?;
        let cmd = CreateEq {
            log_size: eq.log_size(),
            uar_page: uar,
            intr: vector,
            mask: [0; 4],
            pas: eq.pas(),
        };
        let eqn = self.exec(hal, &cmd).await?;
        eq.activate(eqn, uar);
        eq.update_ci(true);
        Ok(eqn)
    }

    /// DESTROY_EQ for `eq`, which forgets its number.
    pub async fn destroy_eq<H, M2, D2>(&mut self, hal: &H, eq: &mut Eq<M2, D2>) -> Result<()>
    where
        H: Hal + ?Sized,
        M2: Mmio,
        D2: DmaBuffer,
    {
        let Some(eqn) = eq.eqn() else { return Ok(()) };
        let r = self.exec(hal, &DestroyEq(eqn)).await;
        eq.reset();
        r
    }

    // ----------------------------------------------------------------
    // Ethernet objects
    // ----------------------------------------------------------------

    /// `mlx5e_create_mdev_resources()`: a protection domain, a transport
    /// domain, a physical-address memory key and the TIS of traffic
    /// class 0. Undone in reverse on failure.
    pub async fn create_eth_resources<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<EthResources> {
        self.require_init()?;
        let pd = self.exec(hal, &AllocPd).await?;
        let td = match self.exec(hal, &AllocTransportDomain).await {
            Ok(td) => td,
            Err(e) => {
                let r = self.exec(hal, &DeallocPd(pd)).await;
                hw::ignore(
                    hal,
                    Wait::Teardown {
                        opcode: DeallocPd::OPCODE,
                    },
                    r,
                );
                return Err(e);
            }
        };
        let mkey = match self.exec(hal, &CreateMkeyPa { pd }).await {
            Ok(idx) => idx << 8,
            Err(e) => {
                self.undo_resources(hal, pd, td, None).await;
                return Err(e);
            }
        };
        let tisn = match self
            .exec(
                hal,
                &CreateTis {
                    prio: 0,
                    transport_domain: td,
                },
            )
            .await
        {
            Ok(t) => t,
            Err(e) => {
                self.undo_resources(hal, pd, td, Some(mkey)).await;
                return Err(e);
            }
        };
        Ok(EthResources { pd, td, mkey, tisn })
    }

    async fn undo_resources<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        pd: u32,
        td: u32,
        mkey: Option<u32>,
    ) {
        if let Some(k) = mkey {
            let r = self.exec(hal, &DestroyMkey(k >> 8)).await;
            hw::ignore(
                hal,
                Wait::Teardown {
                    opcode: DestroyMkey::OPCODE,
                },
                r,
            );
        }
        let r = self.exec(hal, &DeallocTransportDomain(td)).await;
        hw::ignore(
            hal,
            Wait::Teardown {
                opcode: DeallocTransportDomain::OPCODE,
            },
            r,
        );
        let r = self.exec(hal, &DeallocPd(pd)).await;
        hw::ignore(
            hal,
            Wait::Teardown {
                opcode: DeallocPd::OPCODE,
            },
            r,
        );
    }

    /// Destroy what [`create_eth_resources`](Self::create_eth_resources)
    /// made (`mlx5e_destroy_mdev_resources()`); the first failure is
    /// returned after every step was tried.
    pub async fn destroy_eth_resources<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        res: EthResources,
    ) -> Result<()> {
        let a = self.exec(hal, &DestroyTis(res.tisn)).await;
        let b = self.exec(hal, &DestroyMkey(res.mkey >> 8)).await;
        let c = self.exec(hal, &DeallocTransportDomain(res.td)).await;
        let d = self.exec(hal, &DeallocPd(res.pd)).await;
        a.and(b).and(c).and(d)
    }

    /// The send queue's `min_wqe_inline_mode`, or why this driver (which
    /// never copies headers into a WQE) cannot drive it
    /// (`mlx5_query_min_inline()`).
    async fn tx_inline_mode<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<Option<u8>> {
        let Some(eth) = self.eth_caps else {
            return Ok(None);
        };
        match u32::from(eth.wqe_inline_mode) {
            eth_cap::INLINE_MODE_L2 => Err(Unsupported::InlineMode { mode: 1 }.into()),
            eth_cap::INLINE_MODE_VPORT_CONTEXT => {
                let v = self.exec(hal, &QueryNicVportContext).await?;
                if v.min_inline_mode != 0 {
                    return Err(Unsupported::InlineMode {
                        mode: v.min_inline_mode,
                    }
                    .into());
                }
                Ok(Some(0))
            }
            _ => Ok(None),
        }
    }

    async fn create_cq_for<H: Hal + ?Sized, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        cq: &mut crate::cq::Cq<D2>,
        eqn: u8,
        uar: u32,
    ) -> Result<u32> {
        let caps = self.require_init()?;
        if cq.log_size() > caps.log_max_cq_sz {
            return Err(Invalid::QueueSize {
                log: cq.log_size(),
                max: caps.log_max_cq_sz,
            }
            .into());
        }
        let cqn = self
            .exec(
                hal,
                &CreateCq {
                    log_size: cq.log_size(),
                    uar_page: uar,
                    eqn,
                    dbr: cq.dbr(),
                    pas: cq.pas(),
                },
            )
            .await?;
        cq.activate(cqn);
        Ok(cqn)
    }

    /// `mlx5e_open_txqsq()`: CREATE_CQ on `eqn` and arm it, CREATE_SQ
    /// (state RST) on the resources' TIS, MODIFY_SQ RST → RDY
    /// (`mlx5e_create_sq_rdy()`). Undone on failure.
    pub async fn create_tx_queue<H, M2, D2>(
        &mut self,
        hal: &H,
        tx: &mut TxQueue<M2, D2>,
        res: &EthResources,
        eqn: u8,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M2: Mmio,
        D2: DmaBuffer,
    {
        let caps = self.require_init()?;
        let uar = self.uar.ok_or(Invalid::NoUar)?;
        if tx.log_size() > caps.log_max_wq_sz {
            return Err(Invalid::QueueSize {
                log: tx.log_size(),
                max: caps.log_max_wq_sz,
            }
            .into());
        }
        let min_inline_mode = self.tx_inline_mode(hal).await?;
        tx.reset();
        let cqn = self.create_cq_for(hal, &mut tx.cq, eqn, uar).await?;
        tx.uar = uar;
        tx.lkey = res.mkey;
        // LSO needs max_lso_cap ("Missing max_lso_cap capability"); Linux
        // sends at most GSO_MAX_SIZE (netif_set_tso_max_size())
        tx.max_lso = match self.eth_caps {
            Some(e) if e.max_lso > 0 => (1u32 << e.max_lso.min(31)).min(GSO_MAX_SIZE),
            _ => 0,
        };
        tx.rearm(hal);
        let create = CreateSq {
            cqn,
            tisn: res.tisn,
            min_inline_mode,
            wq: WqParams {
                pd: res.pd,
                uar_page: uar,
                log_size: tx.log_size(),
                log_stride: SEND_WQE_SHIFT as u8,
                dbr: tx.dbr(),
                pas: tx.pas(),
            },
        };
        let sqn = match self.exec(hal, &create).await {
            Ok(n) => n,
            Err(e) => {
                self.undo_cq(hal, &mut tx.cq).await;
                return Err(e);
            }
        };
        let rdy = ModifySq {
            sqn,
            from: sqc::STATE_RST,
            to: sqc::STATE_RDY,
        };
        if let Err(e) = self.exec(hal, &rdy).await {
            let r = self.exec(hal, &DestroySq(sqn)).await;
            hw::ignore(
                hal,
                Wait::Teardown {
                    opcode: DestroySq::OPCODE,
                },
                r,
            );
            self.undo_cq(hal, &mut tx.cq).await;
            return Err(e);
        }
        tx.sqn = Some(sqn);
        Ok(())
    }

    async fn undo_cq<H: Hal + ?Sized, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        cq: &mut crate::cq::Cq<D2>,
    ) {
        if let Some(cqn) = cq.cqn() {
            let r = self.exec(hal, &DestroyCq(cqn)).await;
            hw::ignore(
                hal,
                Wait::Teardown {
                    opcode: DestroyCq::OPCODE,
                },
                r,
            );
        }
        cq.deactivate();
    }

    /// Move a send queue that reported an error CQE back to work
    /// (`mlx5e_tx_err_cqe_work()`: MODIFY_SQ ERR → RST, reset the ring,
    /// RST → RDY). The caller has freed every outstanding send's buffers.
    pub async fn recover_tx_queue<H, M2, D2>(
        &mut self,
        hal: &H,
        tx: &mut TxQueue<M2, D2>,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M2: Mmio,
        D2: DmaBuffer,
    {
        let sqn = tx.sqn.ok_or(Invalid::NotCreated)?;
        self.exec(
            hal,
            &ModifySq {
                sqn,
                from: sqc::STATE_ERR,
                to: sqc::STATE_RST,
            },
        )
        .await?;
        tx.reset();
        self.exec(
            hal,
            &ModifySq {
                sqn,
                from: sqc::STATE_RST,
                to: sqc::STATE_RDY,
            },
        )
        .await
    }

    /// DESTROY_SQ then DESTROY_CQ (`mlx5e_close_txqsq()`, `mlx5e_close_cq()`);
    /// the queue is reset and may be created again.
    pub async fn destroy_tx_queue<H, M2, D2>(
        &mut self,
        hal: &H,
        tx: &mut TxQueue<M2, D2>,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M2: Mmio,
        D2: DmaBuffer,
    {
        let a = match tx.sqn.take() {
            Some(n) => self.exec(hal, &DestroySq(n)).await,
            None => Ok(()),
        };
        let b = match tx.cq.cqn() {
            Some(n) => self.exec(hal, &DestroyCq(n)).await,
            None => Ok(()),
        };
        tx.cq.deactivate();
        tx.reset();
        // `reset` zeroed the doorbell record: order it before the next
        // register write, as Linux's writel() would.
        hal.fence(Fence::DmaWrite);
        a.and(b)
    }

    /// `mlx5e_open_rq()` for a cyclic RQ: CREATE_CQ on `eqn` and arm it,
    /// CREATE_RQ (state RST), reset the ring, MODIFY_RQ RST → RDY
    /// (`mlx5e_modify_rq_state()`). The caller posts buffers afterwards.
    pub async fn create_rx_queue<H, M2, D2>(
        &mut self,
        hal: &H,
        rx: &mut RxQueue<M2, D2>,
        res: &EthResources,
        eqn: u8,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M2: Mmio,
        D2: DmaBuffer,
    {
        let caps = self.require_init()?;
        let uar = self.uar.ok_or(Invalid::NoUar)?;
        if rx.log_size() > caps.log_max_wq_sz {
            return Err(Invalid::QueueSize {
                log: rx.log_size(),
                max: caps.log_max_wq_sz,
            }
            .into());
        }
        rx.reset();
        let cqn = self.create_cq_for(hal, &mut rx.cq, eqn, uar).await?;
        rx.uar = uar;
        rx.lkey = res.mkey;
        rx.rearm(hal);
        let create = CreateRq {
            cqn,
            vlan_strip_disable: false,
            scatter_fcs: false,
            wq: WqParams {
                pd: res.pd,
                uar_page: 0,
                log_size: rx.log_size(),
                log_stride: RECV_WQE_SHIFT as u8,
                dbr: rx.dbr(),
                pas: rx.pas(),
            },
        };
        let rqn = match self.exec(hal, &create).await {
            Ok(n) => n,
            Err(e) => {
                self.undo_cq(hal, &mut rx.cq).await;
                return Err(e);
            }
        };
        let rdy = ModifyRq {
            rqn,
            from: rqc::STATE_RST,
            to: rqc::STATE_RDY,
        };
        if let Err(e) = self.exec(hal, &rdy).await {
            let r = self.exec(hal, &DestroyRq(rqn)).await;
            hw::ignore(
                hal,
                Wait::Teardown {
                    opcode: DestroyRq::OPCODE,
                },
                r,
            );
            self.undo_cq(hal, &mut rx.cq).await;
            return Err(e);
        }
        rx.rqn = Some(rqn);
        Ok(())
    }

    /// DESTROY_RQ then DESTROY_CQ (`mlx5e_close_rq()`); the queue is reset.
    pub async fn destroy_rx_queue<H, M2, D2>(
        &mut self,
        hal: &H,
        rx: &mut RxQueue<M2, D2>,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M2: Mmio,
        D2: DmaBuffer,
    {
        let a = match rx.rqn.take() {
            Some(n) => self.exec(hal, &DestroyRq(n)).await,
            None => Ok(()),
        };
        let b = match rx.cq.cqn() {
            Some(n) => self.exec(hal, &DestroyCq(n)).await,
            None => Ok(()),
        };
        rx.cq.deactivate();
        rx.reset();
        hal.fence(Fence::DmaWrite);
        a.and(b)
    }

    /// A TIR dispatching straight to `rx`'s RQ (`mlx5e_create_direct_tirs()`).
    pub async fn create_tir<H, M2, D2>(
        &mut self,
        hal: &H,
        rx: &RxQueue<M2, D2>,
        res: &EthResources,
    ) -> Result<u32>
    where
        H: Hal + ?Sized,
        M2: Mmio,
        D2: DmaBuffer,
    {
        self.require_init()?;
        let rqn = rx.rqn().ok_or(Invalid::NotCreated)?;
        self.exec(
            hal,
            &CreateTir {
                rqn,
                transport_domain: res.td,
            },
        )
        .await
    }

    /// DESTROY_TIR.
    pub async fn destroy_tir<H: Hal + ?Sized>(&mut self, hal: &H, tirn: u32) -> Result<()> {
        self.exec(hal, &DestroyTir(tirn)).await
    }

    /// The vport's link state (`mlx5_query_vport_state()`).
    pub async fn query_vport_state<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<VportState> {
        self.require_init()?;
        self.exec(hal, &QueryVportState).await
    }

    /// The vport's MTU and permanent MAC address
    /// (`mlx5_query_nic_vport_mac_address()`, `mlx5_query_nic_vport_mtu()`).
    pub async fn query_nic_vport<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<NicVport> {
        self.require_init()?;
        self.exec(hal, &QueryNicVportContext).await
    }

    // ----------------------------------------------------------------
    // Teardown and recovery
    // ----------------------------------------------------------------

    /// `mlx5_reclaim_startup_pages()`: ask for every page back,
    /// [`OPTIMAL_RECLAIM`] at a time, giving up after
    /// [`Timeouts::reclaim`] without progress ("FW did not return all
    /// pages. giving up...").
    async fn reclaim_pages<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let cap = self.cmd.page_capacity().min(OPTIMAL_RECLAIM);
        let t = self.tout.reclaim;
        let mut w = Paced::start(hal, Wait::Reclaim, t);
        loop {
            if self.pages_given == 0 {
                w.ready(());
                return Ok(());
            }
            let before = self.pages_given;
            self.pages = PageWork {
                take: chunk(before, cap),
                ..PageWork::default()
            };
            self.settle(hal, true).await?;
            if self.pages_given < before {
                w.ready(());
                w = Paced::start(hal, Wait::Reclaim, t);
            } else if w.not_yet(self.pages_given).await.is_err() {
                log!(hal, Warn, "FW did not return all pages. giving up...");
                return Ok(());
            }
        }
    }

    /// `mlx5_function_teardown()`: destroy the async EQ, free the UAR,
    /// TEARDOWN_HCA (graceful), reclaim every firmware page, DISABLE_HCA.
    /// The caller has destroyed its queues, TIRs, resources and
    /// completion EQs. On a device that already failed no command is
    /// sent: every page goes back to the pool (Linux's forceful reclaim).
    pub async fn teardown<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        if self.state == State::Failed || !self.cmd.is_configured() {
            self.forget_device();
            lifecycle::enter(hal, &mut self.state, State::TornDown);
            return Ok(());
        }
        if let Some(eqn) = self.async_eq.as_ref().and_then(Eq::eqn) {
            let r = self.exec(hal, &DestroyEq(eqn)).await;
            hw::ignore(
                hal,
                Wait::Teardown {
                    opcode: DestroyEq::OPCODE,
                },
                r,
            );
            if let Some(eq) = self.async_eq.as_mut() {
                eq.reset();
            }
        }
        if let Some(uar) = self.uar.take() {
            let r = self.exec(hal, &DeallocUar(uar)).await;
            hw::ignore(
                hal,
                Wait::Teardown {
                    opcode: DeallocUar::OPCODE,
                },
                r,
            );
        }
        if self.state == State::Initialized {
            // mlx5_function_close(): "tear_down_hca failed, skip cleanup"
            self.exec(
                hal,
                &TeardownHca {
                    profile: teardown_hca::GRACEFUL_CLOSE,
                },
            )
            .await?;
        }
        // mlx5_function_disable()
        self.reclaim_pages(hal).await?;
        let r = self
            .exec(
                hal,
                &DisableHca {
                    function_id: 0,
                    embedded_cpu: self.detected.embedded_cpu,
                },
            )
            .await;
        hw::ignore(
            hal,
            Wait::Teardown {
                opcode: DisableHca::OPCODE,
            },
            r,
        );
        self.caps = None;
        self.eth_caps = None;
        self.cmd.reset();
        lifecycle::enter(hal, &mut self.state, State::TornDown);
        Ok(())
    }

    /// Everything the device held is gone with it: commands, pages, EQ
    /// and UAR numbers.
    fn forget_device(&mut self) {
        self.cmd.reset();
        self.pool.release_all();
        self.pages_given = 0;
        self.pages = PageWork::default();
        self.page_cmd = None;
        self.uar = None;
        self.caps = None;
        self.eth_caps = None;
        if let Some(eq) = self.async_eq.as_mut() {
            eq.reset();
        }
    }

    /// Linux's recovery ladder for a fatal health sensor
    /// (`mlx5_health_try_recover()`): log the health buffer, abandon
    /// everything the device held (`mlx5_enter_error_state()`; every
    /// firmware page back to the pool, the caller resets its EQs and
    /// queues), reset the firmware through `nic_interface` when it asked
    /// for it and [`Recovery`] allows (`reset_fw_if_needed()`), wait for
    /// the NIC interface to disable (`mlx5_error_sw_reset()`; Linux only
    /// logs if it does not) and for PCI reads to work
    /// (`mlx5_health_wait_pci_up()`; still all ones at the bound is
    /// [`Error::Gone`]). The device is then [`State::New`]: run
    /// [`enable`](Self::enable) and [`open`](Self::open) again.
    pub async fn recover<H: Hal + ?Sized>(&mut self, hal: &H, sensor: Sensor) -> Result<()> {
        let t = self.tout;
        lifecycle::enter(hal, &mut self.state, State::Resetting);
        let info = HealthInfo::read(&self.regs);
        log!(
            hal,
            Error,
            "health: {:?}, synd {:#x} ({}), ext_synd {:#x}, fw_ver {:#x}, assert_exit_ptr {:#x}",
            sensor,
            info.synd,
            health_synd::describe(info.synd),
            info.ext_synd,
            info.fw_ver,
            info.assert_exit_ptr
        );
        self.forget_device();
        let init: Be<Initializing> = self.regs.read(INITIALIZING);
        let supported = !init.0.is_all_ones() && init.0.is_set(Initializing::FW_RESET_SUPPORTED);
        if sensor == Sensor::FwSyndRfr
            && self.cfg.recovery == Recovery::Linux
            && supported
            && Sensor::check(&self.regs) == Sensor::FwSyndRfr
        {
            log!(hal, Warn, "Issuing FW Reset");
            // mlx5_set_nic_state(): keep the queue address bits
            let cur: Be<CmdqAddrLSz> = self.regs.read(CMDQ_ADDR_L_SZ);
            self.regs.write(
                CMDQ_ADDR_L_SZ,
                Be(CmdqAddrLSz(cur.0.raw() & 0xffff_f000)
                    .with(CmdqAddrLSz::NIC_INTERFACE, nic_interface::SW_RESET)),
            );
        }
        let r = wait::until(hal, Wait::NicDisabled, t.pci_toggle, || {
            let l: Be<CmdqAddrLSz> = self.regs.read(CMDQ_ADDR_L_SZ);
            (l.0.get(CmdqAddrLSz::NIC_INTERFACE) == nic_interface::DISABLED).then_some(())
        })
        .await;
        hw::ignore(hal, Wait::NicDisabled, r);
        let up = wait::until(hal, Wait::PciUp, t.fw_reset, || {
            let v: Be<u32> = self.regs.read(HEALTH_FW_VER);
            (v.0 != u32::MAX).then_some(())
        })
        .await;
        if up.is_err() {
            return Err(self.fail(hal, Error::Gone));
        }
        lifecycle::enter(hal, &mut self.state, State::New);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::PciId;
    use hw::pci::vendor::MELLANOX;

    #[test]
    fn for_pci_binds_the_table_only() {
        let k = |d| PciKey::new(PciId::new(MELLANOX, d));
        let c = Config::for_pci(k(0x101d)).unwrap();
        assert_eq!(c.board.name, "ConnectX-6 Dx");
        assert_eq!(c.timeouts, Timeouts::LINUX);
        assert!(Config::for_pci(k(0x1234)).is_none());
    }

    #[test]
    fn iseg_overrides_follow_tout_query_iseg() {
        let b = Timeouts::LINUX.cmd;
        assert_eq!(iseg_bound(b, 0, s(1)), b);
        let o = iseg_bound(b, (1 << 29) | 0x1e, s(1));
        assert_eq!((o.limit, o.poll), (s(31), b.poll));
    }

    #[test]
    fn the_async_mask_adds_pages_and_vport_changes() {
        let mut caps = HcaCaps::default();
        let m = async_event_mask(&caps);
        assert_ne!(m & (1 << 0x0b), 0);
        assert_eq!(m & (1 << 0x0d), 0);
        assert_eq!(m & (1 << 0x0a), 0, "commands are polled");
        caps.page_request_disable = true;
        caps.vport_group_manager = true;
        let m = async_event_mask(&caps);
        assert_eq!(m & (1 << 0x0b), 0);
        assert_ne!(m & (1 << 0x0d), 0);
    }

    #[test]
    fn events_queue_in_order_and_count_overflow() {
        let mut e = Events::new();
        for i in 0..10 {
            e.push(Event::Completion { cqn: i });
        }
        assert_eq!(e.lost, 2);
        assert_eq!(e.pop(), Some(Event::Completion { cqn: 0 }));
        assert_eq!((0..7).filter_map(|_| e.pop()).count(), 7);
        assert_eq!(e.pop(), None);
    }
}
