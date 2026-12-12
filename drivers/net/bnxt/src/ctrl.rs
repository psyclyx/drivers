//! The control path: firmware bring-up over HWRM, ring and VNIC
//! allocation, link state, async events, teardown and recovery.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | `bnxt_init_board()` (maps the BARs, touches nothing) |
//! | [`Controller::enable`] | `bnxt_fw_init_one_p1()`/`_p2()`: VER_GET, `bnxt_try_map_fw_health_reg()`, FUNC_RESET, FUNC_QCAPS, QUEUE_QPORTCFG, `bnxt_alloc_ctx_mem()` (FUNC_BACKING_STORE_QCAPS(_V2), CFG(_V2)), FUNC_RESOURCE_QCAPS, ERROR_RECOVERY_QCFG, FUNC_DRV_RGTR, FUNC_QCFG |
//! | [`Controller::reserve`] | `__bnxt_hwrm_reserve_pf_rings()` |
//! | [`alloc_stat_ctx`](Controller::alloc_stat_ctx), [`alloc_nq`](Controller::alloc_nq), [`alloc_tx`](Controller::alloc_tx), [`alloc_rx`](Controller::alloc_rx) | `bnxt_hwrm_stat_ctx_alloc()`, `bnxt_hwrm_ring_alloc()`, `bnxt_hwrm_ring_grp_alloc()` |
//! | [`set_async_event_ring`](Controller::set_async_event_ring) | `bnxt_hwrm_set_async_event_cr()` |
//! | [`alloc_vnic`](Controller::alloc_vnic), [`add_l2_filter`](Controller::add_l2_filter), [`set_rx_mask`](Controller::set_rx_mask) | `bnxt_hwrm_vnic_alloc()`, `bnxt_hwrm_vnic_cfg()`, `bnxt_hwrm_set_vnic_filter()`, `bnxt_hwrm_cfa_l2_set_rx_mask()` |
//! | [`update_link`](Controller::update_link), [`on_event`](Controller::on_event) | `bnxt_update_link()`, `bnxt_async_event_process()` |
//! | `free_*`, [`close`](Controller::close) | `bnxt_hwrm_ring_free()`, `bnxt_hwrm_vnic_free()`, `bnxt_hwrm_func_drv_unrgtr()` |
//! | [`Controller::recover`] | `bnxt_fw_reset_task()`: `bnxt_reset_all()`, `BNXT_FW_RESET_STATE_POLL_FW` |
//!
//! ## The command channel
//!
//! [`submit`](Controller::submit) hands a command to the firmware and
//! [`poll_command`](Controller::poll_command) reports its result once the
//! response is complete; neither waits. [`exec`](Controller::exec) is the
//! `async` convenience: submit, wait (labelled, bounded by the HWRM
//! timeout VER_GET set) for the response header with this command's
//! sequence number, then for its valid byte, checking every
//! [`Timeouts::fatal_check`] that the device is still there and, when the
//! firmware status register is known, healthy (`hwrm_wait_must_abort()`).

use core::time::Duration;

use hw::time::{ms, s, us};
use hw::wait::Paced;
use hw::{
    Barrier, Bound, BusAddr, Diag, DmaBuffer, Hal, Kind, Mmio, PciKey, flags, lifecycle, log, wait,
};

use crate::error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use crate::health::{Cause, Escalation, HealthMonitor, HealthRegs, must_abort};
use crate::hwrm::{Geometry, Hwrm};
use crate::queue::{Nq, NqIds};
use crate::quirks::{self, Board, Gen, Quirks};
use crate::regs::{
    GRCPF_REG_WINDOW_BASE_OUT, HCOMM_FW_STATUS_LOC, HCOMM_STATUS_SIGNATURE_MASK,
    HCOMM_STATUS_SIGNATURE_VAL, HCOMM_STATUS_STRUCT_LOC, RESET_WIN_BASE, RegLoc, RegSpace,
    STATUS_P5_LOC,
};
use crate::rx::{RxIds, RxQueue};
use crate::tx::{TxIds, TxQueue};
use crate::wire::cmd::{
    Command, ErrorRecoveryQcfg, FuncCaps, FuncCfg, FuncCfgReq, FuncDrvRgtr, FuncDrvUnrgtr,
    FuncQcaps, FuncQcfg, FuncReset, FuncResourceQcaps, INT_MODE_MSIX, INVALID_RING, L2FilterAlloc,
    L2FilterFree, Link, MAX_RESET_STEPS, OS_TYPE_LINUX, PortPhyQcfg, QueueQportcfg, Queues,
    RecoveryCfg, ResourceCaps, RingAlloc, RingFree, RingGrpAlloc, RingGrpFree, RingType, SetRxMask,
    StatCtxAlloc, StatCtxFree, VerGet, VerInfo, VnicAlloc, VnicCfg, VnicFree, VnicTarget,
    cfg_enables, qcaps_flags, recovery_flags, rgtr_flags, ring_enables,
};
use crate::wire::db::{DB_PF_OFFSET_P5, DB_VF_OFFSET_P5, DbFormat, DbRing, Doorbell};
use crate::wire::event::{self, AsyncEvent};
use crate::wire::hwrm::{Progress, req_type};

/// Every bound and interval of the control path, with Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// An HWRM response: `DFLT_HWRM_CMD_TIMEOUT` (500 ms) until VER_GET
    /// reports `def_req_timeout`, polled every `HWRM_MIN_TIMEOUT` (25 µs;
    /// Linux spins the first five looks at 3 µs, a latency detail a
    /// waking caller gets anyway).
    pub hwrm: Bound,
    /// `HWRM_CMD_MAX_TIMEOUT` (60 s): the cap when the firmware reports
    /// no `max_req_timeout`.
    pub hwrm_max: Duration,
    /// The valid byte after the header: `HWRM_VALID_BIT_DELAY_USEC`
    /// (50 ms), looked at every 20 µs.
    pub valid_bit: Bound,
    /// How often a command wait checks the device is present and the
    /// firmware healthy. Linux checks health between its sleeps; this is
    /// the same look on a clock.
    pub fatal_check: Duration,
    /// After a failed first VER_GET: "FLR must complete within 100 msec".
    pub flr_settle: Duration,
    /// Between VER_GETs while the firmware comes back from a reset
    /// (`BNXT_FW_RESET_STATE_POLL_FW`, `HZ / 5`).
    pub fw_poll: Duration,
    /// The minimum post-reset wait when neither the event nor
    /// ERROR_RECOVERY_QCFG gives one (`BNXT_DFLT_FW_RST_MIN_DSECS`, 2 s).
    pub fw_reset_min: Duration,
    /// The maximum (`BNXT_DFLT_FW_RST_MAX_DSECS`, 6 s).
    pub fw_reset_max: Duration,
    /// Between health checks when the firmware gives no polling
    /// frequency (`BNXT_TIMER_INTERVAL`, one second).
    pub health_poll: Duration,
}

impl Timeouts {
    /// Linux's values.
    pub const LINUX: Self = Self {
        hwrm: Bound::new(ms(500), us(25)),
        hwrm_max: s(60),
        valid_bit: Bound::new(ms(50), us(20)),
        fatal_check: ms(10),
        flr_settle: ms(100),
        fw_poll: ms(200),
        fw_reset_min: ms(2000),
        fw_reset_max: ms(6000),
        health_poll: s(1),
    };
}

/// The HWRM bound VER_GET's `def_req_timeout` (ms) and `max_req_timeout`
/// (s) give: the default when zero, capped by the maximum
/// (`bnxt_hwrm_ver_get()`, `__hwrm_send()`'s `min(ctx->timeout, ..)`).
#[must_use]
pub const fn command_bound(t: &Timeouts, def_req_timeout: u16, max_req_timeout: u16) -> Bound {
    let limit = if def_req_timeout == 0 {
        t.hwrm.limit
    } else {
        ms(def_req_timeout as u64)
    };
    let max = if max_req_timeout == 0 {
        t.hwrm_max
    } else {
        s(max_req_timeout as u64)
    };
    let limit = if limit.as_nanos() > max.as_nanos() {
        max
    } else {
        limit
    };
    Bound::new(limit, t.hwrm.poll)
}

/// `b` with its limit multiplied by `k` (`HWRM_RESET_TIMEOUT` is four
/// command timeouts), saturating.
#[must_use]
pub const fn scaled(b: Bound, k: u32) -> Bound {
    let n = (b.limit.as_nanos() as u64).saturating_mul(k as u64);
    Bound::new(Duration::from_nanos(n), b.poll)
}

/// A deciseconds field as a duration, or `default` when zero.
#[must_use]
pub const fn dsecs(v: u32, default: Duration) -> Duration {
    if v == 0 {
        default
    } else {
        Duration::from_millis(v as u64 * 100)
    }
}

/// Retry counts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// VER_GET attempts after a first failure, each after
    /// [`Timeouts::flr_settle`] (`bnxt_fw_init_one_p1()` tries once more).
    pub ver_get: u8,
}

impl Retries {
    /// Linux's values.
    pub const LINUX: Self = Self { ver_get: 1 };
}

/// What [`Controller::recover`] may do.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Recovery {
    /// Linux's ladder: a primary function with host-performed reset
    /// writes the reset sequence; everyone waits and polls VER_GET.
    Linux,
    /// Never write the reset sequence (another agent resets the chip);
    /// only wait and poll.
    NoHostReset,
}

/// Caller configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The `bnxt_pci_tbl` row.
    pub board: Board,
    /// Its flags.
    pub quirks: Quirks,
    /// The MTU: a VNIC's MRU is this plus `VLAN_ETH_HLEN`.
    pub mtu: u16,
    /// FUNC_DRV_RGTR `os_type`.
    pub os_type: u16,
    /// FUNC_DRV_RGTR driver version (Linux `DRV_VER_MAJ/MIN/UPD`).
    pub driver_version: (u16, u16, u16),
    /// STAT_CTX_ALLOC `update_period_ms` (`BNXT_DEF_STATS_COAL_TICKS`).
    pub stats_period_ms: u32,
    /// Size RoCE contexts (extra QPs and SRQs, MR/AV, timers) into the
    /// backing store when the firmware offers RoCE. Linux does, except in
    /// a kdump kernel (`is_kdump_kernel()`); they are most of the memory.
    pub roce_contexts: bool,
    /// Recovery policy.
    pub recovery: Recovery,
    /// Bounds.
    pub timeouts: Timeouts,
    /// Retries.
    pub retries: Retries,
}

impl Config {
    /// Linux's defaults for a function `bnxt_pci_tbl` binds (MTU 1500,
    /// os type Linux, driver 1.10.3, one-second statistics); `None` for
    /// any other function.
    #[must_use]
    pub fn for_pci(key: PciKey) -> Option<Self> {
        let board = quirks::board_for(key)?;
        Some(Self {
            board,
            quirks: board.quirks,
            mtu: 1500,
            os_type: OS_TYPE_LINUX,
            driver_version: (1, 10, 3),
            stats_period_ms: 1000,
            roce_contexts: true,
            recovery: Recovery::Linux,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
        })
    }
}

/// `VLAN_ETH_HLEN`.
pub const VLAN_ETH_HLEN: u16 = 18;

/// Where the function is in its life.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Attached (or recovered): nothing sent yet.
    New,
    /// Registered with the firmware, capabilities known.
    Ready,
    /// Rings allocated.
    Configured,
    /// A VNIC delivers.
    Running,
    /// A recovery is waiting for the firmware.
    Resetting,
    /// Unregistered.
    Closed,
    /// The device vanished or the firmware stopped answering:
    /// [`Controller::recover`] or give up.
    Failed,
}

hw::staged! {
    State {
        New => Attached,
        Ready => Handoff,
        Configured => Configured,
        Running => Running,
        Resetting => Reset,
        Closed => Stopped,
        Failed => Failed,
    }
}

flags! {
    /// What the firmware can do (`BNXT_FW_CAP_*`), learned at enable.
    pub struct FwCap(u32) {
        /// Requests travel by reference.
        SHORT_CMD = 0, "BNXT_FW_CAP_SHORT_CMD";
        /// The KONG channel exists.
        KONG_MB_CHNL = 1, "BNXT_FW_CAP_KONG_MB_CHNL";
        /// The driver takes part in error recovery.
        ERROR_RECOVERY = 2, "BNXT_FW_CAP_ERROR_RECOVERY";
        /// Recovery reloads through OP-TEE.
        ERR_RECOVER_RELOAD = 3, "BNXT_FW_CAP_ERR_RECOVER_RELOAD";
        /// Hot reset.
        HOT_RESET = 4, "BNXT_FW_CAP_HOT_RESET";
        /// Rings are reserved with FUNC_CFG.
        NEW_RM = 5, "BNXT_FW_CAP_NEW_RM";
        /// Coalesced TX completions (`BNXT_FLAG_TX_COAL_CMPL`).
        TX_COAL_CMPL = 6, "BNXT_FLAG_TX_COAL_CMPL";
        /// The firmware status register is readable.
        STATUS_RELIABLE = 7, "status_reliable";
        /// Backing store through QCAPS_V2 / CFG_V2 (P7 firmware).
        BACKING_STORE_V2 = 8, "BNXT_FW_CAP_BACKING_STORE_V2";
        /// Give RoCE every context the firmware has.
        SW_MAX_RESOURCE_LIMITS = 9, "BNXT_FW_CAP_SW_MAX_RESOURCE_LIMITS";
        /// The function can do RoCE (`BNXT_FLAG_ROCE_CAP`).
        ROCE = 10, "BNXT_FLAG_ROCE_CAP";
    }
}

/// What the driver learned from the firmware at run time.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Detected {
    /// VER_GET.
    pub ver: VerInfo,
    /// The chip generation (from `chip_num`).
    pub generation: Gen,
    /// Capabilities.
    pub fw_cap: FwCap,
    /// FUNC_QCAPS.
    pub caps: FuncCaps,
    /// FUNC_QCFG.
    pub cfg: FuncCfg,
    /// FUNC_RESOURCE_QCAPS, when the firmware has the new resource manager.
    pub resources: Option<ResourceCaps>,
    /// QUEUE_QPORTCFG.
    pub queues: Queues,
    /// ERROR_RECOVERY_QCFG, when the function takes part in recovery.
    pub recovery: Option<RecoveryCfg>,
    /// Where the health words are.
    pub health: HealthRegs,
    /// The P5+ doorbell offset in BAR1 (`bp->db_offset`).
    pub db_offset: usize,
    /// The context memory configured (P5 and later), as planned.
    pub backing_store: Option<crate::ctx::CtxPlan>,
    /// The HWRM bound in effect.
    pub cmd_bound: Bound,
    /// Responses for other sequence numbers seen.
    pub out_of_seq: u32,
}

impl Detected {
    const fn empty(t: &Timeouts) -> Self {
        Self {
            ver: VerInfo {
                intf: (0, 0, 0),
                fw: (0, 0, 0, 0),
                dev_caps_cfg: 0,
                chip_num: 0,
                chip_rev: 0,
                chip_metal: 0,
                max_req_win_len: 0,
                max_resp_len: 0,
                def_req_timeout: 0,
                max_ext_req_len: 0,
                max_req_timeout: 0,
                flags: 0,
            },
            generation: Gen::P3,
            fw_cap: FwCap::NONE,
            caps: FuncCaps {
                fid: 0,
                port_id: 0,
                flags: 0,
                flags_ext: 0,
                flags_ext2: 0,
                mac: [0; 6],
                max_rsscos_ctx: 0,
                max_cmpl_rings: 0,
                max_tx_rings: 0,
                max_rx_rings: 0,
                max_l2_ctxs: 0,
                max_vnics: 0,
                max_stat_ctx: 0,
                max_hw_ring_grps: 0,
                max_tso_segs: 0,
            },
            cfg: FuncCfg {
                fid: 0,
                port_id: 0,
                vlan: 0,
                flags: 0,
                mac: [0; 6],
                alloc_cmpl_rings: 0,
                alloc_tx_rings: 0,
                alloc_rx_rings: 0,
                alloc_vnics: 0,
                mru: 0,
                max_mtu_configured: 0,
                l2_doorbell_bar_size_kb: 0,
                legacy_l2_db_size_kb: 0,
            },
            resources: None,
            queues: Queues {
                max_queues: 0,
                queue_id0: 0,
                profile0: 0,
            },
            recovery: None,
            health: HealthRegs {
                status: None,
                heartbeat: None,
                reset_cnt: None,
                grc_base: None,
            },
            backing_store: None,
            db_offset: 0,
            cmd_bound: t.hwrm,
            out_of_seq: 0,
        }
    }

    /// The doorbell format.
    #[must_use]
    pub const fn db_format(&self) -> DbFormat {
        self.generation.db_format()
    }

    /// The function's MAC address (FUNC_QCAPS, or FUNC_QCFG for a VF).
    #[must_use]
    pub const fn mac(&self) -> eth::MacAddr {
        eth::MacAddr(self.caps.mac)
    }
}

/// How many of each resource to reserve (`struct bnxt_hw_rings`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Resources {
    /// TX rings.
    pub tx: u16,
    /// RX rings (an aggregation ring counts as one more).
    pub rx: u16,
    /// Completion rings (before P5: every CQ and the event ring; P5:
    /// every CQ).
    pub cp: u16,
    /// Notification queues / MSI-X vectors (P5).
    pub nq: u16,
    /// Statistics contexts.
    pub stat: u16,
    /// VNICs.
    pub vnic: u16,
    /// RSS contexts.
    pub rss_ctx: u16,
    /// Ring groups (before P5).
    pub grp: u16,
}

/// Where a queue's rings attach and what they report as.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RingCfg {
    /// `logical_id`: before P5 the doorbell index (`BAR1 + id * 0x80`)
    /// and the MSI-X vector of the queue's completion ring. Unique per
    /// completion ring.
    pub logical_id: u16,
    /// The aggregation ring's `logical_id` (Linux: group index plus the
    /// number of RX rings).
    pub agg_logical_id: u16,
    /// The NQ the completion ring notifies (P5 and later).
    pub nq: Option<u16>,
    /// What that NQ's notifications carry for this completion ring.
    pub handle: u64,
    /// The statistics context, or `INVALID_STAT_CTX`.
    pub stat_ctx: u32,
}

/// A VNIC on the device.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Vnic {
    /// `vnic_id`.
    pub id: u32,
}

/// An L2 filter on the device.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct L2Filter {
    /// `l2_filter_id`.
    pub id: u64,
}

/// What the caller should do with an async event
/// ([`Controller::on_event`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reaction {
    /// Nothing.
    None,
    /// The link changed: [`Controller::update_link`].
    QueryLink,
    /// Arm or disarm the health monitor
    /// ([`HealthMonitor::arm`]/[`disarm`](HealthMonitor::disarm)).
    Watchdog {
        /// `RECOVERY_ENABLED`.
        enabled: bool,
        /// `MASTER_FUNC`.
        primary: bool,
    },
    /// Recover the firmware.
    Escalate(Escalation),
}

/// The function: BAR0, the HWRM channel and the lifecycle.
///
/// Generic over BAR0 (`M`) and the channel's buffer (`D`); queue values
/// carry their own BAR1 handle and memory. See the [crate docs](crate).
pub struct Controller<M, D> {
    regs: M,
    hwrm: Hwrm<D>,
    cfg: Config,
    state: State,
    detected: Detected,
    link: Link,
    ctx_mem: Option<D>,
    rings: u16,
    vnics: u16,
}

impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// Attach: take BAR0 and the HWRM buffer ([`DMA_BYTES`](crate::hwrm::DMA_BYTES),
    /// 16-byte aligned). Touches nothing on the device.
    pub fn new(regs: M, hwrm_buf: D, cfg: Config) -> Result<Self> {
        let t = cfg.timeouts;
        Ok(Self {
            regs,
            hwrm: Hwrm::new(hwrm_buf)?,
            cfg,
            state: State::New,
            detected: Detected::empty(&t),
            link: Link::default(),
            rings: 0,
            vnics: 0,
            ctx_mem: None,
        })
    }

    /// Give back BAR0, the HWRM buffer and the context memory.
    pub fn into_parts(self) -> (M, D, Option<D>) {
        (self.regs, self.hwrm.into_buffer(), self.ctx_mem)
    }

    /// Give the function the memory its firmware keeps contexts in (the
    /// backing store, P5 and later): one buffer, 4 KiB aligned, which
    /// [`enable`](Self::enable) carves into context pages and page tables
    /// ([`crate::ctx`]). How much the firmware wants is known only after
    /// FUNC_BACKING_STORE_QCAPS: an arena too small fails `enable` with
    /// `BufferTooSmall { need, .. }` and [`Detected::backing_store`]
    /// holds the plan. The device may use it until the function is
    /// closed or recovered. Returns the arena it replaces. Touches nothing
    /// on the device; only from [`State::New`] or [`State::Closed`].
    pub fn set_context_memory(&mut self, arena: D) -> Result<Option<D>> {
        if !matches!(self.state, State::New | State::Closed) {
            return Err(Invalid::NotReady { state: self.state }.into());
        }
        if !arena.bus_addr().is_aligned(crate::ring::PAGE as u64) {
            return Err(Invalid::BufferMisaligned {
                align: crate::ring::PAGE as u64,
            }
            .into());
        }
        Ok(self.ctx_mem.replace(arena))
    }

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
    /// What the firmware reported.
    #[must_use]
    pub const fn detected(&self) -> &Detected {
        &self.detected
    }
    /// The link as last queried.
    #[must_use]
    pub const fn link(&self) -> Link {
        self.link
    }
    /// BAR0.
    pub const fn mmio(&self) -> &M {
        &self.regs
    }
    /// The channel geometry in effect.
    #[must_use]
    pub const fn geometry(&self) -> Geometry {
        self.hwrm.geometry()
    }

    /// A health monitor over the registers ERROR_RECOVERY_QCFG named,
    /// polling at its `driver_polling_freq` (`None` when the function
    /// does not take part in recovery). Arm it on
    /// [`Reaction::Watchdog`].
    #[must_use]
    pub fn health_monitor(&self) -> Option<HealthMonitor> {
        let r = self.detected.recovery?;
        if !self.detected.fw_cap.contains(FwCap::ERROR_RECOVERY) {
            return None;
        }
        let t = self.cfg.timeouts;
        Some(HealthMonitor::new(
            self.detected.health,
            dsecs(r.polling_dsecs, t.health_poll),
            dsecs(r.post_reset_wait_dsecs, t.fw_reset_min),
            dsecs(r.post_reset_max_wait_dsecs, t.fw_reset_max),
        ))
    }

    fn fail<H: Diag + ?Sized>(&mut self, hal: &H, e: Error) -> Error {
        if e.kind() == Kind::Gone {
            lifecycle::enter(hal, &mut self.state, State::Failed);
        }
        e
    }

    /// Is the device there and the firmware healthy? A status register
    /// all ones (or, with none known, the GRC window base) is gone; an
    /// unhealthy status ends any command but VER_GET.
    fn alive(&self, req: u16) -> Result<()> {
        if let Some(l) = self.detected.health.status {
            let st = HealthRegs::read(&self.regs, l);
            if st == u32::MAX {
                return Err(Error::Gone);
            }
            if req != req_type::VER_GET
                && self.detected.fw_cap.contains(FwCap::STATUS_RELIABLE)
                && let Some(st) = must_abort(&self.detected.health, &self.regs)
            {
                return Err(Fault::FwUnhealthy { status: st }.into());
            }
            return Ok(());
        }
        if self.regs.read32(GRCPF_REG_WINDOW_BASE_OUT.offset) == u32::MAX {
            return Err(Error::Gone);
        }
        Ok(())
    }

    // ----------------------------------------------------------------
    // The command channel
    // ----------------------------------------------------------------

    /// Hand `cmd` to the firmware. Never waits.
    pub fn submit<B: Barrier + ?Sized, C: Command>(&mut self, b: &B, cmd: &C) -> Result<()> {
        if self.state == State::Failed {
            return Err(Invalid::NotReady { state: self.state }.into());
        }
        self.hwrm.submit(b, &self.regs, cmd)?;
        Ok(())
    }

    /// The result of the command in flight, once its response is complete
    /// (`Fault::Hwrm` for a firmware status). `cmd` must be the command
    /// submitted. Never waits.
    pub fn poll_command<B: Barrier + ?Sized, C: Command>(
        &mut self,
        b: &B,
        _cmd: &C,
    ) -> Option<Result<C::Output>> {
        match self.hwrm.progress() {
            Ok(Progress::Done | Progress::BadLen) => {
                let r = self.hwrm.finish::<B, C>(b)?;
                Some(r.map_err(Into::into))
            }
            Ok(_) => None,
            Err(e) => Some(Err(e.into())),
        }
    }

    /// Run `cmd` and wait for its result (Linux `hwrm_req_send()` in
    /// polled mode). A vanished device leaves the function
    /// [`State::Failed`]; a timeout or a firmware status does not.
    pub async fn exec<H: Hal + ?Sized, C: Command>(
        &mut self,
        hal: &H,
        cmd: &C,
    ) -> Result<C::Output> {
        self.submit(hal, cmd)?;
        let rt = C::REQ_TYPE;
        let bound = scaled(self.detected.cmd_bound, C::TIMEOUT_SCALE);
        let check = self.cfg.timeouts.fatal_check;
        let mut last = hal.now();
        // The header with our sequence number (or a length past the area).
        let r = wait::until(hal, Wait::Response { req_type: rt }, bound, || {
            match self.hwrm.progress() {
                Ok(Progress::Partial | Progress::Done | Progress::BadLen) => return Some(Ok(())),
                Ok(_) => {}
                Err(e) => return Some(Err(Error::from(e))),
            }
            let now = hal.now();
            if now - last >= check {
                last = now;
                if let Err(e) = self.alive(rt) {
                    return Some(Err(e));
                }
            }
            None
        })
        .await;
        self.detected.out_of_seq = self.hwrm.out_of_seq();
        match r {
            Ok(Ok(())) => {}
            Ok(Err(e)) => {
                self.hwrm.abandon();
                return Err(self.fail(hal, e));
            }
            Err(w) => {
                self.hwrm.abandon();
                let e = self.alive(rt).err().unwrap_or(w.into());
                return Err(self.fail(hal, e));
            }
        }
        // The valid byte.
        let r = wait::until(
            hal,
            Wait::ValidBit { req_type: rt },
            self.cfg.timeouts.valid_bit,
            || matches!(self.hwrm.progress(), Ok(Progress::Done | Progress::BadLen)).then_some(()),
        )
        .await;
        if let Err(w) = r {
            self.hwrm.abandon();
            let e = self.alive(rt).err().unwrap_or(w.into());
            return Err(self.fail(hal, e));
        }
        match self.hwrm.finish::<H, C>(hal) {
            Some(r) => r.map_err(Into::into),
            None => Err(Invalid::Idle.into()),
        }
    }

    // ----------------------------------------------------------------
    // Bring-up
    // ----------------------------------------------------------------

    /// `bnxt_fw_init_one_p1()` and `_p2()`: agree on the interface, reset
    /// the function, read its capabilities, register the driver. From
    /// [`State::New`] (attached or recovered) or [`State::Closed`].
    pub async fn enable<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        if !matches!(self.state, State::New | State::Closed) {
            return Err(Invalid::NotReady { state: self.state }.into());
        }
        let t = self.cfg.timeouts;
        self.hwrm.reset();
        self.detected = Detected::empty(&t);
        self.rings = 0;
        self.vnics = 0;

        // bnxt_hwrm_ver_get(), once more after an FLR's 100 ms.
        let mut tries = self.cfg.retries.ver_get;
        let ver = loop {
            match self.exec(hal, &VerGet).await {
                Ok(v) => break v,
                Err(e) if e.kind() == Kind::Gone || tries == 0 => return Err(e),
                Err(_) => {
                    tries -= 1;
                    hal.sleep(t.flr_settle).await;
                }
            }
        };
        self.take_ver(hal, ver);
        self.try_map_fw_health_reg()?;

        self.exec(hal, &FuncReset).await?;

        // bnxt_hwrm_func_qcaps()
        let caps = self.exec(hal, &FuncQcaps).await?;
        self.detected.caps = caps;
        let mut cap = self.detected.fw_cap;
        if caps.flags & qcaps_flags::ERROR_RECOVERY_CAPABLE != 0 {
            cap |= FwCap::ERROR_RECOVERY;
        }
        if caps.flags & qcaps_flags::ERR_RECOVER_RELOAD != 0 {
            cap |= FwCap::ERR_RECOVER_RELOAD;
        }
        if caps.flags & qcaps_flags::HOT_RESET_CAPABLE != 0 {
            cap |= FwCap::HOT_RESET;
        }
        if caps.flags_ext & qcaps_flags::EXT_TX_COAL_CMPL_CAP != 0 {
            cap |= FwCap::TX_COAL_CMPL;
        }
        if caps.flags & (qcaps_flags::ROCE_V1_SUPPORTED | qcaps_flags::ROCE_V2_SUPPORTED) != 0 {
            cap |= FwCap::ROCE;
        }
        if caps.flags_ext & qcaps_flags::EXT_BS_V2_SUPPORTED != 0 {
            cap |= FwCap::BACKING_STORE_V2;
        }
        if caps.flags_ext2 & qcaps_flags::EXT2_SW_MAX_RESOURCE_LIMITS != 0 {
            cap |= FwCap::SW_MAX_RESOURCE_LIMITS;
        }
        self.detected.fw_cap = cap;
        let q = self.exec(hal, &QueueQportcfg).await?;
        if q.max_queues == 0 {
            return Err(Unsupported::NoQueues.into());
        }
        self.detected.queues = q;
        if self.detected.ver.spec_code() >= 0x10803 {
            // bnxt_hwrm_func_qcaps(): context memory, then the resources.
            self.alloc_ctx_mem(hal).await?;
            match self.exec(hal, &FuncResourceQcaps).await {
                Ok(r) => {
                    self.detected.resources = Some(r);
                    self.detected.fw_cap |= FwCap::NEW_RM;
                }
                Err(e) if e.kind() == Kind::Device => hw::ignore(
                    hal,
                    Wait::Optional {
                        req_type: req_type::FUNC_RESOURCE_QCAPS,
                    },
                    Err::<(), _>(e),
                ),
                Err(e) => return Err(e),
            }
        }

        // bnxt_hwrm_error_recovery_qcfg(): a failure only clears the
        // capability ("hwrm query error recovery failure").
        if self.detected.fw_cap.contains(FwCap::ERROR_RECOVERY) {
            let r = self.error_recovery_qcfg(hal).await;
            if let Err(e) = r {
                if e.kind() == Kind::Gone {
                    return Err(e);
                }
                self.detected.fw_cap = self.detected.fw_cap.without(FwCap::ERROR_RECOVERY);
                self.detected.recovery = None;
                hw::ignore(
                    hal,
                    Wait::Optional {
                        req_type: req_type::ERROR_RECOVERY_QCFG,
                    },
                    Err::<(), _>(e),
                );
            }
        }

        // bnxt_hwrm_func_drv_rgtr()
        let cap = self.detected.fw_cap;
        let mut flags = rgtr_flags::VER_16BIT_MODE;
        if cap.contains(FwCap::HOT_RESET) {
            flags |= rgtr_flags::HOT_RESET_SUPPORT;
        }
        let mut events = FuncDrvRgtr::event_bitmap(&event::REGISTERED);
        if cap.contains(FwCap::ERROR_RECOVERY) {
            flags |= rgtr_flags::ERROR_RECOVERY_SUPPORT | rgtr_flags::MASTER_SUPPORT;
        } else {
            let id = event::id::ERROR_RECOVERY as usize;
            events[id / 32] &= !(1 << (id % 32));
        }
        self.exec(
            hal,
            &FuncDrvRgtr {
                flags,
                os_type: self.cfg.os_type,
                version: self.cfg.driver_version,
                async_events: events,
            },
        )
        .await?;

        // bnxt_hwrm_func_qcfg(): Linux ignores its result; the doorbell
        // offset falls back to the generation's.
        match self.exec(hal, &FuncQcfg).await {
            Ok(c) => self.detected.cfg = c,
            Err(e) if e.kind() == Kind::Gone => return Err(e),
            Err(e) => hw::ignore(
                hal,
                Wait::Optional {
                    req_type: req_type::FUNC_QCFG,
                },
                Err::<(), _>(e),
            ),
        }
        self.detected.db_offset = self.db_offset();
        let d = &self.detected;
        log!(
            hal,
            Info,
            "firmware {}.{}.{}.{}, HWRM {}.{}.{}, chip {:#06x} ({:?}), {} TX / {} RX rings",
            d.ver.fw.0,
            d.ver.fw.1,
            d.ver.fw.2,
            d.ver.fw.3,
            d.ver.intf.0,
            d.ver.intf.1,
            d.ver.intf.2,
            d.ver.chip_num,
            d.generation,
            d.caps.max_tx_rings,
            d.caps.max_rx_rings
        );
        lifecycle::enter(hal, &mut self.state, State::Ready);
        Ok(())
    }

    fn take_ver<H: Diag + ?Sized>(&mut self, hal: &H, v: VerInfo) {
        if v.intf.0 < 1 {
            log!(
                hal,
                Warn,
                "HWRM interface {}.{}.{} is older than 1.0.0",
                v.intf.0,
                v.intf.1,
                v.intf.2
            );
        }
        let t = self.cfg.timeouts;
        self.detected.ver = v;
        self.detected.generation = quirks::gen_for(v.chip_num, v.chip_rev, v.chip_metal);
        self.detected.cmd_bound = command_bound(&t, v.def_req_timeout, v.max_req_timeout);
        if v.short_cmd() {
            self.detected.fw_cap |= FwCap::SHORT_CMD;
        }
        if v.dev_caps_cfg & crate::wire::cmd::dev_caps::KONG_MB_CHNL_SUPPORTED != 0 {
            self.detected.fw_cap |= FwCap::KONG_MB_CHNL;
        }
        self.hwrm.configure(Geometry::from_ver(
            v.short_cmd(),
            v.intf.0,
            v.max_req_win_len,
            v.max_ext_req_len,
        ));
    }

    /// `bnxt_try_map_fw_health_reg()`: the hcomm status structure's
    /// signature, through window 3; without one, P5 chips keep their
    /// status at `BNXT_GRC_REG_STATUS_P5`.
    fn try_map_fw_health_reg(&mut self) -> Result<()> {
        let hcomm = RegLoc(HCOMM_STATUS_STRUCT_LOC | RegSpace::Grc as u32);
        let win = HealthRegs::status_only(hcomm).unwrap_or_default();
        win.map(&self.regs);
        let base = hcomm.health_win_off();
        let sig = self.regs.read32(base);
        if sig == u32::MAX {
            return Err(Error::Gone);
        }
        let loc = if sig & HCOMM_STATUS_SIGNATURE_MASK == HCOMM_STATUS_SIGNATURE_VAL {
            let l = self.regs.read32(base + HCOMM_FW_STATUS_LOC);
            if l == u32::MAX {
                return Err(Error::Gone);
            }
            Some(RegLoc(l))
        } else if self.detected.generation.is_p5_plus() {
            Some(RegLoc(STATUS_P5_LOC))
        } else {
            None
        };
        if let Some(l) = loc
            && let Ok(h) = HealthRegs::status_only(l)
        {
            h.map(&self.regs);
            self.detected.health = h;
            self.detected.fw_cap |= FwCap::STATUS_RELIABLE;
        }
        Ok(())
    }

    async fn error_recovery_qcfg<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let r = self.exec(hal, &ErrorRecoveryQcfg).await?;
        if r.flags & recovery_flags::CO_CPU != 0
            && !self.detected.fw_cap.contains(FwCap::KONG_MB_CHNL)
        {
            return Err(Unsupported::CoCpuReset.into());
        }
        if usize::from(r.steps) >= MAX_RESET_STEPS {
            return Err(Unsupported::ResetSteps { count: r.steps }.into());
        }
        let h = HealthRegs::from_recovery(&r)?;
        h.map(&self.regs);
        self.detected.health = h;
        self.detected.fw_cap |= FwCap::STATUS_RELIABLE;
        self.detected.recovery = Some(r);
        Ok(())
    }

    /// `bnxt_alloc_ctx_mem()`: ask the firmware what context memory it
    /// wants (`bnxt_hwrm_func_backing_store_qcaps()`, or per type with
    /// QCAPS_V2), size every type ([`ctx::plan`](crate::ctx::plan)), lay
    /// the tables out in the context memory ([`ctx::write`](fn@crate::ctx::write))
    /// and hand them over (FUNC_BACKING_STORE_CFG, or CFG_V2 per type and
    /// instance). Nothing for a VF or an interface older than 1.9.2; a
    /// legacy QCAPS the firmware fails means it keeps no contexts in host
    /// memory (Linux sends it silently and goes on). Before P5 a firmware
    /// that answers is sent a CFG with nothing enabled, as Linux does.
    async fn alloc_ctx_mem<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        use crate::wire::bs::FuncBackingStoreQcaps;
        if self.detected.ver.spec_code() < 0x10902 || self.cfg.quirks.contains(Quirks::IS_VF) {
            return Ok(());
        }
        let v2 = self.detected.fw_cap.contains(FwCap::BACKING_STORE_V2);
        let cfg = {
            let table = if v2 {
                self.backing_store_qcaps_v2(hal).await?
            } else {
                match self.exec(hal, &FuncBackingStoreQcaps).await {
                    Ok(c) => {
                        crate::wire::bs::CtxCaps::from_legacy(&c, self.detected.queues.max_queues)
                    }
                    Err(e) if e.kind() == Kind::Device => {
                        hw::ignore(
                            hal,
                            Wait::Optional {
                                req_type: req_type::FUNC_BACKING_STORE_QCAPS,
                            },
                            Err::<(), _>(e),
                        );
                        return Ok(());
                    }
                    Err(e) => return Err(e),
                }
            };
            self.prepare_ctx_mem(&table, v2)?
        };
        match cfg {
            Some(c) => self.exec(hal, &c).await,
            None if v2 => self.backing_store_cfg_v2(hal).await,
            None => Ok(()),
        }
    }

    /// The sync half of [`alloc_ctx_mem`](Self::alloc_ctx_mem): plan, lay
    /// out, and build the legacy CFG (`None` for V2, which goes per type).
    fn prepare_ctx_mem(
        &mut self,
        table: &crate::ctx::CapsTable,
        v2: bool,
    ) -> Result<Option<crate::wire::bs::FuncBackingStoreCfg>> {
        use crate::ctx::{self, CtxKind, PlanInput};
        use crate::wire::bs::{CFG_FLAGS_MRAV_RESERVATION_SPLIT, FuncBackingStoreCfg, cfg_enables};
        let legacy_len = FuncBackingStoreCfg::LEN > self.hwrm.geometry().max_ext_req_len;
        if !self.detected.generation.is_p5_plus() {
            // skip_legacy: nothing sized; V2 has nothing valid to send.
            return Ok((!v2).then_some(FuncBackingStoreCfg {
                legacy_len,
                ..FuncBackingStoreCfg::default()
            }));
        }
        let cap = self.detected.fw_cap;
        let plan = ctx::plan(
            table,
            PlanInput {
                rdma: cap.contains(FwCap::ROCE) && self.cfg.roce_contexts,
                sw_res_lmt: cap.contains(FwCap::SW_MAX_RESOURCE_LIMITS),
            },
        )
        .map_err(|t| Fault::ContextCaps { ctx_type: t })?;
        self.detected.backing_store = Some(plan);
        let mem = self.ctx_mem.as_mut().ok_or(Invalid::NoContextMemory)?;
        ctx::write(mem, &plan)?;
        if v2 {
            return Ok(None);
        }
        // bnxt_hwrm_func_backing_store_cfg()
        let dir = |k, i| ctx::pg_dir(&*mem, &plan, k, i);
        let caps = |k: CtxKind| plan.get(k).caps;
        let (qp, vnic) = (caps(CtxKind::Qp), caps(CtxKind::Vnic));
        let mut c = FuncBackingStoreCfg {
            legacy_len,
            enables: plan.enables,
            qp: dir(CtxKind::Qp, 0),
            qp_qp1: qp.split[1] as u16,
            qp_l2: qp.split[0] as u16,
            qp_fast_qpmd: qp.split[2] as u16,
            qp_entry_size: qp.entry_size,
            srq: dir(CtxKind::Srq, 0),
            srq_l2: caps(CtxKind::Srq).split[0] as u16,
            srq_entry_size: caps(CtxKind::Srq).entry_size,
            cq: dir(CtxKind::Cq, 0),
            cq_l2: caps(CtxKind::Cq).split[0] as u16,
            cq_entry_size: caps(CtxKind::Cq).entry_size,
            vnic: dir(CtxKind::Vnic, 0),
            vnic_vnics: vnic.split[0] as u16,
            vnic_ring_tables: vnic.max_entries.saturating_sub(vnic.split[0]) as u16,
            vnic_entry_size: vnic.entry_size,
            stat: dir(CtxKind::Stat, 0),
            stat_entry_size: caps(CtxKind::Stat).entry_size,
            tqm_entry_size: caps(CtxKind::Stqm).entry_size,
            mrav: dir(CtxKind::Mrav, 0),
            mrav_entry_size: caps(CtxKind::Mrav).entry_size,
            tim: dir(CtxKind::Tim, 0),
            tim_entry_size: caps(CtxKind::Tim).entry_size,
            ..FuncBackingStoreCfg::default()
        };
        // "req->stat_num_entries = cpu_to_le32(ctxm->max_entries)"
        c.stat.entries = caps(CtxKind::Stat).max_entries;
        c.tqm[0] = dir(CtxKind::Stqm, 0);
        let fp = caps(CtxKind::Ftqm).instances() as usize;
        for (i, t) in c.tqm.iter_mut().skip(1).take(fp).enumerate() {
            *t = dir(CtxKind::Ftqm, i as u32);
        }
        if c.enables & cfg_enables::MRAV != 0 {
            let m = caps(CtxKind::Mrav);
            let units = m.split[1];
            let num_ah = m.split[0];
            let num_mr = c.mrav.entries.saturating_sub(num_ah);
            if let (Some(mr), Some(ah)) = (num_mr.checked_div(units), num_ah.checked_div(units)) {
                c.mrav.entries = (mr << 16) | ah;
                c.flags |= CFG_FLAGS_MRAV_RESERVATION_SPLIT;
            }
        }
        Ok(Some(c))
    }

    /// `bnxt_hwrm_func_backing_store_qcaps_v2()`: walk the types the
    /// firmware names (`next_valid_type`) up to `BNXT_CTX_V2_MAX`, keeping
    /// the ones this driver configures. A next type that does not move
    /// forward ends the walk (Linux would loop).
    async fn backing_store_qcaps_v2<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
    ) -> Result<crate::ctx::CapsTable> {
        use crate::ctx::{CtxKind, KINDS};
        use crate::wire::bs::{CtxCaps, FuncBackingStoreQcapsV2, ctx_type};
        let mut table = [CtxCaps::default(); KINDS];
        let mut ty = 0u16;
        while ty < ctx_type::V2_MAX {
            let r = self
                .exec(hal, &FuncBackingStoreQcapsV2 { ctx_type: ty })
                .await?;
            if r.caps.valid
                && let Some(k) = CtxKind::of_type(ty)
            {
                table[k as usize] = r.caps;
            }
            if r.next_valid_type <= ty {
                break;
            }
            ty = r.next_valid_type;
        }
        Ok(table)
    }

    /// `bnxt_backing_store_cfg_v2()` without the firmware trace types: one
    /// CFG_V2 per configured type and instance, in type order, the last
    /// carrying `BS_CFG_ALL_DONE`.
    async fn backing_store_cfg_v2<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        for k in crate::ctx::CtxKind::ALL {
            for bit in 0..32u16 {
                if let Some(req) = self.cfg_v2_req(k, bit)? {
                    self.exec(hal, &req).await?;
                }
            }
        }
        Ok(())
    }

    /// The CFG_V2 for instance bit `bit` of `k`, if it is configured
    /// (`bnxt_hwrm_func_backing_store_cfg_v2()`).
    fn cfg_v2_req(
        &self,
        k: crate::ctx::CtxKind,
        bit: u16,
    ) -> Result<Option<crate::wire::bs::FuncBackingStoreCfgV2>> {
        use crate::ctx::{self, CtxKind};
        use crate::wire::bs::{CFG_V2_FLAGS_ALL_DONE, FuncBackingStoreCfgV2};
        let Some(plan) = self.detected.backing_store.as_ref() else {
            return Ok(None);
        };
        let pl = plan.get(k);
        let bmap = match pl.caps.instance_bmap {
            0 => 1,
            b => b,
        };
        if !pl.used || !pl.caps.valid || bmap & (1 << bit) == 0 {
            return Ok(None);
        }
        let j = (bmap & ((1u32 << bit) - 1)).count_ones();
        let last = CtxKind::ALL.iter().rev().find(|k| plan.get(**k).used);
        let mem = self.ctx_mem.as_ref().ok_or(Invalid::NoContextMemory)?;
        let flags = if last == Some(&k) && j + 1 == pl.caps.instances() {
            CFG_V2_FLAGS_ALL_DONE
        } else {
            0
        };
        Ok(Some(FuncBackingStoreCfgV2 {
            ctx_type: k.hsi_type(),
            instance: bit,
            flags,
            pg: ctx::pg_dir(mem, plan, k, j),
            entry_size: pl.caps.entry_size,
            split_cnt: pl.caps.split_cnt,
            split: pl.caps.split,
        }))
    }

    /// `bp->db_offset` (`bnxt_hwrm_func_qcfg()`): P5's fixed PF/VF
    /// offsets, P7's `legacy_l2_db_size_kb`; zero before P5.
    fn db_offset(&self) -> usize {
        match self.detected.generation {
            Gen::P5 => {
                if self.cfg.quirks.contains(Quirks::IS_VF) {
                    DB_VF_OFFSET_P5
                } else {
                    DB_PF_OFFSET_P5
                }
            }
            Gen::P7 => usize::from(self.detected.cfg.legacy_l2_db_size_kb) * 1024,
            _ => 0,
        }
    }

    fn require_up(&self) -> Result<()> {
        match self.state {
            State::Ready | State::Configured | State::Running => Ok(()),
            s => Err(Invalid::NotReady { state: s }.into()),
        }
    }

    /// Reserve rings (`__bnxt_hwrm_reserve_pf_rings()`): only firmware
    /// with the new resource manager wants this; others return `Ok` with
    /// nothing sent. A VF reserves through FUNC_VF_CFG, which this driver
    /// does not send.
    pub async fn reserve<H: Hal + ?Sized>(&mut self, hal: &H, r: Resources) -> Result<()> {
        self.require_up()?;
        if !self.detected.fw_cap.contains(FwCap::NEW_RM) || self.cfg.quirks.contains(Quirks::IS_VF)
        {
            return Ok(());
        }
        let p5 = self.detected.generation.is_p5_plus();
        let mut c = FuncCfgReq::default();
        let mut en = 0;
        if r.tx > 0 {
            en |= cfg_enables::NUM_TX_RINGS;
        }
        if r.rx > 0 {
            en |= cfg_enables::NUM_RX_RINGS;
        }
        if r.stat > 0 {
            en |= cfg_enables::NUM_STAT_CTXS;
        }
        if r.vnic > 0 {
            en |= cfg_enables::NUM_VNICS;
        }
        if r.rss_ctx > 0 {
            en |= cfg_enables::NUM_RSSCOS_CTXS;
        }
        if p5 {
            if r.nq > 0 {
                en |= cfg_enables::NUM_MSIX;
            }
            if r.cp > 0 {
                en |= cfg_enables::NUM_CMPL_RINGS;
            }
            c.num_cmpl_rings = r.cp;
            c.num_msix = r.nq;
        } else {
            if r.cp > 0 {
                en |= cfg_enables::NUM_CMPL_RINGS;
            }
            if r.grp > 0 {
                en |= cfg_enables::NUM_HW_RING_GRPS;
            }
            c.num_cmpl_rings = r.cp;
            c.num_hw_ring_grps = r.grp;
        }
        c.enables = en;
        c.num_tx_rings = r.tx;
        c.num_rx_rings = r.rx;
        c.num_stat_ctxs = r.stat;
        c.num_vnics = r.vnic;
        c.num_rsscos_ctxs = r.rss_ctx;
        self.exec(hal, &c).await
    }

    // ----------------------------------------------------------------
    // Statistics contexts and rings
    // ----------------------------------------------------------------

    /// A statistics context DMA'ing `len` bytes of counters to `addr`
    /// every `Config::stats_period_ms` (`bnxt_hwrm_stat_ctx_alloc()`).
    pub async fn alloc_stat_ctx<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        addr: BusAddr,
        len: u16,
    ) -> Result<u32> {
        self.require_up()?;
        self.exec(
            hal,
            &StatCtxAlloc {
                stats_dma_addr: addr.0,
                update_period_ms: self.cfg.stats_period_ms,
                stats_dma_length: len,
            },
        )
        .await
    }

    /// STAT_CTX_FREE.
    pub async fn free_stat_ctx<H: Hal + ?Sized>(&mut self, hal: &H, id: u32) -> Result<()> {
        self.exec(hal, &StatCtxFree(id)).await
    }

    fn ring_alloc_count<H: Diag + ?Sized>(&mut self, hal: &H) {
        self.rings += 1;
        if self.state == State::Ready {
            lifecycle::enter(hal, &mut self.state, State::Configured);
        }
    }

    fn ring_free_count<H: Diag + ?Sized>(&mut self, hal: &H) {
        self.rings = self.rings.saturating_sub(1);
        if self.rings == 0 && self.state == State::Configured {
            lifecycle::enter(hal, &mut self.state, State::Ready);
        }
    }

    async fn free_ring<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        ring_type: RingType,
        ring_id: u16,
    ) -> Result<()> {
        self.exec(hal, &RingFree { ring_type, ring_id }).await
    }

    /// Free rings while unwinding a failed allocation (Linux frees them
    /// later and ignores the results).
    async fn unwind<H: Hal + ?Sized>(&mut self, hal: &H, rings: &[(RingType, u16)]) {
        for &(t, id) in rings {
            let r = self.free_ring(hal, t, id).await;
            hw::ignore(
                hal,
                Wait::Teardown {
                    req_type: req_type::RING_FREE,
                },
                r,
            );
        }
    }

    /// Allocate `nq` on interrupt `logical_id`: an NQ on P5 and later, a
    /// completion ring before (`bnxt_hwrm_ring_alloc()`'s first loop),
    /// then tell the device how far it is consumed (`bnxt_db_nq()`). Arm
    /// it with [`Nq::arm`] when the vector is ready.
    pub async fn alloc_nq<H, M2, D2>(
        &mut self,
        hal: &H,
        nq: &mut Nq<M2, D2>,
        logical_id: u16,
    ) -> Result<u16>
    where
        H: Hal + ?Sized,
        M2: Mmio,
        D2: DmaBuffer,
    {
        self.require_up()?;
        if nq.ids().is_some() {
            return Err(Invalid::Allocated.into());
        }
        let p5 = self.detected.generation.is_p5_plus();
        let mem = nq.mem(p5);
        let (ty, kind) = if p5 {
            (RingType::Nq, DbRing::Nq)
        } else {
            (RingType::L2Cmpl, DbRing::Cq)
        };
        let mut c = RingAlloc::new(ty, mem.addr, 1 << nq.log_size(), logical_id);
        c.page_size = mem.page_size;
        c.page_tbl_depth = mem.depth;
        c.int_mode = INT_MODE_MSIX;
        let id = self.exec(hal, &c).await?;
        nq.activate(NqIds {
            ring: id,
            db: self.doorbell(kind, logical_id, id, nq.log_size()),
        });
        nq.update(hal);
        self.ring_alloc_count(hal);
        Ok(id)
    }

    /// RING_FREE for `nq`, which forgets its names and index.
    pub async fn free_nq<H, M2, D2>(&mut self, hal: &H, nq: &mut Nq<M2, D2>) -> Result<()>
    where
        H: Hal + ?Sized,
        M2: Mmio,
        D2: DmaBuffer,
    {
        let Some(ids) = nq.ids() else { return Ok(()) };
        let ty = if self.detected.generation.is_p5_plus() {
            RingType::Nq
        } else {
            RingType::L2Cmpl
        };
        let r = self.free_ring(hal, ty, ids.ring).await;
        nq.deactivate();
        self.ring_free_count(hal);
        r
    }

    /// Deliver the firmware's async events to `nq`
    /// (`bnxt_hwrm_set_async_event_cr()`, FUNC_CFG `async_event_cr`).
    pub async fn set_async_event_ring<H, M2, D2>(&mut self, hal: &H, nq: &Nq<M2, D2>) -> Result<()>
    where
        H: Hal + ?Sized,
        M2: Mmio,
        D2: DmaBuffer,
    {
        self.require_up()?;
        let id = nq.ring_id().ok_or(Invalid::NotAllocated)?;
        self.exec(
            hal,
            &FuncCfgReq {
                enables: cfg_enables::ASYNC_EVENT_CR,
                async_event_cr: id,
                ..FuncCfgReq::default()
            },
        )
        .await
    }

    fn doorbell(&self, ring: DbRing, logical_id: u16, xid: u16, log: u8) -> Doorbell {
        Doorbell::new(
            self.detected.db_format(),
            ring,
            logical_id,
            xid,
            log,
            self.detected.db_offset,
        )
    }

    fn cq_alloc(&self, mem: crate::ring::RingMem, log: u8, rc: &RingCfg) -> Result<RingAlloc> {
        let mut c = RingAlloc::new(RingType::L2Cmpl, mem.addr, 1 << log, rc.logical_id);
        c.page_size = mem.page_size;
        c.page_tbl_depth = mem.depth;
        if self.detected.generation.is_p5_plus() {
            c.nq_ring_id = rc.nq.ok_or(Invalid::NoNq)?;
            c.cq_handle = rc.handle;
            c.enables |= ring_enables::NQ_RING_ID_VALID;
        } else {
            c.int_mode = INT_MODE_MSIX;
        }
        Ok(c)
    }

    /// Allocate `tx`'s completion ring and TX ring
    /// (`bnxt_hwrm_cp_ring_alloc_p5()`, `bnxt_hwrm_tx_ring_alloc()`).
    /// Arm the completion ring with [`TxQueue::rearm`] to get completions
    /// signalled.
    pub async fn alloc_tx<H, M2, D2>(
        &mut self,
        hal: &H,
        tx: &mut TxQueue<M2, D2>,
        rc: RingCfg,
    ) -> Result<TxIds>
    where
        H: Hal + ?Sized,
        M2: Mmio,
        D2: DmaBuffer,
    {
        self.require_up()?;
        if tx.ids().is_some() {
            return Err(Invalid::Allocated.into());
        }
        let p5 = self.detected.generation.is_p5_plus();
        let (bmem, cmem) = tx.mems(p5);
        let (log, cq_log) = (tx.log_size(), tx.cq_log_size());
        let cq = self.exec(hal, &self.cq_alloc(cmem, cq_log, &rc)?).await?;
        let mut t = RingAlloc::new(RingType::Tx, bmem.addr, 1 << log, rc.logical_id);
        t.page_size = bmem.page_size;
        t.page_tbl_depth = bmem.depth;
        t.cmpl_ring_id = cq;
        t.stat_ctx_id = rc.stat_ctx;
        t.queue_id = u16::from(self.detected.queues.queue_id0);
        let ring = match self.exec(hal, &t).await {
            Ok(id) => id,
            Err(e) => {
                self.unwind(hal, &[(RingType::L2Cmpl, cq)]).await;
                return Err(e);
            }
        };
        let ids = TxIds {
            ring,
            cq,
            tx_db: self.doorbell(DbRing::Tx, rc.logical_id, ring, log),
            cq_db: self.doorbell(DbRing::Cq, rc.logical_id, cq, cq_log),
        };
        tx.activate(ids);
        self.ring_alloc_count(hal);
        Ok(ids)
    }

    /// RING_FREE for `tx`'s rings, which forgets its names and indices
    /// (its BDs are the caller's to release).
    pub async fn free_tx<H, M2, D2>(&mut self, hal: &H, tx: &mut TxQueue<M2, D2>) -> Result<()>
    where
        H: Hal + ?Sized,
        M2: Mmio,
        D2: DmaBuffer,
    {
        let Some(ids) = tx.ids() else { return Ok(()) };
        let a = self.free_ring(hal, RingType::Tx, ids.ring).await;
        let b = self.free_ring(hal, RingType::L2Cmpl, ids.cq).await;
        tx.deactivate();
        self.ring_free_count(hal);
        a.and(b)
    }

    /// Allocate `rx`'s rings: on P5 and later the RX ring, its completion
    /// ring and the aggregation ring, each naming the NQ; before P5 the
    /// completion ring, the RX ring, the aggregation ring and a ring
    /// group (`bnxt_hwrm_rx_ring_alloc()`, `bnxt_hwrm_rx_agg_ring_alloc()`,
    /// `bnxt_set_rx_ring_params_p5()`, `bnxt_hwrm_ring_grp_alloc()`). Then
    /// publish the buffers posted so far (`bnxt_db_write(rx_db, rx_prod)`).
    pub async fn alloc_rx<H, M2, D2>(
        &mut self,
        hal: &H,
        rx: &mut RxQueue<M2, D2>,
        rc: RingCfg,
    ) -> Result<RxIds>
    where
        H: Hal + ?Sized,
        M2: Mmio,
        D2: DmaBuffer,
    {
        self.require_up()?;
        if rx.ids().is_some() {
            return Err(Invalid::Allocated.into());
        }
        let p5 = self.detected.generation.is_p5_plus();
        if p5 && rc.nq.is_none() {
            return Err(Invalid::NoNq.into());
        }
        let (bmem, cmem, amem) = rx.mems(p5);
        let (log, cq_log) = (rx.log_size(), rx.cq_log_size());
        let rx_req = |ty, mem: crate::ring::RingMem, entries, lid, buf| {
            let mut c = RingAlloc::new(ty, mem.addr, entries, lid);
            c.page_size = mem.page_size;
            c.page_tbl_depth = mem.depth;
            if p5 {
                c.enables |= ring_enables::RX_BUF_SIZE_VALID | ring_enables::NQ_RING_ID_VALID;
                c.rx_buf_size = buf;
                c.stat_ctx_id = rc.stat_ctx;
                c.nq_ring_id = rc.nq.unwrap_or(INVALID_RING);
            }
            c
        };
        let mut done: [(RingType, u16); 3] = [(RingType::Rx, 0); 3];
        let mut n = 0;
        let r = async {
            let (ring, cq) = if p5 {
                let ring = self
                    .exec(
                        hal,
                        &rx_req(RingType::Rx, bmem, 1 << log, rc.logical_id, rx.buf_size()),
                    )
                    .await?;
                done[n] = (RingType::Rx, ring);
                n += 1;
                let cq = self.exec(hal, &self.cq_alloc(cmem, cq_log, &rc)?).await?;
                done[n] = (RingType::L2Cmpl, cq);
                n += 1;
                (ring, cq)
            } else {
                let cq = self.exec(hal, &self.cq_alloc(cmem, cq_log, &rc)?).await?;
                done[n] = (RingType::L2Cmpl, cq);
                n += 1;
                let ring = self
                    .exec(hal, &rx_req(RingType::Rx, bmem, 1 << log, rc.logical_id, 0))
                    .await?;
                done[n] = (RingType::Rx, ring);
                n += 1;
                (ring, cq)
            };
            let agg = match (amem, rx.agg_log_size()) {
                (Some(mem), Some(alog)) => {
                    let ty = if p5 { RingType::RxAgg } else { RingType::Rx };
                    let mut c = rx_req(ty, mem, 1 << alog, rc.agg_logical_id, rx.agg_buf_size());
                    if p5 {
                        c.rx_ring_id = ring;
                        c.enables |= ring_enables::RX_RING_ID_VALID;
                    }
                    let a = self.exec(hal, &c).await?;
                    done[n] = (ty, a);
                    n += 1;
                    Some((a, alog))
                }
                _ => None,
            };
            let group = if p5 {
                None
            } else {
                Some(
                    self.exec(
                        hal,
                        &RingGrpAlloc {
                            cr: cq,
                            rr: ring,
                            ar: agg.map_or(INVALID_RING, |a| a.0),
                            sc: rc.stat_ctx as u16,
                        },
                    )
                    .await?,
                )
            };
            Ok::<_, Error>(RxIds {
                ring,
                cq,
                agg: agg.map(|a| a.0),
                group,
                rx_db: self.doorbell(DbRing::Rx, rc.logical_id, ring, log),
                cq_db: self.doorbell(DbRing::Cq, rc.logical_id, cq, cq_log),
                agg_db: agg.map(|(a, alog)| self.doorbell(DbRing::Rx, rc.agg_logical_id, a, alog)),
            })
        }
        .await;
        match r {
            Ok(ids) => {
                rx.activate(ids);
                rx.ring(hal);
                self.ring_alloc_count(hal);
                Ok(ids)
            }
            Err(e) => {
                if e.kind() != Kind::Gone {
                    let rings = done;
                    self.unwind(hal, &rings[..n]).await;
                }
                Err(e)
            }
        }
    }

    /// Free `rx`'s ring group and rings, which forgets its names and
    /// indices (its buffers are the caller's).
    pub async fn free_rx<H, M2, D2>(&mut self, hal: &H, rx: &mut RxQueue<M2, D2>) -> Result<()>
    where
        H: Hal + ?Sized,
        M2: Mmio,
        D2: DmaBuffer,
    {
        let Some(ids) = rx.ids() else { return Ok(()) };
        let mut r = Ok(());
        if let Some(g) = ids.group {
            r = r.and(self.exec(hal, &RingGrpFree(g)).await);
        }
        if let Some(a) = ids.agg {
            let ty = if self.detected.generation.is_p5_plus() {
                RingType::RxAgg
            } else {
                RingType::Rx
            };
            r = r.and(self.free_ring(hal, ty, a).await);
        }
        r = r.and(self.free_ring(hal, RingType::Rx, ids.ring).await);
        r = r.and(self.free_ring(hal, RingType::L2Cmpl, ids.cq).await);
        rx.deactivate();
        self.ring_free_count(hal);
        r
    }

    // ----------------------------------------------------------------
    // VNICs, filters
    // ----------------------------------------------------------------

    /// A VNIC delivering to `rx` (`bnxt_hwrm_vnic_alloc()` +
    /// `bnxt_hwrm_vnic_cfg()`): the first is the function's default.
    pub async fn alloc_vnic<H, M2, D2>(&mut self, hal: &H, rx: &RxQueue<M2, D2>) -> Result<Vnic>
    where
        H: Hal + ?Sized,
        M2: Mmio,
        D2: DmaBuffer,
    {
        self.require_up()?;
        let ids = rx.ids().ok_or(Invalid::NotAllocated)?;
        let target = match ids.group {
            Some(g) if !self.detected.generation.is_p5_plus() => VnicTarget::Group(g as u16),
            _ => VnicTarget::Rings {
                rx: ids.ring,
                cmpl: ids.cq,
            },
        };
        let id = self
            .exec(
                hal,
                &VnicAlloc {
                    default: self.vnics == 0,
                },
            )
            .await?;
        let cfg = VnicCfg {
            vnic_id: id as u16,
            target,
            mru: self.cfg.mtu + VLAN_ETH_HLEN,
        };
        if let Err(e) = self.exec(hal, &cfg).await {
            if e.kind() != Kind::Gone {
                let r = self.exec(hal, &VnicFree(id)).await;
                hw::ignore(
                    hal,
                    Wait::Teardown {
                        req_type: req_type::VNIC_FREE,
                    },
                    r,
                );
            }
            return Err(e);
        }
        self.vnics += 1;
        lifecycle::enter(hal, &mut self.state, State::Running);
        Ok(Vnic { id })
    }

    /// VNIC_FREE.
    pub async fn free_vnic<H: Hal + ?Sized>(&mut self, hal: &H, vnic: Vnic) -> Result<()> {
        let r = self.exec(hal, &VnicFree(vnic.id)).await;
        self.vnics = self.vnics.saturating_sub(1);
        if self.vnics == 0 && self.state == State::Running {
            let to = if self.rings == 0 {
                State::Ready
            } else {
                State::Configured
            };
            lifecycle::enter(hal, &mut self.state, to);
        }
        r
    }

    /// Steer frames for `mac` to `vnic` (`bnxt_hwrm_l2_filter_alloc()`).
    pub async fn add_l2_filter<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        vnic: Vnic,
        mac: eth::MacAddr,
    ) -> Result<L2Filter> {
        self.require_up()?;
        let id = self
            .exec(
                hal,
                &L2FilterAlloc {
                    mac: mac.octets(),
                    vnic_id: vnic.id as u16,
                    outermost: true,
                },
            )
            .await?;
        Ok(L2Filter { id })
    }

    /// CFA_L2_FILTER_FREE.
    pub async fn free_l2_filter<H: Hal + ?Sized>(&mut self, hal: &H, f: L2Filter) -> Result<()> {
        self.exec(hal, &L2FilterFree(f.id)).await
    }

    /// Set what else `vnic` accepts ([`rx_mask`](crate::wire::cmd::rx_mask)
    /// bits: broadcast, all multicast, promiscuous;
    /// `bnxt_hwrm_cfa_l2_set_rx_mask()`, sent silently).
    pub async fn set_rx_mask<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        vnic: Vnic,
        mask: u32,
    ) -> Result<()> {
        self.require_up()?;
        self.exec(
            hal,
            &SetRxMask {
                vnic_id: vnic.id,
                mask,
            },
        )
        .await
    }

    // ----------------------------------------------------------------
    // Link and events
    // ----------------------------------------------------------------

    /// PORT_PHY_QCFG (`bnxt_update_link()`): the link now.
    pub async fn update_link<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<Link> {
        self.require_up()?;
        let l = self.exec(hal, &PortPhyQcfg).await?;
        if l.is_up() != self.link.is_up() {
            if l.is_up() {
                log!(
                    hal,
                    Info,
                    "link up, {} Mb/s, {} duplex",
                    l.speed_mbps,
                    if l.full_duplex { "full" } else { "half" }
                );
            } else {
                log!(hal, Info, "link down");
            }
        }
        self.link = l;
        Ok(l)
    }

    /// Apply an async event (`bnxt_async_event_process()`). Never waits
    /// or logs: the event ring's owner may call it with the controller
    /// owner's exclusion.
    pub fn on_event(&mut self, ev: AsyncEvent) -> Reaction {
        let t = self.cfg.timeouts;
        match ev {
            AsyncEvent::Link { .. } => Reaction::QueryLink,
            AsyncEvent::ResetNotify {
                fatal,
                min_dsecs,
                max_dsecs,
                ..
            } => {
                if self.detected.recovery.is_none() && self.detected.health.status.is_none() {
                    // "if (!bp->fw_health) goto async_event_process_exit": Linux
                    // has fw_health once a status register is mapped.
                    return Reaction::None;
                }
                Reaction::Escalate(Escalation::Recover {
                    cause: Cause::ResetNotify { fatal },
                    min_wait: dsecs(u32::from(min_dsecs), t.fw_reset_min),
                    max_wait: dsecs(u32::from(max_dsecs), t.fw_reset_max),
                })
            }
            AsyncEvent::ErrorRecovery { enabled, primary } => {
                if self.detected.recovery.is_none() {
                    Reaction::None
                } else {
                    Reaction::Watchdog { enabled, primary }
                }
            }
            AsyncEvent::PfDriverUnload
            | AsyncEvent::PortConnNotAllowed { .. }
            | AsyncEvent::Other(_) => Reaction::None,
        }
    }

    // ----------------------------------------------------------------
    // Teardown and recovery
    // ----------------------------------------------------------------

    /// FUNC_DRV_UNRGTR (`bnxt_hwrm_func_drv_unrgtr()`). Free rings and
    /// VNICs first.
    pub async fn close<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        if matches!(self.state, State::New | State::Closed) {
            return Ok(());
        }
        let r = self.exec(hal, &FuncDrvUnrgtr).await;
        if r.is_ok() || self.state != State::Failed {
            lifecycle::enter(hal, &mut self.state, State::Closed);
        }
        r
    }

    /// Bring the firmware back after an [`Escalation::Recover`]
    /// (`bnxt_fw_reset_task()`): the caller has stopped its queues. A
    /// primary function whose firmware wants a host reset writes the
    /// reset sequence (`bnxt_reset_all()`) after `master_func_wait`; any
    /// other waits `normal_func_wait`. Then `min_wait`, then VER_GET
    /// every [`Timeouts::fw_poll`] until it answers or `max_wait` passes.
    /// Ends [`State::New`]: forget every queue's names
    /// (`free_*` without the device, or new queues), then
    /// [`enable`](Self::enable) and allocate again.
    pub async fn recover<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        primary: bool,
        min_wait: Duration,
        max_wait: Duration,
    ) -> Result<()> {
        lifecycle::enter(hal, &mut self.state, State::Resetting);
        self.hwrm.reset();
        self.rings = 0;
        self.vnics = 0;
        let t = self.cfg.timeouts;
        let rec = self.detected.recovery;
        let pre = rec.map_or(Duration::ZERO, |r| {
            if primary {
                if r.flags & recovery_flags::CO_CPU != 0 {
                    Duration::ZERO
                } else {
                    dsecs(r.master_func_wait_dsecs, Duration::ZERO)
                }
            } else {
                dsecs(r.normal_func_wait_dsecs, Duration::ZERO)
            }
        });
        if pre > Duration::ZERO {
            hal.sleep(pre).await;
        }
        if primary
            && self.cfg.recovery == Recovery::Linux
            && let Some(r) = rec
        {
            if r.flags & recovery_flags::HOST != 0 {
                self.reset_all(hal, &r).await?;
            } else if r.flags & recovery_flags::CO_CPU != 0 {
                return Err(self.fail(hal, Unsupported::CoCpuReset.into()));
            }
        }
        hal.sleep(min_wait).await;
        // BNXT_FW_RESET_STATE_POLL_FW: bnxt_hwrm_poll() until it answers.
        let mut w = Paced::start(hal, Wait::FwReady, Bound::new(max_wait, t.fw_poll));
        loop {
            match self.exec(hal, &VerGet).await {
                Ok(_) => break w.ready(()),
                Err(e) if e.kind() == Kind::Gone => {
                    drop(w);
                    return Err(self.fail(hal, e));
                }
                Err(_) => {
                    self.hwrm.reset();
                    if let Err(e) = w.not_yet_unread().await {
                        let e = Error::from(e);
                        lifecycle::enter(hal, &mut self.state, State::Failed);
                        return Err(e);
                    }
                }
            }
        }
        self.hwrm.reset();
        lifecycle::enter(hal, &mut self.state, State::New);
        Ok(())
    }

    /// The host reset sequence (`bnxt_reset_all()`, `bnxt_fw_reset_writel()`):
    /// GRC locations through window 2, BAR0 directly, each followed by its
    /// delay.
    async fn reset_all<H: Hal + ?Sized>(&mut self, hal: &H, r: &RecoveryCfg) -> Result<()> {
        for st in r.reset.iter().take(usize::from(r.steps)) {
            let l = RegLoc(st.reg);
            match l.space() {
                RegSpace::Grc => {
                    self.regs.write32(
                        GRCPF_REG_WINDOW_BASE_OUT.offset + 4,
                        l.offset() & crate::regs::GRC_BASE_MASK,
                    );
                    let off = (l.offset() & crate::regs::GRC_OFFSET_MASK) as usize + RESET_WIN_BASE;
                    self.regs.write32(off, st.val);
                }
                RegSpace::Bar0 => self.regs.write32(l.offset() as usize, st.val),
                RegSpace::Cfg | RegSpace::Bar1 => {
                    return Err(Unsupported::RegSpace { loc: st.reg }.into());
                }
            }
            if st.delay_ms > 0 {
                hal.sleep(ms(u64::from(st.delay_ms))).await;
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn command_bound_follows_ver_get() {
        let t = Timeouts::LINUX;
        assert_eq!(command_bound(&t, 0, 0).limit, ms(500));
        assert_eq!(command_bound(&t, 2000, 0).limit, ms(2000));
        assert_eq!(command_bound(&t, 9000, 5).limit, s(5));
        assert_eq!(scaled(t.hwrm, 4).limit, ms(2000));
        assert_eq!(dsecs(0, s(2)), s(2));
        assert_eq!(dsecs(15, s(2)), ms(1500));
    }
}
