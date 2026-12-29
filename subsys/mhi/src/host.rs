//! The MHI host: [`Config`] and [`Timeouts`], the context arrays, the
//! command ring and the event rings, and the state machine that `pm.c`,
//! `boot.c`, `init.c` and `main.c` run on interrupts and workqueues,
//! driven here by polling.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Host::new`] | `mhi_register_controller()` (no I/O) |
//! | [`Host::prepare`] | `mhi_prepare_for_power_up()`, `mhi_init_dev_ctxt()` |
//! | [`Host::power_up`] | `mhi_async_power_up()` + `mhi_sync_power_up()` + the `st_worker` transitions it queues (`mhi_fw_load_handler()`, `mhi_ready_state_transition()`, `mhi_pm_m0_transition()`, `mhi_download_amss_image()`, `mhi_pm_mission_mode_transition()`) |
//! | [`Host::poll_ctrl`] / [`Host::poll_data`] | `mhi_process_ctrl_ev_ring()` / `mhi_process_data_event_ring()`, one element at a time |
//! | [`Host::send_cmd`] | `mhi_send_cmd()` |
//! | [`Host::start_channel`] / [`stop_channel`](Host::stop_channel) / [`reset_channel`](Host::reset_channel) | `mhi_prepare_channel()` / `mhi_update_channel_state()` / `mhi_unprepare_channel()` |
//! | [`Host::queue`] | `mhi_queue()` + `mhi_gen_tre()` + `mhi_ring_chan_db()` |
//! | [`Host::complete`] | `parse_xfer_event()` |
//! | [`Host::wake_get`] / [`wake_put`](Host::wake_put) | `mhi_assert_dev_wake()` / `mhi_deassert_dev_wake()` |
//! | [`IrqHandle::take_irq`] + [`Host::on_irq`] | `mhi_intvec_handler()` + `mhi_intvec_threaded_handler()` |
//! | [`Host::recover`] | `mhi_pm_sys_error_transition()` and the PBL/READY transition it queues |
//! | [`Host::rddm_prepare`] / [`rddm_download`](Host::rddm_download) / [`force_rddm`](Host::force_rddm) | `mhi_rddm_prepare()` / `mhi_download_rddm_image()` / `mhi_force_rddm_mode()` |
//! | [`Host::power_down`] | `mhi_power_down()` + `mhi_pm_disable_transition()` |

use hw::time::ms;
use hw::wait::{self, Bound, Paced};
use hw::{Barrier, Diag, DmaBuffer, Fence, Hal, Mmio, Segment, Sleep, Slot, Window, lifecycle};

use crate::chan::{Channel, Xfer};
use crate::config::{ControllerConfig, DbMode, ErType, FwLoad, channel_allowed};
use crate::error::{Error, Fault, Invalid, Result, Wait};
use crate::image::{Bhie, Image, write_vector_table};
use crate::pm::{DB_ACCESS, PmState, Wake, tryset};
use crate::regs::{
    BHI_ERRCODE, BHI_ERRDBG1, BHI_ERRDBG2, BHI_ERRDBG3, BHI_EXECENV, BHI_IMGADDR_HIGH,
    BHI_IMGADDR_LOW, BHI_IMGSIZE, BHI_IMGTXDB, BHI_INTVEC, BHI_SERIALNU, BHI_STATUS,
    BHI_STATUS_ERROR, BHI_TXDB_SEQNUM_BMSK, BHIE_RXVECADDR_HIGH, BHIE_RXVECADDR_LOW, BHIE_RXVECDB,
    BHIE_RXVECSIZE, BHIE_RXVECSTATUS, BHIE_STATUS_XFER_COMPL, BHIE_TXVECADDR_HIGH,
    BHIE_TXVECADDR_LOW, BHIE_TXVECDB, BHIE_TXVECSIZE, BHIE_TXVECSTATUS, BHIEOFF, BHIOFF, BhiStatus,
    CCABAP_HIGHER, CCABAP_LOWER, CHDBOFF, CRCBAP_HIGHER, CRCBAP_LOWER, CRDB_LOWER, DB_STRIDE,
    ECABAP_HIGHER, ECABAP_LOWER, ERDBOFF, MHI_DEV_WAKE_DB, MHI_SOC_RESET_REQ, MHICFG, MHICTRL,
    MHICTRLBASE_HIGHER, MHICTRLBASE_LOWER, MHICTRLLIMIT_HIGHER, MHICTRLLIMIT_LOWER,
    MHIDATABASE_HIGHER, MHIDATABASE_LOWER, MHIDATALIMIT_HIGHER, MHIDATALIMIT_LOWER, MHISTATUS,
    MHIVER, Mhicfg, Mhictrl, Mhistatus, VecDb, VecStatus,
};
use crate::ring::{MhiRing, ring_align, ring_bytes};
use crate::wire::context::off;
use crate::wire::types::ertype;
use crate::wire::{
    CTX_SIZE, ChCfg, ChState, Command, Context, ELEMENT_SIZE, Ee, Element, EvCode, Event, Intmod,
    MhiState, Transfer, Tre, TreFlags,
};

/// `MHI_TIMEOUT_MS`: the core's default bound.
pub const MHI_TIMEOUT_MS: u32 = 1000;
/// `CMD_EL_PER_RING`: elements of the primary command ring.
pub const CMD_ELEMENTS: u32 = 128;
/// Alignment of the context arrays inside the context buffer.
pub const CTX_ALIGN: u64 = 64;

/// Every bounded wait. Linux polls register fields every 25 ms
/// (`interval_us = 25000`) and waits on its state event for the rest; the
/// event waits here poll every millisecond (a sleep may end early on an
/// interrupt, so `poll` is a latency bound).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `MHICTRL.RESET` to clear (`timeout_ms`).
    pub reset: Bound,
    /// `MHISTATUS.READY` (`ready_timeout_ms`, else `timeout_ms`).
    pub ready: Bound,
    /// A BHI transfer (`timeout_ms`).
    pub bhi: Bound,
    /// A BHIe transfer (`timeout_ms`).
    pub bhie: Bound,
    /// READY to mission mode (`mhi_sync_power_up()`: `ready_timeout_ms`,
    /// else `timeout_ms`).
    pub mission_mode: Bound,
    /// A command completion (`timeout_ms`).
    pub cmd: Bound,
    /// The PM state to reach M0 (`timeout_ms`).
    pub m0: Bound,
    /// The RDDM download and RDDM entry (`timeout_ms`).
    pub rddm: Bound,
}

impl Timeouts {
    /// The bounds for a controller whose `timeout_ms` and
    /// `ready_timeout_ms` are as given.
    #[must_use]
    pub const fn from_ms(timeout_ms: u32, ready_timeout_ms: Option<u32>) -> Self {
        let t = ms(timeout_ms as u64);
        let ready = match ready_timeout_ms {
            Some(r) => ms(r as u64),
            None => t,
        };
        let reg = ms(25);
        let ev = ms(1);
        Self {
            reset: Bound::new(t, reg),
            ready: Bound::new(ready, reg),
            bhi: Bound::new(t, ev),
            bhie: Bound::new(t, ev),
            mission_mode: Bound::new(ready, ev),
            cmd: Bound::new(t, ev),
            m0: Bound::new(t, ev),
            rddm: Bound::new(t, ev),
        }
    }
    /// `MHI_TIMEOUT_MS` everywhere.
    pub const LINUX: Self = Self::from_ms(MHI_TIMEOUT_MS, None);
    /// The bounds `c` asks for.
    #[must_use]
    pub const fn for_config(c: &ControllerConfig) -> Self {
        Self::from_ms(c.timeout_ms, c.ready_timeout_ms)
    }
}

/// What the controller driver supplies besides its register region
/// (`struct mhi_controller`'s parameters).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The channel and event ring tables.
    pub controller: &'static ControllerConfig,
    /// `reg_len`: bytes of the register region (offset checks).
    pub reg_len: usize,
    /// How the firmware goes down (`fbc_download`, `seg_len`).
    pub fw_load: FwLoad,
    /// `sbl_size`: the most of the file BHI sends in an FBC load.
    pub sbl_size: u32,
    /// `seg_len`: BHIe segment size.
    pub seg_len: u32,
    /// `iova_start`: the device's DMA window base.
    pub iova_start: u64,
    /// `iova_stop`: its last address.
    pub iova_stop: u64,
    /// `rddm_size != 0`: the controller collects RAM dumps.
    pub rddm: bool,
    /// The wait bounds.
    pub timeouts: Timeouts,
}

impl Config {
    /// Linux's defaults for a controller: a BHI load, a 32-bit window,
    /// no RDDM, the controller's own timeouts.
    #[must_use]
    pub const fn new(controller: &'static ControllerConfig, reg_len: usize) -> Self {
        Self {
            controller,
            reg_len,
            fw_load: FwLoad::Bhi,
            sbl_size: 0,
            seg_len: 0,
            iova_start: 0,
            iova_stop: 0xffff_ffff,
            rddm: false,
            timeouts: Timeouts::for_config(controller),
        }
    }
}

/// Where the three context arrays sit in the context buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CtxLayout {
    /// Offset of the channel context array (`max_channels` entries).
    pub chan: usize,
    /// Offset of the event context array.
    pub event: usize,
    /// Offset of the command context.
    pub cmd: usize,
    /// Bytes the context buffer needs.
    pub len: usize,
}

const fn align_up(v: usize, a: usize) -> usize {
    v.div_ceil(a) * a
}

impl CtxLayout {
    /// The layout for `c`.
    #[must_use]
    pub const fn of(c: &ControllerConfig) -> Self {
        let a = CTX_ALIGN as usize;
        let chan = 0;
        let event = align_up(c.max_channels as usize * CTX_SIZE, a);
        let cmd = event + align_up(c.events.len() * CTX_SIZE, a);
        Self {
            chan,
            event,
            cmd,
            len: cmd + align_up(CTX_SIZE, a),
        }
    }
}

/// The host's lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Attached; nothing touched.
    New,
    /// Contexts written, BHI located (`mhi_prepare_for_power_up()`).
    Prepared,
    /// Powering up: firmware load, READY, M0, waiting for mission mode.
    Booting,
    /// Mission mode.
    Mission,
    /// Powered down.
    Off,
    /// A wait failed, the device reported an error, or it left the bus.
    Failed,
}

hw::staged! {
    State {
        New => Attached,
        Prepared => Handoff,
        Booting => Reset,
        Mission => Running,
        Off => Stopped,
        Failed => Failed,
    }
}

/// What the host learnt from the device.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Detected {
    /// `MHIVER`.
    pub version: u32,
    /// `BHIOFF`.
    pub bhi_off: u32,
    /// `BHIEOFF` (0 when not read).
    pub bhie_off: u32,
    /// `CHDBOFF`.
    pub chdb_off: u32,
    /// `ERDBOFF`.
    pub erdb_off: u32,
    /// `BHI_SERIALNU` (`serial_number`).
    pub serial: u32,
    /// M0 transitions seen (`mhi_cntrl->M0`).
    pub m0: u32,
}

/// `mhi_fw_load_error_dump()`'s registers, as data.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct BhiError {
    /// `BHI_ERRCODE`.
    pub code: u32,
    /// `BHI_ERRDBG1..3`.
    pub dbg: [u32; 3],
}

/// What a completed RDDM download reported.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RddmStatus {
    /// The sequence id the device echoed.
    pub seq: u32,
}

/// One control event, after the host applied it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CtrlEvent {
    /// A state change other than SYS_ERR (M0, M1, M3, ..), applied.
    State(MhiState),
    /// The device reported SYS_ERR; the PM state is `SYS_ERR_DETECT`.
    SysErr,
    /// An EE change other than RDDM, applied.
    Ee(Ee),
    /// The device entered RDDM (`MHI_CB_EE_RDDM`).
    Rddm,
    /// A command completed.
    CmdDone {
        /// The command element.
        ptr: u64,
        /// The channel it named.
        chan: u8,
        /// Its code.
        code: EvCode,
    },
    /// A transfer completion on a control ring.
    Transfer(Transfer),
    /// `MHI_PKT_TYPE_BW_REQ_EVENT` (`MHI_CB_BW_REQ`).
    BwReq {
        /// Target link speed.
        speed: u8,
        /// Target link width.
        width: u8,
    },
    /// Anything else (logged and skipped by Linux).
    Unknown(Element),
}

/// What Linux does next after an error or interrupt.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Escalation {
    /// Nothing for the bus: the error concerns the call alone, the device
    /// is gone, or Linux waits for the next event.
    None,
    /// `mhi_pm_sys_error_transition()`: [`Host::recover`].
    Recover,
    /// The device sits in RDDM: [`Host::rddm_download`] the dump, then
    /// power cycle (ath11k's `reset_work`).
    Rddm,
    /// Fatal: [`Host::power_down`], a SoC reset (the controller's own, or
    /// [`Host::soc_reset`]), then prepare and power up again.
    PowerCycle,
}

/// The pure decision behind Linux's error paths, for a host with `rddm`
/// support whose device last reported EE `ee`.
#[must_use]
pub const fn escalation(e: &Error, rddm: bool, ee: Ee) -> Escalation {
    match e {
        Error::Device(Fault::SysErr) => {
            if rddm && matches!(ee, Ee::RDDM) {
                Escalation::Rddm
            } else {
                Escalation::Recover
            }
        }
        Error::Device(Fault::Rddm) => Escalation::Rddm,
        Error::Device(
            Fault::BhiError { .. }
            | Fault::BhieError { .. }
            | Fault::BadEe(_)
            | Fault::NotMissionMode(_)
            | Fault::PmTransition { .. }
            | Fault::PmError { .. },
        )
        | Error::Timeout {
            waiting_for:
                Wait::Reset
                | Wait::Ready
                | Wait::BhiTransfer
                | Wait::BhieTransfer
                | Wait::MissionMode
                | Wait::M0
                | Wait::RddmEntry,
            ..
        } => Escalation::PowerCycle,
        _ => Escalation::None,
    }
}

/// The interrupt side (`mhi_intvec_handler()`): reads `MHISTATUS` and
/// `BHI_EXECENV`. MSI needs no acknowledge. `Clone`, no `hal`.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    regs: M,
    bhi: usize,
}

/// What [`IrqHandle::take_irq`] read.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// `MHISTATUS`.
    pub status: Mhistatus,
    /// `BHI_EXECENV`.
    pub ee: Ee,
}

impl Irq {
    /// The device's MHI state.
    #[must_use]
    pub const fn state(&self) -> MhiState {
        MhiState(self.status.get(Mhistatus::MHISTATE) as u8)
    }
    /// Is it reporting SYS_ERR?
    #[must_use]
    pub const fn syserr(&self) -> bool {
        !self.is_gone()
            && (self.status.is_set(Mhistatus::SYSERR) || matches!(self.state(), MhiState::SYS_ERR))
    }
    /// Did a register read all ones?
    #[must_use]
    pub const fn is_gone(&self) -> bool {
        self.status.is_all_ones() || self.ee.0 == u32::MAX
    }
}

impl<M: Mmio> IrqHandle<M> {
    /// Read the state and EE (the BHI vector's handler).
    #[inline]
    pub fn take_irq(&self) -> Irq {
        let status = self.regs.read(MHISTATUS);
        let ee = Ee(self.regs.read32(self.bhi + BHI_EXECENV.offset));
        Irq { status, ee }
    }
}

/// The last command completion seen.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct CmdResult {
    ptr: u64,
    code: EvCode,
}

/// One MHI controller's host side: the register region `M`, the context
/// buffer, the command ring and `E` event rings (`D` each, owned), and
/// the state machine. Channels are separate values ([`Channel`]).
#[derive(Debug)]
pub struct Host<M, D, const E: usize> {
    regs: M,
    ctx: D,
    cmd: D,
    ers: [D; E],
    cfg: Config,
    layout: CtxLayout,
    cmd_ring: MhiRing,
    er: [MhiRing; E],
    er_db_mode: [bool; E],
    bhi: Option<usize>,
    bhie: Option<usize>,
    chdb: Option<usize>,
    erdb: Option<usize>,
    pm: PmState,
    dev_state: MhiState,
    ee: Ee,
    wake: Wake,
    state: State,
    seq: u32,
    rddm_seq: u32,
    last_cmd: Option<CmdResult>,
    /// Channels whose doorbell waits for M0, a bit each (`m2_no_db`).
    deferred: [u32; 8],
    generation: u32,
    detected: Detected,
}

fn check_ring<D: DmaBuffer>(buf: &D, elements: u32, ring: u32) -> Result<MhiRing> {
    if elements < 2 {
        return Err(Invalid::NoElements { ring }.into());
    }
    let need = ring_bytes(elements);
    if buf.len() < need {
        return Err(Invalid::BufferTooSmall {
            need,
            have: buf.len(),
        }
        .into());
    }
    let align = ring_align(elements);
    if !buf.bus_addr().is_aligned(align) {
        return Err(Invalid::Misaligned { align }.into());
    }
    Ok(MhiRing::new(buf.bus_addr().0, elements).ok_or(Invalid::Misaligned { align })?)
}

const fn hi(v: u64) -> u32 {
    (v >> 32) as u32
}

impl<M: Mmio, D: DmaBuffer, const E: usize> Host<M, D, E> {
    /// Attach: keep the register region and the buffers. `ctx` holds
    /// [`CtxLayout::of`]`(cfg.controller).len` bytes, 64-byte aligned;
    /// `cmd` the 128-element command ring; `ers[i]` event ring `i`, each
    /// aligned to its length rounded up to a power of two. Touches nothing.
    pub fn new(regs: M, ctx: D, cmd: D, ers: [D; E], cfg: Config) -> Result<Self> {
        let c = cfg.controller;
        c.validate()?;
        if c.events.len() != E {
            return Err(Invalid::EventCount {
                have: E,
                need: c.events.len(),
            }
            .into());
        }
        let layout = CtxLayout::of(c);
        if ctx.len() < layout.len {
            return Err(Invalid::BufferTooSmall {
                need: layout.len,
                have: ctx.len(),
            }
            .into());
        }
        if !ctx.bus_addr().is_aligned(CTX_ALIGN) {
            return Err(Invalid::Misaligned { align: CTX_ALIGN }.into());
        }
        let cmd_ring = check_ring(&cmd, CMD_ELEMENTS, 0)?;
        let mut er = [cmd_ring; E];
        for (i, b) in ers.iter().enumerate() {
            er[i] = check_ring(b, c.events[i].num_elements, i as u32)?;
        }
        Ok(Self {
            regs,
            ctx,
            cmd,
            ers,
            cfg,
            layout,
            cmd_ring,
            er,
            er_db_mode: [true; E],
            bhi: None,
            bhie: None,
            chdb: None,
            erdb: None,
            pm: PmState::DISABLE,
            dev_state: MhiState::RESET,
            ee: Ee::MAX,
            wake: Wake::NONE,
            state: State::New,
            seq: 0,
            rddm_seq: 0,
            last_cmd: None,
            deferred: [0; 8],
            generation: 0,
            detected: Detected::default(),
        })
    }

    /// The register region.
    pub const fn regs(&self) -> &M {
        &self.regs
    }
    /// The configuration.
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// The host PM state (`pm_state`).
    pub const fn pm_state(&self) -> PmState {
        self.pm
    }
    /// The device's MHI state as the host last saw it (`dev_state`).
    pub const fn dev_state(&self) -> MhiState {
        self.dev_state
    }
    /// The device's EE as the host last saw it (`ee`).
    pub const fn ee(&self) -> Ee {
        self.ee
    }
    /// The wake vote.
    pub const fn wake(&self) -> Wake {
        self.wake
    }
    /// What was learnt from the device.
    pub const fn detected(&self) -> &Detected {
        &self.detected
    }
    /// Bumped by every reset of the rings: channels started before are stale.
    pub const fn generation(&self) -> u32 {
        self.generation
    }
    /// The context layout.
    pub const fn layout(&self) -> &CtxLayout {
        &self.layout
    }
    /// The command ring.
    pub const fn cmd_ring(&self) -> &MhiRing {
        &self.cmd_ring
    }
    /// Event ring `i`.
    pub const fn event_ring(&self, i: usize) -> &MhiRing {
        &self.er[i]
    }
    /// The pure escalation for `e` on this host ([`escalation`]).
    pub const fn escalation(&self, e: &Error) -> Escalation {
        escalation(e, self.cfg.rddm, self.ee)
    }
    /// Give every buffer back: `(ctx, cmd, event rings)`.
    pub fn into_buffers(self) -> (D, D, [D; E]) {
        (self.ctx, self.cmd, self.ers)
    }

    // ------------------------------------------------------------------
    // Register helpers
    // ------------------------------------------------------------------

    fn bhi_off(&self) -> Result<usize> {
        self.bhi.ok_or(Invalid::NotPrepared.into())
    }
    fn bhi(&self) -> Result<Window<&M>> {
        Ok(self.regs.window(self.bhi_off()?))
    }
    fn bhie(&self) -> Result<Window<&M>> {
        Ok(self.regs.window(self.bhie.ok_or(Invalid::NotPrepared)?))
    }
    /// `mhi_get_exec_env()`; all ones is a departed device.
    fn read_ee(&self) -> Result<Ee> {
        match self.bhi()?.read(BHI_EXECENV) {
            u32::MAX => Err(Error::Gone),
            v => Ok(Ee(v)),
        }
    }
    /// `MHISTATUS`; all ones is a departed device.
    fn read_status(&self) -> Result<Mhistatus> {
        let s = self.regs.read(MHISTATUS);
        if s.is_all_ones() {
            Err(Error::Gone)
        } else {
            Ok(s)
        }
    }
    /// `mhi_get_mhi_state()`.
    fn read_state(&self) -> Result<MhiState> {
        Ok(MhiState(self.read_status()?.get(Mhistatus::MHISTATE) as u8))
    }
    /// `mhi_set_mhi_state()`: `MHICTRL.RESET` for RESET, else the state
    /// field, read-modify-write (`mhi_write_reg_field()`).
    fn set_mhi_state(&self, s: MhiState) -> Result<()> {
        let v = self.regs.read(MHICTRL);
        if v.is_all_ones() {
            return Err(Error::Gone);
        }
        let v = if s == MhiState::RESET {
            v.with(Mhictrl::RESET, 1)
        } else {
            v.with(Mhictrl::MHISTATE, u32::from(s.0))
        };
        self.regs.write(MHICTRL, v);
        Ok(())
    }
    /// `mhi_write_db()`: high dword, then low.
    fn write_db(&self, off: usize, val: u64) {
        self.regs.write32(off + 4, hi(val));
        self.regs.write32(off, val as u32);
    }
    /// The next nonzero 30-bit session or sequence id. Linux draws a
    /// random one (`MHI_RANDOM_U32_NONZERO`); a counter keeps runs
    /// reproducible and is as good for matching.
    fn next_seq(&mut self) -> u32 {
        self.seq = (self.seq % BHI_TXDB_SEQNUM_BMSK) + 1;
        self.seq
    }
    /// The device is still there and not in SYS_ERR: one `MHISTATUS` read.
    fn alive(&mut self) -> Result<()> {
        let s = self.read_status()?;
        if s.is_set(Mhistatus::SYSERR)
            || s.get(Mhistatus::MHISTATE) == u32::from(MhiState::SYS_ERR.0)
        {
            self.pm = tryset(self.pm, PmState::SYS_ERR_DETECT);
            if self.cfg.rddm && self.read_ee()? == Ee::RDDM {
                self.ee = Ee::RDDM;
                return Err(Fault::Rddm.into());
            }
            return Err(Fault::SysErr.into());
        }
        Ok(())
    }
    /// Move the PM state or fail.
    fn pm_to(&mut self, to: PmState) -> Result<()> {
        let cur = tryset(self.pm, to);
        if cur != to {
            return Err(Fault::PmTransition {
                from: self.pm.0,
                to: to.0,
            }
            .into());
        }
        self.pm = cur;
        Ok(())
    }

    // ------------------------------------------------------------------
    // Contexts
    // ------------------------------------------------------------------

    fn chan_off(&self, chan: u32) -> usize {
        self.layout.chan + chan as usize * CTX_SIZE
    }
    fn er_off(&self, i: usize) -> usize {
        self.layout.event + i * CTX_SIZE
    }
    fn write_ctx(&mut self, at: usize, c: &Context) {
        self.ctx.write_bytes(at, &c.to_bytes());
        self.ctx.sync_for_device(at, CTX_SIZE);
    }
    fn write_ctx_u64(&mut self, at: usize, v: u64) {
        self.ctx.write_u64_le(at, v);
        self.ctx.sync_for_device(at, 8);
    }
    fn chcfg(c: &crate::config::ChannelConfig, st: ChState) -> u32 {
        ChCfg(0)
            .with(ChCfg::CHSTATE, u32::from(st.0))
            .with(ChCfg::BRSTMODE, c.doorbell as u32)
            .with(ChCfg::POLLCFG, c.pollcfg)
            .0
    }
    /// The channel context as `mhi_init_dev_ctxt()` leaves it: disabled,
    /// no ring.
    fn idle_chan_ctx(c: &crate::config::ChannelConfig) -> Context {
        Context {
            dw: [
                Self::chcfg(c, ChState::DISABLED),
                c.dir.chtype(),
                c.event_ring,
            ],
            ..Context::default()
        }
    }
    /// Event and command contexts back to empty rings (`rp = wp = rbase`).
    fn reset_rings(&mut self) {
        let cmd_at = self.layout.cmd;
        self.cmd_ring.reset();
        let cmd = Context::ring([0; 3], self.cmd_ring.base(), self.cmd_ring.len());
        self.write_ctx(cmd_at, &cmd);
        for i in 0..E {
            self.er[i].reset();
            self.er_db_mode[i] = true;
            let e = &self.cfg.controller.events[i];
            let dw = [
                Intmod(0).with(Intmod::INTMODT, e.irq_moderation_ms).0,
                ertype::VALID,
                e.irq,
            ];
            let c = Context::ring(dw, self.er[i].base(), self.er[i].len());
            let at = self.er_off(i);
            self.write_ctx(at, &c);
        }
        self.last_cmd = None;
    }
    /// Every configured channel's context back to disabled.
    fn reset_channels(&mut self) {
        for c in self.cfg.controller.channels {
            let at = self.chan_off(c.num);
            self.write_ctx(at, &Self::idle_chan_ctx(c));
        }
        self.deferred = [0; 8];
        self.generation = self.generation.wrapping_add(1);
    }

    // ------------------------------------------------------------------
    // Lifecycle
    // ------------------------------------------------------------------

    /// `mhi_prepare_for_power_up()`: locate BHI (and BHIe when the load or
    /// RDDM needs it), clear the BHIe receive registers for RDDM, and
    /// write the context arrays (`mhi_init_dev_ctxt()`). Registers are
    /// touched before memory, so [`power_up`](Self::power_up)'s fence
    /// publishes the contexts.
    pub fn prepare<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<()> {
        // Anything the caller put in memory for the device (the image) is
        // ordered before the first register write.
        b.fence(Fence::DmaWrite);
        let reg_len = self.cfg.reg_len;
        let check = |which: usize, v: u32| -> Result<usize> {
            if v == u32::MAX {
                return Err(Error::Gone);
            }
            if v as usize >= reg_len {
                return Err(Invalid::Offset {
                    which: which as u32,
                    off: v,
                }
                .into());
            }
            Ok(v as usize)
        };
        let ver = self.regs.read(MHIVER);
        let bhi = check(BHIOFF.offset, self.regs.read(BHIOFF))?;
        self.bhi = Some(bhi);
        self.detected.version = ver;
        self.detected.bhi_off = bhi as u32;
        if self.cfg.fw_load.uses_bhie() || self.cfg.rddm || self.cfg.seg_len != 0 {
            let bhie = check(BHIEOFF.offset, self.regs.read(BHIEOFF))?;
            self.bhie = Some(bhie);
            self.detected.bhie_off = bhie as u32;
            if self.cfg.rddm {
                // "POR values are undefined": clear RXVECADDR_LOW..RXVECSTATUS.
                let w = self.regs.window(bhie);
                let mut o = BHIE_RXVECADDR_LOW.offset;
                while o <= BHIE_RXVECSTATUS.offset {
                    w.write32(o, 0);
                    o += 4;
                }
            }
        }
        // mhi_init_dev_ctxt()
        self.ctx.zero(0, self.layout.len);
        for c in self.cfg.controller.channels {
            let at = self.chan_off(c.num);
            let ctx = Self::idle_chan_ctx(c);
            self.ctx.write_bytes(at, &ctx.to_bytes());
        }
        self.ctx.sync_for_device(0, self.layout.len);
        self.reset_rings();
        self.wake = Wake::NONE;
        self.deferred = [0; 8];
        self.generation = self.generation.wrapping_add(1);
        self.state = State::Prepared;
        Ok(())
    }

    /// `mhi_async_power_up()` + `mhi_sync_power_up()`: program `BHI_INTVEC`,
    /// check the EE, clear a SYS_ERR left from before, then load the
    /// firmware the [`Config::fw_load`] way (from PBL), bring the device
    /// to READY and M0, and follow its events (an FBC load sends the image
    /// over BHIe when the device reports SBL) until mission mode. Returns
    /// the mission-mode EE.
    pub async fn power_up<H: Hal + ?Sized, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        image: &mut Image<'_, D2>,
    ) -> Result<Ee> {
        if !matches!(self.state, State::Prepared | State::Off) {
            return Err(Invalid::NotPrepared.into());
        }
        let r = self.power_up_inner(hal, image).await;
        self.settle(hal, &r);
        r
    }

    fn settle<H: Diag + ?Sized, T>(&mut self, hal: &H, r: &Result<T>) {
        let to = if r.is_ok() {
            State::Mission
        } else {
            State::Failed
        };
        lifecycle::enter(hal, &mut self.state, to);
    }

    async fn power_up_inner<H: Hal + ?Sized, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        image: &mut Image<'_, D2>,
    ) -> Result<Ee> {
        lifecycle::enter(hal, &mut self.state, State::Booting);
        // The contexts `prepare` wrote are visible before any register write.
        hal.fence(Fence::DmaWrite);
        self.pm = PmState::DISABLE;
        self.bhi()?.write(BHI_INTVEC, 0);
        self.pm = PmState::POR;
        self.ee = Ee::MAX;
        let ee = self.read_ee()?;
        if !ee.power_up_capable() {
            self.pm = PmState::DISABLE;
            return Err(Fault::BadEe(ee).into());
        }
        if self.read_state()? == MhiState::SYS_ERR {
            self.set_mhi_state(MhiState::RESET)?;
            wait::bit(
                hal,
                Wait::Reset,
                &self.regs,
                MHICTRL,
                Mhictrl::RESET,
                false,
                self.cfg.timeouts.reset,
            )
            .await?;
            // "device clears INTVEC as part of RESET processing"
            self.bhi()?.write(BHI_INTVEC, 0);
        }
        self.boot(hal, image, ee).await
    }

    /// The transition `mhi_async_power_up()` and
    /// `mhi_pm_sys_error_transition()` queue: PBL (firmware load) or READY,
    /// then the events up to mission mode.
    async fn boot<H: Hal + ?Sized, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        image: &mut Image<'_, D2>,
        ee: Ee,
    ) -> Result<Ee> {
        if ee.in_pbl() {
            self.ee = ee;
            if let Err(e) = self.fw_load(hal, image).await {
                self.pm = tryset(self.pm, PmState::FW_DL_ERR);
                return Err(e);
            }
        } else {
            self.ready_transition(hal).await?;
        }
        self.wait_mission_mode(hal, image).await
    }

    /// `mhi_fw_load_handler()`: the serial number, then (from PBL or EDL)
    /// the image over BHI or BHIe, then the READY transition.
    async fn fw_load<H: Hal + ?Sized, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        image: &mut Image<'_, D2>,
    ) -> Result<()> {
        let serial = self.bhi()?.read(BHI_SERIALNU);
        if serial == u32::MAX {
            return Err(Error::Gone);
        }
        self.detected.serial = serial;
        if self.ee.fw_load_capable() {
            match self.cfg.fw_load {
                FwLoad::Bhie => {
                    let amss = image.amss.as_mut().ok_or(Invalid::NoImage)?;
                    self.load_bhie(hal, amss).await?;
                }
                FwLoad::Bhi | FwLoad::Fbc => {
                    let sbl = image.sbl.ok_or(Invalid::NoImage)?;
                    self.load_bhi(hal, sbl).await?;
                }
            }
            self.dev_state = MhiState::RESET;
        }
        self.ready_transition(hal).await
    }

    /// `mhi_fw_load_bhi()`.
    async fn load_bhi<H: Hal + ?Sized>(&mut self, hal: &H, img: Segment) -> Result<()> {
        let session = self.next_seq() & BHI_TXDB_SEQNUM_BMSK;
        let w = self.bhi()?;
        // The caller's image bytes are visible before the transfer starts.
        hal.fence(Fence::DmaWrite);
        w.write(BHI_STATUS, BhiStatus(0));
        w.write(BHI_IMGADDR_HIGH, hi(img.addr.0));
        w.write(BHI_IMGADDR_LOW, img.addr.0 as u32);
        w.write(BHI_IMGSIZE, img.len);
        w.write(BHI_IMGTXDB, session);
        let status = wait::until(hal, Wait::BhiTransfer, self.cfg.timeouts.bhi, || {
            let s = w.read(BHI_STATUS);
            if s.is_all_ones() {
                return Some(Err(Error::Gone));
            }
            match s.get(BhiStatus::STATUS) {
                0 => None,
                st => Some(Ok(st)),
            }
        })
        .await??;
        if status == BHI_STATUS_ERROR {
            let code = w.read(BHI_ERRCODE);
            if code == u32::MAX {
                return Err(Error::Gone);
            }
            return Err(Fault::BhiError { code }.into());
        }
        Ok(())
    }

    /// `mhi_fw_load_bhie()`, after writing the vector table
    /// (`mhi_firmware_copy_bhie()`'s table half).
    async fn load_bhie<H: Hal + ?Sized, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        amss: &mut Bhie<'_, D2>,
    ) -> Result<()> {
        let size = write_vector_table(amss.vector, amss.segments)?;
        let table = amss.vector.bus_addr().0;
        let seq = self.next_seq();
        let w = self.bhie()?;
        hal.fence(Fence::DmaWrite);
        w.write(BHIE_TXVECADDR_HIGH, hi(table));
        w.write(BHIE_TXVECADDR_LOW, table as u32);
        w.write(BHIE_TXVECSIZE, size as u32);
        let db = w.read(BHIE_TXVECDB);
        if db.is_all_ones() {
            return Err(Error::Gone);
        }
        w.write(BHIE_TXVECDB, db.with(VecDb::SEQNUM, seq));
        let status = wait::until(hal, Wait::BhieTransfer, self.cfg.timeouts.bhie, || {
            let s = w.read(BHIE_TXVECSTATUS);
            if s.is_all_ones() {
                return Some(Err(Error::Gone));
            }
            match s.get(VecStatus::STATUS) {
                0 => None,
                st => Some(Ok(st)),
            }
        })
        .await??;
        if status != BHIE_STATUS_XFER_COMPL {
            return Err(Fault::BhieError { status }.into());
        }
        Ok(())
    }

    /// `mhi_ready_state_transition()`.
    async fn ready_transition<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        if self.pm.in_fatal() {
            return Err(Fault::PmError { pm: self.pm.0 }.into());
        }
        let t = self.cfg.timeouts;
        wait::bit(
            hal,
            Wait::Reset,
            &self.regs,
            MHICTRL,
            Mhictrl::RESET,
            false,
            t.reset,
        )
        .await?;
        wait::bit(
            hal,
            Wait::Ready,
            &self.regs,
            MHISTATUS,
            Mhistatus::READY,
            true,
            t.ready,
        )
        .await?;
        self.dev_state = MhiState::READY;
        self.pm_to(PmState::POR)?;
        self.init_mmio(hal)?;
        // "Add elements to all SW event rings"
        for i in 0..E {
            if self.cfg.controller.events[i].hardware {
                continue;
            }
            self.er[i].fill();
            let (at, wp) = (self.er_off(i) + off::WP, self.er[i].wp());
            self.write_ctx_u64(at, wp);
        }
        hal.fence(Fence::DmaWrite);
        for i in 0..E {
            if !self.cfg.controller.events[i].hardware {
                self.ring_er_db(i);
            }
        }
        self.set_mhi_state(MhiState::M0)
    }

    /// `mhi_init_mmio()`: the doorbell offsets, the context bases, the
    /// IOVA window and the ring counts.
    fn init_mmio<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<()> {
        let reg_len = self.cfg.reg_len;
        let chdb = self.regs.read(CHDBOFF);
        let erdb = self.regs.read(ERDBOFF);
        if chdb == u32::MAX || erdb == u32::MAX {
            return Err(Error::Gone);
        }
        if chdb as usize >= reg_len.saturating_sub(DB_STRIDE * MHI_DEV_WAKE_DB) {
            return Err(Invalid::Offset {
                which: CHDBOFF.offset as u32,
                off: chdb,
            }
            .into());
        }
        if erdb as usize >= reg_len.saturating_sub(DB_STRIDE * E) {
            return Err(Invalid::Offset {
                which: ERDBOFF.offset as u32,
                off: erdb,
            }
            .into());
        }
        self.chdb = Some(chdb as usize);
        self.erdb = Some(erdb as usize);
        self.detected.chdb_off = chdb;
        self.detected.erdb_off = erdb;
        let base = self.ctx.bus_addr().0;
        let (cca, eca, crc) = (
            base + self.layout.chan as u64,
            base + self.layout.event as u64,
            base + self.layout.cmd as u64,
        );
        let (start, stop) = (self.cfg.iova_start, self.cfg.iova_stop);
        b.fence(Fence::DmaWrite);
        let r = &self.regs;
        for (reg_hi, reg_lo, v) in [
            (CCABAP_HIGHER, CCABAP_LOWER, cca),
            (ECABAP_HIGHER, ECABAP_LOWER, eca),
            (CRCBAP_HIGHER, CRCBAP_LOWER, crc),
            (MHICTRLBASE_HIGHER, MHICTRLBASE_LOWER, start),
            (MHIDATABASE_HIGHER, MHIDATABASE_LOWER, start),
            (MHICTRLLIMIT_HIGHER, MHICTRLLIMIT_LOWER, stop),
            (MHIDATALIMIT_HIGHER, MHIDATALIMIT_LOWER, stop),
        ] {
            r.write(reg_hi, hi(v));
            r.write(reg_lo, v as u32);
        }
        let cfg = r.read(MHICFG);
        if cfg.is_all_ones() {
            return Err(Error::Gone);
        }
        r.write(MHICFG, cfg.with(Mhicfg::NER, E as u32));
        let cfg = r.read(MHICFG);
        if cfg.is_all_ones() {
            return Err(Error::Gone);
        }
        r.write(
            MHICFG,
            cfg.with(Mhicfg::NHWER, self.cfg.controller.hw_event_rings()),
        );
        Ok(())
    }

    /// Follow the control events until the device is in mission mode and
    /// M0 (`mhi_sync_power_up()`'s wait, with the SBL and mission-mode
    /// transitions the `st_worker` would run).
    async fn wait_mission_mode<H: Hal + ?Sized, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        image: &mut Image<'_, D2>,
    ) -> Result<Ee> {
        let mut w = Paced::start(hal, Wait::MissionMode, self.cfg.timeouts.mission_mode);
        loop {
            self.alive()?;
            while let Some(ev) = self.poll_ctrl(hal)? {
                match ev {
                    CtrlEvent::Ee(Ee::SBL) if self.cfg.fw_load == FwLoad::Fbc => {
                        // mhi_download_amss_image()
                        let r = match image.amss.as_mut() {
                            Some(amss) => self.load_bhie(hal, amss).await,
                            None => Err(Invalid::NoImage.into()),
                        };
                        if let Err(e) = r {
                            self.pm = tryset(self.pm, PmState::FW_DL_ERR);
                            return Err(e);
                        }
                    }
                    CtrlEvent::SysErr => return Err(Fault::SysErr.into()),
                    CtrlEvent::Rddm => return Err(Fault::Rddm.into()),
                    _ => {}
                }
            }
            if self.ee.in_mission_mode() && self.pm == PmState::M0 {
                w.ready(());
                break;
            }
            w.not_yet_unread().await?;
        }
        // The tail of mhi_pm_mission_mode_transition(): device_get_sync,
        // the hardware event rings, wake_put.
        self.wake_get(hal, true);
        let mut any = false;
        for i in 0..E {
            if self.cfg.controller.events[i].hardware {
                self.er[i].fill();
                let (at, wp) = (self.er_off(i) + off::WP, self.er[i].wp());
                self.write_ctx_u64(at, wp);
                any = true;
            }
        }
        if any {
            hal.fence(Fence::DmaWrite);
            for i in 0..E {
                if self.cfg.controller.events[i].hardware {
                    self.ring_er_db(i);
                }
            }
        }
        self.wake_put(hal, false);
        Ok(self.ee)
    }

    // ------------------------------------------------------------------
    // Event rings
    // ------------------------------------------------------------------

    /// Ring event ring `i`'s doorbell with its context `wp` (the caller
    /// fenced), honouring burst mode (`mhi_db_brstmode()`).
    fn ring_er_db(&mut self, i: usize) {
        let Some(erdb) = self.erdb else { return };
        let burst = self.cfg.controller.events[i].mode == DbMode::Enable;
        if burst && !self.er_db_mode[i] {
            return;
        }
        self.er_db_mode[i] = false;
        self.write_db(erdb + DB_STRIDE * i, self.er[i].wp());
    }

    /// Take the next element of event ring `i`, if the device wrote one:
    /// read the context `rp` the device advances, check it, fence, read
    /// the element, recycle it (`mhi_recycle_ev_ring_element()`) and,
    /// once caught up, ring the event doorbell.
    fn next_event<B: Barrier + ?Sized>(&mut self, b: &B, i: usize) -> Result<Option<Element>> {
        if self.pm.event_access_invalid() {
            return Ok(None);
        }
        let at = self.er_off(i);
        self.ctx.sync_for_cpu(at + off::RP, 8);
        let dev_rp = self.ctx.read_u64_le(at + off::RP);
        let ring = self.er[i];
        if !ring.is_valid_ptr(dev_rp) {
            return Err(Fault::BadRingPtr { ptr: dev_rp }.into());
        }
        if dev_rp == ring.rp() {
            return Ok(None);
        }
        b.fence(Fence::DmaRead);
        let eoff = ring.offset_of(ring.rp());
        self.ers[i].sync_for_cpu(eoff, ELEMENT_SIZE);
        let mut raw = [0; ELEMENT_SIZE];
        self.ers[i].read_bytes(eoff, &mut raw);
        let el = Element::from_bytes(&raw);
        self.er[i].add();
        self.er[i].del();
        let wp = self.er[i].wp();
        self.write_ctx_u64(at + off::WP, wp);
        if self.er[i].rp() == dev_rp && self.db_access().any(self.pm) {
            b.fence(Fence::DmaWrite);
            self.ring_er_db(i);
        }
        Ok(Some(el))
    }

    /// One step of `mhi_process_ctrl_ev_ring()` over every control event
    /// ring: take one element, apply it (state changes move the PM state,
    /// EE events move the EE, command completions are recorded) and say
    /// what it was. `None`: nothing new. Never waits, never logs.
    pub fn poll_ctrl<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<Option<CtrlEvent>> {
        for i in 0..E {
            if self.cfg.controller.events[i].data_type != ErType::Ctrl {
                continue;
            }
            if let Some(el) = self.next_event(b, i)? {
                return self.apply(b, el).map(Some);
            }
        }
        Ok(None)
    }

    /// One step of `mhi_process_data_event_ring()` on ring `er`: the next
    /// transfer completion. Other elements are applied (on a control
    /// ring) or skipped (on a data ring), as Linux does.
    #[inline]
    pub fn poll_data<B: Barrier + ?Sized>(&mut self, b: &B, er: usize) -> Result<Option<Transfer>> {
        if er >= E {
            return Err(Invalid::EventRing {
                chan: u32::MAX,
                ring: er as u32,
            }
            .into());
        }
        let ctrl = self.cfg.controller.events[er].data_type == ErType::Ctrl;
        while let Some(el) = self.next_event(b, er)? {
            if ctrl {
                if let CtrlEvent::Transfer(t) = self.apply(b, el)? {
                    return Ok(Some(t));
                }
            } else if let Event::Transfer(t) = Event::decode(el) {
                return Ok(Some(t));
            }
        }
        Ok(None)
    }

    fn apply<B: Barrier + ?Sized>(&mut self, b: &B, el: Element) -> Result<CtrlEvent> {
        Ok(match Event::decode(el) {
            Event::StateChange(s) => match s {
                MhiState::M0 => {
                    self.m0_transition(b)?;
                    CtrlEvent::State(s)
                }
                MhiState::M1 => {
                    // mhi_pm_m1_transition()
                    if tryset(self.pm, PmState::M2) == PmState::M2 {
                        self.pm = PmState::M2;
                        b.fence(Fence::DmaWrite);
                        self.set_mhi_state(MhiState::M2)?;
                        self.dev_state = MhiState::M2;
                        if self.wake.count() > 0 {
                            self.wake_get(b, true);
                            self.wake_put(b, true);
                        }
                    }
                    CtrlEvent::State(s)
                }
                MhiState::M3 => {
                    self.dev_state = MhiState::M3;
                    self.pm_to(PmState::M3)?;
                    CtrlEvent::State(s)
                }
                MhiState::SYS_ERR => {
                    self.pm = tryset(self.pm, PmState::SYS_ERR_DETECT);
                    CtrlEvent::SysErr
                }
                _ => CtrlEvent::State(s),
            },
            Event::CmdCompletion { ptr, code } => {
                // mhi_process_cmd_completion()
                if !self.cmd_ring.is_valid_ptr(ptr) {
                    return Err(Fault::BadRingPtr { ptr }.into());
                }
                let o = self.cmd_ring.offset_of(ptr);
                self.cmd.sync_for_cpu(o, ELEMENT_SIZE);
                let mut raw = [0; ELEMENT_SIZE];
                self.cmd.read_bytes(o, &mut raw);
                let chan = Element::from_bytes(&raw).chid();
                if !self.cmd_ring.is_empty() {
                    self.cmd_ring.del();
                }
                self.last_cmd = Some(CmdResult { ptr, code });
                CtrlEvent::CmdDone { ptr, chan, code }
            }
            Event::Ee(ee) => match ee {
                Ee::SBL => {
                    self.ee = Ee::SBL;
                    CtrlEvent::Ee(ee)
                }
                Ee::AMSS | Ee::WFW => {
                    // mhi_pm_mission_mode_transition()
                    let now = if self.pm.reg_access_valid() {
                        self.read_ee()?
                    } else {
                        Ee::MAX
                    };
                    if !now.in_mission_mode() {
                        self.pm = PmState::LD_ERR_FATAL_DETECT;
                        return Err(Fault::NotMissionMode(now).into());
                    }
                    self.ee = now;
                    CtrlEvent::Ee(now)
                }
                Ee::FP => {
                    self.ee = Ee::FP;
                    CtrlEvent::Ee(ee)
                }
                Ee::RDDM => {
                    self.ee = Ee::RDDM;
                    CtrlEvent::Rddm
                }
                _ => CtrlEvent::Ee(ee),
            },
            Event::Transfer(t) => CtrlEvent::Transfer(t),
            Event::BwReq { speed, width } => CtrlEvent::BwReq { speed, width },
            Event::Other(_) => CtrlEvent::Unknown(el),
        })
    }

    /// `mhi_cntrl->db_access`: the PM states that allow doorbells.
    const fn db_access(&self) -> PmState {
        if self.cfg.controller.m2_no_db {
            PmState::M0
        } else {
            DB_ACCESS
        }
    }

    /// "Ring channel DB registers" of `mhi_pm_m0_transition()`, for the
    /// channels whose doorbell M2 held back: the write pointer is the one
    /// `ring_channel` left in the channel context.
    fn ring_deferred<B: Barrier + ?Sized>(&mut self, b: &B) {
        let Some(chdb) = self.chdb else { return };
        if self.deferred == [0; 8] {
            return;
        }
        b.fence(Fence::DmaWrite);
        for (w, mut bits) in core::mem::take(&mut self.deferred).into_iter().enumerate() {
            while bits != 0 {
                let n = w * 32 + bits.trailing_zeros() as usize;
                bits &= bits - 1;
                let wp = self.ctx.read_u64_le(self.chan_off(n as u32) + off::WP);
                self.write_db(chdb + DB_STRIDE * n, wp);
            }
        }
    }
    fn forget_deferred(&mut self, n: u32) {
        self.deferred[n as usize / 32] &= !(1 << (n % 32));
    }

    /// `mhi_pm_m0_transition()`.
    fn m0_transition<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<()> {
        self.dev_state = MhiState::M0;
        self.pm_to(PmState::M0)?;
        self.detected.m0 = self.detected.m0.wrapping_add(1);
        self.wake_get(b, true);
        if self.ee.in_mission_mode() {
            b.fence(Fence::DmaWrite);
            for i in 0..E {
                self.ring_er_db(i);
            }
            if !self.cmd_ring.is_empty() {
                self.ring_cmd_db(b);
            }
        }
        self.ring_deferred(b);
        self.wake_put(b, false);
        Ok(())
    }

    // ------------------------------------------------------------------
    // Wake
    // ------------------------------------------------------------------

    /// `mhi_assert_dev_wake(force)`: vote the device awake, writing the
    /// wake doorbell (after a `Fence::DmaWrite`) when the vote says so.
    /// A no-op on the doorbell before the device reported `CHDBOFF`.
    pub fn wake_get<B: Barrier + ?Sized>(&mut self, b: &B, force: bool) {
        if let Some(v) = self.wake.get(force, self.pm) {
            self.write_wake(b, v);
        }
    }
    /// `mhi_deassert_dev_wake(override)`.
    pub fn wake_put<B: Barrier + ?Sized>(&mut self, b: &B, override_: bool) {
        if let Some(v) = self.wake.put(override_, self.pm) {
            self.write_wake(b, v);
        }
    }
    fn write_wake<B: Barrier + ?Sized>(&self, b: &B, v: u64) {
        if let Some(chdb) = self.chdb {
            b.fence(Fence::DmaWrite);
            self.write_db(chdb + DB_STRIDE * MHI_DEV_WAKE_DB, v);
        }
    }

    // ------------------------------------------------------------------
    // Commands and channels
    // ------------------------------------------------------------------

    /// `mhi_ring_cmd_db()`.
    fn ring_cmd_db<B: Barrier + ?Sized>(&mut self, b: &B) {
        let db = self.cmd_ring.wp();
        let at = self.layout.cmd + off::WP;
        self.write_ctx_u64(at, db);
        b.fence(Fence::DmaWrite);
        self.write_db(CRDB_LOWER.offset, db);
    }

    /// `mhi_send_cmd()`: write `cmd` at the command ring's write pointer
    /// and ring the command doorbell (when the PM state allows
    /// doorbells). Returns the element's address, which the completion
    /// names. Never waits.
    pub fn send_cmd<B: Barrier + ?Sized>(&mut self, b: &B, cmd: Command) -> Result<u64> {
        if self.cmd_ring.avail() == 0 {
            return Err(Invalid::CmdRingFull.into());
        }
        let ptr = self.cmd_ring.wp();
        let o = self.cmd_ring.offset_of(ptr);
        self.cmd.write_bytes(o, &cmd.encode().to_bytes());
        self.cmd.sync_for_device(o, ELEMENT_SIZE);
        self.cmd_ring.add();
        if self.db_access().any(self.pm) {
            self.ring_cmd_db(b);
        }
        Ok(ptr)
    }

    /// The last command completion seen: `(element, code)`.
    pub fn last_completion(&self) -> Option<(u64, EvCode)> {
        self.last_cmd.map(|c| (c.ptr, c.code))
    }

    /// `__mhi_device_get_sync()` + `mhi_send_cmd()` + the completion wait
    /// of `mhi_update_channel_state()`.
    async fn command<H: Hal + ?Sized>(&mut self, hal: &H, cmd: Command) -> Result<()> {
        if self.pm.in_error() {
            return Err(Fault::PmError { pm: self.pm.0 }.into());
        }
        self.wake_get(hal, true);
        let r = self.command_inner(hal, cmd).await;
        self.wake_put(hal, false);
        r
    }

    async fn command_inner<H: Hal + ?Sized>(&mut self, hal: &H, cmd: Command) -> Result<()> {
        self.wait_m0(hal).await?;
        self.last_cmd = None;
        let ptr = self.send_cmd(hal, cmd)?;
        let mut w = Paced::start(hal, Wait::CmdCompletion, self.cfg.timeouts.cmd);
        let code = loop {
            self.alive()?;
            while let Some(ev) = self.poll_ctrl(hal)? {
                if ev == CtrlEvent::SysErr {
                    return Err(Fault::SysErr.into());
                }
            }
            if let Some(c) = self.last_cmd.filter(|c| c.ptr == ptr) {
                break w.ready(c.code);
            }
            w.not_yet_unread().await?;
        };
        if code != EvCode::SUCCESS {
            return Err(Fault::CmdFailed {
                chan: u32::from(cmd.chan()),
                code: code.0,
            }
            .into());
        }
        Ok(())
    }

    /// Wait for the PM state to be M0 (`__mhi_device_get_sync()`'s wait).
    async fn wait_m0<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        if self.pm == PmState::M0 {
            return Ok(());
        }
        let mut w = Paced::start(hal, Wait::M0, self.cfg.timeouts.m0);
        loop {
            if self.pm.in_error() {
                return Err(Fault::PmError { pm: self.pm.0 }.into());
            }
            self.alive()?;
            while self.poll_ctrl(hal)?.is_some() {}
            if self.pm == PmState::M0 {
                w.ready(());
                return Ok(());
            }
            w.not_yet_unread().await?;
        }
    }

    fn check_fresh<D2: DmaBuffer>(&self, chan: &Channel<D2>) -> Result<()> {
        if chan.generation != self.generation {
            return Err(Invalid::Stale { chan: chan.num() }.into());
        }
        Ok(())
    }

    /// `mhi_prepare_channel()`: check the EE, write the channel context
    /// (`mhi_init_chan_ctxt()`: ENABLED, the ring, `rp = wp = rbase`),
    /// send START_CHAN and wait for its completion. A channel from
    /// before the last reset starts afresh.
    pub async fn start_channel<H: Hal + ?Sized, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        chan: &mut Channel<D2>,
    ) -> Result<()> {
        let n = chan.num();
        if self.cfg.controller.channel(n).is_none() {
            return Err(Invalid::NoSuchChannel { chan: n }.into());
        }
        if !channel_allowed(chan.config(), self.ee) {
            return Err(Invalid::ChannelEe {
                chan: n,
                ee: self.ee,
            }
            .into());
        }
        if chan.generation != self.generation {
            chan.generation = self.generation;
            chan.ch = ChState::DISABLED;
        }
        if !matches!(chan.ch, ChState::DISABLED | ChState::STOP) {
            return Err(Invalid::ChannelState { chan: n }.into());
        }
        let c = *chan.config();
        let ctx = Context::ring(
            [
                Self::chcfg(&c, ChState::ENABLED),
                c.dir.chtype(),
                c.event_ring,
            ],
            chan.ring.base(),
            chan.ring.len(),
        );
        let at = self.chan_off(n);
        self.write_ctx(at, &ctx);
        self.forget_deferred(n);
        chan.ring.reset();
        chan.db_mode = true;
        match self.command(hal, Command::Start(n as u8)).await {
            Ok(()) => {
                chan.ch = ChState::ENABLED;
                Ok(())
            }
            Err(e) => {
                self.write_ctx(at, &Self::idle_chan_ctx(&c));
                Err(e)
            }
        }
    }

    /// `mhi_update_channel_state(STOP)`.
    pub async fn stop_channel<H: Hal + ?Sized, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        chan: &mut Channel<D2>,
    ) -> Result<()> {
        self.check_fresh(chan)?;
        if chan.ch != ChState::ENABLED {
            return Err(Invalid::ChannelState { chan: chan.num() }.into());
        }
        self.command(hal, Command::Stop(chan.num() as u8)).await?;
        chan.ch = ChState::STOP;
        Ok(())
    }

    /// `mhi_unprepare_channel()`: RESET_CHAN (a failure is only reported
    /// as an ignored result, as Linux only logs it, unless the device is
    /// gone), then the context back to disabled and the ring emptied.
    pub async fn reset_channel<H: Hal + ?Sized, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        chan: &mut Channel<D2>,
    ) -> Result<()> {
        let n = chan.num();
        if chan.generation == self.generation {
            if !matches!(
                chan.ch,
                ChState::STOP | ChState::ENABLED | ChState::SUSPENDED
            ) {
                return Err(Invalid::ChannelState { chan: n }.into());
            }
            chan.ch = ChState::DISABLED;
            // linux: mhi_unprepare_channel() "Failed to reset channel, still resetting"
            match self.command(hal, Command::Reset(n as u8)).await {
                Err(Error::Gone) => return Err(Error::Gone),
                r => hw::ignore(hal, Wait::ChannelReset, r),
            }
        }
        chan.ch = ChState::DISABLED;
        let c = *chan.config();
        let at = self.chan_off(n);
        self.forget_deferred(n);
        self.write_ctx(at, &Self::idle_chan_ctx(&c));
        chan.ring.reset();
        Ok(())
    }

    /// `mhi_queue()`: describe `seg` in the next transfer element and ring
    /// the channel doorbell (`Fence::DmaWrite` first; skipped while the PM
    /// state forbids doorbells, see [`ring_channel`](Self::ring_channel)).
    /// Returns the element's slot, which [`complete`](Self::complete)
    /// hands back. Never waits.
    #[inline]
    pub fn queue<B: Barrier + ?Sized, D2: DmaBuffer>(
        &mut self,
        b: &B,
        chan: &mut Channel<D2>,
        seg: Segment,
        flags: TreFlags,
    ) -> Result<Slot> {
        if self.pm.in_error() {
            return Err(Fault::PmError { pm: self.pm.0 }.into());
        }
        self.check_fresh(chan)?;
        if chan.ch != ChState::ENABLED {
            return Err(Invalid::ChannelState { chan: chan.num() }.into());
        }
        if seg.len > u32::from(u16::MAX) {
            return Err(Invalid::TooLong { len: seg.len }.into());
        }
        if chan.ring.is_full() {
            return Err(Invalid::RingFull.into());
        }
        let slot = chan.push(Tre {
            ptr: seg.addr.0,
            len: seg.len as u16,
            bei: false,
            ieot: flags.eot,
            ieob: flags.eob,
            chain: flags.chain,
        });
        if self.cfg.controller.m2_no_db {
            // mhi_toggle_dev_wake(): ask the device out of M2.
            self.wake_get(b, false);
            self.wake_put(b, true);
        }
        if DB_ACCESS.any(self.pm) {
            self.ring_channel(b, chan);
        }
        Ok(slot)
    }

    /// `mhi_ring_chan_db()`: mirror `wp` into the channel context, fence,
    /// and write the doorbell (in burst mode only when the device asked).
    /// In M2 on a controller with
    /// [`m2_no_db`](ControllerConfig::m2_no_db) the doorbell waits for
    /// the M0 transition, which writes it.
    #[inline]
    pub fn ring_channel<B: Barrier + ?Sized, D2: DmaBuffer>(
        &mut self,
        b: &B,
        chan: &mut Channel<D2>,
    ) {
        let Some(chdb) = self.chdb else { return };
        let n = chan.num();
        let db = chan.ring.wp();
        let at = self.chan_off(n) + off::WP;
        self.write_ctx_u64(at, db);
        b.fence(Fence::DmaWrite);
        if chan.cfg.doorbell == DbMode::Enable {
            if !chan.db_mode {
                return;
            }
            chan.db_mode = false;
        }
        if self.pm == PmState::M2 && !self.db_access().any(self.pm) {
            self.deferred[n as usize / 32] |= 1 << (n % 32);
            return;
        }
        self.write_db(chdb + DB_STRIDE * n as usize, db);
    }

    /// `parse_xfer_event()`: release every element up to and including
    /// the one `t` names, calling `each` per element in order. Returns how
    /// many were released. An `OOB`/`DB_MODE` event re-arms a burst-mode
    /// doorbell and rings it if work is queued. Never waits.
    pub fn complete<B: Barrier + ?Sized, D2: DmaBuffer>(
        &mut self,
        b: &B,
        chan: &mut Channel<D2>,
        t: &Transfer,
        mut each: impl FnMut(Xfer),
    ) -> Result<u32> {
        if chan.ch != ChState::ENABLED || chan.generation != self.generation {
            return Ok(0);
        }
        match t.code {
            EvCode::OVERFLOW | EvCode::EOB | EvCode::EOT => {
                let ring = chan.ring;
                if !ring.is_valid_ptr(t.ptr) {
                    return Err(Fault::BadRingPtr { ptr: t.ptr }.into());
                }
                let dev_rp = ring.next(t.ptr);
                let local = ring.rp();
                // Never release past what was queued.
                if ring.distance(local, dev_rp) > ring.used() || local == dev_rp {
                    return Err(Fault::UnexpectedTre { ptr: t.ptr }.into());
                }
                if dev_rp != ring.next(local) && !chan.read_tre(local).chain {
                    return Err(Fault::UnexpectedTre { ptr: t.ptr }.into());
                }
                let mut n = 0;
                while chan.ring.rp() != dev_rp {
                    let cur = chan.ring.rp();
                    let tre = chan.read_tre(cur);
                    let len = if cur == t.ptr { t.len } else { tre.len };
                    each(Xfer {
                        slot: Slot(chan.ring.index_of(cur)),
                        len: u32::from(len.min(tre.len)),
                        overflow: t.code == EvCode::OVERFLOW,
                    });
                    chan.ring.del();
                    n += 1;
                }
                Ok(n)
            }
            EvCode::OOB | EvCode::DB_MODE => {
                chan.db_mode = true;
                if !chan.ring.is_empty() && DB_ACCESS.any(self.pm) {
                    self.ring_channel(b, chan);
                }
                Ok(0)
            }
            _ => Ok(0),
        }
    }

    // ------------------------------------------------------------------
    // Interrupts and errors
    // ------------------------------------------------------------------

    /// The interrupt side, for the IRQ context (after [`prepare`](Self::prepare)).
    pub fn irq_handle(&self) -> Result<IrqHandle<M>>
    where
        M: Clone,
    {
        Ok(IrqHandle {
            regs: self.regs.clone(),
            bhi: self.bhi_off()?,
        })
    }

    /// `mhi_intvec_threaded_handler()`: apply what the IRQ context read.
    /// A SYS_ERR moves the PM state to `SYS_ERR_DETECT` and says what to do:
    /// [`Escalation::Rddm`] when the device sits in RDDM and the host
    /// collects dumps, [`Escalation::Recover`] otherwise — except that a
    /// host with RDDM support waits for the RDDM event instead
    /// ("Controller supports RDDM, skip SYS_ERROR").
    pub fn on_irq(&mut self, irq: Irq) -> Escalation {
        if irq.is_gone() || !self.pm.reg_access_valid() || !irq.syserr() {
            return Escalation::None;
        }
        let to = tryset(self.pm, PmState::SYS_ERR_DETECT);
        if to != PmState::SYS_ERR_DETECT || self.pm == to {
            return Escalation::None;
        }
        self.pm = to;
        match irq.ee {
            Ee::RDDM => {
                if self.cfg.rddm && self.dev_state.is_active() {
                    self.ee = Ee::RDDM;
                    Escalation::Rddm
                } else {
                    Escalation::None
                }
            }
            Ee::PBL | Ee::EDL | Ee::PTHRU => {
                self.ee = irq.ee;
                if self.cfg.rddm {
                    Escalation::None
                } else {
                    Escalation::Recover
                }
            }
            _ => {
                if self.cfg.rddm {
                    Escalation::None
                } else {
                    Escalation::Recover
                }
            }
        }
    }

    /// `mhi_fw_load_error_dump()`: the BHI error registers.
    pub fn bhi_error(&self) -> Result<BhiError> {
        let w = self.bhi()?;
        let v = [
            w.read(BHI_ERRCODE),
            w.read(BHI_ERRDBG1),
            w.read(BHI_ERRDBG2),
            w.read(BHI_ERRDBG3),
        ];
        if v.contains(&u32::MAX) {
            return Err(Error::Gone);
        }
        Ok(BhiError {
            code: v[0],
            dbg: [v[1], v[2], v[3]],
        })
    }

    /// `mhi_pm_sys_error_transition()`: reset the device when it needs it
    /// (it is in SYS_ERR, or not in PBL/SBL), empty the event and command
    /// rings, disable every channel context (channels started before are
    /// stale), then boot again from PBL (with `image`) or READY. Returns
    /// the mission-mode EE.
    pub async fn recover<H: Hal + ?Sized, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        image: &mut Image<'_, D2>,
    ) -> Result<Ee> {
        let r = self.recover_inner(hal, image).await;
        self.settle(hal, &r);
        r
    }

    async fn recover_inner<H: Hal + ?Sized, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        image: &mut Image<'_, D2>,
    ) -> Result<Ee> {
        if self.bhi.is_none() {
            return Err(Invalid::NotPrepared.into());
        }
        lifecycle::enter(hal, &mut self.state, State::Booting);
        if self.pm != PmState::SYS_ERR_DETECT {
            self.pm_to(PmState::SYS_ERR_DETECT)?;
        }
        let prev = self.pm;
        self.pm_to(PmState::SYS_ERR_PROCESS)?;
        self.ee = Ee::DISABLE_TRANSITION;
        self.dev_state = MhiState::RESET;
        let mut reset = false;
        if prev.reg_access_valid() {
            let st = self.read_state()?;
            let ee = self.read_ee()?;
            reset = st == MhiState::SYS_ERR || (ee != Ee::PBL && ee != Ee::SBL);
        }
        if reset {
            hal.fence(Fence::DmaWrite);
            self.set_mhi_state(MhiState::RESET)?;
            if let Err(e) = wait::bit(
                hal,
                Wait::Reset,
                &self.regs,
                MHICTRL,
                Mhictrl::RESET,
                false,
                self.cfg.timeouts.reset,
            )
            .await
            {
                self.pm = tryset(self.pm, PmState::SYS_ERR_FAIL);
                return Err(e.into());
            }
            self.bhi()?.write(BHI_INTVEC, 0);
        }
        self.wake = Wake::NONE;
        self.reset_rings();
        self.reset_channels();
        let ee = self.read_ee()?;
        if ee.in_pbl() {
            self.pm_to(PmState::POR)?;
        }
        self.boot(hal, image, ee).await
    }

    /// `mhi_rddm_prepare()`: describe the caller's dump buffers in the
    /// vector table `vector` and program the BHIe receive vector, so a
    /// crashing device can write its RAM dump.
    pub fn rddm_prepare<B: Barrier + ?Sized, D2: DmaBuffer>(
        &mut self,
        b: &B,
        segments: &[Segment],
        vector: &mut D2,
    ) -> Result<()> {
        if !self.cfg.rddm {
            return Err(Invalid::NoRddm.into());
        }
        let size = write_vector_table(vector, segments)?;
        let table = vector.bus_addr().0;
        let seq = self.next_seq();
        let w = self.bhie()?;
        b.fence(Fence::DmaWrite);
        w.write(BHIE_RXVECADDR_HIGH, hi(table));
        w.write(BHIE_RXVECADDR_LOW, table as u32);
        w.write(BHIE_RXVECSIZE, size as u32);
        let db = w.read(BHIE_RXVECDB);
        if db.is_all_ones() {
            return Err(Error::Gone);
        }
        w.write(BHIE_RXVECDB, db.with(VecDb::SEQNUM, seq));
        self.rddm_seq = seq;
        Ok(())
    }

    /// `mhi_download_rddm_image(.., false)`: wait for the device to finish
    /// writing the dump into the buffers [`rddm_prepare`](Self::rddm_prepare)
    /// described. The bytes are the caller's to `sync_for_cpu` and read.
    pub async fn rddm_download<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<RddmStatus> {
        let w = self.bhie()?;
        let s = wait::until(hal, Wait::Rddm, self.cfg.timeouts.rddm, || {
            let s = w.read(BHIE_RXVECSTATUS);
            if s.is_all_ones() {
                return Some(Err(Error::Gone));
            }
            (s.get(VecStatus::STATUS) != 0).then_some(Ok(s))
        })
        .await??;
        let status = s.get(VecStatus::STATUS);
        if status != BHIE_STATUS_XFER_COMPL {
            return Err(Fault::RddmFailed { status }.into());
        }
        Ok(RddmStatus {
            seq: s.get(VecStatus::SEQNUM),
        })
    }

    /// `mhi_force_rddm_mode()`: ask for SYS_ERR and wait for the RDDM EE.
    pub async fn force_rddm<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        if self.ee == Ee::RDDM {
            return Ok(());
        }
        hal.fence(Fence::DmaWrite);
        self.set_mhi_state(MhiState::SYS_ERR)?;
        let mut w = Paced::start(hal, Wait::RddmEntry, self.cfg.timeouts.rddm);
        loop {
            if self.read_ee()? == Ee::RDDM {
                self.ee = Ee::RDDM;
                w.ready(());
                return Ok(());
            }
            while let Some(ev) = self.poll_ctrl(hal)? {
                if ev == CtrlEvent::Rddm {
                    w.ready(());
                    return Ok(());
                }
            }
            w.not_yet_unread().await?;
        }
    }

    /// `mhi_soc_reset()`: the generic SoC reset (`MHI_SOC_RESET_REQ`), for
    /// a controller without its own (ath11k resets the SoC through its own
    /// registers). The device reboots into its boot ROM; prepare and power
    /// up again.
    pub fn soc_reset<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<()> {
        b.fence(Fence::DmaWrite);
        self.regs
            .write(MHI_SOC_RESET_REQ, crate::regs::MHI_SOC_RESET_REQ_BIT);
        // "Flush the posted write to the device"
        if self.regs.read(MHI_SOC_RESET_REQ) == u32::MAX {
            return Err(Error::Gone);
        }
        self.ee = Ee::MAX;
        self.dev_state = MhiState::RESET;
        Ok(())
    }

    /// `mhi_power_down()`: move to `SHUTDOWN_PROCESS` (graceful) or
    /// `LD_ERR_FATAL_DETECT`, reset the device unless the link is dead or
    /// it holds an RDDM dump, wait for READY outside PBL, empty the rings,
    /// disable every channel and end in `DISABLE`. Timeouts are reported
    /// as ignored results, as Linux only logs them; a departed device is
    /// an error.
    pub async fn power_down<H: Hal + ?Sized>(&mut self, hal: &H, graceful: bool) -> Result<()> {
        if self.pm == PmState::DISABLE {
            return Ok(());
        }
        let to = if graceful {
            PmState::SHUTDOWN_PROCESS
        } else {
            PmState::LD_ERR_FATAL_DETECT
        };
        let cur = tryset(self.pm, to);
        self.pm = if cur == to {
            cur
        } else {
            PmState::LD_ERR_FATAL_DETECT
        };
        self.ee = Ee::DISABLE_TRANSITION;
        self.dev_state = MhiState::RESET;
        let r = self.disable_transition(hal).await;
        let to = if r.is_ok() { State::Off } else { State::Failed };
        lifecycle::enter(hal, &mut self.state, to);
        r
    }

    /// `mhi_pm_disable_transition()`.
    async fn disable_transition<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        hal.fence(Fence::DmaWrite);
        if !self.pm.in_fatal() && self.bhi.is_some() {
            let skip = self.cfg.rddm && self.read_ee()? == Ee::RDDM;
            if !skip {
                self.set_mhi_state(MhiState::RESET)?;
                let t = self.cfg.timeouts;
                match wait::bit(
                    hal,
                    Wait::Reset,
                    &self.regs,
                    MHICTRL,
                    Mhictrl::RESET,
                    false,
                    t.reset,
                )
                .await
                {
                    Err(wait::Waited::Gone { .. }) => return Err(Error::Gone),
                    // linux: "Device failed to clear MHI Reset"
                    r => hw::ignore(hal, Wait::Reset, r.map_err(Error::from)),
                }
                self.bhi()?.write(BHI_INTVEC, 0);
                if !self.read_ee()?.in_pbl() {
                    match wait::bit(
                        hal,
                        Wait::Ready,
                        &self.regs,
                        MHISTATUS,
                        Mhistatus::READY,
                        true,
                        t.ready,
                    )
                    .await
                    {
                        Err(wait::Waited::Gone { .. }) => return Err(Error::Gone),
                        // linux: "Device failed to enter READY state"
                        r => hw::ignore(hal, Wait::Ready, r.map_err(Error::from)),
                    }
                }
            }
        }
        self.wake = Wake::NONE;
        self.reset_rings();
        self.reset_channels();
        self.pm = tryset(self.pm, PmState::DISABLE);
        Ok(())
    }
}
