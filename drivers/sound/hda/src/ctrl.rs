//! The control path: link reset, controller initialisation, CORB/RIRB
//! bring-up, codec detection and verb execution with Linux's fallback
//! policy, stream coordination (`SSYNC`, `INTCTL`, the position buffer),
//! shutdown.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | `azx_first_init` up to the first write (GCAP, stream counts, 64-bit) |
//! | [`Controller::init_chip`] | `azx_init_chip` → `snd_hdac_bus_init_chip` (`reset_link`, `azx_int_clear`, `init_cmd_io`, `azx_int_enable`, `DPLBASE`) |
//! | [`Controller::reset_link`] | `snd_hdac_bus_reset_link` |
//! | [`Controller::stop_chip`] | `snd_hdac_bus_stop_chip` |
//! | [`Controller::detect_codecs`] | `azx_probe_codecs` (`probe_codec`) |
//! | [`Controller::submit_verb`], [`poll_verb`](Controller::poll_verb) | `azx_send_cmd` / `azx_single_send_cmd`, one look of `azx_rirb_get_response` / `azx_single_wait_for_response` |
//! | [`Controller::escalate`], [`recover`](Controller::recover) | the fallback ladder of `azx_rirb_get_response` and `codec_exec_verb`'s bus reset |
//! | [`Controller::exec_verb`] | `snd_hdac_bus_exec_verb_unlocked` over the above |
//! | [`Controller::take_irq`], [`IrqHandle`], [`Controller::on_irq`] | the controller half of `azx_interrupt` |
//! | [`Controller::prepare_stream`], [`start_streams`](Controller::start_streams), [`stop_streams`](Controller::stop_streams) | `azx_pcm_prepare`, `azx_pcm_trigger` with `snd_hdac_stream_sync_trigger` / `snd_hdac_stream_sync` |
//! | [`Controller::shutdown`] | `__azx_shutdown_chip` |
//!
//! Everything that waits is an `async fn` whose only `Pending` comes from
//! `Sleep::sleep`, bounded by [`Timeouts`].
//!
//! ## Verbs without a future
//!
//! [`exec_verb`](Controller::exec_verb) is a convenience over three sync
//! primitives that never wait, so an embedder that cannot hold a future
//! across its own events (a driver process fed by IPC, an interrupt-driven
//! state machine) drives verbs itself:
//!
//! ```text
//! ctrl.submit_verb(&b, verb)?          // Submit::Sent, or Busy: poll and retry
//! loop {                               // on the embedder's own schedule
//!     if let Some(r) = ctrl.poll_verb(&b, verb.cad())? { break r }
//!     if timed_out { match ctrl.escalate(&diag, verb.cad()) { .. } }
//! }
//! ```
//!
//! [`Escalation`] is Linux's ladder as a value: polling mode, bus reset,
//! single-command mode, give up. [`Config::verb_recovery`] chooses whether
//! `exec_verb` climbs it by itself ([`Recovery::Linux`], the default) or
//! returns after one step ([`Recovery::Manual`]).

use core::time::Duration;

use hw::pci::PciKey;
use hw::time::{ms, us};
use hw::{Barrier, Bound, Diag, DmaBuffer, Field, Mmio, PciConfig, Sleep, lifecycle, log, wait};

use crate::cmd::{CommandIo, RirbUpdate, SendError, immediate};
use crate::error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use crate::quirks::{
    self, Board, DriverCaps, DriverType, PositionFix, PositionMethod, PositionPolicy,
};
use crate::regs::{
    self, Corbctl, Corbrp, Dplbase, Gcap, Gctl, Intctl, Intsts, Irs, Rirbctl, Rirbsts, Rirbwp,
    SdCtl, SdSts, sd,
};
use crate::stream::{
    BdlOptions, Direction, PeriodGeometry, Stream, StreamInfo, StreamLayout, bdl_pos_adj_bytes,
};
use crate::wire::verb::param;
use crate::wire::{Response, StreamFormat, Verb};

/// Every bounded wait and fixed delay the control path performs, with
/// Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `CORBRP.RST` to read set, then `CORBRP` to read zero
    /// (`azx_clear_corbrp`: 1000 × `udelay(1)`).
    pub corb_rp_reset: Bound,
    /// The CORB and RIRB DMA engines to stop (`hdac_wait_for_cmd_dmas`:
    /// 100 ms each, `udelay(10)`).
    pub cmd_dma_stop: Bound,
    /// `GCTL.CRST` to follow a write, entering and leaving reset
    /// (`snd_hdac_bus_enter/exit_link_reset`: 100 ms, `usleep_range(500, 1000)`).
    pub link_reset: Bound,
    /// Settle time in reset "for codec PLL ... per spec Rev 0.9 section
    /// 5.5.1" (`usleep_range(500, 1000)`).
    pub pll_settle: Duration,
    /// Time for codecs to initialise after leaving reset ("Brent Chartrand
    /// said to wait >= 540us", `usleep_range(1000, 1200)`).
    pub codec_init: Duration,
    /// A codec response (`snd_hdac_bus_get_response_rirb`: 1000 ms), at
    /// the slow interval: `schedule_timeout(msecs_to_jiffies(2))` when not
    /// polling, the "too slow response" `msleep(2)` after
    /// [`response_fast`](Self::response_fast), always with
    /// `needs_damn_long_delay` (NVIDIA).
    pub response: Bound,
    /// The first part of [`response`](Self::response) in polling mode:
    /// `LOOP_COUNT_MAX` = 3000 iterations of `udelay(10)`.
    pub response_fast: Bound,
    /// The immediate command interface to become free, then to deliver
    /// (`azx_single_send_cmd`, `azx_single_wait_for_response`: 50 × `udelay(1)`).
    pub immediate: Bound,
    /// A stream to enter or leave reset (`snd_hdac_stream_reset`: 300 us, 3 us).
    pub stream_reset: Bound,
    /// `SD_FIFOSIZE` to become non-zero (`snd_hdac_stream_setup`: 300 us, 3 us).
    pub fifo_size: Bound,
    /// Every synchronised stream's FIFO to become ready on start, or `RUN`
    /// to clear on stop (`snd_hdac_stream_sync`: 5000 × `cpu_relax()`,
    /// bounded here at 5 ms, 1 us).
    pub stream_sync: Bound,
    /// A node to reach a requested power state (`snd_hdac_sync_power_state`:
    /// 500 ms, `msleep(1)`).
    pub power_state: Bound,
    /// Delay after a codec rejects a power state (`msleep(20)`).
    pub power_state_error_delay: Duration,
    /// De-pop delay before D3 (`hda_set_power_state`: `msleep(100)`).
    pub depop: Duration,
    /// De-pop delay before D3 on EPSS codecs (`msleep(10)`).
    pub depop_epss: Duration,
    /// Delay after `SRST` on a running stream (`bus->dma_stop_delay`, zero on PCI).
    pub dma_stop_delay: Duration,
    /// On `CTX_WORKAROUND` controllers (Creative X-Fi), how long after a
    /// response interrupt the RIRB may be read (`azx_interrupt`:
    /// `udelay(80)` before `snd_hdac_bus_update_rirb`); see
    /// [`RirbWork::After`].
    pub ctx_rirb_settle: Duration,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        corb_rp_reset: Bound::new(ms(1), us(1)),
        cmd_dma_stop: Bound::new(ms(100), us(10)),
        link_reset: Bound::new(ms(100), us(500)),
        pll_settle: us(500),
        codec_init: ms(1),
        response: Bound::new(ms(1000), ms(2)),
        response_fast: Bound::new(ms(30), us(10)),
        immediate: Bound::new(us(50), us(1)),
        stream_reset: Bound::new(us(300), us(3)),
        fifo_size: Bound::new(us(300), us(3)),
        stream_sync: Bound::new(ms(5), us(1)),
        power_state: Bound::new(ms(500), ms(1)),
        power_state_error_delay: ms(20),
        depop: ms(100),
        depop_epss: ms(10),
        dma_stop_delay: Duration::ZERO,
        ctx_rirb_settle: us(80),
    };
}

/// How many times the control path repeats a step Linux repeats.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// `hda_set_power_state`: `SET_POWER_STATE` and sync, while the codec
    /// reports an error (`for (count = 0; count < 10; count++)`).
    pub power_state: u8,
}

impl Retries {
    /// The Linux values.
    pub const LINUX: Self = Self { power_state: 10 };
}

/// Who climbs the verb-timeout ladder.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Recovery {
    /// [`Controller::exec_verb`] climbs it as Linux does: polling mode,
    /// then a bus reset if allowed, then single-command mode.
    Linux,
    /// `exec_verb` takes the decision ([`Controller::escalate`]) and
    /// returns it in [`Fault::NoResponse`]; the caller performs the step
    /// with [`Controller::recover`] and re-issues the verb if it wants to.
    Manual,
}

/// The `single_cmd` module parameter: whether verbs may go through the
/// immediate command interface.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SingleCmd {
    /// `-1`: the CORB, falling back to the immediate interface after a
    /// response timeout (`azx_rirb_get_response`).
    Fallback,
    /// `1`: the immediate interface from the start.
    Always,
    /// `0`: the CORB only; a lost response fails the verb.
    Never,
}

/// What [`Controller::exec_verb`] does when a codec does not answer
/// (`azx_rirb_get_response`, `codec_exec_verb`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VerbRecovery {
    /// Who climbs the ladder.
    pub mode: Recovery,
    /// `bus->allow_bus_reset`: reset the bus once on a fatal communication
    /// error before switching to single-command mode (codec drivers set
    /// it; off by default).
    pub bus_reset: bool,
    /// The `single_cmd` module parameter.
    pub single_cmd: SingleCmd,
}

impl VerbRecovery {
    /// Linux's defaults: automatic, no bus reset, single-command fallback.
    pub const LINUX: Self = Self {
        mode: Recovery::Linux,
        bus_reset: false,
        single_cmd: SingleCmd::Fallback,
    };
}

/// A recovery step after a verb's response did not arrive in time: the
/// rungs of `azx_rirb_get_response`'s ladder, in order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Escalation {
    /// Switched to polling mode ("azx_get_response timeout, switching to
    /// polling mode"): wait for the same response again, polling fast.
    PollingMode,
    /// A bus reset is due ("No response from codec, resetting bus"):
    /// [`Controller::bus_reset`], then send the verb again
    /// (`codec_exec_verb`). Codec state is lost.
    BusReset,
    /// Switched to single-command mode ("switching to single_cmd mode"):
    /// the CORB and RIRB DMA engines stop ([`Controller::stop_cmd_io`]) and
    /// every later verb uses the immediate interface. The verb failed.
    SingleCmd,
    /// No step left (probing a codec slot, `single_cmd=0`, or the
    /// immediate interface itself timed out): the verb failed.
    GiveUp,
}

impl core::fmt::Display for Escalation {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Escalation::PollingMode => "switched to polling mode",
            Escalation::BusReset => "bus reset due",
            Escalation::SingleCmd => "switched to single-command mode",
            Escalation::GiveUp => "no fallback left",
        })
    }
}

/// The rung of `azx_rirb_get_response`'s ladder a response timeout calls
/// for, from the controller's flags: not yet polling → `PollingMode`;
/// probing a codec slot or `single_cmd=0` → `GiveUp`; a bus reset allowed
/// (`allow_bus_reset`) and not `reset_spent` (tried since the last answer,
/// `response_reset`, or in progress, `in_reset`) → `BusReset`; else
/// `SingleCmd`. [`Controller::escalate`] applies it (sets `polling`,
/// `response_reset`, the command mode).
#[must_use]
pub const fn next_escalation(
    polling: bool,
    probing: bool,
    reset_spent: bool,
    recovery: VerbRecovery,
) -> Escalation {
    if !polling {
        Escalation::PollingMode
    } else if probing || matches!(recovery.single_cmd, SingleCmd::Never) {
        Escalation::GiveUp
    } else if recovery.bus_reset && !reset_spent {
        Escalation::BusReset
    } else {
        Escalation::SingleCmd
    }
}

/// Caller-supplied configuration: Linux's module parameters and the
/// decisions `azx_create` / `azx_bus_init` / `azx_first_init` take from
/// the PCI function.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The PCI identity: id, subsystem (for the subsystem-keyed quirk
    /// lists), revision, class.
    pub pci: PciKey,
    /// The `azx_ids` row: driver type and `AZX_DCAPS_*` flags.
    pub board: Board,
    /// `position_fix` module parameter; `None` is `-1` (decide from the chip).
    pub position_fix: Option<PositionFix>,
    /// `bdl_pos_adj` module parameter in frames; `None` is the chip default.
    pub bdl_pos_adj: Option<u32>,
    /// Start in polling mode (`bus->polling_mode`); Linux sets it for
    /// Glenfly, Loongson and Zhaoxin HDMI, and switches to it after the
    /// first response timeout.
    pub polling_mode: bool,
    /// Snooping enabled (`azx_snoop`): off sets `SD_CTL.TP` on every
    /// stream. Linux's default is on everywhere but x86 with `SNOOP_OFF`.
    pub snoop: bool,
    /// `align_buffer_size` module parameter; `None` derives from `NO_ALIGN_BUFSIZE`.
    pub align_buffer_size: Option<bool>,
    /// `probe_mask` module parameter; `None` is `-1` (subsystem list, else all).
    pub codec_probe_mask: Option<u16>,
    /// The response-timeout policy: `single_cmd`, `allow_bus_reset`, and
    /// who climbs the ladder.
    pub verb_recovery: VerbRecovery,
    /// The wait bounds (tests shorten them).
    pub timeouts: Timeouts,
    /// The repeat counts.
    pub retries: Retries,
}

impl Config {
    /// Linux's defaults for a PCI function: the `azx_ids` row, no module
    /// parameters, `Timeouts::LINUX`. `None` if `snd-hda-intel` would not
    /// bind it: no row matches, or the id and subsystem are on
    /// `driver_denylist` (`azx_probe`: "Skipping the device on the
    /// denylist"). The subsystem in `key` drives the subsystem-keyed lists
    /// (`probe_mask`, `position_fix`); read the whole key with
    /// `PciKey::read_from(cfg)`.
    #[must_use]
    pub fn for_pci(key: PciKey) -> Option<Self> {
        if quirks::is_denylisted(key) {
            return None;
        }
        quirks::board_for(key).map(|board| Self::for_board(key, board))
    }

    /// A configuration for an explicit board row.
    #[must_use]
    pub const fn for_board(pci: PciKey, board: Board) -> Self {
        let polling_mode = matches!(
            board.driver,
            DriverType::GfHdmi | DriverType::Loongson | DriverType::ZhaoxinHdmi
        );
        Self {
            pci,
            board,
            position_fix: None,
            bdl_pos_adj: None,
            polling_mode,
            snoop: !board.caps.contains(DriverCaps::SNOOP_OFF),
            align_buffer_size: None,
            codec_probe_mask: None,
            verb_recovery: VerbRecovery::LINUX,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
        }
    }

    /// `check_position_fix` for this configuration.
    #[must_use]
    pub fn position_fix(&self) -> PositionFix {
        quirks::check_position_fix(self.board, self.pci.subsystem, self.position_fix)
    }
    /// `assign_position_fix` for this configuration.
    #[must_use]
    pub fn position_policy(&self) -> PositionPolicy {
        PositionPolicy::assign(self.position_fix(), self.board.caps)
    }
    /// The BDL position adjustment in frames (`chip->bdl_pos_adj`).
    #[must_use]
    pub const fn bdl_pos_adj_frames(&self) -> u32 {
        match self.bdl_pos_adj {
            Some(v) => v,
            None => quirks::default_bdl_pos_adj(self.pci.id, self.board.driver),
        }
    }
    /// `azx_bus_init`: `bus->corbrp_self_clear`.
    #[must_use]
    pub const fn corbrp_self_clear(&self) -> bool {
        self.board.caps.contains(DriverCaps::CORBRP_SELF_CLEAR)
    }
    /// `azx_bus_init`: `bus->align_bdle_4k`.
    #[must_use]
    pub const fn align_bdle_4k(&self) -> bool {
        self.board.caps.contains(DriverCaps::BDLE_4K_BOUNDARY)
    }
    /// `azx_bus_init`: `bus->use_pio_for_commands`.
    #[must_use]
    pub const fn use_pio_for_commands(&self) -> bool {
        self.board.caps.contains(DriverCaps::PIO_COMMANDS)
    }
    /// `azx_create`: "Enable delay in RIRB handling" on NVIDIA.
    #[must_use]
    pub const fn needs_damn_long_delay(&self) -> bool {
        matches!(self.board.driver, DriverType::Nvidia)
    }
    /// `azx_first_init`: `bus->access_sdnctl_in_dword` (Loongson, Hygon 18h M05h).
    #[must_use]
    pub const fn access_sdnctl_in_dword(&self) -> bool {
        matches!(self.board.driver, DriverType::Loongson)
            || (matches!(self.board.driver, DriverType::Hygon) && self.pci.id.device == 0x14a9)
    }
    /// `azx_first_init`: `bus->not_use_interrupts` (Loongson: no RIRB IRQ).
    #[must_use]
    pub const fn not_use_interrupts(&self) -> bool {
        matches!(self.board.driver, DriverType::Loongson)
    }
    /// The 128-byte buffer size alignment (`chip->align_buffer_size`).
    #[must_use]
    pub const fn align_buffer_size(&self) -> bool {
        match self.align_buffer_size {
            Some(v) => v,
            None => !self.board.caps.contains(DriverCaps::NO_ALIGN_BUFSIZE),
        }
    }
    /// `check_probe_mask`: the codec probe mask (bits 0..7), `None` for all.
    #[must_use]
    pub fn codec_probe_mask(&self) -> Option<u16> {
        self.codec_probe_mask
            .or_else(|| quirks::probe_mask_quirk(self.pci.subsystem))
    }
    /// The `SSYNC` register for this chip (`AZX_DCAPS_OLD_SSYNC`).
    #[must_use]
    pub const fn ssync_reg(&self) -> hw::Reg<u32> {
        if self.board.caps.contains(DriverCaps::OLD_SSYNC) {
            regs::OLD_SSYNC
        } else {
            regs::SSYNC
        }
    }
}

/// How verbs reach the codecs (`chip->single_cmd` / `bus->use_pio_for_commands`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CmdMode {
    /// Through the CORB and RIRB.
    Corb,
    /// Through the immediate command interface (`single_cmd`).
    Single,
}

/// What [`Controller::submit_verb`] did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[must_use]
pub enum Submit {
    /// The verb is on its way; [`Controller::poll_verb`] for its response.
    Sent,
    /// Not now: the CORB is full (Linux `-EAGAIN`: the controller has not
    /// fetched the previous 255 entries) or the immediate interface is
    /// busy (`IRS.BUSY`). Poll for responses and submit again.
    Busy,
}

/// The controller's lifecycle (`staged!` maps it onto the shared stages).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Attached: registers read, nothing written.
    New,
    /// `init_chip` done: link out of reset, command rings and interrupts
    /// up (`bus->chip_init`).
    Ready,
    /// `stop_chip` done: interrupts and command rings off.
    Stopped,
    /// `shutdown` done: the link is in reset.
    LinkReset,
}

hw::staged! {
    State {
        New => Attached,
        Ready => Running,
        Stopped => Stopped,
        LinkReset => Reset,
    }
}

/// What one interrupt was for, read and acknowledged by
/// [`IrqHandle::take_irq`] / [`Controller::take_irq`] (the register half of
/// `azx_interrupt`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Irq {
    /// `INTSTS` was zero: not this device's interrupt (shared line).
    NotOurs,
    /// `INTSTS` read all ones: the controller is gone.
    Gone,
    /// Something to do.
    Ours {
        /// Streams whose `INTSTS` bit was set; each owner hands the value
        /// to [`Stream::on_irq`], which acknowledges its `SD_STS`.
        streams: u32,
        /// `RIRBSTS` reported responses (acknowledged; the controller's
        /// [`Controller::on_irq`] consumes them).
        rirb: bool,
        /// `RIRBSTS` reported an overrun (`RIRBOIS`, acknowledged).
        rirb_overrun: bool,
        /// `STATESTS` changed (a codec appeared or woke); the mask, acknowledged.
        statests: u16,
    },
}

impl Irq {
    /// Did `INTSTS` have stream `index`'s bit?
    #[inline]
    #[must_use]
    pub const fn stream(self, index: u8) -> bool {
        matches!(self, Irq::Ours { streams, .. } if streams & (1 << index) != 0)
    }
}

/// What [`Controller::on_irq`] (or [`Controller::read_rirb`]) did with the
/// response ring.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[must_use]
pub enum RirbWork {
    /// The interrupt did not announce responses.
    Idle,
    /// The ring was read; what it held.
    Read(RirbUpdate),
    /// Responses are waiting but this controller needs them to settle
    /// (`CTX_WORKAROUND`): call [`Controller::read_rirb`] once this much
    /// time has passed since the interrupt.
    After(Duration),
    /// `RIRBWP` read all ones: the controller is gone.
    Gone,
}

impl RirbWork {
    /// The update, if the ring was read.
    #[inline]
    #[must_use]
    pub const fn update(self) -> Option<RirbUpdate> {
        match self {
            Self::Read(u) => Some(u),
            _ => None,
        }
    }
}

/// Read and acknowledge the controller's interrupt causes (`INTSTS`,
/// `RIRBSTS`, `STATESTS`) through `regs`; never touches DMA memory.
#[inline]
fn take_irq_on<M: Mmio>(regs: &M) -> Irq {
    let sts: Intsts = regs.read(regs::INTSTS);
    if sts.0 == 0 {
        return Irq::NotOurs;
    }
    if sts.is_all_ones() {
        return Irq::Gone;
    }
    let streams = sts.get(Intsts::STREAMS);
    let (mut rirb, mut rirb_overrun, mut statests) = (false, false, 0);
    if sts.is_set(Intsts::CIE) {
        let r: Rirbsts = regs.read(regs::RIRBSTS);
        if r.0 & regs::RIRB_INT_MASK != 0 {
            // "Clearing the interrupt status here ensures that no
            // interrupt gets masked after the RIRB wp is read"
            regs.write(regs::RIRBSTS, Rirbsts(regs::RIRB_INT_MASK));
            rirb_overrun = r.is_set(Rirbsts::OVERRUN);
            rirb = r.is_set(Rirbsts::IRQ);
        }
        statests = regs.read(regs::STATESTS) & regs::STATESTS_INT_MASK;
        if statests != 0 {
            regs.write(regs::STATESTS, statests);
        }
    }
    Irq::Ours {
        streams,
        rirb,
        rirb_overrun,
        statests,
    }
}

/// The interrupt context's view of the controller: a register handle and
/// nothing else, so an interrupt handler can read and acknowledge the
/// causes without the [`Controller`] (which the control task owns) and
/// without a `hal` (so it cannot log or wait).
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    regs: M,
}

impl<M: Mmio> IrqHandle<M> {
    /// Read and acknowledge `INTSTS`'s controller causes; see [`Irq`]. The
    /// owner of the [`Controller`] applies the result with
    /// [`Controller::on_irq`], each stream owner with [`Stream::on_irq`].
    /// Linux loops up to ten times while anything was active; a caller
    /// doing the same calls this again while it returns [`Irq::Ours`].
    #[inline]
    pub fn take_irq(&self) -> Irq {
        take_irq_on(&self.regs)
    }
}

/// The HD Audio controller: registers, the command rings, the position
/// buffer and the bring-up state.
///
/// See the [crate docs](crate) for the ownership and concurrency contract.
pub struct Controller<M, D> {
    regs: M,
    cfg: Config,
    gcap: Gcap,
    version: (u8, u8),
    layout: StreamLayout,
    dma64: bool,
    cmd: CommandIo<D>,
    posbuf: Option<D>,
    position: PositionPolicy,
    codec_mask: u16,
    state: State,
    mode: CmdMode,
    polling: bool,
    probing: bool,
    response_reset: bool,
    in_reset: bool,
}

impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// Attach: read `GCAP`, `VMIN`/`VMAJ`, derive the stream layout and
    /// 64-bit capability (`azx_first_init` before its first write),
    /// validate the ring page (`rb`, one 4 KiB page, 128-byte aligned) and
    /// the position buffer (`posbuf`, 8 bytes per stream, 128-byte
    /// aligned; `None` forces `LPIB` positions). Writes nothing.
    pub fn new(regs: M, rb: D, posbuf: Option<D>, cfg: Config) -> Result<Self> {
        let gcap: Gcap = regs.read(regs::GCAP);
        if gcap.is_all_ones() {
            return Err(Error::Gone);
        }
        let vmin: u8 = regs.read(regs::VMIN);
        let vmaj: u8 = regs.read(regs::VMAJ);
        let mut capture = gcap.get(Gcap::ISS) as u8;
        let mut playback = gcap.get(Gcap::OSS) as u8;
        if capture == 0 && playback == 0 {
            // "gcap didn't give any info, switching to old method"
            (playback, capture) = quirks::fallback_streams(cfg.board.driver);
        }
        if capture == 0 && playback == 0 {
            return Err(Unsupported::NoStreams.into());
        }
        // "number of I/O streams is %d, forcing separate stream tags"
        let separate_tags = cfg.board.caps.contains(DriverCaps::SEPARATE_STREAM_TAG)
            || u16::from(capture) + u16::from(playback) > 15;
        let layout = StreamLayout {
            capture_streams: capture,
            playback_streams: playback,
            bidir_streams: gcap.get(Gcap::BSS) as u8,
            separate_tags,
        };
        // "disable 64bit DMA address on some devices"
        let dma64 = gcap.is_set(Gcap::OK64) && !cfg.board.caps.contains(DriverCaps::NO_64BIT);
        let cmd = CommandIo::new(rb)?;
        let mut position = cfg.position_policy();
        if let Some(pb) = &posbuf {
            let need = usize::from(layout.num_streams()) * 8;
            if pb.len() < need {
                return Err(Invalid::BufferTooSmall {
                    need,
                    have: pb.len(),
                }
                .into());
            }
            if !pb.bus_addr().is_aligned(128) {
                return Err(Invalid::BufferMisaligned { align: 128 }.into());
            }
        } else {
            position = PositionPolicy {
                method: [PositionMethod::Lpib; 2],
                delay: [quirks::DelayMethod::None; 2],
            };
        }
        let mode =
            if cfg.verb_recovery.single_cmd == SingleCmd::Always || cfg.use_pio_for_commands() {
                CmdMode::Single
            } else {
                CmdMode::Corb
            };
        Ok(Self {
            regs,
            cfg,
            gcap,
            version: (vmaj, vmin),
            layout,
            dma64,
            cmd,
            posbuf,
            position,
            codec_mask: 0,
            state: State::New,
            mode,
            polling: cfg.polling_mode,
            probing: false,
            response_reset: false,
            in_reset: false,
        })
    }

    // ------------------------------------------------------------------
    // Accessors
    // ------------------------------------------------------------------

    /// The configuration.
    #[inline]
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The capability flags in effect.
    #[inline]
    #[must_use]
    pub const fn quirks(&self) -> DriverCaps {
        self.cfg.board.caps
    }
    /// The wait bounds in use.
    #[inline]
    #[must_use]
    pub const fn timeouts(&self) -> &Timeouts {
        &self.cfg.timeouts
    }
    /// The register region (BAR0).
    #[inline]
    #[must_use]
    pub const fn mmio(&self) -> &M {
        &self.regs
    }
    /// The lifecycle state.
    #[inline]
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// `GCAP` as read at attach.
    #[inline]
    #[must_use]
    pub const fn gcap(&self) -> Gcap {
        self.gcap
    }
    /// `(VMAJ, VMIN)`.
    #[inline]
    #[must_use]
    pub const fn version(&self) -> (u8, u8) {
        self.version
    }
    /// The stream layout.
    #[inline]
    #[must_use]
    pub const fn stream_layout(&self) -> &StreamLayout {
        &self.layout
    }
    /// 64-bit DMA addresses allowed.
    #[inline]
    #[must_use]
    pub const fn dma64(&self) -> bool {
        self.dma64
    }
    /// Codecs detected by the last link reset (`STATESTS`), one bit per address.
    #[inline]
    #[must_use]
    pub const fn codec_mask(&self) -> u16 {
        self.codec_mask
    }
    /// Has `init_chip` completed since the last `stop_chip`?
    #[inline]
    #[must_use]
    pub const fn is_chip_init(&self) -> bool {
        matches!(self.state, State::Ready)
    }
    /// Current command mode.
    #[inline]
    #[must_use]
    pub const fn cmd_mode(&self) -> CmdMode {
        self.mode
    }
    /// In polling mode (fast RIRB polls)?
    #[inline]
    #[must_use]
    pub const fn polling_mode(&self) -> bool {
        self.polling
    }
    /// The position policy per direction.
    #[inline]
    #[must_use]
    pub const fn position_policy(&self) -> &PositionPolicy {
        &self.position
    }
    /// The command rings.
    #[inline]
    pub fn command_io(&mut self) -> &mut CommandIo<D> {
        &mut self.cmd
    }
    /// The position buffer, if any.
    #[inline]
    pub fn posbuf(&self) -> Option<&D> {
        self.posbuf.as_ref()
    }
    /// The position buffer, mutably.
    #[inline]
    pub fn posbuf_mut(&mut self) -> Option<&mut D> {
        self.posbuf.as_mut()
    }
    /// Does the controller program the position buffer (`bus->use_posbuf`)?
    #[inline]
    #[must_use]
    pub const fn uses_posbuf(&self) -> bool {
        self.posbuf.is_some() && self.position.uses_posbuf()
    }
    /// `WALLCLK`.
    #[inline]
    #[must_use]
    pub fn wallclk(&self) -> u32 {
        self.regs.read(regs::WALLCLK)
    }
    /// `INTSTS`: a peek that acknowledges nothing.
    #[inline]
    #[must_use]
    pub fn intsts(&self) -> Intsts {
        self.regs.read(regs::INTSTS)
    }
    /// `STATESTS`.
    #[inline]
    #[must_use]
    pub fn statests(&self) -> u16 {
        self.regs.read(regs::STATESTS)
    }
    /// Take the oldest unsolicited response.
    #[inline]
    pub fn take_unsol(&mut self) -> Option<Response> {
        self.cmd.unsol().pop()
    }

    // ------------------------------------------------------------------
    // PCI configuration space
    // ------------------------------------------------------------------

    /// `azx_init_pci`: the probe-time configuration-space writes, before
    /// [`init_chip`](Self::init_chip). Clears bits 0-2 of `TCSEL` ("TCSEL
    /// == Traffic Class Select Register, which sets PCI express QOS.
    /// Ensuring these bits are 0 clears playback static on some HD Audio
    /// codecs") unless `NO_TCSEL`; then, by the board's snoop type, sets
    /// the ATI SB snoop byte to [`Config::snoop`], sets NVIDIA's three
    /// coherence bytes, or programs the SCH/PCH `DEVC.NOSNOOP` bit to
    /// `!snoop` (writing only when it differs). Touches configuration space
    /// only. Returns whether snooping ends up enabled where that is
    /// readable (Linux logs "SCH snoop: Enabled/Disabled"); `None` for the
    /// other snoop types.
    pub fn init_pci<C: PciConfig + ?Sized>(&self, pci: &C) -> Option<bool> {
        // update_pci_byte(pci, reg, mask, val)
        let update_byte = |reg: u16, mask: u8, val: u8| {
            let data = pci.read8(reg);
            pci.write8(reg, (data & !mask) | val);
        };
        let caps = self.cfg.board.caps;
        if !caps.contains(DriverCaps::NO_TCSEL) {
            update_byte(regs::PCIREG_TCSEL, regs::PCIREG_TCSEL_MASK, 0);
        }
        let snoop = self.cfg.snoop;
        match caps.snoop_type() {
            quirks::SnoopType::None => None,
            quirks::SnoopType::Ati => {
                update_byte(
                    regs::ATI_SB450_HDAUDIO_MISC_CNTR2_ADDR,
                    regs::ATI_SB450_HDAUDIO_SNOOP_MASK,
                    if snoop {
                        regs::ATI_SB450_HDAUDIO_ENABLE_SNOOP
                    } else {
                        0
                    },
                );
                None
            }
            quirks::SnoopType::Nvidia => {
                update_byte(
                    regs::NVIDIA_HDA_TRANSREG_ADDR,
                    0x0f,
                    regs::NVIDIA_HDA_ENABLE_COHBITS,
                );
                update_byte(
                    regs::NVIDIA_HDA_ISTRM_COH,
                    0x01,
                    regs::NVIDIA_HDA_ENABLE_COHBIT,
                );
                update_byte(
                    regs::NVIDIA_HDA_OSTRM_COH,
                    0x01,
                    regs::NVIDIA_HDA_ENABLE_COHBIT,
                );
                None
            }
            quirks::SnoopType::Sch => {
                let mut devc = pci.read16(regs::INTEL_SCH_HDA_DEVC);
                let nosnoop = devc & regs::INTEL_SCH_HDA_DEVC_NOSNOOP != 0;
                if nosnoop == snoop {
                    devc &= !regs::INTEL_SCH_HDA_DEVC_NOSNOOP;
                    if !snoop {
                        devc |= regs::INTEL_SCH_HDA_DEVC_NOSNOOP;
                    }
                    pci.write16(regs::INTEL_SCH_HDA_DEVC, devc);
                    devc = pci.read16(regs::INTEL_SCH_HDA_DEVC);
                }
                Some(devc & regs::INTEL_SCH_HDA_DEVC_NOSNOOP == 0)
            }
        }
    }

    // ------------------------------------------------------------------
    // Link reset / chip init / stop
    // ------------------------------------------------------------------

    /// `snd_hdac_bus_enter_link_reset`: clear `CRST`, wait for it to read 0.
    pub async fn enter_link_reset<H: Sleep + Diag>(&mut self, hal: &H) -> Result<()> {
        self.regs.modify(regs::GCTL, |g| g.without(Gctl::RESET));
        let t = self.cfg.timeouts.link_reset;
        // Linux logs nothing here and carries on; the caller learns from
        // `reset_link`'s GCTL check. We report it.
        wait::bit(
            hal,
            Wait::LinkResetEnter,
            &self.regs,
            regs::GCTL_B,
            Field::bit(0),
            false,
            t,
        )
        .await?;
        Ok(())
    }

    /// `snd_hdac_bus_exit_link_reset`: set `CRST`, wait for `GCTL` to read
    /// non-zero.
    pub async fn exit_link_reset<H: Sleep + Diag>(&mut self, hal: &H) -> Result<()> {
        if self.cfg.access_sdnctl_in_dword() {
            self.regs.modify(regs::GCTL, |g| g.with(Gctl::RESET, 1));
        } else {
            self.regs.modify(regs::GCTL_B, |g| g | 1);
        }
        let regs = &self.regs;
        wait::until(
            hal,
            Wait::LinkResetExit,
            self.cfg.timeouts.link_reset,
            || match regs.read(regs::GCTL_B) {
                u8::MAX => Some(Err(Error::Gone)),
                0 => None,
                _ => Some(Ok(())),
            },
        )
        .await?
    }

    /// `snd_hdac_bus_reset_link(bus, full_reset)`: with `full_reset`, clear
    /// `STATESTS` if the link is up, enter reset, settle, leave reset, wait
    /// for codecs; then check `GCTL` is non-zero and record the codecs
    /// `STATESTS` reports (only if none are known yet, as Linux does).
    pub async fn reset_link<H: Sleep + Diag>(&mut self, hal: &H, full_reset: bool) -> Result<()> {
        let t = self.cfg.timeouts;
        if full_reset {
            // "clear STATESTS if not in reset"
            let g: Gctl = self.regs.read(regs::GCTL);
            if g.is_all_ones() {
                return Err(Error::Gone);
            }
            if g.is_set(Gctl::RESET) {
                self.regs.write(regs::STATESTS, regs::STATESTS_INT_MASK);
            }
            // Linux ignores both timeouts and goes on to the GCTL check.
            match self.enter_link_reset(hal).await {
                Ok(()) | Err(Error::Timeout { .. }) => {}
                Err(e) => return Err(e),
            }
            hal.sleep(t.pll_settle).await;
            match self.exit_link_reset(hal).await {
                Ok(()) | Err(Error::Timeout { .. }) => {}
                Err(e) => return Err(e),
            }
            hal.sleep(t.codec_init).await;
        }
        // "check to see if controller is ready"
        match self.regs.read(regs::GCTL_B) {
            u8::MAX => return Err(Error::Gone),
            0 => return Err(Fault::NotReady.into()),
            _ => {}
        }
        // "detect codecs"
        if self.codec_mask == 0 {
            self.codec_mask = self.regs.read(regs::STATESTS) & regs::STATESTS_INT_MASK;
            log!(hal, Debug, "codec_mask = {:#x}", self.codec_mask);
        }
        Ok(())
    }

    /// `azx_int_clear`: clear every stream's status, `STATESTS`,
    /// `RIRBSTS`, `INTSTS`.
    fn int_clear(&self) {
        for i in 0..self.layout.num_streams() {
            let w = hw::Window::new(&self.regs, regs::sd_base(i));
            w.write(sd::STS, SdSts(regs::SD_INT_MASK));
        }
        self.regs.write(regs::STATESTS, regs::STATESTS_INT_MASK);
        self.regs.write(regs::RIRBSTS, Rirbsts(regs::RIRB_INT_MASK));
        self.regs.write(
            regs::INTSTS,
            Intctl(regs::INT_CTRL_EN | regs::INT_ALL_STREAM),
        );
    }

    /// `azx_int_enable`: controller and global interrupt enables.
    fn int_enable(&self) {
        self.regs.modify(regs::INTCTL, |v| {
            v.with(Intctl::CIE, 1).with(Intctl::GIE, 1)
        });
    }

    /// `azx_int_disable`: clear every stream's interrupt enables, then
    /// every bit of `INTCTL`. Assumes the streams are stopped (Linux
    /// `snd_hdac_stop_streams_and_chip`).
    fn int_disable(&self) {
        for i in 0..self.layout.num_streams() {
            let w = hw::Window::new(&self.regs, regs::sd_base(i));
            if self.cfg.access_sdnctl_in_dword() {
                w.modify(sd::CTL, |v| SdCtl(v.0 & !u32::from(regs::SD_INT_MASK)));
            } else {
                w.modify(sd::CTL_B, |v| v & !regs::SD_INT_MASK);
            }
        }
        self.regs.write(regs::INTCTL, Intctl(0));
    }

    /// `azx_clear_corbrp`: wait for `CORBRP.RST` to read set, write 0, wait
    /// for `CORBRP` to read 0. Linux logs both timeouts ("CORB reset
    /// timeout#1/#2") and carries on; here they are `Event::Ignored`.
    async fn clear_corbrp<H: Sleep + Diag>(&mut self, hal: &H) -> Result<()> {
        let t = self.cfg.timeouts.corb_rp_reset;
        let r = wait::bit(
            hal,
            Wait::CorbRpResetSet,
            &self.regs,
            regs::CORBRP,
            Corbrp::RST,
            true,
            t,
        )
        .await;
        gone_or_ignore(hal, Wait::CorbRpResetSet, r)?;
        self.regs.write(regs::CORBRP, Corbrp(0));
        let rp = Field::new(0, 16);
        let r = wait::field(
            hal,
            Wait::CorbRpResetClear,
            &self.regs,
            regs::CORBRP,
            rp,
            0,
            t,
        )
        .await;
        gone_or_ignore(hal, Wait::CorbRpResetClear, r)
    }

    /// `snd_hdac_bus_init_cmd_io`: program the CORB and RIRB bases, sizes
    /// (256), reset both pointers (with the `CORBRP` reset dance unless the
    /// chip clears it itself), `RINTCNT = 1`, enable both DMA engines (the
    /// RIRB with its interrupt unless `not_use_interrupts`), accept
    /// unsolicited responses. In single-command mode the CORB DMA is left
    /// off (`use_pio_for_commands`). The zeroed ring page is published
    /// with the [`Fence::DmaWrite`](hw::Fence) Linux's `writel()` implies
    /// before the first base write.
    pub async fn init_cmd_io<H: Sleep + Barrier + Diag>(&mut self, hal: &H) -> Result<()> {
        self.cmd.reset();
        hal.fence(hw::Fence::DmaWrite);
        let corb = self.cmd.corb_bus_addr().0;
        self.regs.write(regs::CORBLBASE, corb as u32);
        self.regs.write(regs::CORBUBASE, (corb >> 32) as u32);
        self.regs
            .write(regs::CORBSIZE, regs::RingSize(regs::RING_SIZE_256));
        self.regs.write(regs::CORBWP, regs::Corbwp(0));
        self.regs
            .write(regs::CORBRP, Corbrp(0).with(Corbrp::RST, 1));
        if !self.cfg.corbrp_self_clear() {
            self.clear_corbrp(hal).await?;
        }
        if self.mode == CmdMode::Corb {
            self.regs
                .write(regs::CORBCTL, Corbctl(0).with(Corbctl::RUN, 1));
        }
        let rirb = self.cmd.rirb_bus_addr().0;
        self.regs.write(regs::RIRBLBASE, rirb as u32);
        self.regs.write(regs::RIRBUBASE, (rirb >> 32) as u32);
        self.regs
            .write(regs::RIRBSIZE, regs::RingSize(regs::RING_SIZE_256));
        self.regs
            .write(regs::RIRBWP, Rirbwp(0).with(Rirbwp::RST, 1));
        // "set N=1, get RIRB response interrupt for new entry"
        self.regs.write(regs::RINTCNT, 1);
        let mut ctl = Rirbctl(0).with(Rirbctl::DMA_EN, 1);
        if !self.cfg.not_use_interrupts() {
            ctl = ctl.with(Rirbctl::IRQ_EN, 1);
        }
        self.regs.write(regs::RIRBCTL, ctl);
        // "Accept unsolicited responses"
        self.regs.modify(regs::GCTL, |g| g.with(Gctl::UNSOL, 1));
        Ok(())
    }

    /// `snd_hdac_bus_stop_cmd_io`: disable both DMA engines, wait for them
    /// to stop (100 ms each; Linux carries on after a timeout), stop
    /// accepting unsolicited responses.
    pub async fn stop_cmd_io<H: Sleep + Diag>(&mut self, hal: &H) -> Result<()> {
        let t = self.cfg.timeouts.cmd_dma_stop;
        self.regs.write(regs::RIRBCTL, Rirbctl(0));
        self.regs.write(regs::CORBCTL, Corbctl(0));
        let r = wait::bit(
            hal,
            Wait::RirbDmaStop,
            &self.regs,
            regs::RIRBCTL,
            Rirbctl::DMA_EN,
            false,
            t,
        )
        .await;
        gone_or_ignore(hal, Wait::RirbDmaStop, r)?;
        let r = wait::bit(
            hal,
            Wait::CorbDmaStop,
            &self.regs,
            regs::CORBCTL,
            Corbctl::RUN,
            false,
            t,
        )
        .await;
        gone_or_ignore(hal, Wait::CorbDmaStop, r)?;
        self.regs.modify(regs::GCTL, |g| g.without(Gctl::UNSOL));
        Ok(())
    }

    /// `azx_init_chip(chip, full_reset)` = `snd_hdac_bus_init_chip`: reset
    /// the link, clear interrupts, set up the command rings, enable
    /// interrupts, program the position buffer base (without the enable
    /// bit; `setup_stream` sets it), and on Creative X-Fi "correct RINTCNT"
    /// to 0xc0. No-op if already initialised. A controller that detects
    /// no codecs still initialises (Linux: "keep running the rest for the
    /// runtime PM"); read [`codec_mask`](Self::codec_mask) afterwards.
    pub async fn init_chip<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        full_reset: bool,
    ) -> Result<()> {
        if self.is_chip_init() {
            return Ok(());
        }
        self.reset_link(hal, full_reset).await?;
        self.int_clear();
        self.init_cmd_io(hal).await?;
        self.int_enable();
        if let Some(pb) = &self.posbuf
            && self.position.uses_posbuf()
        {
            let addr = pb.bus_addr().0;
            self.regs
                .write(regs::DPLBASE, Dplbase::for_addr(addr as u32, false));
            self.regs.write(regs::DPUBASE, (addr >> 32) as u32);
        }
        if self.cfg.board.caps.contains(DriverCaps::CTX_WORKAROUND) {
            self.regs.write(regs::RINTCNT, 0xc0);
        }
        lifecycle::enter(hal, &mut self.state, State::Ready);
        log!(
            hal,
            Info,
            "chip initialised (v{}.{}, {} in / {} out streams, 64-bit {}, codecs {:#x}, {:?})",
            self.version.0,
            self.version.1,
            self.layout.capture_streams,
            self.layout.playback_streams,
            self.dma64,
            self.codec_mask,
            self.cfg.board.caps
        );
        Ok(())
    }

    /// `snd_hdac_bus_stop_chip`: disable and clear interrupts, stop the
    /// command rings, clear the position buffer base. No-op if not
    /// initialised. Streams should be stopped first.
    pub async fn stop_chip<H: Sleep + Diag>(&mut self, hal: &H) -> Result<()> {
        if !self.is_chip_init() {
            return Ok(());
        }
        self.int_disable();
        self.int_clear();
        let r = self.stop_cmd_io(hal).await;
        if self.posbuf.is_some() {
            self.regs.write(regs::DPLBASE, Dplbase(0));
            self.regs.write(regs::DPUBASE, 0);
        }
        lifecycle::enter(hal, &mut self.state, State::Stopped);
        r
    }

    /// `__azx_shutdown_chip`: stop the chip and put the link in reset.
    pub async fn shutdown<H: Sleep + Diag>(&mut self, hal: &H) -> Result<()> {
        self.stop_chip(hal).await?;
        self.enter_link_reset(hal).await?;
        lifecycle::enter(hal, &mut self.state, State::LinkReset);
        Ok(())
    }

    /// `snd_hda_bus_reset`: stop and re-initialise the chip with a full
    /// link reset. The codecs' state is lost; the caller re-initialises
    /// them (`snd_hda_bus_reset_codecs`).
    pub async fn bus_reset<H: Sleep + Barrier + Diag>(&mut self, hal: &H) -> Result<()> {
        self.in_reset = true;
        let r = async {
            self.stop_chip(hal).await?;
            self.codec_mask = 0;
            self.init_chip(hal, true).await
        }
        .await;
        self.in_reset = false;
        r
    }

    // ------------------------------------------------------------------
    // Codec detection
    // ------------------------------------------------------------------

    /// `azx_probe_codecs`: for each codec address in the mask (up to
    /// `azx_max_codecs` slots, filtered by the probe mask), read the vendor
    /// id; a codec that does not answer is dropped from the mask and the
    /// chip is reset ("accessing to a non-existing codec often screws up
    /// the controller chip"). Returns the surviving mask; `NoCodecs` if
    /// none.
    pub async fn detect_codecs<H: Sleep + Barrier + Diag>(&mut self, hal: &H) -> Result<u16> {
        let max_slots = quirks::max_codecs(self.cfg.board.driver);
        let probe_mask = self.cfg.codec_probe_mask();
        if let Some(m) = probe_mask
            && m & quirks::FORCE_CODEC_MASK != 0
        {
            self.codec_mask = m & 0xff;
            log!(hal, Info, "codec_mask forced to {:#x}", self.codec_mask);
        }
        let allowed = probe_mask.map_or(0xffff, |m| m & 0xff);
        for c in 0..max_slots {
            if self.codec_mask & (1 << c) & allowed == 0 {
                continue;
            }
            self.probing = true;
            let verb = Verb::get_parameter(c, 0, param::VENDOR_ID)?;
            let r = self.exec_verb(hal, verb).await;
            self.probing = false;
            match r {
                Ok(v) if v != u32::MAX => log!(hal, Debug, "codec #{} probed OK", c),
                Ok(_) | Err(Error::Device(Fault::NoResponse { .. }) | Error::Timeout { .. }) => {
                    // "Some BIOSen give you wrong codec addresses that don't exist"
                    log!(hal, Warn, "Codec #{} probe error; disabling it...", c);
                    self.codec_mask &= !(1 << c);
                    if self.codec_mask == 0 {
                        break;
                    }
                    self.stop_chip(hal).await?;
                    self.init_chip(hal, true).await?;
                }
                Err(e) => return Err(e),
            }
        }
        if self.codec_mask & allowed == 0 {
            log!(hal, Error, "no codecs initialized");
            return Err(Fault::NoCodecs.into());
        }
        Ok(self.codec_mask & allowed)
    }

    // ------------------------------------------------------------------
    // Verbs: the sync primitives
    // ------------------------------------------------------------------

    /// Send `verb` without waiting: in CORB mode queue and publish it
    /// (`snd_hdac_bus_send_cmd_corb`, fencing for itself); in
    /// single-command mode start the immediate command if `IRS.BUSY` is
    /// clear (`azx_single_send_cmd` after its wait). `Busy` means try
    /// again after [`poll_verb`](Self::poll_verb) (Linux: "process pending
    /// verbs"). One verb per codec is outstanding at a time in
    /// single-command mode.
    pub fn submit_verb<B: Barrier>(&mut self, b: &B, verb: Verb) -> Result<Submit> {
        if verb == Verb::INVALID {
            return Err(Invalid::Verb.into());
        }
        match self.mode {
            CmdMode::Corb => match self.cmd.send(b, &self.regs, verb) {
                Ok(()) => Ok(Submit::Sent),
                Err(SendError::Full) => Ok(Submit::Busy),
                Err(SendError::Gone) => Err(Error::Gone),
            },
            CmdMode::Single => {
                let irs: Irs = self.regs.read(regs::IRS);
                if irs.is_all_ones() {
                    return Err(Error::Gone);
                }
                if irs.is_set(Irs::BUSY) {
                    return Ok(Submit::Busy);
                }
                self.cmd.note_sent(verb);
                immediate::start(&self.regs, verb);
                Ok(Submit::Sent)
            }
        }
    }

    /// Look once for the response to the last verb sent to codec `cad`,
    /// without waiting. In CORB mode: acknowledge `RIRBSTS` (as
    /// `azx_interrupt` does before `snd_hdac_bus_update_rirb`, so the
    /// controller keeps producing after `RINTCNT` responses), consume new
    /// RIRB entries (fencing for itself), and return the codec's response
    /// once nothing is outstanding for it. In single-command mode: read
    /// `IR` once `IRS.VALID` is set. `Err(Gone)` if a register reads all
    /// ones.
    pub fn poll_verb<B: Barrier>(&mut self, b: &B, cad: u8) -> Result<Option<u32>> {
        match self.mode {
            CmdMode::Corb => {
                self.poll_rirb(b).ok_or(Error::Gone)?;
                Ok(self.cmd.response(cad))
            }
            CmdMode::Single => {
                let irs: Irs = self.regs.read(regs::IRS);
                if irs.is_all_ones() {
                    return Err(Error::Gone);
                }
                if !irs.is_set(Irs::VALID) {
                    return Ok(None);
                }
                let v: u32 = self.regs.read(regs::IR);
                self.cmd.set_response(cad, v);
                Ok(Some(v))
            }
        }
    }

    /// Acknowledge `RIRBSTS` and consume new RIRB entries; `None` if the
    /// controller is gone.
    fn poll_rirb<B: Barrier>(&mut self, b: &B) -> Option<RirbUpdate> {
        let sts: Rirbsts = self.regs.read(regs::RIRBSTS);
        if sts.0 == u8::MAX {
            return None;
        }
        if sts.0 & regs::RIRB_INT_MASK != 0 {
            self.regs.write(regs::RIRBSTS, Rirbsts(regs::RIRB_INT_MASK));
        }
        self.cmd.update_rirb(b, &self.regs)
    }

    /// The decision `azx_rirb_get_response` takes when codec `cad` did not
    /// answer within [`Timeouts::response`]: the next rung of the ladder,
    /// with the controller's state already moved onto it.
    ///
    /// 1. not polling: switch to polling mode ([`Escalation::PollingMode`]:
    ///    the response may still come; wait again);
    /// 2. probing a codec slot, or `single_cmd=0`: [`Escalation::GiveUp`];
    /// 3. a bus reset allowed and not yet tried: [`Escalation::BusReset`];
    /// 4. else switch to single-command mode ([`Escalation::SingleCmd`]).
    ///
    /// For every step but `PollingMode` the codec's outstanding count is
    /// reset (`snd_hdac_bus_reset_response_counter`) so the lost response
    /// cannot block the next verb. Logs as Linux does. The I/O a step
    /// needs is [`recover`](Self::recover).
    pub fn escalate<H: Diag>(&mut self, hal: &H, cad: u8) -> Escalation {
        let last = self.cmd.last_cmd(cad);
        let step = next_escalation(
            self.polling,
            self.probing,
            self.response_reset || self.in_reset,
            self.cfg.verb_recovery,
        );
        match step {
            Escalation::PollingMode => {
                log!(
                    hal,
                    Warn,
                    "azx_get_response timeout, switching to polling mode: last cmd={:#010x}",
                    last
                );
                self.polling = true;
                return step;
            }
            Escalation::GiveUp => {}
            Escalation::BusReset => {
                log!(
                    hal,
                    Error,
                    "No response from codec, resetting bus: last cmd={:#010x}",
                    last
                );
                self.response_reset = true;
            }
            Escalation::SingleCmd => {
                log!(
                    hal,
                    Error,
                    "azx_get_response timeout, switching to single_cmd mode: last cmd={:#010x}",
                    last
                );
                self.mode = CmdMode::Single;
                self.response_reset = false;
            }
        }
        self.cmd.reset_response_counter(cad);
        step
    }

    /// Perform the I/O an [`Escalation`] needs: a bus reset for
    /// `BusReset` (`codec_exec_verb`), stopping the command DMA engines
    /// for `SingleCmd` (`snd_hdac_bus_stop_cmd_io`), nothing otherwise.
    pub async fn recover<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        step: Escalation,
    ) -> Result<()> {
        match step {
            Escalation::BusReset => self.bus_reset(hal).await,
            Escalation::SingleCmd => self.stop_cmd_io(hal).await,
            Escalation::PollingMode | Escalation::GiveUp => Ok(()),
        }
    }

    // ------------------------------------------------------------------
    // Verbs: the async convenience
    // ------------------------------------------------------------------

    /// Send `verb` and wait for its response (`snd_hdac_bus_exec_verb_unlocked`
    /// with `sync_write`, as `azx_bus_init` sets it) over
    /// [`submit_verb`](Self::submit_verb) and [`poll_verb`](Self::poll_verb):
    /// through the CORB (draining responses while it is full) or the
    /// immediate interface in single-command mode, under
    /// [`Timeouts::response`] (or [`Timeouts::immediate`]). On a timeout it
    /// takes [`escalate`](Self::escalate)'s step: with [`Recovery::Linux`]
    /// it climbs the whole ladder (polling mode, the one bus reset of
    /// `codec_exec_verb` when [`VerbRecovery::bus_reset`], single-command
    /// mode); with [`Recovery::Manual`] it returns after the first step.
    /// Either way a failure is [`Fault::NoResponse`] carrying the step, and
    /// the codec's outstanding count is reset.
    pub async fn exec_verb<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        verb: Verb,
    ) -> Result<u32> {
        let cad = verb.cad();
        loop {
            let r = match self.mode {
                CmdMode::Corb => self.corb_cmd(hal, verb).await,
                CmdMode::Single => self.single_cmd(hal, verb).await,
            };
            match r {
                Ok(v) => {
                    self.response_reset = false;
                    return Ok(v);
                }
                Err(Error::Device(Fault::NoResponse {
                    escalation: Escalation::BusReset,
                    ..
                })) if self.cfg.verb_recovery.mode == Recovery::Linux => {
                    // codec_exec_verb: "resetting BUS due to fatal communication error", then again
                    self.recover(hal, Escalation::BusReset).await?;
                }
                Err(e) => {
                    self.cmd.reset_response_counter(cad);
                    return Err(e);
                }
            }
        }
    }

    /// One verb through the CORB: submit (draining the RIRB while it is
    /// full), then the response.
    async fn corb_cmd<H: Sleep + Barrier + Diag>(&mut self, hal: &H, verb: Verb) -> Result<u32> {
        let cad = verb.cad();
        while self.submit_verb(hal, verb)? == Submit::Busy {
            // "process pending verbs"
            self.get_response(hal, cad).await?;
        }
        self.get_response(hal, cad).await
    }

    /// `azx_rirb_get_response`: the RIRB wait, then the ladder on a timeout.
    async fn get_response<H: Sleep + Barrier + Diag>(&mut self, hal: &H, cad: u8) -> Result<u32> {
        loop {
            match self.wait_response(hal, cad).await {
                Err(Error::Timeout { .. }) => {}
                r => return r,
            }
            let escalation = self.escalate(hal, cad);
            match (self.cfg.verb_recovery.mode, escalation) {
                (Recovery::Linux, Escalation::PollingMode) => continue,
                (Recovery::Linux, Escalation::SingleCmd) => self.recover(hal, escalation).await?,
                // The caller abandons this verb: forget it.
                (Recovery::Manual, Escalation::PollingMode) => self.cmd.reset_response_counter(cad),
                _ => {}
            }
            return Err(Fault::NoResponse {
                cad,
                last_cmd: self.cmd.last_cmd(cad),
                escalation,
            }
            .into());
        }
    }

    /// `snd_hdac_bus_get_response_rirb`: poll until codec `cad` has no
    /// verb outstanding, fast ([`Timeouts::response_fast`]) in polling
    /// mode, then at the slow interval for the rest of
    /// [`Timeouts::response`] ("too slow response"); only slow when not
    /// polling or on NVIDIA.
    async fn wait_response<H: Sleep + Barrier + Diag>(&mut self, hal: &H, cad: u8) -> Result<u32> {
        let t = self.cfg.timeouts;
        let mut slow = t.response;
        if self.polling && !self.cfg.needs_damn_long_delay() {
            let fast = wait::until(hal, Wait::ResponseFast { cad }, t.response_fast, || {
                self.poll_verb(hal, cad).transpose()
            })
            .await;
            if let Ok(r) = fast {
                return r;
            }
            slow = slow.with_limit(t.response.limit.saturating_sub(t.response_fast.limit));
        }
        wait::until(hal, Wait::Response { cad }, slow, || {
            self.poll_verb(hal, cad).transpose()
        })
        .await?
    }

    /// `azx_single_send_cmd` + `azx_single_wait_for_response`: the
    /// immediate command interface, [`Timeouts::immediate`] to become free
    /// and again to answer. A timeout is `NoResponse` with no fallback
    /// (Linux logs "send_cmd timeout" / "get_response timeout", `-EIO`).
    async fn single_cmd<H: Sleep + Barrier + Diag>(&mut self, hal: &H, verb: Verb) -> Result<u32> {
        let t = self.cfg.timeouts.immediate;
        let cad = verb.cad();
        let no_response = Fault::NoResponse {
            cad,
            last_cmd: verb.0,
            escalation: Escalation::GiveUp,
        };
        // "wait until the interface is free" (IRS.ICB clear)
        let free = wait::bit(
            hal,
            Wait::ImmediateBusy,
            &self.regs,
            regs::IRS,
            Irs::BUSY,
            false,
            t,
        )
        .await;
        match free.map_err(Error::from) {
            Err(Error::Timeout { .. }) => return Err(no_response.into()),
            r => r?,
        };
        if self.submit_verb(hal, verb)? == Submit::Busy {
            return Err(no_response.into());
        }
        // "wait until the response is ready" (IRS.IRV set), then read IR
        let r = wait::until(hal, Wait::ImmediateValid, t, || {
            self.poll_verb(hal, cad).transpose()
        })
        .await;
        match r.map_err(Error::from) {
            Ok(r) => r,
            Err(Error::Timeout { .. }) => {
                self.cmd.set_response(cad, u32::MAX);
                Err(no_response.into())
            }
            Err(e) => Err(e),
        }
    }

    /// Read parameter `param` of node `nid` on codec `cad`
    /// (`snd_hdac_read_parm`).
    pub async fn read_parm<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        cad: u8,
        nid: u8,
        param: u8,
    ) -> Result<u32> {
        self.exec_verb(hal, Verb::get_parameter(cad, nid, param)?)
            .await
    }
    /// Send `verb` with `payload` to `nid` and return the response
    /// (`snd_hdac_codec_read`).
    pub async fn codec_read<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        cad: u8,
        nid: u8,
        verb: u16,
        payload: u16,
    ) -> Result<u32> {
        self.exec_verb(hal, Verb::new(cad, nid, verb, payload)?)
            .await
    }
    /// Send `verb` with `payload` to `nid`, discarding the response
    /// (`snd_hdac_codec_write`; with `sync_write` Linux waits too).
    pub async fn codec_write<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        cad: u8,
        nid: u8,
        verb: u16,
        payload: u16,
    ) -> Result<()> {
        self.codec_read(hal, cad, nid, verb, payload)
            .await
            .map(|_| ())
    }

    // ------------------------------------------------------------------
    // Interrupts
    // ------------------------------------------------------------------

    /// A handle for the interrupt context: the register region and
    /// nothing else (`M: Clone`: a second mapping or a shared reference).
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            regs: self.regs.clone(),
        }
    }

    /// [`IrqHandle::take_irq`] through the controller's own register
    /// handle, for a caller that handles interrupts where it owns the
    /// controller.
    #[inline]
    pub fn take_irq(&self) -> Irq {
        take_irq_on(&self.regs)
    }

    /// Apply the controller's part of `irq`: consume the RIRB entries its
    /// `RIRBSTS` bit announced (`snd_hdac_bus_update_rirb`, fencing for
    /// itself; responses complete outstanding verbs, unsolicited ones go
    /// to [`take_unsol`](Self::take_unsol)). Stream bits are the streams'
    /// ([`Stream::on_irq`]).
    ///
    /// On a `CTX_WORKAROUND` controller the RIRB is not read here: Linux
    /// waits 80 µs after the interrupt first (`azx_interrupt`'s
    /// `udelay(80)`), which an interrupt handler here does not do for the
    /// embedder. The result is [`RirbWork::After`] with the settle time
    /// ([`Timeouts::ctx_rirb_settle`]); the caller runs
    /// [`read_rirb`](Self::read_rirb) once it has passed (a timer, a
    /// deferred work item, or a busy-wait if it must). Until then nothing
    /// is lost: a verb waiting in [`exec_verb`](Self::exec_verb) or
    /// [`poll_verb`](Self::poll_verb) reads the ring on its own poll.
    // linux: azx_interrupt()
    pub fn on_irq<B: Barrier>(&mut self, b: &B, irq: Irq) -> RirbWork {
        match irq {
            Irq::Ours { rirb: true, .. } => {
                if self.cfg.board.caps.contains(DriverCaps::CTX_WORKAROUND) {
                    RirbWork::After(self.cfg.timeouts.ctx_rirb_settle)
                } else {
                    self.read_rirb(b)
                }
            }
            _ => RirbWork::Idle,
        }
    }

    /// Consume what the RIRB holds now (`snd_hdac_bus_update_rirb`,
    /// fencing for itself): the deferred half of [`on_irq`](Self::on_irq)
    /// on `CTX_WORKAROUND` controllers, callable any time. `Read` with
    /// nothing consumed when the ring held nothing new; `Gone` when
    /// `RIRBWP` read all ones.
    #[inline]
    pub fn read_rirb<B: Barrier>(&mut self, b: &B) -> RirbWork {
        self.cmd
            .update_rirb(b, &self.regs)
            .map_or(RirbWork::Gone, RirbWork::Read)
    }

    /// Enable or disable stream `index`'s interrupt in `INTCTL`
    /// (`snd_hdac_stream_start` / `snd_hdac_stream_stop`: "enable SIE").
    pub fn set_stream_irq(&self, index: u8, enable: bool) {
        self.regs.modify(regs::INTCTL, |v| {
            let bit = 1u32 << index;
            Intctl(if enable { v.0 | bit } else { v.0 & !bit })
        });
    }

    // ------------------------------------------------------------------
    // Streams
    // ------------------------------------------------------------------

    /// The [`StreamInfo`] for descriptor `index`: tag by the layout,
    /// direction, this controller's position policy for that direction.
    pub fn stream_info(&self, index: u8) -> Result<StreamInfo> {
        if !self.layout.contains(index) {
            return Err(Invalid::StreamIndex(index).into());
        }
        let direction = self.layout.direction(index);
        Ok(StreamInfo {
            index,
            tag: self.layout.tag(index),
            direction,
            position: self.position.method[direction.index()],
            delay: self.position.delay[direction.index()],
            sdnctl_dword: self.cfg.access_sdnctl_in_dword(),
            traffic_priority: !self.cfg.snoop,
            dma_stop_delay: self.cfg.timeouts.dma_stop_delay,
        })
    }

    /// A [`Stream`] over descriptor `index` through a separate BAR handle
    /// (so the stream's owner need not borrow the controller), with `bdl`
    /// as its descriptor memory.
    pub fn stream<M2: Mmio, D2: DmaBuffer>(
        &self,
        bar: M2,
        index: u8,
        bdl: D2,
    ) -> Result<Stream<M2, D2>> {
        Stream::new(bar, self.stream_info(index)?, bdl)
    }

    /// The `n`th free-by-convention descriptor of `dir` (Linux
    /// `snd_hdac_stream_assign` hands out the first unused one of the
    /// direction; the caller tracks which it has given out).
    #[must_use]
    pub fn stream_index(&self, dir: Direction, n: u8) -> Option<u8> {
        self.layout.index_of(dir, n)
    }

    /// The BDL options for a stream at `format` with `period_bytes`:
    /// the chip's `bdl_pos_adj` scaled to the rate (`snd_hdac_stream_setup_bdle`),
    /// the 4 KiB boundary rule.
    #[must_use]
    pub fn bdl_options(
        &self,
        format: StreamFormat,
        period_bytes: u32,
        no_period_wakeup: bool,
    ) -> BdlOptions {
        let frame_bytes = format.frame_bytes().unwrap_or(4);
        BdlOptions {
            pos_adj_bytes: if no_period_wakeup {
                0
            } else {
                bdl_pos_adj_bytes(
                    self.cfg.bdl_pos_adj_frames(),
                    format.rate(),
                    frame_bytes,
                    period_bytes,
                )
            },
            align_4k: self.cfg.align_bdle_4k(),
            no_period_wakeup,
        }
    }

    /// `snd_hdac_stream_reset` for `s`, zeroing its position buffer entry.
    pub async fn reset_stream<H: Sleep + Barrier + Diag, M2: Mmio, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        s: &mut Stream<M2, D2>,
    ) -> Result<()> {
        let t = self.cfg.timeouts;
        s.reset(hal, self.posbuf.as_mut(), &t).await
    }

    /// `snd_hdac_stream_setup` for `s`, then enable the position buffer
    /// (`DPLBASE.ENABLE`) if this controller uses it and it is not yet on.
    pub async fn setup_stream<H: Sleep + Barrier + Diag, M2: Mmio, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        s: &mut Stream<M2, D2>,
    ) -> Result<()> {
        let t = self.cfg.timeouts;
        s.setup(hal, &t).await?;
        if let Some(pb) = &self.posbuf
            && self.position.uses_posbuf()
        {
            let cur: Dplbase = self.regs.read(regs::DPLBASE);
            if !cur.is_set(Dplbase::ENABLE) {
                self.regs.write(
                    regs::DPLBASE,
                    Dplbase::for_addr(pb.bus_addr().0 as u32, true),
                );
            }
        }
        Ok(())
    }

    /// `azx_pcm_prepare`'s controller work: reset the stream, lay out the
    /// BDL for `segments`/`geometry`/`format` with this chip's BDL options,
    /// and set the descriptor up. The codec side
    /// ([`crate::codec::init::setup_stream`]) follows.
    pub async fn prepare_stream<H: Sleep + Barrier + Diag, M2: Mmio, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        s: &mut Stream<M2, D2>,
        segments: &[hw::Segment],
        geometry: PeriodGeometry,
        format: StreamFormat,
        no_period_wakeup: bool,
    ) -> Result<u16> {
        self.reset_stream(hal, s).await?;
        let opts = self.bdl_options(format, geometry.period_bytes, no_period_wakeup);
        let frags = s.set_params(segments, geometry, format, opts)?;
        self.setup_stream(hal, s).await?;
        Ok(frags)
    }

    /// `azx_pcm_trigger(START)` for a group of streams: set their `SSYNC`
    /// bits, enable their `INTCTL` bits and `RUN` each (recording
    /// `WALLCLK`), wait for every FIFO to report ready
    /// (`snd_hdac_stream_sync`, whose timeout Linux ignores), clear the
    /// `SSYNC` bits. A single stream is a group of one. The payload is
    /// published with a [`Fence::DmaWrite`](hw::Fence) before `RUN`.
    pub async fn start_streams<H: Sleep + Barrier + Diag, M2: Mmio, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        streams: &mut [&mut Stream<M2, D2>],
    ) -> Result<()> {
        let ssync = self.cfg.ssync_reg();
        let sbits = streams.iter().fold(0u32, |m, s| m | s.int_mask());
        // "first, set SYNC bits of corresponding streams"
        self.regs.modify(ssync, |v| v | sbits);
        // The caller's payload is the device's once RUN is set.
        hal.fence(hw::Fence::DmaWrite);
        let wallclk = self.wallclk();
        for s in streams.iter_mut() {
            self.set_stream_irq(s.index(), true);
            s.mark_started();
            s.start_sd(wallclk);
        }
        // "check FIFO gets ready"
        let r = wait::until(hal, Wait::FifoReady, self.cfg.timeouts.stream_sync, || {
            streams
                .iter()
                .all(|s| s.status().is_set(SdSts::FIFORDY))
                .then_some(())
        })
        .await;
        // "reset SYNC bits"
        self.regs.modify(ssync, |v| v & !sbits);
        hw::ignore(hal, Wait::FifoReady, r);
        Ok(())
    }

    /// `azx_pcm_trigger(STOP)` for a group of streams: set `SSYNC`, clear
    /// `RUN` and the interrupt enables on each, disable their `INTCTL`
    /// bits, wait for every `RUN` bit to read clear (resetting any stream
    /// that does not stop in time, as `snd_hdac_stream_sync` does on its
    /// last iteration), clear `SSYNC`.
    pub async fn stop_streams<H: Sleep + Barrier + Diag, M2: Mmio, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        streams: &mut [&mut Stream<M2, D2>],
    ) -> Result<()> {
        let t = self.cfg.timeouts;
        let ssync = self.cfg.ssync_reg();
        let sbits = streams.iter().fold(0u32, |m, s| m | s.int_mask());
        self.regs.modify(ssync, |v| v | sbits);
        for s in streams.iter_mut() {
            s.stop_sd();
            self.set_stream_irq(s.index(), false);
        }
        let r = wait::until(hal, Wait::StreamsStopped, t.stream_sync, || {
            streams
                .iter()
                .all(|s| !s.ctl().is_set(SdCtl::RUN))
                .then_some(())
        })
        .await;
        if r.is_err() {
            // "Perform stream reset if DMA RUN bit not cleared within given timeout"
            for s in streams.iter_mut() {
                if s.ctl().is_set(SdCtl::RUN) {
                    s.reset(hal, self.posbuf.as_mut(), &t).await?;
                }
            }
        }
        self.regs.modify(ssync, |v| v & !sbits);
        Ok(())
    }

    /// Does this chip use the BDL position adjustment (which makes
    /// `azx_position_ok` return `Retry` rather than `TooEarly`)?
    #[must_use]
    pub const fn bdl_pos_adj_active(&self) -> bool {
        self.cfg.bdl_pos_adj_frames() != 0
    }

    /// Give the ring page and position buffer back.
    pub fn into_buffers(self) -> (D, Option<D>) {
        (self.cmd.into_buffer(), self.posbuf)
    }
}

/// A wait whose timeout Linux logs and ignores: `Gone` still fails, a
/// timeout becomes [`Event::Ignored`](hw::Event).
pub(crate) fn gone_or_ignore<H: Diag, T>(
    hal: &H,
    what: Wait,
    r: core::result::Result<T, wait::Waited<Wait>>,
) -> Result<()> {
    match r {
        Err(wait::Waited::Gone { .. }) => Err(Error::Gone),
        r => {
            hw::ignore(hal, what, r);
            Ok(())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::PciId;

    fn key(vendor: u16, device: u16) -> PciKey {
        PciKey::new(PciId::new(vendor, device))
    }

    #[test]
    fn config_defaults() {
        let cfg = Config::for_pci(key(0x8086, 0x2668)).unwrap();
        assert_eq!(cfg.board.driver, DriverType::Ich);
        assert_eq!(cfg.position_fix(), PositionFix::Auto);
        assert_eq!(cfg.bdl_pos_adj_frames(), 1);
        assert!(!cfg.polling_mode);
        assert!(cfg.snoop);
        assert!(!cfg.align_buffer_size());
        assert_eq!(cfg.ssync_reg(), regs::OLD_SSYNC);
        assert!(!cfg.corbrp_self_clear());
        assert!(!cfg.use_pio_for_commands());
        assert_eq!(cfg.codec_probe_mask(), None);
        assert_eq!(cfg.timeouts, Timeouts::LINUX);
        assert_eq!(cfg.verb_recovery, VerbRecovery::LINUX);
        let skl = Config::for_pci(key(0x8086, 0xa170)).unwrap();
        assert_eq!(skl.ssync_reg(), regs::SSYNC);
        assert_eq!(skl.position_fix(), PositionFix::Skl);
        assert_eq!(skl.bdl_pos_adj_frames(), 32);
        let lnl = Config::for_pci(key(0x8086, 0xa828)).unwrap();
        assert!(lnl.use_pio_for_commands());
        let nv = Config::for_pci(key(0x10de, 0x0be3)).unwrap();
        assert!(nv.needs_damn_long_delay());
        assert!(nv.corbrp_self_clear());
        let loong = Config::for_pci(key(0x0014, 0x7a07)).unwrap();
        assert!(loong.polling_mode && loong.not_use_interrupts() && loong.access_sdnctl_in_dword());
        let hygon = Config::for_pci(key(0x1d94, 0x14a9)).unwrap();
        assert!(hygon.access_sdnctl_in_dword());
        let cthda = Config::for_pci(key(0x1102, 0x0010)).unwrap();
        assert!(!cthda.snoop && cthda.align_bdle_4k());
        assert!(Config::for_pci(key(0x1b36, 0x0010)).is_none());
        let with_sub =
            Config::for_pci(key(0x8086, 0x2668).with_subsystem(PciId::new(0x1043, 0x1262)))
                .unwrap();
        assert_eq!(with_sub.codec_probe_mask(), Some(0x103));
        // driver_denylist: the AMD function exposed without codecs.
        let denied = key(0x1022, 0x1487).with_subsystem(PciId::new(0x1462, 0xcb60));
        assert!(Config::for_pci(denied).is_none());
    }

    #[test]
    fn timeouts_are_linux() {
        let t = Timeouts::LINUX;
        assert_eq!(t.response, Bound::new(Duration::from_secs(1), ms(2)));
        assert_eq!(t.response_fast, Bound::new(ms(30), us(10)));
        assert_eq!(t.link_reset.limit, ms(100));
        assert_eq!(t.corb_rp_reset.limit, ms(1));
        assert_eq!(t.immediate.limit, us(50));
        assert_eq!(t.stream_reset.limit, us(300));
        assert_eq!(t.power_state.limit, ms(500));
        assert_eq!(Retries::LINUX.power_state, 10);
    }

    proptest::proptest! {
        /// The ladder Kani proves (`proofs::escalation_ladder_terminates`),
        /// against a direct model of `azx_rirb_get_response`'s branches.
        #[test]
        fn ladder_matches_linux(
            polling: bool, probing: bool, response_reset: bool, in_reset: bool,
            bus_reset: bool, sc in 0u8..3,
        ) {
            let single_cmd = [SingleCmd::Fallback, SingleCmd::Always, SingleCmd::Never][usize::from(sc)];
            let r = VerbRecovery { mode: Recovery::Linux, bus_reset, single_cmd };
            let linux = if !polling {
                Escalation::PollingMode
            } else if probing || single_cmd == SingleCmd::Never {
                Escalation::GiveUp
            } else if bus_reset && !response_reset && !in_reset {
                Escalation::BusReset
            } else {
                Escalation::SingleCmd
            };
            proptest::prop_assert_eq!(
                next_escalation(polling, probing, response_reset || in_reset, r),
                linux
            );
        }
    }

    #[test]
    fn irq_stream_bits() {
        let irq = Irq::Ours {
            streams: 0b1_0010,
            rirb: false,
            rirb_overrun: false,
            statests: 0,
        };
        assert!(irq.stream(1) && irq.stream(4) && !irq.stream(0));
        assert!(!Irq::NotOurs.stream(0) && !Irq::Gone.stream(4));
    }
}
