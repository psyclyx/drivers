//! The data path: one request at a time, as the SD bus allows.
//!
//! [`Controller::issue`] is `sdhci_send_command` (plus `sdhci_prepare_data`,
//! `sdhci_set_transfer_mode`, `sdhci_set_timeout`): it programs the
//! registers and writes `COMMAND`, synchronously, never waiting.
//! `sdhci_irq` is split in two. [`IrqHandle::take_irq`] is its register
//! half, for interrupt context: it reads `INT_STATUS` and acknowledges it,
//! with or without a request in flight, and returns a plain [`Irq`].
//! [`Controller::on_irq`] is the rest (`sdhci_cmd_irq`, `sdhci_data_irq`,
//! the card-detect re-arm): it drives the request through its phases
//! (CMD23, the command, the data, the busy end, CMD12) and reports a
//! [`Completion`] when the request is finished or failed.
//! [`Controller::poll`] is both, for a polling caller. All are
//! `#[inline]`-sized, format nothing and take no `Duration`.
//!
//! [`Controller::request`] is the control-path wrapper: it waits for the
//! inhibit bits (`sdhci_send_command_retry`), issues, polls under the
//! software timeout (`sdhci_timeout_timer`), and on failure performs
//! Linux's recovery: `CLOCK_BEFORE_RESET`, `sdhci_reset_for(REQUEST_ERROR)`,
//! the CMD12 after a failed multi-block transfer, `RESET_AFTER_REQUEST`.
//!
//! PIO payload (`sdhci_read_block_pio` / `sdhci_write_block_pio`) is the
//! caller's: [`read_block_pio`] and [`write_block_pio`] are the buffer-port
//! codecs, driven from the caller's own `DATA_AVAIL`/`SPACE_AVAIL`
//! handling; the request state machine here moves data by DMA only.

use hw::Hal;
use hw::{Barrier, Clock, Diag, DmaBuffer, Fence, Instant, Mmio, Segment, Sleep};

use crate::clock;
use crate::ctrl::{Controller, ResetReason, State};
use crate::error::{CmdError, DataError, Error, Fault, Invalid, Result, Unsupported, Wait};
use crate::platform::{Host, Platform};
use crate::quirks::{Quirks, Quirks2};
use crate::regs::{
    self, AutoCmdStatus, BlockSize, HostControl, HostControl2, IntStatus, PresentState,
    TransferMode,
};
use crate::wire::Direction;
use crate::wire::adma;
use crate::wire::cmd::{Command, RespType, Response, opcode};

/// The data half of a request (`struct mmc_data` without the kernel's
/// scatterlist machinery).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Data<'a> {
    /// Block size in bytes (`blksz`).
    pub blksz: u16,
    /// Block count (`blocks`).
    pub blocks: u16,
    /// Direction.
    pub dir: Direction,
    /// The payload as bus-address segments; their lengths add up to
    /// `blksz * blocks`. One segment for SDMA, up to `MAX_SEGS` for ADMA.
    pub segments: &'a [Segment],
    /// `timeout_ns`: the card's data timeout (`mmc_set_data_timeout`).
    pub timeout_ns: u32,
    /// `timeout_clks`: plus this many clock cycles.
    pub timeout_clks: u32,
}

impl Data<'_> {
    /// Total bytes.
    #[inline]
    #[must_use]
    pub const fn len(&self) -> u32 {
        self.blksz as u32 * self.blocks as u32
    }
    /// No blocks.
    #[inline]
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.blocks == 0 || self.blksz == 0
    }
}

/// A request (`struct mmc_request`): a command, optional data, an optional
/// CMD23 before it, and whether an open-ended transfer needs CMD12 after.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Request<'a> {
    /// The command (`mrq->cmd`).
    pub cmd: Command,
    /// The data (`mrq->data`).
    pub data: Option<Data<'a>>,
    /// `mrq->sbc`: the CMD23 argument (block count, with the eMMC
    /// reliable-write/tag bits where used). Sent by the controller as Auto
    /// CMD23 when it can, otherwise as a separate command first.
    pub sbc: Option<u32>,
    /// `mrq->stop`: the transfer is open ended and needs CMD12; the
    /// controller sends Auto CMD12 when it can (`SDHCI_AUTO_CMD12`),
    /// otherwise the state machine sends CMD12 itself.
    pub stop: bool,
}

impl<'a> Request<'a> {
    /// A command with no data.
    #[inline]
    #[must_use]
    pub const fn simple(cmd: Command) -> Self {
        Self {
            cmd,
            data: None,
            sbc: None,
            stop: false,
        }
    }
    /// A command with data.
    #[inline]
    #[must_use]
    pub const fn with_data(cmd: Command, data: Data<'a>) -> Self {
        Self {
            cmd,
            data: Some(data),
            sbc: None,
            stop: false,
        }
    }
}

/// What a finished request reports (`cmd->resp`, `cmd->error`,
/// `data->error`, `data->bytes_xfered`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Completion {
    /// The command's response.
    pub resp: Response,
    /// The manual CMD23's response, if one was sent.
    pub sbc_resp: Option<Response>,
    /// The CMD12's response, if the state machine sent one.
    pub stop_resp: Option<Response>,
    /// `cmd->error`.
    pub cmd_error: Option<CmdError>,
    /// `data->error`.
    pub data_error: Option<DataError>,
    /// `sbc->error`.
    pub sbc_error: Option<CmdError>,
    /// `data->bytes_xfered`: all of it on success, 0 on error ("we have to
    /// assume that nothing made it to the card").
    pub bytes_xfered: u32,
    /// `sdhci_needs_reset`: the CMD/DAT circuits must be reset before the
    /// next request ([`Controller::request`] does it).
    pub needs_reset: bool,
    /// A stop command is still owed (`data->stop` after an error);
    /// [`Controller::request`] sends it after the reset.
    pub stop_pending: bool,
    /// The card left during the request (`sdhci_card_event`).
    pub removed: bool,
    /// `SDHCI_INT_RETUNE` or an EILSEQ-class completion requested tuning.
    pub retune_needed: bool,
}

impl Completion {
    /// Did everything succeed?
    #[inline]
    #[must_use]
    pub const fn is_ok(&self) -> bool {
        self.cmd_error.is_none()
            && self.data_error.is_none()
            && self.sbc_error.is_none()
            && !self.removed
    }
    /// The first error, as the crate's error.
    #[must_use]
    pub const fn error(&self) -> Option<Error> {
        if self.removed {
            Some(Error::Device(Fault::NoCard))
        } else if let Some(e) = self.sbc_error {
            Some(Error::Device(Fault::Command(e)))
        } else if let Some(e) = self.cmd_error {
            Some(Error::Device(Fault::Command(e)))
        } else if let Some(e) = self.data_error {
            Some(Error::Device(Fault::Data(e)))
        } else {
            None
        }
    }
}

/// What [`Controller::on_irq`] / [`Controller::poll`] found.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Poll {
    /// No request is in flight (the interrupt, if any, was still
    /// acknowledged and its card-detect state applied).
    Idle,
    /// The request is still in progress.
    Pending,
    /// The request finished (well or badly).
    Done(Completion),
}

/// What one interrupt reported: the `INT_STATUS` bits
/// [`IrqHandle::take_irq`] read and acknowledged, and the two status
/// registers that only mean something next to them. Plain data: the
/// controller applies it with [`Controller::on_irq`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Irq {
    /// Every `INT_STATUS` bit seen, over all rounds.
    pub status: u32,
    /// `AUTO_CMD_STATUS`, read when `AUTO_CMD_ERR` was set.
    pub auto_cmd: u16,
    /// `ADMA_ERROR`, read when `ADMA_ERROR` was set.
    pub adma_error: u8,
    /// `INT_STATUS` read all ones: the controller is gone (`sdhci_irq`:
    /// `intmask == 0xffffffff`).
    pub gone: bool,
}

impl Irq {
    /// The bits `sdhci_irq` handles but does not acknowledge: the error
    /// summary (read-only), `RETUNE` and the SDIO card interrupt.
    pub const NOT_ACKED: u32 = (1 << 15) | (1 << 12) | (1 << 8);
    /// The bits `sdhci_irq` knows; anything else is "Unexpected interrupt".
    pub const KNOWN: u32 = IntStatus::CARD_DETECT
        | IntStatus::CMD_MASK
        | IntStatus::DATA_MASK
        | Self::NOT_ACKED
        | (1 << 23);

    /// Nothing was pending (Linux's `IRQ_NONE`).
    #[inline]
    #[must_use]
    pub const fn is_none(&self) -> bool {
        self.status == 0 && !self.gone
    }
    /// A card was inserted or removed (`SDHCI_INT_CARD_INSERT` /
    /// `CARD_REMOVE`): the caller re-detects (`mmc_detect_change`).
    #[inline]
    #[must_use]
    pub const fn card_changed(&self) -> bool {
        self.status & IntStatus::CARD_DETECT != 0
    }
    /// `SDHCI_INT_RETUNE`: the controller asks for re-tuning.
    #[inline]
    #[must_use]
    pub const fn retune(&self) -> bool {
        self.status & (1 << 12) != 0
    }
    /// `SDHCI_INT_BUS_POWER`: "Card is consuming too much power!".
    #[inline]
    #[must_use]
    pub const fn over_current(&self) -> bool {
        self.status & (1 << 23) != 0
    }
    /// Bits `sdhci_irq` reports as "Unexpected interrupt" (acknowledged).
    #[inline]
    #[must_use]
    pub const fn unexpected(&self) -> u32 {
        self.status & !Self::KNOWN
    }
}

/// The slot's interrupt context: a register handle and nothing else, so
/// it can run while a control operation holds the [`Controller`].
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    regs: M,
    rounds: u8,
}

impl<M: Mmio> IrqHandle<M> {
    /// A handle over `regs` (the slot's register block, or a reference
    /// to it) reading at most `rounds` rounds per interrupt
    /// (`Retries::irq_rounds`). [`Controller::irq_handle`] makes one from
    /// the controller's.
    #[inline]
    pub const fn new(regs: M, rounds: u8) -> Self {
        Self { regs, rounds }
    }

    /// `sdhci_irq`'s register half: read `INT_STATUS` and acknowledge
    /// everything it acknowledges, round after round until it reads zero
    /// (at most `rounds`), with or without a request in flight, so a
    /// card-detect or stray interrupt never stays asserted. No logging,
    /// no waiting, no driver state.
    #[inline]
    #[must_use]
    pub fn take_irq(&self) -> Irq {
        take_irq(&self.regs, self.rounds)
    }
}

/// Read and acknowledge `INT_STATUS` up to `rounds` times.
#[inline]
pub(crate) fn take_irq<M: Mmio>(regs: &M, rounds: u8) -> Irq {
    let mut irq = Irq::default();
    for _ in 0..rounds {
        let st: IntStatus = regs.read(regs::INT_STATUS);
        if st.is_all_ones() {
            irq.gone = true;
            break;
        }
        let m = st.0;
        if m == 0 {
            break;
        }
        if m & (1 << 24) != 0 {
            irq.auto_cmd = regs.read(regs::AUTO_CMD_STATUS).0;
        }
        if m & (1 << 25) != 0 {
            irq.adma_error = regs.read(regs::ADMA_ERROR).0;
        }
        regs.write(regs::INT_STATUS, IntStatus(m & !Irq::NOT_ACKED));
        irq.status |= m;
    }
    irq
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    /// The manual CMD23 is on the bus.
    Sbc,
    /// The command (and its data) is on the bus.
    Cmd,
    /// The CMD12 after an open-ended transfer is on the bus.
    Stop,
}

#[derive(Debug, Clone, Copy)]
struct DataState {
    blksz: u16,
    blocks: u16,
    dir: Direction,
    total: u32,
    bytes_xfered: u32,
    /// SDMA: the buffer's start address (`sdhci_sdma_address`).
    sdma_start: u64,
    adma: bool,
}

/// The request in flight (`host->cmd`, `host->data_cmd`, `host->data`,
/// `host->deferred_cmd` and the per-request flags of `struct sdhci_host`).
#[derive(Debug, Clone, Copy)]
pub struct InFlight {
    phase: Phase,
    /// The command currently on the bus.
    cur: Command,
    /// `mrq->cmd`.
    main: Command,
    data: Option<DataState>,
    sbc_arg: Option<u32>,
    stop: bool,
    auto_cmd12: bool,
    auto_cmd23: bool,
    /// `host->cmd != NULL`: the current command awaits its response.
    cmd_pending: bool,
    /// `host->data_cmd`: the current command uses the data lines and the
    /// request is not finished until `DATA_END` (busy end).
    busy_pending: bool,
    /// `host->data != NULL`: the transfer is in progress.
    data_pending: bool,
    /// `host->data_early`.
    data_early: bool,
    deadline: Option<Instant>,
    /// A response word read all ones: before reporting success, check the
    /// controller is still there (a vanished one reads all ones everywhere).
    resp_ones: bool,
    done: Completion,
}

impl InFlight {
    /// Is the request over: errored, or every phase complete?
    fn finished(&self) -> bool {
        if self.done.removed
            || self.done.cmd_error.is_some()
            || self.done.data_error.is_some()
            || self.done.sbc_error.is_some()
        {
            return true;
        }
        !(self.cmd_pending
            || self.busy_pending
            || self.data_pending
            || self.phase == Phase::Sbc
            || (self.phase == Phase::Cmd && self.stop_needed()))
    }

    /// Does the request still owe a CMD12 (`data->stop` without Auto CMD12
    /// and without CMD23)?
    fn stop_needed(&self) -> bool {
        self.stop && self.sbc_arg.is_none() && !self.auto_cmd12
    }

    /// Mark the request failed: nothing was transferred, a reset is due,
    /// and a stop is owed if the transfer had one.
    fn fail(&mut self) {
        if let Some(d) = &mut self.data {
            d.bytes_xfered = 0;
        }
        self.done.bytes_xfered = 0;
        self.done.needs_reset = true;
        if self.done.data_error.is_some() && self.stop && self.phase != Phase::Stop {
            self.done.stop_pending = true;
        }
        self.cmd_pending = false;
        self.busy_pending = false;
        self.data_pending = false;
    }
}

impl<M: Mmio, D: DmaBuffer, P: Host> Controller<M, D, P> {
    // Linux sdhci_card_event. Mark the pending request before a later
    // insertion can overwrite the sampled CD level. Consume its completion
    // on the ordinary poll/IRQ path without chaining another command.
    #[inline]
    pub(crate) fn removed(&mut self) {
        self.ejected |= self.pwr != 0 || self.in_flight();
        if let Some(f) = &mut self.inflight {
            f.done.removed = true;
            f.fail();
        }
    }

    /// Is a request in flight?
    #[inline]
    #[must_use]
    pub const fn in_flight(&self) -> bool {
        self.inflight.is_some()
    }

    /// `sdhci_send_command` for a whole request, synchronously: validate,
    /// program timeout, DMA and block registers, argument, transfer mode,
    /// and write `COMMAND`. Returns at once; `Err(Command(Inhibited))` if
    /// the inhibit bits are set right now ([`request`](Self::request) waits
    /// for them), `Err(Invalid(Busy))` if a request is already in flight,
    /// `Err(NoCard)` without a card. A powered ejection followed by
    /// reinsertion yields `Err(CardChanged)` until power-off or full reset.
    #[inline]
    pub fn issue<H: Clock + Barrier + ?Sized>(&mut self, hal: &H, req: &Request<'_>) -> Result<()> {
        if self.inflight.is_some() {
            return Err(Invalid::Busy.into());
        }
        if self.is_dead() {
            return Err(Error::Gone);
        }
        self.require_active()?;
        if !self.card_present() {
            return Err(Error::Device(Fault::NoCard));
        }
        let data = req.data.map(|d| self.validate_data(&d)).transpose()?;
        if let Some(d) = &req.data {
            // The ADMA table goes to memory before any register write, then
            // one fence orders it and the caller's payload before every
            // store that follows, a manual CMD23 included (Linux: the
            // barrier in each writel()).
            self.write_dma_table(d)?;
            hal.fence(Fence::DmaWrite);
        }
        let manual_sbc = req.sbc.is_some() && !self.info.auto_cmd23;
        let auto_cmd12 = req.sbc.is_none() && self.info.auto_cmd12;
        let auto_cmd23 = req.sbc.is_some() && self.info.auto_cmd23;
        let mut inflight = InFlight {
            phase: if manual_sbc { Phase::Sbc } else { Phase::Cmd },
            cur: req.cmd,
            main: req.cmd,
            data,
            sbc_arg: req.sbc,
            stop: req.stop,
            auto_cmd12,
            auto_cmd23,
            cmd_pending: false,
            busy_pending: false,
            data_pending: false,
            data_early: false,
            deadline: None,
            resp_ones: false,
            done: Completion::default(),
        };
        if manual_sbc {
            let sbc = Command::new(opcode::SET_BLOCK_COUNT, req.sbc.unwrap_or(0), RespType::R1);
            self.send_command(hal, &mut inflight, sbc, None)?;
        } else {
            self.send_command(hal, &mut inflight, req.cmd, req.data.as_ref())?;
        }
        self.inflight = Some(inflight);
        Ok(())
    }

    /// `sdhci_initialize_data`'s sanity checks and `sdhci_prepare_dma`'s
    /// segment rules, as rejections instead of `BUG_ON`s and PIO fallback.
    pub(crate) fn check_data(&self, d: &Data<'_>) -> Result<()> {
        self.validate_data(d).map(|_| ())
    }

    fn validate_data(&self, d: &Data<'_>) -> Result<DataState> {
        if d.is_empty()
            || d.blksz > self.info.max_blk_size
            || d.blocks > self.info.max_blk_count
            || d.len() > regs::MAX_REQ_SIZE
        {
            return Err(Invalid::BlockGeometry {
                blksz: d.blksz,
                blocks: d.blocks,
            }
            .into());
        }
        let have: u64 = d.segments.iter().map(|s| u64::from(s.len)).sum();
        if have != u64::from(d.len()) {
            return Err(Invalid::SegmentsMismatch {
                need: u64::from(d.len()),
                have,
            }
            .into());
        }
        if !self.info.use_dma() {
            return Err(Unsupported::NoDma.into());
        }
        let q = self.quirks();
        if self.info.use_adma {
            adma::table_len(d.segments, self.adma_rules())?;
        } else {
            if d.segments.len() != 1 {
                return Err(Invalid::TooManySegments {
                    count: d.segments.len(),
                    max: 1,
                }
                .into());
            }
            let s = d.segments[0];
            if q.contains(Quirks::DMA_ADDR_32BIT) && !s.addr.is_aligned(4) {
                return Err(Invalid::SegmentMisaligned.into());
            }
            if q.contains(Quirks::DMA_SIZE_32BIT) && !s.len.is_multiple_of(4) {
                return Err(Invalid::SegmentLength.into());
            }
            adma::check_range(s.addr, u64::from(s.len), self.info.dma64)?;
        }
        Ok(DataState {
            blksz: d.blksz,
            blocks: d.blocks,
            dir: d.dir,
            total: d.len(),
            bytes_xfered: 0,
            sdma_start: d.segments[0].addr.0,
            adma: self.info.use_adma,
        })
    }

    /// `sdhci_send_command(host, cmd)` with the data of the main command.
    #[inline]
    fn send_command<H: Clock + Barrier + ?Sized>(
        &mut self,
        hal: &H,
        f: &mut InFlight,
        mut cmd: Command,
        data: Option<&Data<'_>>,
    ) -> Result<()> {
        if self.quirks2().contains(Quirks2::STOP_WITH_TC) && cmd.opcode == opcode::STOP_TRANSMISSION
        {
            cmd.resp = RespType::R1b;
        }
        let has_data = data.is_some();
        let mut mask = PresentState(0).with(PresentState::CMD_INHIBIT, 1).0;
        if cmd.uses_data_line(has_data) {
            mask |= PresentState(0).with(PresentState::DATA_INHIBIT, 1).0;
        }
        // We shouldn't wait for data inhibit for stop commands.
        if f.phase == Phase::Stop {
            mask &= !PresentState(0).with(PresentState::DATA_INHIBIT, 1).0;
        }
        let ps: PresentState = self.regs.read(regs::PRESENT_STATE);
        if ps.is_all_ones() {
            self.state = State::Gone;
            return Err(Error::Gone);
        }
        if ps.0 & mask != 0 {
            return Err(CmdError::Inhibited.into());
        }

        f.cur = cmd;
        f.cmd_pending = true;
        let mut sw_timeout = core::time::Duration::ZERO;
        if cmd.uses_data_line(has_data) {
            f.busy_pending = true;
            sw_timeout = self.set_timeout(&cmd, data);
        }
        if let Some(d) = data {
            let addr = self.dma_addr(d.segments[0].addr.0);
            self.prepare_data(f, d, addr);
        }
        self.regs.write(regs::ARGUMENT, cmd.arg);
        self.set_transfer_mode(f, &cmd, data);

        let deadline = clock::request_deadline(sw_timeout, cmd.busy_timeout_ms, has_data);
        let deadline = if sw_timeout.is_zero() && (has_data || cmd.busy_timeout_ms <= 9000) {
            self.cfg.timeouts.request.limit
        } else {
            deadline
        };
        f.deadline = Some(hal.now() + deadline);
        self.platform.before_command(
            &self.regs,
            cmd.opcode,
            data.is_some_and(|d| d.dir == Direction::Read),
        );
        self.regs.write(regs::COMMAND, cmd.sdhci_reg(has_data));
        Ok(())
    }

    /// `__sdhci_set_timeout`: program `TIMEOUT_CONTROL` from the request's
    /// target timeout; with `DISABLE_HW_TIMEOUT` and a too-large target,
    /// switch off the data timeout interrupt and return the software
    /// deadline (`sdhci_calc_sw_timeout`).
    fn set_timeout(&mut self, cmd: &Command, data: Option<&Data<'_>>) -> core::time::Duration {
        let target = match data {
            None if cmd.busy_timeout_ms == 0 => None,
            None => Some(clock::target_timeout_us(
                cmd.busy_timeout_ms,
                None,
                self.clock,
            )),
            Some(d) => Some(clock::target_timeout_us(
                0,
                Some((d.timeout_ns, d.timeout_clks)),
                self.clock,
            )),
        };
        let (count, too_big) = clock::calc_timeout(
            self.info.timeout_clk_khz,
            self.cfg.max_timeout_count,
            target,
            self.quirks().contains(Quirks::BROKEN_TIMEOUT_VAL),
        );
        let mut sw = core::time::Duration::ZERO;
        if too_big && self.quirks2().contains(Quirks2::DISABLE_HW_TIMEOUT) {
            let freq = if self.actual_clock != 0 {
                self.actual_clock
            } else {
                self.clock
            };
            sw = clock::sw_timeout(
                target.unwrap_or(0),
                data.map(|d| (d.blksz, d.blocks)),
                self.ios.bus_width.lines(),
                freq,
            );
            self.set_data_timeout_irq(false);
        } else if self.ier & (1 << 20) == 0 {
            self.set_data_timeout_irq(true);
        }
        self.regs.write(regs::TIMEOUT_CONTROL, count);
        if data.is_some() {
            sw = sw.max(self.platform.data_timeout(self.clock, count));
        }
        sw
    }

    /// `sdhci_set_data_timeout_irq`.
    fn set_data_timeout_irq(&mut self, enable: bool) {
        if enable {
            self.ier |= 1 << 20;
        } else {
            self.ier &= !(1 << 20);
        }
        self.write_ier();
    }

    /// `sdhci_config_dma`: select the DMA engine in `HOST_CONTROL` (and
    /// 64-bit addressing in `HOST_CONTROL2` in v4 mode).
    pub(crate) fn config_dma(&self) {
        if self.info.version < regs::SPEC_200 {
            return;
        }
        let mut ctrl: HostControl = self.regs.read(regs::HOST_CONTROL);
        ctrl = ctrl.with(HostControl::DMA_SEL, HostControl::DMA_SDMA);
        if self.info.use_adma {
            ctrl = ctrl.with(HostControl::DMA_SEL, HostControl::DMA_ADMA32);
        }
        if self.info.dma64 {
            if self.cfg.v4_mode {
                let c2: HostControl2 = self.regs.read(regs::HOST_CONTROL2);
                self.regs
                    .write(regs::HOST_CONTROL2, c2.with(HostControl2::ADDR_64BIT, 1));
            } else if self.info.use_adma {
                ctrl = ctrl.with(HostControl::DMA_SEL, HostControl::DMA_ADMA64);
            }
        }
        self.regs.write(regs::HOST_CONTROL, ctrl);
    }

    /// `sdhci_set_adma_addr` / `sdhci_set_sdma_addr`.
    fn set_dma_addr(&self, addr: u64, adma: bool) {
        if adma || self.cfg.v4_mode {
            self.regs.write(regs::ADMA_ADDRESS, addr as u32);
            if self.info.dma64 {
                self.regs.write(regs::ADMA_ADDRESS_HI, (addr >> 32) as u32);
            }
        } else {
            self.regs.write(regs::DMA_ADDRESS, addr as u32);
        }
    }

    /// `sdhci_prepare_dma`'s memory half: write the ADMA2 descriptor table
    /// for `d` (no register access). [`issue`](Self::issue) calls it once
    /// per request, before any register write, so the main command finds
    /// its table whether it goes first or after a manual CMD23.
    fn write_dma_table(&mut self, d: &Data<'_>) -> Result<()> {
        if self.info.use_adma {
            let layout = self.info.adma_layout;
            let rules = self.adma_rules();
            let table = self.adma.as_mut().ok_or(Unsupported::NoDma)?;
            adma::build_table(table, layout, d.segments, rules)?;
        }
        Ok(())
    }

    /// What `ADMA_ADDRESS` (the table) or `DMA_ADDRESS` (the first
    /// segment, `sdma_start`) gets.
    fn dma_addr(&self, sdma_start: u64) -> u64 {
        match &self.adma {
            Some(t) if self.info.use_adma => t.bus_addr().0,
            _ => sdma_start,
        }
    }

    /// `sdhci_prepare_data` + `sdhci_prepare_dma` + `sdhci_set_block_info`,
    /// the register half: [`write_dma_table`](Self::write_dma_table) ran
    /// first and returned `addr`.
    fn prepare_data(&mut self, f: &mut InFlight, d: &Data<'_>, addr: u64) {
        f.data_pending = true;
        f.data_early = false;
        self.config_dma();
        self.set_dma_addr(addr, self.info.use_adma);
        // sdhci_set_transfer_irqs
        self.ier = (self.ier & !IntStatus::PIO_IRQS) | IntStatus::DMA_IRQS;
        if f.auto_cmd12 || f.auto_cmd23 {
            self.ier |= 1 << 24;
        } else {
            self.ier &= !(1 << 24);
        }
        self.write_ier();
        // sdhci_set_block_info
        self.regs.write(
            regs::BLOCK_SIZE,
            BlockSize::make(self.cfg.sdma_boundary, d.blksz),
        );
        if self.info.version >= regs::SPEC_410
            && self.cfg.v4_mode
            && self.quirks2().contains(Quirks2::USE_32BIT_BLK_CNT)
        {
            if self.regs.read(regs::BLOCK_COUNT) != 0 {
                self.regs.write(regs::BLOCK_COUNT, 0u16);
            }
            self.regs.write(regs::BLK_CNT_32, u32::from(d.blocks));
        } else {
            self.regs.write(regs::BLOCK_COUNT, d.blocks);
        }
    }

    /// `sdhci_set_transfer_mode` + `sdhci_auto_cmd_select`.
    fn set_transfer_mode(&self, f: &InFlight, cmd: &Command, data: Option<&Data<'_>>) {
        let Some(d) = data else {
            if self
                .quirks2()
                .contains(Quirks2::CLEAR_TRANSFERMODE_REG_BEFORE_CMD)
            {
                // must not clear SDHCI_TRANSFER_MODE when tuning
                if !opcode::is_tuning(cmd.opcode) {
                    self.regs.write(regs::TRANSFER_MODE, TransferMode(0));
                }
            } else {
                // clear Auto CMD settings for no data CMDs
                let m: TransferMode = self.regs.read(regs::TRANSFER_MODE);
                self.regs
                    .write(regs::TRANSFER_MODE, m.without(TransferMode::AUTO_CMD));
            }
            return;
        };
        let mut mode = TransferMode(0);
        if !self.quirks2().contains(Quirks2::SUPPORT_SINGLE) {
            mode = mode.with(TransferMode::BLK_CNT_EN, 1);
        }
        if opcode::is_multi(cmd.opcode) || d.blocks > 1 {
            mode = TransferMode(0)
                .with(TransferMode::BLK_CNT_EN, 1)
                .with(TransferMode::MULTI, 1);
            // sdhci_auto_cmd_select
            let use_cmd12 = f.auto_cmd12 && f.stop;
            let use_cmd23 = f.auto_cmd23;
            if self.info.version >= regs::SPEC_410 && self.cfg.v4_mode && (use_cmd12 || use_cmd23) {
                mode = mode.with(TransferMode::AUTO_CMD, TransferMode::AUTO_SEL);
                let c2: HostControl2 = self.regs.read(regs::HOST_CONTROL2);
                self.regs.write(
                    regs::HOST_CONTROL2,
                    c2.with(HostControl2::CMD23_ENABLE, u16::from(use_cmd23)),
                );
            } else if use_cmd12 {
                mode = mode.with(TransferMode::AUTO_CMD, TransferMode::AUTO_CMD12);
            } else if use_cmd23 {
                mode = mode.with(TransferMode::AUTO_CMD, TransferMode::AUTO_CMD23);
            }
            if use_cmd23 {
                self.regs.write(regs::ARGUMENT2, f.sbc_arg.unwrap_or(0));
            }
        }
        if d.dir == Direction::Read {
            mode = mode.with(TransferMode::READ, 1);
        }
        mode = mode.with(TransferMode::DMA, 1);
        self.regs.write(regs::TRANSFER_MODE, mode);
    }

    /// The interrupt handle for this slot: a clone of the register handle
    /// and the round bound, for the caller's interrupt context.
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle::new(self.regs.clone(), self.cfg.retries.irq_rounds)
    }

    /// `sdhci_irq` for a polling caller: [`IrqHandle::take_irq`] over this
    /// controller's registers, then [`on_irq`](Self::on_irq).
    #[inline]
    pub fn poll<H: Clock + Barrier + ?Sized>(&mut self, hal: &H) -> Result<Poll> {
        let irq = take_irq(&self.regs, self.cfg.retries.irq_rounds);
        self.on_irq(hal, irq)
    }

    /// Apply what [`IrqHandle::take_irq`] acknowledged (`sdhci_irq`'s
    /// dispatch, `sdhci_cmd_irq`, `sdhci_data_irq`): re-arm card detection
    /// for the other edge and note the card event, drive the request
    /// through its phases (CMD23, the command, the data, the busy end,
    /// CMD12), note re-tuning requests, and check the software deadline.
    /// `Ok(Idle)` when no request is in flight (the card-detect state is
    /// still applied); `Err(Gone)` when a register read all ones. Formats
    /// nothing, never waits.
    #[inline]
    pub fn on_irq<H: Clock + Barrier + ?Sized>(&mut self, hal: &H, irq: Irq) -> Result<Poll> {
        if irq.gone {
            self.state = State::Gone;
            self.inflight = None;
            return Err(Error::Gone);
        }
        if irq.card_changed()
            && self.info.removable()
            && !self.quirks().contains(Quirks::BROKEN_CARD_DETECTION)
        {
            let present = self.present_state().is_set(PresentState::CARD_PRESENT);
            self.ier &= !IntStatus::CARD_DETECT;
            self.ier |= if present { 1 << 7 } else { 1 << 6 };
            self.write_ier();
            self.card_event = true;
            // Re-arm from the current level but preserve the earlier edge.
            if !present || IntStatus(irq.status).is_set(IntStatus::CARD_REMOVE) {
                self.removed();
            }
        }
        if irq.retune() {
            self.request_retune();
        }
        let Some(mut f) = self.inflight else {
            return Ok(Poll::Idle);
        };
        let mut intmask = irq.status;
        if intmask & IntStatus::CMD_MASK != 0 {
            self.cmd_irq(hal, &mut f, irq, &mut intmask);
        }
        if intmask & IntStatus::DATA_MASK != 0 {
            self.data_irq(hal, &mut f, irq, intmask & IntStatus::DATA_MASK);
        }
        if irq.retune() {
            f.done.retune_needed = true;
        }

        // The software timeout (sdhci_timeout_timer / sdhci_timeout_data_timer).
        if !f.finished()
            && let Some(d) = f.deadline
            && hal.now() >= d
        {
            if f.data_pending {
                f.done.data_error = Some(DataError::NoInterrupt);
            } else {
                f.done.cmd_error = Some(CmdError::NoInterrupt);
            }
            f.fail();
        }
        if f.finished() {
            // linux: sdhci_irq()'s `intmask == 0xffffffff` check, applied
            // where a removal shows up between interrupts: a response of
            // all ones is the vanished controller's, not the card's.
            if f.resp_ones && is_dead(&self.regs) {
                self.state = State::Gone;
                self.inflight = None;
                return Err(Error::Gone);
            }
            // mmc_request_done. A bad tap during the sweep itself is expected.
            if !opcode::is_tuning(f.main.opcode)
                && f.done
                    .error()
                    .as_ref()
                    .is_some_and(crate::error::is_crc_class)
            {
                f.done.retune_needed = true;
                self.request_retune();
            }
            f.done.needs_reset |= self.quirks().contains(Quirks::RESET_AFTER_REQUEST);
            self.inflight = None;
            return Ok(Poll::Done(f.done));
        }
        self.inflight = Some(f);
        Ok(Poll::Pending)
    }

    /// `sdhci_cmd_irq`.
    fn cmd_irq<B: Barrier + ?Sized>(
        &mut self,
        hal: &B,
        f: &mut InFlight,
        irq: Irq,
        intmask: &mut u32,
    ) {
        let im = *intmask & IntStatus::CMD_MASK;
        // Handle auto-CMD12 error
        if im & (1 << 24) != 0 && f.busy_pending && f.data_pending {
            let acs = AutoCmdStatus(irq.auto_cmd);
            let data_err_bit = if acs.is_set(AutoCmdStatus::TIMEOUT) {
                1 << 20
            } else {
                1 << 21
            };
            if f.sbc_arg.is_none() && f.auto_cmd12 {
                // Treat auto-CMD12 error the same as data error
                *intmask |= data_err_bit;
                return;
            }
        }
        if !f.cmd_pending {
            // "Got command interrupt even though no command operation was
            // in progress": spurious, ignored.
            return;
        }
        if im & IntStatus::CMD_ERROR_MASK != 0 {
            let err = if im & (1 << 16) != 0 {
                CmdError::Timeout
            } else if im & (1 << 17) != 0 {
                CmdError::Crc
            } else if im & (1 << 18) != 0 {
                CmdError::EndBit
            } else {
                CmdError::Index
            };
            // Treat data command CRC error the same as data CRC error
            if f.data_pending && (im & ((1 << 17) | (1 << 16))) == (1 << 17) {
                f.cmd_pending = false;
                *intmask |= 1 << 21;
                return;
            }
            match f.phase {
                Phase::Sbc => f.done.sbc_error = Some(err),
                Phase::Cmd => f.done.cmd_error = Some(err),
                Phase::Stop => f.done.data_error = Some(DataError::Stop(err)),
            }
            f.fail();
            return;
        }
        // Handle auto-CMD23 error
        if im & (1 << 24) != 0 {
            let acs = AutoCmdStatus(irq.auto_cmd);
            let timeout = acs.is_set(AutoCmdStatus::TIMEOUT);
            if f.auto_cmd23 {
                f.done.sbc_error = Some(CmdError::AutoCmd23 { timeout });
                f.fail();
                return;
            }
        }
        if im & 1 != 0 {
            self.finish_command(hal, f);
        }
    }

    /// `sdhci_finish_command`: read the response, handle busy signalling,
    /// chain CMD23 → command, finish a data-less request.
    fn finish_command<B: Barrier + ?Sized>(&mut self, hal: &B, f: &mut InFlight) {
        f.cmd_pending = false;
        let resp = match f.cur.resp {
            RespType::None => Response::default(),
            RespType::R2 => {
                let raw = [
                    self.regs.read(regs::RESPONSE),
                    self.regs.read(regs::RESPONSE.at(1, 4)),
                    self.regs.read(regs::RESPONSE.at(2, 4)),
                    self.regs.read(regs::RESPONSE.at(3, 4)),
                ];
                f.resp_ones |= raw.contains(&u32::MAX);
                Response::from_raw_136(raw, self.quirks2().contains(Quirks2::RSP_136_HAS_CRC))
            }
            _ => {
                let r0 = self.regs.read(regs::RESPONSE);
                f.resp_ones |= r0 == u32::MAX;
                Response::short(r0)
            }
        };
        match f.phase {
            Phase::Sbc => f.done.sbc_resp = Some(resp),
            Phase::Cmd => f.done.resp = resp,
            Phase::Stop => f.done.stop_resp = Some(resp),
        }
        // The host can send an interrupt when the busy state has ended.
        if f.cur.resp.busy()
            && !f.data_pending
            && !self.quirks().contains(Quirks::NO_BUSY_IRQ)
            && f.busy_pending
        {
            // Command complete before busy is ended: wait for DATA_END.
            return;
        }
        f.busy_pending = f.data_pending;
        match f.phase {
            Phase::Sbc => {
                // Finished CMD23, now send actual command.
                f.phase = Phase::Cmd;
                let main = f.main;
                let data = f.data;
                if let Err(e) = self.resend_main(hal, f, main, data) {
                    f.done.cmd_error = Some(match e {
                        Error::Device(Fault::Command(c)) => c,
                        _ => CmdError::Inhibited,
                    });
                    f.fail();
                }
            }
            Phase::Cmd => {
                if f.data_pending && f.data_early {
                    self.finish_data(hal, f);
                } else if f.data.is_none() {
                    self.maybe_stop(f);
                }
            }
            Phase::Stop => {}
        }
    }

    /// Re-issue the main command after a manual CMD23. The data was
    /// validated at `issue`; its segments are gone, so the ADMA table and
    /// SDMA address programmed then are reused: `prepare_data` ran at
    /// issue time for the main command only if there was no manual CMD23,
    /// so program it now from the saved state.
    fn resend_main<B: Barrier + ?Sized>(
        &mut self,
        hal: &B,
        f: &mut InFlight,
        main: Command,
        data: Option<DataState>,
    ) -> Result<()> {
        f.cur = main;
        f.cmd_pending = true;
        let has_data = data.is_some();
        let mask = PresentState(0).with(PresentState::CMD_INHIBIT, 1).0
            | if main.uses_data_line(has_data) {
                PresentState(0).with(PresentState::DATA_INHIBIT, 1).0
            } else {
                0
            };
        let ps: PresentState = self.regs.read(regs::PRESENT_STATE);
        if ps.is_all_ones() {
            self.state = State::Gone;
            return Err(Error::Gone);
        }
        if ps.0 & mask != 0 {
            return Err(CmdError::Inhibited.into());
        }
        if main.uses_data_line(has_data) {
            f.busy_pending = true;
        }
        if let Some(d) = data {
            f.data_pending = true;
            f.data_early = false;
            self.config_dma();
            self.set_dma_addr(self.dma_addr(d.sdma_start), d.adma);
            self.ier = (self.ier & !IntStatus::PIO_IRQS) | IntStatus::DMA_IRQS;
            self.ier &= !(1 << 24);
            self.write_ier();
            self.regs.write(
                regs::BLOCK_SIZE,
                BlockSize::make(self.cfg.sdma_boundary, d.blksz),
            );
            self.regs.write(regs::BLOCK_COUNT, d.blocks);
            self.regs.write(regs::ARGUMENT, main.arg);
            let mut mode = TransferMode(0)
                .with(TransferMode::BLK_CNT_EN, 1)
                .with(TransferMode::DMA, 1);
            if opcode::is_multi(main.opcode) || d.blocks > 1 {
                mode = mode.with(TransferMode::MULTI, 1);
            }
            if d.dir == Direction::Read {
                mode = mode.with(TransferMode::READ, 1);
            }
            self.regs.write(regs::TRANSFER_MODE, mode);
            hal.fence(Fence::DmaWrite);
        } else {
            self.regs.write(regs::ARGUMENT, main.arg);
            self.set_transfer_mode(f, &main, None);
        }
        self.platform.before_command(
            &self.regs,
            main.opcode,
            data.is_some_and(|d| d.dir == Direction::Read),
        );
        self.regs.write(regs::COMMAND, main.sdhci_reg(has_data));
        Ok(())
    }

    /// After the main command: send CMD12 if the transfer is open ended
    /// and the controller did not (`__sdhci_finish_data`'s stop rule).
    fn maybe_stop(&mut self, f: &mut InFlight) {
        if f.phase == Phase::Cmd && f.stop_needed() {
            f.phase = Phase::Stop;
            let stop = Command::new(opcode::STOP_TRANSMISSION, 0, RespType::R1b);
            f.cur = stop;
            f.cmd_pending = true;
            f.busy_pending = true;
            let mask = PresentState(0).with(PresentState::CMD_INHIBIT, 1).0;
            let ps: PresentState = self.regs.read(regs::PRESENT_STATE);
            if ps.0 & mask != 0 {
                f.done.data_error = Some(DataError::Stop(CmdError::Inhibited));
                f.fail();
                return;
            }
            // STOP_WITH_TC: the stop may complete with Transfer Complete.
            self.regs.write(regs::ARGUMENT, 0);
            self.set_transfer_mode(f, &stop, None);
            let mut stop = stop;
            if self.quirks2().contains(Quirks2::STOP_WITH_TC) {
                stop.resp = RespType::R1b;
            }
            self.platform.before_command(&self.regs, stop.opcode, false);
            self.regs.write(regs::COMMAND, stop.sdhci_reg(false));
        }
    }

    /// `sdhci_data_irq`.
    fn data_irq<B: Barrier + ?Sized>(&mut self, hal: &B, f: &mut InFlight, irq: Irq, im: u32) {
        if !f.data_pending {
            // The "data complete" interrupt is also used to indicate that a
            // busy state has ended.
            if f.busy_pending && f.cur.resp.busy() {
                if im & (1 << 20) != 0 {
                    f.busy_pending = false;
                    match f.phase {
                        Phase::Stop => f.done.data_error = Some(DataError::Stop(CmdError::Timeout)),
                        Phase::Sbc => f.done.sbc_error = Some(CmdError::Timeout),
                        Phase::Cmd => f.done.cmd_error = Some(CmdError::Timeout),
                    }
                    f.fail();
                    return;
                }
                if im & (1 << 1) != 0 {
                    f.busy_pending = false;
                    // Some cards handle busy-end interrupt before the
                    // command completed, so make sure we do things in the
                    // proper order.
                    if f.cmd_pending {
                        return;
                    }
                    if f.phase == Phase::Cmd && f.data.is_none() {
                        self.maybe_stop(f);
                    }
                    return;
                }
            }
            // "Got data interrupt even though no data operation was in
            // progress": spurious, ignored.
            return;
        }
        if im & (1 << 20) != 0 {
            f.done.data_error = Some(DataError::Timeout);
        } else if im & (1 << 22) != 0 {
            f.done.data_error = Some(DataError::EndBit);
        } else if im & ((1 << 21) | (1 << 26)) != 0
            // Read only on a CRC error, as Linux's `&&` does: a successful
            // transfer costs no extra MMIO read.
            && self.regs.read(regs::COMMAND).opcode() != opcode::BUS_TEST_R
        {
            f.done.data_error = Some(DataError::Crc);
            if im & (1 << 26) != 0 {
                let c2: HostControl2 = self.regs.read(regs::HOST_CONTROL2);
                self.regs
                    .write(regs::HOST_CONTROL2, c2.without(HostControl2::TUNED_CLK));
            }
        } else if im & (1 << 25) != 0 {
            f.done.data_error = Some(DataError::Adma {
                status: irq.adma_error,
            });
        }
        if f.done.data_error.is_some() {
            f.fail();
            return;
        }
        if im & ((1 << 3) | (1 << 1)) == 1 << 3 {
            // SDMA boundary: restart at the next boundary.
            if let Some(d) = &mut f.data
                && !d.adma
            {
                let start = d.sdma_start;
                let size = 4096_u64 << (self.cfg.sdma_boundary & 7);
                let Some(now) = start
                    .checked_add(u64::from(d.bytes_xfered))
                    .and_then(|addr| (addr & !(size - 1)).checked_add(size))
                    .filter(|&addr| addr - start < u64::from(d.total))
                else {
                    f.done.data_error = Some(DataError::Adma { status: 0 });
                    f.fail();
                    return;
                };
                d.bytes_xfered = (now - start) as u32;
                self.set_dma_addr(now, false);
            }
        }
        if im & (1 << 1) != 0 {
            if f.cmd_pending && f.phase == Phase::Cmd {
                // Data managed to finish before the command completed.
                f.data_early = true;
            } else {
                self.finish_data(hal, f);
            }
        }
    }

    /// `__sdhci_finish_data`: the transfer is complete; every byte moved.
    /// A read's payload is made visible to the caller with `DmaRead`.
    fn finish_data<B: Barrier + ?Sized>(&mut self, hal: &B, f: &mut InFlight) {
        f.data_pending = false;
        f.busy_pending = false;
        if let Some(d) = &mut f.data {
            d.bytes_xfered = d.total;
            f.done.bytes_xfered = d.total;
            if d.dir == Direction::Read {
                hal.fence(Fence::DmaRead);
            }
        }
        self.maybe_stop(f);
    }

    /// `sdhci_request` + `sdhci_irq` + `sdhci_request_done`, as one control
    /// path: wait for the inhibit bits, issue, poll until done under the
    /// software deadline, then recover as Linux does (`CLOCK_BEFORE_RESET`,
    /// `sdhci_reset_for(REQUEST_ERROR)`, the owed CMD12,
    /// `RESET_AFTER_REQUEST`). Returns the completion or its first error.
    pub async fn request<H: Hal>(&mut self, hal: &H, req: &Request<'_>) -> Result<Completion>
    where
        P: Platform<H>,
    {
        let mut done = self.run_request(hal, req).await?;
        self.recover(hal, &done).await?;
        if done.stop_pending {
            let stop = Request::simple(Command::new(opcode::STOP_TRANSMISSION, 0, RespType::R1b));
            let stop_done = self.run_request(hal, &stop).await?;
            self.recover(hal, &stop_done).await?;
            match stop_done.error() {
                None => done.stop_resp = Some(stop_done.resp),
                Some(Error::Device(Fault::Command(e))) => {
                    if done.data_error.is_none() {
                        done.data_error = Some(DataError::Stop(e));
                    }
                }
                Some(e) => return Err(e),
            }
        }
        if let Some(e) = done.error() {
            return Err(e);
        }
        Ok(done)
    }

    /// Wait for the inhibit bits, issue, poll to completion.
    async fn run_request<H: Hal>(&mut self, hal: &H, req: &Request<'_>) -> Result<Completion> {
        let first = if req.sbc.is_some() && !self.info.auto_cmd23 {
            Command::new(opcode::SET_BLOCK_COUNT, req.sbc.unwrap_or(0), RespType::R1)
        } else {
            req.cmd
        };
        self.wait_inhibit(hal, &first, req.data.is_some() && req.sbc.is_none())
            .await?;
        self.issue(hal, req)?;
        let f = self.inflight.as_ref().ok_or(Invalid::Busy)?;
        let mut bound = self.cfg.timeouts.request;
        if let Some(deadline) = f.deadline {
            bound.limit = deadline.since(hal.now());
        }
        // poll() consumes the software deadline and returns a completion
        // carrying the recovery flags, including on the final look.
        crate::error::flatten(
            hw::wait::until(hal, Self::deadline_wait(f), bound, || {
                match self.poll(hal) {
                    Ok(Poll::Done(done)) => Some(Ok(done)),
                    Ok(Poll::Pending | Poll::Idle) => None,
                    Err(e) => Some(Err(e)),
                }
            })
            .await,
        )
    }

    /// `sdhci_request_done`'s recovery: `CardRemoved` reset and `NoCard`
    /// for a vanished card; `CLOCK_BEFORE_RESET` and
    /// `reset_for(REQUEST_ERROR)` when the request asks for it.
    async fn recover<H: Sleep + Diag>(&mut self, hal: &H, done: &Completion) -> Result<()>
    where
        P: Platform<H>,
    {
        if done.removed {
            self.reset_for(hal, ResetReason::CardRemoved).await?;
            return Err(Error::Device(Fault::NoCard));
        }
        if done.needs_reset {
            // Some controllers need this kick or reset won't work here
            if self.quirks().contains(Quirks::CLOCK_BEFORE_RESET) {
                let clk = self.clock;
                self.set_clock(hal, clk).await?;
            }
            self.reset_for(hal, ResetReason::RequestError).await?;
        }
        Ok(())
    }

    /// `__sdhci_set_timeout(host, NULL)`-style maximum timeout (used by
    /// CQE and callers programming their own transfers).
    pub fn set_max_timeout(&mut self) {
        let (count, _) = clock::calc_timeout(
            self.info.timeout_clk_khz,
            self.cfg.max_timeout_count,
            None,
            true,
        );
        self.regs.write(regs::TIMEOUT_CONTROL, count);
    }

    /// The wait the software deadline names.
    #[must_use]
    pub const fn deadline_wait(f: &InFlight) -> Wait {
        if f.data_pending || f.busy_pending {
            Wait::TransferComplete
        } else {
            Wait::CommandComplete
        }
    }
}

/// `sdhci_read_block_pio` for one block of `buf.len()` bytes: `BUFFER`
/// dwords, little-endian byte order, the last partial dword's low bytes.
/// The caller has seen `DATA_AVAIL` (or `BROKEN_SMALL_PIO` with one block).
pub fn read_block_pio<M: Mmio>(regs: &M, buf: &mut [u8]) {
    let mut chunk = 0u8;
    let mut scratch = 0u32;
    for b in buf.iter_mut() {
        if chunk == 0 {
            scratch = regs.read(regs::BUFFER);
            chunk = 4;
        }
        *b = scratch as u8;
        scratch >>= 8;
        chunk -= 1;
    }
}

/// `sdhci_write_block_pio` for one block: pack bytes little-endian into
/// `BUFFER` dwords, flushing a partial last dword. The caller has seen
/// `SPACE_AVAIL`.
pub fn write_block_pio<M: Mmio>(regs: &M, buf: &[u8]) {
    let mut chunk = 0u32;
    let mut scratch = 0u32;
    let n = buf.len();
    for (i, b) in buf.iter().enumerate() {
        scratch |= u32::from(*b) << (chunk * 8);
        chunk += 1;
        if chunk == 4 || i + 1 == n {
            regs.write(regs::BUFFER, scratch);
            chunk = 0;
            scratch = 0;
        }
    }
}

/// `sdhci_pci_remove_slot`'s liveness check: `INT_STATUS` reading all ones
/// means the controller is gone.
pub fn is_dead<M: Mmio>(regs: &M) -> bool {
    regs.read(regs::INT_STATUS).is_all_ones()
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::ArrayMmio;

    #[test]
    fn pio_codecs_match_linux_byte_order() {
        let m = ArrayMmio::<0x40>::new();
        m.set_word(0x20, 0x4433_2211);
        let mut out = [0u8; 6];
        // Reading 6 bytes consumes two dwords; the second is the same word (array).
        read_block_pio(&m, &mut out);
        assert_eq!(out, [0x11, 0x22, 0x33, 0x44, 0x11, 0x22]);
        write_block_pio(&m, &[1, 2, 3, 4, 5]);
        // Last write was the partial dword holding 5.
        assert_eq!(m.word(0x20), 5);
        write_block_pio(&m, &[1, 2, 3, 4]);
        assert_eq!(m.word(0x20), 0x0403_0201);
        assert!(!is_dead(&m));
        m.set_word(0x30, u32::MAX);
        assert!(is_dead(&m));
    }
}
