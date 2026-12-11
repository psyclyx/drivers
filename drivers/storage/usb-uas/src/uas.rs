//! One bound UAS interface: what `struct uas_dev_info` holds, carved by
//! ownership. The data path ([`Uas::submit`], [`Uas::on_completion`],
//! [`Uas::poll`], [`Uas::do_work`]) is synchronous and never waits; the
//! control path (stream setup, the `command` helper, task management,
//! recovery, reset, disconnect) is `async`.
//!
//! The caller owns the IU buffer: [`Uas::IOBUF_SIZE`] bytes of DMA
//! memory, one [`SLOT`]-byte slot per tag (a 32-byte Command IU and a
//! 112-byte status buffer) plus one for task management. Payload never
//! passes through here, only its [`Segment`].

use hw::lifecycle;
use hw::{Barrier, Diag, DmaBuffer, Fence, Segment, Sleep, Timeout, log, wait};
use scsi::{Cdb, Lun, Sense, Status, opcode};
use usb::config::Configuration;
use usb::enumerate::{clear_halt, set_interface};
use usb::{
    BulkOnly, Completion, Data, Device, DeviceHandle, HostController, Polled, Transfer,
    TransferError,
};

use crate::ctrl::{Config, Params};
use crate::detect::{self, Detection, DeviceInfo, UasInterface};
use crate::error::{self, BUSY, Error, Invalid, Result, Unsupported, Wait, is_gone, transfer};
use crate::quirks::{ScsiHints, UasFlags};
use crate::tags::{
    Action, Cmd, CmdPhase, DataPhase, Entry, Finished, HostByte, Kind, decode_token, residue, token,
};
use crate::wire::desc::PipeId;
use crate::wire::{
    CommandIu, MAX_CMNDS, ResponseCode, SenseIu, StatusIu, TaskManagementIu, TmFunction,
};

/// Bytes of IU buffer per tag: a Command IU (32) then a status buffer
/// (`sizeof(struct sense_iu)`, 112).
pub const SLOT: usize = CommandIu::SIZE + SenseIu::MAX;
/// Offset of the status buffer inside a slot.
const STATUS_OFF: usize = CommandIu::SIZE;
/// Tag depth Linux uses without streams (`uas_configure_endpoints`:
/// `devinfo->qdepth = 32` below SuperSpeed).
pub const USB2_QDEPTH: u16 = 32;

/// A SCSI command for [`Uas::submit`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Request {
    /// Logical unit.
    pub lun: Lun,
    /// The CDB (at most 16 bytes).
    pub cdb: Cdb,
    /// Data stage.
    pub data: Data,
}

impl Request {
    /// A request for LUN `lun` built from a `scsi::Command` with its
    /// data in `seg` (ignored for a command without data).
    #[must_use]
    pub fn new(lun: u64, cmd: &scsi::Command, seg: Segment) -> Self {
        let data = match cmd.direction {
            scsi::Direction::None => Data::None,
            scsi::Direction::In => Data::In(Segment::new(seg.addr, cmd.data_len.min(seg.len))),
            scsi::Direction::Out => Data::Out(Segment::new(seg.addr, cmd.data_len.min(seg.len))),
        };
        Self {
            lun: Lun::from_u64(lun),
            cdb: cmd.cdb,
            data,
        }
    }
}

/// What [`Uas::submit`] did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Submitted {
    /// Queued under this tag; its [`Finished`] comes from
    /// [`on_completion`](Uas::on_completion).
    Queued(u16),
    /// Finished without reaching the device (`NO_ATA_1X`, resetting, no
    /// connection).
    Done(Finished),
}

/// Data-path diagnostics Linux logs (`uas_log_cmd_state`); counted here
/// because the data path does not format.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Stats {
    /// "stat urb: no pending cmd for uas-tag".
    pub unknown_tag: u32,
    /// "unexpected status cmplt" / "unexpected read rdy" / "unexpected
    /// write rdy" / "unexpected data cmplt".
    pub unexpected: u32,
    /// "bogus IU".
    pub bogus_iu: u32,
    /// "cmd cmplt err".
    pub cmd_errors: u32,
    /// Status reads that failed ("stat urb: status").
    pub status_errors: u32,
    /// Data transfers that failed ("data cmplt err").
    pub data_errors: u32,
}

/// Where the binding is in its lifecycle (Linux: `devinfo->resetting`
/// and whether the SCSI host is registered).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum State {
    /// Attached: endpoints not configured yet.
    Attached,
    /// Endpoints configured; commands run.
    Running,
    /// Between [`Uas::prepare_reset`] and [`Uas::post_reset`]
    /// (`devinfo->resetting`): commands are refused.
    Resetting,
    /// Disconnected or unbound.
    Stopped,
    /// Reconfiguring after a reset failed.
    Failed,
}

hw::staged! {
    State {
        Attached => Attached,
        Running => Running,
        Resetting => Reset,
        Stopped => Stopped,
        Failed => Failed,
    }
}

/// The task management slot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Tmf {
    /// The TM IU transfer is with the host.
    cmd_inflight: bool,
    /// Waiting for its Response IU.
    expect: bool,
    /// The status buffer of the TMF slot is with the host.
    status_busy: bool,
    /// The answer.
    response: Option<ResponseCode>,
    /// The TM IU transfer failed.
    failed: Option<TransferError>,
}

/// Which commands a local abort drops.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Target {
    Tag(u16),
    Lun(Lun),
}

/// What a bind attempt produced.
#[derive(Debug, Clone, PartialEq, Eq)]
// A one-shot result the caller destructures at once; boxing would allocate.
#[allow(clippy::large_enum_variant)]
pub enum Bound<const N: usize> {
    /// UAS, configured and ready for [`Uas::submit`].
    Uas(Uas<N>),
    /// The Bulk-Only transport on altsetting 0; `why` says why not UAS.
    BulkOnly(BulkOnly, detect::Decline),
}

/// One UAS binding (Linux `struct uas_dev_info` minus the SCSI host,
/// workqueue and lock): the pipes, the stream mode, the tag table.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Uas<const N: usize> {
    dev: DeviceHandle,
    speed_super: bool,
    intf: UasInterface,
    cfg: Config,
    params: Params,
    use_streams: bool,
    qdepth: u16,
    cap: u16,
    state: State,
    entries: [Entry; N],
    tmf: Tmf,
    /// Commands (and a TMF) still expecting their final IU.
    awaiting: u16,
    /// Status reads with the host.
    reads_out: u16,
    /// Some entry is in the work list.
    work: bool,
    /// Some entry has a data transfer to unlink.
    unlink: bool,
    /// Pipes halted on the host (bit = `PipeId::index`).
    halted: u8,
    /// Of those, the ones that stalled (the device halted too, so
    /// CLEAR_FEATURE(ENDPOINT_HALT) is due, not just the host reset).
    stalled: u8,
    /// Diagnostics.
    pub stats: Stats,
}

impl<const N: usize> Uas<N> {
    /// IU buffer bytes this binding needs: `(N + 1) * SLOT`.
    pub const IOBUF_SIZE: usize = (N + 1) * SLOT;

    /// Attach: remember the interface found by [`detect::detect`];
    /// touches nothing. `cfg.flags` should be the flags `detect` returned;
    /// they resolve to [`Params`] here, once.
    #[must_use]
    pub const fn new(dev: &Device, intf: UasInterface, cfg: Config) -> Self {
        Self::from_parts(dev.handle, dev.speed.is_superspeed(), intf, cfg)
    }

    /// [`new`](Self::new) from the device's host handle and whether it
    /// runs at SuperSpeed.
    #[must_use]
    pub const fn from_parts(
        dev: DeviceHandle,
        superspeed: bool,
        intf: UasInterface,
        cfg: Config,
    ) -> Self {
        Self {
            dev,
            speed_super: superspeed,
            intf,
            params: Params::from_flags(cfg.flags),
            cfg,
            use_streams: false,
            qdepth: 0,
            cap: 0,
            state: State::Attached,
            entries: [Entry::EMPTY; N],
            tmf: Tmf {
                cmd_inflight: false,
                expect: false,
                status_busy: false,
                response: None,
                failed: None,
            },
            awaiting: 0,
            reads_out: 0,
            work: false,
            unlink: false,
            halted: 0,
            stalled: 0,
            stats: Stats {
                unknown_tag: 0,
                unexpected: 0,
                bogus_iu: 0,
                cmd_errors: 0,
                status_errors: 0,
                data_errors: 0,
            },
        }
    }

    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The timeouts.
    #[must_use]
    pub const fn timeouts(&self) -> &crate::ctrl::Timeouts {
        &self.cfg.timeouts
    }
    /// The quirk flags in force.
    #[must_use]
    pub const fn quirks(&self) -> UasFlags {
        self.cfg.flags
    }
    /// What the flags resolved to at attach.
    #[must_use]
    pub const fn params(&self) -> &Params {
        &self.params
    }
    /// The lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// The interface, altsetting and pipes.
    #[must_use]
    pub const fn interface(&self) -> &UasInterface {
        &self.intf
    }
    /// Streams in use (SuperSpeed) or USB 2 operation with Read/Write
    /// Ready IUs.
    #[must_use]
    pub const fn uses_streams(&self) -> bool {
        self.use_streams
    }
    /// `devinfo->qdepth`: streams allocated, or 32 without streams.
    #[must_use]
    pub const fn qdepth(&self) -> u16 {
        self.qdepth
    }
    /// Command tags usable (`1..=can_queue()`): `qdepth - 2` as Linux's
    /// `shost->can_queue` ("1 tag is reserved for untagged commands + 1
    /// tag to avoid off by one errors in some bridge firmwares"), capped
    /// by the table size `N`.
    #[must_use]
    pub const fn can_queue(&self) -> u16 {
        self.cap
    }
    /// The tag task management IUs use (`can_queue() + 1`).
    #[must_use]
    pub const fn tmf_tag(&self) -> u16 {
        self.cap + 1
    }
    /// What the SCSI disk layer should know (`uas_sdev_configure`).
    #[must_use]
    pub const fn scsi_hints(&self) -> ScsiHints {
        ScsiHints::from_flags(self.cfg.flags, self.qdepth)
    }
    /// Commands in flight.
    #[must_use]
    pub fn in_flight(&self) -> usize {
        self.entries.iter().filter(|e| e.live).count()
    }
    /// Is the tag table empty (`uas_cmnd_list_empty`)?
    #[must_use]
    pub fn is_idle(&self) -> bool {
        !self.entries.iter().any(|e| e.live)
    }
    /// Does the control path have work: a data transfer to unlink or a
    /// halted pipe to clear?
    #[must_use]
    pub const fn needs_recovery(&self) -> bool {
        self.unlink || self.halted != 0
    }
    /// Is something in the work list (`IS_IN_WORK_LIST`)?
    #[must_use]
    pub const fn has_work(&self) -> bool {
        self.work
    }
    /// The state of `tag`, if it is in flight.
    #[must_use]
    pub fn cmd(&self, tag: u16) -> Option<Cmd> {
        self.entry(tag).filter(|e| e.live).map(|e| e.cmd)
    }

    #[inline]
    fn entry(&self, tag: u16) -> Option<&Entry> {
        if tag == 0 || tag > self.cap {
            return None;
        }
        self.entries.get(usize::from(tag) - 1)
    }

    /// Status slot of a stream-mode tag, or of the TMF.
    #[inline]
    const fn slot_of_tag(&self, tag: u16) -> usize {
        if tag == self.cap + 1 {
            N
        } else {
            tag as usize - 1
        }
    }

    // ------------------------------------------------------------------
    // Data path.
    // ------------------------------------------------------------------

    #[inline]
    fn host_xfer<HC: HostController, B: Barrier>(
        &self,
        host: &mut HC,
        hal: &B,
        endpoint: u8,
        data: Segment,
        tok: u32,
        stream: u16,
    ) -> core::result::Result<(), TransferError> {
        let xfer = Transfer::new(endpoint, data, tok);
        if self.use_streams && stream != 0 {
            host.submit_stream(hal, self.dev, xfer, stream)
        } else {
            host.submit(hal, self.dev, xfer)
        }
    }

    /// Post one status read: in stream mode on the command's own stream
    /// and slot; in USB 2 operation on any free slot. `Ok(false)` when no
    /// read is needed (a leftover read from an aborted command will take
    /// the IU, as Linux's context-free status URBs do).
    #[inline]
    fn submit_status_read<HC: HostController, B: Barrier, D: DmaBuffer>(
        &mut self,
        host: &mut HC,
        hal: &B,
        iobuf: &D,
        tag: u16,
    ) -> core::result::Result<bool, TransferError> {
        let slot = if self.use_streams {
            let s = self.slot_of_tag(tag);
            let busy = if s == N {
                self.tmf.status_busy
            } else {
                self.entries[s].status_busy
            };
            if busy {
                return Ok(false);
            }
            s
        } else {
            if self.reads_out >= self.awaiting {
                return Ok(false);
            }
            let free = self
                .entries
                .iter()
                .position(|e| !e.status_busy)
                .or(if self.tmf.status_busy { None } else { Some(N) });
            match free {
                Some(s) => s,
                None => return Ok(false),
            }
        };
        let off = slot * SLOT + STATUS_OFF;
        iobuf.sync_for_device(off, SenseIu::MAX);
        let seg = Segment::new(iobuf.bus_addr_at(off), SenseIu::MAX as u32);
        let stream = if self.use_streams { tag } else { 0 };
        self.host_xfer(
            host,
            hal,
            self.intf.pipes.status.address,
            seg,
            token(Kind::Status, slot as u16),
            stream,
        )?;
        if slot == N {
            self.tmf.status_busy = true;
        } else {
            self.entries[slot].status_busy = true;
        }
        self.reads_out += 1;
        Ok(true)
    }

    /// Linux `uas_submit_urbs`: hand the host whatever the command's
    /// pending-action list holds, in its order (status read, data, the
    /// Command IU), stopping at the first failure.
    #[inline]
    fn submit_urbs<HC: HostController, B: Barrier, D: DmaBuffer>(
        &mut self,
        host: &mut HC,
        hal: &B,
        iobuf: &D,
        tag: u16,
    ) -> core::result::Result<(), TransferError> {
        let i = usize::from(tag) - 1;
        for action in self.entries[i].cmd.pending() {
            match action {
                Action::StatusRead => {
                    self.submit_status_read(host, hal, iobuf, tag)?;
                    self.entries[i].cmd.status_read = false;
                }
                Action::Data => {
                    let Some((seg, din)) = self.entries[i].segment() else {
                        self.entries[i].cmd.data = DataPhase::Idle;
                        continue;
                    };
                    let (ep, kind) = if din {
                        (self.intf.pipes.data_in.address, Kind::DataIn)
                    } else {
                        (self.intf.pipes.data_out.address, Kind::DataOut)
                    };
                    self.host_xfer(host, hal, ep, seg, token(kind, tag), tag)?;
                    self.entries[i].cmd.data = DataPhase::InFlight;
                }
                Action::Command => {
                    let seg = Segment::new(iobuf.bus_addr_at(i * SLOT), CommandIu::SIZE as u32);
                    let ep = self.intf.pipes.command.address;
                    self.host_xfer(host, hal, ep, seg, token(Kind::Command, tag), 0)?;
                    let c = &mut self.entries[i].cmd;
                    c.phase = CmdPhase::Issued;
                    c.command_urb = true;
                }
            }
        }
        Ok(())
    }

    /// Put `tag` in the work list (`uas_add_work`).
    #[inline]
    fn add_work(&mut self, tag: u16) {
        self.entries[usize::from(tag) - 1].cmd.retry = true;
        self.work = true;
    }

    /// Linux `uas_queuecommand_lck`: fail ATA pass-through locally under
    /// `NO_ATA_1X`, refuse while resetting, take the lowest free tag,
    /// write the Command IU into the tag's slot, and submit the status
    /// read, the data transfers (with streams; without, they wait for
    /// Read/Write Ready) and the Command IU. A submission that fails
    /// after something was queued goes to the work list
    /// ([`do_work`](Self::do_work)); one that queued nothing frees the tag
    /// and returns [`BUSY`].
    #[inline]
    pub fn submit<HC: HostController, B: Barrier, D: DmaBuffer>(
        &mut self,
        host: &mut HC,
        hal: &B,
        iobuf: &mut D,
        req: &Request,
    ) -> Result<Submitted> {
        let op = req.cdb.opcode();
        let len = match req.data {
            Data::None => 0,
            Data::In(s) | Data::Out(s) => s.len,
        };
        if self.params.fail_ata_passthrough && (op == opcode::ATA_12 || op == opcode::ATA_16) {
            let mut f = Finished::local(0, HostByte::Ok, len);
            f.status = Status::CheckCondition;
            f.sense_bytes = scsi::sense::INVALID_CDB;
            f.sense_len = 18;
            f.sense = Sense::normalize(&f.sense_bytes);
            return Ok(Submitted::Done(f));
        }
        if req.cdb.len > 16 {
            return Err(Invalid::CdbTooLong(req.cdb.len).into());
        }
        match self.state {
            State::Running => {}
            State::Resetting => {
                return Ok(Submitted::Done(Finished::local(0, HostByte::Error, len)));
            }
            State::Attached | State::Stopped | State::Failed => {
                return Err(Invalid::NotConfigured.into());
            }
        }
        let Some(i) = self.entries[..usize::from(self.cap)]
            .iter()
            .position(|e| !e.live)
        else {
            return Err(BUSY);
        };
        let tag = i as u16 + 1;
        let iu = CommandIu::new(tag, req.lun, &req.cdb);
        iobuf.write_bytes(i * SLOT, &iu.to_bytes());
        iobuf.sync_for_device(i * SLOT, CommandIu::SIZE);
        let status_busy = self.entries[i].status_busy;
        self.entries[i] = Entry {
            live: true,
            cmd: Cmd::new(self.use_streams && !matches!(req.data, Data::None)),
            lun: req.lun,
            data: req.data,
            result: Finished::local(tag, HostByte::Ok, len),
            status_busy,
        };
        self.awaiting += 1;
        match self.submit_urbs(host, hal, iobuf, tag) {
            Ok(()) => Ok(Submitted::Queued(tag)),
            Err(e) => {
                let c = self.entries[i].cmd;
                let inflight = c.phase == CmdPhase::Issued || c.data.with_host();
                if matches!(
                    e,
                    TransferError::Disconnected | TransferError::ControllerGone
                ) {
                    if inflight {
                        // Linux keeps the command; the disconnect zaps it.
                        return Ok(Submitted::Queued(tag));
                    }
                    self.release(i);
                    return Ok(Submitted::Done(Finished::local(
                        tag,
                        HostByte::NoConnect,
                        len,
                    )));
                }
                if c.status_read {
                    // "If we did nothing, give up now."
                    self.release(i);
                    return Err(BUSY);
                }
                self.add_work(tag);
                Ok(Submitted::Queued(tag))
            }
        }
    }

    /// Free entry `i` and drop its expectation.
    #[inline]
    fn release(&mut self, i: usize) {
        if self.entries[i].cmd.phase.expects_iu() {
            self.awaiting = self.awaiting.saturating_sub(1);
        }
        let busy = self.entries[i].status_busy;
        self.entries[i] = Entry::EMPTY;
        self.entries[i].status_busy = busy;
    }

    /// The command leaves its exchange with the device for `to`
    /// (`Ended` or `Aborted`), dropping its expectation of a final IU.
    #[inline]
    fn end(&mut self, i: usize, to: CmdPhase) {
        let c = &mut self.entries[i].cmd;
        if c.phase.expects_iu() {
            self.awaiting = self.awaiting.saturating_sub(1);
        }
        c.phase = to;
    }

    /// Linux `uas_try_complete`: report the command once nothing of it is
    /// in flight.
    #[inline]
    fn try_complete(&mut self, i: usize) -> Option<Finished> {
        let e = &self.entries[i];
        if !e.live || e.cmd.busy() {
            return None;
        }
        let f = e.result;
        self.release(i);
        Some(f)
    }

    /// Mark data still in flight for unlinking (the "cancel data
    /// transfers on error" of `uas_stat_cmplt`); data not yet submitted
    /// never will be.
    #[inline]
    fn unlink_data(&mut self, i: usize) {
        let c = &mut self.entries[i].cmd;
        c.data = match c.data {
            DataPhase::InFlight | DataPhase::Unlink => {
                self.unlink = true;
                DataPhase::Unlink
            }
            DataPhase::Idle | DataPhase::Submit => DataPhase::Idle,
        };
    }

    /// The host byte for a command whose data or command transfer failed
    /// with `status`. Linux sets `DID_ERROR` and lets the midlayer retry
    /// until `uas_disconnect` zaps the command with `DID_NO_CONNECT`; with
    /// no midlayer here, a transfer that failed because the device or its
    /// host is gone ends the command `NoConnect` at once.
    #[inline]
    fn failed_host(status: core::result::Result<(), TransferError>) -> HostByte {
        match status {
            Err(TransferError::Disconnected | TransferError::ControllerGone) => HostByte::NoConnect,
            _ => HostByte::Error,
        }
    }

    /// Note a failed transfer on `pipe` under the halt rule: a Stall,
    /// transaction error or babble left the endpoint halted on the host.
    #[inline]
    fn note_halt(&mut self, pipe: PipeId, status: core::result::Result<(), TransferError>) {
        if let Err(e) = status
            && e.halts()
        {
            let bit = 1 << pipe.index();
            self.halted |= bit;
            if e == TransferError::Stall {
                self.stalled |= bit;
            }
        }
    }

    /// Handle one host completion for this binding: Linux
    /// `uas_stat_cmplt`, `uas_data_cmplt` and `uas_cmd_cmplt`. Returns
    /// the command it finished, if any. Completions for other users of
    /// the device (tokens not issued here) are ignored.
    #[inline]
    pub fn on_completion<HC: HostController, B: Barrier, D: DmaBuffer>(
        &mut self,
        host: &mut HC,
        hal: &B,
        iobuf: &mut D,
        c: &Completion,
    ) -> Option<Finished> {
        if c.device != self.dev {
            return None;
        }
        let (kind, index) = decode_token(c.token)?;
        match kind {
            Kind::Status => {
                let slot = usize::from(index);
                if slot > N {
                    return None;
                }
                if slot == N {
                    self.tmf.status_busy = false;
                } else {
                    self.entries[slot].status_busy = false;
                }
                self.reads_out = self.reads_out.saturating_sub(1);
                if c.status.is_err() {
                    self.note_halt(PipeId::Status, c.status);
                    self.stats.status_errors += 1;
                    return None;
                }
                self.status_iu(host, hal, iobuf, slot, c.transferred as usize)
            }
            Kind::DataIn | Kind::DataOut => {
                let tag = index;
                if tag == 0 || tag > self.cap {
                    return None;
                }
                let i = usize::from(tag) - 1;
                let pipe = if kind == Kind::DataIn {
                    PipeId::DataIn
                } else {
                    PipeId::DataOut
                };
                self.note_halt(pipe, c.status);
                let e = &mut self.entries[i];
                let dir_ok = matches!(
                    (kind, e.data),
                    (Kind::DataIn, Data::In(_)) | (Kind::DataOut, Data::Out(_))
                );
                if !e.live || !dir_ok || !e.cmd.data.with_host() {
                    self.stats.unexpected += 1;
                    return None;
                }
                e.cmd.data = DataPhase::Idle;
                let len = e.segment().map_or(0, |(s, _)| s.len);
                if c.status.is_ok() {
                    e.result.transferred = c.transferred.min(len);
                    e.result.residue = residue(len, c.transferred);
                } else {
                    // "error: no data transfered".
                    e.result.residue = len;
                    e.result.host = Self::failed_host(c.status);
                    self.stats.data_errors += 1;
                }
                self.try_complete(i)
            }
            Kind::Command => {
                let tag = index;
                if tag == 0 || tag > self.cap {
                    return None;
                }
                let i = usize::from(tag) - 1;
                self.note_halt(PipeId::Command, c.status);
                if !self.entries[i].live || !self.entries[i].cmd.command_urb {
                    self.stats.unexpected += 1;
                    return None;
                }
                self.entries[i].cmd.command_urb = false;
                if c.status.is_err() {
                    // "cmd cmplt err": the device never got the command,
                    // so no IU will come (Linux waits for the SCSI timeout).
                    self.stats.cmd_errors += 1;
                    self.entries[i].result.host = Self::failed_host(c.status);
                    if self.entries[i].cmd.phase == CmdPhase::Issued {
                        self.end(i, CmdPhase::Ended);
                    }
                    self.unlink_data(i);
                }
                self.try_complete(i)
            }
            Kind::TaskManagement => {
                self.note_halt(PipeId::Command, c.status);
                self.tmf.cmd_inflight = false;
                if let Err(e) = c.status {
                    self.tmf.failed = Some(e);
                    if self.tmf.expect {
                        self.tmf.expect = false;
                        self.awaiting = self.awaiting.saturating_sub(1);
                    }
                }
                None
            }
        }
    }

    /// The status-pipe half of `uas_stat_cmplt`: decode the IU in `slot`
    /// and dispatch it by its tag.
    fn status_iu<HC: HostController, B: Barrier, D: DmaBuffer>(
        &mut self,
        host: &mut HC,
        hal: &B,
        iobuf: &mut D,
        slot: usize,
        actual: usize,
    ) -> Option<Finished> {
        let off = slot * SLOT + STATUS_OFF;
        let got = actual.min(SenseIu::MAX);
        iobuf.sync_for_cpu(off, got);
        hal.fence(Fence::DmaRead);
        let mut head = [0u8; SenseIu::HEADER];
        let hl = got.min(SenseIu::HEADER);
        iobuf.read_bytes(off, &mut head[..hl]);
        let iu = StatusIu::from_header(&head);
        let tag = iu.tag();
        if self.state != State::Running {
            return None;
        }
        if tag == self.cap + 1 && tag != 0 {
            if let StatusIu::Response(r) = iu
                && self.tmf.expect
            {
                self.tmf.response = Some(r.code);
                self.tmf.expect = false;
                self.awaiting = self.awaiting.saturating_sub(1);
            } else {
                self.stats.unexpected += 1;
            }
            return None;
        }
        if tag == 0 || tag > self.cap || !self.entries[usize::from(tag) - 1].live {
            self.stats.unknown_tag += 1;
            return None;
        }
        let i = usize::from(tag) - 1;
        if self.entries[i].cmd.phase != CmdPhase::Issued {
            self.stats.unexpected += 1;
            return None;
        }
        match iu {
            StatusIu::Sense(s) => {
                let len = s.sense_len(got);
                let mut sense = [0u8; crate::wire::SENSE_BUFFERSIZE];
                iobuf.read_bytes(off + SenseIu::HEADER, &mut sense[..len]);
                let e = &mut self.entries[i];
                e.result.status = Status::from_raw(s.status);
                e.result.sense_len = len as u8;
                if len > 0 {
                    let head = len.min(18);
                    e.result.sense_bytes[..head].copy_from_slice(&sense[..head]);
                    e.result.sense = Sense::normalize(&sense[..len]);
                }
                self.end(i, CmdPhase::Ended);
                if s.status != 0 {
                    self.unlink_data(i);
                }
                self.try_complete(i)
            }
            StatusIu::ReadReady { .. } | StatusIu::WriteReady { .. } => {
                let write = matches!(iu, StatusIu::WriteReady { .. });
                let e = &mut self.entries[i];
                let want = if write {
                    matches!(e.data, Data::Out(_))
                } else {
                    matches!(e.data, Data::In(_))
                };
                if want && !e.cmd.data.with_host() {
                    // uas_xfer_data.
                    e.cmd.data = DataPhase::Submit;
                } else {
                    self.stats.unexpected += 1;
                }
                // The read that carried this IU is gone; the command
                // still expects its final IU.
                self.entries[i].cmd.status_read = true;
                if self.submit_urbs(host, hal, iobuf, tag).is_err() {
                    self.add_work(tag);
                }
                None
            }
            StatusIu::Response(r) => {
                // uas_evaluate_response_iu.
                let e = &mut self.entries[i];
                e.result.response = Some(r.code);
                e.result.host = match r.code {
                    ResponseCode::TmfSucceeded => HostByte::Ok,
                    ResponseCode::IncorrectLun | ResponseCode::TmfNotSupported => {
                        HostByte::BadTarget
                    }
                    _ => HostByte::Error,
                };
                self.end(i, CmdPhase::Ended);
                if r.code != ResponseCode::TmfSucceeded {
                    self.unlink_data(i);
                }
                self.try_complete(i)
            }
            StatusIu::Unknown { .. } => {
                self.stats.bogus_iu += 1;
                None
            }
        }
    }

    /// Drain every completion the host has for this binding's pipes,
    /// passing each finished command to `f`. Returns how many finished.
    /// A host reporting [`Polled::Backpressure`] is polled again once its
    /// queue has been drained of this binding's completions (and no
    /// longer when none of them were waiting: the rest belong to other
    /// endpoints' owners).
    #[inline]
    pub fn poll<HC: HostController, B: Barrier, D: DmaBuffer>(
        &mut self,
        host: &mut HC,
        hal: &B,
        iobuf: &mut D,
        mut f: impl FnMut(Finished),
    ) -> usize {
        let mut n = 0;
        loop {
            let polled = host.poll(hal);
            let mut taken = 0;
            for ep in self.intf.pipes.addresses() {
                while let Some(c) = host.take_completion(self.dev, ep) {
                    taken += 1;
                    if let Some(fin) = self.on_completion(host, hal, iobuf, &c) {
                        n += 1;
                        f(fin);
                    }
                }
            }
            if polled != Polled::Backpressure || taken == 0 {
                break;
            }
        }
        if self.work {
            self.do_work(host, hal, iobuf);
        }
        n
    }

    /// Linux `uas_do_work`: retry every command in the work list.
    pub fn do_work<HC: HostController, B: Barrier, D: DmaBuffer>(
        &mut self,
        host: &mut HC,
        hal: &B,
        iobuf: &mut D,
    ) {
        if self.state != State::Running {
            return;
        }
        let mut again = false;
        for i in 0..usize::from(self.cap) {
            if !self.entries[i].live || !self.entries[i].cmd.retry {
                continue;
            }
            let tag = i as u16 + 1;
            if self.submit_urbs(host, hal, iobuf, tag).is_ok() {
                self.entries[i].cmd.retry = false;
            } else {
                again = true;
            }
        }
        self.work = again;
    }

    // ------------------------------------------------------------------
    // Control path.
    // ------------------------------------------------------------------

    /// `qdepth` tags of which `qdepth - 2` (at most `N`) take commands.
    fn apply_queue(&mut self, qdepth: u16, use_streams: bool) -> Result<()> {
        if qdepth < 3 {
            return Err(Unsupported::QueueDepth(qdepth).into());
        }
        self.use_streams = use_streams;
        self.qdepth = qdepth;
        self.cap = (qdepth - 2)
            .min(N as u16)
            .min(crate::tags::TOKEN_INDEX_MAX - 1);
        Ok(())
    }

    /// The pure half of `uas_configure_endpoints`, for a caller that did
    /// SET_INTERFACE and `usb_alloc_streams` itself: `qdepth` tags (the
    /// streams granted, or [`USB2_QDEPTH`] without streams), of which
    /// `qdepth - 2` (at most `N`) take commands; the binding runs.
    /// [`Unsupported::QueueDepth`] below 3.
    pub fn set_queue<H: Diag>(&mut self, hal: &H, qdepth: u16, use_streams: bool) -> Result<()> {
        self.apply_queue(qdepth, use_streams)?;
        lifecycle::enter(hal, &mut self.state, State::Running);
        Ok(())
    }

    /// Linux `uas_switch_interface` + `uas_configure_endpoints`:
    /// SET_INTERFACE to the UAS altsetting, then below SuperSpeed 32 tags
    /// without streams, at SuperSpeed `usb_alloc_streams` on the status,
    /// data-in and data-out pipes for `MAX_CMNDS` (the count the host
    /// grants is the queue depth). A host that refuses streams yields
    /// [`Unsupported::Streams`] (the caller falls back to Bulk-Only, see
    /// [`bind`]); fewer than 3 streams leave no usable tag
    /// ([`Unsupported::QueueDepth`]).
    pub async fn configure_endpoints<
        HC: HostController,
        H: Sleep + Barrier + Diag,
        const I: usize,
        const E: usize,
    >(
        &mut self,
        host: &mut HC,
        hal: &H,
        usb: &usb::Config,
        dev: &Device,
        config: &Configuration<I, E>,
        current_alts: &mut [u8; 32],
    ) -> Result<()> {
        set_interface(
            host,
            hal,
            usb,
            dev,
            config,
            current_alts,
            self.intf.interface,
            self.intf.alt,
        )
        .await
        .map_err(error::usb)?;
        let q = if self.speed_super {
            let n = host
                .alloc_streams(
                    hal,
                    self.dev,
                    &self.intf.pipes.stream_endpoints(),
                    MAX_CMNDS,
                    self.cfg.timeouts.ctrl,
                )
                .await
                .map_err(|e| match e {
                    TransferError::Unsupported => Unsupported::Streams.into(),
                    e => transfer(Wait::AllocStreams, e),
                })?;
            self.use_streams = true;
            n
        } else {
            self.use_streams = false;
            USB2_QDEPTH
        };
        if let Err(e) = self.apply_queue(q, self.use_streams) {
            log!(hal, Warn, "only {q} streams, need at least 3");
            if self.use_streams {
                let r = host
                    .free_streams(
                        hal,
                        self.dev,
                        &self.intf.pipes.stream_endpoints(),
                        self.cfg.timeouts.ctrl,
                    )
                    .await;
                hw::ignore(hal, Wait::FreeStreams, r);
            }
            self.use_streams = false;
            return Err(e);
        }
        lifecycle::enter(hal, &mut self.state, State::Running);
        log!(
            hal,
            Info,
            "interface {} alt {}: {} tags{}",
            self.intf.interface,
            self.intf.alt,
            self.cap,
            if self.use_streams {
                " on streams"
            } else {
                " (USB 2, no streams)"
            }
        );
        Ok(())
    }

    /// Submit `req`, wait for it under `Timeouts::command`, recovering
    /// along the way (unlinking data after an error status, clearing a
    /// halted pipe), and return its result. On timeout the command is
    /// aborted ([`abort_task`](Self::abort_task), Linux's error handler)
    /// and [`Error::Timeout`] returned. Needs an otherwise idle tag table.
    pub async fn command<HC: HostController, H: Sleep + Barrier + Diag, D: DmaBuffer>(
        &mut self,
        host: &mut HC,
        hal: &H,
        usb: &usb::Config,
        dev: &Device,
        iobuf: &mut D,
        req: &Request,
    ) -> Result<Finished> {
        if !self.is_idle() {
            return Err(Invalid::CommandsInFlight.into());
        }
        if iobuf.len() < Self::IOBUF_SIZE {
            return Err(Invalid::BufferTooSmall {
                need: Self::IOBUF_SIZE,
                have: iobuf.len(),
            }
            .into());
        }
        let tag = match self.submit(host, hal, iobuf, req)? {
            Submitted::Done(f) => return Ok(f),
            Submitted::Queued(t) => t,
        };
        let bound = self.cfg.timeouts.command;
        let until = hal.now() + bound.limit;
        loop {
            let mut mine = None;
            let left = bound.with_limit(until.since(hal.now()));
            let r = wait::until(hal, Wait::Command, left, || {
                self.poll(host, hal, iobuf, |f| {
                    if f.tag == tag {
                        mine = Some(f);
                    }
                });
                (mine.is_some() || self.needs_recovery()).then_some(())
            })
            .await;
            if let Some(f) = mine {
                if self.halted != 0 {
                    self.recover(host, hal, usb, dev, iobuf, |_| {}).await?;
                }
                return Ok(f);
            }
            if r.is_ok() {
                let mut got = None;
                self.recover(host, hal, usb, dev, iobuf, |f| {
                    if f.tag == tag {
                        got = Some(f);
                    }
                })
                .await?;
                if let Some(f) = got {
                    return Ok(f);
                }
                continue;
            }
            // Timed out: Linux's SCSI error handler calls uas_eh_abort_handler.
            log!(hal, Warn, "tag {tag} timed out, aborting");
            if let Err(e) = self
                .abort_task(host, hal, usb, dev, iobuf, tag, |_| {})
                .await
                && is_gone(&e)
            {
                return Err(e);
            }
            return Err(Error::Timeout {
                waiting_for: Wait::Command,
                timeout: Timeout::new(bound.limit),
            });
        }
    }

    /// Unlink the data transfers of commands that ended with an error or
    /// were aborted, one transfer each (`usb_unlink_urb`), reap what
    /// completed meanwhile, and pass commands that finish to `f`.
    async fn unlink_marked<HC: HostController, H: Sleep + Barrier + Diag, D: DmaBuffer>(
        &mut self,
        host: &mut HC,
        hal: &H,
        iobuf: &mut D,
        f: &mut impl FnMut(Finished),
    ) -> Result<()> {
        for i in 0..usize::from(self.cap) {
            let e = self.entries[i];
            let due = e.cmd.data == DataPhase::Unlink
                || (e.cmd.phase == CmdPhase::Aborted && e.cmd.data.with_host());
            if !e.live || !due {
                continue;
            }
            let Some((_, din)) = e.segment() else {
                continue;
            };
            let tag = i as u16 + 1;
            let (ep, kind) = if din {
                (self.intf.pipes.data_in.address, Kind::DataIn)
            } else {
                (self.intf.pipes.data_out.address, Kind::DataOut)
            };
            let gone = host
                .cancel_transfer(hal, self.dev, ep, token(kind, tag), self.cfg.timeouts.ctrl)
                .await
                .map_err(|e| transfer(Wait::Cancel, e))?;
            if gone {
                // Never reported: no data moved (`uas_data_cmplt` with
                // -ECONNRESET sets the whole length as residue).
                let e = &mut self.entries[i];
                e.cmd.data = DataPhase::Idle;
                e.result.transferred = 0;
                e.result.residue = e.segment().map_or(0, |(s, _)| s.len);
            }
            // Otherwise it completed first: its completion is queued.
        }
        // Completions that made it out before the unlink are real.
        self.poll(host, hal, iobuf, &mut *f);
        self.unlink = self
            .entries
            .iter()
            .any(|e| e.live && e.cmd.data == DataPhase::Unlink);
        for i in 0..usize::from(self.cap) {
            if let Some(fin) = self.try_complete(i) {
                f(fin);
            }
        }
        Ok(())
    }

    /// The control-path half of the data path: unlink data transfers of
    /// commands that ended with an error ("cancel data transfers on
    /// error"), then clear halted pipes under the halt rule (after a
    /// Stall CLEAR_FEATURE(ENDPOINT_HALT) and the host endpoint reset,
    /// after a transaction error or babble the host reset alone; Linux
    /// escalates to a device reset instead), and retry the work list.
    /// Commands that finish go to `f`.
    pub async fn recover<HC: HostController, H: Sleep + Barrier + Diag, D: DmaBuffer>(
        &mut self,
        host: &mut HC,
        hal: &H,
        usb: &usb::Config,
        dev: &Device,
        iobuf: &mut D,
        mut f: impl FnMut(Finished),
    ) -> Result<()> {
        if self.unlink {
            self.unlink_marked(host, hal, iobuf, &mut f).await?;
        }
        while self.halted != 0 {
            let p = PipeId::ALL[self.halted.trailing_zeros() as usize];
            let bit = 1 << p.index();
            self.halted &= !bit;
            let ep = self.intf.pipes.get(p).address;
            if self.stalled & bit != 0 {
                self.stalled &= !bit;
                log!(hal, Info, "clearing halt on {p:?} pipe");
                clear_halt(host, hal, usb, dev, ep)
                    .await
                    .map_err(error::usb)?;
            } else {
                host.reset_endpoint(hal, self.dev, ep, self.cfg.timeouts.ctrl)
                    .await
                    .map_err(|e| transfer(Wait::ResetEndpoint, e))?;
            }
        }
        self.do_work(host, hal, iobuf);
        Ok(())
    }

    /// Send a Task Management IU and wait under `Timeouts::tmf` for its
    /// Response IU, passing any command that finishes meanwhile to `f`.
    /// One TMF at a time (it uses the reserved tag
    /// [`tmf_tag`](Self::tmf_tag)); [`BUSY`] if one
    /// is pending.
    #[allow(clippy::too_many_arguments)]
    pub async fn task_management<HC: HostController, H: Sleep + Barrier + Diag, D: DmaBuffer>(
        &mut self,
        host: &mut HC,
        hal: &H,
        iobuf: &mut D,
        function: TmFunction,
        lun: Lun,
        task_tag: u16,
        mut f: impl FnMut(Finished),
    ) -> Result<ResponseCode> {
        if self.state != State::Running {
            return Err(Invalid::NotConfigured.into());
        }
        if self.tmf.cmd_inflight || self.tmf.expect {
            return Err(BUSY);
        }
        let tag = self.tmf_tag();
        let iu = TaskManagementIu {
            tag,
            function,
            task_tag,
            lun,
        };
        let off = N * SLOT;
        iobuf.write_bytes(off, &iu.to_bytes());
        iobuf.sync_for_device(off, TaskManagementIu::SIZE);
        self.tmf.response = None;
        self.tmf.failed = None;
        self.tmf.expect = true;
        self.awaiting += 1;
        let r = self.submit_status_read(host, hal, iobuf, tag);
        if let Err(e) = r {
            self.tmf.expect = false;
            self.awaiting -= 1;
            return Err(transfer(Wait::TaskManagement, e));
        }
        let seg = Segment::new(iobuf.bus_addr_at(off), TaskManagementIu::SIZE as u32);
        if let Err(e) = self.host_xfer(
            host,
            hal,
            self.intf.pipes.command.address,
            seg,
            token(Kind::TaskManagement, tag),
            0,
        ) {
            self.tmf.expect = false;
            self.awaiting -= 1;
            return Err(transfer(Wait::TaskManagement, e));
        }
        self.tmf.cmd_inflight = true;
        let r = wait::until(hal, Wait::TaskManagement, self.cfg.timeouts.tmf, || {
            self.poll(host, hal, iobuf, &mut f);
            if let Some(e) = self.tmf.failed {
                return Some(Err(transfer(Wait::TaskManagement, e)));
            }
            self.tmf.response.map(Ok)
        })
        .await;
        if r.is_err() && self.tmf.expect {
            self.tmf.expect = false;
            self.awaiting = self.awaiting.saturating_sub(1);
        }
        r?
    }

    /// Abort `tag`: ABORT TASK on the command pipe (UAS 6.2.6), then
    /// what Linux's `uas_eh_abort_handler` does locally whatever the
    /// device answered: mark it aborted, unlink its data transfer, drop
    /// it from the table, and never report it. Its status read stays
    /// posted, as Linux's does. Returns the device's answer (or the TMF's
    /// error).
    #[allow(clippy::too_many_arguments)]
    pub async fn abort_task<HC: HostController, H: Sleep + Barrier + Diag, D: DmaBuffer>(
        &mut self,
        host: &mut HC,
        hal: &H,
        usb: &usb::Config,
        dev: &Device,
        iobuf: &mut D,
        tag: u16,
        mut f: impl FnMut(Finished),
    ) -> Result<ResponseCode> {
        let Some(e) = self.entry(tag).filter(|e| e.live).copied() else {
            return Err(Invalid::Tag(tag).into());
        };
        let rc = self
            .task_management(host, hal, iobuf, TmFunction::AbortTask, e.lun, tag, &mut f)
            .await;
        if let Err(err) = rc
            && is_gone(&err)
        {
            return Err(err);
        }
        // The command may have finished while the TMF was out.
        if self.entry(tag).is_some_and(|e| e.live) {
            self.local_abort(host, hal, usb, dev, iobuf, Target::Tag(tag), None, &mut f)
                .await?;
        }
        rc
    }

    /// The `uas_eh_abort_handler` part: mark the commands `target`
    /// selects aborted, unlink their data transfers, drop them from the
    /// table, and report them with `report` (Linux reports an aborted
    /// command through the error handler, not the transport).
    #[allow(clippy::too_many_arguments)]
    async fn local_abort<HC: HostController, H: Sleep + Barrier + Diag, D: DmaBuffer>(
        &mut self,
        host: &mut HC,
        hal: &H,
        usb: &usb::Config,
        dev: &Device,
        iobuf: &mut D,
        target: Target,
        report: Option<HostByte>,
        f: &mut impl FnMut(Finished),
    ) -> Result<()> {
        let mut unlink = false;
        for i in 0..usize::from(self.cap) {
            let e = &self.entries[i];
            let hit = e.live
                && match target {
                    Target::Tag(t) => usize::from(t) == i + 1,
                    Target::Lun(l) => e.lun == l,
                };
            if !hit {
                continue;
            }
            self.end(i, CmdPhase::Aborted);
            let c = &mut self.entries[i].cmd;
            if c.data == DataPhase::Submit {
                c.data = DataPhase::Idle;
            }
            unlink |= c.data.with_host();
        }
        if unlink {
            self.unlink_marked(host, hal, iobuf, f).await?;
        }
        for i in 0..usize::from(self.cap) {
            if self.entries[i].live && self.entries[i].cmd.phase == CmdPhase::Aborted {
                let r = self.entries[i].result;
                self.release(i);
                if let Some(h) = report {
                    f(Finished { host: h, ..r });
                }
            }
        }
        if self.halted != 0 {
            self.recover(host, hal, usb, dev, iobuf, &mut *f).await?;
        }
        Ok(())
    }

    /// LOGICAL UNIT RESET for `lun` (UAS 6.2.6, the SCSI error handler's
    /// device reset step). When the device reports it done, every
    /// command for that LUN is dropped by the device: they are finished
    /// here with [`HostByte::Reset`] and passed to `f`.
    #[allow(clippy::too_many_arguments)]
    pub async fn logical_unit_reset<HC: HostController, H: Sleep + Barrier + Diag, D: DmaBuffer>(
        &mut self,
        host: &mut HC,
        hal: &H,
        usb: &usb::Config,
        dev: &Device,
        iobuf: &mut D,
        lun: Lun,
        mut f: impl FnMut(Finished),
    ) -> Result<ResponseCode> {
        let rc = self
            .task_management(
                host,
                hal,
                iobuf,
                TmFunction::LogicalUnitReset,
                lun,
                0,
                &mut f,
            )
            .await?;
        if rc.tmf_done() {
            self.local_abort(
                host,
                hal,
                usb,
                dev,
                iobuf,
                Target::Lun(lun),
                Some(HostByte::Reset),
                &mut f,
            )
            .await?;
        }
        Ok(rc)
    }

    /// Linux `uas_zap_pending`: finish every command in the table with
    /// `host` (the caller has cancelled the pipes) and forget every
    /// posted read.
    pub fn zap_pending(&mut self, host: HostByte, mut f: impl FnMut(Finished)) {
        for e in &mut self.entries {
            e.status_busy = false;
            if !e.live {
                continue;
            }
            let aborted = e.cmd.phase == CmdPhase::Aborted;
            let r = Finished { host, ..e.result };
            *e = Entry::EMPTY;
            if !aborted {
                f(r);
            }
        }
        self.tmf.status_busy = false;
        self.tmf.cmd_inflight = false;
        self.tmf.expect = false;
        self.awaiting = 0;
        self.reads_out = 0;
        self.work = false;
        self.unlink = false;
    }

    /// Cancel all four pipes (`usb_kill_anchored_urbs` ×3), ignoring a
    /// host that is already gone.
    async fn kill_all<HC: HostController, H: Sleep + Barrier + Diag>(
        &mut self,
        host: &mut HC,
        hal: &H,
    ) -> Result<()> {
        for a in self.intf.pipes.addresses() {
            match host.cancel(hal, self.dev, a, self.cfg.timeouts.ctrl).await {
                Ok(()) | Err(TransferError::Disconnected | TransferError::ControllerGone) => {}
                Err(e) => return Err(transfer(Wait::Cancel, e)),
            }
        }
        Ok(())
    }

    /// Release the streams (`uas_free_streams`), ignoring a gone device.
    async fn free_streams<HC: HostController, H: Sleep + Barrier + Diag>(
        &mut self,
        host: &mut HC,
        hal: &H,
    ) -> Result<()> {
        if !self.use_streams {
            return Ok(());
        }
        self.use_streams = false;
        match host
            .free_streams(
                hal,
                self.dev,
                &self.intf.pipes.stream_endpoints(),
                self.cfg.timeouts.ctrl,
            )
            .await
        {
            Ok(()) | Err(TransferError::Disconnected | TransferError::ControllerGone) => Ok(()),
            Err(e) => Err(transfer(Wait::FreeStreams, e)),
        }
    }

    /// The first half of Linux `uas_eh_host_reset_handler` and
    /// `uas_pre_reset`: block new commands, kill every transfer, finish
    /// everything pending with [`HostByte::Reset`] (to `f`) and free the
    /// streams. The caller then resets the device (`usb_reset_device`:
    /// `usb::enumerate::port_init` with `existing`) and calls
    /// [`post_reset`](Self::post_reset).
    pub async fn prepare_reset<HC: HostController, H: Sleep + Barrier + Diag>(
        &mut self,
        host: &mut HC,
        hal: &H,
        f: impl FnMut(Finished),
    ) -> Result<()> {
        lifecycle::enter(hal, &mut self.state, State::Resetting);
        self.kill_all(host, hal).await?;
        self.zap_pending(HostByte::Reset, f);
        self.halted = 0;
        self.stalled = 0;
        self.free_streams(host, hal).await
    }

    /// Linux `uas_post_reset`: configure the endpoints again (SET_INTERFACE,
    /// streams) and take commands. A failure leaves the binding
    /// [`State::Failed`].
    pub async fn post_reset<
        HC: HostController,
        H: Sleep + Barrier + Diag,
        const I: usize,
        const E: usize,
    >(
        &mut self,
        host: &mut HC,
        hal: &H,
        usb: &usb::Config,
        dev: &Device,
        config: &Configuration<I, E>,
        current_alts: &mut [u8; 32],
    ) -> Result<()> {
        self.dev = dev.handle;
        let r = self
            .configure_endpoints(host, hal, usb, dev, config, current_alts)
            .await;
        if let Err(e) = r {
            log!(hal, Error, "alloc streams error {e} after reset");
            lifecycle::enter(hal, &mut self.state, State::Failed);
        }
        r
    }

    /// Linux `uas_wait_for_pending_cmnds`: keep servicing the table until
    /// it is empty, for at most `Timeouts::drain`; finished commands go
    /// to `f`.
    pub async fn drain<HC: HostController, H: Sleep + Barrier + Diag, D: DmaBuffer>(
        &mut self,
        host: &mut HC,
        hal: &H,
        usb: &usb::Config,
        dev: &Device,
        iobuf: &mut D,
        mut f: impl FnMut(Finished),
    ) -> Result<()> {
        let bound = self.cfg.timeouts.drain;
        let until = hal.now() + bound.limit;
        loop {
            let left = bound.with_limit(until.since(hal.now()));
            let r = wait::until(hal, Wait::Drain, left, || {
                self.poll(host, hal, iobuf, &mut f);
                (self.is_idle() || self.needs_recovery()).then_some(())
            })
            .await;
            if r.is_err() {
                return Err(Error::Timeout {
                    waiting_for: Wait::Drain,
                    timeout: Timeout::new(bound.limit),
                });
            }
            if self.is_idle() {
                return Ok(());
            }
            self.recover(host, hal, usb, dev, iobuf, &mut f).await?;
        }
    }

    /// Linux `uas_disconnect`: refuse new commands, kill every transfer,
    /// finish everything pending with [`HostByte::NoConnect`] (to `f`) and
    /// free the streams. Errors from a host that already lost the device
    /// are ignored.
    pub async fn disconnect<HC: HostController, H: Sleep + Barrier + Diag>(
        &mut self,
        host: &mut HC,
        hal: &H,
        f: impl FnMut(Finished),
    ) {
        lifecycle::enter(hal, &mut self.state, State::Stopped);
        let r = self.kill_all(host, hal).await;
        hw::ignore(hal, Wait::Cancel, r);
        self.zap_pending(HostByte::NoConnect, f);
        let r = self.free_streams(host, hal).await;
        hw::ignore(hal, Wait::FreeStreams, r);
    }

    /// Unbind with the device still present (`uas_shutdown`, and the
    /// `set_alt0` path of `uas_probe`): drain, free the streams and put
    /// the interface back on altsetting 0 (Bulk-Only), "as some BIOS-es
    /// hang on reboot when the device is still in uas mode".
    #[allow(clippy::too_many_arguments)]
    pub async fn unbind<
        HC: HostController,
        H: Sleep + Barrier + Diag,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
    >(
        &mut self,
        host: &mut HC,
        hal: &H,
        usb: &usb::Config,
        dev: &Device,
        iobuf: &mut D,
        config: &Configuration<I, E>,
        current_alts: &mut [u8; 32],
    ) -> Result<()> {
        if !self.is_idle() {
            // linux: uas_shutdown() ignores uas_wait_for_pending_cmnds()
            let r = self.drain(host, hal, usb, dev, iobuf, |_| {}).await;
            hw::ignore(hal, Wait::Drain, r);
            self.kill_all(host, hal).await?;
            self.zap_pending(HostByte::NoConnect, |_| {});
        }
        lifecycle::enter(hal, &mut self.state, State::Stopped);
        self.free_streams(host, hal).await?;
        set_interface(
            host,
            hal,
            usb,
            dev,
            config,
            current_alts,
            self.intf.interface,
            0,
        )
        .await
        .map_err(error::usb)?;
        Ok(())
    }
}

/// `uas_probe` (and `storage_probe` when UAS declines): decide with
/// [`detect::detect`] (the class descriptors come from
/// [`Configuration::raw`]), then switch to the UAS altsetting and set up
/// streams. A SuperSpeed device whose host refuses streams goes back to
/// altsetting 0 and is bound Bulk-Only (Linux decides this up front from
/// `hcd->can_do_streams`; the host trait reports it when asked).
/// `strings` are `udev->manufacturer` and `udev->product` if read.
#[allow(clippy::too_many_arguments)]
pub async fn bind<
    HC: HostController,
    H: Sleep + Barrier + Diag,
    const N: usize,
    const I: usize,
    const E: usize,
>(
    host: &mut HC,
    hal: &H,
    usb: &usb::Config,
    dev: &Device,
    config: &Configuration<I, E>,
    current_alts: &mut [u8; 32],
    cfg: Config,
    strings: (Option<&str>, Option<&str>),
) -> Result<Bound<N>> {
    let mut info = DeviceInfo::of(dev, config);
    info.manufacturer = strings.0;
    info.product_name = strings.1;
    let bot = |why| {
        BulkOnly::probe(config)
            .map(|b| Bound::BulkOnly(b, why))
            .ok_or(Error::Unsupported(Unsupported::Declined(Some(why))))
    };
    match detect::detect(config, &info, cfg.flags, cfg.fixed_order_fallback, true) {
        Detection::Uas(intf, flags) => {
            let mut uas = Uas::<N>::new(dev, intf, Config { flags, ..cfg });
            match uas
                .configure_endpoints(host, hal, usb, dev, config, current_alts)
                .await
            {
                Ok(()) => Ok(Bound::Uas(uas)),
                Err(e) if is_gone(&e) => Err(e),
                Err(e) => {
                    log!(hal, Warn, "setup failed ({e}), back to altsetting 0");
                    set_interface(host, hal, usb, dev, config, current_alts, intf.interface, 0)
                        .await
                        .map_err(error::usb)?;
                    if matches!(e, Error::Unsupported(_)) {
                        bot(detect::Decline::NoStreams)
                    } else {
                        Err(e)
                    }
                }
            }
        }
        Detection::BulkOnly { why, .. } => bot(why),
        Detection::None(why) => Err(Unsupported::Declined(why).into()),
    }
}

impl<const N: usize> Uas<N> {
    /// The 8-byte view of a sense-carrying finished command for logs:
    /// sense key, ASC, ASCQ.
    #[must_use]
    pub fn sense_triplet(f: &Finished) -> Option<(u8, u8, u8)> {
        f.sense.map(|s| (s.sense_key.raw(), s.asc, s.ascq))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::future::{Future, ready};
    use core::time::Duration;
    use hw::dma::HostDma;
    use hw::{ArrayMmio, BusAddr, NopHal};
    use std::vec::Vec;
    use usb::host::{EndpointInfo, HubInfo, PortOp, Topology};
    use usb::wire::ch9::{SetupPacket, Speed};
    use usb::wire::hub::{PortChange, PortStatus};

    use crate::detect::{Pipe, PipeSource, Pipes};
    use crate::wire::SenseIu;

    type Dma = HostDma<Vec<u8>>;
    type Nop = NopHal<ArrayMmio<4>, Dma>;

    /// Records every submit as (endpoint, token, stream); fails the
    /// submits whose index is in `fail` with `error`.
    #[derive(Default)]
    struct Rec {
        log: Vec<(u8, u32, u16)>,
        n: usize,
        fail: Vec<usize>,
        error: Option<TransferError>,
    }

    impl Rec {
        fn take(&mut self, x: Transfer, stream: u16) -> core::result::Result<(), TransferError> {
            let i = self.n;
            self.n += 1;
            if self.fail.contains(&i) {
                return Err(self.error.unwrap_or(TransferError::Busy));
            }
            self.log.push((x.endpoint, x.token, stream));
            Ok(())
        }
    }

    macro_rules! ok {
        ($($name:ident($($a:ty),*) -> $t:ty = $v:expr;)*) => {$(
            fn $name<H: hw::Sleep + hw::Barrier + hw::Diag>(&mut self, _: &H, $(_: $a),*) -> impl Future<Output = core::result::Result<$t, TransferError>> {
                ready(Ok($v))
            }
        )*};
    }

    impl HostController for Rec {
        fn root_ports(&self) -> u8 {
            0
        }
        fn root_port_is_usb3(&self, _: u8) -> bool {
            false
        }
        fn root_port_status(&self, _: u8) -> Option<(PortStatus, PortChange)> {
            None
        }
        fn root_port_op(&mut self, _: u8, _: PortOp) -> core::result::Result<(), TransferError> {
            Ok(())
        }
        ok! {
            enable_device(Topology, Speed, Duration) -> DeviceHandle = DeviceHandle(1);
            address_device_bsr(DeviceHandle, Duration) -> () = ();
            address_device(DeviceHandle, Duration) -> u8 = 1;
            set_ep0_max_packet(DeviceHandle, u16, Duration) -> () = ();
            control(DeviceHandle, SetupPacket, Option<Segment>, Duration) -> u32 = 0;
            configure_endpoints(DeviceHandle, &[EndpointInfo], Duration) -> () = ();
            update_hub_device(DeviceHandle, HubInfo, Duration) -> () = ();
            reset_device(DeviceHandle, Duration) -> () = ();
            disable_device(DeviceHandle, Duration) -> () = ();
            reset_endpoint(DeviceHandle, u8, Duration) -> () = ();
            cancel(DeviceHandle, u8, Duration) -> () = ();
        }
        fn submit<H: hw::Barrier>(
            &mut self,
            _: &H,
            _: DeviceHandle,
            x: Transfer,
        ) -> core::result::Result<(), TransferError> {
            self.take(x, 0)
        }
        fn submit_stream<H: hw::Barrier>(
            &mut self,
            _: &H,
            _: DeviceHandle,
            x: Transfer,
            s: u16,
        ) -> core::result::Result<(), TransferError> {
            self.take(x, s)
        }
        fn poll<H: hw::Barrier>(&mut self, _: &H) -> usb::Polled {
            usb::Polled::Idle
        }
        fn take_completion(&mut self, _: DeviceHandle, _: u8) -> Option<Completion> {
            None
        }
        fn take_any_completion(&mut self) -> Option<Completion> {
            None
        }
        fn take_port_changes(&mut self) -> u64 {
            0
        }
    }

    fn uas(streams: bool) -> (Uas<4>, Dma) {
        let p = |a| Pipe {
            address: a,
            max_streams: 0,
        };
        let intf = UasInterface {
            interface: 0,
            alt: 1,
            pipes: Pipes {
                command: p(0x01),
                status: p(0x82),
                data_in: p(0x83),
                data_out: p(0x04),
            },
            source: PipeSource::Descriptors,
        };
        let mut u = Uas::<4>::from_parts(DeviceHandle(1), streams, intf, Config::LINUX);
        u.set_queue(
            &Nop::new(),
            if streams { 256 } else { USB2_QDEPTH },
            streams,
        )
        .unwrap();
        (
            u,
            HostDma::new(std::vec![0u8; Uas::<4>::IOBUF_SIZE], BusAddr(0x1000)),
        )
    }

    fn read() -> Request {
        Request::new(
            0,
            &scsi::Command::read10(0, 1, false, 512),
            Segment::new(BusAddr(0x9000), 512),
        )
    }

    fn done(kind: Kind, ep: u8, index: u16, n: u32) -> Completion {
        Completion {
            device: DeviceHandle(1),
            endpoint: ep,
            token: token(kind, index),
            transferred: n,
            status: Ok(()),
        }
    }

    #[test]
    fn layout() {
        assert_eq!(SLOT, 144);
        assert_eq!(Uas::<32>::IOBUF_SIZE, 33 * 144);
    }

    #[test]
    fn set_queue_follows_can_queue() {
        let (mut u, _) = uas(true);
        assert_eq!((u.qdepth(), u.can_queue(), u.tmf_tag()), (256, 4, 5));
        assert_eq!(
            u.set_queue(&Nop::new(), 2, true),
            Err(Unsupported::QueueDepth(2).into())
        );
        u.set_queue(&Nop::new(), 5, true).unwrap();
        assert_eq!(u.can_queue(), 3);
    }

    #[test]
    fn submit_order_is_status_data_command() {
        let hal = Nop::new();
        let (mut u, mut io) = uas(true);
        let mut h = Rec::default();
        assert_eq!(
            u.submit(&mut h, &hal, &mut io, &read()),
            Ok(Submitted::Queued(1))
        );
        assert_eq!(
            h.log,
            std::vec![
                (0x82, token(Kind::Status, 0), 1),
                (0x83, token(Kind::DataIn, 1), 1),
                (0x01, token(Kind::Command, 1), 0),
            ]
        );
        let c = u.cmd(1).unwrap();
        assert_eq!((c.phase, c.data), (CmdPhase::Issued, DataPhase::InFlight));
        assert!(c.pending().is_empty() && c.command_urb);
        // The Command IU is in slot 0.
        let mut b = [0u8; 32];
        io.read_bytes(0, &mut b);
        assert_eq!((b[0], b[3], b[16]), (1, 1, 0x28));
        // Without streams: status read and Command IU only.
        let (mut u, mut io) = uas(false);
        let mut h = Rec::default();
        u.submit(&mut h, &hal, &mut io, &read()).unwrap();
        assert_eq!(
            h.log.iter().map(|l| l.0).collect::<Vec<_>>(),
            std::vec![0x82, 0x01]
        );
        assert!(h.log.iter().all(|l| l.2 == 0));
    }

    #[test]
    fn busy_before_anything_frees_the_tag_and_later_failures_go_to_work() {
        let hal = Nop::new();
        let (mut u, mut io) = uas(true);
        let mut h = Rec {
            fail: std::vec![0],
            ..Rec::default()
        };
        assert_eq!(u.submit(&mut h, &hal, &mut io, &read()), Err(BUSY));
        assert!(u.is_idle());
        // The Command IU (4th submit) fails: queued, in the work list.
        let mut h = Rec {
            fail: std::vec![2],
            ..Rec::default()
        };
        assert_eq!(
            u.submit(&mut h, &hal, &mut io, &read()),
            Ok(Submitted::Queued(1))
        );
        assert!(u.has_work());
        assert!(u.cmd(1).unwrap().retry);
        assert_eq!(
            u.cmd(1).unwrap().pending().collect::<Vec<_>>(),
            [Action::Command]
        );
        u.do_work(&mut h, &hal, &mut io);
        assert!(!u.has_work());
        assert_eq!(h.log.last().unwrap().0, 0x01);
        // A gone device with nothing in flight: DID_NO_CONNECT at once.
        let (mut u, mut io) = uas(true);
        let mut h = Rec {
            fail: std::vec![0],
            error: Some(TransferError::Disconnected),
            ..Rec::default()
        };
        let r = u.submit(&mut h, &hal, &mut io, &read()).unwrap();
        assert!(matches!(r, Submitted::Done(f) if f.host == HostByte::NoConnect));
    }

    #[test]
    fn completions_in_any_order_finish_once() {
        let hal = Nop::new();
        let mut h = Rec::default();
        // Status before data before command: still one Finished, after all three.
        let (mut u, mut io) = uas(true);
        u.submit(&mut h, &hal, &mut io, &read()).unwrap();
        let good = SenseIu {
            tag: 1,
            status_qualifier: 0,
            status: 0,
            length: 0,
        }
        .header();
        io.write_bytes(STATUS_OFF, &good);
        assert!(
            u.on_completion(&mut h, &hal, &mut io, &done(Kind::Status, 0x82, 0, 16))
                .is_none()
        );
        assert!(
            u.on_completion(&mut h, &hal, &mut io, &done(Kind::DataIn, 0x83, 1, 500))
                .is_none()
        );
        let f = u
            .on_completion(&mut h, &hal, &mut io, &done(Kind::Command, 0x01, 1, 32))
            .unwrap();
        assert_eq!((f.tag, f.transferred, f.residue), (1, 500, 12));
        assert!(u.is_idle());
        // A second copy of any of them is counted, not acted on.
        assert!(
            u.on_completion(&mut h, &hal, &mut io, &done(Kind::DataIn, 0x83, 1, 500))
                .is_none()
        );
        assert_eq!(u.stats.unexpected, 1);
        // Foreign tokens and devices are ignored.
        let mut c = done(Kind::DataIn, 0x83, 1, 0);
        c.token = 7;
        assert!(u.on_completion(&mut h, &hal, &mut io, &c).is_none());
        c = done(Kind::DataIn, 0x83, 1, 0);
        c.device = DeviceHandle(2);
        assert!(u.on_completion(&mut h, &hal, &mut io, &c).is_none());
    }

    /// Drive one READ through its three completions in `order` with
    /// success bits `ok`, the status slot holding `header` and status
    /// transfer length `sn`. Returns how many `Finished` came out.
    fn drive(
        streams_on: bool,
        order: [u8; 3],
        ok: u8,
        header: [u8; 16],
        sn: u32,
        dn: u32,
    ) -> (usize, Uas<4>) {
        let hal = Nop::new();
        let mut h = Rec::default();
        let (mut u, mut io) = uas(streams_on);
        let _ = streams_on;
        u.submit(&mut h, &hal, &mut io, &read()).unwrap();
        io.write_bytes(STATUS_OFF, &header);
        let mut n = 0;
        for (j, k) in order.into_iter().enumerate() {
            let (kind, ep, index, len) = match k {
                0 => (Kind::Command, 0x01, 1, 32),
                1 => (Kind::DataIn, 0x83, 1, dn),
                _ => (Kind::Status, 0x82, 0, sn),
            };
            let mut c = done(kind, ep, index, len);
            if ok & (1 << j) == 0 {
                c.status = Err(TransferError::Stall);
            }
            if let Some(f) = u.on_completion(&mut h, &hal, &mut io, &c) {
                assert_eq!(f.tag, 1);
                assert!(f.residue <= 512 && f.transferred <= 512);
                n += 1;
            }
        }
        assert!(n <= 1);
        if n == 1 {
            assert!(u.is_idle());
        }
        (n, u)
    }

    /// Every order of the three completions, every success/stall mix, and
    /// every status IU kind for tag 1 (GOOD, CHECK CONDITION, Response
    /// SUCCEEDED/other, Read Ready, bogus): at most one `Finished`; when
    /// all succeed and the IU is final, exactly one unless data must be
    /// unlinked first.
    #[test]
    fn completion_orders_exhaustive() {
        let orders = [
            [0u8, 1, 2],
            [0, 2, 1],
            [1, 0, 2],
            [1, 2, 0],
            [2, 0, 1],
            [2, 1, 0],
        ];
        let headers: [[u8; 16]; 6] = [
            [3, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
            [3, 0, 0, 1, 0, 0, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0],
            [4, 0, 0, 1, 0, 0, 0, 8, 0, 0, 0, 0, 0, 0, 0, 0],
            [4, 0, 0, 1, 0, 0, 0, 10, 0, 0, 0, 0, 0, 0, 0, 0],
            [6, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
            [0x0f, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
        ];
        for order in orders {
            for ok in 0..8u8 {
                for (hi, hd) in headers.iter().enumerate() {
                    let (n, u) = drive(true, order, ok, *hd, 16, 512);
                    let final_iu = matches!(hi, 0 | 2);
                    if ok == 7 && final_iu {
                        assert_eq!(n, 1, "{order:?} {hi}");
                    }
                    if n == 0 && ok == 7 && matches!(hi, 1 | 3) {
                        // Error status before the data completed: unlink.
                        assert!(u.needs_recovery() || !u.is_idle());
                    }
                }
            }
        }
    }

    proptest::proptest! {
        #![proptest_config(proptest::prelude::ProptestConfig { cases: if cfg!(miri) { 8 } else { 2048 }, failure_persistence: None, ..proptest::prelude::ProptestConfig::default() })]
        /// Any status header bytes and lengths, any order and outcome: no
        /// panic, at most one `Finished`, tag freed when reported.
        #[test]
        fn completions_with_any_status_bytes(order in 0usize..6, ok in 0u8..8, header: [u8; 16], sn in 0u32..200, dn in 0u32..600, streams_on: bool) {
            let orders = [[0u8, 1, 2], [0, 2, 1], [1, 0, 2], [1, 2, 0], [2, 0, 1], [2, 1, 0]];
            drive(streams_on, orders[order], ok, header, sn, dn);
        }
    }

    #[test]
    fn failed_command_transfer_ends_the_command() {
        let hal = Nop::new();
        let mut h = Rec::default();
        let (mut u, mut io) = uas(true);
        u.submit(&mut h, &hal, &mut io, &read()).unwrap();
        let mut c = done(Kind::Command, 0x01, 1, 0);
        c.status = Err(TransferError::Stall);
        assert!(u.on_completion(&mut h, &hal, &mut io, &c).is_none());
        // Its data transfer must be unlinked first.
        assert!(u.needs_recovery());
        assert_eq!(u.cmd(1).unwrap().data, DataPhase::Unlink);
        assert_eq!(u.stats.cmd_errors, 1);
    }

    /// A data transfer that failed because the host controller is gone
    /// ends its command `NoConnect`, not `Error` (regression: the caller
    /// could not tell a dead host from a transient data error).
    #[test]
    fn data_lost_to_a_gone_host_is_no_connect() {
        for gone in [TransferError::ControllerGone, TransferError::Disconnected] {
            let hal = Nop::new();
            let mut h = Rec::default();
            let (mut u, mut io) = uas(true);
            u.submit(&mut h, &hal, &mut io, &read()).unwrap();
            io.write_bytes(
                STATUS_OFF,
                &[3, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
            );
            let mut data = done(Kind::DataIn, 0x83, 1, 0);
            data.status = Err(gone);
            let mut fin = None;
            for c in [
                done(Kind::Command, 0x01, 1, 32),
                data,
                done(Kind::Status, 0x82, 0, 16),
            ] {
                fin = fin.or(u.on_completion(&mut h, &hal, &mut io, &c));
            }
            assert_eq!(fin.map(|f| f.host), Some(HostByte::NoConnect), "{gone:?}");
        }
    }

    /// The control futures are `Send` when the host, buffers and hal are
    /// (D5.4): checked at compile time, never run.
    #[allow(
        dead_code,
        clippy::too_many_arguments,
        clippy::trivially_copy_pass_by_ref
    )]
    fn control_futures_are_send(
        u: &mut Uas<4>,
        host: &mut Rec,
        hal: &Nop,
        usb: &usb::Config,
        dev: &Device,
        config: &Configuration<8, 16>,
        alts: &mut [u8; 32],
        io: &mut Dma,
    ) {
        hw::testing::assert_send(&bind::<_, _, 4, 8, 16>(
            &mut *host,
            hal,
            usb,
            dev,
            config,
            &mut *alts,
            Config::LINUX,
            (None, None),
        ));
        hw::testing::assert_send(&u.command(&mut *host, hal, usb, dev, &mut *io, &read()));
        hw::testing::assert_send(&u.recover(&mut *host, hal, usb, dev, &mut *io, |_| {}));
        hw::testing::assert_send(&u.abort_task(&mut *host, hal, usb, dev, &mut *io, 1, |_| {}));
        hw::testing::assert_send(&u.disconnect(&mut *host, hal, |_| {}));
    }
}
