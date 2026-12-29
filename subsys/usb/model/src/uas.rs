//! A USB Attached SCSI disk (UAS 1.0, T10/2095-D) for `halos-usb-uas`:
//! interface 0 with a Bulk-Only altsetting 0 and a UAS altsetting 1
//! (or, like QEMU's `usb-uas`, UAS alone at altsetting 0), four bulk
//! endpoints with Pipe Usage descriptors and SuperSpeed companions
//! carrying `MaxStreams`, and a `halos-scsi-model` target behind them.
//!
//! With streams (SuperSpeed) every status and data transfer names its
//! command's tag; the disk finishes commands when their latency elapses,
//! in an order set by [`ServiceOrder`], so the host sees completions out
//! of order. Without streams (high speed) it serialises data phases with
//! Read Ready / Write Ready IUs on the status pipe.
//!
//! IUs are decoded with the driver's `wire` module; every IU the disk sends
//! is built here from the UAS tables, and every CDB is answered by the
//! shared SCSI target (`halos-scsi-model`), as in the Bulk-Only disk.

use std::collections::VecDeque;

use usb::wire::ch9::{SetupPacket, Speed};
use usb_uas::wire::iu::HostIu;
use usb_uas::wire::{CommandIu, PipeUsage, TaskManagementIu, TmFunction, class};

use scsi::Status;
use scsi_model::{ModelConfig as ScsiConfig, ScsiModel};

use crate::devices::{ClassFunction, Ctrl, Pkt};

/// In what order the disk finishes commands that arrive together.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ServiceOrder {
    /// Arrival order.
    Fifo,
    /// Later arrivals first (within windows of 8).
    Lifo,
    /// Pseudo-random, from this seed.
    Shuffle(u64),
}

/// How the disk is built.
#[derive(Debug, Clone)]
pub struct UasConfig {
    /// 512-byte blocks; LBA `n` starts filled with byte `n`.
    pub blocks: usize,
    /// `MaxStreams` of the status/data endpoints' companions (2^n
    /// streams; 0 = none).
    pub max_streams_exp: u8,
    /// Altsetting 0 is Bulk-Only and UAS is altsetting 1; `false` puts
    /// UAS alone at altsetting 0 (QEMU `usb-uas`).
    pub bot_alt: bool,
    /// Pipe Usage descriptors present; without them the endpoints use the
    /// early-firmware layout (EP1 OUT/IN command/status, EP2 IN/OUT data).
    pub pipe_usage: bool,
    /// Completion order.
    pub order: ServiceOrder,
    /// Time a command takes, in ns (scaled by the order policy).
    pub latency_ns: u64,
    /// When a data command fails, end its pending data-in transfer with
    /// a zero-length packet (otherwise it stays pending, as on most
    /// devices, and the host must cancel it).
    pub terminate_data_on_error: bool,
}

impl Default for UasConfig {
    fn default() -> Self {
        Self {
            blocks: 256,
            max_streams_exp: 8,
            bot_alt: true,
            pipe_usage: true,
            order: ServiceOrder::Fifo,
            latency_ns: 200_000,
            terminate_data_on_error: false,
        }
    }
}

/// A one-shot fault for [`UasDisk::inject`]: it applies to the next
/// command that can take it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UasFault {
    /// STALL the data-in pipe instead of sending the next read's data;
    /// the command then ends with CHECK CONDITION (ABORTED COMMAND).
    StallDataIn,
    /// End the next read's data-in with a transaction error (a CRC or
    /// timeout on the bus: the host halts its endpoint, the device does
    /// not); the command then ends with CHECK CONDITION (ABORTED COMMAND).
    TransactionErrorDataIn,
    /// Never send status for the next command.
    DropStatus,
    /// Answer the next Command IU with OVERLAPPED TAG ATTEMPTED.
    OverlappedTag,
    /// Answer the next Command IU with INVALID INFORMATION UNIT.
    InvalidIu,
    /// Send an IU with an undefined id (0x0f) instead of the next
    /// command's status (which is then lost).
    BogusIu,
}

/// The armed one-shot faults.
#[derive(Debug, Clone, Default)]
struct UasFaults {
    stall_data_in: bool,
    xact_data_in: bool,
    drop_status: bool,
    overlapped_tag: bool,
    invalid_iu: bool,
    bogus_iu: bool,
}

#[derive(Debug, Clone, PartialEq, Eq)]
enum Phase {
    DataIn(Vec<u8>),
    /// Data-out expected: `cdb` runs once its `len` bytes arrive.
    DataOut {
        cdb: Vec<u8>,
        len: usize,
    },
    Status,
}

#[derive(Debug, Clone)]
struct Task {
    tag: u16,

    phase: Phase,
    status: u8,
    sense: Option<Vec<u8>>,
    ready_at: u64,
    seq: u64,
    drop_status: bool,
    bogus: bool,
    stall_in: bool,
    xact_in: bool,
}

/// Bulk-Only state on altsetting 0.
#[derive(Debug, Clone, PartialEq, Eq)]
enum Bot {
    Command,
    DataIn(Vec<u8>),
    DataOut { cdb: Vec<u8>, len: usize },
    Status,
}

/// The UAS disk.
#[derive(Debug, Clone)]
pub struct UasDisk {
    cfg: UasConfig,
    /// Connection speed (streams at SuperSpeed).
    pub speed: Speed,
    /// The SCSI target (its store is the disk).
    pub scsi: ScsiModel,
    /// Current altsetting of interface 0.
    pub alt: u8,
    faults: UasFaults,
    /// Every Command IU taken: (tag, CDB).
    pub commands: Vec<(u16, Vec<u8>)>,
    /// Every Task Management IU: (function, task tag).
    pub tmfs: Vec<(TmFunction, u16)>,
    /// Tags in the order their Sense IUs went out.
    pub completed: Vec<u16>,
    /// Read/Write Ready IUs sent.
    pub ready_ius: u32,
    /// CBWs taken on the Bulk-Only altsetting.
    pub bot_commands: u32,
    /// Most tasks open at once.
    pub max_open: usize,
    tasks: Vec<Task>,
    responses: VecDeque<(u16, Vec<u8>)>,
    active: Option<u16>,
    arrivals: u64,
    bot: Bot,
    bot_tag: u32,
    bot_residue: u32,
    bot_status: u8,
}

const BLOCK: usize = 512;

/// What a SCSI command did.
struct Exec {
    phase: Phase,
    status: u8,
    sense: Option<Vec<u8>>,
}

impl UasDisk {
    /// A disk at `speed`.
    #[must_use]
    pub fn new(speed: Speed, cfg: UasConfig) -> Self {
        let mut scsi = ScsiModel::new(ScsiConfig {
            blocks: cfg.blocks as u64,
            block_len: BLOCK as u32,
            // The transport tests do not exercise the power-on unit
            // attention (`halos-scsi-model`'s own tests do).
            power_on_unit_attention: false,
            vendor: *b"PUREUAS ",
            product: *b"model uas disk  ",
            revision: *b"1.0 ",
            ..ScsiConfig::default()
        });
        for (i, b) in scsi.store_mut(0).chunks_mut(BLOCK).enumerate() {
            b.fill(i as u8);
        }
        Self {
            speed,
            scsi,
            alt: 0,
            faults: UasFaults::default(),
            commands: Vec::new(),
            tmfs: Vec::new(),
            completed: Vec::new(),
            ready_ius: 0,
            bot_commands: 0,
            max_open: 0,
            tasks: Vec::new(),
            responses: VecDeque::new(),
            active: None,
            arrivals: 0,
            bot: Bot::Command,
            bot_tag: 0,
            bot_residue: 0,
            bot_status: 0,
            cfg,
        }
    }

    /// How the disk was built.
    #[must_use]
    pub fn config(&self) -> &UasConfig {
        &self.cfg
    }

    /// Change the time a command takes from now on.
    pub fn set_latency_ns(&mut self, ns: u64) {
        self.cfg.latency_ns = ns;
    }

    /// Arm a one-shot fault.
    pub fn inject(&mut self, fault: UasFault) {
        let f = &mut self.faults;
        match fault {
            UasFault::StallDataIn => f.stall_data_in = true,
            UasFault::TransactionErrorDataIn => f.xact_data_in = true,
            UasFault::DropStatus => f.drop_status = true,
            UasFault::OverlappedTag => f.overlapped_tag = true,
            UasFault::InvalidIu => f.invalid_iu = true,
            UasFault::BogusIu => f.bogus_iu = true,
        }
    }

    /// The UAS altsetting number.
    #[must_use]
    pub fn uas_alt(&self) -> u8 {
        u8::from(self.cfg.bot_alt)
    }

    fn in_uas(&self) -> bool {
        self.alt == self.uas_alt()
    }

    fn streams(&self) -> bool {
        self.speed >= Speed::Super && self.cfg.max_streams_exp > 0
    }

    /// Commands open (received, status not yet sent).
    #[must_use]
    pub fn open_tasks(&self) -> usize {
        self.tasks.len()
    }

    /// UAS endpoint addresses: command, status, data-in, data-out.
    #[must_use]
    pub fn uas_endpoints(&self) -> [u8; 4] {
        if self.cfg.pipe_usage {
            [0x01, 0x82, 0x83, 0x04]
        } else {
            [0x01, 0x81, 0x82, 0x02]
        }
    }

    /// Take a CDB, for either transport: a command with data-out waits for
    /// its data ([`UasDisk::run`] then); anything else runs now.
    fn execute(&mut self, c: &[u8]) -> Exec {
        let len = self.scsi.data_out_len(c);
        if len > 0 {
            return Exec {
                phase: Phase::DataOut {
                    cdb: c.to_vec(),
                    len,
                },
                status: 0,
                sense: None,
            };
        }
        self.run(c, &[])
    }

    /// Run `cdb` on LUN 0 with `data` as its data-out phase.
    fn run(&mut self, c: &[u8], data: &[u8]) -> Exec {
        let Some(r) = self.scsi.execute(0, c, data) else {
            return Exec {
                phase: Phase::Status,
                status: Status::CheckCondition.raw(),
                sense: None,
            };
        };
        Exec {
            phase: if r.is_good() && !r.data.is_empty() {
                Phase::DataIn(r.data)
            } else {
                Phase::Status
            },
            status: r.status.raw(),
            sense: (!r.sense.is_empty()).then_some(r.sense),
        }
    }

    /// The data-out of task `i` arrived: run its command.
    fn data_out(&mut self, i: usize, cdb: &[u8], len: usize, data: &[u8]) {
        let n = data.len().min(len);
        let e = self.run(cdb, &data[..n]);
        let t = &mut self.tasks[i];
        t.phase = Phase::Status;
        t.status = e.status;
        t.sense = e.sense;
    }

    fn ready_at(&mut self, now: u64) -> (u64, u64) {
        let k = self.arrivals;
        self.arrivals += 1;
        let l = self.cfg.latency_ns;
        let w = match self.cfg.order {
            ServiceOrder::Fifo => 1,
            ServiceOrder::Lifo => 8 - (k % 8),
            ServiceOrder::Shuffle(seed) => {
                let x = seed
                    .wrapping_add(k)
                    .wrapping_mul(6_364_136_223_846_793_005)
                    .wrapping_add(1_442_695_040_888_963_407);
                1 + (x >> 33) % 8
            }
        };
        (now + l * w, k)
    }

    fn respond(&mut self, tag: u16, code: u8) {
        let t = tag.to_be_bytes();
        self.responses
            .push_back((tag, vec![0x04, 0, t[0], t[1], 0, 0, 0, code]));
    }

    fn command_iu(&mut self, c: &CommandIu, now: u64) {
        self.commands.push((c.tag, c.cdb.to_vec()));
        if std::mem::take(&mut self.faults.invalid_iu) {
            self.respond(c.tag, 0x02);
            return;
        }
        if std::mem::take(&mut self.faults.overlapped_tag)
            || self.tasks.iter().any(|t| t.tag == c.tag)
        {
            // SAM-5: an overlapped command aborts the task with that tag too.
            self.tasks.retain(|t| t.tag != c.tag);
            self.respond(c.tag, 0x0a);
            return;
        }
        if c.lun.0 != [0; 8] {
            self.respond(c.tag, 0x09);
            return;
        }
        let e = self.execute(&c.cdb);
        let (ready_at, seq) = self.ready_at(now);

        let data_in = matches!(e.phase, Phase::DataIn(_));
        self.tasks.push(Task {
            tag: c.tag,

            phase: e.phase,
            status: e.status,
            sense: e.sense,
            ready_at,
            seq,
            drop_status: std::mem::take(&mut self.faults.drop_status),
            bogus: std::mem::take(&mut self.faults.bogus_iu),
            stall_in: data_in && std::mem::take(&mut self.faults.stall_data_in),
            xact_in: data_in && std::mem::take(&mut self.faults.xact_data_in),
        });

        self.max_open = self.max_open.max(self.tasks.len());
    }

    fn tm_iu(&mut self, t: &TaskManagementIu) {
        self.tmfs.push((t.function, t.task_tag));
        let code = if t.lun.0 == [0; 8] {
            match t.function {
                TmFunction::AbortTask => {
                    self.tasks.retain(|x| x.tag != t.task_tag);
                    if self.active == Some(t.task_tag) {
                        self.active = None;
                    }
                    0x00
                }
                TmFunction::AbortTaskSet
                | TmFunction::ClearTaskSet
                | TmFunction::LogicalUnitReset => {
                    self.tasks.clear();
                    self.active = None;
                    if t.function == TmFunction::LogicalUnitReset {
                        // SPC-4: a unit attention follows a reset.
                        self.scsi.reset();
                    }
                    0x00
                }
                TmFunction::QueryTask => {
                    if self.tasks.iter().any(|x| x.tag == t.task_tag) {
                        0x08
                    } else {
                        0x00
                    }
                }
                _ => 0x04,
            }
        } else {
            0x09
        };
        self.respond(t.tag, code);
    }

    /// The Sense IU for a task that is done.
    fn sense_iu(&mut self, i: usize) -> Vec<u8> {
        let t = self.tasks.remove(i);
        self.completed.push(t.tag);
        if t.bogus {
            let tg = t.tag.to_be_bytes();
            return vec![0x0f, 0, tg[0], tg[1]];
        }
        let tg = t.tag.to_be_bytes();
        let sense = t.sense.unwrap_or_default();
        let l = (sense.len() as u16).to_be_bytes();
        let mut v = vec![
            0x03, 0, tg[0], tg[1], 0, 0, t.status, 0, 0, 0, 0, 0, 0, 0, l[0], l[1],
        ];
        v.extend_from_slice(&sense);
        v
    }

    fn fail_task(t: &mut Task, key: scsi::SenseKey, asc: u8) {
        t.phase = Phase::Status;
        t.status = Status::CheckCondition.raw();
        t.sense = Some(scsi::sense::fixed_sense(key, asc, 0).to_vec());
    }

    // Stream mode: every pipe but the command pipe names a tag.
    fn stream_transfer(&mut self, pipe: usize, stream: u16, data: &[u8], now: u64) -> Pkt {
        if let Some(i) = self.responses.iter().position(|(t, _)| *t == stream)
            && pipe == 1
        {
            let (_, v) = self.responses.remove(i).unwrap_or_default();
            return Pkt::Data(v);
        }
        let Some(i) = self.tasks.iter().position(|t| t.tag == stream) else {
            return Pkt::Nak;
        };
        let terminate = self.cfg.terminate_data_on_error;
        let t = &mut self.tasks[i];
        if t.ready_at > now {
            return Pkt::Nak;
        }
        match (pipe, &mut t.phase) {
            (1, Phase::Status) => {
                if t.drop_status {
                    return Pkt::Nak;
                }
                Pkt::Data(self.sense_iu(i))
            }
            (2, Phase::DataIn(_)) if t.stall_in || t.xact_in => {
                Self::fail_task(t, scsi::SenseKey::AbortedCommand, 0x00);
                if t.xact_in {
                    Pkt::TransactionError
                } else {
                    Pkt::Stall
                }
            }
            (2, Phase::DataIn(v)) => {
                let v = std::mem::take(v);
                t.phase = Phase::Status;
                Pkt::Data(v)
            }
            (2, Phase::Status) if terminate && t.status != 0 => Pkt::Data(Vec::new()),
            (3, Phase::DataOut { cdb, len }) => {
                let (cdb, len) = (std::mem::take(cdb), *len);
                self.data_out(i, &cdb, len, data);
                Pkt::Data(Vec::new())
            }
            _ => Pkt::Nak,
        }
    }

    // USB 2 operation: the status pipe is a queue of IUs; data phases go
    // one at a time, announced with Read/Write Ready.
    fn usb2_transfer(&mut self, pipe: usize, data: &[u8], now: u64) -> Pkt {
        match pipe {
            1 => {
                if let Some((_, v)) = self.responses.pop_front() {
                    return Pkt::Data(v);
                }
                // Earliest ready task first (ties by arrival).
                let mut order: Vec<usize> = (0..self.tasks.len())
                    .filter(|&i| self.tasks[i].ready_at <= now && !self.tasks[i].drop_status)
                    .collect();
                order.sort_by_key(|&i| (self.tasks[i].ready_at, self.tasks[i].seq));
                for i in order {
                    let t = &self.tasks[i];
                    match t.phase {
                        Phase::Status => return Pkt::Data(self.sense_iu(i)),
                        Phase::DataIn(_) | Phase::DataOut { .. } if self.active.is_none() => {
                            self.active = Some(t.tag);
                            self.ready_ius += 1;
                            let write = matches!(t.phase, Phase::DataOut { .. });
                            let tg = t.tag.to_be_bytes();
                            return Pkt::Data(vec![if write { 7 } else { 6 }, 0, tg[0], tg[1]]);
                        }
                        _ => {}
                    }
                }
                Pkt::Nak
            }
            2 | 3 => {
                let Some(tag) = self.active else {
                    return Pkt::Nak;
                };
                let Some(i) = self.tasks.iter().position(|t| t.tag == tag) else {
                    self.active = None;
                    return Pkt::Nak;
                };
                let t = &mut self.tasks[i];
                match (pipe, &mut t.phase) {
                    (2, Phase::DataIn(_)) if t.stall_in || t.xact_in => {
                        Self::fail_task(t, scsi::SenseKey::AbortedCommand, 0x00);
                        self.active = None;
                        if t.xact_in {
                            Pkt::TransactionError
                        } else {
                            Pkt::Stall
                        }
                    }
                    (2, Phase::DataIn(v)) => {
                        let v = std::mem::take(v);
                        t.phase = Phase::Status;
                        self.active = None;
                        Pkt::Data(v)
                    }
                    (3, Phase::DataOut { cdb, len }) => {
                        let (cdb, len) = (std::mem::take(cdb), *len);
                        self.active = None;
                        self.data_out(i, &cdb, len, data);
                        Pkt::Data(Vec::new())
                    }
                    _ => Pkt::Nak,
                }
            }
            _ => Pkt::Stall,
        }
    }

    fn uas_transfer(&mut self, ep: u8, stream: u16, data: &[u8], now: u64) -> Pkt {
        let Some(pipe) = self.uas_endpoints().iter().position(|&e| e == ep) else {
            return Pkt::Stall;
        };
        if pipe == 0 {
            return match HostIu::parse(data) {
                Ok(HostIu::Command(c)) => {
                    self.command_iu(&c, now);
                    Pkt::Data(Vec::new())
                }
                Ok(HostIu::TaskManagement(t)) => {
                    self.tm_iu(&t);
                    Pkt::Data(Vec::new())
                }
                Err(_) => {
                    // UAS 6.2.5: an IU the device cannot parse gets
                    // INVALID INFORMATION UNIT with the tag it carried.
                    let tag = if data.len() >= 4 {
                        u16::from_be_bytes([data[2], data[3]])
                    } else {
                        0
                    };
                    self.respond(tag, 0x02);
                    Pkt::Data(Vec::new())
                }
            };
        }
        if self.streams() {
            self.stream_transfer(pipe, stream, data, now)
        } else {
            self.usb2_transfer(pipe, data, now)
        }
    }

    // Bulk-Only Transport on altsetting 0 (BOT 1.0 5, 6).
    fn bot_transfer(&mut self, ep: u8, data: &[u8], max: usize) -> Pkt {
        match (ep, std::mem::replace(&mut self.bot, Bot::Command)) {
            (0x02, Bot::Command) => {
                if data.len() < 31 || data[..4] != [0x55, 0x53, 0x42, 0x43] {
                    return Pkt::Stall;
                }
                self.bot_commands += 1;
                self.bot_tag = u32::from_le_bytes([data[4], data[5], data[6], data[7]]);
                let expected = u32::from_le_bytes([data[8], data[9], data[10], data[11]]);
                let cdb_len = usize::from(data[14] & 0x1f).min(16);
                let e = self.execute(&{
                    let mut c = [0u8; 16];
                    c[..cdb_len].copy_from_slice(&data[15..15 + cdb_len]);
                    c
                });
                self.bot_status = u8::from(e.status != 0);
                self.bot_residue = expected;
                self.bot = match e.phase {
                    Phase::DataIn(mut v) if expected > 0 => {
                        v.truncate(expected as usize);
                        self.bot_residue = expected - v.len() as u32;
                        Bot::DataIn(v)
                    }
                    Phase::DataOut { cdb, len } => Bot::DataOut { cdb, len },
                    _ => Bot::Status,
                };
                Pkt::Data(Vec::new())
            }
            (0x02, Bot::DataOut { cdb, len }) => {
                let n = data.len().min(len);
                let e = self.run(&cdb, &data[..n]);
                self.bot_status = u8::from(e.status != 0);
                self.bot_residue = self.bot_residue.saturating_sub(n as u32);
                self.bot = Bot::Status;
                Pkt::Data(Vec::new())
            }
            (0x81, Bot::DataIn(v)) => {
                let n = v.len().min(max);
                self.bot = Bot::Status;
                Pkt::Data(v[..n].to_vec())
            }
            (0x81, Bot::Status) => {
                let mut v = 0x5342_5355u32.to_le_bytes().to_vec();
                v.extend_from_slice(&self.bot_tag.to_le_bytes());
                v.extend_from_slice(&self.bot_residue.to_le_bytes());
                v.push(self.bot_status);
                Pkt::Data(v)
            }
            (_, other) => {
                self.bot = other;
                Pkt::Stall
            }
        }
    }

    fn reset_state(&mut self) {
        self.tasks.clear();
        self.responses.clear();
        self.active = None;
        self.bot = Bot::Command;
    }
}

impl ClassFunction for UasDisk {
    fn descriptors(&self, speed: Speed) -> (Vec<u8>, u8) {
        let ss = speed >= Speed::Super;
        let mps: u16 = if ss { 1024 } else { 512 };
        let m = mps.to_le_bytes();
        let mut v = Vec::new();
        let ep = |v: &mut Vec<u8>, addr: u8, streams: u8, pipe: Option<u8>| {
            v.extend_from_slice(&[7, 5, addr, 2, m[0], m[1], 0]);
            if ss {
                // USB 3.2 9.6.7: bMaxBurst 15, bmAttributes MaxStreams.
                v.extend_from_slice(&[6, 0x30, 15, streams & 0x1f, 0, 0]);
            }
            if let Some(p) = pipe {
                // UAS 5.3.3.1 Pipe Usage descriptor.
                v.extend_from_slice(&PipeUsage { pipe_id: p }.to_bytes());
            }
        };
        if self.cfg.bot_alt {
            v.extend_from_slice(&[
                9,
                4,
                0,
                0,
                2,
                class::MASS_STORAGE,
                class::SUBCLASS_SCSI,
                class::PROTOCOL_BULK,
                0,
            ]);
            ep(&mut v, 0x81, 0, None);
            ep(&mut v, 0x02, 0, None);
        }
        v.extend_from_slice(&[
            9,
            4,
            0,
            self.uas_alt(),
            4,
            class::MASS_STORAGE,
            class::SUBCLASS_SCSI,
            class::PROTOCOL_UAS,
            0,
        ]);
        let s = self.cfg.max_streams_exp;
        for (i, (&a, st)) in self.uas_endpoints().iter().zip([0, s, s, s]).enumerate() {
            ep(&mut v, a, st, self.cfg.pipe_usage.then_some(i as u8 + 1));
        }
        (v, 1)
    }

    fn control(&mut self, setup: SetupPacket, _out: &[u8], _now_ns: u64) -> Ctrl {
        match (setup.request_type, setup.request) {
            // Bulk-Only GET MAX LUN and Mass Storage Reset (altsetting 0).
            (0xa1, 0xfe) if !self.in_uas() => Ctrl::Ok(vec![0]),
            (0x21, 0xff) if !self.in_uas() => {
                self.bot = Bot::Command;
                Ctrl::Ok(Vec::new())
            }
            _ => Ctrl::Stall,
        }
    }

    fn set_interface(&mut self, interface: u8, alt: u8) -> bool {
        if interface != 0 || alt > self.uas_alt() {
            return false;
        }
        self.alt = alt;
        self.reset_state();
        true
    }

    fn transfer(&mut self, ep: u8, stream: u16, data: &[u8], max: usize, now_ns: u64) -> Pkt {
        if self.in_uas() {
            self.uas_transfer(ep, stream, data, now_ns)
        } else {
            self.bot_transfer(ep, data, max)
        }
    }

    fn bus_reset(&mut self) {
        self.alt = 0;
        self.reset_state();
    }

    fn clone_box(&self) -> Box<dyn ClassFunction> {
        Box::new(self.clone())
    }

    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
        self
    }
}

impl crate::devices::VirtualDevice {
    /// A UAS disk (QEMU's `usb-uas` ids) at `speed`.
    #[must_use]
    pub fn uas(speed: Speed, cfg: UasConfig) -> Self {
        Self::with_class(speed, 0x46f4, 0x0003, Box::new(UasDisk::new(speed, cfg)))
    }
}
