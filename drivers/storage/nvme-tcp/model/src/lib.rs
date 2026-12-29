//! A software NVMe/TCP target (an NVMe-oF subsystem with one controller
//! per admin connection and one namespace), reached over in-memory
//! streams, for testing `halos-nvme-tcp`.
//!
//! The target is a [`sim::Device`] with no registers: its clock is the
//! simulation's (`cx.now()`), so response latency, `CC.EN` → `CSTS.RDY`
//! and shutdown take virtual time. [`Target::connect`] opens a connection
//! and returns the host end, a [`TargetStream`] implementing
//! `nvme_tcp::Stream`; each host write is parsed as it arrives and the
//! answers become readable `latency` later.
//!
//! It decodes NVMe structures (SQE, CQE, Connect, Property Get/Set,
//! identify offsets) with `nvme_spec`, but frames, parses and digests
//! PDUs itself, from the NVMe/TCP specification, with a bitwise CRC32C:
//! nothing of the host's `wire` module is used, so the two check each
//! other.
//!
//! What it implements:
//!
//! * ICReq/ICResp with digest negotiation, `MAXH2CDATA`, `CPDA = 0`;
//! * fabrics Connect (admin: allocates a controller id; I/O: checks it),
//!   Property Get/Set of `CAP`, `VS`, `CC`, `CSTS`, `CRTO`, with `CSTS.RDY`
//!   following `CC.EN` after [`ModelConfig::ready_delay`] and `SHST`
//!   following `CC.SHN`;
//! * Identify Controller / Namespace, Set Features (Number of Queues,
//!   Async Event Configuration), Get Features, Keep Alive, Asynchronous
//!   Event Request (held until [`Target::raise_event`]);
//! * Read (C2HData in [`ModelConfig::c2h_chunk`] pieces, optionally with
//!   `SUCCESS` and no CapsuleResp), Write (in-capsule, or R2Ts of at most
//!   [`ModelConfig::r2t_max`] answered by H2CData), Flush;
//! * header and data digests both ways;
//! * stream behaviour: at most [`ModelConfig::io_chunk`] bytes per call,
//!   `WouldBlock` every [`ModelConfig::stutter`]-th call;
//! * faults ([`Fault`], [`Target::inject`]) and [`Target::vanish`] (every
//!   connection closes).

#![forbid(unsafe_code)]
#![allow(missing_docs)]

use core::cell::Cell;
use core::time::Duration;
use std::collections::VecDeque;
use std::rc::Rc;

use hw::Instant;
use nvme_spec::admin::{Features, Identify, opcode as admin_op};
use nvme_spec::fabrics::{
    self, CNTLID_DYNAMIC, Connect, ConnectData, ConnectResult, PropertyGet, PropertySet, fctype,
};
use nvme_spec::features::{NumberOfQueues, fid};
use nvme_spec::identify::{IDENTIFY_SIZE, cns, ctratt, ctrl_offset, ns_offset};
use nvme_spec::nvm::{ReadWrite, opcode as nvm_op};
use nvme_spec::property::{self as prop, Cap, Cc, Csts};
use nvme_spec::sgl::{SglDescriptor, SglType, subtype};
use nvme_spec::{Cqe, Sqe, Status};
use nvme_tcp::stream::{Stream, StreamError};
use sim::{Ctx, Device, Presence, Sim, Width};

/// CRC32C by the definition, independent of the host's tables.
#[must_use]
pub fn crc32c(bytes: &[u8]) -> u32 {
    let mut crc = !0u32;
    for &b in bytes {
        crc ^= u32::from(b);
        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0x82F6_3B78
            } else {
                crc >> 1
            };
        }
    }
    !crc
}

/// PDU type numbers (NVMe/TCP §3.6.1), written down here independently.
pub mod pdu {
    pub const ICREQ: u8 = 0;
    pub const ICRESP: u8 = 1;
    pub const H2C_TERM: u8 = 2;
    pub const C2H_TERM: u8 = 3;
    pub const CMD: u8 = 4;
    pub const RSP: u8 = 5;
    pub const H2C_DATA: u8 = 6;
    pub const C2H_DATA: u8 = 7;
    pub const R2T: u8 = 9;
    pub const F_HDGST: u8 = 1;
    pub const F_DDGST: u8 = 2;
    pub const F_LAST: u8 = 4;
    pub const F_SUCCESS: u8 = 8;
}

/// Static target properties and timing.
#[derive(Debug, Clone)]
pub struct ModelConfig {
    /// The subsystem's NQN; a Connect for another is refused.
    pub subnqn: String,
    /// Namespace 1's size in 512-byte blocks.
    pub blocks: u64,
    /// ICResp `MAXH2CDATA`.
    pub maxh2cdata: u32,
    /// Identify `IOCCSZ` (16-byte units): 4 KiB of in-capsule data.
    pub ioccsz: u32,
    /// Identify `MAXCMD`.
    pub maxcmd: u16,
    /// `CAP.MQES`.
    pub mqes: u16,
    /// `CAP.TO` (500 ms units).
    pub cap_to: u8,
    /// Identify `CTRATT.TBKAS`.
    pub tbkas: bool,
    /// Identify `MDTS`.
    pub mdts: u8,
    /// Largest R2T window the target asks for.
    pub r2t_max: u32,
    /// Largest C2HData payload the target sends.
    pub c2h_chunk: u32,
    /// Complete reads with C2HData `SUCCESS` instead of a CapsuleResp.
    pub c2h_success: bool,
    /// How long after a host write its answer becomes readable.
    pub latency: Duration,
    /// How long after `CC.EN` = 1 `CSTS.RDY` becomes 1.
    pub ready_delay: Duration,
    /// How long after `CC.SHN` `CSTS.SHST` reports complete.
    pub shutdown_delay: Duration,
    /// Most bytes one stream read or write moves.
    pub io_chunk: usize,
    /// Every `n`-th stream call on a connection returns `WouldBlock`.
    pub stutter: Option<u32>,
    /// I/O queues granted by Set Features (Number of Queues).
    pub max_io_queues: u16,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            subnqn: "nqn.2024-12.io.pure:model".into(),
            blocks: 2048,
            maxh2cdata: 16 * 1024,
            ioccsz: (64 + 4096) / 16,
            maxcmd: 128,
            mqes: 127,
            cap_to: 20,
            tbkas: false,
            mdts: 5,
            r2t_max: 32 * 1024,
            c2h_chunk: 8 * 1024,
            c2h_success: false,
            latency: Duration::from_micros(20),
            ready_delay: Duration::from_millis(2),
            shutdown_delay: Duration::from_millis(1),
            io_chunk: usize::MAX,
            stutter: None,
            max_io_queues: 4,
        }
    }
}

/// Faults the target can be told to commit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Swallow every command on queue `qid` from now on (no answers).
    Silence { qid: u16 },
    /// Corrupt the header digest of the next PDU sent on `qid`.
    HeaderDigest { qid: u16 },
    /// Corrupt the data digest of the next C2HData on `qid`.
    DataDigest { qid: u16 },
    /// Answer the next command on `qid` with a C2HTermReq.
    Terminate { qid: u16, fes: u16 },
    /// The next completion on `qid` carries a command id never issued.
    BadCid { qid: u16 },
    /// The next command with `opcode` on `qid` completes with `status`
    /// (Connect: opcode `0x7f`).
    Status {
        qid: u16,
        opcode: u8,
        status: Status,
    },
    /// The next read on `qid` completes successfully with half its data.
    ShortRead { qid: u16 },
    /// `CSTS.RDY` never follows `CC.EN`.
    NeverReady,
    /// `CSTS.CFS` is set and `RDY` never comes.
    Fatal,
    /// The next ICResp reports `CPDA` = 1.
    Cpda,
    /// The next ICResp enables the digests the host did not ask for.
    FlipDigests,
    /// The next Connect response asks for authentication.
    AuthRequired,
}

/// One controller (one admin connection's worth of state).
#[derive(Debug, Clone)]
struct Controller {
    cntlid: u16,
    cc: Cc,
    en_at: Option<Instant>,
    shn_at: Option<Instant>,
    kato_ms: u32,
    io_queues: u16,
    aer: Vec<u16>,
}

/// A write waiting for its H2CData.
#[derive(Debug, Clone)]
struct PendingWrite {
    cid: u16,
    slba: u64,
    data: Vec<u8>,
    received: usize,
    ttag: u16,
    window_end: usize,
}

#[derive(Debug, Clone, Default)]
struct Conn {
    open: bool,
    established: bool,
    hdgst: bool,
    ddgst: bool,
    qid: Option<u16>,
    ctrl: Option<usize>,
    inbox: Vec<u8>,
    outbox: VecDeque<(Instant, u8)>,
    writes: Vec<PendingWrite>,
    calls: [u32; 2],
    next_ttag: u16,
}

/// The target.
pub struct Target {
    cfg: ModelConfig,
    presence: Presence,
    conns: Vec<Conn>,
    ctrls: Vec<Controller>,
    faults: Vec<Fault>,
    storage: Vec<u8>,
    commands: Vec<(u16, Sqe)>,
    keep_alives: u32,
    r2ts: u32,
    h2c_pdus: u32,
    c2h_pdus: u32,
    next_cntlid: u16,
    now: Instant,
}

/// The host end of one connection: `nvme_tcp::Stream` over the target.
#[derive(Clone)]
pub struct TargetStream {
    sim: Sim<Target>,
    conn: usize,
}

impl TargetStream {
    /// The connection index (for [`Target::close`]).
    #[must_use]
    pub const fn conn(&self) -> usize {
        self.conn
    }
}

impl Stream for TargetStream {
    fn read(&mut self, buf: &mut [u8]) -> Result<usize, StreamError> {
        let conn = self.conn;
        self.sim.with_device(|t, cx| t.host_read(conn, buf, cx))
    }
    fn write(&mut self, buf: &[u8]) -> Result<usize, StreamError> {
        let conn = self.conn;
        self.sim.with_device(|t, cx| t.host_write(conn, buf, cx))
    }
}

impl Target {
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let storage = vec![0u8; (cfg.blocks * 512) as usize];
        Self {
            cfg,
            presence: Presence::new(0),
            conns: Vec::new(),
            ctrls: Vec::new(),
            faults: Vec::new(),
            storage,
            commands: Vec::new(),
            keep_alives: 0,
            r2ts: 0,
            h2c_pdus: 0,
            c2h_pdus: 0,
            next_cntlid: 1,
            now: Instant::ZERO,
        }
    }

    /// Accept a new connection; the host end.
    #[must_use]
    pub fn connect(sim: &Sim<Target>) -> TargetStream {
        let conn = sim.with_device(|t, _| {
            t.conns.push(Conn {
                open: true,
                ..Conn::default()
            });
            t.conns.len() - 1
        });
        TargetStream {
            sim: sim.clone(),
            conn,
        }
    }

    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    pub fn inject(&mut self, f: Fault) {
        self.faults.push(f);
    }
    /// Every connection closes and no new byte moves (the network is gone).
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Close one connection (a reset from the target's side).
    pub fn close(&mut self, conn: usize) {
        if let Some(c) = self.conns.get_mut(conn) {
            c.open = false;
        }
    }
    /// Every command the target has executed, with its queue id.
    #[must_use]
    pub fn commands(&self) -> &[(u16, Sqe)] {
        &self.commands
    }
    /// The Keep Alive Timeout (ms) the admin Connect of the controller on
    /// connection `conn` asked for.
    #[must_use]
    pub fn kato_ms(&self, conn: usize) -> Option<u32> {
        let ci = self.conns.get(conn)?.ctrl?;
        Some(self.ctrls[ci].kato_ms)
    }
    /// `CC` of the controller on connection `conn`.
    #[must_use]
    pub fn cc(&self, conn: usize) -> Option<Cc> {
        let ci = self.conns.get(conn)?.ctrl?;
        Some(self.ctrls[ci].cc)
    }
    #[must_use]
    pub const fn keep_alives(&self) -> u32 {
        self.keep_alives
    }
    #[must_use]
    pub const fn r2ts(&self) -> u32 {
        self.r2ts
    }
    #[must_use]
    pub const fn h2c_pdus(&self) -> u32 {
        self.h2c_pdus
    }
    #[must_use]
    pub const fn c2h_pdus(&self) -> u32 {
        self.c2h_pdus
    }
    /// The namespace's bytes.
    #[must_use]
    pub fn storage(&self) -> &[u8] {
        &self.storage
    }
    pub fn storage_mut(&mut self) -> &mut [u8] {
        &mut self.storage
    }
    /// Complete an outstanding Asynchronous Event Request of the controller
    /// on connection `conn` with `dw0`. Returns whether one was outstanding.
    pub fn raise_event(&mut self, conn: usize, dw0: u32) -> bool {
        let Some(ci) = self.conns.get(conn).and_then(|c| c.ctrl) else {
            return false;
        };
        let Some(cid) = self.ctrls[ci].aer.pop() else {
            return false;
        };
        let now = self.now;
        self.respond(conn, cid, Status::SUCCESS, u64::from(dw0), now);
        true
    }

    fn take_fault(&mut self, pred: impl Fn(&Fault) -> bool) -> Option<Fault> {
        let i = self.faults.iter().position(pred)?;
        Some(self.faults.remove(i))
    }

    fn has_fault(&self, pred: impl Fn(&Fault) -> bool) -> bool {
        self.faults.iter().any(pred)
    }

    /// Every `stutter`-th read (`dir` 0) or write (`dir` 1) would block;
    /// counted per direction, so a host alternating the two still moves.
    fn stutters(&mut self, conn: usize, dir: usize) -> bool {
        let c = &mut self.conns[conn].calls[dir];
        *c += 1;
        matches!(self.cfg.stutter, Some(n) if n > 0 && (*c).is_multiple_of(n))
    }

    fn host_read(
        &mut self,
        conn: usize,
        buf: &mut [u8],
        cx: &mut Ctx,
    ) -> Result<usize, StreamError> {
        self.now = cx.now();
        if !self.presence.is_present() || !self.conns[conn].open {
            return Err(StreamError::Closed);
        }
        if self.stutters(conn, 0) {
            return Err(StreamError::WouldBlock);
        }
        let now = cx.now();
        let limit = buf.len().min(self.cfg.io_chunk);
        let c = &mut self.conns[conn];
        let mut n = 0;
        while n < limit {
            match c.outbox.front() {
                Some(&(at, b)) if at <= now => {
                    buf[n] = b;
                    c.outbox.pop_front();
                    n += 1;
                }
                _ => break,
            }
        }
        if n == 0 {
            if let Some(&(at, _)) = c.outbox.front() {
                cx.wake_at(at);
            }
            return Err(StreamError::WouldBlock);
        }
        Ok(n)
    }

    fn host_write(&mut self, conn: usize, buf: &[u8], cx: &mut Ctx) -> Result<usize, StreamError> {
        self.now = cx.now();
        if !self.presence.is_present() || !self.conns[conn].open {
            return Err(StreamError::Closed);
        }
        if self.stutters(conn, 1) {
            return Err(StreamError::WouldBlock);
        }
        let n = buf.len().min(self.cfg.io_chunk);
        self.conns[conn].inbox.extend_from_slice(&buf[..n]);
        self.process(conn, cx.now());
        if let Some(&(at, _)) = self.conns[conn].outbox.front() {
            cx.wake_at(at);
        }
        Ok(n)
    }

    // ------------------------------------------------------------------
    // Framing
    // ------------------------------------------------------------------

    fn send(&mut self, conn: usize, mut bytes: Vec<u8>, now: Instant) {
        let c = &self.conns[conn];
        let qid = c.qid.unwrap_or(u16::MAX);
        if c.established
            && c.hdgst
            && bytes[0] != pdu::C2H_TERM
            && self
                .take_fault(|f| matches!(f, Fault::HeaderDigest { qid: q } if *q == qid))
                .is_some()
        {
            let hlen = bytes[2] as usize;
            bytes[hlen] ^= 0xff;
        }
        let at = now + self.cfg.latency;
        self.conns[conn]
            .outbox
            .extend(bytes.into_iter().map(|b| (at, b)));
    }

    /// A PDU: header (`hlen` bytes incl. the common header), header digest
    /// if on, `data` (with its digest if on).
    fn pdu(&self, conn: usize, kind: u8, mut flags: u8, psh: &[u8], data: &[u8]) -> Vec<u8> {
        let c = &self.conns[conn];
        let hlen = 8 + psh.len();
        let hd = if c.hdgst && kind != pdu::C2H_TERM {
            4
        } else {
            0
        };
        let dd = if c.ddgst && !data.is_empty() && kind != pdu::C2H_TERM {
            4
        } else {
            0
        };
        if hd != 0 {
            flags |= pdu::F_HDGST;
        }
        if dd != 0 {
            flags |= pdu::F_DDGST;
        }
        let pdo = if data.is_empty() { 0 } else { hlen + hd };
        let plen = hlen + hd + data.len() + dd;
        let mut v = Vec::with_capacity(plen);
        v.extend_from_slice(&[kind, flags, hlen as u8, pdo as u8]);
        v.extend_from_slice(&(plen as u32).to_le_bytes());
        v.extend_from_slice(psh);
        if hd != 0 {
            let d = crc32c(&v[..hlen]);
            v.extend_from_slice(&d.to_le_bytes());
        }
        v.extend_from_slice(data);
        if dd != 0 {
            v.extend_from_slice(&crc32c(data).to_le_bytes());
        }
        v
    }

    fn terminate(&mut self, conn: usize, fes: u16, now: Instant) {
        let mut psh = [0u8; 16];
        psh[..2].copy_from_slice(&fes.to_le_bytes());
        let p = self.pdu(conn, pdu::C2H_TERM, 0, &psh, &[]);
        self.send(conn, p, now);
        // The target closes after the termination request is read.
        self.conns[conn].established = false;
        self.conns[conn].inbox.clear();
    }

    fn respond(&mut self, conn: usize, cid: u16, status: Status, result: u64, now: Instant) {
        let qid = self.conns[conn].qid.unwrap_or(0);
        let cid = if self
            .take_fault(|f| matches!(f, Fault::BadCid { qid: q } if *q == qid))
            .is_some()
        {
            cid ^ 0x0800
        } else {
            cid
        };
        let cqe = Cqe::new(cid, qid, 0, status, false, result);
        let p = self.pdu(conn, pdu::RSP, 0, cqe.as_bytes(), &[]);
        self.send(conn, p, now);
    }

    /// Parse and handle every complete PDU in the inbox.
    fn process(&mut self, conn: usize, now: Instant) {
        loop {
            let c = &self.conns[conn];
            if c.inbox.len() < 8 {
                return;
            }
            let plen =
                u32::from_le_bytes([c.inbox[4], c.inbox[5], c.inbox[6], c.inbox[7]]) as usize;
            if !(8..=1 << 20).contains(&plen) {
                self.terminate(conn, 1, now);
                return;
            }
            if c.inbox.len() < plen {
                return;
            }
            let p: Vec<u8> = self.conns[conn].inbox.drain(..plen).collect();
            self.handle(conn, &p, now);
            if !self.conns[conn].open {
                return;
            }
        }
    }

    fn handle(&mut self, conn: usize, p: &[u8], now: Instant) {
        let (kind, flags, hlen, pdo) = (p[0], p[1], p[2] as usize, p[3] as usize);
        let c = self.conns[conn].clone();
        if !c.established {
            if kind != pdu::ICREQ || hlen != 128 || p.len() != 128 {
                self.terminate(conn, 1, now);
                return;
            }
            self.icreq(conn, p, now);
            return;
        }
        if kind == pdu::H2C_TERM {
            self.conns[conn].open = false;
            return;
        }
        // Header digest.
        let hd = if flags & pdu::F_HDGST != 0 { 4 } else { 0 };
        if c.hdgst && hd == 0 || p.len() < hlen + hd {
            self.terminate(conn, 1, now);
            return;
        }
        if hd != 0 {
            let got = u32::from_le_bytes([p[hlen], p[hlen + 1], p[hlen + 2], p[hlen + 3]]);
            if got != crc32c(&p[..hlen]) {
                self.terminate(conn, 3, now);
                return;
            }
        }
        // Data and its digest.
        let rest = p.len() - hlen - hd;
        let data: &[u8] = if rest == 0 {
            &[]
        } else {
            let dd = if flags & pdu::F_DDGST != 0 { 4 } else { 0 };
            if pdo != hlen + hd || rest <= dd || (c.ddgst && dd == 0) {
                self.terminate(conn, 1, now);
                return;
            }
            let d = &p[pdo..p.len() - dd];
            if dd != 0 {
                let got = u32::from_le_bytes(p[p.len() - 4..].try_into().unwrap());
                if got != crc32c(d) {
                    // NVMe/TCP §3.6.2.2: a data digest error on the target
                    // fails the command; this model terminates, as Linux
                    // nvmet-tcp does.
                    self.terminate(conn, 3, now);
                    return;
                }
            }
            d
        };
        match kind {
            pdu::CMD if hlen == 72 => {
                let sqe = Sqe::from_bytes(&p[8..72]).unwrap();
                self.command(conn, sqe, data, now);
            }
            pdu::H2C_DATA if hlen == 24 => self.h2c(conn, p, flags, data, now),
            _ => self.terminate(conn, 1, now),
        }
    }

    fn icreq(&mut self, conn: usize, p: &[u8], now: Instant) {
        let pfv = u16::from_le_bytes([p[8], p[9]]);
        let dgst = p[11];
        if pfv != 0 {
            self.terminate(conn, 6, now);
            return;
        }
        let mut give = dgst & 3;
        if self.take_fault(|f| *f == Fault::FlipDigests).is_some() {
            give ^= 3;
        }
        let cpda = u8::from(self.take_fault(|f| *f == Fault::Cpda).is_some());
        let mut r = vec![0u8; 128];
        r[..8].copy_from_slice(&[pdu::ICRESP, 0, 128, 0, 128, 0, 0, 0]);
        r[10] = cpda;
        r[11] = give;
        r[12..16].copy_from_slice(&self.cfg.maxh2cdata.to_le_bytes());
        // The ICResp itself never carries digests.
        let at = now + self.cfg.latency;
        let c = &mut self.conns[conn];
        c.outbox.extend(r.into_iter().map(|b| (at, b)));
        c.established = true;
        c.hdgst = give & 1 != 0;
        c.ddgst = give & 2 != 0;
    }

    // ------------------------------------------------------------------
    // Commands
    // ------------------------------------------------------------------

    fn command(&mut self, conn: usize, sqe: Sqe, inline: &[u8], now: Instant) {
        let qid = self.conns[conn].qid;
        // Faults name the queue; a Connect names the one it creates.
        let q = Connect::decode(&sqe).map_or(qid.unwrap_or(u16::MAX), |c| c.qid);
        if self.has_fault(|f| matches!(f, Fault::Silence { qid: x } if *x == q)) {
            return;
        }
        if let Some(Fault::Terminate { fes, .. }) =
            self.take_fault(|f| matches!(f, Fault::Terminate { qid: x, .. } if *x == q))
        {
            self.terminate(conn, fes, now);
            return;
        }
        let cid = sqe.cid();
        // Every command on NVMe/TCP uses SGLs with SGL_METABUF.
        if sqe.flags() & 0xc0 != 0x40 {
            self.respond(conn, cid, Status::INVALID_FIELD.with_dnr(), 0, now);
            return;
        }
        let sgl = SglDescriptor::from_bytes(sqe.dptr());
        if let Some(Fault::Status { status, .. }) = self.take_fault(
            |f| matches!(f, Fault::Status { qid: x, opcode, .. } if *x == q && *opcode == sqe.opcode()),
        ) {
            self.commands.push((q, sqe));
            self.respond(conn, cid, status, 0, now);
            return;
        }
        if sqe.opcode() == fabrics::OPCODE {
            self.fabrics(conn, sqe, sgl, inline, now);
            return;
        }
        let Some(qid) = qid else {
            // Only Connect is allowed before Connect.
            self.respond(conn, cid, Status::CMD_SEQ_ERROR.with_dnr(), 0, now);
            return;
        };
        let Some(ci) = self.conns[conn].ctrl else {
            self.respond(conn, cid, Status::CMD_SEQ_ERROR.with_dnr(), 0, now);
            return;
        };
        if !self.ready(ci, now) {
            self.respond(conn, cid, Status::CMD_SEQ_ERROR.with_dnr(), 0, now);
            return;
        }
        self.commands.push((qid, sqe));
        if qid == 0 {
            self.admin(conn, ci, sqe, sgl, now);
        } else {
            self.io(conn, sqe, sgl, inline, now);
        }
    }

    fn ready(&self, ci: usize, now: Instant) -> bool {
        let c = &self.ctrls[ci];
        !self.has_fault(|f| matches!(f, Fault::NeverReady | Fault::Fatal))
            && c.cc.is_set(Cc::EN)
            && c.en_at.is_some_and(|t| now >= t + self.cfg.ready_delay)
    }

    fn csts(&self, ci: usize, now: Instant) -> Csts {
        let c = &self.ctrls[ci];
        let mut s = Csts(0);
        if self.ready(ci, now) {
            s = s.with(Csts::RDY, 1);
        }
        if self.has_fault(|f| *f == Fault::Fatal) {
            s = s.with(Csts::CFS, 1);
        }
        if let Some(t) = c.shn_at {
            let st = if now >= t + self.cfg.shutdown_delay {
                prop::CSTS_SHST_COMPLETE
            } else {
                prop::CSTS_SHST_OCCURRING
            };
            s = s.with(Csts::SHST, st);
        }
        s
    }

    fn cap(&self) -> Cap {
        Cap(0)
            .with(Cap::MQES, u64::from(self.cfg.mqes))
            .with(Cap::CQR, 1)
            .with(Cap::TO, u64::from(self.cfg.cap_to))
            .with(Cap::CSS, prop::CAP_CSS_NVM)
            .with(Cap::MPSMIN, 0)
            .with(Cap::MPSMAX, 4)
    }

    fn fabrics(&mut self, conn: usize, sqe: Sqe, sgl: SglDescriptor, inline: &[u8], now: Instant) {
        let cid = sqe.cid();
        let ft = fabrics::fctype_of(&sqe).unwrap_or(0xff);
        if ft == fctype::CONNECT {
            self.fabrics_connect(conn, sqe, sgl, inline, now);
            return;
        }
        let Some(ci) = self.conns[conn].ctrl else {
            self.respond(conn, cid, Status::CMD_SEQ_ERROR.with_dnr(), 0, now);
            return;
        };
        let q = self.conns[conn].qid.unwrap_or(0);
        self.commands.push((q, sqe));
        if q != 0 {
            // Properties are admin-queue only.
            self.respond(conn, cid, Status::INVALID_FIELD.with_dnr(), 0, now);
            return;
        }
        if let Some(g) = PropertyGet::decode(&sqe) {
            let v = match g.offset {
                prop::offset::CAP => self.cap().raw(),
                prop::offset::VS => u64::from(prop::version(2, 0, 0)),
                prop::offset::CC => u64::from(self.ctrls[ci].cc.raw()),
                prop::offset::CSTS => u64::from(self.csts(ci, now).raw()),
                prop::offset::CRTO => 0,
                _ => {
                    self.respond(conn, cid, Status::INVALID_FIELD.with_dnr(), 0, now);
                    return;
                }
            };
            self.respond(conn, cid, Status::SUCCESS, v, now);
        } else if let Some(s) = PropertySet::decode(&sqe) {
            if s.offset != prop::offset::CC || s.wide {
                self.respond(conn, cid, Status::INVALID_FIELD.with_dnr(), 0, now);
                return;
            }
            let new = Cc(s.value as u32);
            let ctrl = &mut self.ctrls[ci];
            if new.is_set(Cc::EN) && !ctrl.cc.is_set(Cc::EN) {
                ctrl.en_at = Some(now);
            }
            if !new.is_set(Cc::EN) {
                ctrl.en_at = None;
            }
            if new.get(Cc::SHN) != 0 && ctrl.shn_at.is_none() {
                ctrl.shn_at = Some(now);
            }
            ctrl.cc = new;
            self.respond(conn, cid, Status::SUCCESS, 0, now);
        } else {
            self.respond(conn, cid, Status::INVALID_OPCODE.with_dnr(), 0, now);
        }
    }

    fn fabrics_connect(
        &mut self,
        conn: usize,
        sqe: Sqe,
        sgl: SglDescriptor,
        inline: &[u8],
        now: Instant,
    ) {
        let cid = sqe.cid();
        let c = Connect::decode(&sqe).unwrap();
        self.commands.push((c.qid, sqe));
        // The 1024-byte data must be in the capsule at offset 0.
        if sgl.kind != SglType::DataBlock
            || sgl.subtype != subtype::OFFSET
            || sgl.length as usize != ConnectData::SIZE
            || inline.len() != ConnectData::SIZE
        {
            self.respond(conn, cid, Status::SGL_INVALID_DATA.with_dnr(), 0, now);
            return;
        }
        let Ok(d) = ConnectData::from_bytes(inline) else {
            self.respond(conn, cid, Status::CONNECT_INVALID_PARAM.with_dnr(), 0, now);
            return;
        };
        if d.subsysnqn.as_bytes() != self.cfg.subnqn.as_bytes() {
            let info = fabrics::InvalidParam::Data {
                offset: fabrics::data_offset::SUBSYSNQN as u16,
            };
            self.respond(
                conn,
                cid,
                Status::CONNECT_INVALID_PARAM.with_dnr(),
                u64::from(info.to_result()),
                now,
            );
            return;
        }
        let auth = self.take_fault(|f| *f == Fault::AuthRequired).is_some();
        if c.qid == 0 {
            if d.cntlid != CNTLID_DYNAMIC {
                self.respond(
                    conn,
                    cid,
                    Status::CONNECT_INVALID_PARAM.with_dnr(),
                    1 << 16 | 16,
                    now,
                );
                return;
            }
            let cntlid = self.next_cntlid;
            self.next_cntlid += 1;
            self.ctrls.push(Controller {
                cntlid,
                cc: Cc(0),
                en_at: None,
                shn_at: None,
                kato_ms: c.kato_ms,
                io_queues: 0,
                aer: Vec::new(),
            });
            let k = &mut self.conns[conn];
            k.qid = Some(0);
            k.ctrl = Some(self.ctrls.len() - 1);
            let res = ConnectResult {
                cntlid,
                auth_required: auth,
                secure_concat_required: false,
            };
            self.respond(conn, cid, Status::SUCCESS, u64::from(res.to_result()), now);
        } else {
            let Some(ci) = self.ctrls.iter().position(|x| x.cntlid == d.cntlid) else {
                let info = fabrics::InvalidParam::Data {
                    offset: fabrics::data_offset::CNTLID as u16,
                };
                self.respond(
                    conn,
                    cid,
                    Status::CONNECT_INVALID_PARAM.with_dnr(),
                    u64::from(info.to_result()),
                    now,
                );
                return;
            };
            if c.qid > self.ctrls[ci].io_queues || c.sqsize > self.cfg.mqes || c.kato_ms != 0 {
                let info = fabrics::InvalidParam::Sqe {
                    offset: fabrics::offset::QID as u16,
                };
                self.respond(
                    conn,
                    cid,
                    Status::CONNECT_INVALID_PARAM.with_dnr(),
                    u64::from(info.to_result()),
                    now,
                );
                return;
            }
            let k = &mut self.conns[conn];
            k.qid = Some(c.qid);
            k.ctrl = Some(ci);
            let res = ConnectResult {
                cntlid: self.ctrls[ci].cntlid,
                auth_required: auth,
                secure_concat_required: false,
            };
            self.respond(conn, cid, Status::SUCCESS, u64::from(res.to_result()), now);
        }
    }

    fn admin(&mut self, conn: usize, ci: usize, sqe: Sqe, sgl: SglDescriptor, now: Instant) {
        let cid = sqe.cid();
        match sqe.opcode() {
            admin_op::IDENTIFY => {
                let id = Identify::decode(&sqe).unwrap();
                let data = match id.cns {
                    cns::CTRL => self.identify_ctrl(ci),
                    cns::NS if id.nsid == 1 => self.identify_ns(),
                    cns::NS => vec![0; IDENTIFY_SIZE],
                    _ => {
                        self.respond(conn, cid, Status::INVALID_FIELD.with_dnr(), 0, now);
                        return;
                    }
                };
                self.send_read(conn, cid, sgl, &data, now);
            }
            admin_op::SET_FEATURES => {
                let f = Features::decode(&sqe).unwrap();
                match f.fid {
                    fid::NUM_QUEUES => {
                        let want = NumberOfQueues::from_dword(f.dword11);
                        let n = want.nsq.min(want.ncq).min(self.cfg.max_io_queues);
                        self.ctrls[ci].io_queues = n;
                        let r = NumberOfQueues { nsq: n, ncq: n }.to_dword();
                        self.respond(conn, cid, Status::SUCCESS, u64::from(r), now);
                    }
                    fid::ASYNC_EVENT => self.respond(conn, cid, Status::SUCCESS, 0, now),
                    _ => self.respond(conn, cid, Status::INVALID_FIELD.with_dnr(), 0, now),
                }
            }
            admin_op::GET_FEATURES => self.respond(conn, cid, Status::SUCCESS, 0, now),
            admin_op::KEEP_ALIVE => {
                self.keep_alives += 1;
                self.respond(conn, cid, Status::SUCCESS, 0, now);
            }
            admin_op::ASYNC_EVENT_REQUEST => self.ctrls[ci].aer.push(cid),
            _ => self.respond(conn, cid, Status::INVALID_OPCODE.with_dnr(), 0, now),
        }
    }

    fn identify_ctrl(&self, ci: usize) -> Vec<u8> {
        let mut b = vec![0u8; IDENTIFY_SIZE];
        let put = |b: &mut [u8], off: usize, v: &[u8]| b[off..off + v.len()].copy_from_slice(v);
        put(&mut b, ctrl_offset::VID, &0x1b36u16.to_le_bytes());
        put(&mut b, ctrl_offset::SN, b"PURETCP0001         ");
        put(
            &mut b,
            ctrl_offset::MN,
            b"halos-nvme-tcp-model                    ",
        );
        put(&mut b, ctrl_offset::FR, b"1.0     ");
        b[ctrl_offset::MDTS] = self.cfg.mdts;
        put(
            &mut b,
            ctrl_offset::CNTLID,
            &self.ctrls[ci].cntlid.to_le_bytes(),
        );
        put(
            &mut b,
            ctrl_offset::VER,
            &prop::version(2, 0, 0).to_le_bytes(),
        );
        put(&mut b, ctrl_offset::OAES, &(1u32 << 8).to_le_bytes());
        let ctratt = if self.cfg.tbkas { ctratt::TBKAS } else { 0 };
        put(&mut b, ctrl_offset::CTRATT, &ctratt.to_le_bytes());
        b[ctrl_offset::CNTRLTYPE] = 1;
        b[ctrl_offset::AERL] = 3;
        put(&mut b, ctrl_offset::KAS, &1u16.to_le_bytes());
        b[ctrl_offset::SQES] = 0x66;
        b[ctrl_offset::CQES] = 0x44;
        put(&mut b, ctrl_offset::MAXCMD, &self.cfg.maxcmd.to_le_bytes());
        put(&mut b, ctrl_offset::NN, &1u32.to_le_bytes());
        put(&mut b, ctrl_offset::SGLS, &(1u32 | 1 << 20).to_le_bytes());
        put(&mut b, ctrl_offset::SUBNQN, self.cfg.subnqn.as_bytes());
        put(&mut b, ctrl_offset::IOCCSZ, &self.cfg.ioccsz.to_le_bytes());
        put(&mut b, ctrl_offset::IORCSZ, &1u32.to_le_bytes());
        b[ctrl_offset::MSDBD] = 1;
        b
    }

    fn identify_ns(&self) -> Vec<u8> {
        let mut b = vec![0u8; IDENTIFY_SIZE];
        for off in [ns_offset::NSZE, ns_offset::NCAP, ns_offset::NUSE] {
            b[off..off + 8].copy_from_slice(&self.cfg.blocks.to_le_bytes());
        }
        // One LBA format: 512-byte blocks (LBADS = 9), no metadata.
        b[ns_offset::LBAF + 2] = 9;
        b
    }

    /// Send `data` to the host for command `cid` (whose SGL must be a
    /// transport data block of at least its length) and complete it.
    fn send_read(&mut self, conn: usize, cid: u16, sgl: SglDescriptor, data: &[u8], now: Instant) {
        if sgl.kind != SglType::TransportDataBlock || sgl.subtype != subtype::TRANSPORT_A {
            self.respond(conn, cid, Status::SGL_INVALID_TYPE.with_dnr(), 0, now);
            return;
        }
        let len = data.len().min(sgl.length as usize);
        let qid = self.conns[conn].qid.unwrap_or(0);
        let short = self
            .take_fault(|f| matches!(f, Fault::ShortRead { qid: q } if *q == qid))
            .is_some();
        let len = if short { len / 2 } else { len };
        let chunk = self.cfg.c2h_chunk.max(1) as usize;
        let success = self.cfg.c2h_success && !short;
        let mut off = 0;
        while off < len {
            let n = chunk.min(len - off);
            let last = off + n == len;
            let mut flags = 0;
            if last {
                flags |= pdu::F_LAST;
                if success {
                    flags |= pdu::F_SUCCESS;
                }
            }
            let mut psh = [0u8; 16];
            psh[..2].copy_from_slice(&cid.to_le_bytes());
            psh[4..8].copy_from_slice(&(off as u32).to_le_bytes());
            psh[8..12].copy_from_slice(&(n as u32).to_le_bytes());
            let mut p = self.pdu(conn, pdu::C2H_DATA, flags, &psh, &data[off..off + n]);
            if self.conns[conn].ddgst
                && self
                    .take_fault(|f| matches!(f, Fault::DataDigest { qid: q } if *q == qid))
                    .is_some()
            {
                let l = p.len();
                p[l - 1] ^= 0x5a;
            }
            self.c2h_pdus += 1;
            self.send(conn, p, now);
            off += n;
        }
        if !success {
            self.respond(conn, cid, Status::SUCCESS, 0, now);
        }
    }

    fn io(&mut self, conn: usize, sqe: Sqe, sgl: SglDescriptor, inline: &[u8], now: Instant) {
        let cid = sqe.cid();
        match sqe.opcode() {
            nvm_op::FLUSH => self.respond(conn, cid, Status::SUCCESS, 0, now),
            nvm_op::READ | nvm_op::WRITE => {
                let rw = ReadWrite::decode(&sqe).unwrap();
                let bytes = rw.nlb as usize * 512;
                if rw.nsid != 1 || rw.slba + u64::from(rw.nlb) > self.cfg.blocks {
                    self.respond(conn, cid, Status::LBA_RANGE.with_dnr(), 0, now);
                    return;
                }
                if sgl.length as usize != bytes {
                    self.respond(conn, cid, Status::SGL_INVALID_DATA.with_dnr(), 0, now);
                    return;
                }
                let at = rw.slba as usize * 512;
                if sqe.opcode() == nvm_op::READ {
                    let data = self.storage[at..at + bytes].to_vec();
                    self.send_read(conn, cid, sgl, &data, now);
                    return;
                }
                if sgl.kind == SglType::DataBlock && sgl.subtype == subtype::OFFSET {
                    if inline.len() != bytes || sgl.addr != 0 {
                        self.respond(conn, cid, Status::SGL_INVALID_DATA.with_dnr(), 0, now);
                        return;
                    }
                    self.storage[at..at + bytes].copy_from_slice(inline);
                    self.respond(conn, cid, Status::SUCCESS, 0, now);
                    return;
                }
                if sgl.kind != SglType::TransportDataBlock || !inline.is_empty() {
                    self.respond(conn, cid, Status::SGL_INVALID_TYPE.with_dnr(), 0, now);
                    return;
                }
                let k = &mut self.conns[conn];
                let ttag = k.next_ttag;
                k.next_ttag = k.next_ttag.wrapping_add(1);
                k.writes.push(PendingWrite {
                    cid,
                    slba: rw.slba,
                    data: vec![0; bytes],
                    received: 0,
                    ttag,
                    window_end: 0,
                });
                self.next_r2t(conn, cid, now);
            }
            _ => self.respond(conn, cid, Status::INVALID_OPCODE.with_dnr(), 0, now),
        }
    }

    fn next_r2t(&mut self, conn: usize, cid: u16, now: Instant) {
        let r2t_max = self.cfg.r2t_max.max(1) as usize;
        let k = &mut self.conns[conn];
        let w = k.writes.iter_mut().find(|w| w.cid == cid).unwrap();
        let len = r2t_max.min(w.data.len() - w.received);
        w.window_end = w.received + len;
        let mut psh = [0u8; 16];
        psh[..2].copy_from_slice(&cid.to_le_bytes());
        psh[2..4].copy_from_slice(&w.ttag.to_le_bytes());
        psh[4..8].copy_from_slice(&(w.received as u32).to_le_bytes());
        psh[8..12].copy_from_slice(&(len as u32).to_le_bytes());
        self.r2ts += 1;
        let p = self.pdu(conn, pdu::R2T, 0, &psh, &[]);
        self.send(conn, p, now);
    }

    fn h2c(&mut self, conn: usize, p: &[u8], flags: u8, data: &[u8], now: Instant) {
        self.h2c_pdus += 1;
        let cid = u16::from_le_bytes([p[8], p[9]]);
        let ttag = u16::from_le_bytes([p[10], p[11]]);
        let off = u32::from_le_bytes([p[12], p[13], p[14], p[15]]) as usize;
        let len = u32::from_le_bytes([p[16], p[17], p[18], p[19]]) as usize;
        let maxh2c = self.cfg.maxh2cdata as usize;
        let k = &mut self.conns[conn];
        let Some(i) = k.writes.iter().position(|w| w.cid == cid) else {
            self.terminate(conn, 2, now);
            return;
        };
        let w = &mut k.writes[i];
        if w.ttag != ttag
            || off != w.received
            || len != data.len()
            || len > maxh2c
            || off + len > w.window_end
        {
            self.terminate(conn, 4, now);
            return;
        }
        let last = off + len == w.window_end;
        if last != (flags & pdu::F_LAST != 0) {
            self.terminate(conn, 2, now);
            return;
        }
        w.data[off..off + len].copy_from_slice(data);
        w.received += len;
        if !last {
            return;
        }
        if w.received < w.data.len() {
            self.next_r2t(conn, cid, now);
            return;
        }
        let w = k.writes.remove(i);
        let at = w.slba as usize * 512;
        self.storage[at..at + w.data.len()].copy_from_slice(&w.data);
        self.respond(conn, cid, Status::SUCCESS, 0, now);
    }
}

impl Device for Target {
    fn mmio_read(&mut self, _cx: &mut Ctx, _offset: usize, _width: Width) -> u64 {
        // A network target has no registers.
        u64::MAX
    }
    fn mmio_write(&mut self, _cx: &mut Ctx, _offset: usize, _width: Width, _value: u64) {}
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.now = cx.now();
        // The next time something becomes readable.
        self.conns
            .iter()
            .filter_map(|c| c.outbox.front().map(|&(at, _)| at))
            .filter(|&at| at > cx.now())
            .min()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc_check_value() {
        assert_eq!(crc32c(b"123456789"), 0xE306_9283);
    }
}

/// Connection loss at a chosen stream call, shared by every stream of a
/// run: the transport's surprise removal. Each call through a
/// [`CutStream`] spends one from the budget; once it is spent every call
/// is `Closed`.
#[derive(Clone, Debug)]
pub struct Cut {
    remaining: Rc<Cell<u64>>,
    calls: Rc<Cell<u64>>,
}

impl Cut {
    /// Cut after `n` stream calls (`u64::MAX`: never).
    #[must_use]
    pub fn after(n: u64) -> Self {
        Self {
            remaining: Rc::new(Cell::new(n)),
            calls: Rc::new(Cell::new(0)),
        }
    }
    /// Stream calls made through the cut so far (including refused ones).
    #[must_use]
    pub fn calls(&self) -> u64 {
        self.calls.get()
    }
    /// Wrap `inner`.
    #[must_use]
    pub fn stream<S: Stream>(&self, inner: S) -> CutStream<S> {
        CutStream {
            inner,
            cut: self.clone(),
        }
    }
    fn spend(&self) -> bool {
        self.calls.set(self.calls.get() + 1);
        match self.remaining.get() {
            0 => false,
            n => {
                self.remaining.set(n - 1);
                true
            }
        }
    }
}

/// A stream that closes when its [`Cut`] runs out.
#[derive(Clone)]
pub struct CutStream<S> {
    inner: S,
    cut: Cut,
}

impl<S: Stream> Stream for CutStream<S> {
    fn read(&mut self, buf: &mut [u8]) -> Result<usize, StreamError> {
        if self.cut.spend() {
            self.inner.read(buf)
        } else {
            Err(StreamError::Closed)
        }
    }
    fn write(&mut self, buf: &[u8]) -> Result<usize, StreamError> {
        if self.cut.spend() {
            self.inner.write(buf)
        } else {
            Err(StreamError::Closed)
        }
    }
}
