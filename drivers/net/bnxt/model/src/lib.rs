//! # halos-bnxt-model
//!
//! A software NetXtreme-C/E with a minimal HWRM firmware, implementing
//! [`sim::Device`], for exercising `halos-bnxt` against something that
//! behaves like the device `hsi.h` and Linux describe:
//!
//! * BAR0 (offset 0): the CHIMP request window and trigger, the three GRC
//!   window base registers and windows (the hcomm status structure, the
//!   firmware status, heartbeat and reset counter, the reset register),
//!   and `GRC_REG_STATUS_P5`;
//! * BAR1 (at [`BAR1`]): doorbells in the chip's format: 32-bit per-ring
//!   keys before P5 (written twice on P3 chips is harmless), one 64-bit
//!   doorbell with the ring's xid on P5 (also accepted as two 32-bit
//!   halves, low first), with `DBR_VALID` and the epoch checked on P7;
//! * the HWRM channel: a request read from the window, or by reference
//!   through a short request (signature and size checked), answered into
//!   host memory after a configurable latency with the header, the
//!   sequence number and the valid byte written last;
//! * a minimal firmware: VER_GET, FUNC_RESET, FUNC_QCAPS, FUNC_QCFG,
//!   FUNC_CFG (reservations, async event ring), FUNC_RESOURCE_QCAPS,
//!   FUNC_DRV_RGTR/UNRGTR, ERROR_RECOVERY_QCFG, PORT_PHY_QCFG,
//!   QUEUE_QPORTCFG, RING_ALLOC/FREE (completion, TX, RX, aggregation,
//!   NQ; one page or a page table), RING_GRP_ALLOC/FREE, STAT_CTX_ALLOC/
//!   FREE, VNIC_ALLOC/FREE/CFG, CFA_L2_FILTER_ALLOC/FREE,
//!   CFA_L2_SET_RX_MASK, each with the checks the generation implies
//!   (P5 completion rings need an NQ, VNICs a ring group before P5 and
//!   rings on P5);
//! * the backing store ([`backing`]): FUNC_BACKING_STORE_QCAPS and CFG on
//!   P5, QCAPS_V2 and CFG_V2 (per type and instance, `ALL_DONE`) on P7,
//!   every table checked (entry size and count, page size, levels and
//!   valid PTEs, no page used twice, initial values); until it is
//!   accepted, P5+ RING_ALLOC, STAT_CTX_ALLOC and VNIC_ALLOC fail with
//!   `RESOURCE_ALLOC_ERROR`; a chip reset forgets it;
//! * the data path: TX BDs (short, or long with its extension) gathered
//!   into frames on a TX doorbell and completed with the first BD's
//!   opaque; RX frames delivered by L2 filter, broadcast or promiscuous
//!   mask into posted buffers, spilling into aggregation buffers, with
//!   two-entry completions; valid bits flipping per pass; CQ arming that
//!   notifies the NQ (P5) or raises the ring's vector (before P5); an
//!   optional loopback;
//! * async events (link changes, reset notifications, error recovery)
//!   into the async event ring; a heartbeat that advances with time;
//! * faults: a failed, silent or out-of-sequence command, a response
//!   whose valid byte never comes, a stopped heartbeat, a firmware reset
//!   (rings gone, reset counter moved, a reboot during which nothing
//!   answers), an unhealthy status, CRC errors, and the device vanishing.
//!
//! It decodes doorbells with `bnxt::wire::db` and writes completions with
//! `bnxt::wire::cmpl`; what the firmware *does* with a request is written
//! here, from `hsi.h` offsets and Linux's expectations, independently of
//! the driver's command codecs.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::time::Duration;

use bnxt::quirks::{Gen, gen_for};
use bnxt::wire::bd::{TxBdWord, split_tx_opaque};
use bnxt::wire::cmpl::{AggCmpl, AsyncCmpl, NqCn, RxCmpl, TxCmpl, cmp_type, rx_err, v_for};
use bnxt::wire::db::{DbFormat, WideDb};
use bnxt::wire::event::id as event_id;
use bnxt::wire::hwrm::{SHORT_REQ_SIGNATURE, req_type};
use hw::{BusAddr, Instant};
use sim::{Ctx, Device, Presence, Width};

pub mod backing;

/// Where BAR1 starts in the model's register space (a test makes BAR1
/// with `Window::new(sim.mmio(), BAR1)`).
pub const BAR1: usize = 0x10_0000;
/// BAR1's size.
pub const BAR1_SIZE: usize = 0x2_0000;
const BAR0_SIZE: usize = 0x1_0000;

/// GRC addresses of the firmware's health words (one 4 KiB GRC page,
/// the hcomm status structure's).
pub mod grc {
    /// `HCOMM_STATUS_STRUCT_LOC`.
    pub const HCOMM: u32 = 0x0310_01f0;
    /// The status word.
    pub const STATUS: u32 = 0x0310_0200;
    /// The heartbeat.
    pub const HEARTBEAT: u32 = 0x0310_0204;
    /// The reset counter.
    pub const RESET_CNT: u32 = 0x0310_0208;
    /// Writing 1 resets the chip (the host reset sequence's one step).
    pub const RESET: u32 = 0x0310_0300;
}

/// Static device properties and timing.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// `chip_num` (0x1750 BCM57508, P5; 0x16d7 BCM57414, P4; 0x16c8
    /// BCM57301, P3; 0x1760 BCM57608, P7).
    pub chip_num: u16,
    /// The port's MAC address.
    pub mac: [u8; 6],
    /// HWRM interface reported.
    pub intf: (u8, u8, u8),
    /// Firmware version.
    pub fw: (u16, u16, u16, u16),
    /// `def_req_timeout` (ms; zero: the driver's default).
    pub def_req_timeout: u16,
    /// Requests must travel by reference (`SHORT_CMD_SUPPORTED|REQUIRED`).
    pub short_cmd: bool,
    /// `max_req_win_len`.
    pub max_req_win_len: u16,
    /// An hcomm status structure is published.
    pub hcomm: bool,
    /// `ERROR_RECOVERY_CAPABLE`, with host-performed resets.
    pub error_recovery: bool,
    /// FUNC_RESOURCE_QCAPS answers (the new resource manager).
    pub new_rm: bool,
    /// CoS queues on the port.
    pub max_queues: u8,
    /// Link up at reset, and its speed (in 100 Mb/s units).
    pub link_up: bool,
    /// Link speed field (`PORT_PHY_QCFG_RESP_LINK_SPEED_*`).
    pub link_speed: u16,
    /// Transmitted frames come back on the receive path.
    pub loopback: bool,
    /// From the trigger to the response.
    pub latency: Duration,
    /// From a chip reset until the firmware answers again.
    pub reboot: Duration,
    /// Heartbeat period.
    pub heartbeat: Duration,
    /// FUNC_QCAPS offers RoCE (`ROCE_V2_SUPPORTED`): the backing store
    /// has MR/AV and timer contexts.
    pub roce: bool,
    /// VER_GET `max_ext_req_len` (below 0x150 the driver sends the
    /// legacy 256-byte FUNC_BACKING_STORE_CFG).
    pub max_ext_req_len: u16,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            chip_num: 0x1750,
            mac: [0x00, 0x0a, 0xf7, 0x12, 0x34, 0x56],
            intf: (1, 10, 2),
            fw: (224, 1, 102, 0),
            def_req_timeout: 0,
            short_cmd: false,
            max_req_win_len: 128,
            hcomm: true,
            error_recovery: true,
            new_rm: true,
            max_queues: 8,
            link_up: true,
            link_speed: 0xfa,
            loopback: false,
            latency: Duration::from_micros(20),
            reboot: Duration::from_millis(1000),
            heartbeat: Duration::from_millis(100),
            roce: false,
            max_ext_req_len: 1024,
        }
    }
}

/// Faults only the device can express.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// The next command of `req_type` fails with `code`.
    Fail {
        /// Request type.
        req_type: u16,
        /// `HWRM_ERR_CODE_*`.
        code: u16,
    },
    /// The next command of `req_type` is never answered.
    Silent {
        /// Request type.
        req_type: u16,
    },
    /// The next response is preceded by one for another sequence number.
    OutOfSeq,
    /// The next command of `req_type` gets its header but never its valid byte.
    NoValid {
        /// Request type.
        req_type: u16,
    },
    /// The heartbeat stops (until a chip reset).
    HeartbeatStop,
    /// The firmware resets itself: function state gone, the reset counter
    /// moves, nothing answers for [`ModelConfig::reboot`].
    FwReset,
    /// The status word reads this (until a chip reset).
    Status(u32),
    /// The next received frame has a CRC error.
    RxCrc,
}

#[derive(Debug, Clone, PartialEq, Eq)]
enum Mem {
    Flat(u64),
    Pages(Vec<u64>),
}

impl Mem {
    fn addr(&self, off: usize) -> u64 {
        match self {
            Mem::Flat(a) => a + off as u64,
            Mem::Pages(p) => (p[off / 4096] & !0xfff) + (off % 4096) as u64,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Kind {
    Cmpl,
    Tx,
    Rx,
    Agg,
    Nq,
}

#[derive(Debug, Clone)]
struct Ring {
    kind: Kind,
    mem: Mem,
    entries: u32,
    logical_id: u16,
    /// TX: its completion ring.
    cmpl: u16,
    /// CMPL (P5), RX, AGG: the NQ.
    nq: Option<u16>,
    /// AGG (P5): its RX ring.
    rx: u16,
    handle: u64,
    buf_size: u16,
    /// Producer (host: TX/RX/AGG; device: CMPL/NQ), raw.
    prod: u32,
    /// Consumer (device: TX/RX/AGG; host: CMPL/NQ), raw.
    cons: u32,
    armed: bool,
    toggle: u8,
}

impl Ring {
    fn new(kind: Kind, mem: Mem, entries: u32, logical_id: u16) -> Self {
        Self {
            kind,
            mem,
            entries,
            logical_id,
            cmpl: 0xffff,
            nq: None,
            rx: 0xffff,
            handle: 0,
            buf_size: 0,
            prod: 0,
            cons: 0,
            armed: false,
            toggle: 0,
        }
    }
    fn entry(&self, raw: u32) -> u64 {
        self.mem.addr(((raw % self.entries) as usize) * 16)
    }
}

#[derive(Debug, Clone, Copy, Default)]
struct Vnic {
    rx: u16,
    cmpl: u16,
    mask: u32,
    configured: bool,
}

#[derive(Debug, Clone, Copy)]
struct Pending {
    due: Instant,
    addr: u64,
    seq: u16,
    req_type: u16,
    code: u16,
    len: usize,
    valid: bool,
    out_of_seq: bool,
}

/// The software NetXtreme.
pub struct BnxtModel {
    cfg: ModelConfig,
    generation: Gen,
    presence: Presence,
    window: [u32; 64],
    win_base: [u32; 3],
    db_lo: Option<u32>,
    pending: Option<Pending>,
    resp: Vec<u8>,
    faults: Vec<Fault>,
    // firmware
    registered: bool,
    events_fwd: [u32; 8],
    async_cr: Option<u16>,
    rings: BTreeMap<u16, Ring>,
    groups: BTreeMap<u32, (u16, u16, u16)>,
    vnics: BTreeMap<u32, Vnic>,
    filters: BTreeMap<u64, ([u8; 6], u32)>,
    stat_ctxs: BTreeSet<u32>,
    next_id: u32,
    // backing store (P5+): accepted, CFG_V2 instances seen, pages in use
    ctx_ok: bool,
    ctx_v2: BTreeMap<u16, BTreeSet<u16>>,
    ctx_pages: BTreeSet<u64>,
    ctx_cfgs: u32,
    link_up: bool,
    // health
    heartbeat_stopped: Option<u32>,
    freeze_heartbeat: bool,
    status: Option<u32>,
    reset_cnt: u32,
    rebooting_until: Option<Instant>,
    // observation
    commands: Vec<u16>,
    sent: Vec<Vec<u8>>,
    rx_queue: VecDeque<Vec<u8>>,
    vectors: BTreeSet<u16>,
    db_errors: u32,
    bad_requests: u32,
    reservations: u32,
    delivered: u64,
}

impl BnxtModel {
    /// A model with `cfg`.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let generation = gen_for(cfg.chip_num, 1, 0);
        let link_up = cfg.link_up;
        Self {
            cfg,
            generation,
            presence: Presence::new(BAR1 + BAR1_SIZE),
            window: [0; 64],
            win_base: [0; 3],
            db_lo: None,
            pending: None,
            resp: Vec::new(),
            faults: Vec::new(),
            registered: false,
            events_fwd: [0; 8],
            async_cr: None,
            rings: BTreeMap::new(),
            groups: BTreeMap::new(),
            vnics: BTreeMap::new(),
            filters: BTreeMap::new(),
            stat_ctxs: BTreeSet::new(),
            next_id: 1,
            ctx_ok: false,
            ctx_v2: BTreeMap::new(),
            ctx_pages: BTreeSet::new(),
            ctx_cfgs: 0,
            link_up,
            heartbeat_stopped: None,
            freeze_heartbeat: false,
            status: None,
            reset_cnt: 0,
            rebooting_until: None,
            commands: Vec::new(),
            sent: Vec::new(),
            rx_queue: VecDeque::new(),
            vectors: BTreeSet::new(),
            db_errors: 0,
            bad_requests: 0,
            reservations: 0,
            delivered: 0,
        }
    }

    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Arm a fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::HeartbeatStop => self.freeze_heartbeat = true,
            Fault::Status(s) => self.status = Some(s),
            _ => self.faults.push(f),
        }
    }
    /// Leave the bus: every read is all ones from now on.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Request types received, in order.
    #[must_use]
    pub fn commands(&self) -> &[u16] {
        &self.commands
    }
    /// Frames transmitted.
    #[must_use]
    pub fn sent(&self) -> &[Vec<u8>] {
        &self.sent
    }
    /// Doorbells that were malformed (bad key, missing `DBR_VALID` on P7,
    /// wrong epoch, an unknown ring).
    #[must_use]
    pub const fn db_errors(&self) -> u32 {
        self.db_errors
    }
    /// Requests the firmware refused as malformed.
    #[must_use]
    pub const fn bad_requests(&self) -> u32 {
        self.bad_requests
    }
    /// Rings allocated.
    #[must_use]
    pub fn rings(&self) -> usize {
        self.rings.len()
    }
    /// VNICs allocated.
    #[must_use]
    pub fn vnics(&self) -> usize {
        self.vnics.len()
    }
    /// L2 filters installed.
    #[must_use]
    pub fn filters(&self) -> usize {
        self.filters.len()
    }
    /// Is the driver registered?
    #[must_use]
    pub const fn registered(&self) -> bool {
        self.registered
    }
    /// FUNC_CFG reservations received.
    #[must_use]
    pub const fn reservations(&self) -> u32 {
        self.reservations
    }
    /// The backing store was configured and accepted (P5 and later).
    #[must_use]
    pub const fn backing_store_configured(&self) -> bool {
        self.ctx_ok
    }
    /// FUNC_BACKING_STORE_CFG / CFG_V2 requests accepted.
    #[must_use]
    pub const fn backing_store_cfgs(&self) -> u32 {
        self.ctx_cfgs
    }
    /// Context pages the firmware holds (tables and data).
    #[must_use]
    pub fn backing_store_pages(&self) -> usize {
        self.ctx_pages.len()
    }
    /// The chip resets the firmware has been through.
    #[must_use]
    pub const fn reset_count(&self) -> u32 {
        self.reset_cnt
    }

    // ------------------------------------------------------------------
    // Time-derived state
    // ------------------------------------------------------------------

    fn rebooting(&mut self, now: Instant) -> bool {
        match self.rebooting_until {
            Some(t) if now < t => true,
            Some(_) => {
                self.rebooting_until = None;
                false
            }
            None => false,
        }
    }

    fn heartbeat(&self, now: Instant) -> u32 {
        self.heartbeat_stopped.unwrap_or_else(|| {
            let p = self.cfg.heartbeat.as_nanos().max(1) as u64;
            (now.as_nanos() / p) as u32
        })
    }

    fn status_word(&mut self, now: Instant) -> u32 {
        if self.rebooting(now) {
            return 0x0001; // booting
        }
        self.status.unwrap_or(0x8000)
    }

    fn grc_read(&mut self, now: Instant, addr: u32) -> u32 {
        match addr {
            grc::HCOMM if self.cfg.hcomm => (0x0048_4353 << 8) | 1,
            a if a == grc::HCOMM + 4 && self.cfg.hcomm => grc::STATUS | 1,
            grc::STATUS => self.status_word(now),
            grc::HEARTBEAT => {
                if self.freeze_heartbeat {
                    self.freeze_heartbeat = false;
                    self.heartbeat_stopped = Some(self.heartbeat(now));
                }
                self.heartbeat(now)
            }
            grc::RESET_CNT => self.reset_cnt,
            _ => 0,
        }
    }

    fn grc_write(&mut self, cx: &Ctx, addr: u32, v: u32) {
        if addr == grc::RESET && v == 1 {
            self.chip_reset(cx.now());
        }
    }

    /// A chip reset: function state gone, the reset counter moves, the
    /// heartbeat and status recover, nothing answers for a while.
    fn chip_reset(&mut self, now: Instant) {
        self.reset_function();
        self.ctx_ok = false;
        self.ctx_v2.clear();
        self.ctx_pages.clear();
        self.registered = false;
        self.pending = None;
        self.heartbeat_stopped = None;
        self.freeze_heartbeat = false;
        self.status = None;
        self.reset_cnt += 1;
        self.rebooting_until = Some(now + self.cfg.reboot);
    }

    fn reset_function(&mut self) {
        self.rings.clear();
        self.groups.clear();
        self.vnics.clear();
        self.filters.clear();
        self.stat_ctxs.clear();
        self.async_cr = None;
        self.vectors.clear();
    }

    /// The firmware resets itself now (as [`Fault::FwReset`]).
    pub fn reset_firmware(&mut self, cx: &mut Ctx) {
        self.chip_reset(cx.now());
    }

    // ------------------------------------------------------------------
    // HWRM
    // ------------------------------------------------------------------

    fn trigger(&mut self, cx: &mut Ctx) {
        let now = cx.now();
        let mut req = Vec::with_capacity(256);
        for w in &self.window {
            req.extend_from_slice(&w.to_le_bytes());
        }
        if u16::from_le_bytes([req[2], req[3]]) == SHORT_REQ_SIGNATURE {
            let size = usize::from(u16::from_le_bytes([req[6], req[7]]));
            let addr = u64::from_le_bytes(req[8..16].try_into().unwrap());
            if !(16..=4096).contains(&size) || addr % 16 != 0 {
                self.bad_requests += 1;
                return;
            }
            let mut r = vec![0u8; size.max(256)];
            cx.read(BusAddr(addr), &mut r[..size]);
            req = r;
        } else if self.cfg.short_cmd && u16::from_le_bytes([req[0], req[1]]) != req_type::VER_GET {
            // Short-command firmware takes only VER_GET (which the host
            // sends before it knows) through the window.
            self.bad_requests += 1;
            return;
        }
        if self.rebooting(now) {
            return;
        }
        let rt = u16::from_le_bytes([req[0], req[1]]);
        let seq = u16::from_le_bytes([req[4], req[5]]);
        let resp_addr = u64::from_le_bytes(req[8..16].try_into().unwrap());
        self.commands.push(rt);
        if let Some(i) = self.faults.iter().position(|f| matches!(f, Fault::FwReset)) {
            self.faults.remove(i);
            self.chip_reset(now);
            return;
        }
        if let Some(i) = self
            .faults
            .iter()
            .position(|f| matches!(*f, Fault::Silent { req_type } if req_type == rt))
        {
            self.faults.remove(i);
            return;
        }
        let (code, body) = match self
            .faults
            .iter()
            .position(|f| matches!(*f, Fault::Fail { req_type, .. } if req_type == rt))
        {
            Some(i) => {
                let Fault::Fail { code, .. } = self.faults.remove(i) else {
                    unreachable!()
                };
                (code, vec![0u8; 16])
            }
            None => self.handle(cx, rt, &req),
        };
        let valid = match self
            .faults
            .iter()
            .position(|f| matches!(*f, Fault::NoValid { req_type } if req_type == rt))
        {
            Some(i) => {
                self.faults.remove(i);
                false
            }
            None => true,
        };
        let out_of_seq = match self.faults.iter().position(|f| *f == Fault::OutOfSeq) {
            Some(i) => {
                self.faults.remove(i);
                true
            }
            None => false,
        };
        self.resp = body;
        self.pending = Some(Pending {
            due: now + self.cfg.latency,
            addr: resp_addr,
            seq,
            req_type: rt,
            code,
            len: self.resp.len(),
            valid,
            out_of_seq,
        });
        cx.wake_at(now + self.cfg.latency);
    }

    fn respond(&mut self, cx: &mut Ctx, p: Pending) {
        let mut r = std::mem::take(&mut self.resp);
        let len = p.len;
        r[0..2].copy_from_slice(&p.code.to_le_bytes());
        r[2..4].copy_from_slice(&p.req_type.to_le_bytes());
        r[4..6].copy_from_slice(&p.seq.to_le_bytes());
        r[6..8].copy_from_slice(&(len as u16).to_le_bytes());
        let last = len - 1;
        r[last] = 0;
        // The body and header first, the valid byte last.
        cx.write(BusAddr(p.addr), &r);
        if p.valid {
            cx.write(BusAddr(p.addr + last as u64), &[1]);
        }
    }

    fn handle(&mut self, cx: &mut Ctx, rt: u16, q: &[u8]) -> (u16, Vec<u8>) {
        const OK: u16 = 0;
        const INVALID_PARAMS: u16 = 0x2;
        const NOT_SUPPORTED: u16 = 0xffff;
        const RESOURCE_ALLOC_ERROR: u16 = 0x4;
        let u8_ = |o: usize| q[o];
        let u16_ = |o: usize| u16::from_le_bytes([q[o], q[o + 1]]);
        let u32_ = |o: usize| u32::from_le_bytes(q[o..o + 4].try_into().unwrap());
        let u64_ = |o: usize| u64::from_le_bytes(q[o..o + 8].try_into().unwrap());
        let p5 = self.generation.is_p5_plus();
        let out = |n: usize| vec![0u8; n];
        match rt {
            req_type::VER_GET => {
                let mut r = out(0xb0);
                let c = &self.cfg;
                r[8] = c.intf.0;
                r[9] = c.intf.1;
                r[10] = c.intf.2;
                r[0x0c] = c.fw.0 as u8;
                r[0x0d] = c.fw.1 as u8;
                r[0x0e] = c.fw.2 as u8;
                r[0x0f] = c.fw.3 as u8;
                let mut caps = 0x10u32; // KONG
                if c.short_cmd {
                    caps |= 0x4 | 0x8;
                }
                r[0x18..0x1c].copy_from_slice(&caps.to_le_bytes());
                r[0x70..0x72].copy_from_slice(&c.chip_num.to_le_bytes());
                r[0x72] = 1; // chip_rev
                r[0x76..0x78].copy_from_slice(&c.max_req_win_len.to_le_bytes());
                r[0x78..0x7a].copy_from_slice(&704u16.to_le_bytes());
                r[0x7a..0x7c].copy_from_slice(&c.def_req_timeout.to_le_bytes());
                r[0x88..0x8a].copy_from_slice(&c.fw.0.to_le_bytes());
                r[0x8a..0x8c].copy_from_slice(&c.fw.1.to_le_bytes());
                r[0x8c..0x8e].copy_from_slice(&c.fw.2.to_le_bytes());
                r[0x8e..0x90].copy_from_slice(&c.fw.3.to_le_bytes());
                r[0xa8..0xaa].copy_from_slice(&c.max_ext_req_len.to_le_bytes());
                (OK, r)
            }
            req_type::FUNC_RESET => {
                self.reset_function();
                (OK, out(16))
            }
            req_type::FUNC_QCAPS => {
                let mut r = out(0x90);
                let mut flags = 0x1u32; // push mode
                if self.cfg.error_recovery {
                    flags |= 0x80_0000 | 0x40_0000;
                }
                if self.cfg.roce {
                    flags |= 0x10; // ROCE_V2_SUPPORTED
                }
                // flags_ext: BS_V2_SUPPORTED on Thor 2.
                let ext: u32 = if self.generation == Gen::P7 {
                    0x400_0000
                } else {
                    0
                };
                r[0x50..0x54].copy_from_slice(&ext.to_le_bytes());
                r[0x08..0x0a].copy_from_slice(&1u16.to_le_bytes());
                r[0x0c..0x10].copy_from_slice(&flags.to_le_bytes());
                r[0x10..0x16].copy_from_slice(&self.cfg.mac);
                for (o, v) in [
                    (0x16, 16u16),
                    (0x18, 64),
                    (0x1a, 16),
                    (0x1c, 16),
                    (0x1e, 32),
                    (0x20, 16),
                    (0x26, 64),
                ] {
                    r[o..o + 2].copy_from_slice(&v.to_le_bytes());
                }
                r[0x48..0x4c].copy_from_slice(&16u32.to_le_bytes());
                (OK, r)
            }
            req_type::FUNC_QCFG => {
                let mut r = out(0xb0);
                r[0x08..0x0a].copy_from_slice(&1u16.to_le_bytes());
                r[0x10..0x16].copy_from_slice(&self.cfg.mac);
                r[0x26..0x28].copy_from_slice(&1518u16.to_le_bytes());
                r[0x2e..0x30].copy_from_slice(&9500u16.to_le_bytes());
                r[0x4c..0x4e].copy_from_slice(&128u16.to_le_bytes());
                let legacy_kb: u16 = if self.generation == Gen::P7 { 64 } else { 0 };
                r[0x54..0x56].copy_from_slice(&legacy_kb.to_le_bytes());
                (OK, r)
            }
            req_type::FUNC_CFG => {
                let en = u32_(0x18);
                if en & 0x4000 != 0 {
                    let cr = u16_(0x50);
                    let want = if p5 { Kind::Nq } else { Kind::Cmpl };
                    if self.rings.get(&cr).map(|r| r.kind) != Some(want) {
                        self.bad_requests += 1;
                        return (INVALID_PARAMS, out(16));
                    }
                    self.async_cr = Some(cr);
                }
                if en & !0x4000 != 0 {
                    self.reservations += 1;
                }
                (OK, out(16))
            }
            req_type::FUNC_RESOURCE_QCAPS => {
                if !self.cfg.new_rm {
                    return (NOT_SUPPORTED, out(16));
                }
                let mut r = out(0x58);
                r[0x0a..0x0c].copy_from_slice(&64u16.to_le_bytes());
                for o in (0x0e..0x2e).step_by(4) {
                    r[o..o + 2].copy_from_slice(&1u16.to_le_bytes());
                    r[o + 2..o + 4].copy_from_slice(&64u16.to_le_bytes());
                }
                (OK, r)
            }
            req_type::FUNC_DRV_RGTR => {
                for (i, w) in self.events_fwd.iter_mut().enumerate() {
                    *w = u32_(0x48 + 4 * i);
                }
                if u16_(0x18) != 0x24 || u32_(0x14) & 0x13 != 0x13 {
                    self.bad_requests += 1;
                    return (INVALID_PARAMS, out(16));
                }
                self.registered = true;
                (OK, out(16))
            }
            req_type::FUNC_DRV_UNRGTR => {
                self.registered = false;
                (OK, out(16))
            }
            req_type::ERROR_RECOVERY_QCFG => {
                if !self.cfg.error_recovery {
                    return (NOT_SUPPORTED, out(16));
                }
                let mut r = out(0xd0);
                let w = |r: &mut Vec<u8>, o: usize, v: u32| {
                    r[o..o + 4].copy_from_slice(&v.to_le_bytes());
                };
                w(&mut r, 0x08, 0x1); // HOST
                w(&mut r, 0x0c, 10); // poll every second
                w(&mut r, 0x10, 1); // master waits 100 ms
                w(&mut r, 0x14, 2); // others 200 ms
                w(&mut r, 0x18, 5); // 500 ms after a reset
                w(&mut r, 0x1c, 30); // at most 3 s
                w(&mut r, 0x20, grc::STATUS | 1);
                w(&mut r, 0x24, grc::HEARTBEAT | 1);
                w(&mut r, 0x28, grc::RESET_CNT | 1);
                r[0x37] = 1;
                w(&mut r, 0x38, grc::RESET | 1);
                w(&mut r, 0x78, 1);
                r[0xb8] = 10;
                (OK, r)
            }
            req_type::PORT_PHY_QCFG => {
                let mut r = out(0x70);
                if self.link_up {
                    r[0x08] = 2;
                    r[0x0a..0x0c].copy_from_slice(&self.cfg.link_speed.to_le_bytes());
                    r[0x36] = 1;
                    r[0x0d] = 3;
                }
                (OK, r)
            }
            req_type::QUEUE_QPORTCFG => {
                let mut r = out(0xa8);
                r[0x08] = self.cfg.max_queues;
                r[0x0f] = 0;
                (OK, r)
            }
            req_type::FUNC_BACKING_STORE_QCAPS => {
                if !p5 || self.generation == Gen::P7 {
                    return (NOT_SUPPORTED, out(16));
                }
                (OK, backing::qcaps(&self.ctx_types()))
            }
            req_type::FUNC_BACKING_STORE_QCAPS_V2 => {
                if self.generation != Gen::P7 {
                    return (NOT_SUPPORTED, out(16));
                }
                (OK, backing::qcaps_v2(&self.ctx_types(), u16_(0x10)))
            }
            req_type::FUNC_BACKING_STORE_CFG => self.backing_store_cfg(cx, q),
            req_type::FUNC_BACKING_STORE_CFG_V2 => self.backing_store_cfg_v2(cx, q),
            req_type::RING_ALLOC | req_type::STAT_CTX_ALLOC | req_type::VNIC_ALLOC
                if p5 && !self.ctx_ok =>
            {
                // Thor keeps these contexts in host memory: nothing to
                // allocate them in before FUNC_BACKING_STORE_CFG.
                self.bad_requests += 1;
                (RESOURCE_ALLOC_ERROR, out(16))
            }
            req_type::RING_ALLOC => self.ring_alloc(cx, q),
            req_type::RING_FREE => {
                let id = u16_(0x12);
                let ty = u8_(0x10);
                match self.rings.get(&id) {
                    Some(r) if kind_of(ty) == Some(r.kind) => {
                        self.rings.remove(&id);
                        if self.async_cr == Some(id) {
                            self.async_cr = None;
                        }
                        (OK, out(16))
                    }
                    _ => {
                        self.bad_requests += 1;
                        (INVALID_PARAMS, out(16))
                    }
                }
            }
            req_type::RING_GRP_ALLOC => {
                if p5 {
                    return (NOT_SUPPORTED, out(16));
                }
                let (cr, rr, ar) = (u16_(0x10), u16_(0x12), u16_(0x14));
                let ok = self.rings.get(&cr).map(|r| r.kind) == Some(Kind::Cmpl)
                    && self.rings.get(&rr).map(|r| r.kind) == Some(Kind::Rx)
                    && (ar == 0xffff || self.rings.contains_key(&ar));
                if !ok {
                    self.bad_requests += 1;
                    return (INVALID_PARAMS, out(16));
                }
                let id = self.alloc_id();
                self.groups.insert(id, (cr, rr, ar));
                let mut r = out(16);
                r[8..12].copy_from_slice(&id.to_le_bytes());
                (OK, r)
            }
            req_type::RING_GRP_FREE => {
                if self.groups.remove(&u32_(0x10)).is_none() {
                    self.bad_requests += 1;
                    return (INVALID_PARAMS, out(16));
                }
                (OK, out(16))
            }
            req_type::STAT_CTX_ALLOC => {
                if u64_(0x10) == 0 {
                    self.bad_requests += 1;
                    return (INVALID_PARAMS, out(16));
                }
                let id = self.alloc_id();
                self.stat_ctxs.insert(id);
                let mut r = out(16);
                r[8..12].copy_from_slice(&id.to_le_bytes());
                (OK, r)
            }
            req_type::STAT_CTX_FREE => {
                if !self.stat_ctxs.remove(&u32_(0x10)) {
                    self.bad_requests += 1;
                    return (INVALID_PARAMS, out(16));
                }
                (OK, out(16))
            }
            req_type::VNIC_ALLOC => {
                let id = self.alloc_id();
                self.vnics.insert(id, Vnic::default());
                let mut r = out(16);
                r[8..12].copy_from_slice(&id.to_le_bytes());
                (OK, r)
            }
            req_type::VNIC_FREE => {
                let id = u32_(0x10);
                if self.vnics.remove(&id).is_none() {
                    self.bad_requests += 1;
                    return (INVALID_PARAMS, out(16));
                }
                self.filters.retain(|_, (_, v)| *v != id);
                (OK, out(16))
            }
            req_type::VNIC_CFG => {
                let id = u32::from(u16_(0x18));
                let en = u32_(0x14);
                let target = if p5 {
                    let (rx, cq) = (u16_(0x24), u16_(0x26));
                    (en & 0x60 == 0x60
                        && self.rings.get(&rx).map(|r| r.kind) == Some(Kind::Rx)
                        && self.rings.get(&cq).map(|r| r.kind) == Some(Kind::Cmpl))
                    .then_some((rx, cq))
                } else {
                    let g = u32::from(u16_(0x1a));
                    if en & 0x1 == 0 {
                        None
                    } else {
                        self.groups.get(&g).map(|&(cr, rr, _)| (rr, cr))
                    }
                };
                if let (Some(v), Some((rx, cq))) = (self.vnics.get_mut(&id), target) {
                    v.rx = rx;
                    v.cmpl = cq;
                    v.configured = true;
                    (OK, out(16))
                } else {
                    self.bad_requests += 1;
                    (INVALID_PARAMS, out(16))
                }
            }
            req_type::CFA_L2_FILTER_ALLOC => {
                let vnic = u32::from(u16_(0x4e));
                let en = u32_(0x14);
                let mac: [u8; 6] = q[0x18..0x1e].try_into().unwrap();
                if en & 0x8003 != 0x8003
                    || !self.vnics.contains_key(&vnic)
                    || q[0x20..0x26] != [0xff; 6]
                {
                    self.bad_requests += 1;
                    return (INVALID_PARAMS, out(0x18));
                }
                let id = u64::from(self.alloc_id()) | 0x1_0000_0000;
                self.filters.insert(id, (mac, vnic));
                let mut r = out(0x18);
                r[8..16].copy_from_slice(&id.to_le_bytes());
                (OK, r)
            }
            req_type::CFA_L2_FILTER_FREE => {
                if self.filters.remove(&u64_(0x10)).is_none() {
                    self.bad_requests += 1;
                    return (INVALID_PARAMS, out(16));
                }
                (OK, out(16))
            }
            req_type::CFA_L2_SET_RX_MASK => {
                if let Some(v) = self.vnics.get_mut(&u32_(0x10)) {
                    v.mask = u32_(0x14);
                    (OK, out(16))
                } else {
                    self.bad_requests += 1;
                    (INVALID_PARAMS, out(16))
                }
            }
            _ => (NOT_SUPPORTED, out(16)),
        }
    }

    fn ctx_types(&self) -> Vec<backing::TypeCaps> {
        let fp = self.cfg.max_queues.min(8);
        backing::types(self.cfg.roce, fp, self.generation == Gen::P7)
    }

    /// FUNC_BACKING_STORE_CFG (P5): every L2 table and the TQM rings
    /// (slow path plus one per CoS queue) must be enabled and well formed;
    /// MR/AV and TIM are checked when enabled.
    fn backing_store_cfg(&mut self, cx: &Ctx, q: &[u8]) -> (u16, Vec<u8>) {
        let bad = |m: &mut Self| {
            m.bad_requests += 1;
            (0x2u16, vec![0u8; 16])
        };
        if !self.generation.is_p5_plus() || self.generation == Gen::P7 {
            return (0xffff, vec![0u8; 16]);
        }
        let u16_ = |o: usize| u16::from_le_bytes([q[o], q[o + 1]]);
        let u32_ = |o: usize| u32::from_le_bytes(q[o..o + 4].try_into().unwrap());
        let u64_ = |o: usize| u64::from_le_bytes(q[o..o + 8].try_into().unwrap());
        let en = u32_(0x14);
        let ts = self.ctx_types();
        let fp = u32::from(self.cfg.max_queues.min(8));
        let need = 0x1f | (((1u32 << (fp + 1)) - 1) << 5);
        if en & need != need {
            return bad(self);
        }
        // (enable, attr/dir slot, num slot, entry-size offset, type)
        let mut tables: Vec<(u32, usize, Option<usize>, usize, u16)> = vec![
            (0x1, 0, Some(0), 0xe8, 0),
            (0x2, 1, Some(1), 0xec, 1),
            (0x4, 2, Some(2), 0xf0, 2),
            (0x8, 3, None, 0xf6, 3),
            (0x10, 4, Some(3), 0xf8, 4),
            (0x4000, 14, Some(13), 0xfc, 0xe),
            (0x8000, 15, Some(14), 0xfe, 0xf),
        ];
        for i in 0..=8usize {
            let ty = if i == 0 { 5 } else { 6 };
            tables.push((0x20 << i, 5 + i, Some(4 + i), 0xfa, ty));
        }
        let mut seen = BTreeSet::new();
        for (bit, slot, num, es_off, ty) in tables {
            if en & bit == 0 {
                continue;
            }
            let Some(c) = ts.iter().find(|c| c.ty == ty) else {
                return bad(self);
            };
            let entries = match num {
                Some(n) => u32_(0xa8 + 4 * n),
                None => u32::from(u16_(0xf2)) + u32::from(u16_(0xf4)),
            };
            if ty == 0 && (u16_(0xe6) != c.split[0] as u16 || u16_(0xe4) != c.split[1] as u16) {
                return bad(self);
            }
            let r = backing::check_table(
                cx,
                c,
                q[0x18 + slot],
                u64_(0x28 + 8 * slot),
                entries,
                u16_(es_off),
                &mut seen,
            );
            if r.is_err() {
                return bad(self);
            }
        }
        self.ctx_pages = seen;
        self.ctx_ok = true;
        self.ctx_cfgs += 1;
        (0, vec![0u8; 16])
    }

    /// FUNC_BACKING_STORE_CFG_V2 (P7): one type and instance per request;
    /// `BS_CFG_ALL_DONE` is accepted once every L2 type (and every fast-path
    /// TQM instance) has been configured.
    fn backing_store_cfg_v2(&mut self, cx: &Ctx, q: &[u8]) -> (u16, Vec<u8>) {
        let bad = |m: &mut Self| {
            m.bad_requests += 1;
            (0x2u16, vec![0u8; 16])
        };
        if self.generation != Gen::P7 {
            return (0xffff, vec![0u8; 16]);
        }
        let u16_ = |o: usize| u16::from_le_bytes([q[o], q[o + 1]]);
        let u32_ = |o: usize| u32::from_le_bytes(q[o..o + 4].try_into().unwrap());
        let u64_ = |o: usize| u64::from_le_bytes(q[o..o + 8].try_into().unwrap());
        if self.ctx_ok {
            // A new configuration replaces the old one.
            self.ctx_ok = false;
            self.ctx_v2.clear();
            self.ctx_pages.clear();
        }
        let (ty, inst, flags) = (u16_(0x10), u16_(0x12), u32_(0x14));
        let ts = self.ctx_types();
        let Some(c) = ts.iter().find(|c| c.ty == ty) else {
            return bad(self);
        };
        let bmap = if c.bmap == 0 { 1 } else { c.bmap };
        if inst >= 32 || bmap & (1 << inst) == 0 {
            return bad(self);
        }
        if self.ctx_v2.get(&ty).is_some_and(|s| s.contains(&inst)) {
            return bad(self);
        }
        let mut seen = std::mem::take(&mut self.ctx_pages);
        let r = backing::check_table(
            cx,
            c,
            q[0x26],
            u64_(0x18),
            u32_(0x20),
            u16_(0x24),
            &mut seen,
        );
        self.ctx_pages = seen;
        if r.is_err() {
            return bad(self);
        }
        self.ctx_v2.entry(ty).or_default().insert(inst);
        self.ctx_cfgs += 1;
        if flags & 0x2 != 0 {
            let complete = ts.iter().filter(|c| c.ty <= 6).all(|c| {
                let want = if c.bmap == 0 {
                    1
                } else {
                    c.bmap.count_ones() as usize
                };
                self.ctx_v2.get(&c.ty).map_or(0, BTreeSet::len) == want
            });
            if !complete {
                return bad(self);
            }
            self.ctx_ok = true;
        }
        (0, vec![0u8; 16])
    }

    fn alloc_id(&mut self) -> u32 {
        let id = self.next_id;
        self.next_id += 1;
        id
    }

    fn ring_alloc(&mut self, cx: &mut Ctx, q: &[u8]) -> (u16, Vec<u8>) {
        let u16_ = |o: usize| u16::from_le_bytes([q[o], q[o + 1]]);
        let u32_ = |o: usize| u32::from_le_bytes(q[o..o + 4].try_into().unwrap());
        let u64_ = |o: usize| u64::from_le_bytes(q[o..o + 8].try_into().unwrap());
        let bad = |m: &mut Self| {
            m.bad_requests += 1;
            (0x2u16, vec![0u8; 16])
        };
        let p5 = self.generation.is_p5_plus();
        let en = u32_(0x10);
        let Some(kind) = kind_of(q[0x14]) else {
            return bad(self);
        };
        let entries = u32_(0x28);
        if entries < 2 || !entries.is_power_of_two() {
            return bad(self);
        }
        let addr = u64_(0x18);
        let mem = match q[0x25] {
            0 => {
                if entries as usize * 16 > 4096 || addr % 4096 != 0 {
                    return bad(self);
                }
                Mem::Flat(addr)
            }
            1 => {
                let pages = (entries as usize * 16).div_ceil(4096);
                let mut p = Vec::with_capacity(pages);
                for i in 0..pages {
                    let mut b = [0u8; 8];
                    cx.read(BusAddr(addr + 8 * i as u64), &mut b);
                    let e = u64::from_le_bytes(b);
                    // P5 ring PTEs carry VALID; before P5 they carry nothing.
                    if p5 && e & 1 == 0 {
                        return bad(self);
                    }
                    p.push(e);
                }
                Mem::Pages(p)
            }
            _ => return bad(self),
        };
        let mut r = Ring::new(kind, mem, entries, u16_(0x2c));
        let nq_valid = en & 0x80 != 0;
        let nq = u16_(0x36);
        let is = |m: &Self, id: u16, k: Kind| m.rings.get(&id).map(|r| r.kind) == Some(k);
        match kind {
            Kind::Nq if !p5 => return bad(self),
            Kind::Cmpl if p5 => {
                if !nq_valid || !is(self, nq, Kind::Nq) {
                    return bad(self);
                }
                r.nq = Some(nq);
                r.handle = u64_(0x50);
            }
            Kind::Tx => {
                let c = u16_(0x2e);
                if !is(self, c, Kind::Cmpl) {
                    return bad(self);
                }
                r.cmpl = c;
            }
            Kind::Rx | Kind::Agg if p5 => {
                if en & 0x180 != 0x180 || !is(self, nq, Kind::Nq) || u16_(0x32) == 0 {
                    return bad(self);
                }
                r.nq = Some(nq);
                r.buf_size = u16_(0x32);
                if kind == Kind::Agg {
                    let rx = u16_(0x34);
                    if en & 0x40 == 0 || !is(self, rx, Kind::Rx) {
                        return bad(self);
                    }
                    r.rx = rx;
                }
            }
            _ => {}
        }
        let id = self.alloc_id() as u16;
        self.rings.insert(id, r);
        let mut o = vec![0u8; 16];
        o[8..10].copy_from_slice(&id.to_le_bytes());
        (0, o)
    }

    // ------------------------------------------------------------------
    // Doorbells
    // ------------------------------------------------------------------

    fn doorbell_narrow(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        let lid = (off / 0x80) as u16;
        let key = v >> 28;
        let idx = v & 0xff_ffff;
        let kind = match key {
            0 => Kind::Tx,
            1 => Kind::Rx,
            2 => Kind::Cmpl,
            _ => {
                self.db_errors += 1;
                return;
            }
        };
        // RX and AGG share the RX key: the logical id tells them apart.
        let found = self.rings.iter().find_map(|(id, r)| {
            let k = if r.kind == Kind::Agg {
                Kind::Rx
            } else {
                r.kind
            };
            (k == kind && r.logical_id == lid).then_some(*id)
        });
        let Some(id) = found else {
            self.db_errors += 1;
            return;
        };
        match kind {
            Kind::Cmpl => {
                if v & (1 << 26) == 0 {
                    self.db_errors += 1;
                    return;
                }
                let arm = v & (1 << 27) == 0;
                self.consume(cx, id, idx, arm, 0);
            }
            _ => self.produce(cx, id, idx, None),
        }
    }

    fn doorbell_wide(&mut self, cx: &mut Ctx, v: u64) {
        let d = WideDb::decode(v);
        let p7 = self.generation == Gen::P7;
        if !d.l2 || d.valid != p7 {
            self.db_errors += 1;
            return;
        }
        let Some(r) = self.rings.get(&d.xid) else {
            self.db_errors += 1;
            return;
        };
        let epoch = p7.then_some(d.epoch);
        let (kind, entries) = (r.kind, r.entries);
        let idx = d.idx & (entries - 1);
        match (d.ty, kind) {
            (0x0, Kind::Tx) | (0x2, Kind::Rx | Kind::Agg) => self.produce(cx, d.xid, idx, epoch),
            (0x4, Kind::Cmpl) | (0xa | 0xe, Kind::Nq) => {
                self.check_epoch(d.xid, idx, epoch, false);
                self.consume(cx, d.xid, idx, false, d.toggle);
            }
            (0x6, Kind::Cmpl) | (0xb, Kind::Nq) => {
                self.check_epoch(d.xid, idx, epoch, false);
                self.consume(cx, d.xid, idx, true, d.toggle);
            }
            _ => self.db_errors += 1,
        }
    }

    /// On P7 the epoch must be the wrap parity of the raw index the host
    /// means (producer: the new producer; consumer: the new consumer).
    fn check_epoch(&mut self, id: u16, idx: u32, epoch: Option<bool>, producer: bool) {
        let Some(e) = epoch else { return };
        let Some(r) = self.rings.get(&id) else { return };
        let base = if producer { r.prod } else { r.cons };
        let raw = advance_to(base, idx, r.entries);
        if e != ((raw / r.entries) & 1 == 1) {
            self.db_errors += 1;
        }
    }

    fn consume(&mut self, cx: &mut Ctx, id: u16, idx: u32, arm: bool, toggle: u8) {
        let Some(r) = self.rings.get_mut(&id) else {
            return;
        };
        r.cons = advance_to(r.cons, idx, r.entries);
        if r.toggle != toggle && self.generation == Gen::P7 && arm && r.kind == Kind::Cmpl {
            self.db_errors += 1;
        }
        let lid = r.logical_id;
        let kind = r.kind;
        if arm {
            r.armed = true;
            self.vectors.remove(&lid);
            // Work already waiting notifies at once.
            if r.cons != r.prod {
                match kind {
                    Kind::Cmpl if self.generation.is_p5_plus() => self.notify_nq(cx, id),
                    _ => {
                        r.armed = false;
                        self.vectors.insert(lid);
                    }
                }
            }
        }
    }

    fn produce(&mut self, cx: &mut Ctx, id: u16, idx: u32, epoch: Option<bool>) {
        self.check_epoch(id, idx, epoch, true);
        let Some(r) = self.rings.get_mut(&id) else {
            return;
        };
        r.prod = advance_to(r.prod, idx, r.entries);
        if r.kind == Kind::Tx {
            self.transmit(cx, id);
        } else {
            self.deliver(cx);
        }
    }

    // ------------------------------------------------------------------
    // Data path
    // ------------------------------------------------------------------

    fn read_bd(cx: &Ctx, r: &Ring, raw: u32) -> [u8; 16] {
        let mut b = [0u8; 16];
        cx.read(BusAddr(r.entry(raw)), &mut b);
        b
    }

    fn transmit(&mut self, cx: &mut Ctx, id: u16) {
        loop {
            let r = &self.rings[&id];
            if r.cons == r.prod {
                return;
            }
            let first = Self::read_bd(cx, r, r.cons);
            let w = TxBdWord::decode(u32::from_le_bytes(first[..4].try_into().unwrap()));
            let opaque = u32::from_le_bytes(first[4..8].try_into().unwrap());
            let bds = u32::from(w.bds.max(1));
            if r.prod.wrapping_sub(r.cons) < bds {
                return; // not all of the send is posted yet
            }
            let mut frame = Vec::new();
            let mut take = |cx: &Ctx, b: &[u8; 16]| {
                let len = u32::from_le_bytes(b[..4].try_into().unwrap()) >> 16;
                let addr = u64::from_le_bytes(b[8..].try_into().unwrap());
                let mut d = vec![0u8; len as usize];
                cx.read(BusAddr(addr), &mut d);
                frame.extend_from_slice(&d);
            };
            take(cx, &first);
            let mut k = 1;
            if w.long {
                k = 2; // the extension carries no buffer
            }
            let mut ended = w.end;
            while k < bds {
                let b = Self::read_bd(cx, r, r.cons.wrapping_add(k));
                ended = u32::from_le_bytes(b[..4].try_into().unwrap()) & (1 << 6) != 0;
                take(cx, &b);
                k += 1;
            }
            let (opq_idx, opq_bds) = split_tx_opaque(opaque);
            let malformed =
                !ended || u32::from(opq_bds) != bds || u32::from(opq_idx) != r.cons % r.entries;
            let cmpl = r.cmpl;
            let no_cmpl = w.no_cmpl;
            let r = self.rings.get_mut(&id).unwrap();
            r.cons = r.cons.wrapping_add(bds);
            if malformed {
                self.db_errors += 1;
            }
            self.sent.push(frame.clone());
            if self.cfg.loopback {
                self.rx_queue.push_back(frame);
            }
            if !no_cmpl {
                let e = TxCmpl {
                    kind: cmp_type::TX_L2,
                    opaque,
                    error: malformed,
                    errors: u16::from(malformed),
                    sq_cons_idx: 0,
                };
                self.post_cmpl(cx, cmpl, |v| vec![e.encode(v)]);
            }
            if self.cfg.loopback {
                self.deliver(cx);
            }
        }
    }

    /// Write entries to completion ring `id` (each built for the valid bit
    /// of its position), then notify if it is armed.
    fn post_cmpl(&mut self, cx: &mut Ctx, id: u16, build: impl Fn(bool) -> Vec<[u8; 16]>) {
        let Some(r) = self.rings.get(&id) else { return };
        let entries = build(true).len() as u32;
        if r.prod.wrapping_sub(r.cons) + entries > r.entries {
            self.db_errors += 1; // the host did not keep up: overflow
            return;
        }
        let (prod, size) = (r.prod, r.entries);
        let es: Vec<Vec<[u8; 16]>> = (0..entries)
            .map(|i| build(v_for(prod.wrapping_add(i), size)))
            .collect();
        for i in 0..entries {
            let e = es[i as usize][i as usize];
            let addr = self.rings[&id].entry(prod.wrapping_add(i));
            cx.write(BusAddr(addr), &e);
        }
        let r = self.rings.get_mut(&id).unwrap();
        r.prod = prod.wrapping_add(entries);
        if r.armed {
            if self.generation.is_p5_plus() && r.kind == Kind::Cmpl {
                self.notify_nq(cx, id);
            } else {
                r.armed = false;
                self.vectors.insert(r.logical_id);
            }
        }
    }

    fn notify_nq(&mut self, cx: &mut Ctx, cq: u16) {
        let (nq, handle, toggle) = {
            let r = self.rings.get_mut(&cq).unwrap();
            r.armed = false;
            r.toggle = (r.toggle + 1) & 3;
            (r.nq, r.handle, r.toggle)
        };
        let Some(nq) = nq else { return };
        let n = NqCn { handle, toggle };
        self.post_cmpl(cx, nq, |v| vec![n.encode(v)]);
    }

    /// Receive `frame` from the wire. `false` when nothing takes it (no
    /// VNIC accepts it, the link is down).
    pub fn inject_frame(&mut self, cx: &mut Ctx, frame: &[u8]) -> bool {
        if !self.link_up {
            return false;
        }
        let before = self.delivered;
        self.rx_queue.push_back(frame.to_vec());
        self.deliver(cx);
        self.delivered > before || !self.rx_queue.is_empty()
    }

    fn vnic_for(&self, frame: &[u8]) -> Option<Vnic> {
        let dst: [u8; 6] = frame.get(..6)?.try_into().ok()?;
        for (mac, v) in self.filters.values() {
            if *mac == dst
                && let Some(n) = self.vnics.get(v)
                && n.configured
            {
                return Some(*n);
            }
        }
        self.vnics.values().copied().find(|n| {
            n.configured && (n.mask & 0x10 != 0 || (dst == [0xff; 6] && n.mask & 0x8 != 0))
        })
    }

    fn deliver(&mut self, cx: &mut Ctx) {
        while let Some(frame) = self.rx_queue.front().cloned() {
            let Some(v) = self.vnic_for(&frame) else {
                self.rx_queue.pop_front();
                continue;
            };
            let Some(rx) = self.rings.get(&v.rx).cloned() else {
                self.rx_queue.pop_front();
                continue;
            };
            if rx.cons == rx.prod {
                return; // no buffer: wait for a doorbell
            }
            let bd = Self::read_bd(cx, &rx, rx.cons);
            let blen = (u32::from_le_bytes(bd[..4].try_into().unwrap()) >> 16) as usize;
            let addr = u64::from_le_bytes(bd[8..].try_into().unwrap());
            let opaque = u32::from_le_bytes(bd[4..8].try_into().unwrap());
            // P5: the RX_AGG ring naming this RX ring; before P5 the
            // aggregation ring is an RX-typed ring its group names.
            let agg_id = if self.generation.is_p5_plus() {
                self.rings
                    .iter()
                    .find_map(|(id, r)| (r.kind == Kind::Agg && r.rx == v.rx).then_some(*id))
            } else {
                self.groups
                    .values()
                    .find(|g| g.1 == v.rx && g.2 != 0xffff)
                    .map(|g| g.2)
            };
            let first = frame.len().min(blen);
            let mut aggs = Vec::new();
            let mut rest = &frame[first..];
            if !rest.is_empty() {
                let Some(aid) = agg_id else {
                    self.rx_queue.pop_front(); // too long and nowhere to spill
                    continue;
                };
                let mut a = self.rings[&aid].clone();
                while !rest.is_empty() {
                    if a.cons == a.prod {
                        return; // wait for aggregation buffers
                    }
                    let b = Self::read_bd(cx, &a, a.cons);
                    let len = (u32::from_le_bytes(b[..4].try_into().unwrap()) >> 16) as usize;
                    let n = rest.len().min(len);
                    let op = u32::from_le_bytes(b[4..8].try_into().unwrap());
                    let dst = u64::from_le_bytes(b[8..].try_into().unwrap());
                    aggs.push((dst, rest[..n].to_vec(), op));
                    rest = &rest[n..];
                    a.cons = a.cons.wrapping_add(1);
                }
                self.rings.get_mut(&aid).unwrap().cons = a.cons;
            }
            self.rx_queue.pop_front();
            self.delivered += 1;
            cx.write(BusAddr(addr), &frame[..first]);
            for (dst, d, _) in &aggs {
                cx.write(BusAddr(*dst), d);
            }
            self.rings.get_mut(&v.rx).unwrap().cons = rx.cons.wrapping_add(1);
            let crc = match self.faults.iter().position(|f| *f == Fault::RxCrc) {
                Some(i) => {
                    self.faults.remove(i);
                    true
                }
                None => false,
            };
            let c = RxCmpl {
                kind: cmp_type::RX_L2,
                len: first as u16,
                flags: RxCmpl::RSS_VALID,
                opaque,
                agg_bufs: aggs.len() as u8,
                rss_hash_type: 0,
                rss_hash: frame.iter().fold(0x811c_9dc5u32, |h, b| {
                    (h ^ u32::from(*b)).wrapping_mul(0x0100_0193)
                }),
                flags2: bnxt::wire::cmpl::rx_flags2::L4_CS_CALC,
                meta: 0,
                errors: if crc { rx_err::CRC } else { 0 },
            };
            let aggc: Vec<AggCmpl> = aggs
                .iter()
                .map(|(_, d, op)| AggCmpl {
                    len: d.len() as u16,
                    opaque: *op,
                })
                .collect();
            self.post_cmpl(cx, v.cmpl, |v| {
                let (a, b) = c.encode(v);
                let mut out = vec![a, b];
                out.extend(aggc.iter().map(|g| g.encode(v)));
                out
            });
        }
    }

    // ------------------------------------------------------------------
    // Events
    // ------------------------------------------------------------------

    /// Deliver an async event to the async event ring, if the driver asked
    /// for this event id and named a ring.
    pub fn send_event(&mut self, cx: &mut Ctx, e: AsyncCmpl) -> bool {
        let id = usize::from(e.event_id);
        if id >= 256 || self.events_fwd[id / 32] & (1 << (id % 32)) == 0 {
            return false;
        }
        let Some(cr) = self.async_cr else {
            return false;
        };
        self.post_cmpl(cx, cr, |v| vec![e.encode(v)]);
        true
    }

    /// Change the link and announce it (`LINK_STATUS_CHANGE`).
    pub fn set_link(&mut self, cx: &mut Ctx, up: bool) -> bool {
        self.link_up = up;
        self.send_event(
            cx,
            AsyncCmpl {
                event_id: event_id::LINK_STATUS_CHANGE,
                data1: u32::from(up),
                data2: 0,
                timestamp_lo: 0,
                timestamp_hi: 0,
            },
        )
    }
}

/// The raw index at or after `base` whose low bits are `idx`.
fn advance_to(base: u32, idx: u32, entries: u32) -> u32 {
    let mask = entries - 1;
    base.wrapping_add(idx.wrapping_sub(base) & mask)
}

fn kind_of(ty: u8) -> Option<Kind> {
    Some(match ty {
        0 => Kind::Cmpl,
        1 => Kind::Tx,
        2 => Kind::Rx,
        4 => Kind::Agg,
        5 => Kind::Nq,
        _ => return None,
    })
}

impl Device for BnxtModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        let now = cx.now();
        if offset >= BAR1 || offset >= BAR0_SIZE {
            return 0;
        }
        let v = match offset & !3 {
            o @ 0x000..=0x0fc => self.window[o / 4],
            o @ 0x400..=0x408 => self.win_base[(o - 0x400) / 4],
            0x520 => self.status_word(now),
            o @ 0x1000..=0x3ffc => {
                let n = o / 0x1000 - 1;
                let a = self.win_base[n] | (o & 0xffc) as u32;
                self.grc_read(now, a)
            }
            _ => 0,
        };
        u64::from(v)
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        if offset >= BAR1 {
            let off = offset - BAR1;
            match (self.generation.db_format(), width) {
                (DbFormat::Legacy { .. }, Width::W32) => {
                    self.doorbell_narrow(cx, off, value as u32);
                }
                (DbFormat::P5 | DbFormat::P7, Width::W64) => self.doorbell_wide(cx, value),
                (DbFormat::P5 | DbFormat::P7, Width::W32) => {
                    // A 64-bit doorbell as two halves, low first.
                    match self.db_lo.take() {
                        None if off.is_multiple_of(8) => self.db_lo = Some(value as u32),
                        Some(lo) if off % 8 == 4 => {
                            self.doorbell_wide(cx, u64::from(lo) | (value << 32));
                        }
                        _ => self.db_errors += 1,
                    }
                }
                _ => self.db_errors += 1,
            }
            return;
        }
        let v = value as u32;
        match offset & !3 {
            o @ 0x000..=0x0fc => self.window[o / 4] = v,
            0x100 if v == 1 => self.trigger(cx),
            o @ 0x400..=0x408 => self.win_base[(o - 0x400) / 4] = v & 0xffff_f000,
            o @ 0x1000..=0x3ffc => {
                let n = o / 0x1000 - 1;
                let a = self.win_base[n] | (o & 0xffc) as u32;
                self.grc_write(cx, a, v);
            }
            _ => {}
        }
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let now = cx.now();
        if let Some(p) = self.pending
            && now >= p.due
        {
            self.pending = None;
            if self.rebooting(now) {
            } else if p.out_of_seq {
                // A stale response for another sequence number first; ours a
                // latency later.
                let mut stale = self.resp.clone();
                stale[0..2].copy_from_slice(&p.code.to_le_bytes());
                stale[2..4].copy_from_slice(&p.req_type.to_le_bytes());
                stale[4..6].copy_from_slice(&p.seq.wrapping_sub(7).to_le_bytes());
                stale[6..8].copy_from_slice(&(p.len as u16).to_le_bytes());
                stale[p.len - 1] = 1;
                cx.write(BusAddr(p.addr), &stale);
                self.pending = Some(Pending {
                    due: now + self.cfg.latency,
                    out_of_seq: false,
                    ..p
                });
            } else {
                self.respond(cx, p);
            }
        }
        self.pending.map(|p| p.due)
    }

    fn asserted_vectors(&self) -> Vec<u16> {
        self.vectors.iter().copied().collect()
    }

    fn irq_asserted(&self) -> bool {
        !self.vectors.is_empty()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn indices_advance_to_the_next_raw_with_those_low_bits() {
        assert_eq!(advance_to(0, 3, 16), 3);
        assert_eq!(advance_to(14, 2, 16), 18);
        assert_eq!(advance_to(18, 2, 16), 18);
        assert_eq!(advance_to(u32::MAX, 0, 16), 0);
    }

    #[test]
    fn paged_rings_resolve_through_their_table() {
        let m = Mem::Pages(vec![0x10_0000 | 1, 0x20_0000 | 5]);
        assert_eq!(m.addr(0x10), 0x10_0010);
        assert_eq!(m.addr(0x1008), 0x20_0008);
        assert_eq!(Mem::Flat(0x3000).addr(0x20), 0x3020);
    }

    #[test]
    fn ring_types_follow_hsi_h() {
        assert_eq!(kind_of(0), Some(Kind::Cmpl));
        assert_eq!(kind_of(4), Some(Kind::Agg));
        assert_eq!(kind_of(5), Some(Kind::Nq));
        assert_eq!(kind_of(3), None);
    }

    #[test]
    fn grc_windows_reach_the_health_words() {
        let mut m = BnxtModel::new(ModelConfig::default());
        let mut cx = Ctx::new(BusAddr(0x1000_0000));
        m.mmio_write(&mut cx, 0x408, Width::W32, u64::from(grc::HCOMM));
        let sig = m.mmio_read(&mut cx, 0x3000 + (grc::HCOMM & 0xffc) as usize, Width::W32);
        assert_eq!(sig as u32 & 0xffff_ff00, 0x4843_5300);
        assert_eq!(m.mmio_read(&mut cx, 0x3200, Width::W32), 0x8000);
        m.vanish();
        assert_eq!(m.mmio_read(&mut cx, 0x3200, Width::W32), 0xffff_ffff);
    }
}
