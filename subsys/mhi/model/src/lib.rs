//! # halos-mhi-model
//!
//! A software MHI device, written from the device's side of
//! `drivers/bus/mhi/host`:
//!
//! * the MHI register block (`MHICTRL` requests, `MHISTATUS`, the context
//!   bases, `MHICFG`), the BHI block at `BHIOFF` and the BHIe block at
//!   `BHIEOFF`, and the channel and event doorbell arrays (64-bit pairs,
//!   acted on when the low dword is written);
//! * a boot ROM: in PBL a BHI transfer DMA-reads the image (checked
//!   against [`ModelConfig::sbl`] when given), reports
//!   `BHI_STATUS`, and the device becomes READY — in SBL for an FBC boot
//!   ([`ModelConfig::fbc`]), else straight into the mission EE; in SBL a
//!   BHIe transfer walks the vector table, checks the image
//!   ([`ModelConfig::amss`]) and enters the mission EE. A host M0 request
//!   gets an M0 state-change event, then the EE event of the phase;
//! * the primary command ring (START/STOP/RESET_CHAN, with completion
//!   events), uplink channels consumed element by element and completed
//!   with EOT events, downlink channels filled from the firmware's output;
//! * event rings written at the context `rp` while it has not reached the
//!   host's `wp`, raising the ring's MSI vector;
//! * MHI reset, SYS_ERR (optionally into RDDM, writing a dump through the
//!   BHIe receive vector) and the faults of [`Fault`];
//! * surprise removal ([`MhiEngine::vanish`], through `sim::Presence`).
//!
//! [`MhiEngine`] is the engine, addressed relative to the MHI base, so a
//! controller's model (ath11k's BAR, a modem's) can embed it and route
//! the offsets [`MhiEngine::serves`] to it; [`Firmware`] is the hook its
//! firmware plugs into on the data channels. [`MhiModel`] is the engine
//! alone as a [`sim::Device`], with a [`Loopback`] firmware by default.
//! The model decodes with `mhi::wire` and the driver's register names;
//! its behaviour is written here.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::time::Duration;

use hw::{BusAddr, Instant};
use mhi::regs::{
    BHI_ERRCODE, BHI_EXECENV, BHI_IMGADDR_HIGH, BHI_IMGADDR_LOW, BHI_IMGSIZE, BHI_IMGTXDB,
    BHI_INTVEC, BHI_SERIALNU, BHI_STATUS, BHI_STATUS_ERROR, BHI_STATUS_SUCCESS,
    BHIE_RXVECADDR_HIGH, BHIE_RXVECADDR_LOW, BHIE_RXVECDB, BHIE_RXVECSIZE, BHIE_RXVECSTATUS,
    BHIE_STATUS_ERROR, BHIE_STATUS_XFER_COMPL, BHIE_TXVECADDR_HIGH, BHIE_TXVECADDR_LOW,
    BHIE_TXVECDB, BHIE_TXVECSIZE, BHIE_TXVECSTATUS, BHIEOFF, BHIOFF, CCABAP_HIGHER, CCABAP_LOWER,
    CHDBOFF, CRCBAP_HIGHER, CRCBAP_LOWER, CRDB_HIGHER, CRDB_LOWER, DB_STRIDE, ECABAP_HIGHER,
    ECABAP_LOWER, ERDBOFF, MHI_DEV_WAKE_DB, MHI_SOC_RESET_REQ, MHICFG, MHICTRL, MHIREGLEN,
    MHISTATUS, MHIVER, Mhictrl, Mhistatus,
};
use mhi::wire::context::off;
use mhi::wire::types::chtype;
use mhi::wire::{
    BhiVecEntry, CTX_SIZE, ChCfg, ChState, Command, Context, ELEMENT_SIZE, Ee, Element, EvCode,
    Event, MhiState, Transfer, Tre, VEC_ENTRY_SIZE,
};
use sim::{Ctx, Device, Presence, Width};

/// Bytes of the BHI block the engine serves.
pub const BHI_LEN: usize = 0xc8;
/// Bytes of the BHIe block the engine serves.
pub const BHIE_LEN: usize = 0x7c;
/// Channel doorbells the engine serves (`MHI_DEV_WAKE_DB` + 1).
pub const CHANNELS: usize = 128;

/// What the device is and how fast it reacts.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// `MHIVER`.
    pub version: u32,
    /// `MHIREGLEN`.
    pub reg_len: u32,
    /// `BHIOFF`.
    pub bhi_off: u32,
    /// `BHIEOFF`.
    pub bhie_off: u32,
    /// `CHDBOFF`.
    pub chdb_off: u32,
    /// `ERDBOFF`.
    pub erdb_off: u32,
    /// Event doorbells served at `ERDBOFF`.
    pub event_rings: usize,
    /// The EE at power on.
    pub start_ee: Ee,
    /// The mission-mode EE the firmware reports.
    pub mission_ee: Ee,
    /// After the BHI image, boot an SBL and wait for the BHIe image
    /// (`fbc_download`); else the BHI (or PBL BHIe) image is the firmware.
    pub fbc: bool,
    /// The bytes BHI must deliver (a mismatch is `BHI_STATUS_ERROR`).
    pub sbl: Option<Vec<u8>>,
    /// The bytes BHIe must deliver.
    pub amss: Option<Vec<u8>>,
    /// `BHI_SERIALNU`.
    pub serial: u32,
    /// The event ring control events go to.
    pub ctrl_er: usize,
    /// A SYS_ERR moves the EE to RDDM and a programmed receive vector
    /// gets a dump.
    pub rddm: bool,
    /// The byte the dump is filled with.
    pub dump_byte: u8,
    /// Image transfer time (BHI and BHIe).
    pub load_latency: Duration,
    /// From an image (or reset) to `MHISTATUS.READY`.
    pub ready_latency: Duration,
    /// From `MHICTRL.RESET` to its clearing.
    pub reset_latency: Duration,
    /// From a doorbell to the device acting on it.
    pub db_latency: Duration,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            version: 0x0100_0000,
            reg_len: 0x1000,
            bhi_off: 0x200,
            bhie_off: 0x324,
            chdb_off: 0x400,
            erdb_off: 0x800,
            event_rings: 2,
            start_ee: Ee::PBL,
            mission_ee: Ee::AMSS,
            fbc: true,
            sbl: None,
            amss: None,
            serial: 0x5e71_a100,
            ctrl_er: 0,
            rddm: false,
            dump_byte: 0xd5,
            load_latency: Duration::from_micros(200),
            ready_latency: Duration::from_micros(100),
            reset_latency: Duration::from_micros(50),
            db_latency: Duration::from_micros(10),
        }
    }
}

/// Faults only the device can express.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Raise SYS_ERR now (`MHISTATUS.SYSERR`, a SYS_ERR state change
    /// event, the BHI vector); into RDDM when configured.
    SysErr,
    /// The next BHI transfer fails with this `BHI_ERRCODE`.
    BhiError(u32),
    /// The next BHIe transfer fails.
    BhieError,
    /// `MHISTATUS.READY` never sets.
    NeverReady,
    /// `MHICTRL.RESET` never clears.
    StuckReset,
    /// Commands for this channel complete with `UNDEFINED_ERR`.
    CmdFail(u32),
    /// Commands never complete.
    DropCmds,
    /// The next transfer event points outside its transfer ring.
    BadEventPtr,
    /// The device asks for low power now (an M1 state change event): the
    /// host answers with M2, which the wake doorbell ends.
    Idle,
}

/// Output the firmware queues for downlink channels.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct Downlink {
    q: VecDeque<(u32, Vec<u8>)>,
}

impl Downlink {
    /// Queue `bytes` for downlink channel `chan`.
    pub fn push(&mut self, chan: u32, bytes: impl Into<Vec<u8>>) {
        self.q.push_back((chan, bytes.into()));
    }
    /// Messages waiting for a host buffer.
    #[must_use]
    pub fn len(&self) -> usize {
        self.q.len()
    }
    /// Nothing waiting?
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.q.is_empty()
    }
}

/// The firmware running behind the channels.
pub trait Firmware {
    /// The host sent `bytes` on uplink channel `chan`.
    fn on_ul(&mut self, chan: u32, bytes: &[u8], dl: &mut Downlink);
    /// The host started channel `chan`.
    fn on_start(&mut self, chan: u32, dl: &mut Downlink) {
        let _ = (chan, dl);
    }
    /// The device entered its mission EE.
    fn on_mission_mode(&mut self, dl: &mut Downlink) {
        let _ = dl;
    }
    /// Time passed (every engine tick): queue unprompted downlink output
    /// (an indication, a delayed answer) and say when to be called next.
    fn poll(&mut self, now: Instant, dl: &mut Downlink) -> Option<Instant> {
        let _ = (now, dl);
        None
    }
}

/// Echoes every uplink message on the next channel (`chan + 1`, the
/// MHI convention of even uplink, odd downlink).
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct Loopback {
    /// Every uplink message seen, in order.
    pub seen: Vec<(u32, Vec<u8>)>,
}

impl Firmware for Loopback {
    fn on_ul(&mut self, chan: u32, bytes: &[u8], dl: &mut Downlink) {
        self.seen.push((chan, bytes.to_vec()));
        dl.push(chan + 1, bytes);
    }
}

/// What the device side counted.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Stats {
    /// Event elements written.
    pub events: u64,
    /// Events dropped because the ring was full or not set up.
    pub events_dropped: u64,
    /// Commands executed.
    pub commands: u64,
    /// Uplink elements consumed.
    pub ul: u64,
    /// Downlink elements filled.
    pub dl: u64,
    /// MHI resets.
    pub resets: u64,
    /// Wake doorbell writes.
    pub wake_writes: u64,
    /// Channel doorbells written while the device slept in M2.
    pub m2_doorbells: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    /// PBL: waiting for an image.
    Pbl,
    /// The SBL is running (FBC): waiting for BHIe.
    Sbl,
    /// The firmware is running.
    Mission,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Action {
    BhiDone { ok: bool },
    BhieDone { ok: bool },
    Ready,
    ResetDone,
    Cmds,
    Chan(u32),
    Dump,
}

#[derive(Debug, Clone, Copy, Default)]
struct ChanDev {
    rp: u64,
    db: u64,
}

/// The device engine, addressed relative to the MHI base.
#[derive(Debug)]
pub struct MhiEngine<F> {
    cfg: ModelConfig,
    fw: F,
    presence: Presence,
    phase: Phase,
    ee: Ee,
    state: MhiState,
    ready: bool,
    syserr: bool,
    mhictrl: Mhictrl,
    mhicfg: u32,
    bases: BTreeMap<usize, u32>,
    bhi: [u32; BHI_LEN / 4],
    bhie: [u32; BHIE_LEN / 4],
    cmd_db: u64,
    cmd_rp: Option<u64>,
    db_hi: BTreeMap<usize, u32>,
    chans: BTreeMap<u32, ChanDev>,
    er_rp: BTreeMap<usize, u64>,
    pending: Vec<(Instant, Action)>,
    vectors: BTreeSet<u16>,
    wake: u64,
    dl: Downlink,
    stats: Stats,
    bhi_error: Option<u32>,
    bhie_error: bool,
    never_ready: bool,
    stuck_reset: bool,
    cmd_fail: Option<u32>,
    drop_cmds: bool,
    bad_event_ptr: bool,
}

fn rd(cx: &Ctx, addr: u64, len: usize) -> Vec<u8> {
    let mut b = vec![0; len];
    if len > 0 {
        cx.read(BusAddr(addr), &mut b);
    }
    b
}

fn read_ctx(cx: &Ctx, addr: u64) -> Context {
    let mut b = [0; CTX_SIZE];
    cx.read(BusAddr(addr), &mut b);
    Context::from_bytes(&b)
}

fn read_el(cx: &Ctx, addr: u64) -> Element {
    let mut b = [0; ELEMENT_SIZE];
    cx.read(BusAddr(addr), &mut b);
    Element::from_bytes(&b)
}

fn next(c: &Context, a: u64) -> u64 {
    let n = a + ELEMENT_SIZE as u64;
    if n >= c.rbase + c.rlen { c.rbase } else { n }
}

impl<F: Firmware> MhiEngine<F> {
    /// A device per `cfg`, powered on in `cfg.start_ee`, running `fw`.
    pub fn new(cfg: ModelConfig, fw: F) -> Self {
        let phase = if cfg.start_ee.in_pbl() {
            Phase::Pbl
        } else {
            Phase::Mission
        };
        let mut e = Self {
            presence: Presence::new(usize::MAX),
            phase,
            ee: cfg.start_ee,
            state: MhiState::RESET,
            ready: !cfg.start_ee.in_pbl(),
            syserr: false,
            mhictrl: Mhictrl(0),
            mhicfg: 0,
            bases: BTreeMap::new(),
            bhi: [0; BHI_LEN / 4],
            bhie: [0; BHIE_LEN / 4],
            cmd_db: 0,
            cmd_rp: None,
            db_hi: BTreeMap::new(),
            chans: BTreeMap::new(),
            er_rp: BTreeMap::new(),
            pending: Vec::new(),
            vectors: BTreeSet::new(),
            wake: 0,
            dl: Downlink::default(),
            stats: Stats::default(),
            bhi_error: None,
            bhie_error: false,
            never_ready: false,
            stuck_reset: false,
            cmd_fail: None,
            drop_cmds: false,
            bad_event_ptr: false,
            fw,
            cfg,
        };
        e.bhi[BHI_SERIALNU.offset / 4] = e.cfg.serial;
        e
    }

    /// The configuration.
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// The firmware.
    pub fn firmware(&self) -> &F {
        &self.fw
    }
    /// The firmware, mutably.
    pub fn firmware_mut(&mut self) -> &mut F {
        &mut self.fw
    }
    /// The current EE.
    pub fn ee(&self) -> Ee {
        self.ee
    }
    /// The device's MHI state.
    pub fn mhi_state(&self) -> MhiState {
        self.state
    }
    /// The wake doorbell's last value.
    pub fn wake(&self) -> u64 {
        self.wake
    }
    /// What the device counted.
    pub fn stats(&self) -> Stats {
        self.stats
    }
    /// Downlink output not yet delivered.
    pub fn downlink(&self) -> &Downlink {
        &self.dl
    }
    /// Queue `bytes` for downlink channel `chan` (as if the firmware sent it).
    pub fn send_dl(&mut self, cx: &mut Ctx, chan: u32, bytes: &[u8]) {
        self.dl.push(chan, bytes);
        self.schedule(cx, Duration::ZERO, Action::Chan(chan));
    }
    /// Leave the bus: every read is all ones, writes are dropped.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Is the device still on the bus?
    pub fn is_present(&self) -> bool {
        self.presence.is_present()
    }

    /// Inject a device-level fault.
    pub fn inject(&mut self, cx: &mut Ctx, f: Fault) {
        match f {
            Fault::SysErr => self.raise_syserr(cx),
            Fault::BhiError(c) => self.bhi_error = Some(c),
            Fault::BhieError => self.bhie_error = true,
            Fault::NeverReady => self.never_ready = true,
            Fault::StuckReset => self.stuck_reset = true,
            Fault::CmdFail(c) => self.cmd_fail = Some(c),
            Fault::DropCmds => self.drop_cmds = true,
            Fault::BadEventPtr => self.bad_event_ptr = true,
            Fault::Idle => {
                self.state = MhiState::M1;
                self.post(cx, self.cfg.ctrl_er, Event::StateChange(MhiState::M1));
            }
        }
    }

    /// The MSI vectors raised and not yet taken, ascending.
    pub fn asserted_vectors(&self) -> Vec<u16> {
        self.vectors.iter().copied().collect()
    }
    /// Take (and clear) the raised vectors.
    pub fn take_vectors(&mut self) -> Vec<u16> {
        let v = self.asserted_vectors();
        self.vectors.clear();
        v
    }

    /// Does the engine handle this offset (relative to the MHI base)?
    pub fn serves(&self, offset: usize) -> bool {
        let c = &self.cfg;
        let within = |base: u32, len: usize| {
            let b = base as usize;
            offset >= b && offset < b + len
        };
        offset < 0xb4
            || within(c.bhi_off, BHI_LEN)
            || within(c.bhie_off, BHIE_LEN)
            || within(c.chdb_off, CHANNELS * DB_STRIDE)
            || within(c.erdb_off, c.event_rings * DB_STRIDE)
    }

    fn schedule(&mut self, cx: &mut Ctx, after: Duration, a: Action) {
        let at = cx.now() + after;
        self.pending.push((at, a));
        cx.wake_at(at);
    }

    fn status(&self) -> u32 {
        Mhistatus(0)
            .with(Mhistatus::READY, u32::from(self.ready))
            .with(Mhistatus::SYSERR, u32::from(self.syserr))
            .with(Mhistatus::MHISTATE, u32::from(self.state.0))
            .0
    }

    fn base(&self, lo: usize, hi: usize) -> u64 {
        u64::from(*self.bases.get(&lo).unwrap_or(&0))
            | (u64::from(*self.bases.get(&hi).unwrap_or(&0)) << 32)
    }
    fn er_ctx_addr(&self, i: usize) -> u64 {
        self.base(ECABAP_LOWER.offset, ECABAP_HIGHER.offset) + (i * CTX_SIZE) as u64
    }
    fn chan_ctx_addr(&self, ch: u32) -> u64 {
        self.base(CCABAP_LOWER.offset, CCABAP_HIGHER.offset) + (ch as usize * CTX_SIZE) as u64
    }

    /// Write `ev` on event ring `i` at the context `rp`, if it has room.
    fn post(&mut self, cx: &mut Ctx, i: usize, ev: Event) {
        let at = self.er_ctx_addr(i);
        if self.base(ECABAP_LOWER.offset, ECABAP_HIGHER.offset) == 0 {
            self.stats.events_dropped += 1;
            return;
        }
        let c = read_ctx(cx, at);
        if c.rbase == 0 || c.rlen == 0 || c.rp == c.wp {
            self.stats.events_dropped += 1;
            return;
        }
        cx.write(BusAddr(c.rp), &ev.encode().to_bytes());
        let rp = next(&c, c.rp);
        cx.write_u64_le(BusAddr(at + off::RP as u64), rp);
        self.er_rp.insert(i, rp);
        self.stats.events += 1;
        self.vectors.insert(c.dw[2] as u16);
    }

    fn raise_bhi_vector(&mut self) {
        self.vectors.insert(self.bhi[BHI_INTVEC.offset / 4] as u16);
    }

    fn raise_syserr(&mut self, cx: &mut Ctx) {
        self.syserr = true;
        self.state = MhiState::SYS_ERR;
        let ctrl = self.cfg.ctrl_er;
        self.post(cx, ctrl, Event::StateChange(MhiState::SYS_ERR));
        if self.cfg.rddm {
            self.ee = Ee::RDDM;
            self.post(cx, ctrl, Event::Ee(Ee::RDDM));
            self.schedule(cx, self.cfg.load_latency, Action::Dump);
        }
        self.raise_bhi_vector();
    }

    /// Advance to `cx.now()`; the next time the engine wants a tick.
    pub fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        loop {
            let now = cx.now();
            let due: Vec<Action> = {
                let mut d: Vec<(Instant, Action)> = self
                    .pending
                    .iter()
                    .copied()
                    .filter(|(t, _)| *t <= now)
                    .collect();
                d.sort();
                self.pending.retain(|(t, _)| *t > now);
                d.into_iter().map(|(_, a)| a).collect()
            };
            if due.is_empty() {
                break;
            }
            for a in due {
                if self.presence.is_present() {
                    self.act(cx, a);
                }
            }
        }
        let mut fw_next = None;
        if self.presence.is_present() {
            let mut dl = std::mem::take(&mut self.dl);
            fw_next = self.fw.poll(cx.now(), &mut dl);
            self.dl = dl;
            if !self.dl.is_empty() {
                self.deliver_all(cx);
            }
        }
        let next = self.pending.iter().map(|(t, _)| *t).min();
        match (next, fw_next) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }

    fn act(&mut self, cx: &mut Ctx, a: Action) {
        match a {
            Action::BhiDone { ok } => {
                let session = self.bhi[BHI_IMGTXDB.offset / 4] & 0x3fff_ffff;
                let st = if ok {
                    BHI_STATUS_SUCCESS
                } else {
                    BHI_STATUS_ERROR
                };
                self.bhi[BHI_STATUS.offset / 4] = (st << 30) | session;
                if ok {
                    self.phase = if self.cfg.fbc {
                        Phase::Sbl
                    } else {
                        Phase::Mission
                    };
                    self.schedule(cx, self.cfg.ready_latency, Action::Ready);
                }
                self.raise_bhi_vector();
            }
            Action::BhieDone { ok } => {
                let seq = self.bhie[BHIE_TXVECDB.offset / 4] & 0x3fff_ffff;
                let st = if ok {
                    BHIE_STATUS_XFER_COMPL
                } else {
                    BHIE_STATUS_ERROR
                };
                self.bhie[BHIE_TXVECSTATUS.offset / 4] = (st << 30) | seq;
                if ok {
                    match self.phase {
                        Phase::Pbl => {
                            self.phase = Phase::Mission;
                            self.schedule(cx, self.cfg.ready_latency, Action::Ready);
                        }
                        Phase::Sbl | Phase::Mission => self.enter_mission(cx),
                    }
                }
                self.raise_bhi_vector();
            }
            Action::Ready => {
                if self.never_ready {
                    return;
                }
                self.ee = match self.phase {
                    Phase::Pbl => self.ee,
                    Phase::Sbl => Ee::SBL,
                    Phase::Mission => self.cfg.mission_ee,
                };
                self.ready = true;
                self.state = MhiState::READY;
                self.raise_bhi_vector();
            }
            Action::ResetDone => self.reset_done(cx),
            Action::Cmds => self.run_cmds(cx),
            Action::Chan(ch) => {
                self.run_chan(cx, ch);
                self.deliver_all(cx);
            }
            Action::Dump => self.dump(cx),
        }
    }

    fn enter_mission(&mut self, cx: &mut Ctx) {
        self.phase = Phase::Mission;
        self.ee = self.cfg.mission_ee;
        let ctrl = self.cfg.ctrl_er;
        self.post(cx, ctrl, Event::Ee(self.ee));
        let mut dl = std::mem::take(&mut self.dl);
        self.fw.on_mission_mode(&mut dl);
        self.dl = dl;
    }

    /// The SoC reboots into its boot ROM: PBL, not ready, no rings.
    fn soc_reset(&mut self) {
        self.stats.resets += 1;
        self.pending.clear();
        self.mhictrl = Mhictrl(0);
        self.state = MhiState::RESET;
        self.syserr = false;
        self.ready = false;
        self.phase = Phase::Pbl;
        self.ee = Ee::PBL;
        self.cmd_rp = None;
        self.chans.clear();
        self.er_rp.clear();
        self.bhi[BHI_INTVEC.offset / 4] = 0;
        self.bhi[BHI_STATUS.offset / 4] = 0;
        self.bhie[BHIE_TXVECSTATUS.offset / 4] = 0;
        self.bhie[BHIE_RXVECSTATUS.offset / 4] = 0;
    }

    fn reset_done(&mut self, cx: &mut Ctx) {
        self.stats.resets += 1;
        self.mhictrl = self
            .mhictrl
            .with(Mhictrl::RESET, 0)
            .with(Mhictrl::MHISTATE, 0);
        self.state = MhiState::RESET;
        self.cmd_rp = None;
        self.chans.clear();
        self.er_rp.clear();
        self.bhi[BHI_INTVEC.offset / 4] = 0;
        if self.syserr || self.ee == Ee::RDDM {
            // The SoC reboots into its boot ROM.
            self.syserr = false;
            self.ready = false;
            self.phase = Phase::Pbl;
            self.ee = Ee::PBL;
        } else {
            self.ready = false;
            self.schedule(cx, self.cfg.ready_latency, Action::Ready);
        }
    }

    fn run_cmds(&mut self, cx: &mut Ctx) {
        if self.drop_cmds {
            return;
        }
        let c = read_ctx(cx, self.base(CRCBAP_LOWER.offset, CRCBAP_HIGHER.offset));
        if c.rbase == 0 {
            return;
        }
        let mut rp = self.cmd_rp.unwrap_or(c.rbase);
        let mut guard = c.rlen / ELEMENT_SIZE as u64;
        while rp != self.cmd_db && guard > 0 {
            guard -= 1;
            let el = read_el(cx, rp);
            let code = self.exec(cx, el);
            self.stats.commands += 1;
            let ctrl = self.cfg.ctrl_er;
            self.post(cx, ctrl, Event::CmdCompletion { ptr: rp, code });
            rp = next(&c, rp);
        }
        self.cmd_rp = Some(rp);
    }

    fn exec(&mut self, cx: &mut Ctx, el: Element) -> EvCode {
        let Some(cmd) = Command::decode(el) else {
            return EvCode::UNDEFINED_ERR;
        };
        let ch = u32::from(cmd.chan());
        if matches!(cmd, Command::Nop) {
            return EvCode::SUCCESS;
        }
        if self.cmd_fail == Some(ch) {
            return EvCode::UNDEFINED_ERR;
        }
        let at = self.chan_ctx_addr(ch);
        let mut c = read_ctx(cx, at);
        let set = |c: &mut Context, s: ChState| {
            c.dw[0] = ChCfg(c.dw[0]).with(ChCfg::CHSTATE, u32::from(s.0)).0;
        };
        match cmd {
            Command::Start(_) => {
                if c.chcfg().state() != ChState::ENABLED && c.chcfg().state() != ChState::STOP
                    || c.rbase == 0
                {
                    return EvCode::UNDEFINED_ERR;
                }
                set(&mut c, ChState::RUNNING);
                self.chans.insert(
                    ch,
                    ChanDev {
                        rp: c.rbase,
                        db: c.rbase,
                    },
                );
                let mut dl = std::mem::take(&mut self.dl);
                self.fw.on_start(ch, &mut dl);
                self.dl = dl;
            }
            Command::Stop(_) => set(&mut c, ChState::STOP),
            Command::Reset(_) => {
                set(&mut c, ChState::DISABLED);
                self.chans.remove(&ch);
            }
            Command::Nop => {}
        }
        cx.write(BusAddr(at), &c.to_bytes()[..4]);
        EvCode::SUCCESS
    }

    fn run_chan(&mut self, cx: &mut Ctx, ch: u32) {
        let Some(mut d) = self.chans.get(&ch).copied() else {
            return;
        };
        let c = read_ctx(cx, self.chan_ctx_addr(ch));
        if c.chcfg().state() != ChState::RUNNING || c.rbase == 0 {
            return;
        }
        let er = c.dw[2] as usize;
        if c.dw[1] == chtype::OUTBOUND {
            let mut guard = c.rlen / ELEMENT_SIZE as u64;
            while d.rp != d.db && guard > 0 {
                guard -= 1;
                let tre = Tre::decode(read_el(cx, d.rp));
                let bytes = rd(cx, tre.ptr, tre.len as usize);
                self.stats.ul += 1;
                let mut dl = std::mem::take(&mut self.dl);
                self.fw.on_ul(ch, &bytes, &mut dl);
                self.dl = dl;
                let ptr = self.event_ptr(d.rp);
                self.post(
                    cx,
                    er,
                    Event::Transfer(Transfer {
                        chan: ch as u8,
                        ptr,
                        len: tre.len,
                        code: EvCode::EOT,
                    }),
                );
                d.rp = next(&c, d.rp);
            }
        } else {
            let mut guard = c.rlen / ELEMENT_SIZE as u64;
            while d.rp != d.db && guard > 0 {
                guard -= 1;
                let Some(i) = self.dl.q.iter().position(|(c2, _)| *c2 == ch) else {
                    break;
                };
                let (_, msg) = self.dl.q.remove(i).unwrap_or_default();
                let tre = Tre::decode(read_el(cx, d.rp));
                let n = msg.len().min(tre.len as usize);
                cx.write(BusAddr(tre.ptr), &msg[..n]);
                self.stats.dl += 1;
                let code = if msg.len() > tre.len as usize {
                    EvCode::OVERFLOW
                } else {
                    EvCode::EOT
                };
                let ptr = self.event_ptr(d.rp);
                self.post(
                    cx,
                    er,
                    Event::Transfer(Transfer {
                        chan: ch as u8,
                        ptr,
                        len: n as u16,
                        code,
                    }),
                );
                d.rp = next(&c, d.rp);
            }
        }
        self.chans.insert(ch, d);
    }

    fn event_ptr(&mut self, ptr: u64) -> u64 {
        if std::mem::take(&mut self.bad_event_ptr) {
            0xdead_0000
        } else {
            ptr
        }
    }

    fn deliver_all(&mut self, cx: &mut Ctx) {
        let chans: BTreeSet<u32> = self.dl.q.iter().map(|(c, _)| *c).collect();
        for ch in chans {
            self.run_chan(cx, ch);
        }
    }

    fn dump(&mut self, cx: &mut Ctx) {
        let seq = self.bhie[BHIE_RXVECDB.offset / 4] & 0x3fff_ffff;
        let table = u64::from(self.bhie[BHIE_RXVECADDR_LOW.offset / 4])
            | (u64::from(self.bhie[BHIE_RXVECADDR_HIGH.offset / 4]) << 32);
        let size = self.bhie[BHIE_RXVECSIZE.offset / 4] as usize;
        if seq == 0 || table == 0 || self.ee != Ee::RDDM {
            return;
        }
        let raw = rd(cx, table, size);
        for b in raw.as_chunks::<VEC_ENTRY_SIZE>().0 {
            let e = BhiVecEntry::from_bytes(b);
            cx.write(BusAddr(e.addr), &vec![self.cfg.dump_byte; e.size as usize]);
        }
        self.bhie[BHIE_RXVECSTATUS.offset / 4] = (BHIE_STATUS_XFER_COMPL << 30) | seq;
        self.raise_bhi_vector();
    }

    fn bhi_transfer(&mut self, cx: &mut Ctx) {
        let addr = u64::from(self.bhi[BHI_IMGADDR_LOW.offset / 4])
            | (u64::from(self.bhi[BHI_IMGADDR_HIGH.offset / 4]) << 32);
        let len = self.bhi[BHI_IMGSIZE.offset / 4] as usize;
        let ok = if self.phase != Phase::Pbl {
            false
        } else if let Some(code) = self.bhi_error.take() {
            self.bhi[BHI_ERRCODE.offset / 4] = code;
            false
        } else {
            let img = rd(cx, addr, len);
            match &self.cfg.sbl {
                Some(want) => *want == img,
                None => len > 0,
            }
        };
        if !ok && self.bhi[BHI_ERRCODE.offset / 4] == 0 {
            self.bhi[BHI_ERRCODE.offset / 4] = 0x0bad;
        }
        self.schedule(cx, self.cfg.load_latency, Action::BhiDone { ok });
    }

    fn bhie_transfer(&mut self, cx: &mut Ctx) {
        self.bhie[BHIE_TXVECSTATUS.offset / 4] = 0;
        let table = u64::from(self.bhie[BHIE_TXVECADDR_LOW.offset / 4])
            | (u64::from(self.bhie[BHIE_TXVECADDR_HIGH.offset / 4]) << 32);
        let size = self.bhie[BHIE_TXVECSIZE.offset / 4] as usize;
        let mut img = Vec::new();
        for b in rd(cx, table, size).as_chunks::<VEC_ENTRY_SIZE>().0 {
            let e = BhiVecEntry::from_bytes(b);
            img.extend(rd(cx, e.addr, e.size as usize));
        }
        let ok = !std::mem::take(&mut self.bhie_error)
            && self.phase != Phase::Mission
            && match &self.cfg.amss {
                Some(want) => *want == img,
                None => !img.is_empty(),
            };
        self.schedule(cx, self.cfg.load_latency, Action::BhieDone { ok });
    }

    /// Host M0 request.
    fn request_state(&mut self, cx: &mut Ctx, s: MhiState) {
        let ctrl = self.cfg.ctrl_er;
        match s {
            MhiState::M0 if self.ready && !self.syserr => {
                self.state = MhiState::M0;
                self.post(cx, ctrl, Event::StateChange(MhiState::M0));
                match self.phase {
                    Phase::Sbl => self.post(cx, ctrl, Event::Ee(Ee::SBL)),
                    Phase::Mission => {
                        let ee = self.ee;
                        self.post(cx, ctrl, Event::Ee(ee));
                        let mut dl = std::mem::take(&mut self.dl);
                        self.fw.on_mission_mode(&mut dl);
                        self.dl = dl;
                    }
                    Phase::Pbl => {}
                }
            }
            MhiState::M2 => self.state = MhiState::M2,
            MhiState::SYS_ERR => self.raise_syserr(cx),
            _ => {}
        }
    }

    /// A register read of `width` at `offset` from the MHI base.
    pub fn mmio_read(&mut self, _cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        let c = &self.cfg;
        let v: u32 = match offset {
            o if o == MHIREGLEN.offset => c.reg_len,
            o if o == MHIVER.offset => c.version,
            o if o == MHICFG.offset => self.mhicfg,
            o if o == CHDBOFF.offset => c.chdb_off,
            o if o == ERDBOFF.offset => c.erdb_off,
            o if o == BHIOFF.offset => c.bhi_off,
            o if o == BHIEOFF.offset => c.bhie_off,
            o if o == MHICTRL.offset => self.mhictrl.0,
            o if o == MHISTATUS.offset => self.status(),
            o if o < 0xb4 => *self.bases.get(&o).unwrap_or(&0),
            o if o >= c.bhi_off as usize && o < c.bhi_off as usize + BHI_LEN => {
                let r = o - c.bhi_off as usize;
                if r == BHI_EXECENV.offset {
                    self.ee.0
                } else {
                    self.bhi[r / 4]
                }
            }
            o if o >= c.bhie_off as usize && o < c.bhie_off as usize + BHIE_LEN => {
                self.bhie[(o - c.bhie_off as usize) / 4]
            }
            _ => 0,
        };
        u64::from(v) & width.mask()
    }

    /// A register write of `width` at `offset` from the MHI base.
    pub fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        let v = value as u32;
        let c = self.cfg.clone();
        let (chdb, erdb, bhi, bhie) = (
            c.chdb_off as usize,
            c.erdb_off as usize,
            c.bhi_off as usize,
            c.bhie_off as usize,
        );
        match offset {
            o if o == MHICTRL.offset => {
                let new = Mhictrl(v);
                if new.is_set(Mhictrl::RESET) && !self.mhictrl.is_set(Mhictrl::RESET) {
                    self.mhictrl = new;
                    if !self.stuck_reset {
                        self.schedule(cx, c.reset_latency, Action::ResetDone);
                    }
                    return;
                }
                let s = MhiState(new.get(Mhictrl::MHISTATE) as u8);
                let changed = s != MhiState(self.mhictrl.get(Mhictrl::MHISTATE) as u8);
                self.mhictrl = new.with(Mhictrl::RESET, self.mhictrl.get(Mhictrl::RESET));
                // The device leaves M2 without a write to MHICTRL, so the next
                // M2 request repeats the field.
                if changed || (s == MhiState::M2 && self.state == MhiState::M1) {
                    self.request_state(cx, s);
                }
            }
            o if o == MHICFG.offset => self.mhicfg = v,
            o if o == CRDB_HIGHER.offset => {
                self.db_hi.insert(o, v);
            }
            o if o == CRDB_LOWER.offset => {
                let hi = *self.db_hi.get(&CRDB_HIGHER.offset).unwrap_or(&0);
                self.cmd_db = u64::from(v) | (u64::from(hi) << 32);
                self.schedule(cx, c.db_latency, Action::Cmds);
            }
            o if o == MHI_SOC_RESET_REQ.offset => {
                if v & 1 != 0 {
                    self.soc_reset();
                }
            }
            o if o < 0xb4 && o != MHISTATUS.offset => {
                self.bases.insert(o, v);
            }
            o if o >= bhi && o < bhi + BHI_LEN => {
                let r = o - bhi;
                self.bhi[r / 4] = v;
                if r == BHI_IMGTXDB.offset {
                    self.bhi_transfer(cx);
                }
            }
            o if o >= bhie && o < bhie + BHIE_LEN => {
                let r = o - bhie;
                self.bhie[r / 4] = v;
                if r == BHIE_TXVECDB.offset {
                    self.bhie_transfer(cx);
                }
                if r == BHIE_RXVECDB.offset && self.ee == Ee::RDDM {
                    self.schedule(cx, c.load_latency, Action::Dump);
                }
            }
            o if o >= chdb && o < chdb + CHANNELS * DB_STRIDE => {
                let r = o - chdb;
                if r % DB_STRIDE == 4 {
                    self.db_hi.insert(o, v);
                    return;
                }
                let ch = (r / DB_STRIDE) as u32;
                let hi = *self.db_hi.get(&(o + 4)).unwrap_or(&0);
                let db = u64::from(v) | (u64::from(hi) << 32);
                if ch as usize == MHI_DEV_WAKE_DB {
                    self.wake = db;
                    self.stats.wake_writes += 1;
                    if db == 1 && self.state == MhiState::M2 {
                        self.state = MhiState::M0;
                        self.post(cx, c.ctrl_er, Event::StateChange(MhiState::M0));
                    }
                    return;
                }
                self.stats.m2_doorbells += u32::from(self.state == MhiState::M2);
                if let Some(d) = self.chans.get_mut(&ch) {
                    d.db = db;
                    self.schedule(cx, c.db_latency, Action::Chan(ch));
                }
            }
            o if o >= erdb && o < erdb + c.event_rings * DB_STRIDE => {
                // The host returned event elements: nothing to do, the
                // device reads `wp` from the context when it posts.
                let _ = o;
            }
            _ => {}
        }
    }
}

/// The engine alone as a [`sim::Device`] (its BAR is the MHI region).
#[derive(Debug)]
pub struct MhiModel<F = Loopback> {
    engine: MhiEngine<F>,
}

impl MhiModel<Loopback> {
    /// A device per `cfg` with the loopback firmware.
    pub fn new(cfg: ModelConfig) -> Self {
        Self::with_firmware(cfg, Loopback::default())
    }
}

impl<F: Firmware> MhiModel<F> {
    /// A device per `cfg` running `fw`.
    pub fn with_firmware(cfg: ModelConfig, fw: F) -> Self {
        Self {
            engine: MhiEngine::new(cfg, fw),
        }
    }
    /// The engine.
    pub fn engine(&self) -> &MhiEngine<F> {
        &self.engine
    }
    /// The engine, mutably.
    pub fn engine_mut(&mut self) -> &mut MhiEngine<F> {
        &mut self.engine
    }
    /// The configuration.
    pub fn config(&self) -> &ModelConfig {
        self.engine.config()
    }
    /// Inject a device-level fault.
    pub fn inject(&mut self, cx: &mut Ctx, f: Fault) {
        self.engine.inject(cx, f);
    }
    /// Leave the bus.
    pub fn vanish(&mut self) {
        self.engine.vanish();
    }
}

impl<F: Firmware> Device for MhiModel<F> {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if !self.engine.is_present() {
            return width.mask();
        }
        if self.engine.serves(offset) {
            self.engine.mmio_read(cx, offset, width)
        } else {
            0
        }
    }
    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if self.engine.serves(offset) {
            self.engine.mmio_write(cx, offset, width, value);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.engine.tick(cx)
    }
    fn irq_asserted(&self) -> bool {
        !self.engine.vectors.is_empty()
    }
    fn asserted_vectors(&self) -> Vec<u16> {
        self.engine.asserted_vectors()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn serves_its_blocks_only() {
        let e = MhiEngine::new(ModelConfig::default(), Loopback::default());
        assert!(e.serves(MHICTRL.offset));
        assert!(e.serves(0x200 + BHI_EXECENV.offset));
        assert!(e.serves(0x324 + BHIE_TXVECDB.offset));
        assert!(e.serves(0x400 + 127 * 8));
        assert!(!e.serves(0x8fc));
        assert!(!e.serves(0x3008));
    }

    #[test]
    fn pbl_reports_its_ee() {
        let mut e = MhiEngine::new(ModelConfig::default(), Loopback::default());
        let mut cx = Ctx::new(BusAddr(0x1000_0000));
        assert_eq!(
            e.mmio_read(&mut cx, 0x200 + BHI_EXECENV.offset, Width::W32),
            0
        );
        assert_eq!(e.mmio_read(&mut cx, BHIOFF.offset, Width::W32), 0x200);
        e.vanish();
        assert_eq!(
            e.mmio_read(&mut cx, MHISTATUS.offset, Width::W32),
            0xffff_ffff
        );
    }
}
