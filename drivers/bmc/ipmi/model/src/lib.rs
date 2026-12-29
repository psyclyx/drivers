//! # halos-ipmi-model
//!
//! A software BMC behind the two IPMI system interfaces `halos-ipmi`
//! drives, implementing [`sim::Device`]:
//!
//! * [`KcsModel`]: the KCS interface of IPMI 2.0 §9 from the BMC's side:
//!   the status register's `IDLE/WRITE/READ/ERROR` state, `IBF` set by
//!   every host write and cleared when the BMC consumes it (after a
//!   latency), `OBF` set with each byte the BMC offers, the
//!   `WRITE_START`/`WRITE_END`/`READ` control codes, the
//!   `GET_STATUS/ABORT` error-recovery dialogue (status code, dummy byte),
//!   protocol violations driving the state to `ERROR`, `ATN`;
//! * [`BtModel`]: the BT interface of §11: the toggle semantics of the
//!   control register (`CLR_WR_PTR`, `CLR_RD_PTR`, `H2B_ATN`, `B2H_ATN`,
//!   `SMS_ATN`, `H_BUSY`), the two buffers with their pointers, `B_BUSY`
//!   while the request is consumed, the framed `[len, netfn/lun, seq, cmd,
//!   ...]` request and `[len, netfn/lun, seq, cmd, cc, ...]` response with
//!   the sequence echoed, `BMC_HWRST` in the interrupt mask register, the
//!   `B2H` interrupt enable/pending bits;
//! * one [`Bmc`] behind either, answering Get Device ID, Get BT Interface
//!   Capabilities, Get Self Test Results, Get Watchdog Timer, Warm/Cold
//!   Reset and Get BMC Global Enables, and `INVALID_COMMAND` for the rest.
//!   The defaults are what QEMU's `ipmi-bmc-sim` answers: device id 0x20,
//!   revision 0, firmware 0.0, IPMI version `0x02` (2.0), additional
//!   support `0x07` (sensor, SDR, SEL), manufacturer 0, product 0.
//! * fault injection: `IBF` never cleared, a bogus `ERROR` state, a dropped
//!   response, a wrong BT sequence number, a BMC that stays `B_BUSY`, a
//!   given abort status code, and an interface that leaves the bus.
//!
//! The model decodes requests with `ipmi::wire`; everything about
//! *behaviour* is written here, independently of the driver, so the two
//! check each other.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::VecDeque;
use std::time::Duration;

use hw::Instant;
use ipmi::regs::{
    BT_B_BUSY, BT_B2H_ATN, BT_BMC_HWRST, BT_CLR_RD_PTR, BT_CLR_WR_PTR, BT_CTRL, BT_DATA, BT_H_BUSY,
    BT_H2B_ATN, BT_INTMASK_B2H_IRQ, BT_INTMASK_B2H_IRQEN, BT_OEM0, BT_SMS_ATN, KCS_ATN,
    KCS_ERROR_STATE, KCS_GET_STATUS_ABORT, KCS_IBF, KCS_IDLE_STATE, KCS_OBF, KCS_READ_BYTE,
    KCS_READ_STATE, KCS_STATUS, KCS_WRITE_END, KCS_WRITE_START, KCS_WRITE_STATE, RegLayout,
};
use ipmi::wire::{
    BtCapabilities, CompletionCode, DeviceId, IPMI_MAX_MSG_LENGTH, Request, cmd, netfn,
};
use sim::{Ctx, Device, Presence, Width};

/// What the BMC is and how fast the interface reacts.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// Where the byte registers sit (the driver's `Config.layout` must match).
    pub layout: RegLayout,
    /// The Get Device ID answer.
    pub device_id: DeviceId,
    /// The Get BT Interface Capabilities answer.
    pub bt_capabilities: BtCapabilities,
    /// KCS: time from a host write to the BMC consuming it (`IBF` clearing).
    pub ibf_latency: Duration,
    /// KCS: time from the last request byte to the first response byte;
    /// BT: time from `H2B_ATN` to `B2H_ATN`.
    pub response_latency: Duration,
    /// Does the BMC raise `ATN`/`SMS_ATN` at start (a pending SMS message)?
    pub attention: bool,
}

impl ModelConfig {
    /// QEMU `ipmi-bmc-sim`'s identity (`hw/ipmi/ipmi_bmc_sim.c` property
    /// defaults): device id 0x20, revision 0, firmware 0.0, IPMI 2.0,
    /// additional device support `0x07`, manufacturer 0, product 0.
    pub const QEMU_DEVICE_ID: DeviceId = DeviceId {
        device_id: 0x20,
        device_revision: 0,
        firmware_revision_1: 0,
        firmware_revision_2: 0,
        ipmi_version: 0x02,
        additional_device_support: ipmi::wire::AdditionalSupport(0x07),
        manufacturer_id: 0,
        product_id: 0,
        aux_firmware_revision: None,
    };
    /// QEMU `ipmi-bmc-sim`'s Get BT Interface Capabilities answer: one
    /// outstanding request, 255-byte buffers, 10 s request-to-response,
    /// 0 retries (what `ipmi-bmc-sim` answers under `scripts/qemu-run-x86.sh`).
    pub const QEMU_BT_CAPABILITIES: BtCapabilities = BtCapabilities {
        outstanding_requests: 1,
        input_buffer: 0xff,
        output_buffer: 0xff,
        req2rsp_secs: 10,
        retries: 0,
    };
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            layout: RegLayout::DEFAULT,
            device_id: Self::QEMU_DEVICE_ID,
            bt_capabilities: Self::QEMU_BT_CAPABILITIES,
            ibf_latency: Duration::from_micros(20),
            response_latency: Duration::from_micros(200),
            attention: false,
        }
    }
}

/// A fault to inject. Faults stay until [`clear_faults`](KcsModel::clear_faults).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// KCS: the BMC never consumes host writes (`IBF` stays set).
    IbfStuck,
    /// KCS: the status register reports `ERROR_STATE` whatever the BMC is doing.
    BogusState,
    /// KCS: `GET_STATUS/ABORT` answers this status code instead of 0.
    AbortCode(u8),
    /// The BMC never produces a response (KCS: no `OBF` in `READ_STATE`;
    /// BT: no `B2H_ATN`).
    DropResponse,
    /// Drop the next response only, then behave (exercises one recovery).
    DropNextResponse,
    /// BT: the response carries the wrong sequence number.
    WrongSeq,
    /// BT: `B_BUSY` stays set and nothing is consumed.
    BmcBusy,
    /// Answer every command with this completion code.
    Completion(u8),
}

/// Counters for assertions.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    /// Requests the BMC executed.
    pub requests: u64,
    /// Responses the host read to the end.
    pub responses_read: u64,
    /// KCS: `GET_STATUS/ABORT` control codes received.
    pub aborts: u64,
    /// KCS: protocol violations that drove the state to `ERROR`.
    pub protocol_errors: u64,
    /// BT: `BMC_HWRST` pulses.
    pub hw_resets: u64,
    /// BT: soft/warm resets received as commands.
    pub warm_resets: u64,
    /// Register accesses of a width other than the configured `regsize`.
    pub bad_width: u64,
}

/// The BMC behind an interface: executes IPMI requests.
#[derive(Debug, Clone)]
pub struct Bmc {
    cfg: ModelConfig,
    faults: Vec<Fault>,
    /// Counters.
    pub stats: Stats,
    /// Every request executed, as `(netfn, lun, cmd, data)`.
    pub log: Vec<(u8, u8, u8, Vec<u8>)>,
}

impl Bmc {
    fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            faults: Vec::new(),
            stats: Stats::default(),
            log: Vec::new(),
        }
    }

    fn has(&self, f: Fault) -> bool {
        self.faults.contains(&f)
    }
    fn fault_code(&self) -> Option<u8> {
        self.faults.iter().find_map(|f| match f {
            Fault::AbortCode(c) => Some(*c),
            _ => None,
        })
    }
    /// Should this response be dropped? Consumes a `DropNextResponse`.
    fn drop_response(&mut self) -> bool {
        if let Some(i) = self
            .faults
            .iter()
            .position(|f| *f == Fault::DropNextResponse)
        {
            self.faults.remove(i);
            return true;
        }
        self.has(Fault::DropResponse)
    }
    fn forced_completion(&self) -> Option<u8> {
        self.faults.iter().find_map(|f| match f {
            Fault::Completion(c) => Some(*c),
            _ => None,
        })
    }

    /// Execute one request (`[netfn/lun, cmd, data...]`) and return the
    /// response (`[netfn/lun, cmd, cc, data...]`).
    pub fn execute(&mut self, request: &[u8]) -> Vec<u8> {
        self.stats.requests += 1;
        let Some(req) = Request::decode(request) else {
            // Too short to be a request: answer what we can.
            let hdr = request.first().copied().unwrap_or(0) | 0x04;
            return vec![hdr, request.get(1).copied().unwrap_or(0), 0xc7];
        };
        self.log
            .push((req.netfn, req.lun, req.cmd, req.data.to_vec()));
        let (cc, data): (u8, Vec<u8>) = if let Some(c) = self.forced_completion() {
            (c, Vec::new())
        } else {
            match (req.netfn, req.cmd) {
                (netfn::APP_REQUEST, cmd::GET_DEVICE_ID) => {
                    let (b, n) = self.cfg.device_id.encode();
                    (0, b[..n].to_vec())
                }
                (netfn::APP_REQUEST, cmd::GET_BT_INTERFACE_CAPABILITIES) => {
                    (0, self.cfg.bt_capabilities.encode().to_vec())
                }
                // IPMI 2.0 §20.4: 0x55 = no error, second byte reserved.
                (netfn::APP_REQUEST, cmd::GET_SELF_TEST_RESULTS) => (0, vec![0x55, 0x00]),
                // §27.7: timer use, actions, pre-timeout, flags, initial count, present count.
                (netfn::APP_REQUEST, cmd::GET_WATCHDOG) => {
                    (0, vec![0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00])
                }
                // QEMU answers 0x08 (system event logging enabled).
                (netfn::APP_REQUEST, cmd::GET_BMC_GLOBAL_ENABLES) => (0, vec![0x08]),
                (netfn::APP_REQUEST, cmd::WARM_RESET | cmd::COLD_RESET) => {
                    self.stats.warm_resets += 1;
                    (0, Vec::new())
                }
                _ => (CompletionCode::INVALID_COMMAND.0, Vec::new()),
            }
        };
        let mut rsp = vec![((req.netfn | 1) << 2) | req.lun, req.cmd, cc];
        rsp.extend_from_slice(&data);
        rsp
    }
}

/// Access-width shim: register index for `offset`, or `None` when the
/// offset is not a register start.
fn reg_index(layout: RegLayout, offset: usize, nregs: u8) -> Option<u8> {
    let spacing = usize::from(layout.regspacing);
    if !offset.is_multiple_of(spacing) {
        return None;
    }
    let idx = offset / spacing;
    (idx < usize::from(nregs)).then_some(idx as u8)
}

fn width_ok(layout: RegLayout, width: Width) -> bool {
    width.bytes() == usize::from(layout.regsize)
}

// ---------------------------------------------------------------------------
// KCS
// ---------------------------------------------------------------------------

/// What the BMC is doing on a KCS interface (bits 7:6 of the status register).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum KcsPhase {
    Idle,
    /// Receiving a request; `end` once `WRITE_END` was seen.
    Write {
        end: bool,
    },
    /// Streaming a response (or the abort status code).
    Read,
    Error,
}

impl KcsPhase {
    const fn code(self) -> u8 {
        match self {
            Self::Idle => KCS_IDLE_STATE,
            Self::Write { .. } => KCS_WRITE_STATE,
            Self::Read => KCS_READ_STATE,
            Self::Error => KCS_ERROR_STATE,
        }
    }
}

/// A host write waiting for the BMC to consume it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Pending {
    Cmd(u8),
    Data(u8),
}

/// A KCS interface with a [`Bmc`] behind it.
#[derive(Debug, Clone)]
pub struct KcsModel {
    /// The BMC.
    pub bmc: Bmc,
    layout: RegLayout,
    phase: KcsPhase,
    /// `OBF` and the byte in the output register.
    obf: Option<u8>,
    /// `IBF`: the host's write and when the BMC consumes it.
    ibf: Option<(Pending, Instant)>,
    atn: bool,
    request: Vec<u8>,
    /// Response bytes still to offer, after the one in `obf`.
    response: VecDeque<u8>,
    /// The response becomes visible at this time.
    response_due: Option<Instant>,
    /// The abort dialogue is in progress: the status code was offered,
    /// the dummy byte comes next.
    aborting: bool,
    bus: Presence,
    now: Instant,
}

impl KcsModel {
    /// An idle KCS interface.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let atn = cfg.attention;
        let layout = cfg.layout;
        Self {
            bmc: Bmc::new(cfg),
            layout,
            phase: KcsPhase::Idle,
            obf: None,
            ibf: None,
            atn,
            request: Vec::new(),
            response: VecDeque::new(),
            response_due: None,
            aborting: false,
            bus: Presence::new(layout.span(ipmi::regs::KCS_REGS)),
            now: Instant::ZERO,
        }
    }

    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.bmc.cfg
    }
    /// Inject a fault.
    pub fn inject(&mut self, f: Fault) {
        self.bmc.faults.push(f);
    }
    /// Remove every fault.
    pub fn clear_faults(&mut self) {
        self.bmc.faults.clear();
    }
    /// Leave the bus: every register reads all ones, writes are dropped.
    pub fn vanish(&mut self) {
        self.bus.vanish();
    }
    /// Raise or drop `ATN`.
    pub fn set_attention(&mut self, on: bool) {
        self.atn = on;
    }
    /// The BMC's state as the status register reports it.
    #[must_use]
    pub fn status(&self) -> u8 {
        let phase = if self.bmc.has(Fault::BogusState) {
            KCS_ERROR_STATE
        } else {
            self.phase.code()
        };
        (phase << 6)
            | if self.obf.is_some() { KCS_OBF } else { 0 }
            | if self.ibf.is_some() { KCS_IBF } else { 0 }
            | if self.atn { KCS_ATN } else { 0 }
    }

    fn protocol_error(&mut self) {
        self.bmc.stats.protocol_errors += 1;
        self.phase = KcsPhase::Error;
        self.response.clear();
        self.response_due = None;
    }

    /// The BMC takes the host's write out of the input buffer.
    fn consume(&mut self, p: Pending) {
        match p {
            Pending::Cmd(KCS_WRITE_START) => {
                // §9.15.2: enters WRITE_STATE; any pending output is stale.
                self.request.clear();
                self.response.clear();
                self.response_due = None;
                self.aborting = false;
                self.phase = KcsPhase::Write { end: false };
            }
            Pending::Cmd(KCS_WRITE_END) => match self.phase {
                KcsPhase::Write { .. } => self.phase = KcsPhase::Write { end: true },
                _ => self.protocol_error(),
            },
            Pending::Cmd(KCS_GET_STATUS_ABORT) => {
                // §9.15.3: the BMC abandons the transfer; the next data byte
                // (0) makes it offer the status code in READ_STATE.
                self.bmc.stats.aborts += 1;
                self.request.clear();
                self.response.clear();
                self.response_due = None;
                self.aborting = true;
                self.phase = KcsPhase::Write { end: false };
            }
            Pending::Cmd(_) => self.protocol_error(),
            Pending::Data(b) => match self.phase {
                KcsPhase::Write { end } if self.aborting => {
                    // The zero after ABORT: offer the status code.
                    let _ = (end, b);
                    let code = self.bmc.fault_code().unwrap_or(0);
                    self.obf = Some(code);
                    self.phase = KcsPhase::Read;
                }
                KcsPhase::Write { end: false } => self.request.push(b),
                KcsPhase::Write { end: true } => {
                    self.request.push(b);
                    let rsp = self.bmc.execute(&self.request.clone());
                    self.phase = KcsPhase::Read;
                    if self.bmc.drop_response() {
                        return;
                    }
                    self.response = rsp.into();
                    self.response_due = Some(self.now + self.bmc.cfg.response_latency);
                }
                KcsPhase::Read => {
                    if b == KCS_READ_BYTE {
                        if self.aborting {
                            // The status code was read: the dummy byte, then idle.
                            self.aborting = false;
                            self.obf = Some(0);
                            self.phase = KcsPhase::Idle;
                        } else if let Some(next) = self.response.pop_front() {
                            self.obf = Some(next);
                        } else {
                            // §9.15.2: last byte acknowledged; dummy byte, IDLE_STATE.
                            self.bmc.stats.responses_read += 1;
                            self.obf = Some(0);
                            self.phase = KcsPhase::Idle;
                        }
                    } else {
                        self.protocol_error();
                    }
                }
                KcsPhase::Idle | KcsPhase::Error => self.protocol_error(),
            },
        }
    }

    fn advance(&mut self, now: Instant) -> Option<Instant> {
        self.now = now;
        if let Some((p, at)) = self.ibf
            && at <= now
            && !self.bmc.has(Fault::IbfStuck)
        {
            self.ibf = None;
            self.consume(p);
        }
        if let Some(due) = self.response_due
            && due <= now
            && self.obf.is_none()
        {
            self.response_due = None;
            if let Some(first) = self.response.pop_front() {
                self.obf = Some(first);
            }
        }
        let mut next: Option<Instant> = None;
        for t in [self.ibf.map(|(_, t)| t), self.response_due]
            .into_iter()
            .flatten()
        {
            next = Some(next.map_or(t, |n: Instant| n.min(t)));
        }
        next
    }

    fn host_write(&mut self, idx: u8, value: u8) {
        if self.ibf.is_some() {
            // Writing with IBF set overwrites the input buffer (the host
            // broke the protocol; the BMC sees only the last byte).
            self.bmc.stats.protocol_errors += 1;
        }
        let p = if idx == KCS_STATUS {
            Pending::Cmd(value)
        } else {
            Pending::Data(value)
        };
        self.ibf = Some((p, self.now + self.bmc.cfg.ibf_latency));
    }

    fn host_read(&mut self, idx: u8) -> u8 {
        if idx == KCS_STATUS {
            return self.status();
        }
        // Data_Out: reading clears OBF. The next response byte is not
        // offered until the host acknowledges with READ (§9.15.2); a read
        // with OBF clear returns 0 here.
        self.obf.take().unwrap_or_default()
    }
}

impl Device for KcsModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.bus.guard(offset, width) {
            return v;
        }
        // The BMC's latencies run between ticks: catch up to the access.
        sim::catch_up(self, cx);
        if !width_ok(self.layout, width) {
            self.bmc.stats.bad_width += 1;
        }
        let Some(idx) = reg_index(self.layout, offset, ipmi::regs::KCS_REGS) else {
            return width.mask();
        };
        u64::from(self.host_read(idx)) << self.layout.regshift
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.bus.accepts(offset, width) {
            return;
        }
        sim::catch_up(self, cx);
        if !width_ok(self.layout, width) {
            self.bmc.stats.bad_width += 1;
        }
        let Some(idx) = reg_index(self.layout, offset, ipmi::regs::KCS_REGS) else {
            return;
        };
        self.host_write(idx, (value >> self.layout.regshift) as u8);
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let now = cx.now();
        self.advance(now)
    }

    /// KCS has no interrupt in this model (QEMU's `isa-ipmi-kcs` can raise
    /// one on `OBF`; the driver is polled).
    fn irq_asserted(&self) -> bool {
        false
    }
}

// ---------------------------------------------------------------------------
// BT
// ---------------------------------------------------------------------------

/// A BT interface with a [`Bmc`] behind it.
#[derive(Debug, Clone)]
pub struct BtModel {
    /// The BMC.
    pub bmc: Bmc,
    layout: RegLayout,
    ctrl: u8,
    intmask: u8,
    h2b: Vec<u8>,
    h2b_wr: usize,
    b2h: Vec<u8>,
    b2h_rd: usize,
    /// A request was taken; the response appears at this time.
    response_due: Option<Instant>,
    bus: Presence,
    now: Instant,
}

impl BtModel {
    /// An idle BT interface.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let layout = cfg.layout;
        let ctrl = if cfg.attention { BT_SMS_ATN } else { 0 };
        Self {
            bmc: Bmc::new(cfg),
            layout,
            ctrl,
            intmask: 0,
            h2b: Vec::new(),
            h2b_wr: 0,
            b2h: Vec::new(),
            b2h_rd: 0,
            response_due: None,
            bus: Presence::new(layout.span(ipmi::regs::BT_REGS)),
            now: Instant::ZERO,
        }
    }

    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.bmc.cfg
    }
    /// Inject a fault.
    pub fn inject(&mut self, f: Fault) {
        self.bmc.faults.push(f);
    }
    /// Remove every fault.
    pub fn clear_faults(&mut self) {
        self.bmc.faults.clear();
    }
    /// Leave the bus.
    pub fn vanish(&mut self) {
        self.bus.vanish();
    }
    /// The control/status register.
    #[must_use]
    pub fn status(&self) -> u8 {
        if self.bmc.has(Fault::BmcBusy) {
            self.ctrl | BT_B_BUSY
        } else {
            self.ctrl
        }
    }
    /// The interrupt mask register.
    #[must_use]
    pub fn intmask(&self) -> u8 {
        self.intmask
    }
    /// Raise `SMS_ATN`.
    pub fn set_sms_attention(&mut self) {
        self.ctrl |= BT_SMS_ATN;
    }

    /// `BMC_HWRST`: back to the reset state.
    fn hw_reset(&mut self) {
        self.bmc.stats.hw_resets += 1;
        self.ctrl &= BT_SMS_ATN; // the BMC's own flag survives
        self.h2b.clear();
        self.h2b_wr = 0;
        self.b2h.clear();
        self.b2h_rd = 0;
        self.response_due = None;
    }

    fn write_ctrl(&mut self, v: u8) {
        // §11.4: write-1-to-clear or toggle bits; writing 0 does nothing.
        if v & BT_CLR_WR_PTR != 0 {
            self.h2b.clear();
            self.h2b_wr = 0;
        }
        if v & BT_CLR_RD_PTR != 0 {
            self.b2h_rd = 0;
        }
        if v & BT_H2B_ATN != 0 && !self.bmc.has(Fault::BmcBusy) {
            // The host says a request is in the buffer: take it.
            self.ctrl |= BT_H2B_ATN | BT_B_BUSY;
            self.response_due = Some(self.now + self.bmc.cfg.response_latency);
        }
        if v & BT_B2H_ATN != 0 {
            self.ctrl &= !BT_B2H_ATN;
        }
        if v & BT_SMS_ATN != 0 {
            self.ctrl &= !BT_SMS_ATN;
        }
        if v & BT_OEM0 != 0 {
            self.ctrl ^= BT_OEM0;
        }
        if v & BT_H_BUSY != 0 {
            self.ctrl ^= BT_H_BUSY;
        }
    }

    fn consume_request(&mut self) {
        let req = std::mem::take(&mut self.h2b);
        self.h2b_wr = 0;
        self.ctrl &= !(BT_H2B_ATN | BT_B_BUSY);
        // [len, netfn/lun, seq, cmd, data...]; len counts everything after it.
        if req.len() < 4 || usize::from(req[0]) + 1 != req.len() {
            // Malformed: the BMC ignores it (a real one may answer 0xc7).
            return;
        }
        let seq = req[2];
        let mut body = vec![req[1], req[3]];
        body.extend_from_slice(&req[4..]);
        let rsp = self.bmc.execute(&body);
        if self.bmc.drop_response() {
            return;
        }
        let seq = if self.bmc.has(Fault::WrongSeq) {
            seq.wrapping_add(1)
        } else {
            seq
        };
        // [len, netfn/lun, seq, cmd, cc, data...]
        let mut out = vec![(rsp.len() + 1) as u8, rsp[0], seq, rsp[1]];
        out.extend_from_slice(&rsp[2..]);
        self.b2h = out;
        self.b2h_rd = 0;
        self.ctrl |= BT_B2H_ATN;
        if self.intmask & BT_INTMASK_B2H_IRQEN != 0 {
            self.intmask |= BT_INTMASK_B2H_IRQ;
        }
    }

    fn advance(&mut self, now: Instant) -> Option<Instant> {
        self.now = now;
        if let Some(due) = self.response_due
            && due <= now
        {
            self.response_due = None;
            self.consume_request();
        }
        self.response_due
    }
}

impl Device for BtModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.bus.guard(offset, width) {
            return v;
        }
        // The BMC's latencies run between ticks: catch up to the access.
        sim::catch_up(self, cx);
        if !width_ok(self.layout, width) {
            self.bmc.stats.bad_width += 1;
        }
        let Some(idx) = reg_index(self.layout, offset, ipmi::regs::BT_REGS) else {
            return width.mask();
        };
        let v = match idx {
            BT_CTRL => self.status(),
            BT_DATA => {
                let b = self.b2h.get(self.b2h_rd).copied().unwrap_or(0);
                if self.b2h_rd < self.b2h.len() {
                    self.b2h_rd += 1;
                    if self.b2h_rd == self.b2h.len() {
                        self.bmc.stats.responses_read += 1;
                    }
                }
                b
            }
            _ => self.intmask,
        };
        u64::from(v) << self.layout.regshift
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.bus.accepts(offset, width) {
            return;
        }
        sim::catch_up(self, cx);
        if !width_ok(self.layout, width) {
            self.bmc.stats.bad_width += 1;
        }
        let Some(idx) = reg_index(self.layout, offset, ipmi::regs::BT_REGS) else {
            return;
        };
        let v = (value >> self.layout.regshift) as u8;
        match idx {
            BT_CTRL => self.write_ctrl(v),
            BT_DATA => {
                if self.h2b.len() < IPMI_MAX_MSG_LENGTH + 4 {
                    self.h2b.push(v);
                    self.h2b_wr += 1;
                }
            }
            _ => {
                if v & BT_BMC_HWRST != 0 {
                    self.hw_reset();
                }
                if v & BT_INTMASK_B2H_IRQ != 0 {
                    self.intmask &= !BT_INTMASK_B2H_IRQ;
                }
                self.intmask = (self.intmask & !BT_INTMASK_B2H_IRQEN) | (v & BT_INTMASK_B2H_IRQEN);
            }
        }
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let now = cx.now();
        self.advance(now)
    }

    /// The `B2H` interrupt: pending and enabled.
    fn irq_asserted(&self) -> bool {
        self.intmask & (BT_INTMASK_B2H_IRQEN | BT_INTMASK_B2H_IRQ)
            == (BT_INTMASK_B2H_IRQEN | BT_INTMASK_B2H_IRQ)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::BusAddr;

    fn bus() -> Ctx {
        Ctx::new(BusAddr(0))
    }

    #[test]
    fn bmc_answers_device_id_and_rejects_unknown() {
        let mut bmc = Bmc::new(ModelConfig::default());
        let rsp = bmc.execute(&[0x18, 0x01]);
        assert_eq!(&rsp[..3], &[0x1c, 0x01, 0x00]);
        assert_eq!(rsp.len(), 3 + 11);
        assert_eq!(rsp[3 + 4], 0x02, "IPMI 2.0");
        let rsp = bmc.execute(&[0x18, 0x99]);
        assert_eq!(rsp, vec![0x1c, 0x99, 0xc1]);
        assert_eq!(bmc.stats.requests, 2);
    }

    #[test]
    fn kcs_write_sets_ibf_until_consumed() {
        let mut m = KcsModel::new(ModelConfig::default());
        let mut b = bus();
        assert_eq!(m.mmio_read(&mut b, 1, Width::W8), 0);
        m.mmio_write(&mut b, 1, Width::W8, u64::from(KCS_WRITE_START));
        assert_eq!(m.mmio_read(&mut b, 1, Width::W8) as u8 & KCS_IBF, KCS_IBF);
        let next = m.tick(b.at(Instant::ZERO)).unwrap();
        m.tick(b.at(next));
        let st = m.mmio_read(&mut b, 1, Width::W8) as u8;
        assert_eq!(st & KCS_IBF, 0);
        assert_eq!(st >> 6, KCS_WRITE_STATE);
    }

    #[test]
    fn bt_toggles_and_answers() {
        let mut m = BtModel::new(ModelConfig::default());
        let mut b = bus();
        m.mmio_write(&mut b, 0, Width::W8, u64::from(BT_H_BUSY));
        assert_eq!(m.status() & BT_H_BUSY, BT_H_BUSY);
        m.mmio_write(&mut b, 0, Width::W8, u64::from(BT_H_BUSY));
        assert_eq!(m.status() & BT_H_BUSY, 0);
        m.mmio_write(&mut b, 0, Width::W8, u64::from(BT_CLR_WR_PTR));
        for byte in [3u8, 0x18, 7, 0x01] {
            m.mmio_write(&mut b, 1, Width::W8, u64::from(byte));
        }
        m.mmio_write(&mut b, 0, Width::W8, u64::from(BT_H2B_ATN));
        assert_eq!(
            m.status() & (BT_H2B_ATN | BT_B_BUSY),
            BT_H2B_ATN | BT_B_BUSY
        );
        let due = m.tick(b.at(Instant::ZERO)).unwrap();
        m.tick(b.at(due));
        assert_eq!(m.status() & BT_B2H_ATN, BT_B2H_ATN);
        m.mmio_write(&mut b, 0, Width::W8, u64::from(BT_CLR_RD_PTR));
        let len = m.mmio_read(&mut b, 1, Width::W8) as u8;
        assert_eq!(len, 3 + 11 + 1);
        assert_eq!(m.mmio_read(&mut b, 1, Width::W8), 0x1c);
        assert_eq!(m.mmio_read(&mut b, 1, Width::W8), 7, "seq echoed");
        assert_eq!(m.mmio_read(&mut b, 1, Width::W8), 0x01);
        assert_eq!(m.mmio_read(&mut b, 1, Width::W8), 0x00);
    }
}
