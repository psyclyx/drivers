//! The TIS / PTP FIFO register set (TCG PTP §6.3, TIS 1.3 §10) in front of
//! the responder: five localities, the locality arbitration of
//! `TPM_ACCESS`, the `TPM_STS` state machine (Idle, Ready, Reception,
//! Execution, Completion), a byte FIFO with a burst count, the interrupt
//! registers (recorded, never asserted: the driver polls).

use std::collections::VecDeque;
use std::time::Duration;

use hw::Instant;
use sim::Width;
use tpm::regs::{self, Access, IntfCaps, Sts8};

/// Locality-0 offsets, from the driver's `regs::TIS` map.
mod off {
    use super::regs;
    pub(super) const ACCESS: usize = regs::TPM_ACCESS.offset;
    pub(super) const INT_ENABLE: usize = regs::TPM_INT_ENABLE.offset;
    pub(super) const INT_VECTOR: usize = regs::TPM_INT_VECTOR.offset;
    pub(super) const INT_STATUS: usize = regs::TPM_INT_STATUS.offset;
    pub(super) const INTF_CAPS: usize = regs::TPM_INTF_CAPS.offset;
    pub(super) const STS: usize = regs::TPM_STS.offset;
    pub(super) const DATA_FIFO: usize = regs::TPM_DATA_FIFO.offset;
    pub(super) const INTF_ID: usize = regs::TPM_INTF_ID.offset;
    pub(super) const DID_VID: usize = regs::TPM_DID_VID.offset;
    pub(super) const RID: usize = regs::TPM_RID.offset;
}

use crate::responder::Responder;
use crate::{Fault, Faults};

/// Localities modelled.
pub const LOCALITIES: usize = 5;

/// The `TPM_STS` state machine (PTP §6.3.2.3 figure "TPM state
/// transitions").
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// After reset or `commandReady` cleared: nothing accepted but
    /// `commandReady`.
    Idle,
    /// `commandReady` set, FIFO empty, waiting for command bytes.
    Ready,
    /// Command bytes arriving (`dataExpect`).
    Reception,
    /// Command complete, `GO` written, executing until `exec_done`.
    Execution,
    /// Response in the FIFO (`dataAvail`).
    Completion,
}

/// Static TIS properties.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TisConfig {
    /// `TPM_DID_VID`.
    pub did_vid: u32,
    /// `TPM_RID`.
    pub rid: u8,
    /// `TPM_INTF_CAPS` (default: PTP FIFO, every interrupt source, 64-byte
    /// transfers, static burst count).
    pub intf_caps: u32,
    /// `TPM_INTF_ID` low dword (default: FIFO active, TIS and CRB
    /// capable, locality 0-4).
    pub intf_id: u32,
    /// Burst count reported while receiving a command or holding a
    /// response.
    pub burst_count: u16,
    /// Time from power-on until `tpmRegValidSts` is set.
    pub startup_latency: Duration,
    /// Time for a locality request to be granted.
    pub locality_latency: Duration,
    /// Time from `GO` to `dataAvail`.
    pub exec_latency: Duration,
}

impl Default for TisConfig {
    fn default() -> Self {
        Self {
            // A "PURE" vendor id with device 0x0001.
            did_vid: 0x0001_1af4,
            rid: 0x01,
            intf_caps: (3 << 28) | (3 << 9) | 0x187,
            intf_id: 0x0000_6100 | (1 << 8),
            burst_count: 64,
            startup_latency: Duration::from_micros(100),
            locality_latency: Duration::from_micros(10),
            exec_latency: Duration::from_micros(500),
        }
    }
}

/// The TIS register set.
#[derive(Debug)]
pub struct TisModel {
    cfg: TisConfig,
    /// `activeLocality`, if any.
    active: Option<u8>,
    /// Localities with `requestUse` pending and when they were asked.
    requested: [Option<Instant>; LOCALITIES],
    valid_at: Instant,
    state: State,
    cmd: Vec<u8>,
    rsp: VecDeque<u8>,
    /// The response as sent, for `responseRetry`.
    last_rsp: Vec<u8>,
    exec_done: Option<Instant>,
    int_enable: [u32; LOCALITIES],
    int_vector: [u8; LOCALITIES],
    int_status: [u32; LOCALITIES],
    now: Instant,
    /// Writes to `TPM_STS` with `GO`, in order (how many commands ran).
    pub go_writes: u64,
    /// `commandReady` writes (aborts/readies).
    pub ready_writes: u64,
    /// `responseRetry` writes.
    pub response_retries: u64,
}

impl TisModel {
    /// A TIS at power-on.
    #[must_use]
    pub fn new(cfg: TisConfig) -> Self {
        Self {
            cfg,
            active: None,
            requested: [None; LOCALITIES],
            valid_at: Instant::ZERO + cfg.startup_latency,
            state: State::Idle,
            cmd: Vec::new(),
            rsp: VecDeque::new(),
            last_rsp: Vec::new(),
            exec_done: None,
            int_enable: [0; LOCALITIES],
            int_vector: [0; LOCALITIES],
            int_status: [0; LOCALITIES],
            now: Instant::ZERO,
            go_writes: 0,
            ready_writes: 0,
            response_retries: 0,
        }
    }
    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &TisConfig {
        &self.cfg
    }
    /// The active locality.
    #[must_use]
    pub fn active_locality(&self) -> Option<u8> {
        self.active
    }
    /// The state machine's state.
    #[must_use]
    pub fn state(&self) -> State {
        self.state
    }
    /// `TPM_INT_ENABLE(l)` as last written.
    #[must_use]
    pub fn int_enable(&self, l: u8) -> u32 {
        self.int_enable[usize::from(l)]
    }

    fn valid(&self) -> bool {
        self.now >= self.valid_at
    }

    /// Settle pending locality requests and command execution at `now`.
    pub fn advance(&mut self, now: Instant, tpm: &mut Responder, faults: Faults) {
        self.now = now;
        // Locality arbitration: the lowest pending request wins when no
        // locality is active (higher localities seize in the spec; the
        // driver only ever uses 0).
        if self.active.is_none() && !faults.has(Fault::LocalityDenied) {
            for l in 0..LOCALITIES {
                if let Some(at) = self.requested[l]
                    && now >= at + self.cfg.locality_latency
                {
                    self.requested[l] = None;
                    self.active = Some(l as u8);
                    self.int_status[l] |= 1 << 2; // localityChangeInt
                    break;
                }
            }
        }
        if self.state == State::Execution
            && let Some(done) = self.exec_done
            && now >= done
            && !faults.has(Fault::NeverCompletes)
        {
            self.exec_done = None;
            if faults.has(Fault::Abort) {
                self.cmd.clear();
                self.state = State::Ready;
                return;
            }
            let rsp = tpm.execute(&self.cmd);
            self.cmd.clear();
            self.last_rsp.clone_from(&rsp);
            self.rsp = rsp.into();
            self.state = State::Completion;
            for s in &mut self.int_status {
                *s |= 1; // dataAvailInt
            }
        }
    }

    /// When does the model next want to be ticked?
    #[must_use]
    pub fn next_event(&self) -> Option<Instant> {
        let mut next: Option<Instant> = None;
        let mut want = |t: Instant| next = Some(next.map_or(t, |n| n.min(t)));
        if !self.valid() {
            want(self.valid_at);
        }
        for r in self.requested.iter().flatten() {
            want(*r + self.cfg.locality_latency);
        }
        if let Some(d) = self.exec_done {
            want(d);
        }
        next
    }

    fn access(&self, l: usize, faults: Faults) -> u8 {
        if !self.valid() {
            return 0;
        }
        let mut a = Access::VALID.mask();
        if self.active == Some(l as u8) {
            a |= Access::ACTIVE_LOCALITY.mask();
        }
        if self.requested[l].is_some()
            || (faults.has(Fault::LocalityDenied) && self.requested[l].is_some())
        {
            a |= Access::REQUEST_USE.mask();
        }
        if self.requested.iter().any(Option::is_some) && self.active.is_some() {
            a |= Access::REQUEST_PENDING.mask();
        }
        a
    }

    fn sts(&self, l: usize, faults: Faults) -> u32 {
        if !self.valid() || self.active != Some(l as u8) {
            // The spec returns 0xFF for a locality that does not own the TPM
            // on some chips; Linux treats READ_ZERO bits as "invalid".
            return 0xff;
        }
        let mut s: u32 = 0;
        let burst = if faults.has(Fault::BurstCountZero) {
            0
        } else {
            u32::from(self.cfg.burst_count)
        };
        match self.state {
            // stsValid is clear while executing on many chips; PTP allows
            // either. Keep it clear so the driver's completion test is
            // exercised.
            State::Idle | State::Execution => {}
            State::Ready => {
                // A TPM that "never becomes ready" shows stsValid without
                // commandReady, so the driver writes commandReady and waits.
                s |= u32::from(Sts8::VALID.mask());
                if !faults.has(Fault::NeverReady) {
                    s |= u32::from(Sts8::COMMAND_READY.mask());
                    s |= burst << 8;
                }
            }
            State::Reception => {
                s |= u32::from(Sts8::VALID.mask());
                let complete = tpm::Header::parse(&self.cmd)
                    .is_some_and(|h| self.cmd.len() >= h.length as usize);
                if !complete || faults.has(Fault::DataExpectStuck) {
                    s |= u32::from(Sts8::DATA_EXPECT.mask());
                }
                s |= burst << 8;
            }
            State::Completion => {
                s |= u32::from(Sts8::VALID.mask());
                if !self.rsp.is_empty() {
                    s |= u32::from(Sts8::DATA_AVAIL.mask());
                    s |= (self.rsp.len() as u32).min(burst) << 8;
                }
            }
        }
        s |= 1 << 26; // tpmFamily = 2.0
        s
    }

    /// Register read.
    pub fn read(&mut self, offset: usize, width: Width, faults: Faults) -> u64 {
        let l = (offset >> 12) & 0xf;
        let reg = offset & 0xfff;
        if l >= LOCALITIES {
            return width.mask();
        }
        let dword: u32 = match reg & !3 {
            off::ACCESS => u32::from(self.access(l, faults)),
            off::INT_ENABLE => self.int_enable[l],
            off::INT_VECTOR => u32::from(self.int_vector[l]),
            off::INT_STATUS => self.int_status[l],
            off::INTF_CAPS => self.cfg.intf_caps,
            off::STS => self.sts(l, faults),
            off::DATA_FIFO => {
                // The FIFO: one byte per byte read, regardless of width.
                let mut v: u64 = 0;
                if self.state == State::Completion && self.active == Some(l as u8) {
                    for i in 0..width.bytes() {
                        let b = self.rsp.pop_front().unwrap_or(0);
                        v |= u64::from(b) << (8 * i);
                    }
                }
                return v;
            }
            off::INTF_ID => self.cfg.intf_id,
            off::DID_VID => self.cfg.did_vid,
            off::RID => u32::from(self.cfg.rid),
            _ => 0, // 0x034 (TPM_INTF_ID high), reserved
        };
        (u64::from(dword) >> ((offset & 3) * 8)) & width.mask()
    }

    /// Register write.
    pub fn write(&mut self, offset: usize, width: Width, value: u64, faults: Faults) {
        let l = (offset >> 12) & 0xf;
        let reg = offset & 0xfff;
        if l >= LOCALITIES || !self.valid() {
            return;
        }
        let byte = (value & 0xff) as u8;
        match reg {
            off::ACCESS => self.write_access(l, byte),
            off::INT_ENABLE => self.int_enable[l] = value as u32,
            off::INT_VECTOR => self.int_vector[l] = byte,
            off::INT_STATUS => self.int_status[l] &= !(value as u32),
            off::STS if self.active == Some(l as u8) => self.write_sts(byte, faults),
            off::DATA_FIFO if self.active == Some(l as u8) => {
                for i in 0..width.bytes() {
                    self.write_fifo(((value >> (8 * i)) & 0xff) as u8, faults);
                }
            }
            _ => {}
        }
    }

    fn write_access(&mut self, l: usize, v: u8) {
        if v & Access::REQUEST_USE.mask() != 0 && self.active != Some(l as u8) {
            self.requested[l] = Some(self.now);
        }
        if v & Access::ACTIVE_LOCALITY.mask() != 0 && self.active == Some(l as u8) {
            // Relinquish: back to Idle, FIFO dropped.
            self.active = None;
            self.state = State::Idle;
            self.cmd.clear();
            self.rsp.clear();
            self.exec_done = None;
        }
        if v & Access::SEIZE.mask() != 0 && self.active.is_some_and(|a| usize::from(a) < l) {
            self.active = Some(l as u8);
            self.state = State::Idle;
        }
    }

    fn write_sts(&mut self, v: u8, faults: Faults) {
        if v & Sts8::COMMAND_READY.mask() != 0 {
            self.ready_writes += 1;
            self.cmd.clear();
            self.rsp.clear();
            self.exec_done = None;
            self.state = if faults.has(Fault::NeverReady) {
                State::Idle
            } else {
                State::Ready
            };
        }
        if v & Sts8::GO.mask() != 0 && self.state == State::Reception {
            self.go_writes += 1;
            let complete =
                tpm::Header::parse(&self.cmd).is_some_and(|h| self.cmd.len() >= h.length as usize);
            if complete {
                self.state = State::Execution;
                self.exec_done = Some(self.now + self.cfg.exec_latency);
            }
        }
        if v & Sts8::RESPONSE_RETRY.mask() != 0 && self.state == State::Completion {
            self.response_retries += 1;
            self.rsp = self.last_rsp.clone().into();
        }
    }

    fn write_fifo(&mut self, b: u8, _faults: Faults) {
        match self.state {
            State::Ready => {
                self.state = State::Reception;
                self.cmd.push(b);
            }
            State::Reception => {
                let complete = tpm::Header::parse(&self.cmd)
                    .is_some_and(|h| self.cmd.len() >= h.length as usize);
                if !complete {
                    self.cmd.push(b);
                }
            }
            _ => {}
        }
    }

    /// The `TPM_INTF_CAPS` decode, for tests.
    #[must_use]
    pub fn intf_caps(&self) -> IntfCaps {
        IntfCaps(self.cfg.intf_caps)
    }
}
