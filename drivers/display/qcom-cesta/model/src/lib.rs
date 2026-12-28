//! Voter registers with the state machines behind them, and a resource
//! manager that remembers its votes.
//!
//! The model checks that a flush reaches a connected client with the right
//! to gate its clock. Breaches are kept in [`Model::violations`].
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use core::future::{Future, ready};
use hw::{Diag, Instant, Kind, Mmio, Reg, Sleep, Window, time::us};
use interconnect::{Bandwidth, Path};
use qcom_cesta::{
    CLIENTS, Timeouts, Voter, Windows,
    regs::{
        CLIENT_STRIDE, CLK_GATE_ALLOW, DRV_ID, MISC_CMD, PWR_CTRL_STATUS, SCC_CLK_GATE_SEL,
        SCC_CTRL, SCC_FLUSH_MISSED, SCC_FLUSH_MISSED_CLEAR, SCC_OVERRIDE_CTRL, SCC_STATE, flush,
    },
};
use rpmh::crm::{Client, Crm, Flush, Resource, Vote};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::BTreeMap;

/// Simulation-only place of the client window.
pub const CLIENT_WINDOW: usize = 0x1000;
/// Simulation-only place of the clock controller register.
pub const GATE_WINDOW: usize = 0x2_0000;
/// Time until a change is granted or the power is gone.
pub const LATENCY: core::time::Duration = us(150);

/// Split one simulated mapping.
pub fn bind<M: Mmio + Clone>(m: M) -> Voter<Window<M>> {
    let part = |at| Window::new(m.clone(), at);
    Voter::new(
        Windows {
            power: part(0),
            clients: part(CLIENT_WINDOW),
            gate: part(GATE_WINDOW),
        },
        Timeouts::LINUX,
    )
}

/// Device faults.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Changes are never granted.
    Ungranted,
    /// The power domain stays on.
    Powered,
}
/// The device.
pub struct Model {
    presence: Presence,
    words: BTreeMap<usize, u32>,
    grants: Vec<(Instant, u8)>,
    collapse: Option<Instant>,
    fault: Option<Injection>,
    /// Accesses that broke a rule.
    pub violations: Vec<String>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(0x04_0300)
    }
}
const fn client(r: Reg<u32>, i: u8) -> usize {
    CLIENT_WINDOW + r.offset + i as usize * CLIENT_STRIDE
}
impl Model {
    /// A powered block of the given version. The clock controller has
    /// allowed the clock to stop.
    #[must_use]
    pub fn new(version: u32) -> Self {
        Self {
            presence: Presence::new(GATE_WINDOW + 0x10),
            words: BTreeMap::from([(DRV_ID.offset, version), (GATE_WINDOW, 0x10)]),
            grants: Vec::new(),
            collapse: None,
            fault: None,
            violations: Vec::new(),
        }
    }
    /// Set or clear a fault.
    pub fn inject(&mut self, f: Option<Injection>) {
        self.fault = f;
    }
    fn word(&self, o: usize) -> u32 {
        self.words.get(&o).copied().unwrap_or(0)
    }
    /// Setup word of a client.
    #[must_use]
    pub fn setup(&self, i: u8) -> u32 {
        self.word(client(SCC_CTRL, i))
    }
    /// Forced transitions of a client.
    #[must_use]
    pub fn forces(&self, i: u8) -> u32 {
        self.word(client(SCC_OVERRIDE_CTRL, i))
    }
    /// The clock may stop.
    #[must_use]
    pub fn gated(&self) -> bool {
        self.word(GATE_WINDOW + MISC_CMD.offset) & 0x10 != 0
    }
    /// Count a change that came too late.
    pub fn miss(&mut self, i: u8) {
        *self.words.entry(client(SCC_FLUSH_MISSED, i)).or_default() += 1;
    }
    /// The display engine writes a flush word.
    pub fn flush(&mut self, now: Instant, f: &Flush) {
        let i = f.client;
        let ready = self.word(client(SCC_CLK_GATE_SEL, i)) == 1
            && self.word(CLIENT_WINDOW + CLK_GATE_ALLOW.offset + 4 * usize::from(i)) == 1;
        let connected = self.setup(i) >> 4 & 15 != 15;
        if !ready || !connected && f.word & flush::FORCE != flush::FORCE {
            self.violations.push(format!("flush of client {i}"));
        }
        if f.word & 6 != 0 {
            self.words.insert(client(SCC_STATE, i), 1 << 4);
            if self.fault != Some(Injection::Ungranted) {
                self.grants.push((now + LATENCY, i));
            }
        }
    }
    /// Clocks and power domains are released.
    pub fn release(&mut self, now: Instant) {
        if self.fault != Some(Injection::Powered) {
            self.collapse = Some(now + LATENCY);
        }
    }
    fn run(&mut self, now: Instant) {
        let (done, rest): (Vec<_>, Vec<_>) = self.grants.drain(..).partition(|g| g.0 <= now);
        self.grants = rest;
        for (_, i) in done {
            self.words.insert(client(SCC_STATE, i), 2 << 4 | 1);
        }
        if self.collapse.is_some_and(|t| t <= now) {
            self.collapse = None;
            let version = self.word(DRV_ID.offset);
            self.words = BTreeMap::from([
                (DRV_ID.offset, version),
                (PWR_CTRL_STATUS.offset, 1 << 12),
                (GATE_WINDOW, 0x10),
            ]);
        }
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, cx: &mut Ctx, o: usize) -> u32 {
        self.run(cx.now());
        self.word(o)
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        self.run(cx.now());
        for i in 0..CLIENTS {
            if o == client(SCC_FLUSH_MISSED_CLEAR, i) {
                self.words.insert(client(SCC_FLUSH_MISSED, i), 0);
            }
        }
        if (client(SCC_CTRL, 0)..client(SCC_CTRL, 1)).contains(&o) {
            self.violations.push("firmware's client".into());
        }
        self.words.insert(o, v);
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        self.presence
            .guard(o, w)
            .unwrap_or_else(|| self.read_dwords(cx, o, w))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if self.presence.accepts(o, w) {
            self.write_dwords(cx, o, w, v);
        }
    }
    fn irq_asserted(&self) -> bool {
        false
    }
}

/// Votes of a client for its idle and its busy state.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Held {
    /// Average and peak clock in MHz.
    pub clock: [(u32, u32); 2],
    /// Bandwidth.
    pub path: [Bandwidth; 2],
}
/// Resource manager. Votes of a hardware client count once applied.
#[derive(Default)]
pub struct Votes {
    kept: BTreeMap<u8, Held>,
    live: BTreeMap<u8, Held>,
    /// Software votes in MHz: now, asleep and at wakeup.
    pub software: [u32; 3],
    /// Votes and applications so far.
    pub calls: usize,
    /// Fail the call with this number, once.
    pub fail: Option<(usize, Kind)>,
}
impl Votes {
    /// Votes in force.
    #[must_use]
    pub fn held(&self, client: u8) -> Held {
        self.live.get(&client).copied().unwrap_or_default()
    }
    fn call(&mut self) -> Result<(), Kind> {
        let n = self.calls;
        self.calls += 1;
        match self.fail {
            Some((i, k)) if i == n => {
                self.fail = None;
                Err(k)
            }
            _ => Ok(()),
        }
    }
    fn record(&mut self, v: Vote) -> Result<(), Kind> {
        self.call()?;
        if v.resource != Resource::Bandwidth || v.index != 0 || v.data >> 29 != 3 {
            return Err(Kind::Invalid);
        }
        let (x, y) = (v.data >> 14 & 0x3fff, v.data & 0x3fff);
        let state = usize::from(v.state);
        match v.client {
            Client::Software(1) if state < 3 && x == 0 => self.software[state] = y,
            Client::Hardware(c) if state < 2 => {
                self.kept.entry(c).or_default().clock[state] = (x, y);
            }
            _ => return Err(Kind::Invalid),
        }
        Ok(())
    }
}
impl Crm for Votes {
    type Error = Kind;
    fn vote<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &H,
        v: Vote,
    ) -> impl Future<Output = Result<(), Kind>> {
        ready(self.record(v))
    }
    fn apply<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &H,
        client: u8,
    ) -> impl Future<Output = Result<(), Kind>> {
        let r = self.call();
        if r.is_ok() {
            self.live
                .insert(client, self.kept.get(&client).copied().unwrap_or_default());
        }
        ready(r)
    }
    fn level(&self, _: u8) -> Result<u8, Kind> {
        Err(Kind::Unsupported)
    }
}
/// Memory path of one client.
#[derive(Clone, Copy, Debug)]
pub struct Bus(pub u8);
impl Path<Votes, [Bandwidth; 2]> for Bus {
    type Error = Kind;
    fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        votes: &mut Votes,
        _: &H,
        bw: [Bandwidth; 2],
    ) -> impl Future<Output = Result<(), Kind>> {
        let r = votes.call();
        if r.is_ok() {
            votes.kept.entry(self.0).or_default().path = bw;
        }
        ready(r)
    }
}
