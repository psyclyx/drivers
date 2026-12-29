//! Board and chip model for `halos-qcom-wcn-power`.
//!
//! Keeps the votes, lines and AOP requests, and checks the electrical
//! rules a real chip would punish: enables need their supplies, and BT_EN
//! must stay low for the discharge time while WLAN_EN is low too.
//! Failures, stalls and removal are injected by operation number.
#![forbid(unsafe_code)]

use hw::{Diag, Instant, Kind, Sleep, time::ms};
use qcom_wcn_power::{Board, Line, Rail, Side};
use regulator::demand::Demand;
use std::collections::BTreeMap;

/// One accepted platform request.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Op {
    /// Supply request by radio and index.
    Rail(Side, usize, Demand),
    /// Output level.
    Drive(Line, bool),
    /// Reference clock.
    Clock(bool),
    /// AOP text.
    Message(String),
    /// Interconnect path and vote.
    Bandwidth(usize, (u32, u32)),
}

/// What happens to one numbered operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Injection {
    /// Refuse it without an effect.
    Refuse(Kind),
    /// Take effect, then never complete.
    Stall,
}

/// Fixed properties of the board.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig<'a> {
    /// Supplies WLAN_EN depends on.
    pub wlan: &'a [Rail],
    /// Supplies BT_EN depends on.
    pub bluetooth: &'a [Rail],
    /// Discharge time of the shared always-on output.
    pub discharge: core::time::Duration,
}
impl<'a> ModelConfig<'a> {
    /// The 100 ms discharge btpower.c waits for.
    #[must_use]
    pub const fn new(wlan: &'a [Rail], bluetooth: &'a [Rail]) -> Self {
        Self {
            wlan,
            bluetooth,
            discharge: ms(100),
        }
    }
}

/// The platform with the chip attached.
pub struct Model<'a> {
    cfg: ModelConfig<'a>,
    rails: [Vec<Demand>; 2],
    lines: [bool; 5],
    /// Both enables low since.
    dark: Option<Instant>,
    injected: BTreeMap<usize, Injection>,
    gone: Option<usize>,
    count: usize,
    /// Accepted requests in order, with their time.
    pub log: Vec<(Instant, Op)>,
    /// Broken electrical rules. Always empty for a correct driver.
    pub violations: Vec<&'static str>,
    /// Reference clock gate.
    pub clock: bool,
    /// Last vote on each interconnect path.
    pub bandwidth: BTreeMap<usize, (u32, u32)>,
}
impl<'a> Model<'a> {
    /// Everything off, both sign-of-life lines idle.
    #[must_use]
    pub fn new(cfg: ModelConfig<'a>) -> Self {
        let mut lines = [false; 5];
        lines[Line::DeviceSol as usize] = true;
        Self {
            cfg,
            rails: [
                vec![Demand::OFF; cfg.wlan.len()],
                vec![Demand::OFF; cfg.bluetooth.len()],
            ],
            lines,
            dark: Some(Instant::ZERO),
            injected: BTreeMap::new(),
            gone: None,
            count: 0,
            log: Vec::new(),
            violations: Vec::new(),
            clock: false,
            bandwidth: BTreeMap::new(),
        }
    }
    /// Act on the operation with this number, counted from zero.
    pub fn inject(&mut self, operation: usize, what: Injection) {
        self.injected.insert(operation, what);
    }
    /// Lose the platform now.
    pub fn vanish(&mut self) {
        self.vanish_at(self.count);
    }
    /// Lose the platform at this operation.
    pub fn vanish_at(&mut self, operation: usize) {
        self.gone = Some(operation);
    }
    /// Bring the platform back with its state intact.
    pub fn restore(&mut self) {
        self.gone = None;
        self.injected.clear();
    }
    /// Operations attempted so far.
    #[must_use]
    pub const fn operations(&self) -> usize {
        self.count
    }
    /// Level of a line.
    #[must_use]
    pub const fn line(&self, line: Line) -> bool {
        self.lines[line as usize]
    }
    /// Set a line driven by the chip or by an outside party.
    pub fn set(&mut self, line: Line, high: bool) {
        self.lines[line as usize] = high;
    }
    /// Current request of one supply consumer.
    #[must_use]
    pub fn demand_of(&self, side: Side, rail: usize) -> Demand {
        self.rails[side as usize][rail]
    }
    /// No supply, enable or clock vote remains.
    #[must_use]
    pub fn dark(&self) -> bool {
        self.rails.iter().flatten().all(|d| *d == Demand::OFF)
            && !self.line(Line::WlanEnable)
            && !self.line(Line::BluetoothEnable)
            && !self.clock
    }
    /// Requests without their times.
    #[must_use]
    pub fn ops(&self) -> Vec<Op> {
        self.log.iter().map(|(_, op)| op.clone()).collect()
    }
    fn powered(&self, side: Side) -> bool {
        self.rails[side as usize].iter().all(|d| d.enabled)
    }
    fn check(&mut self, ok: bool, rule: &'static str) {
        if !ok {
            self.violations.push(rule);
        }
    }
    fn apply(&mut self, now: Instant, op: &Op) {
        match *op {
            Op::Rail(side, i, demand) => {
                self.rails[side as usize][i] = demand;
                let enable = match side {
                    Side::Wlan => Line::WlanEnable,
                    Side::Bluetooth => Line::BluetoothEnable,
                };
                self.check(
                    demand.enabled || !self.line(enable),
                    "supply removed under an enabled radio",
                );
            }
            Op::Drive(line, high) => self.drive_line(now, line, high),
            Op::Clock(on) => self.clock = on,
            Op::Message(ref text) => self.check(text.len() < 64, "AOP request too long"),
            Op::Bandwidth(path, vote) => {
                self.bandwidth.insert(path, vote);
            }
        }
    }
    fn drive_line(&mut self, now: Instant, line: Line, high: bool) {
        let rising = high && !self.line(line);
        match line {
            Line::WlanEnable if rising => {
                self.check(self.powered(Side::Wlan), "WLAN_EN without supplies");
            }
            Line::BluetoothEnable if rising => {
                self.check(self.powered(Side::Bluetooth), "BT_EN without supplies");
                if let Some(since) = self.dark {
                    self.check(
                        now.since(since) >= self.cfg.discharge,
                        "BT_EN before the always-on output discharged",
                    );
                }
            }
            Line::SwControl | Line::DeviceSol => self.check(false, "input driven"),
            _ => {}
        }
        self.lines[line as usize] = high;
        let off = !self.line(Line::WlanEnable) && !self.line(Line::BluetoothEnable);
        self.dark = if off { self.dark.or(Some(now)) } else { None };
    }
    // Count, then refuse, apply or stall.
    async fn step(&mut self, now: Instant, op: Option<Op>) -> Result<(), Kind> {
        let n = self.count;
        self.count += 1;
        if self.gone.is_some_and(|at| n >= at) {
            return Err(Kind::Gone);
        }
        let injected = self.injected.remove(&n);
        if let Some(Injection::Refuse(kind)) = injected {
            return Err(kind);
        }
        if let Some(op) = op {
            self.apply(now, &op);
            self.log.push((now, op));
        }
        if injected == Some(Injection::Stall) {
            core::future::pending::<()>().await;
        }
        Ok(())
    }
}
impl Board for Model<'_> {
    type Error = Kind;
    async fn demand<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        side: Side,
        rail: usize,
        request: Demand,
    ) -> Result<(), Kind> {
        self.step(h.now(), Some(Op::Rail(side, rail, request)))
            .await
    }
    async fn drive<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        line: Line,
        high: bool,
    ) -> Result<(), Kind> {
        self.step(h.now(), Some(Op::Drive(line, high))).await
    }
    async fn sample<H: Sleep + Diag + ?Sized>(&mut self, h: &H, line: Line) -> Result<bool, Kind> {
        self.step(h.now(), None).await?;
        Ok(self.line(line))
    }
    async fn clock<H: Sleep + Diag + ?Sized>(&mut self, h: &H, on: bool) -> Result<(), Kind> {
        self.step(h.now(), Some(Op::Clock(on))).await
    }
    async fn message<H: Sleep + Diag + ?Sized>(&mut self, h: &H, text: &str) -> Result<(), Kind> {
        self.step(h.now(), Some(Op::Message(text.to_owned()))).await
    }
    async fn bandwidth<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        path: usize,
        vote: (u32, u32),
    ) -> Result<(), Kind> {
        self.step(h.now(), Some(Op::Bandwidth(path, vote))).await
    }
}
