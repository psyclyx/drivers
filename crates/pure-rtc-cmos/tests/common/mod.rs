//! Shared scaffolding for the scenario tests: a simulated MC146818, a
//! controller attached to it, and a decoder that turns the port trace
//! (index writes at byte 0, data accesses at byte 1) back into register
//! accesses.
#![allow(dead_code, unreachable_pub)]

use core::time::Duration;

use pure_rtc_cmos::ctrl::{Config, Controller, Timeouts};
use pure_rtc_cmos_model::{ModelConfig, RtcModel};
use pure_sim::{Access, BusAddr, Sim, SimMmio};

pub type S = Sim<RtcModel>;
pub type Ctrl = Controller<SimMmio<RtcModel>>;

/// The model's default clock: 2024-11-14 12:34:56 UTC.
pub const START: i64 = 1_731_587_696;

pub fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}
pub fn us(n: u64) -> Duration {
    Duration::from_micros(n)
}

/// Linux's bounds with the 1 s ones shortened so fault tests run fast in
/// virtual time.
pub fn fast() -> Timeouts {
    Timeouts {
        uip: ms(50),
        rtc_works: ms(50),
        ..Timeouts::LINUX
    }
}

/// A PC configuration with the fast bounds.
pub fn fast_cfg() -> Config {
    Config {
        timeouts: fast(),
        ..Config::default_pc()
    }
}

/// A simulation of `cfg` and a controller attached with the PC defaults.
pub fn world(cfg: ModelConfig) -> (S, Ctrl) {
    world_with(cfg, &Config::default_pc())
}

pub fn world_with(cfg: ModelConfig, config: &Config) -> (S, Ctrl) {
    let sim = Sim::new(RtcModel::new(cfg), BusAddr(0x1000_0000));
    let ctrl = Controller::new(sim.mmio(), *config).expect("controller attaches");
    (sim, ctrl)
}

/// `mc146818_does_rtc_work` then a first read, as `cmos_do_probe` and
/// the RTC core's registration do. Returns the time read.
pub fn bring_up(sim: &S, ctrl: &Ctrl) -> pure_rtc_cmos::RtcTime {
    sim.run(ctrl.does_rtc_work(sim)).expect("rtc works");
    sim.run(ctrl.read_time(sim)).expect("read_time")
}

/// One CMOS register access, recovered from the port trace.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Op {
    /// `CMOS_READ(index)` returned `value`.
    Rd(u8, u8),
    /// `CMOS_WRITE(value, index)`.
    Wr(u8, u8),
}

impl Op {
    pub fn index(self) -> u8 {
        match self {
            Op::Rd(i, _) | Op::Wr(i, _) => i,
        }
    }
}

/// Decode the trace into register accesses: each access at the data port
/// (byte 1) is attributed to the last index written at byte 0, with the
/// NMI bit stripped. Bank 2 (bytes 2/3) is ignored.
pub fn ops(trace: &[Access]) -> Vec<Op> {
    let mut index = None;
    let mut out = Vec::new();
    for a in trace {
        match *a {
            Access::Write {
                offset: 0, value, ..
            } => index = Some(value as u8 & 0x7f),
            Access::Read {
                offset: 1, value, ..
            } => out.push(Op::Rd(index.expect("data read before index"), value as u8)),
            Access::Write {
                offset: 1, value, ..
            } => out.push(Op::Wr(index.expect("data write before index"), value as u8)),
            _ => {}
        }
    }
    out
}

/// The register writes alone, in order.
pub fn reg_writes(trace: &[Access]) -> Vec<(u8, u8)> {
    ops(trace)
        .into_iter()
        .filter_map(|o| match o {
            Op::Wr(i, v) => Some((i, v)),
            Op::Rd(..) => None,
        })
        .collect()
}

/// The indices of every access, in order.
pub fn indices(trace: &[Access]) -> Vec<u8> {
    ops(trace).into_iter().map(Op::index).collect()
}

#[allow(unused_imports)]
pub use pure_sim::trace::{count_writes, find_write, writes};
