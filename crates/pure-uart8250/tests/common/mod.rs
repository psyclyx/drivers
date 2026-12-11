//! Shared scaffolding for the scenario tests: a simulated UART, helpers
//! to detect, start and program it, and the trace scans.
#![allow(dead_code, unreachable_pub)]

use core::time::Duration;

use pure_sim::{BusAddr, Sim, SimMmio};
use pure_uart8250::ctrl::{Config, Controller, Timeouts};
use pure_uart8250::wire::{LineSettings, Mctrl};
use pure_uart8250::{PortType, RxStatus};
use pure_uart8250_model::{ModelConfig, Uart8250Model};

pub type S = Sim<Uart8250Model>;
pub type Ctrl = Controller<SimMmio<Uart8250Model>>;

pub const BAUD: u32 = 115_200;

pub fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}
pub fn us(n: u64) -> Duration {
    Duration::from_micros(n)
}

/// Linux's bounds with the long ones shortened so fault tests run fast
/// in virtual time.
pub fn fast() -> Timeouts {
    Timeouts {
        cts: ms(20),
        fifo_drain: ms(2),
        ..Timeouts::LINUX
    }
}

/// A simulation with a model built from `cfg` and a controller attached
/// with the PC COM-port defaults.
pub fn world(cfg: ModelConfig) -> (S, Ctrl) {
    world_with(cfg, &Config::pc_com())
}

pub fn world_with(cfg: ModelConfig, config: &Config) -> (S, Ctrl) {
    let sim = Sim::new(Uart8250Model::new(cfg), BusAddr(0x1000_0000));
    let ctrl = Controller::new(sim.mmio(), *config).expect("controller attaches");
    (sim, ctrl)
}

/// `autoconfig` + `startup` + 115200 8N1: the port is live. Returns the
/// detected type.
pub fn bring_up(sim: &S, ctrl: &mut Ctrl) -> PortType {
    let t = sim.run(ctrl.autoconfig(sim)).expect("autoconfig");
    sim.run(ctrl.startup(sim)).expect("startup");
    ctrl.configure(LineSettings::EIGHT_N1, BAUD, false)
        .expect("configure");
    t
}

/// Put the port in loopback with DTR/RTS up.
pub fn loopback(ctrl: &mut Ctrl, on: bool) {
    ctrl.set_mctrl(Mctrl {
        dtr: true,
        rts: true,
        loopback: on,
        ..Mctrl::NONE
    });
}

/// Advance virtual time in frame-sized steps until `n` bytes were read or
/// `bound` elapsed; returns what arrived.
pub fn drain_rx(sim: &S, ctrl: &mut Ctrl, n: usize, bound: Duration) -> Vec<(u8, RxStatus)> {
    let deadline = sim.now() + bound;
    let mut got = Vec::new();
    while got.len() < n && sim.now() < deadline {
        while let Some(b) = ctrl.read_byte() {
            got.push(b);
            if got.len() == n {
                return got;
            }
        }
        sim.advance(us(100));
    }
    while let Some(b) = ctrl.read_byte() {
        got.push(b);
    }
    got
}

#[allow(unused_imports)]
pub use pure_sim::trace::{count_writes, find_write, writes};
