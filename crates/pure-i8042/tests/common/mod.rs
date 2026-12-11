//! Shared scaffolding for the scenario tests: a simulated controller with
//! a keyboard and a mouse, helpers to bring it up, and the trace scans.
#![allow(dead_code, unreachable_pub)]

use core::time::Duration;

use pure_i8042::atkbd::Keyboard;
use pure_i8042::ctrl::{Config, Controller, Probe, Timeouts};
use pure_i8042::psmouse::Mouse;
use pure_i8042::wire::MouseProtocol;
use pure_i8042_model::{I8042Model, ModelConfig};
use pure_sim::{BusAddr, Sim, SimMmio};

pub type S = Sim<I8042Model>;
pub type Ctrl = Controller<SimMmio<I8042Model>>;

pub fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}
pub fn us(n: u64) -> Duration {
    Duration::from_micros(n)
}

/// Linux's bounds with the long ones shortened so fault tests run fast in
/// virtual time (the simulator jumps time; this is about iteration counts).
pub fn fast() -> Timeouts {
    Timeouts {
        ctl: ms(10),
        aux_irq_test: ms(5),
        ps2_sendbyte: ms(20),
        ps2_sendbyte_reset: ms(50),
        ps2_command: ms(50),
        ps2_reset: ms(200),
        ps2_reset_tail: ms(10),
        ..Timeouts::LINUX
    }
}

/// `Config::LINUX` with the fast bounds.
pub fn fast_cfg() -> Config {
    Config {
        timeouts: fast(),
        ..Config::LINUX
    }
}

/// A simulation with a model built from `cfg` and a controller attached
/// with Linux's defaults.
pub fn world(cfg: ModelConfig) -> (S, Ctrl) {
    world_with(cfg, &Config::LINUX)
}

pub fn world_with(cfg: ModelConfig, config: &Config) -> (S, Ctrl) {
    let sim = Sim::new(I8042Model::new(cfg), BusAddr(0x1000_0000));
    let ctrl = Controller::new(sim.mmio(), *config);
    (sim, ctrl)
}

/// `i8042_init` + `i8042_probe`: check, init, AUX, keyboard port enabled.
pub fn bring_up(sim: &S, ctrl: &mut Ctrl) -> Probe {
    sim.run(ctrl.probe(sim)).expect("probe")
}

/// `atkbd_connect`'s core: probe, select set 2, reset state, activate.
pub fn keyboard_up(sim: &S, ctrl: &mut Ctrl) -> Keyboard {
    let t = ctrl.config().timeouts;
    let mut kbd = Keyboard::new(!ctrl.is_direct());
    let mut port = ctrl.kbd_port();
    sim.run(kbd.probe(sim, &mut port, &t, false))
        .expect("keyboard probe");
    sim.run(kbd.select_set(sim, &mut port, &t, 2, false));
    sim.run(kbd.reset_state(sim, &mut port, &t))
        .expect("reset state");
    sim.run(kbd.activate(sim, &mut port, &t)).expect("activate");
    kbd
}

/// `psmouse_connect`'s core: reset, probe, extensions up to `max`,
/// initialize, activate.
pub fn mouse_up(sim: &S, ctrl: &mut Ctrl, max: MouseProtocol) -> Mouse {
    let t = ctrl.config().timeouts;
    let mut mouse = Mouse::new();
    let mut port = ctrl.aux_port(None);
    sim.run(mouse.reset(sim, &mut port, &t))
        .expect("mouse reset");
    sim.run(mouse.probe(sim, &mut port, &t))
        .expect("mouse probe");
    sim.run(mouse.extensions(sim, &mut port, &t, max));
    sim.run(mouse.initialize(sim, &mut port, &t));
    sim.run(mouse.activate(sim, &mut port, &t))
        .expect("mouse activate");
    mouse
}

#[allow(unused_imports)]
pub use pure_sim::trace::{count_writes, find_write, writes};

/// The CTR as the model holds it once its input buffer has drained: Linux
/// does not wait for `IBF` after the last parameter of a command, so the
/// final `WCTR` byte may still be in flight when the driver returns.
pub fn device_ctr(sim: &S) -> pure_i8042::regs::Ctr {
    sim.advance(us(100));
    sim.with_device(|m, _| m.ctr())
}
