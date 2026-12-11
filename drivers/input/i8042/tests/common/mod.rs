//! Shared scaffolding for the scenario tests: a simulated controller with
//! a keyboard and a mouse, helpers to bring it up, and the trace scans.
#![allow(dead_code, unreachable_pub)]

#[allow(unused_imports)]
pub use hw::time::{ms, us};
use hw::{Bound, Diag, Sleep};
use i8042::atkbd::Keyboard;
use i8042::ctrl::{Config, Controller, Probe, Timeouts};
use i8042::psmouse::Mouse;
use i8042::wire::MouseProtocol;
use i8042_model::{I8042Model, ModelConfig};
use sim::{DMA_BASE, Sim, SimMmio};

pub type S = Sim<I8042Model>;
pub type Ctrl = Controller<SimMmio<I8042Model>>;

/// Linux's bounds with the long ones shortened so fault tests run fast in
/// virtual time (the simulator jumps time; this is about iteration counts).
pub fn fast() -> Timeouts {
    let t = Timeouts::LINUX;
    Timeouts {
        ctl: t.ctl.with_limit(ms(10)),
        aux_irq_test: t.aux_irq_test.with_limit(ms(5)),
        ps2_sendbyte: t.ps2_sendbyte.with_limit(ms(20)),
        ps2_sendbyte_reset: t.ps2_sendbyte_reset.with_limit(ms(50)),
        ps2_command: t.ps2_command.with_limit(ms(50)),
        ps2_reset: Bound::new(ms(200), us(50)),
        ps2_reset_tail: ms(10),
        ..t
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
    world_with(cfg, Config::LINUX)
}

#[allow(clippy::large_types_passed_by_value)] // D7.6: `world_with` takes both by value
pub fn world_with(cfg: ModelConfig, config: Config) -> (S, Ctrl) {
    let sim = Sim::new(I8042Model::new(cfg), DMA_BASE);
    let ctrl = Controller::new(sim.mmio(), config);
    (sim, ctrl)
}

/// `i8042_init` + `i8042_probe`: check, init, AUX, keyboard port enabled.
pub fn bring_up(sim: &S, ctrl: &mut Ctrl) -> Probe {
    sim.run(ctrl.probe(sim)).expect("probe")
}

/// `atkbd_connect`'s core: probe, select set 2, reset state, activate.
pub fn keyboard_up(sim: &S, ctrl: &mut Ctrl) -> Keyboard {
    let cfg = *ctrl.config();
    let mut kbd = Keyboard::new(!ctrl.is_direct());
    let mut port = ctrl.kbd_port();
    sim.run(kbd.probe(sim, &mut port, &cfg, false))
        .expect("keyboard probe");
    sim.run(kbd.select_set(sim, &mut port, &cfg, 2, false));
    sim.run(kbd.reset_state(sim, &mut port, &cfg))
        .expect("reset state");
    sim.run(kbd.activate(sim, &mut port, &cfg))
        .expect("activate");
    kbd
}

/// `psmouse_connect`'s core: reset, probe, extensions up to `max`,
/// initialize, activate.
pub fn mouse_up(sim: &S, ctrl: &mut Ctrl, max: MouseProtocol) -> Mouse {
    let cfg = *ctrl.config();
    let mut mouse = Mouse::new();
    let mut port = ctrl.aux_port(None);
    sim.run(mouse.reset(sim, &mut port, &cfg))
        .expect("mouse reset");
    sim.run(mouse.probe(sim, &mut port, &cfg))
        .expect("mouse probe");
    sim.run(mouse.extensions(sim, &mut port, &cfg, max));
    sim.run(mouse.initialize(sim, &mut port, &cfg));
    sim.run(mouse.activate(sim, &mut port, &cfg))
        .expect("mouse activate");
    mouse
}

/// The whole keyboard bring-up as one future, for the `Send` check and
/// the future-size figure in the README: any `H: Sleep + Diag`.
pub async fn bring_up_any<M: hw::Mmio, H: Sleep + Diag>(
    hal: &H,
    ctrl: &mut Controller<M>,
) -> i8042::Result<Keyboard> {
    ctrl.probe(hal).await?;
    let cfg = *ctrl.config();
    let mut kbd = Keyboard::new(!ctrl.is_direct());
    let mut port = ctrl.kbd_port();
    kbd.probe(hal, &mut port, &cfg, false).await?;
    kbd.activate(hal, &mut port, &cfg).await?;
    Ok(kbd)
}

#[allow(unused_imports)]
pub use sim::trace::{count_writes, find_write, writes};

/// The CTR as the model holds it once its input buffer has drained: Linux
/// does not wait for `IBF` after the last parameter of a command, so the
/// final `WCTR` byte may still be in flight when the driver returns.
pub fn device_ctr(sim: &S) -> i8042::regs::Ctr {
    sim.advance(us(100));
    sim.with_device(|m, _| m.ctr())
}
