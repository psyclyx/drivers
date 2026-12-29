//! The i8042 keyboard controller, an AT keyboard and a PS/2 mouse through
//! `halos-i8042` against QEMU's `i8042` at ports `0x60`/`0x64`, polled (IRQ 1
//! and 12 are masked).
//!
//! The crate's "wiring it into a kernel" sequence: `i8042_probe()` (check,
//! self test where configured, `i8042_controller_init`, AUX loopback and
//! MUX detection, ports enabled), `atkbd_connect()` (GETID, scancode set,
//! LEDs and repeat rate, enable), `psmouse_connect()` (reset, GETID, the
//! IntelliMouse/Explorer knock sequences, rate/resolution/scale, enable),
//! then the reverse: both devices quiesced and the controller returned to
//! the CTR the firmware left (`i8042_controller_reset`).

use halos::pure::drivers::hw::{PortWindow, hal::block_on};
use halos::pure::drivers::i8042;
use halos::pure::drivers::i8042::regs::Ctr;
use halos::pure::drivers::i8042::{Config, Controller, Keyboard, Mouse, MouseProtocol, Port};

use crate::ctx::Ctx;
use crate::runner::{Failure, Result};
use crate::{ensure, println};

/// The data port; the command/status port is `+4`.
const I8042_PORT: u16 = 0x60;

fn err(what: &str, e: impl core::fmt::Display) -> Failure {
    Failure::new(false, format_args!("{what}: {e}"))
}

/// Probe the controller, bring up keyboard and mouse, tear both down.
pub fn keyboard_and_mouse(ctx: &mut Ctx) -> Result {
    let hal = &ctx.hal;
    let mut ctrl = Controller::new(
        PortWindow::new(ctx.ports_for("i8042"), I8042_PORT),
        Config::LINUX,
    );
    let p = block_on(ctrl.probe(hal), || {}).map_err(|e| err("probe", e))?;
    println!(
        "  probe: selftest {:?}, CTR {:?} (firmware {:?}), kbd {}, aux {:?}, direct {}",
        p.selftest,
        p.ctr,
        ctrl.initial_ctr(),
        p.kbd,
        p.aux,
        ctrl.is_direct()
    );
    ensure!(p.kbd, "keyboard port not enabled");
    ensure!(
        p.aux == Some(None),
        "QEMU has a legacy AUX port and no MUX: {:?}",
        p.aux
    );
    ensure!(
        p.ctr.is_set(Ctr::XLATE),
        "QEMU's firmware leaves translation on"
    );

    let t = *ctrl.config();
    let mut kbd = Keyboard::new(!ctrl.is_direct());
    {
        let mut port = ctrl.kbd_port();
        let id = block_on(kbd.probe(hal, &mut port, &t, false), || {})
            .map_err(|e| err("kbd probe", e))?;
        let set = block_on(kbd.select_set(hal, &mut port, &t, 2, false), || {});
        block_on(kbd.reset_state(hal, &mut port, &t), || {})
            .map_err(|e| err("kbd reset_state", e))?;
        block_on(kbd.activate(hal, &mut port, &t), || {}).map_err(|e| err("kbd activate", e))?;
        println!("  keyboard id {id:#06x}, scancode set {set}, active");
        ensure!(matches!(id, 0xab41 | 0xab83), "AT keyboard id {id:#06x}");
        ensure!(set == 2, "scancode set {set}");
    }

    let mut mouse = Mouse::new();
    {
        let mut port = ctrl.aux_port(None);
        block_on(mouse.reset(hal, &mut port, &t), || {}).map_err(|e| err("mouse reset", e))?;
        let id =
            block_on(mouse.probe(hal, &mut port, &t), || {}).map_err(|e| err("mouse probe", e))?;
        let proto = block_on(
            mouse.extensions(hal, &mut port, &t, MouseProtocol::Explorer),
            || {},
        );
        block_on(mouse.initialize(hal, &mut port, &t), || {});
        block_on(mouse.activate(hal, &mut port, &t), || {})
            .map_err(|e| err("mouse activate", e))?;
        println!(
            "  mouse id {id:#04x}, protocol {proto:?} ({} B packets), rate {} res {}, {:?}",
            proto.packet_size(),
            mouse.rate,
            mouse.resolution,
            mouse.state()
        );
        ensure!(
            id == 0,
            "PS/2 mouse id {id:#04x} before the knock sequences"
        );
        ensure!(
            matches!(proto, MouseProtocol::IntelliMouse | MouseProtocol::Explorer),
            "QEMU's mouse speaks IMPS/2 and IMEX, got {proto:?}"
        );
    }

    // Nothing is typed or moved: the output buffer stays empty. Read it the
    // way an IRQ 1/12 handler would: the handle reads and acknowledges,
    // the controller's owner classifies.
    let irq = ctrl.irq_handle();
    let mut stray = 0;
    while let Some(b) = ctrl.on_irq(irq.take_irq()) {
        stray += 1;
        let r = match b.port {
            Port::Kbd => kbd.receive_byte(b.rx()).is_some(),
            Port::Aux | Port::Mux(_) => !matches!(
                mouse.receive_byte(b.rx()),
                i8042::MouseRx::Dropped | i8042::MouseRx::Pending
            ),
        };
        println!("  stray byte {:#04x} on {:?} (event {r})", b.data, b.port);
    }
    ensure!(stray == 0, "{stray} unsolicited bytes");

    {
        let mut port = ctrl.aux_port(None);
        block_on(mouse.deactivate(hal, &mut port, &t), || {})
            .map_err(|e| err("mouse deactivate", e))?;
    }
    {
        let mut port = ctrl.kbd_port();
        block_on(kbd.deactivate(hal, &mut port, &t), || {});
    }
    block_on(ctrl.controller_reset(hal, false), || {});
    println!(
        "  devices deactivated; controller reset (firmware CTR {:?} restored, i8042_ctr {:?})",
        ctrl.initial_ctr(),
        ctrl.ctr()
    );
    Ok(())
}
