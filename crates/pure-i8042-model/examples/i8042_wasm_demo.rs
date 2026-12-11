//! The whole stack with no operating system underneath: `pure-i8042`
//! driving the i8042 model through `pure-sim`, built for `wasm32-wasip1`
//! and run under wasmtime (or natively; it is ordinary Rust).
//!
//!     cargo build -p pure-i8042-model --example i8042_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/i8042_wasm_demo.wasm

use pure_i8042::atkbd::{KbdEvent, Keyboard, Leds};
use pure_i8042::ctrl::{Config, Controller, Port};
use pure_i8042::psmouse::{Mouse, MouseRx};
use pure_i8042::wire::{MouseEvent, MouseProtocol};
use pure_i8042_model::{I8042Model, ModelConfig};
use pure_sim::{BusAddr, Instant, Sim};

fn main() {
    let sim = Sim::new(
        I8042Model::new(ModelConfig::default()),
        BusAddr(0x1000_0000),
    );
    sim.set_tracing(false);
    let mut ctrl = Controller::new(sim.mmio(), Config::LINUX);
    let p = sim.run(ctrl.probe(&sim)).expect("probe");
    println!(
        "probe after {:?} virtual: ctr {:#04x} kbd {} aux {:?} direct {}",
        sim.now().since(Instant::ZERO),
        p.ctr.0,
        p.kbd,
        p.aux,
        ctrl.is_direct()
    );
    let t = ctrl.config().timeouts;

    let mut kbd = Keyboard::new(!ctrl.is_direct());
    {
        let mut port = ctrl.kbd_port();
        let id = sim
            .run(kbd.probe(&sim, &mut port, &t, false))
            .expect("keyboard");
        let set = sim.run(kbd.select_set(&sim, &mut port, &t, 2, false));
        sim.run(kbd.reset_state(&sim, &mut port, &t))
            .expect("reset state");
        sim.run(kbd.set_leds(
            &sim,
            &mut port,
            &t,
            Leds {
                scroll: false,
                num: true,
                caps: false,
            },
        ))
        .expect("leds");
        sim.run(kbd.activate(&sim, &mut port, &t))
            .expect("activate");
        println!(
            "keyboard: id {id:#06x}, scancode set {set}, translated {}",
            kbd.dec.translated
        );
    }

    let mut mouse = Mouse::new();
    {
        let mut port = ctrl.aux_port(None);
        sim.run(mouse.reset(&sim, &mut port, &t))
            .expect("mouse reset");
        let id = sim
            .run(mouse.probe(&sim, &mut port, &t))
            .expect("mouse probe");
        let proto = sim.run(mouse.extensions(&sim, &mut port, &t, MouseProtocol::Explorer));
        sim.run(mouse.initialize(&sim, &mut port, &t));
        sim.run(mouse.activate(&sim, &mut port, &t))
            .expect("mouse activate");
        println!(
            "mouse: id {id}, protocol {proto:?}, rate {} Hz, {} cpi",
            mouse.rate, mouse.resolution
        );
    }

    // Type "hi" and move the mouse; drain the controller the way an
    // interrupt handler would.
    sim.with_device(|m, _| {
        m.tap(0x33, false); // 'H'
        m.tap(0x43, false); // 'I'
        m.mouse_move(MouseEvent {
            dx: 10,
            dy: -4,
            dz: 1,
            dh: 0,
            buttons: MouseEvent::LEFT,
        });
    });
    sim.tick();
    while let Some(b) = ctrl.poll() {
        match b.port {
            Port::Kbd => {
                if let Some(KbdEvent::Key {
                    keycode, release, ..
                }) = kbd.receive_byte(b.rx())
                {
                    println!("  key {keycode} {}", if release { "up" } else { "down" });
                }
            }
            Port::Aux | Port::Mux(_) => {
                if let MouseRx::Packet(e) = mouse.receive_byte(b.rx()) {
                    println!(
                        "  mouse dx {} dy {} wheel {} buttons {:#x}",
                        e.dx, e.dy, e.dz, e.buttons
                    );
                }
            }
        }
        sim.tick();
    }
    sim.run(ctrl.controller_reset(&sim, false));
    // Let the final WCTR byte leave the input buffer.
    sim.advance(core::time::Duration::from_micros(100));
    println!(
        "controller reset; ctr restored to {:#04x}",
        sim.with_device(|m, _| m.ctr().0)
    );
}
