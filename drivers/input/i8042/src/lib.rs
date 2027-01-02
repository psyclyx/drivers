//! # halos-i8042
//!
//! A pure, verified, `no_std` driver for the i8042 keyboard/mouse
//! controller and the PS/2 devices behind it: the hardware knowledge of
//! Linux `drivers/input/serio/i8042.c` (the controller), `libps2.c` (the
//! PS/2 command protocol), `drivers/input/keyboard/atkbd.c` (AT keyboards,
//! scancode sets 2 and 3) and `drivers/input/mouse/psmouse-base.c` (PS/2,
//! IntelliMouse and Explorer mice), without the kernel: no serio bus, no
//! input devices, no IRQ registration, no work queues, no sysfs, no DMI
//! reading. Every command sequence, timeout, workaround and quirk flag is
//! Linux's and is cited where it is used.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | the data and command/status registers, `I8042_STR_*` and `I8042_CTR_*` as `bitfield!` types, the constants |
//! | [`wire`] | the command word with every `I8042_CMD_*` / `ATKBD_CMD_*` / `PSMOUSE_CMD_*`, the scancode tables, the mouse packet decoders; pure, usable alone |
//! | [`ctrl`] | `Config`/`Timeouts`/`Retries`, `Detected`, the `IrqHandle` (`take_irq`) and the `Controller`: the sync byte path (`on_irq`, `poll`), the async control path (`flush`, `command`, self test, init, AUX and MUX detection, port enables, reset, `probe`), the keyboard and AUX interfaces as PS/2 ports |
//! | [`ps2`] | the PS/2 exchange state machine (`Ps2Dev`, `Ps2State`), `command`/`sendbyte`/`drain`, the `Ps2Port` and `Ps2Protocol` traits |
//! | [`atkbd`] | the keyboard: probe, scancode set selection, LEDs, repeat rate, activation, the set-2/set-3 decoder with translation and the `xl_bit` disambiguation |
//! | [`psmouse`] | the mouse: reset, probe, IntelliMouse/Explorer detection, rate/resolution/scale, activation, the packet decoder with sync-loss accounting |
//! | [`synaptics`] | Synaptics touchpads: the queries, and whether the pad can be reached over an SMBus instead |
//! | [`trackpoint`] | pointing sticks: how one is recognised |
//! | [`quirks`] | `SERIO_QUIRK_*` as `hw::flags!`, the reset mode, the DMI table's shape |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! The caller implements two traits from `halos-hw`: [`Mmio`](hw::Mmio)
//! over the two registers (a `hw::PortWindow` at `0x60` on a PC, a
//! memory window elsewhere; the offsets are `Config::data_off` /
//! `cmd_off`) and [`Sleep`](hw::Sleep) + [`Diag`](hw::Diag) for the control
//! path's waits and logs; the IRQ path takes neither. There is no DMA. Every mutable piece of driver state is a
//! value the caller owns:
//!
//! * one [`Controller<M>`](ctrl::Controller): the register handle, the
//!   shadow of the command byte, the translation and MUX findings. One
//!   task drives it; the keyboard and AUX [`Ps2Port`] views
//!   borrow it mutably, so a command to one device excludes the other
//!   (the controller has one data register, so does Linux's `i8042_lock`).
//! * one [`Keyboard`] and one [`Mouse`]
//!   (or one per MUX port): each owns its PS/2 exchange state and its
//!   decoder. Plain data; they only touch the controller through the port
//!   handed to each call.
//! * routing: the caller reads bytes with [`Controller::poll`](ctrl::Controller::poll)
//!   and hands each to the device of its [`Port`]
//!   ([`Keyboard::receive_byte`](atkbd::Keyboard::receive_byte),
//!   [`Mouse::receive_byte`](psmouse::Mouse::receive_byte)), which is what
//!   `i8042_interrupt` → `serio_interrupt` → `ps2_interrupt` does.
//!
//! ## Concurrency contract
//!
//! There is no lock, atomic or interior mutability in this crate. Every
//! mutation takes `&mut self`. A command in flight on one port and the
//! interrupt-side `poll` cannot run concurrently: the port view holds the
//! `&mut Controller`, and the command pumps bytes itself. A kernel that
//! takes bytes from an interrupt handler while a command runs queues them
//! and feeds the device's `receive_byte` afterwards, or (as Linux does
//! with `serio_pause_rx`) keeps the handler off while the command runs.
//!
//! The i8042 has no DMA, so the driver issues no fences; port I/O is
//! ordered by the architecture.
//!
//! ## Waiting
//!
//! Data-path methods ([`Controller::poll`](ctrl::Controller::poll),
//! [`Controller::read_status`](ctrl::Controller::read_status),
//! [`Keyboard::receive_byte`](atkbd::Keyboard::receive_byte),
//! [`Mouse::receive_byte`](psmouse::Mouse::receive_byte)) never wait.
//! Control-path methods are `async fn` and yield only through
//! [`Sleep::sleep`](hw::Sleep::sleep); every wait is bounded by a
//! [`ctrl::Timeouts`] value whose `LINUX` constant holds Linux's numbers
//! (`I8042_CTL_TIMEOUT` × 50 µs, the 250 ms AUX IRQ test, `ps2_command`'s
//! 200/500/1000/4000 ms) and every retry count by a [`ctrl::Retries`]
//! value (the self-test retries, the CTR re-reads, the flush bound, the
//! PS/2 resend attempts).
//!
//! ## Lifecycle
//!
//! The stages every driver in this workspace shares, in the i8042's words:
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`](ctrl::Controller::new) (touches nothing), [`controller_check`](ctrl::Controller::controller_check) | `i8042_init` → `i8042_controller_check` |
//! | handoff | none: the BIOS leaves the controller running; [`controller_init`](ctrl::Controller::controller_init) records its CTR (`i8042_initial_ctr`) to restore it at [`controller_reset`](ctrl::Controller::controller_reset) | `i8042_controller_init`, `i8042_controller_reset` |
//! | reset | [`controller_selftest`](ctrl::Controller::controller_selftest) (`0xaa` → `0x55`), [`Keyboard::probe`](atkbd::Keyboard::probe) with `reset`, [`Mouse::reset`](psmouse::Mouse::reset) | `i8042_controller_selftest`, `ATKBD_CMD_RESET_BAT`, `psmouse_reset` |
//! | configure | [`controller_init`](ctrl::Controller::controller_init), [`check_aux`](ctrl::Controller::check_aux), [`check_mux`](ctrl::Controller::check_mux), [`Keyboard::probe`](atkbd::Keyboard::probe) / [`select_set`](atkbd::Keyboard::select_set) / [`reset_state`](atkbd::Keyboard::reset_state), [`Mouse::probe`](psmouse::Mouse::probe) / [`extensions`](psmouse::Mouse::extensions) / [`initialize`](psmouse::Mouse::initialize) | `i8042_controller_init`, `i8042_check_aux`, `i8042_check_mux`, `atkbd_connect`, `psmouse_connect` |
//! | start | [`enable_kbd_port`](ctrl::Controller::enable_kbd_port) / [`enable_aux_port`](ctrl::Controller::enable_aux_port) / [`enable_mux_ports`](ctrl::Controller::enable_mux_ports), [`Keyboard::activate`](atkbd::Keyboard::activate), [`Mouse::activate`](psmouse::Mouse::activate) | `i8042_enable_*_port`, `atkbd_activate`, `psmouse_activate` |
//! | stop | [`Keyboard::deactivate`](atkbd::Keyboard::deactivate), [`Mouse::deactivate`](psmouse::Mouse::deactivate), [`disable_kbd_port`](ctrl::Controller::disable_kbd_port) / [`disable_aux_port`](ctrl::Controller::disable_aux_port), [`controller_reset`](ctrl::Controller::controller_reset) | `atkbd_deactivate`, `psmouse_deactivate`, `i8042_port_close`, `i8042_controller_reset` |
//! | recover | [`KbdEvent::Bat`] and [`MouseRx::Reconnect`] / [`BadData`](psmouse::MouseRx::BadData) tell the caller to re-probe the device (`serio_reconnect`) | `atkbd_reconnect`, `psmouse_reconnect`, `psmouse_resync` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe:
//!   cfg  = Config::LINUX.with_quirks(dmi_quirks(vendor, product) | module params)
//!   ctrl = Controller::new(PortWindow::new(ports, 0x60), cfg)
//!   p    = ctrl.probe(hal).await?                 // check, init, AUX/MUX detection, ports enabled
//!   cfg  = *ctrl.config()                          // timeouts + retries for the PS/2 layer
//!   kbd  = Keyboard::new(!ctrl.is_direct())
//!   { let mut port = ctrl.kbd_port();
//!     kbd.probe(hal, &mut port, &cfg, false).await?          // 0xab83 (0xab41 translated on QEMU)
//!     kbd.select_set(hal, &mut port, &cfg, 2, false).await;  // 2
//!     kbd.reset_state(hal, &mut port, &cfg).await?;          // LEDs off, fastest repeat
//!     kbd.activate(hal, &mut port, &cfg).await? }
//!   if let Some(mux) = p.aux { mouse = Mouse::new();
//!     let mut port = ctrl.aux_port(None);
//!     mouse.reset(hal, &mut port, &cfg).await?;              // 0xaa 0x00
//!     mouse.probe(hal, &mut port, &cfg).await?;              // id 0
//!     mouse.extensions(hal, &mut port, &cfg, MouseProtocol::Explorer).await;  // IntelliMouse on QEMU
//!     mouse.initialize(hal, &mut port, &cfg).await; mouse.activate(hal, &mut port, &cfg).await? }
//!
//! interrupt handler (IRQ1 / IRQ12), or a poll loop (`ctrl.poll()` does both halves):
//!   irq = ctrl.irq_handle()                       // in IRQ context: irq.take_irq() -> Irq (Copy)
//!   while let Some(b) = ctrl.on_irq(irq.take_irq()) { match b.port {
//!     Port::Kbd => if let Some(ev) = kbd.receive_byte(b.rx()) { .. },
//!     Port::Aux | Port::Mux(_) => match mouse.receive_byte(b.rx()) { MouseRx::Packet(e) => .., MouseRx::Reconnect => re-probe, .. } } }
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "i8042";

#[cfg(test)]
extern crate std;

pub mod atkbd;
pub mod ctrl;
pub mod error;
pub mod ps2;
pub mod psmouse;
pub mod quirks;
pub mod regs;
pub mod synaptics;
pub mod trackpoint;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use atkbd::{KbdDecoder, KbdEvent, Keyboard, Leds};
pub use ctrl::{
    AuxCheck, Byte, Config, Controller, Detected, Irq, IrqHandle, Port, Probe, Retries, Selftest,
    Timeouts,
};
pub use error::{Error, Fault, Invalid, Result, Step, Unsupported, Vocab, Wait};
pub use ps2::{Ps2Dev, Ps2Port, Ps2Protocol, Ps2State, RxByte, RxFlags};
pub use psmouse::{Mouse, MouseDecoder, MouseRx, MouseState};
pub use quirks::{Quirks, ResetMode};
pub use regs::{Ctr, Status};
pub use wire::{Cmd, MouseEvent, MouseProtocol};
