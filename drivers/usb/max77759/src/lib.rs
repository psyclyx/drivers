//! # halos-max77759
//!
//! MAX77759 and MAX77779 USB Type-C port controller over I²C.
//!
//! ## Layers
//!
//! [`wire`] handles CC state, BC1.2 and TCPCI fields. [`ctrl`] manages
//! the port, orientation, supplies and interrupts. [`pd`] transfers
//! [`usb_pd`] frames through the two hidden buffers. [`policy::Link`]
//! adapts those operations to [`charger::pd::Phy`]. [`aux`] switches
//! the sidebands and their external supply after DP negotiation.
//!
//! ## Who owns what
//!
//! One owner per port controls CC, automatic GoodCRC roles and the
//! single transmitter. See [`boost`] when sourcing through the external
//! booster output. The caller provides the address, power-path
//! sequencing and policy, discharge and capability limits, external
//! mux control, debounce and supervision of the IRQ worker.
//!
//! ## Concurrency contract
//!
//! Schedule [`Controller::take_irq`] on a serialized I²C worker. Run it
//! again while the level interrupt remains asserted. The controller
//! retains the receive token until it has copied the packet. Use
//! [`Controller::submit`] to interleave RX and TX or [`Controller::send`]
//! for a bounded wait when one packet can be pending.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | max77759_probe |
//! | reset | `start` | google_tcpci_shim_init |
//! | configure | `role`, `orient`, `configure` | google_tcpci_shim_set_cc, set_polarity, set_roles |
//! | start | `start` | max77759_init_regs |
//! | run | `submit`, `take_irq`, `status` | google_tcpci_shim_pd_transmit, _max77759_irq_locked |
//! | stop | `stop` | mask alerts and open CC |
//! | recover | `start` | reset masks, release abandoned RX data |
//!
//! ## Wiring it into a kernel
//!
//! Supply the port's I²C target and its interrupt. Use `role` for
//! unattached detection and `orient` on attachment before enabling
//! VCONN. Select BC detection or the USB data path through `data_path`.
//! On hard reset renegotiate the power path and program a new disconnect
//! threshold. On interrupted configuration or transmit timeout, recover
//! the bus and restart the port before issuing a new command.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic name.
pub const DEVICE: &str = "max77759";
pub mod aux;
pub mod boost;
pub mod charging;
pub mod connector;
pub mod ctrl;
pub mod error;
pub mod maxq;
pub mod pd;
pub mod policy;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use connector::{Condition, Measurement, Watch};
pub use ctrl::{Config, Controller, Detected, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use pd::{Irq, Packet, Tx};
pub use usb_pd::typec::{Orientation, Rp};
pub use wire::{Alarm, Bc, Cc, DataPath, Mode, Pull, Sbu, Status, Vbus};
