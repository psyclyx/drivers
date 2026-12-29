//! # halos-qcom-tlmm
//!
//! Qualcomm Top Level Mode Multiplexer of Holi (SM4350) and Canoe (SM8850).
//!
//! ## Layers
//!
//! [`regs`] describes the register arrays. [`pins`] selects legal mux
//! values, wake gates and MPM or PDC sources. [`wire`] packs fields. [`ctrl`]
//! owns shared words and returns read/ack-only interrupt handles.
//!
//! ## Who owns what
//!
//! Map the complete TLMM window, 0x00400000 on Holi and 0x0f000000 on
//! Canoe. Serialize all pad changes
//! through one [`Controller`]. Only touch pins assigned to the caller.
//! Power domains, PDC/MPM parent routing and GIC setup are external.
//!
//! ## Concurrency contract
//!
//! A hard IRQ may call [`IrqHandle::take_irq`] on an enabled pin. It
//! never modifies the mux or IRQ configuration. Mask and synchronize
//! parent interrupts before reassigning a line.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | msm_pinctrl_probe |
//! | configure | `configure`, `apply`, `matches` | msm_pinmux_set_mux, msm_config_group_set |
//! | run | `interrupt`, `get`, `set` | msm_gpio_irq_set_type and gpio_chip |
//! | stop | `mask`, `restore` | mask IRQ and restore pad |
//!
//! ## Wiring it into a kernel
//!
//! Keep a [`Snapshot`] per owned pin, program direction or the firmware
//! function name, then enable interrupts.
//! No global reset is required.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-tlmm";
mod canoe;
pub mod ctrl;
pub mod error;
pub mod pins;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Controller, IrqHandle, Mode, Pad, PadSnapshot, Settings, Snapshot};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use pins::{Pin, Soc};
