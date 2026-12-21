//! CSIS core DMA completion on the Google LWIS ISP front end.
//!
//! Capture and replay paths share an interrupt
//! summary. A separate EBUF interrupt reports buffer exhaustion. Bind
//! the logical channels consumed by one client, and use dedicated LWIS
//! ownership for their interrupt tree. [Raw10] configures the native
//! Bayer writer for [Capture] and [Stream]. The caller supplies programs and pointer
//! bindings for other formats, capture classes and replay.

mod ctrl;
mod irq;
mod layout;
mod memory;
mod program;
#[cfg(kani)]
mod proofs;
mod raw10;
pub mod regs;
pub mod status;
mod stream;

pub use super::{Completion, Frame, Pointer, State};
pub use ctrl::Capture;
pub use irq::{Irq, IrqHandle};
pub use layout::{Layout, Port};
pub use memory::{Channel, Surface};
pub use raw10::{Packing, Raw10};
pub use status::Status;
pub use stream::Stream;
