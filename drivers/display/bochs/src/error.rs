//! Everything that can go wrong, as data.
//!
//! The DISPI interface has no handshake to wait on (every register write
//! takes effect at once), so the vocabulary has no `Wait` block (its label
//! is `hw::error::Never`) and there is no `Timeouts` struct. `ID` reading
//! all ones is [`Error::Gone`].

use fb::Fourcc;

use crate::mode::ModeStatus;

hw::errors! {
    /// Rejected arguments.
    pub enum Invalid {
        /// A mode operation before [`identify`](crate::Controller::identify).
        NotIdentified => "device not identified",
        /// A scanout operation before [`set_mode`](crate::Controller::set_mode).
        NoMode => "no mode set",
        /// The mode does not pass `bochs_mode_config_mode_valid`.
        Mode { width: u32, height: u32, status: ModeStatus } => "mode {width}x{height}: {status:?}",
        /// `bochs_hw_setbase` arguments the 16-bit registers cannot express.
        Pan { stride: u32, addr: u64 } => "scanout at {addr:#x} with stride {stride} not expressible",
        /// The scanout would run past the end of VRAM (last byte needed,
        /// VRAM size).
        OutOfVram { end: u64, fb_size: u64 } => "scanout ends at {end:#x}, VRAM is {fb_size:#x}",
    }
    /// What this driver does not implement or the device does not offer.
    pub enum Unsupported {
        /// `ID & 0xfff0 != VBE_DISPI_ID0` ("ID mismatch", `-ENODEV`).
        IdMismatch(u16) => "DISPI ID {:#06x} is not 0xb0cX",
        /// BAR0 is not a memory BAR or is empty (`bochs_hw_init`'s `-ENODEV`).
        NoFramebuffer => "BAR0 is not a framebuffer",
        /// A scanout format other than `XRGB8888`/`BGRX8888`
        /// (`bochs_primary_plane_formats[]`).
        Format(Fourcc) => "scanout format {}",
        /// `BGRX8888` needs the QEMU byte-order register, which this device
        /// (revision < 2, or the I/O-port interface) lacks.
        ByteOrder => "no QEMU byte-order register",
    }
}
