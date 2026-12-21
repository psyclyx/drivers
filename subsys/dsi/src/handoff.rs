//! Reuse the display controller's register calculations when taking
//! over continuous video. linux: dsi_display_cont_splash_config and
//! sde_kms_cont_splash_config.
//!
//! The caller owns the device exclusively and keeps all clocks on.
//! Only use stable readable registers for comparison. Keep triggers,
//! temporary reset values and write-only ports out of the readback.
//! Serialize the complete snapshot with mode changes and interrupts.
use hw::{Mmio, Reg, Window};

/// A register bank that returns all ones on removal.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Read returned the device's removal sentinel.
    Gone,
    /// A stable field differed at this window-relative offset.
    Mismatch(Reg<u32>),
}
/// Window-relative register in a failed takeover. Drivers can convert
/// this to their own fault type and propagate [Error] with `?`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mismatch(pub Reg<u32>);

impl<V: hw::error::Vocabulary<Fault: From<Mismatch>>> From<Error> for hw::Error<V> {
    fn from(e: Error) -> Self {
        match e {
            Error::Gone => Self::Gone,
            Error::Mismatch(r) => Self::Device(Mismatch(r).into()),
        }
    }
}

/// Mode of a display setup sequence. Pass a borrowed MMIO window.
pub enum Setup<M> {
    /// Configure a quiescent device.
    Program(M),
    /// Check the active setup without any writes.
    Verify(M),
}
type Result = core::result::Result<(), Error>;

fn sample(m: &impl Mmio, r: Reg<u32>) -> core::result::Result<u32, Error> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        value => Ok(value),
    }
}

impl<M: Mmio> Setup<M> {
    /// Sub-block in the same bank. The caller supplies a valid base.
    pub fn window(&self, offset: usize) -> Setup<Window<&M>> {
        match self {
            Self::Program(m) => Setup::Program(Window::new(m, offset)),
            Self::Verify(m) => Setup::Verify(Window::new(m, offset)),
        }
    }
    /// Fully stable word. Use [Self::set] for a narrower readback mask.
    pub fn write(&self, r: Reg<u32>, value: u32) -> Result {
        self.set(r, u32::MAX, value)
    }
    /// Write a complete register image or compare only its stable bits.
    /// Exclude reserved and volatile bits from `mask`. Never use this for
    /// a register with a destructive read or a valid all-ones readback.
    pub fn set(&self, r: Reg<u32>, mask: u32, value: u32) -> Result {
        match self {
            Self::Program(m) => m.write(r, value),
            Self::Verify(m) if (sample(m, r)? ^ value) & mask != 0 => {
                return Err(Error::Mismatch(r));
            }
            Self::Verify(_) => (),
        }
        Ok(())
    }
    /// Write or compare only the specified fields. Preserve other fields
    /// on programming. Only for normal read/write configuration registers.
    pub fn update(&self, r: Reg<u32>, mask: u32, bits: u32) -> Result {
        match self {
            Self::Program(m) => {
                m.write(r, (sample(m, r)? & !mask) | (bits & mask));
                Ok(())
            }
            Self::Verify(_) => self.set(r, mask, bits),
        }
    }
    /// Intermediate value or write-only port. No access on takeover.
    pub fn transient(&self, r: Reg<u32>, value: u32) {
        if let Self::Program(m) = self {
            m.write(r, value);
        }
    }
}
