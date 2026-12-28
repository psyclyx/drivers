//! The USB identity that the crash dump mode of the boot code goes on
//! with, so that a host finds the same device.
//! linux: dwc3-msm-core.c, dwc3_msm_update_imem_pid.
use crate::{
    Invalid, Result,
    error::{fits, write},
    regs::{PRODUCT, PRODUCT_MAGIC, PRODUCT_VALID, SERIAL, SERIAL_MAGIC, SERIAL_VALID},
};
use hw::{Barrier, Fence, Mmio};

/// Longest serial number. The last byte of the field stays zero.
pub const SERIAL_MAX: usize = 127;

/// Product ID and serial number.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Identity {
    product: u16,
    serial: [u8; SERIAL_MAX + 1],
}
impl Identity {
    /// Check a serial number: printable ASCII, up to [`SERIAL_MAX`].
    pub fn new(product: u16, serial: &[u8]) -> Result<Self> {
        if serial.is_empty()
            || serial.len() > SERIAL_MAX
            || !serial.iter().all(u8::is_ascii_graphic)
        {
            return Err(Invalid::Serial.into());
        }
        let mut field = [0; SERIAL_MAX + 1];
        field[..serial.len()].copy_from_slice(serial);
        Ok(Self {
            product,
            serial: field,
        })
    }
    /// A word of the serial number field.
    pub fn word(&self, i: usize) -> u32 {
        let at = |n: usize| self.serial.get(4 * i + n).copied().unwrap_or(0);
        u32::from_le_bytes([at(0), at(1), at(2), at(3)])
    }
    /// Store the record. Linux does so when the diagnostic function of the
    /// USB vendor 0x05c6 is connected, and only then.
    pub fn store(&self, m: &impl Mmio, h: &(impl Barrier + ?Sized), bytes: usize) -> Result<()> {
        clear(m, h, bytes)?;
        write(m, PRODUCT, u32::from(self.product))?;
        for i in 0..32 {
            write(m, SERIAL.at(i, 4), self.word(i))?;
        }
        h.fence(Fence::Full);
        write(m, PRODUCT_VALID, PRODUCT_MAGIC)?;
        write(m, SERIAL_VALID, SERIAL_MAGIC)
    }
}
/// Invalidate the record.
pub fn clear(m: &impl Mmio, h: &(impl Barrier + ?Sized), bytes: usize) -> Result<()> {
    fits(bytes, SERIAL_VALID.offset + 4)?;
    write(m, PRODUCT_VALID, 0)?;
    write(m, SERIAL_VALID, 0)?;
    h.fence(Fence::Full);
    Ok(())
}
