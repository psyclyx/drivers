//! Address and line encoding.
use crate::regs::I2C_INTR_STATUS_BASE;
/// Byte offset and mask for one summary entry.
pub const fn summary(i: u8) -> (u8, u8) {
    (I2C_INTR_STATUS_BASE + i / 8, 1 << (i % 8))
}
/// Single interrupt mask.
pub const fn mask(bit: u8) -> Option<u8> {
    1u8.checked_shl(bit as u32)
}
/// A QPNP write starts with a big-endian 16-bit register number.
/// An invalid length produces no bytes.
pub fn write_frame<'a>(
    frame: &'a mut [u8; spmi::MAX_BYTES + 2],
    address: u16,
    data: &[u8],
) -> Option<&'a [u8]> {
    if !spmi::fits(address as u8, data.len()) {
        return None;
    }
    let buf = &mut frame[..data.len() + 2];
    buf[..2].copy_from_slice(&address.to_be_bytes());
    buf[2..].copy_from_slice(data);
    Some(buf)
}
