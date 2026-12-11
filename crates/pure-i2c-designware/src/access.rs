//! The two non-native register access modes `i2c_dw_init_regmap`
//! detects from `IC_COMP_TYPE`: byte-swapped 32-bit registers
//! (`dw_reg_read_swab`/`dw_reg_write_swab`) and 16-bit registers read as
//! two halves (`dw_reg_read_word`/`dw_reg_write_word`).
//!
//! Linux picks the accessor at run time; here it is a type, so the
//! common native case pays nothing. [`Controller::new`](crate::Controller::new)
//! reports [`Unsupported::ByteSwapped`](crate::Unsupported::ByteSwapped) or
//! [`Unsupported::WordAccess`](crate::Unsupported::WordAccess) and the
//! caller attaches again through the wrapper.

use pure_hw::Mmio;

/// `DW_IC_REG_STEP_BYTES`: the upper half of a 16-bit-wide register.
pub const REG_STEP_BYTES: usize = 2;
/// `DW_IC_REG_WORD_SHIFT`.
pub const REG_WORD_SHIFT: u32 = 16;

/// Registers whose 32-bit values are byte-swapped on the bus.
#[derive(Debug, Clone, Copy)]
pub struct Swab<M>(pub M);

impl<M: Mmio> Mmio for Swab<M> {
    #[inline(always)]
    fn read32(&self, offset: usize) -> u32 {
        self.0.read32(offset).swap_bytes()
    }
    #[inline(always)]
    fn write32(&self, offset: usize, value: u32) {
        self.0.write32(offset, value.swap_bytes());
    }
    #[inline]
    fn read16(&self, offset: usize) -> u16 {
        (self.read32(offset & !3) >> ((offset & 2) * 8)) as u16
    }
    #[inline]
    fn write16(&self, offset: usize, value: u16) {
        let s = (offset & 2) * 8;
        let w = self.read32(offset & !3) & !(0xffff << s) | (u32::from(value) << s);
        self.write32(offset & !3, w);
    }
    #[inline]
    fn read8(&self, offset: usize) -> u8 {
        (self.read32(offset & !3) >> ((offset & 3) * 8)) as u8
    }
    #[inline]
    fn write8(&self, offset: usize, value: u8) {
        let s = (offset & 3) * 8;
        let w = self.read32(offset & !3) & !(0xff << s) | (u32::from(value) << s);
        self.write32(offset & !3, w);
    }
}

/// Registers that are 16 bits wide: a 32-bit value is the halves at
/// `offset` and `offset + 2`, low first.
#[derive(Debug, Clone, Copy)]
pub struct Word16<M>(pub M);

impl<M: Mmio> Mmio for Word16<M> {
    #[inline(always)]
    fn read32(&self, offset: usize) -> u32 {
        u32::from(self.0.read16(offset))
            | (u32::from(self.0.read16(offset + REG_STEP_BYTES)) << REG_WORD_SHIFT)
    }
    #[inline(always)]
    fn write32(&self, offset: usize, value: u32) {
        self.0.write16(offset, value as u16);
        self.0
            .write16(offset + REG_STEP_BYTES, (value >> REG_WORD_SHIFT) as u16);
    }
    #[inline]
    fn read16(&self, offset: usize) -> u16 {
        self.0.read16(offset)
    }
    #[inline]
    fn write16(&self, offset: usize, value: u16) {
        self.0.write16(offset, value);
    }
    #[inline]
    fn read8(&self, offset: usize) -> u8 {
        self.0.read8(offset)
    }
    #[inline]
    fn write8(&self, offset: usize, value: u8) {
        self.0.write8(offset, value);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pure_hw::ArrayMmio;

    #[test]
    fn swab_and_word() {
        let m = ArrayMmio::<4>::new();
        let s = Swab(&m);
        s.write32(4, 0x1122_3344);
        assert_eq!(m.word(4), 0x4433_2211);
        assert_eq!(s.read32(4), 0x1122_3344);
        assert_eq!(s.read8(4), 0x44);
        assert_eq!(s.read16(6), 0x1122);
        s.write8(5, 0xaa);
        assert_eq!(s.read32(4), 0x1122_aa44);
        s.write16(4, 0xbeef);
        assert_eq!(s.read32(4), 0x1122_beef);
        let w = Word16(&m);
        w.write32(8, 0xdead_beef);
        assert_eq!(m.word(8), 0xdead_beef);
        assert_eq!(w.read32(8), 0xdead_beef);
        m.set_word(12, 0x0000_0140);
        assert_eq!(w.read32(12), 0x0140);
        assert_eq!((w.read16(8), w.read8(8)), (0xbeef, 0xef));
        w.write16(8, 1);
        w.write8(9, 2);
        assert_eq!(m.word(8), 0xdead_0201);
    }
}
