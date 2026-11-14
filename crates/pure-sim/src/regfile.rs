//! The access-width shim a dword-register model writes once.
//!
//! The devices here define their registers as 32-bit dwords; the driver may
//! still issue 8-, 16- and 64-bit accesses (a `CAPLENGTH` byte read, an
//! `ASQ` 64-bit write). [`DwordRegs`] turns those into dword reads and
//! writes so a model only has to say what each dword does: a 64-bit access
//! is the two dwords in order, a narrow read picks its bytes out of the
//! dword, a narrow write merges into it. Models whose spec forbids narrow
//! accesses (AHCI) keep their own check and do not use this.

use crate::{Bus, Width};

/// A register file addressed in 32-bit dwords.
pub trait DwordRegs {
    /// Read the dword at `offset` (a multiple of 4).
    fn read_dword(&mut self, bus: &mut Bus, offset: usize) -> u32;
    /// Write the dword at `offset` (a multiple of 4).
    fn write_dword(&mut self, bus: &mut Bus, offset: usize, value: u32);

    /// A read of `width` at `offset`, as [`crate::Device::mmio_read`] wants
    /// it: the value in the low bits.
    fn read_dwords(&mut self, bus: &mut Bus, offset: usize, width: Width) -> u64 {
        let base = offset & !3;
        let lo = u64::from(self.read_dword(bus, base));
        let hi = if width == Width::W64 {
            u64::from(self.read_dword(bus, base + 4))
        } else {
            0
        };
        ((lo | (hi << 32)) >> ((offset & 3) * 8)) & width.mask()
    }

    /// A write of `width` at `offset`, as [`crate::Device::mmio_write`]
    /// receives it. A 64-bit write is two dword writes, low half first,
    /// like [`pure_hw::Mmio::write64`]'s default.
    fn write_dwords(&mut self, bus: &mut Bus, offset: usize, width: Width, value: u64) {
        match width {
            Width::W64 => {
                self.write_dword(bus, offset, value as u32);
                self.write_dword(bus, offset + 4, (value >> 32) as u32);
            }
            Width::W32 => self.write_dword(bus, offset, value as u32),
            Width::W16 | Width::W8 => {
                let base = offset & !3;
                let shift = (offset & 3) * 8;
                let mask = width.mask() as u32;
                let cur = self.read_dword(bus, base);
                let v = (cur & !(mask << shift)) | (((value as u32) & mask) << shift);
                self.write_dword(bus, base, v);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pure_hw::BusAddr;

    struct Words([u32; 4]);
    impl DwordRegs for Words {
        fn read_dword(&mut self, _: &mut Bus, offset: usize) -> u32 {
            self.0[offset / 4]
        }
        fn write_dword(&mut self, _: &mut Bus, offset: usize, value: u32) {
            self.0[offset / 4] = value;
        }
    }

    #[test]
    fn widths_compose_and_merge() {
        let mut bus = Bus::new(BusAddr(0));
        let mut w = Words([0x1122_3344, 0x5566_7788, 0, 0]);
        assert_eq!(
            w.read_dwords(&mut bus, 0, Width::W64),
            0x5566_7788_1122_3344
        );
        assert_eq!(w.read_dwords(&mut bus, 4, Width::W32), 0x5566_7788);
        assert_eq!(w.read_dwords(&mut bus, 2, Width::W16), 0x1122);
        assert_eq!(w.read_dwords(&mut bus, 7, Width::W8), 0x55);
        w.write_dwords(&mut bus, 8, Width::W64, 0x0102_0304_0506_0708);
        assert_eq!(w.0[2..], [0x0506_0708, 0x0102_0304]);
        w.write_dwords(&mut bus, 1, Width::W8, 0xaa);
        assert_eq!(w.0[0], 0x1122_aa44);
        w.write_dwords(&mut bus, 2, Width::W16, 0xbeef);
        assert_eq!(w.0[0], 0xbeef_aa44);
        w.write_dwords(&mut bus, 4, Width::W32, 1);
        assert_eq!(w.0[1], 1);
    }
}
