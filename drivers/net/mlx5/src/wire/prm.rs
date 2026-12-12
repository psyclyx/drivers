//! The PRM layout codec: what Linux's `MLX5_SET`/`MLX5_GET` macros do
//! over `mlx5_ifc.h`, as two small types.
//!
//! The Programmer's Reference Manual describes every structure as a
//! big-endian bit array: a field is a bit offset counted from the most
//! significant bit of dword 0 and a width. [`Fld`] is one such field
//! (width 1..=32, inside one dword), [`Fld64`] a dword-aligned 64-bit
//! one; both read and write any [`Prm`] container: a byte slice (a test,
//! a model, a capture) or a command message spread over the command
//! queue entry and its mailbox blocks (`crate::cmdq`). Within its dword a
//! field is an [`hw::Field`], so the bit arithmetic is `hw`'s, proved
//! there.
//!
//! Offsets here are copied from `mlx5_ifc.h` (`reserved_at_<offset>`
//! names make them checkable by eye); only the fields this driver uses
//! are declared, in `crate::wire::ifc`.

use hw::{Bits, Field};

/// A container of big-endian dwords: a PRM structure in memory.
pub trait Prm {
    /// Length in bytes.
    fn prm_len(&self) -> usize;
    /// Dword `i` (bytes `4i..4i+4`) in host order. Out of range reads 0.
    fn dword(&self, i: usize) -> u32;
    /// Store dword `i` in host order. Out of range writes are dropped.
    fn set_dword(&mut self, i: usize, v: u32);
}

impl Prm for [u8] {
    #[inline]
    fn prm_len(&self) -> usize {
        self.len()
    }
    #[inline]
    fn dword(&self, i: usize) -> u32 {
        match self.get(4 * i..4 * i + 4) {
            Some(b) => u32::from_be_bytes([b[0], b[1], b[2], b[3]]),
            None => 0,
        }
    }
    #[inline]
    fn set_dword(&mut self, i: usize, v: u32) {
        if let Some(b) = self.get_mut(4 * i..4 * i + 4) {
            b.copy_from_slice(&v.to_be_bytes());
        }
    }
}

impl<const N: usize> Prm for [u8; N] {
    #[inline]
    fn prm_len(&self) -> usize {
        N
    }
    #[inline]
    fn dword(&self, i: usize) -> u32 {
        self.as_slice().dword(i)
    }
    #[inline]
    fn set_dword(&mut self, i: usize, v: u32) {
        self.as_mut_slice().set_dword(i, v);
    }
}

/// A field of at most 32 bits that does not cross a dword boundary:
/// `(bit offset from the MSB of dword 0, width)`, as `mlx5_ifc.h` lays
/// it out.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Fld {
    /// Bit offset, counted from the most significant bit of dword 0.
    pub off: u32,
    /// Width in bits, 1..=32.
    pub width: u32,
}

impl Fld {
    /// The field at bit `off`, `width` bits wide. Panics (at compile time
    /// in a `const`) if it is empty, wider than 32 bits or crosses a dword.
    #[must_use]
    pub const fn new(off: u32, width: u32) -> Self {
        assert!(width >= 1 && width <= 32, "a PRM field is 1..=32 bits");
        assert!(off % 32 + width <= 32, "a PRM field stays inside its dword");
        Self { off, width }
    }

    /// The same field in a structure embedded at byte `base` (a context
    /// inside a command, `MLX5_ADDR_OF`).
    #[must_use]
    pub const fn at(self, base: usize) -> Self {
        Self::new(self.off + (base as u32) * 8, self.width)
    }

    /// Index of the dword holding the field.
    #[inline(always)]
    #[must_use]
    pub const fn dword_index(self) -> usize {
        (self.off / 32) as usize
    }

    /// The field inside its (host-order) dword: bit 0 is the LSB.
    #[inline(always)]
    #[must_use]
    pub const fn field(self) -> Field<u32> {
        Field::new(32 - self.off % 32 - self.width, self.width)
    }

    /// `MLX5_GET`.
    #[inline]
    pub fn get<P: Prm + ?Sized>(self, p: &P) -> u32 {
        p.dword(self.dword_index()).get(self.field())
    }

    /// `MLX5_SET`: replace the field with the low `width` bits of `v`,
    /// leaving the rest of the dword alone.
    #[inline]
    pub fn set<P: Prm + ?Sized>(self, p: &mut P, v: u32) {
        let i = self.dword_index();
        let d = p.dword(i).with(self.field(), v);
        p.set_dword(i, d);
    }
}

/// A dword-aligned 64-bit field (`MLX5_SET64`/`MLX5_GET64`): an address.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Fld64 {
    /// Bit offset of the high dword; a multiple of 32.
    pub off: u32,
}

impl Fld64 {
    /// The 64-bit field at bit `off`.
    #[must_use]
    pub const fn new(off: u32) -> Self {
        assert!(
            off.is_multiple_of(32),
            "a 64-bit PRM field is dword aligned"
        );
        Self { off }
    }
    /// The same field in a structure embedded at byte `base`.
    #[must_use]
    pub const fn at(self, base: usize) -> Self {
        Self::new(self.off + (base as u32) * 8)
    }
    /// `MLX5_GET64`.
    #[inline]
    pub fn get<P: Prm + ?Sized>(self, p: &P) -> u64 {
        let i = (self.off / 32) as usize;
        (u64::from(p.dword(i)) << 32) | u64::from(p.dword(i + 1))
    }
    /// `MLX5_SET64`.
    #[inline]
    pub fn set<P: Prm + ?Sized>(self, p: &mut P, v: u64) {
        let i = (self.off / 32) as usize;
        p.set_dword(i, (v >> 32) as u32);
        p.set_dword(i + 1, v as u32);
    }
}

/// A 64-bit big-endian entry of an array at byte `base` (`MLX5_ARRAY_SET64`
/// on `pas`).
#[inline]
pub fn set_u64_at<P: Prm + ?Sized>(p: &mut P, base: usize, index: usize, v: u64) {
    let i = base / 4 + index * 2;
    p.set_dword(i, (v >> 32) as u32);
    p.set_dword(i + 1, v as u32);
}

/// The 64-bit big-endian entry `index` of an array at byte `base`.
#[inline]
pub fn get_u64_at<P: Prm + ?Sized>(p: &P, base: usize, index: usize) -> u64 {
    let i = base / 4 + index * 2;
    (u64::from(p.dword(i)) << 32) | u64::from(p.dword(i + 1))
}

/// Exclusive-or of bytes (Linux `xor8_buf()`).
#[must_use]
pub fn xor8(bytes: &[u8]) -> u8 {
    bytes.iter().fold(0, |a, b| a ^ b)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    #[test]
    fn opcode_and_op_mod_of_a_command_header() {
        // mlx5_ifc_enable_hca_in_bits: opcode[0x10] at 0, op_mod[0x10] at 0x30,
        // function_id[0x10] at 0x50.
        let mut b = [0u8; 16];
        Fld::new(0x00, 0x10).set(&mut b, 0x104);
        Fld::new(0x30, 0x10).set(&mut b, 0xbeef);
        Fld::new(0x50, 0x10).set(&mut b, 7);
        assert_eq!(b, [1, 4, 0, 0, 0, 0, 0xbe, 0xef, 0, 0, 0, 7, 0, 0, 0, 0]);
        assert_eq!(Fld::new(0x30, 0x10).get(&b), 0xbeef);
    }

    #[test]
    fn single_bits_count_from_the_msb() {
        let mut b = [0u8; 4];
        Fld::new(0x0, 1).set(&mut b, 1);
        Fld::new(0x1f, 1).set(&mut b, 1);
        assert_eq!(b, [0x80, 0, 0, 0x01]);
    }

    #[test]
    fn sixty_four_bit_fields_are_big_endian() {
        let mut b = [0u8; 16];
        Fld64::new(0x40).set(&mut b, 0x0102_0304_0506_0708);
        assert_eq!(&b[8..], &[1, 2, 3, 4, 5, 6, 7, 8]);
        assert_eq!(Fld64::new(0x40).get(&b), 0x0102_0304_0506_0708);
        set_u64_at(&mut b, 0, 0, 0xaa);
        assert_eq!(get_u64_at(&b, 0, 0), 0xaa);
    }

    #[test]
    fn at_shifts_by_whole_bytes() {
        assert_eq!(Fld::new(0x63, 5).at(0x10), Fld::new(0x63 + 0x80, 5));
    }

    #[test]
    fn out_of_range_is_harmless() {
        let mut b = [0u8; 4];
        Fld::new(0x40, 8).set(&mut b, 0xff);
        assert_eq!(b, [0; 4]);
        assert_eq!(Fld::new(0x40, 8).get(&b), 0);
    }

    /// A model of MLX5_SET over a bit vector, MSB first.
    fn model_set(bits: &mut [bool], off: usize, width: usize, v: u32) {
        for k in 0..width {
            bits[off + k] = (v >> (width - 1 - k)) & 1 == 1;
        }
    }

    proptest! {
        #[test]
        fn set_matches_a_bit_vector_model(
            raw in proptest::collection::vec(any::<u8>(), 16),
            dw in 0u32..4, pos in 0u32..32, width in 1u32..=32, v: u32,
        ) {
            prop_assume!(pos + width <= 32);
            let off = dw * 32 + pos;
            let mut b = raw.clone();
            let f = Fld::new(off, width);
            f.set(b.as_mut_slice(), v);
            let mut bits: Vec<bool> = raw.iter().flat_map(|x| (0..8).rev().map(move |k| (x >> k) & 1 == 1)).collect();
            model_set(&mut bits, off as usize, width as usize, v);
            let want: Vec<u8> = bits.chunks(8).map(|c| c.iter().fold(0u8, |a, &x| (a << 1) | u8::from(x))).collect();
            prop_assert_eq!(&b, &want);
            let mask = if width == 32 { u32::MAX } else { (1 << width) - 1 };
            prop_assert_eq!(f.get(b.as_slice()), v & mask);
        }
    }
}
