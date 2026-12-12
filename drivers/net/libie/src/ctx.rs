//! Packed queue contexts: the little-endian bit strings the device reads a
//! queue's configuration from (Linux i40e `i40e_lan_hmc.c`
//! `i40e_write_byte/word/dword/qword()` over `struct i40e_context_ele`
//! tables; ice `ice_common.c` `pack_fields()` with `QUIRK_LITTLE_ENDIAN |
//! QUIRK_LSW32_IS_FIRST` over `ICE_CTX_STORE` tables).
//!
//! Field `f` of width `w` at least-significant bit `lsb` occupies bits
//! `lsb..lsb + w`, bit `n` being bit `n % 8` of byte `n / 8`. Linux writes
//! each field with a store of the C type that holds it, masked and shifted
//! (i40e) or through the generic packer (ice); [`set_bits`] writes the
//! same bits byte by byte, so the result does not depend on the field's C
//! type or the machine's endianness. The tables (which fields, where) are
//! each driver's, row for row from Linux; [`table_is_disjoint`] is what
//! their tests and proofs check of them.

/// One row of a context table (`struct i40e_context_ele`,
/// `ICE_CTX_STORE(struct, field, width, lsb)`, without the C offsets).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Field {
    /// Linux's field name.
    pub name: &'static str,
    /// Width in bits (1..=64).
    pub width: u32,
    /// Least significant bit in the context.
    pub lsb: u32,
}

impl Field {
    /// A row.
    #[must_use]
    pub const fn new(name: &'static str, width: u32, lsb: u32) -> Self {
        Self { name, width, lsb }
    }

    /// Store `value` (cut to the width) in `buf`.
    #[inline]
    pub fn set(&self, buf: &mut [u8], value: u64) {
        set_bits(buf, self.lsb, self.width, value);
    }

    /// Read the field from `buf`.
    #[inline]
    #[must_use]
    pub fn get(&self, buf: &[u8]) -> u64 {
        get_bits(buf, self.lsb, self.width)
    }
}

/// The mask of a `width`-bit field (the largest value it holds).
#[inline]
#[must_use]
pub const fn field_mask(width: u32) -> u64 {
    if width >= 64 {
        u64::MAX
    } else {
        (1u64 << width) - 1
    }
}

/// Write the low `width` bits of `value` at bit `lsb` of the
/// little-endian bit string `buf`, leaving every other bit as it was.
/// Widths above 64 are 64; bits past the end of `buf` are dropped.
#[inline]
pub fn set_bits(buf: &mut [u8], lsb: u32, width: u32, value: u64) {
    let width = if width > 64 { 64 } else { width };
    let v = value & field_mask(width);
    let mut done = 0u32;
    while done < width {
        let bit = lsb + done;
        let byte = (bit / 8) as usize;
        let shift = bit % 8;
        let room = 8 - shift;
        let take = if width - done < room {
            width - done
        } else {
            room
        };
        let mask = (((1u16 << take) - 1) << shift) as u8;
        let chunk = ((((v >> done) & 0xFF) as u16) << shift) as u8 & mask;
        if let Some(b) = buf.get_mut(byte) {
            *b = (*b & !mask) | chunk;
        }
        done += take;
    }
}

/// Read `width` bits at bit `lsb` (the inverse of [`set_bits`]; bits past
/// the end of `buf` read zero).
#[inline]
#[must_use]
pub fn get_bits(buf: &[u8], lsb: u32, width: u32) -> u64 {
    let width = if width > 64 { 64 } else { width };
    let mut v = 0u64;
    let mut done = 0u32;
    while done < width {
        let bit = lsb + done;
        let byte = (bit / 8) as usize;
        let shift = bit % 8;
        let room = 8 - shift;
        let take = if width - done < room {
            width - done
        } else {
            room
        };
        let b = u64::from(buf.get(byte).copied().unwrap_or(0) >> shift) & field_mask(take);
        v |= b << done;
        done += take;
    }
    v
}

/// Do the fields of `table` have widths 1..=64, stay inside `len` bytes
/// and never overlap? (Each driver's tests and proofs check Linux's tables
/// are.)
#[must_use]
pub const fn table_is_disjoint(table: &[Field], len: usize) -> bool {
    let mut i = 0;
    while i < table.len() {
        let a = table[i];
        if a.width == 0 || a.width > 64 || a.lsb as usize + a.width as usize > len * 8 {
            return false;
        }
        let mut j = i + 1;
        while j < table.len() {
            let b = table[j];
            let (a0, a1) = (a.lsb, a.lsb + a.width);
            let (b0, b1) = (b.lsb, b.lsb + b.width);
            if a0 < b1 && b0 < a1 {
                return false;
            }
            j += 1;
        }
        i += 1;
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    /// Linux's i40e write for one field: a load/mask/store of the C type
    /// that holds `lsb / 8 .. + size`, little-endian (the reference model).
    fn linux_write(buf: &mut [u8], lsb: u32, width: u32, size_of: usize, src: u64) {
        let shift = lsb % 8;
        let mask = field_mask(width);
        let dest = (lsb / 8) as usize;
        let mut cur = [0u8; 16];
        let n = size_of.min(buf.len() - dest);
        cur[..n].copy_from_slice(&buf[dest..dest + n]);
        let wide = u128::from_le_bytes(cur);
        let m = u128::from(mask) << shift;
        let v = (u128::from(src & mask)) << shift;
        let out = ((wide & !m) | v).to_le_bytes();
        // Linux's store is of `size_of` bytes; a field whose shifted
        // bits spill past it loses them, which no table row does.
        buf[dest..dest + n].copy_from_slice(&out[..n]);
    }

    /// A bit-by-bit model: each bit set by `set_bits` is at `lsb + i`.
    fn bits(buf: &[u8]) -> Vec<bool> {
        (0..buf.len() * 8)
            .map(|n| buf[n / 8] >> (n % 8) & 1 == 1)
            .collect()
    }

    #[test]
    fn overlapping_tables_are_caught() {
        let ok = [Field::new("a", 4, 0), Field::new("b", 4, 4)];
        assert!(table_is_disjoint(&ok, 1));
        let overlap = [Field::new("a", 5, 0), Field::new("b", 4, 4)];
        assert!(!table_is_disjoint(&overlap, 1));
        assert!(!table_is_disjoint(&ok[..1], 0));
        assert!(!table_is_disjoint(&[Field::new("z", 0, 0)], 1));
    }

    proptest! {
        #[test]
        fn set_bits_matches_linuxs_typed_stores(
            mut buf in prop::collection::vec(any::<u8>(), 40),
            lsb in 0u32..200, width in 1u32..=64, v in any::<u64>()
        ) {
            let size_of = match width + lsb % 8 {
                0..=8 => 1,
                9..=16 => 2,
                17..=32 => 4,
                33..=64 => 8,
                _ => 16,
            };
            prop_assume!((lsb / 8) as usize + size_of <= buf.len());
            let mut want = buf.clone();
            linux_write(&mut want, lsb, width, size_of, v);
            set_bits(&mut buf, lsb, width, v);
            prop_assert_eq!(&buf, &want);
            prop_assert_eq!(get_bits(&buf, lsb, width), v & field_mask(width));
        }

        #[test]
        fn set_then_get(init in proptest::collection::vec(any::<u8>(), 32), lsb in 0u32..192, width in 1u32..=64, v: u64) {
            prop_assume!(lsb + width <= 256);
            let mut b = init.clone();
            Field::new("f", width, lsb).set(&mut b, v);
            prop_assert_eq!(Field::new("f", width, lsb).get(&b), v & field_mask(width));
            let (before, after) = (bits(&init), bits(&b));
            for n in 0..256u32 {
                if n < lsb || n >= lsb + width {
                    prop_assert_eq!(before[n as usize], after[n as usize]);
                } else {
                    prop_assert_eq!(after[n as usize], (v >> (n - lsb)) & 1 == 1);
                }
            }
        }

        #[test]
        fn bits_past_the_end_are_dropped(lsb in 0u32..80, width in 1u32..=64, v: u64) {
            let mut b = [0u8; 4];
            set_bits(&mut b, lsb, width, v);
            let fit = 32u32.saturating_sub(lsb).min(width);
            prop_assert_eq!(get_bits(&b, lsb, width), v & field_mask(fit));
        }
    }
}
