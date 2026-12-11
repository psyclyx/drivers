//! Receive filters: the receive address registers (`RAR`), the multicast
//! table (`MTA`) and the VLAN filter table (`VFTA`) as pure word packing
//! plus the write sequences Linux uses (`e1000e_rar_set_generic()`,
//! `igb_rar_set()`, `igc_rar_set()`, `e1000_hash_mc_addr()`,
//! `*_update_mc_addr_list()`, `*_write_vfta()`).

use hw::Mmio;

use crate::regs::{MTA_REG_COUNT, Rah, STATUS, VFTA_SIZE, mta, rah, ral, vfta};

/// The `RAL`/`RAH` words for `addr` (little-endian), with `AV` set unless
/// the address is zero (`*_rar_set()`: "HW expects these in little endian
/// so we reverse the byte order"; "If MAC address zero, no need to set the
/// AV bit").
#[inline]
#[must_use]
pub const fn rar_words(addr: &[u8; 6]) -> (u32, Rah) {
    let lo =
        addr[0] as u32 | (addr[1] as u32) << 8 | (addr[2] as u32) << 16 | (addr[3] as u32) << 24;
    let hi = addr[4] as u32 | (addr[5] as u32) << 8;
    let av = if lo != 0 || hi != 0 { 1 } else { 0 };
    (lo, Rah(hi).with(Rah::AV, av))
}

/// Program `RAR[index]` as two flushed 32-bit writes, low first ("Some
/// bridges will combine consecutive 32-bit writes into a single burst
/// write, which will malfunction on some parts"). The caller bounds
/// `index` by its MAC's entry count.
#[inline]
pub fn write_rar<M: Mmio>(regs: &M, index: usize, lo: u32, hi: Rah) {
    regs.write(ral(index), lo);
    let _ = regs.read(STATUS);
    regs.write(rah(index), hi);
    let _ = regs.read(STATUS);
}

/// `e1000_hash_mc_addr()`: the multicast table bit for `addr`. Twelve (for
/// 128 table words) bits of the last two address bytes, the window chosen
/// by `mc_filter_type` (`RCTL.MO`). `mta_reg_count` is a power of two from
/// 32 to 128.
#[inline]
#[must_use]
pub const fn mc_hash(addr: &[u8; 6], mc_filter_type: u32, mta_reg_count: u16) -> u32 {
    let hash_mask = (mta_reg_count as u32) * 32 - 1;
    // "For a mc_filter_type of 0, bit_shift is the number of left-shifts
    // where 0xFF would still fall within the hash mask."
    let mut bit_shift = 0u32;
    while bit_shift < 8 && hash_mask >> bit_shift != 0xFF {
        bit_shift += 1;
    }
    bit_shift += match mc_filter_type & 3 {
        1 => 1,
        2 => 2,
        3 => 4,
        _ => 0,
    };
    hash_mask & (((addr[4] as u32) >> (8 - bit_shift)) | ((addr[5] as u32) << bit_shift))
}

/// The table word and bit for a hash (`hash_reg`, `hash_bit` in
/// `*_update_mc_addr_list()`).
#[inline]
#[must_use]
pub const fn mta_position(hash: u32, mta_reg_count: u16) -> (usize, u32) {
    (
        ((hash >> 5) & (mta_reg_count as u32 - 1)) as usize,
        1 << (hash & 0x1F),
    )
}

/// The whole table for `addrs` (`*_update_mc_addr_list()`'s `mta_shadow`).
#[must_use]
pub fn mta_shadow(
    addrs: &[[u8; 6]],
    mc_filter_type: u32,
    mta_reg_count: u16,
) -> [u32; MTA_REG_COUNT] {
    let mut shadow = [0u32; MTA_REG_COUNT];
    for a in addrs {
        let (reg, bit) = mta_position(mc_hash(a, mc_filter_type, mta_reg_count), mta_reg_count);
        shadow[reg] |= bit;
    }
    shadow
}

/// "replace the entire MTA table": highest register first, one flush.
pub fn write_mta<M: Mmio>(regs: &M, shadow: &[u32]) {
    for i in (0..shadow.len().min(MTA_REG_COUNT)).rev() {
        regs.write(mta(i), shadow[i]);
    }
    let _ = regs.read(STATUS);
}

/// `*_vfta_set()`'s index math: `(vid / 32, BIT(vid % 32))`.
#[inline]
#[must_use]
pub const fn vfta_index(vid: u16) -> (usize, u32) {
    ((vid as usize >> 5) & (VFTA_SIZE - 1), 1 << (vid & 0x1F))
}

/// `*_write_vfta()`: write `VFTA[offset]` `times` times (1; I350/I354
/// write ten times: "if the host tries to configure the VFTA register
/// while performing queries from the BMC or DMA, then the VFTA in some
/// cases won't be written") and flush.
pub fn write_vfta<M: Mmio>(regs: &M, offset: usize, value: u32, times: u8) {
    for _ in 0..times.max(1) {
        regs.write(vfta(offset), value);
    }
    let _ = regs.read(STATUS);
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn hashes_match_the_linux_comment() {
        // e1000_hash_mc_addr(): "01:AA:00:12:34:56 ... hash_value = 0x563"
        // for mc_filter_type 0 and a 4096-bit table.
        let a = [0x01, 0xAA, 0x00, 0x12, 0x34, 0x56];
        assert_eq!(mc_hash(&a, 0, 128), 0x563);
        assert_eq!(mc_hash(&a, 1, 128), 0xAC6);
        assert_eq!(mc_hash(&a, 2, 128), 0x58D);
        assert_eq!(mc_hash(&a, 3, 128), 0x634);
        assert_eq!(mta_position(0x563, 128), (0x2B, 1 << 3));
        let (lo, hi) = rar_words(&[0x52, 0x54, 0, 0x12, 0x34, 0x56]);
        assert_eq!((lo, hi.0), (0x1200_5452, 0x8000_5634));
        assert_eq!(rar_words(&[0; 6]).1.0, 0);
        assert_eq!(vfta_index(4095), (127, 1 << 31));
    }

    proptest! {
        #[test]
        fn mc_hash_fits_the_table(a: [u8; 6], ty in 0u32..4, sz in prop_oneof![Just(32u16), Just(64), Just(128)]) {
            let h = mc_hash(&a, ty, sz);
            prop_assert!(h < u32::from(sz) * 32);
            let (reg, bit) = mta_position(h, sz);
            prop_assert!(reg < usize::from(sz));
            prop_assert_eq!(bit.count_ones(), 1);
        }

        #[test]
        fn mta_shadow_sets_one_bit_per_address(a: [u8; 6], ty in 0u32..4) {
            let s = mta_shadow(&[a], ty, 128);
            prop_assert_eq!(s.iter().map(|w| w.count_ones()).sum::<u32>(), 1);
        }

        #[test]
        fn vfta_index_is_injective(a in 0u16..4096, b in 0u16..4096) {
            prop_assume!(a != b);
            prop_assert_ne!(vfta_index(a), vfta_index(b));
        }
    }
}
