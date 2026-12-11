//! Firmware host-interface commands (Linux `ixgbe_type.h` `struct
//! ixgbe_hic_hdr2_req`, `struct ixgbe_hic_read_shadow_ram`,
//! `FW_READ_SHADOW_RAM_*`; `ixgbe_x550.c`
//! `ixgbe_read_ee_hostif_buffer_X550()`).
//!
//! On X550 and the X550EM SoCs the NVM is firmware's: the driver writes a
//! command block into `FLEX_MNG`, sets `HICR.C` and reads the answer back
//! from the same RAM ([`crate::nvm`] runs the protocol). The blocks are
//! little-endian dwords whose payload fields are big-endian, as firmware
//! wants them; this module is that packing and nothing else.

/// `FW_READ_SHADOW_RAM_CMD`.
pub const READ_SHADOW_RAM_CMD: u8 = 0x31;
/// `FW_READ_SHADOW_RAM_LEN`: bytes after the header.
pub const READ_SHADOW_RAM_LEN: u8 = 0x6;
/// `FW_DEFAULT_CHECKSUM`: "checksum always 0xFF".
pub const DEFAULT_CHECKSUM: u8 = 0xFF;
/// `FW_NVM_DATA_OFFSET`: the dword of `FLEX_MNG` where read data starts.
pub const NVM_DATA_OFFSET: usize = 3;
/// `FW_MAX_READ_BUFFER_SIZE`: bytes one shadow-RAM read returns.
pub const MAX_READ_BUFFER_SIZE: u16 = 1024;
/// Words one shadow-RAM read returns.
pub const MAX_READ_WORDS: u16 = MAX_READ_BUFFER_SIZE / 2;
/// `IXGBE_HI_MAX_BLOCK_BYTE_LENGTH`: bytes of `FLEX_MNG`.
pub const MAX_BLOCK_BYTES: usize = 1792;
/// Dwords of a shadow-RAM read command (`sizeof(struct
/// ixgbe_hic_read_shadow_ram)` / 4).
pub const READ_SHADOW_RAM_DWORDS: usize = 4;

/// The command block for reading `words` NVM words from word `offset`
/// (`ixgbe_read_ee_hostif_buffer_X550()`), as the dwords written to
/// `FLEX_MNG` (`IXGBE_WRITE_REG_ARRAY(.., cpu_to_le32(buffer[i]))`).
#[inline]
#[must_use]
pub const fn read_shadow_ram(offset: u16, words: u16) -> [u32; READ_SHADOW_RAM_DWORDS] {
    // hdr.req: cmd, buf_lenh, buf_lenl, checksum in memory order.
    let hdr = (READ_SHADOW_RAM_CMD as u32)
        | ((READ_SHADOW_RAM_LEN as u32) << 16)
        | ((DEFAULT_CHECKSUM as u32) << 24);
    // address and length are big-endian byte quantities.
    let address = ((offset as u32) * 2).swap_bytes();
    let length = words.wrapping_mul(2).swap_bytes() as u32;
    [hdr, address, length, 0]
}

/// A shadow-RAM read as firmware sees it (for models): the word offset
/// and count, or `None` if the block is not a well-formed read.
#[inline]
#[must_use]
pub const fn decode_read_shadow_ram(b: [u32; READ_SHADOW_RAM_DWORDS]) -> Option<(u16, u16)> {
    let cmd = b[0] as u8;
    let lenl = (b[0] >> 16) as u8;
    if cmd != READ_SHADOW_RAM_CMD || lenl != READ_SHADOW_RAM_LEN {
        return None;
    }
    let bytes_addr = b[1].swap_bytes();
    let bytes_len = (b[2] as u16).swap_bytes();
    if !bytes_addr.is_multiple_of(2)
        || !bytes_len.is_multiple_of(2)
        || bytes_addr / 2 > u16::MAX as u32
    {
        return None;
    }
    Some(((bytes_addr / 2) as u16, bytes_len / 2))
}

/// Where word `i` of a read's answer lives: the `FLEX_MNG` dword and
/// whether it is the high half (`reg = FLEX_MNG + (FW_NVM_DATA_OFFSET <<
/// 2) + 2 * i` read as a dword, low half first).
#[inline]
#[must_use]
pub const fn data_position(i: usize) -> (usize, bool) {
    (NVM_DATA_OFFSET + i / 2, i % 2 == 1)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn layout_follows_struct_ixgbe_hic_read_shadow_ram() {
        let b = read_shadow_ram(0x3F, 1);
        assert_eq!(b[0], 0xFF06_0031);
        // address 0x7E big-endian: bytes 00 00 00 7E, read little-endian.
        assert_eq!(b[1], 0x7E00_0000);
        // length 2 big-endian: bytes 00 02, then pad.
        assert_eq!(b[2], 0x0000_0200);
        assert_eq!(decode_read_shadow_ram(b), Some((0x3F, 1)));
        assert_eq!(data_position(0), (3, false));
        assert_eq!(data_position(3), (4, true));
        assert!(decode_read_shadow_ram([0, 0, 0, 0]).is_none());
    }

    proptest! {
        #[test]
        fn read_command_roundtrips(off: u16, words in 1u16..=MAX_READ_WORDS) {
            prop_assert_eq!(decode_read_shadow_ram(read_shadow_ram(off, words)), Some((off, words)));
        }
    }
}
