//! `struct ring_desc`: one 16-byte NHI ring descriptor (`nhi_regs.h`).
//!
//! ```text
//! 0x0  u64 phys            bus address of the frame buffer
//! 0x8  u32 length:12       frame bytes (TX: set by the host; RX: by the NHI)
//!          eof:4, sof:4    frame type for control frames (RX: set by the NHI)
//!          flags:12        RING_DESC_*
//! 0xc  u32 time            write zero
//! ```

/// Bytes per descriptor.
pub const DESC_SIZE: usize = 16;
/// `log2` of [`DESC_SIZE`].
pub const DESC_SHIFT: u8 = 4;

/// `RING_DESC_ISOCH` (TX) / `RING_DESC_CRC_ERROR` (RX, frame mode).
pub const RING_DESC_ISOCH: u16 = 0x1;
/// `RING_DESC_CRC_ERROR`: in frame mode the CRC check failed (RX).
pub const RING_DESC_CRC_ERROR: u16 = 0x1;
/// `RING_DESC_COMPLETED`: set by the NHI when it is done with the
/// descriptor.
pub const RING_DESC_COMPLETED: u16 = 0x2;
/// `RING_DESC_POSTED`: always set by the host.
pub const RING_DESC_POSTED: u16 = 0x4;
/// `RING_DESC_BUFFER_OVERRUN`: RX buffer overrun (the bit the host posts
/// as `POSTED`, rewritten by the NHI).
pub const RING_DESC_BUFFER_OVERRUN: u16 = 0x4;
/// `RING_DESC_INTERRUPT`: interrupt on completion.
pub const RING_DESC_INTERRUPT: u16 = 0x8;

/// A frame length of 4096 bytes is written as 0 (12-bit field; Linux
/// `RING_FLAG_FRAME`: "Means 4096").
pub const MAX_FRAME: usize = 4096;

/// A decoded descriptor.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Desc {
    /// Bus address of the frame.
    pub phys: u64,
    /// Length field (12 bits).
    pub length: u16,
    /// End-of-frame field (4 bits).
    pub eof: u8,
    /// Start-of-frame field (4 bits).
    pub sof: u8,
    /// Flags (12 bits).
    pub flags: u16,
}

impl Desc {
    /// What the host posts (`ring_write_descriptors()`): `POSTED`, plus
    /// `INTERRUPT` unless the ring is polled; length, `eof` and `sof` for
    /// TX only (an RX descriptor posts them as zero).
    #[must_use]
    pub const fn post(phys: u64, tx: Option<(u16, u8, u8)>, interrupt: bool) -> Self {
        let flags = RING_DESC_POSTED | if interrupt { RING_DESC_INTERRUPT } else { 0 };
        match tx {
            Some((length, eof, sof)) => Self {
                phys,
                length: length & 0xfff,
                eof: eof & 0xf,
                sof: sof & 0xf,
                flags,
            },
            None => Self {
                phys,
                length: 0,
                eof: 0,
                sof: 0,
                flags,
            },
        }
    }

    /// The dword at offset 8.
    #[must_use]
    pub const fn word(self) -> u32 {
        (self.length as u32 & 0xfff)
            | (self.eof as u32 & 0xf) << 12
            | (self.sof as u32 & 0xf) << 16
            | (self.flags as u32 & 0xfff) << 20
    }

    /// From the dword at offset 8 and the address.
    #[must_use]
    pub const fn from_word(phys: u64, w: u32) -> Self {
        Self {
            phys,
            length: (w & 0xfff) as u16,
            eof: ((w >> 12) & 0xf) as u8,
            sof: ((w >> 16) & 0xf) as u8,
            flags: ((w >> 20) & 0xfff) as u16,
        }
    }

    /// The 16 bytes (`time` written as zero).
    #[must_use]
    pub fn encode(self) -> [u8; DESC_SIZE] {
        let mut b = [0u8; DESC_SIZE];
        b[..8].copy_from_slice(&self.phys.to_le_bytes());
        b[8..12].copy_from_slice(&self.word().to_le_bytes());
        b
    }

    /// From 16 bytes.
    #[must_use]
    pub fn decode(b: &[u8; DESC_SIZE]) -> Self {
        let phys = u64::from_le_bytes([b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]]);
        Self::from_word(phys, u32::from_le_bytes([b[8], b[9], b[10], b[11]]))
    }

    /// Has the NHI completed it?
    #[must_use]
    pub const fn is_completed(self) -> bool {
        self.flags & RING_DESC_COMPLETED != 0
    }

    /// The frame length in bytes: a length field of 0 on a completed
    /// frame-mode descriptor means 4096.
    #[must_use]
    pub const fn bytes(self) -> usize {
        if self.length == 0 {
            MAX_FRAME
        } else {
            self.length as usize
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_layout() {
        let d = Desc::post(0x1000, Some((0x10, 2, 2)), true);
        assert_eq!(d.word(), 0x10 | 2 << 12 | 2 << 16 | 0xc << 20);
        let rx = Desc::post(0x2000, None, false);
        assert_eq!(rx.word(), 0x4 << 20);
    }

    proptest! {
        #[test]
        fn round_trips(phys: u64, length in 0u16..0x1000, eof in 0u8..16, sof in 0u8..16, flags in 0u16..0x1000) {
            let d = Desc { phys, length, eof, sof, flags };
            prop_assert_eq!(Desc::decode(&d.encode()), d);
        }
    }
}
