//! The context structures the host keeps in DMA memory for the device
//! (`struct mhi_chan_ctxt`, `struct mhi_event_ctxt`, `struct mhi_cmd_ctxt`
//! in `common.h`; all three are `__packed __aligned(4)`: three dwords,
//! then four 64-bit fields at dword alignment, 44 bytes), and the BHIe
//! vector table entry (`struct bhi_vec_entry` in `internal.h`).

use hw::bitfield;

use super::types::ChState;

/// Bytes per context (`sizeof(struct mhi_chan_ctxt)`, the same for all three).
pub const CTX_SIZE: usize = 44;

/// Field offsets shared by the three contexts.
pub mod off {
    /// `chcfg` / `intmod` / `reserved0`.
    pub const DW0: usize = 0;
    /// `chtype` / `ertype` / `reserved1`.
    pub const DW1: usize = 4;
    /// `erindex` / `msivec` / `reserved2`.
    pub const DW2: usize = 8;
    /// `rbase`: ring base bus address.
    pub const RBASE: usize = 12;
    /// `rlen`: ring length in bytes.
    pub const RLEN: usize = 20;
    /// `rp`: read pointer (written by the device for event rings).
    pub const RP: usize = 28;
    /// `wp`: write pointer (the doorbell value, mirrored).
    pub const WP: usize = 36;
}

bitfield! {
    /// `chcfg` of a channel context (`CHAN_CTX_*_MASK`).
    pub struct ChCfg(u32) {
        /// `CHAN_CTX_CHSTATE_MASK`.
        CHSTATE: [0..8],
        /// `CHAN_CTX_BRSTMODE_MASK`.
        BRSTMODE: [8..10],
        /// `CHAN_CTX_POLLCFG_MASK`.
        POLLCFG: [10..16],
    }
}

impl ChCfg {
    /// The channel state.
    #[must_use]
    pub const fn state(self) -> ChState {
        ChState(self.get(Self::CHSTATE) as u8)
    }
}

bitfield! {
    /// `intmod` of an event context (`EV_CTX_*_MASK`).
    pub struct Intmod(u32) {
        /// `EV_CTX_INTMODC_MASK`.
        INTMODC: [8..16],
        /// `EV_CTX_INTMODT_MASK`: moderation time in ms.
        INTMODT: [16..32],
    }
}

/// One context: three dwords whose meaning depends on the kind, and the
/// ring description. `struct mhi_chan_ctxt` reads `dw` as `chcfg, chtype,
/// erindex`; `struct mhi_event_ctxt` as `intmod, ertype, msivec`;
/// `struct mhi_cmd_ctxt` as reserved.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Context {
    /// The three leading dwords.
    pub dw: [u32; 3],
    /// `rbase`.
    pub rbase: u64,
    /// `rlen`.
    pub rlen: u64,
    /// `rp`.
    pub rp: u64,
    /// `wp`.
    pub wp: u64,
}

impl Context {
    /// The 44 little-endian bytes.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; CTX_SIZE] {
        let mut b = [0; CTX_SIZE];
        for (i, d) in self.dw.iter().enumerate() {
            b[4 * i..4 * i + 4].copy_from_slice(&d.to_le_bytes());
        }
        for (o, v) in [
            (off::RBASE, self.rbase),
            (off::RLEN, self.rlen),
            (off::RP, self.rp),
            (off::WP, self.wp),
        ] {
            b[o..o + 8].copy_from_slice(&v.to_le_bytes());
        }
        b
    }
    /// Read a context from its bytes.
    #[must_use]
    pub fn from_bytes(b: &[u8; CTX_SIZE]) -> Self {
        let d = |o: usize| u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]);
        let q = |o: usize| u64::from(d(o)) | (u64::from(d(o + 4)) << 32);
        Self {
            dw: [d(0), d(4), d(8)],
            rbase: q(off::RBASE),
            rlen: q(off::RLEN),
            rp: q(off::RP),
            wp: q(off::WP),
        }
    }
    /// A ring description with `rp = wp = rbase` (empty).
    #[must_use]
    pub const fn ring(dw: [u32; 3], rbase: u64, rlen: u64) -> Self {
        Self {
            dw,
            rbase,
            rlen,
            rp: rbase,
            wp: rbase,
        }
    }
    /// `chcfg` of a channel context.
    #[must_use]
    pub const fn chcfg(&self) -> ChCfg {
        ChCfg(self.dw[0])
    }
}

/// Bytes per BHIe vector table entry.
pub const VEC_ENTRY_SIZE: usize = 16;

/// `struct bhi_vec_entry { __le64 dma_addr; __le64 size; }`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct BhiVecEntry {
    /// `dma_addr`.
    pub addr: u64,
    /// `size`.
    pub size: u64,
}

impl BhiVecEntry {
    /// The little-endian bytes.
    #[must_use]
    pub fn to_bytes(self) -> [u8; VEC_ENTRY_SIZE] {
        let mut b = [0; VEC_ENTRY_SIZE];
        b[..8].copy_from_slice(&self.addr.to_le_bytes());
        b[8..].copy_from_slice(&self.size.to_le_bytes());
        b
    }
    /// Read an entry from its bytes.
    #[must_use]
    pub fn from_bytes(b: &[u8; VEC_ENTRY_SIZE]) -> Self {
        let mut a = [0; 8];
        a.copy_from_slice(&b[..8]);
        let mut s = [0; 8];
        s.copy_from_slice(&b[8..]);
        Self {
            addr: u64::from_le_bytes(a),
            size: u64::from_le_bytes(s),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn layout_is_packed_aligned_4() {
        assert_eq!(off::WP + 8, CTX_SIZE);
        let c = Context::ring([1, 2, 3], 0x1122_3344_5566_7788, 0x800);
        let b = c.to_bytes();
        assert_eq!(&b[12..16], &[0x88, 0x77, 0x66, 0x55]);
        assert_eq!(&b[20..24], &[0, 8, 0, 0]);
        let cfg = ChCfg(0).with(ChCfg::CHSTATE, 1).with(ChCfg::BRSTMODE, 2);
        assert_eq!(cfg.0, 0x201);
        assert_eq!(cfg.state(), ChState::ENABLED);
    }

    proptest! {
        #[test]
        fn context_roundtrip(dw: [u32; 3], rbase: u64, rlen: u64, rp: u64, wp: u64) {
            let c = Context { dw, rbase, rlen, rp, wp };
            prop_assert_eq!(Context::from_bytes(&c.to_bytes()), c);
        }

        #[test]
        fn vec_entry_roundtrip(addr: u64, size: u64) {
            let e = BhiVecEntry { addr, size };
            prop_assert_eq!(BhiVecEntry::from_bytes(&e.to_bytes()), e);
        }
    }
}
