//! The ME hardware layer (`hw-me.c`): the circular buffers, the interrupt
//! bits and the ready/reset handshake bits of `H_CSR`, as functions over
//! a register handle. Nothing here waits or keeps state; the waits are in
//! [`crate::ctrl`].
//!
//! Every function names the `hw-me.c` routine it is.

use hw::Mmio;

use crate::regs::{
    D0i3c, H_CB_WW, H_CSR, H_CSR_IE_MASK, H_CSR_IS_MASK, H_D0I3C, Hcsr, ME_CB_RW, ME_CSR_HA, MeCsr,
};
use crate::wire::hdr::{MEI_SLOT_SIZE, MsgHdr, data2slots, empty_slots, filled_slots};

/// A circular buffer's pointers were inconsistent (`-EOVERFLOW`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Overflow;

/// `mei_hcsr_read()`.
#[inline]
pub fn hcsr<M: Mmio>(regs: &M) -> Hcsr {
    regs.read(H_CSR)
}

/// `mei_me_mecsr_read()`.
#[inline]
pub fn mecsr<M: Mmio>(regs: &M) -> MeCsr {
    regs.read(ME_CSR_HA)
}

/// `mei_hcsr_set()`: write `H_CSR` without acknowledging interrupts (the
/// status bits are write-one-to-clear, so they are masked out).
#[inline]
pub fn hcsr_set<M: Mmio>(regs: &M, v: Hcsr) {
    regs.write(H_CSR, Hcsr(v.0 & !H_CSR_IS_MASK));
}

/// `mei_hcsr_set_hig()`: interrupt the ME (it has slots to read, or room
/// to write into).
#[inline]
pub fn set_hig<M: Mmio>(regs: &M) {
    let h = hcsr(regs);
    hcsr_set(regs, h.with(Hcsr::H_IG, 1));
}

/// `me_intr_src()`: the interrupt status bits of `h`.
#[inline]
#[must_use]
pub const fn intr_src(h: Hcsr) -> u32 {
    h.0 & H_CSR_IS_MASK
}

/// `me_intr_clear()` on an already read `h`: acknowledge whatever is
/// pending by writing it back. Returns `h`.
#[inline]
pub fn ack<M: Mmio>(regs: &M, h: Hcsr) -> Hcsr {
    if intr_src(h) != 0 {
        regs.write(H_CSR, h);
    }
    h
}

/// `mei_me_intr_clear()`: read `H_CSR` and acknowledge what is pending.
#[inline]
pub fn intr_clear<M: Mmio>(regs: &M) -> Hcsr {
    ack(regs, hcsr(regs))
}

/// `mei_me_intr_enable()` (`enable`) / `mei_me_intr_disable()`.
#[inline]
pub fn intr_enable<M: Mmio>(regs: &M, enable: bool) {
    let h = hcsr(regs);
    let v = if enable {
        h.0 | H_CSR_IE_MASK
    } else {
        h.0 & !H_CSR_IE_MASK
    };
    hcsr_set(regs, Hcsr(v));
}

/// `mei_me_hw_reset_release()`: let the link out of reset and tell the ME.
#[inline]
pub fn reset_release<M: Mmio>(regs: &M) {
    let h = hcsr(regs);
    hcsr_set(regs, h.with(Hcsr::H_IG, 1).with(Hcsr::H_RST, 0));
}

/// `mei_me_host_set_ready()`: host ready, and interrupts unless polled.
#[inline]
pub fn host_set_ready<M: Mmio>(regs: &M, interrupts: bool) {
    let mut v = hcsr(regs).0;
    if interrupts {
        v |= H_CSR_IE_MASK;
    }
    v |= bit(Hcsr::H_IG) | bit(Hcsr::H_RDY);
    hcsr_set(regs, Hcsr(v));
}

/// The value `mei_me_hw_reset()` writes to start a reset from `h` (with
/// `H_RST` already cleared if it was found lit): `H_RST`, `H_IG`, every
/// status bit acknowledged, and the interrupt enables cleared unless
/// `interrupts`.
#[inline]
#[must_use]
pub const fn reset_value(h: Hcsr, interrupts: bool) -> Hcsr {
    let mut v = h.0 | bit(Hcsr::H_RST) | bit(Hcsr::H_IG) | H_CSR_IS_MASK;
    if !interrupts {
        v &= !H_CSR_IE_MASK;
    }
    Hcsr(v)
}

/// `mei_me_hbuf_empty_slots()` on a read `h`: free slots in the host
/// buffer.
#[inline]
pub const fn hbuf_empty(h: Hcsr, depth: u8) -> Result<u8, Overflow> {
    let filled = filled_slots(h.get(Hcsr::H_CBRP) as u8, h.get(Hcsr::H_CBWP) as u8);
    match empty_slots(depth, filled) {
        Some(e) => Ok(e),
        None => Err(Overflow),
    }
}

/// `mei_me_count_full_read_slots()` on a read `m`: slots the ME has
/// written and the host not yet read.
#[inline]
pub const fn read_full(m: MeCsr) -> Result<u8, Overflow> {
    let depth = m.get(MeCsr::ME_CBD_HRA) as u8;
    let filled = filled_slots(
        m.get(MeCsr::ME_CBRP_HRA) as u8,
        m.get(MeCsr::ME_CBWP_HRA) as u8,
    );
    if filled > depth {
        Err(Overflow)
    } else {
        Ok(filled)
    }
}

/// The `i`th slot of the bytes `a` followed by `b`, little-endian, the
/// last one zero-padded (`mei_me_hbuf_write()`'s tail `memcpy`).
#[inline]
#[must_use]
pub fn slot_at(a: &[u8], b: &[u8], i: usize) -> u32 {
    let mut s = [0u8; MEI_SLOT_SIZE];
    for (k, byte) in s.iter_mut().enumerate() {
        let at = i * MEI_SLOT_SIZE + k;
        *byte = if at < a.len() {
            a[at]
        } else {
            b.get(at - a.len()).copied().unwrap_or(0)
        };
    }
    u32::from_le_bytes(s)
}

/// `mei_me_hbuf_write()` minus the room check (the caller planned the
/// fragment against the host buffer): the header slot, then `ext` and
/// `data` packed into slots, then `H_IG`. Returns `ME_CSR_HA` as read
/// afterwards: the ME must still be ready (`-EIO` when not).
pub fn write_message<M: Mmio>(regs: &M, hdr: MsgHdr, ext: &[u8], data: &[u8]) -> MeCsr {
    regs.write(H_CB_WW, hdr.0);
    for i in 0..data2slots(ext.len() + data.len()) {
        regs.write(H_CB_WW, slot_at(ext, data, i));
    }
    set_hig(regs);
    mecsr(regs)
}

/// `mei_me_mecbrw_read()`: one slot of the ME buffer (a header).
#[inline]
pub fn read_slot<M: Mmio>(regs: &M) -> u32 {
    regs.read(ME_CB_RW)
}

/// `mei_me_read_slots()`: `buf.len()` bytes from the ME buffer, then
/// `H_IG` to tell the ME there is room again.
pub fn read_slots<M: Mmio>(regs: &M, buf: &mut [u8]) {
    for chunk in buf.chunks_mut(MEI_SLOT_SIZE) {
        let v = regs.read(ME_CB_RW).to_le_bytes();
        chunk.copy_from_slice(&v[..chunk.len()]);
    }
    set_hig(regs);
}

/// `mei_me_d0i3_set()` (`intr`: ask for the completion interrupt) /
/// `mei_me_d0i3_unset()`: request or leave D0i3, and read the register
/// back "to ensure HW consistency".
pub fn d0i3_request<M: Mmio>(regs: &M, enter: bool, intr: bool) -> D0i3c {
    let r = regs.read(H_D0I3C);
    let v = if enter {
        r.with(D0i3c::I3, 1).with(D0i3c::IR, u32::from(intr))
    } else {
        r.with(D0i3c::I3, 0).with(D0i3c::IR, 1)
    };
    regs.write(H_D0I3C, v);
    regs.read(H_D0I3C)
}

/// A one-bit field.s mask, `const`.
const fn bit(f: hw::bits::Field<u32>) -> u32 {
    hw::bits::mask_u64(f.shift, f.width) as u32
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::ArrayMmio;
    use proptest::prelude::*;
    use std::vec::Vec;

    #[test]
    fn hcsr_set_never_acknowledges() {
        let regs = ArrayMmio::<4>::new();
        hcsr_set(&regs, Hcsr(0xffff_ffff));
        assert_eq!(regs.word(4) & H_CSR_IS_MASK, 0);
        assert_eq!(reset_value(Hcsr(0x8000_0009), false).0, 0x8000_005e);
        assert_eq!(reset_value(Hcsr(0x8000_0009), true).0, 0x8000_005f);
    }

    #[test]
    fn pointers() {
        // depth 128, read 0xfe, write 0x02: four filled.
        let h = Hcsr(128 << 24 | 0x02 << 16 | 0xfe << 8);
        assert_eq!(hbuf_empty(h, 128), Ok(124));
        assert_eq!(hbuf_empty(Hcsr(0xff << 16), 128), Err(Overflow));
        let m = MeCsr(128 << 24 | 0x10 << 16 | 0x0c << 8);
        assert_eq!(read_full(m), Ok(4));
        assert_eq!(read_full(MeCsr(4 << 24 | 0x10 << 16)), Err(Overflow));
    }

    proptest! {
        /// Packing two byte strings into slots loses nothing and pads with zeros.
        #[test]
        fn slots_pack_bytes(a in prop::collection::vec(any::<u8>(), 0..12), b in prop::collection::vec(any::<u8>(), 0..40)) {
            let n = data2slots(a.len() + b.len());
            let packed: Vec<u8> = (0..n).flat_map(|i| slot_at(&a, &b, i).to_le_bytes()).collect();
            let mut want = a.clone();
            want.extend_from_slice(&b);
            prop_assert_eq!(&packed[..want.len()], &want[..]);
            prop_assert!(packed[want.len()..].iter().all(|&x| x == 0));
        }
    }
}
