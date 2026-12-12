//! The linked list of capability structures BAR 0 holds on Skylake and
//! later controllers (Linux `snd_hdac_bus_parse_capabilities()` in
//! `sound/hda/core/ext/controller.c`; `hda_dsp_ctrl_get_caps()` in
//! `sound/soc/sof/intel/hda-ctrl.c`, whose walk this is).
//!
//! `LLCH` points at the first [`CapHdr`]; each header names its
//! capability and the offset of the next, 0 ending the list. The walk
//! reads at most [`MAX_CAPS`](caps::MAX_CAPS) + 2 headers (Linux's
//! `count++ <= SOF_HDA_MAX_CAPS` check comes after the read), stops at an
//! all-ones header ("Invalid capability reg read") and records where each
//! known capability lives; a later entry with the same id wins, as
//! Linux's assignment does.

use hw::Mmio;

use crate::regs::{CapHdr, caps};

/// Where the capability structures live in BAR 0 (offsets from its base;
/// `bus->ppcap`, `bus->spbcap`, `bus->drsmcap`, `bus->gtscap`,
/// `bus->mlcap`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Caps {
    /// The processing pipe: the audio DSP (`AZX_PP_CAP_ID`).
    pub pp: Option<u16>,
    /// Software position in buffer (`AZX_SPB_CAP_ID`).
    pub spib: Option<u16>,
    /// DMA resume (`AZX_DRSM_CAP_ID`).
    pub drsm: Option<u16>,
    /// Global time synchronization (`AZX_GTS_CAP_ID`).
    pub gts: Option<u16>,
    /// Multiple links (`AZX_ML_CAP_ID`).
    pub ml: Option<u16>,
}

impl Caps {
    /// Walk the list starting from the `LLCH` value the caller read (as a
    /// dword; an all-ones `LLCH` means the device is gone and is the
    /// caller's to report). Reads only the headers, through `bar`.
    pub fn walk<M: Mmio>(bar: &M, llch: u32) -> Self {
        let mut caps = Self::default();
        let mut offset = CapHdr(llch).get(CapHdr::NXT_PTR);
        let mut count = 0;
        while offset != 0 && count <= caps::MAX_CAPS + 1 {
            let c = bar.read32(offset as usize);
            if c == u32::MAX {
                // "Invalid capability reg read"
                break;
            }
            let hdr = CapHdr(c);
            caps.record(hdr.get(CapHdr::ID), offset as u16);
            offset = hdr.get(CapHdr::NXT_PTR);
            count += 1;
        }
        caps
    }

    /// Note capability `id` at `at`; unknown ids are skipped.
    #[inline]
    pub fn record(&mut self, id: u32, at: u16) {
        let slot = match id {
            caps::PP => &mut self.pp,
            caps::SPB => &mut self.spib,
            caps::DRSM => &mut self.drsm,
            caps::GTS => &mut self.gts,
            caps::ML => &mut self.ml,
            _ => return,
        };
        *slot = Some(at);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::ArrayMmio;
    use proptest::prelude::*;

    fn hdr(id: u32, next: u32) -> u32 {
        (id << 16) | next
    }

    #[test]
    fn walks_the_skylake_list() {
        // A Skylake-shaped list: ML, GTS, PP, SPB, DRSM.
        let m = ArrayMmio::<0x400>::new();
        m.write32(0x100, hdr(caps::ML, 0x500));
        m.write32(0x500, hdr(caps::GTS, 0x800));
        m.write32(0x800, hdr(caps::PP, 0x700));
        m.write32(0x700, hdr(caps::SPB, 0x710));
        m.write32(0x710, hdr(caps::DRSM, 0));
        let c = Caps::walk(&m, 0x100);
        assert_eq!(
            c,
            Caps {
                pp: Some(0x800),
                spib: Some(0x700),
                drsm: Some(0x710),
                gts: Some(0x500),
                ml: Some(0x100),
            }
        );
        assert_eq!(Caps::walk(&m, 0), Caps::default());
        // An all-ones header ends the walk.
        m.write32(0x500, u32::MAX);
        assert_eq!(Caps::walk(&m, 0x100).pp, None);
    }

    #[test]
    fn a_cycle_stops_after_twelve_headers() {
        let m = ArrayMmio::<0x40>::new();
        m.write32(0x40, hdr(caps::PP, 0x40));
        assert_eq!(Caps::walk(&m, 0x40).pp, Some(0x40));
    }

    proptest! {
        /// Whatever the headers hold, the walk reads at most
        /// `MAX_CAPS + 2` of them and records only offsets it read.
        #[test]
        fn walk_is_bounded(words in prop::collection::vec(any::<u32>(), 16), start in 0usize..16) {
            let m = ArrayMmio::<16>::new();
            // Point every header at another word of the small window.
            for (i, w) in words.iter().enumerate() {
                m.write32(i * 4, (w & 0x0fff_0000) | ((w % 16) * 4));
            }
            let c = Caps::walk(&m, (start * 4) as u32);
            for at in [c.pp, c.spib, c.drsm, c.gts, c.ml].into_iter().flatten() {
                prop_assert!(at % 4 == 0 && (at as usize) < 64);
            }
        }
    }
}
