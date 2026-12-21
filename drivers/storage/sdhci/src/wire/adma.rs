//! ADMA2 descriptors (SD Host Controller spec §1.13; Linux
//! `struct sdhci_adma2_32_desc`, `sdhci_adma2_64_desc`,
//! `sdhci_adma_table_pre`, `sdhci_adma_write_desc`).
//!
//! A descriptor is an attribute word (`VALID`, `END`, `INT`, action), a
//! 16-bit length (0 means 65536) and a 32- or 64-bit address. The table
//! lives in caller memory ([`DmaBuffer`]), 8-byte aligned
//! (`SDHCI_ADMA2_DESC_ALIGN`: "some controllers (e.g. Intel) require 8
//! byte alignment for the descriptor table even in 32-bit DMA mode").
//!
//! Linux bounces the up-to-three bytes of a scatter element that are not
//! 4-byte aligned through an align buffer. A pure driver has no bounce
//! buffer, so the rule becomes a requirement on the caller: every
//! [`Segment`] address is a multiple of `SDHCI_ADMA2_ALIGN` (4), else
//! [`build_table`] refuses with [`Invalid::SegmentMisaligned`].

use hw::{BusAddr, DmaBuffer, Segment};

use crate::error::Invalid;

/// `SDHCI_ADMA2_32_DESC_SZ`.
pub const DESC_SZ_32: usize = 8;
/// `SDHCI_ADMA2_64_DESC_SZ(host)` without v4 mode: 96-bit descriptors.
pub const DESC_SZ_64_V3: usize = 12;
/// `SDHCI_ADMA2_64_DESC_SZ(host)` with v4 mode: 128-bit descriptors.
pub const DESC_SZ_64_V4: usize = 16;
/// `SDHCI_ADMA2_ALIGN`: data address alignment.
pub const ADMA2_ALIGN: u64 = 4;
/// `SDHCI_ADMA2_DESC_ALIGN`: table alignment.
pub const ADMA2_DESC_ALIGN: u64 = 8;
/// `host->max_adma` default: the most bytes one descriptor moves.
pub const MAX_ADMA: u32 = 65536;
/// `host->max_adma` with `SDHCI_QUIRK_BROKEN_ADMA_ZEROLEN_DESC`: 32-bit aligned below 64 KiB.
pub const MAX_ADMA_NO_ZEROLEN: u32 = 65532;
/// The chunk Linux splits an over-long element into (`int n = 32 * 1024`).
pub const CHUNK: u32 = 32 * 1024;

/// Attribute bits.
pub mod attr {
    /// Valid.
    pub const VALID: u16 = 0x01;
    /// End of descriptor table.
    pub const END: u16 = 0x02;
    /// Interrupt when done.
    pub const INT: u16 = 0x04;
    /// Action NOP (bits 5:4 = 00).
    pub const ACT_NOP: u16 = 0x00;
    /// Action TRAN (bits 5:4 = 10): transfer `len` bytes at `addr`.
    pub const ACT_TRAN: u16 = 0x20;
    /// Action LINK (bits 5:4 = 11): continue at the table at `addr`.
    pub const ACT_LINK: u16 = 0x30;
    /// `ADMA2_TRAN_VALID`.
    pub const TRAN_VALID: u16 = ACT_TRAN | VALID;
    /// `ADMA2_NOP_END_VALID`.
    pub const NOP_END_VALID: u16 = END | VALID;
    /// `ADMA2_END`.
    pub const END_ONLY: u16 = END;
}

/// Which descriptor layout the controller reads.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum AdmaLayout {
    /// 32-bit addresses, 8-byte descriptors (`SDHCI_CTRL_ADMA32`).
    Addr32,
    /// 64-bit addresses, 12-byte descriptors (`SDHCI_CTRL_ADMA64`, v3).
    Addr64,
    /// 64-bit addresses, 16-byte descriptors (v4 mode, `SDHCI_CTRL_64BIT_ADDR`).
    Addr64V4,
}

impl AdmaLayout {
    /// Bytes per descriptor (`host->desc_sz`).
    #[inline]
    #[must_use]
    pub const fn desc_size(self) -> usize {
        match self {
            Self::Addr32 => DESC_SZ_32,
            Self::Addr64 => DESC_SZ_64_V3,
            Self::Addr64V4 => DESC_SZ_64_V4,
        }
    }
    /// Does the layout carry the high address dword?
    #[inline]
    #[must_use]
    pub const fn is_64(self) -> bool {
        !matches!(self, Self::Addr32)
    }
}

/// One descriptor.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct AdmaDesc {
    /// Attribute word (`cmd` in Linux).
    pub attr: u16,
    /// Length field: bytes, with 0 meaning 65536.
    pub len: u16,
    /// Address (bits above 32 ignored by `Addr32`).
    pub addr: u64,
}

impl AdmaDesc {
    /// A TRAN descriptor for `len` bytes at `addr` (`len == 65536` encodes as 0).
    #[inline]
    #[must_use]
    pub const fn tran(addr: u64, len: u32) -> Self {
        Self {
            attr: attr::TRAN_VALID,
            len: len as u16,
            addr,
        }
    }
    /// The terminating NOP descriptor (`ADMA2_NOP_END_VALID`).
    #[inline]
    #[must_use]
    pub const fn nop_end() -> Self {
        Self {
            attr: attr::NOP_END_VALID,
            len: 0,
            addr: 0,
        }
    }
    /// Bytes this descriptor moves when it is a TRAN (0 → 65536).
    #[inline]
    #[must_use]
    pub const fn byte_len(self) -> u32 {
        if self.len == 0 {
            65536
        } else {
            self.len as u32
        }
    }
    /// Is `VALID` set?
    #[inline]
    #[must_use]
    pub const fn valid(self) -> bool {
        self.attr & attr::VALID != 0
    }
    /// Is `END` set?
    #[inline]
    #[must_use]
    pub const fn end(self) -> bool {
        self.attr & attr::END != 0
    }
    /// The action bits (`attr::ACT_*`).
    #[inline]
    #[must_use]
    pub const fn action(self) -> u16 {
        self.attr & 0x30
    }
    /// Encode as the controller reads it (`sdhci_adma_write_desc`: `cmd`,
    /// `len`, `addr_lo`, and `addr_hi` for 64-bit layouts; the fourth
    /// dword of a 128-bit descriptor is reserved and stays zero). Returns
    /// the bytes and how many of them the layout uses.
    #[inline]
    #[must_use]
    pub const fn to_le_bytes(self, layout: AdmaLayout) -> ([u8; DESC_SZ_64_V4], usize) {
        let a = self.attr.to_le_bytes();
        let l = self.len.to_le_bytes();
        let lo = (self.addr as u32).to_le_bytes();
        let hi = if layout.is_64() {
            ((self.addr >> 32) as u32).to_le_bytes()
        } else {
            [0; 4]
        };
        (
            [
                a[0], a[1], l[0], l[1], lo[0], lo[1], lo[2], lo[3], hi[0], hi[1], hi[2], hi[3], 0,
                0, 0, 0,
            ],
            layout.desc_size(),
        )
    }
    /// Decode from the first `layout.desc_size()` bytes of `b`.
    #[inline]
    #[must_use]
    pub const fn from_le_bytes(b: [u8; DESC_SZ_64_V4], layout: AdmaLayout) -> Self {
        let lo = u32::from_le_bytes([b[4], b[5], b[6], b[7]]) as u64;
        let hi = if layout.is_64() {
            u32::from_le_bytes([b[8], b[9], b[10], b[11]]) as u64
        } else {
            0
        };
        Self {
            attr: u16::from_le_bytes([b[0], b[1]]),
            len: u16::from_le_bytes([b[2], b[3]]),
            addr: lo | (hi << 32),
        }
    }
}

/// The controller's rules for a table (from the quirks).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct AdmaRules {
    /// `host->max_adma`: longest TRAN descriptor (65536, or 65532 with
    /// `SDHCI_QUIRK_BROKEN_ADMA_ZEROLEN_DESC`).
    pub max_adma: u32,
    /// `SDHCI_QUIRK_NO_ENDATTR_IN_NOPDESC`: mark the last TRAN descriptor
    /// `END` instead of appending a NOP+END descriptor.
    pub no_endattr_in_nopdesc: bool,
    /// `SDHCI_QUIRK_32BIT_ADMA_SIZE`: lengths must be multiples of 4
    /// (Linux falls back to PIO; here the caller is told).
    pub len_multiple_of_4: bool,
}

impl AdmaRules {
    /// The rules of a controller without quirks.
    pub const DEFAULT: Self = Self {
        max_adma: MAX_ADMA,
        no_endattr_in_nopdesc: false,
        len_multiple_of_4: false,
    };
}

impl Default for AdmaRules {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// How many descriptors [`build_table`] will write for `segments`
/// (`sdhci_adma_table_pre`'s loop, counted): one TRAN per 32 KiB chunk of
/// an element longer than `max_adma`, one for the remainder, plus the
/// terminating NOP unless `no_endattr_in_nopdesc`. Zero-length elements
/// contribute nothing (`if (len)`). Errors as [`build_table`].
pub fn table_len(segments: &[Segment], rules: AdmaRules) -> Result<usize, Invalid> {
    if segments.len() > crate::regs::MAX_SEGS {
        return Err(Invalid::TooManySegments {
            count: segments.len(),
            max: crate::regs::MAX_SEGS,
        });
    }
    if !(CHUNK..=MAX_ADMA).contains(&rules.max_adma) {
        return Err(Invalid::SegmentLength);
    }
    let mut n = 0usize;
    for s in segments {
        if !s.addr.is_aligned(ADMA2_ALIGN) {
            return Err(Invalid::SegmentMisaligned);
        }
        if rules.len_multiple_of_4 && s.len % 4 != 0 {
            return Err(Invalid::SegmentLength);
        }
        n += descs_for(s.len, rules.max_adma);
    }
    if n == 0 {
        return Err(Invalid::NoSegments);
    }
    if !rules.no_endattr_in_nopdesc {
        n += 1;
    }
    Ok(n)
}

/// Descriptors for one element of `len` bytes: `while (len > max_adma)`
/// take 32 KiB; then one for what is left.
#[inline]
#[must_use]
pub const fn descs_for(len: u32, max_adma: u32) -> usize {
    if len == 0 {
        return 0;
    }
    let limit = if max_adma < CHUNK {
        CHUNK
    } else if max_adma > MAX_ADMA {
        MAX_ADMA
    } else {
        max_adma
    };
    1 + len.saturating_sub(limit).div_ceil(CHUNK) as usize
}

/// Validate the last byte before narrowing an address or advancing it to
/// the next descriptor. A 32-bit descriptor may end at byte 0xffff_ffff.
pub(crate) fn check_range(addr: BusAddr, len: u64, dma64: bool) -> Result<(), Invalid> {
    if len != 0 {
        let last = addr.0.checked_add(len - 1).ok_or(Invalid::DmaRange)?;
        if !dma64 && last > u64::from(u32::MAX) {
            return Err(Invalid::DmaRange);
        }
    }
    Ok(())
}

/// `sdhci_adma_table_pre`: write the descriptors for `segments` into
/// `table` in `layout`, and return how many were written. The table must
/// be 8-byte aligned and large enough for [`table_len`] descriptors; the
/// buffer is `sync_for_device`d over the bytes written. The caller writes
/// `table.bus_addr()` into `ADMA_ADDRESS` (the driver's
/// `Host::issue` does).
pub fn build_table<D: DmaBuffer>(
    table: &mut D,
    layout: AdmaLayout,
    segments: &[Segment],
    rules: AdmaRules,
) -> Result<usize, Invalid> {
    build_at(table, 0, table.len(), layout, segments, rules)
}

// CQHCI has one independent transfer array per task tag in a larger
// allocation. Validate both the slot and its extent before touching it.
pub(crate) fn build_at<D: DmaBuffer>(
    table: &mut D,
    base: usize,
    capacity: usize,
    layout: AdmaLayout,
    segments: &[Segment],
    rules: AdmaRules,
) -> Result<usize, Invalid> {
    let count = table_len(segments, rules)?;
    let size = layout.desc_size();
    let start = BusAddr(
        table
            .bus_addr()
            .0
            .checked_add(base as u64)
            .ok_or(Invalid::DmaRange)?,
    );
    if !start.is_aligned(ADMA2_DESC_ALIGN) {
        return Err(Invalid::BufferMisaligned {
            align: ADMA2_DESC_ALIGN,
        });
    }
    let need = count * size;
    let have = capacity.min(table.len().saturating_sub(base));
    if have < need {
        return Err(Invalid::BufferTooSmall { need, have });
    }
    check_range(start, need as u64, layout.is_64())?;
    for segment in segments {
        check_range(segment.addr, u64::from(segment.len), layout.is_64())?;
    }
    let mut off = base;
    let mut write = |table: &mut D, d: AdmaDesc| {
        let (bytes, n) = d.to_le_bytes(layout);
        table.write_bytes(off, &bytes[..n]);
        off += n;
    };
    for s in segments {
        let mut addr = s.addr.0;
        let mut len = s.len;
        while len > rules.max_adma {
            write(table, AdmaDesc::tran(addr, CHUNK));
            addr += u64::from(CHUNK);
            len -= CHUNK;
        }
        if len > 0 {
            write(table, AdmaDesc::tran(addr, len));
        }
    }
    if rules.no_endattr_in_nopdesc {
        // Mark the last descriptor as the terminating descriptor.
        let last = off - size;
        let mut b = [0u8; DESC_SZ_64_V4];
        table.read_bytes(last, &mut b[..size]);
        let mut d = AdmaDesc::from_le_bytes(b, layout);
        d.attr |= attr::END;
        let (bytes, n) = d.to_le_bytes(layout);
        table.write_bytes(last, &bytes[..n]);
    } else {
        write(table, AdmaDesc::nop_end());
    }
    debug_assert_eq!(off - base, need);
    table.sync_for_device(base, need);
    Ok(count)
}

/// Read descriptor `i` of a table (for models, tests and
/// `sdhci_adma_show_error`-style dumps).
#[must_use]
pub fn read_desc<D: DmaBuffer + ?Sized>(table: &D, layout: AdmaLayout, i: usize) -> AdmaDesc {
    let size = layout.desc_size();
    let mut b = [0u8; DESC_SZ_64_V4];
    table.read_bytes(i * size, &mut b[..size]);
    AdmaDesc::from_le_bytes(b, layout)
}

/// The bus address of descriptor `i` of a table at `base`.
#[inline]
#[must_use]
pub const fn desc_addr(base: BusAddr, layout: AdmaLayout, i: usize) -> BusAddr {
    BusAddr(base.0 + (i * layout.desc_size()) as u64)
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::dma::HostDma;
    use proptest::prelude::*;
    use std::vec;
    use std::vec::Vec;

    fn table() -> HostDma<Vec<u8>> {
        HostDma::new(vec![0u8; 4096], BusAddr(0x10_0000))
    }

    /// A byte-level model of `sdhci_adma_table_pre` for one layout.
    fn model(segs: &[Segment], layout: AdmaLayout, rules: AdmaRules) -> Vec<u8> {
        let mut out = Vec::new();
        let mut push = |attr: u16, len: u32, addr: u64| {
            out.extend_from_slice(&attr.to_le_bytes());
            out.extend_from_slice(&(len as u16).to_le_bytes());
            out.extend_from_slice(&(addr as u32).to_le_bytes());
            if layout.is_64() {
                out.extend_from_slice(&((addr >> 32) as u32).to_le_bytes());
            }
            if layout == AdmaLayout::Addr64V4 {
                out.extend_from_slice(&[0; 4]);
            }
        };
        for s in segs {
            let mut addr = s.addr.0;
            let mut len = s.len;
            while len > rules.max_adma {
                push(0x21, CHUNK, addr);
                addr += u64::from(CHUNK);
                len -= CHUNK;
            }
            if len > 0 {
                push(0x21, len, addr);
            }
        }
        if rules.no_endattr_in_nopdesc {
            let sz = layout.desc_size();
            let n = out.len();
            out[n - sz] |= 0x02;
        } else {
            push(0x03, 0, 0);
        }
        out
    }

    #[test]
    fn descriptor_layouts() {
        let d = AdmaDesc::tran(0x1_2345_6780, 512);
        let (b, n) = d.to_le_bytes(AdmaLayout::Addr32);
        assert_eq!(n, 8);
        assert_eq!(&b[..8], &[0x21, 0, 0, 2, 0x80, 0x67, 0x45, 0x23]);
        let (b, n) = d.to_le_bytes(AdmaLayout::Addr64);
        assert_eq!(n, 12);
        assert_eq!(&b[8..12], &[1, 0, 0, 0]);
        let (_, n) = d.to_le_bytes(AdmaLayout::Addr64V4);
        assert_eq!(n, 16);
        assert_eq!(AdmaDesc::tran(0, 65536).len, 0);
        assert_eq!(AdmaDesc::tran(0, 65536).byte_len(), 65536);
        assert!(AdmaDesc::nop_end().end() && AdmaDesc::nop_end().valid());
        assert_eq!(AdmaDesc::nop_end().action(), attr::ACT_NOP);
        assert_eq!(d.action(), attr::ACT_TRAN);
    }

    #[test]
    fn builds_like_linux() {
        let segs = [
            Segment::new(BusAddr(0x20_0000), 4096),
            Segment::new(BusAddr(0x30_0000), 70_000),
            Segment::new(BusAddr(0x40_0000), 0),
            Segment::new(BusAddr(0x50_0000), 65536),
        ];
        for layout in [AdmaLayout::Addr32, AdmaLayout::Addr64, AdmaLayout::Addr64V4] {
            for rules in [
                AdmaRules::DEFAULT,
                AdmaRules {
                    no_endattr_in_nopdesc: true,
                    ..AdmaRules::DEFAULT
                },
                AdmaRules {
                    max_adma: MAX_ADMA_NO_ZEROLEN,
                    ..AdmaRules::DEFAULT
                },
            ] {
                let mut t = table();
                let n = build_table(&mut t, layout, &segs, rules).unwrap();
                let want = model(&segs, layout, rules);
                assert_eq!(n * layout.desc_size(), want.len());
                assert_eq!(&t.bytes()[..want.len()], &want[..]);
                assert_eq!(table_len(&segs, rules).unwrap(), n);
                // 70000 > 65536: one 32 KiB chunk + 37232; 65536 fits in one
                // (or splits with the zero-len quirk).
                let tran = (0..n)
                    .map(|i| read_desc(&t, layout, i))
                    .filter(|d| d.action() == attr::ACT_TRAN)
                    .map(AdmaDesc::byte_len)
                    .sum::<u32>();
                assert_eq!(tran, 4096 + 70_000 + 65536);
                assert!(read_desc(&t, layout, n - 1).end());
            }
        }
    }

    #[test]
    fn rejections() {
        let mut t = table();
        assert_eq!(
            build_table(
                &mut t,
                AdmaLayout::Addr32,
                &[Segment::new(BusAddr(2), 8)],
                AdmaRules::DEFAULT
            ),
            Err(Invalid::SegmentMisaligned)
        );
        assert_eq!(
            build_table(&mut t, AdmaLayout::Addr32, &[], AdmaRules::DEFAULT),
            Err(Invalid::NoSegments)
        );
        assert_eq!(
            build_table(
                &mut t,
                AdmaLayout::Addr32,
                &[Segment::new(BusAddr(0), 6)],
                AdmaRules {
                    len_multiple_of_4: true,
                    ..AdmaRules::DEFAULT
                }
            ),
            Err(Invalid::SegmentLength)
        );
        let mut small = HostDma::new(vec![0u8; 8], BusAddr(0x1000));
        assert!(matches!(
            build_table(
                &mut small,
                AdmaLayout::Addr32,
                &[Segment::new(BusAddr(0), 8)],
                AdmaRules::DEFAULT
            ),
            Err(Invalid::BufferTooSmall { need: 16, have: 8 })
        ));
        let mut odd = HostDma::new(vec![0u8; 64], BusAddr(0x1004));
        assert!(matches!(
            build_table(
                &mut odd,
                AdmaLayout::Addr32,
                &[Segment::new(BusAddr(0), 8)],
                AdmaRules::DEFAULT
            ),
            Err(Invalid::BufferMisaligned { align: 8 })
        ));
        let many: Vec<Segment> = (0..129).map(|i| Segment::new(BusAddr(i * 16), 4)).collect();
        assert!(matches!(
            table_len(&many, AdmaRules::DEFAULT),
            Err(Invalid::TooManySegments { count: 129, .. })
        ));
    }

    proptest! {
        #[test]
        fn roundtrip(attr: u16, len: u16, addr: u64, layout in prop::sample::select(vec![AdmaLayout::Addr32, AdmaLayout::Addr64, AdmaLayout::Addr64V4])) {
            let d = AdmaDesc { attr, len, addr };
            let (b, _) = d.to_le_bytes(layout);
            let back = AdmaDesc::from_le_bytes(b, layout);
            let want_addr = if layout.is_64() { addr } else { addr & 0xffff_ffff };
            prop_assert_eq!(back, AdmaDesc { attr, len, addr: want_addr });
        }

        #[test]
        fn table_matches_model(
            segs in prop::collection::vec((0u64..0x1_0000_0000, 0u32..200_000), 1..12),
            layout in prop::sample::select(vec![AdmaLayout::Addr32, AdmaLayout::Addr64, AdmaLayout::Addr64V4]),
            no_end in any::<bool>(),
            zerolen in any::<bool>(),
        ) {
            let segs: Vec<Segment> = segs.iter().map(|(a, l)| Segment::new(BusAddr(a & !3), *l)).collect();
            prop_assume!(segs.iter().any(|s| s.len > 0));
            let rules = AdmaRules { max_adma: if zerolen { MAX_ADMA_NO_ZEROLEN } else { MAX_ADMA }, no_endattr_in_nopdesc: no_end, len_multiple_of_4: false };
            let mut t = HostDma::new(vec![0u8; 16 * 1024], BusAddr(0x10_0000));
            let built=build_table(&mut t, layout, &segs, rules);
            if !layout.is_64() && segs.iter().any(|s|s.end()>1<<32){
                prop_assert_eq!(built,Err(Invalid::DmaRange));
                prop_assert!(t.bytes().iter().all(|v|*v==0));
                return Ok(());
            }
            let n=built.unwrap();
            let want = model(&segs, layout, rules);
            prop_assert_eq!(n * layout.desc_size(), want.len());
            prop_assert_eq!(&t.bytes()[..want.len()], &want[..]);
            let total: u64 = (0..n).map(|i| read_desc(&t, layout, i)).filter(|d| d.action() == attr::ACT_TRAN).map(|d| u64::from(d.byte_len())).sum();
            prop_assert_eq!(total, segs.iter().map(|s| u64::from(s.len)).sum::<u64>());
        }
    }
}
