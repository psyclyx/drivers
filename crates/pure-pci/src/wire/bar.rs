//! Base address registers: what a BAR's low bits say, the write-ones
//! sizing protocol's arithmetic, and the value that programs an address
//! back (Linux `decode_bar()`, `pci_size()`, `__pci_read_base()`,
//! `pci_std_update_resource()`).
//!
//! The protocol itself (read, write all ones, read, restore) is in
//! [`crate::bar`]; here are the pure functions over the four words it
//! yields, so a model can check its own sizing behaviour against them.

use crate::regs::{
    PCI_BASE_ADDRESS_IO_MASK, PCI_BASE_ADDRESS_MEM_MASK, PCI_BASE_ADDRESS_MEM_PREFETCH,
    PCI_BASE_ADDRESS_MEM_TYPE_64, PCI_BASE_ADDRESS_MEM_TYPE_MASK, PCI_BASE_ADDRESS_SPACE_IO,
    PCI_ERROR_RESPONSE, PCI_ROM_ADDRESS_ENABLE, PCI_ROM_ADDRESS_MASK,
};

/// What a BAR decodes (`decode_bar()`): the `IORESOURCE_*` bits Linux
/// derives from the low nibble.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum BarKind {
    /// I/O space (bit 0 set).
    Io,
    /// 32-bit memory (type 0, or the obsolete "below 1M" type 1, or an
    /// unknown type, all treated as 32-bit).
    Mem32 {
        /// `PCI_BASE_ADDRESS_MEM_PREFETCH`.
        prefetch: bool,
    },
    /// 64-bit memory: occupies this BAR and the next.
    Mem64 {
        /// `PCI_BASE_ADDRESS_MEM_PREFETCH`.
        prefetch: bool,
    },
}

impl BarKind {
    /// Does the BAR occupy two dwords?
    #[inline]
    #[must_use]
    pub const fn is_64(self) -> bool {
        matches!(self, BarKind::Mem64 { .. })
    }
    /// Is it memory (not I/O)?
    #[inline]
    #[must_use]
    pub const fn is_mem(self) -> bool {
        !matches!(self, BarKind::Io)
    }
    /// Prefetchable memory?
    #[inline]
    #[must_use]
    pub const fn is_prefetch(self) -> bool {
        matches!(
            self,
            BarKind::Mem32 { prefetch: true } | BarKind::Mem64 { prefetch: true }
        )
    }
    /// The read-only low bits a BAR of this kind carries (what
    /// `pci_std_update_resource()` ORs back in as `res->flags & ~MASK`).
    #[inline]
    #[must_use]
    pub const fn low_bits(self) -> u32 {
        match self {
            BarKind::Io => PCI_BASE_ADDRESS_SPACE_IO,
            BarKind::Mem32 { prefetch } => {
                if prefetch {
                    PCI_BASE_ADDRESS_MEM_PREFETCH
                } else {
                    0
                }
            }
            BarKind::Mem64 { prefetch } => {
                PCI_BASE_ADDRESS_MEM_TYPE_64
                    | if prefetch {
                        PCI_BASE_ADDRESS_MEM_PREFETCH
                    } else {
                        0
                    }
            }
        }
    }
    /// Address mask for the low dword (`PCI_BASE_ADDRESS_IO_MASK` or
    /// `PCI_BASE_ADDRESS_MEM_MASK`).
    #[inline]
    #[must_use]
    pub const fn addr_mask(self) -> u32 {
        match self {
            BarKind::Io => PCI_BASE_ADDRESS_IO_MASK,
            _ => PCI_BASE_ADDRESS_MEM_MASK,
        }
    }
}

/// `decode_bar()`: the kind of BAR a low dword describes. Memory type 1
/// (below 1 MiB) and the reserved type 3 are 32-bit, as in Linux.
#[inline]
#[must_use]
pub const fn decode_bar(lo: u32) -> BarKind {
    if lo & PCI_BASE_ADDRESS_SPACE_IO != 0 {
        return BarKind::Io;
    }
    let prefetch = lo & PCI_BASE_ADDRESS_MEM_PREFETCH != 0;
    if lo & PCI_BASE_ADDRESS_MEM_TYPE_MASK == PCI_BASE_ADDRESS_MEM_TYPE_64 {
        BarKind::Mem64 { prefetch }
    } else {
        BarKind::Mem32 { prefetch }
    }
}

/// `pci_size()`: the decode size from a BAR's original value `base`, the
/// value read back after writing all ones `maxbase`, and the address
/// `mask` of the kind. Zero means "cannot size" (nothing writable, or a
/// BAR already holding all ones whose extent is inconsistent).
#[inline]
#[must_use]
pub const fn pci_size(base: u64, maxbase: u64, mask: u64) -> u64 {
    let size = mask & maxbase;
    if size == 0 {
        return 0;
    }
    // Lowest set bit: the decode granularity.
    let size = size & size.wrapping_neg();
    if base == maxbase && ((base | (size - 1)) & mask) != mask {
        return 0;
    }
    size
}

/// The four dwords the sizing protocol yields for one BAR (the second
/// pair only for a 64-bit BAR).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SizingReads {
    /// Original low dword.
    pub lo: u32,
    /// Low dword read back after writing `0xffff_ffff`.
    pub lo_mask: u32,
    /// Original and read-back high dword, for a 64-bit BAR.
    pub hi: Option<(u32, u32)>,
}

/// A BAR as `__pci_read_base()` leaves it: kind, decode size and the
/// address it currently holds (bus address, possibly zero).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct DecodedBar {
    /// What it decodes.
    pub kind: BarKind,
    /// Decode size in bytes, a power of two.
    pub size: u64,
    /// Address in the register before sizing (restored afterwards).
    pub base: u64,
}

/// `__pci_read_base()` for a standard BAR: `None` where Linux clears
/// `res->flags` (an unimplemented BAR, or one that cannot be sized).
/// `io_limit` is the architecture's `IO_SPACE_LIMIT` low word
/// ([`IO_SPACE_LIMIT`](crate::regs::IO_SPACE_LIMIT) on x86 and arm64).
#[must_use]
pub const fn decode_sizing(r: SizingReads, io_limit: u32) -> Option<DecodedBar> {
    // All bits set in the mask read means the device isn't working
    // properly; a BAR value of all ones is treated as zero (Linux keeps
    // this from old code).
    let sz = if r.lo_mask == PCI_ERROR_RESPONSE {
        0
    } else {
        r.lo_mask
    };
    let l = if r.lo == PCI_ERROR_RESPONSE { 0 } else { r.lo };
    let kind = decode_bar(l);
    let (mut l64, mut sz64, mut mask64) = match kind {
        BarKind::Io => (
            (l & PCI_BASE_ADDRESS_IO_MASK) as u64,
            (sz & PCI_BASE_ADDRESS_IO_MASK) as u64,
            (PCI_BASE_ADDRESS_IO_MASK & io_limit) as u64,
        ),
        _ => (
            (l & PCI_BASE_ADDRESS_MEM_MASK) as u64,
            (sz & PCI_BASE_ADDRESS_MEM_MASK) as u64,
            PCI_BASE_ADDRESS_MEM_MASK as u64,
        ),
    };
    if kind.is_64() {
        let Some((hi, hi_mask)) = r.hi else {
            return None;
        };
        // The upper half is taken as read: a 64-bit BAR of 4 GiB or less
        // reads all ones there, which is not an error.
        l64 |= (hi as u64) << 32;
        sz64 |= (hi_mask as u64) << 32;
        mask64 |= 0xffff_ffff_0000_0000;
    }
    if sz64 == 0 {
        return None;
    }
    let size = pci_size(l64, sz64, mask64);
    if size == 0 {
        return None;
    }
    Some(DecodedBar {
        kind,
        size,
        base: l64,
    })
}

/// An expansion ROM BAR as `__pci_read_base(.., pci_bar_mem32, ..)`
/// decodes it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct DecodedRom {
    /// Decode size, a power of two of at least 2 KiB.
    pub size: u64,
    /// Address held before sizing.
    pub base: u64,
    /// `PCI_ROM_ADDRESS_ENABLE` was set.
    pub enabled: bool,
}

/// Decode the ROM BAR from its original value and the read-back after
/// writing `PCI_ROM_ADDRESS_MASK` (`__pci_size_rom()` writes the mask, not
/// all ones, so the enable bit is left alone).
#[must_use]
pub const fn decode_rom_sizing(lo: u32, lo_mask: u32) -> Option<DecodedRom> {
    let sz = if lo_mask == PCI_ERROR_RESPONSE {
        0
    } else {
        lo_mask
    };
    let l = if lo == PCI_ERROR_RESPONSE { 0 } else { lo };
    let l64 = (l & PCI_ROM_ADDRESS_MASK) as u64;
    let sz64 = (sz & PCI_ROM_ADDRESS_MASK) as u64;
    if sz64 == 0 {
        return None;
    }
    let size = pci_size(l64, sz64, PCI_ROM_ADDRESS_MASK as u64);
    if size == 0 {
        return None;
    }
    Some(DecodedRom {
        size,
        base: l64,
        enabled: l & PCI_ROM_ADDRESS_ENABLE != 0,
    })
}

/// The low dword that programs `addr` into a BAR of `kind`
/// (`pci_std_update_resource()`: `new = region.start | (flags & ~MASK)`).
#[inline]
#[must_use]
pub const fn encode_bar_low(kind: BarKind, addr: u64) -> u32 {
    ((addr as u32) & kind.addr_mask()) | kind.low_bits()
}

/// The high dword of a 64-bit BAR for `addr`.
#[inline]
#[must_use]
pub const fn encode_bar_high(addr: u64) -> u32 {
    (addr >> 32) as u32
}

/// The dword that programs `addr` into the ROM BAR, enabled or not.
#[inline]
#[must_use]
pub const fn encode_rom(addr: u64, enable: bool) -> u32 {
    ((addr as u32) & PCI_ROM_ADDRESS_MASK) | if enable { PCI_ROM_ADDRESS_ENABLE } else { 0 }
}

/// What a device answers to the sizing write for a BAR of `kind` and
/// `size` currently holding `addr`: the model's side of the protocol
/// (writable address bits read back as ones, the low bits as themselves).
#[inline]
#[must_use]
pub const fn sizing_readback(kind: BarKind, size: u64) -> u32 {
    (!(size.wrapping_sub(1)) as u32 & kind.addr_mask()) | kind.low_bits()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::regs::IO_SPACE_LIMIT;
    use proptest::prelude::*;

    #[test]
    fn decode_kinds() {
        assert_eq!(decode_bar(0x0000_0001), BarKind::Io);
        assert_eq!(decode_bar(0xfeb0_0000), BarKind::Mem32 { prefetch: false });
        assert_eq!(decode_bar(0x0000_000c), BarKind::Mem64 { prefetch: true });
        assert_eq!(decode_bar(0x0000_0002), BarKind::Mem32 { prefetch: false });
        assert_eq!(decode_bar(0x0000_0006), BarKind::Mem32 { prefetch: false });
        assert_eq!(BarKind::Mem64 { prefetch: true }.low_bits(), 0xc);
    }

    #[test]
    fn sizes_like_linux() {
        // e1000e BAR0: 128 KiB 32-bit memory at 0xfeb00000.
        let d = decode_sizing(
            SizingReads {
                lo: 0xfeb0_0000,
                lo_mask: 0xfffe_0000,
                hi: None,
            },
            IO_SPACE_LIMIT,
        )
        .unwrap();
        assert_eq!(d.size, 0x2_0000);
        assert_eq!(d.base, 0xfeb0_0000);
        assert_eq!(d.kind, BarKind::Mem32 { prefetch: false });
        // An I/O BAR of 32 bytes.
        let d = decode_sizing(
            SizingReads {
                lo: 0xc001,
                lo_mask: 0xffff_ffe1,
                hi: None,
            },
            IO_SPACE_LIMIT,
        )
        .unwrap();
        assert_eq!(d.kind, BarKind::Io);
        assert_eq!(d.size, 32);
        assert_eq!(d.base, 0xc000);
        // 64-bit prefetchable 16 KiB.
        let d = decode_sizing(
            SizingReads {
                lo: 0x0000_000c,
                lo_mask: 0xffff_c00c,
                hi: Some((0, 0xffff_ffff)),
            },
            IO_SPACE_LIMIT,
        )
        .unwrap();
        assert_eq!(d.kind, BarKind::Mem64 { prefetch: true });
        assert_eq!(d.size, 0x4000);
        // Unimplemented: all zero read-back.
        assert_eq!(decode_sizing(SizingReads::default(), IO_SPACE_LIMIT), None);
        // Device not answering: all ones.
        assert_eq!(
            decode_sizing(
                SizingReads {
                    lo: u32::MAX,
                    lo_mask: u32::MAX,
                    hi: None
                },
                IO_SPACE_LIMIT
            ),
            None
        );
        // 64-bit BAR whose high half was not read: cannot size.
        assert_eq!(
            decode_sizing(
                SizingReads {
                    lo: 4,
                    lo_mask: 0xffff_0004,
                    hi: None
                },
                IO_SPACE_LIMIT
            ),
            None
        );
        // ROM: 64 KiB, enabled.
        let r = decode_rom_sizing(0xfe00_0001, 0xffff_0001).unwrap();
        assert_eq!(r.size, 0x1_0000);
        assert!(r.enabled);
        assert_eq!(r.base, 0xfe00_0000);
        assert_eq!(decode_rom_sizing(0, 0), None);
        assert_eq!(encode_rom(0xfe00_0000, true), 0xfe00_0001);
    }

    #[test]
    fn pci_size_edge_cases() {
        assert_eq!(pci_size(0, 0xffff_0000, !0xf), 0x1_0000);
        // Already programmed with all ones and inconsistent: 0.
        assert_eq!(pci_size(0xffff_0000, 0xffff_0000, !0xf), 0);
        // All ones and consistent: the lowest bit.
        let m = !0xfu64;
        assert_eq!(pci_size(m, m, m), 0x10);
        assert_eq!(pci_size(0, 0, m), 0);
    }

    proptest! {
        /// A BAR of any power-of-two size that answers the sizing write as
        /// the spec says is decoded to exactly that size and kind, with
        /// the address it held.
        #[test]
        fn sizing_roundtrip(shift in 2u32..40, kind_sel in 0u8..6, addr_bits in any::<u64>()) {
            let kind = match kind_sel {
                0 => BarKind::Io,
                1 => BarKind::Mem32 { prefetch: false },
                2 => BarKind::Mem32 { prefetch: true },
                3 => BarKind::Mem64 { prefetch: false },
                _ => BarKind::Mem64 { prefetch: true },
            };
            let shift = match kind {
                // IO_SPACE_LIMIT is 0xffff: a 64 KiB I/O BAR cannot be sized.
                BarKind::Io => shift.min(15),
                BarKind::Mem32 { .. } => shift.clamp(4, 31),
                BarKind::Mem64 { .. } => shift.max(4),
            };
            let size = 1u64 << shift;
            let addr = (addr_bits & !(size - 1)) & if kind.is_64() { u64::MAX } else { 0xffff_ffff };
            let addr = if kind == BarKind::Io { addr & 0xffff } else { addr };
            let lo = encode_bar_low(kind, addr);
            let lo_mask = sizing_readback(kind, size);
            let hi = kind.is_64().then(|| (encode_bar_high(addr), (!(size - 1) >> 32) as u32));
            let d = decode_sizing(SizingReads { lo, lo_mask, hi }, IO_SPACE_LIMIT).unwrap();
            prop_assert_eq!(d.kind, kind);
            prop_assert_eq!(d.size, size);
            prop_assert_eq!(d.base, addr);
        }
    }
}
