//! Type 1 header windows and bus numbers: the encodings a PCI-to-PCI
//! bridge keeps its forwarding ranges in (PCI-to-PCI Bridge spec 1.2
//! §3.2.5; Linux `pci_read_bridge_io/mmio/mmio_pref()`,
//! `pci_setup_bridge_io/mmio/mmio_pref()`).
//!
//! Memory windows are 1 MiB granular: the 16-bit base/limit registers hold
//! address bits 31:20 in their top twelve bits, and the limit names the
//! *last* 1 MiB block (so a limit below its base means "closed"). I/O
//! windows are 4 KiB (or 1 KiB on Intel bridges) granular in 8-bit
//! registers with address bits 15:12 (or 15:10), plus 16 upper bits when
//! the type nibble says 32-bit. The prefetchable window adds two 32-bit
//! upper registers when its type nibble says 64-bit.

use super::Range;
use crate::regs::{
    PCI_IO_1K_RANGE_MASK, PCI_IO_RANGE_MASK, PCI_IO_RANGE_TYPE_32, PCI_IO_RANGE_TYPE_MASK,
    PCI_MEMORY_RANGE_MASK, PCI_PREF_RANGE_MASK, PCI_PREF_RANGE_TYPE_64, PCI_PREF_RANGE_TYPE_MASK,
    PCI_PRIMARY_BUS_MASK, PCI_SEC_LATENCY_TIMER_MASK, PCI_SECONDARY_BUS_MASK,
    PCI_SUBORDINATE_BUS_MASK,
};

/// The dword at `PCI_PRIMARY_BUS`: primary, secondary, subordinate bus
/// and the secondary latency timer.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct BusNumbers {
    /// `PCI_PRIMARY_BUS`.
    pub primary: u8,
    /// `PCI_SECONDARY_BUS`.
    pub secondary: u8,
    /// `PCI_SUBORDINATE_BUS`.
    pub subordinate: u8,
    /// `PCI_SEC_LATENCY_TIMER`.
    pub sec_latency: u8,
}

impl BusNumbers {
    /// Decode the dword.
    #[inline]
    #[must_use]
    pub const fn decode(dword: u32) -> Self {
        Self {
            primary: (dword & PCI_PRIMARY_BUS_MASK) as u8,
            secondary: ((dword & PCI_SECONDARY_BUS_MASK) >> 8) as u8,
            subordinate: ((dword & PCI_SUBORDINATE_BUS_MASK) >> 16) as u8,
            sec_latency: ((dword & PCI_SEC_LATENCY_TIMER_MASK) >> 24) as u8,
        }
    }
    /// Encode the dword ("we need to blast all three values with a single
    /// write", `pci_scan_bridge_extend()`).
    #[inline]
    #[must_use]
    pub const fn encode(self) -> u32 {
        (self.primary as u32)
            | ((self.secondary as u32) << 8)
            | ((self.subordinate as u32) << 16)
            | ((self.sec_latency as u32) << 24)
    }
    /// `pci_scan_bridge_extend()`'s "is setup sensible" test for a bridge
    /// on bus `bus`: primary names this bus, secondary is beyond it and
    /// not beyond the subordinate.
    #[inline]
    #[must_use]
    pub const fn is_sane(self, bus: u8) -> bool {
        self.primary == bus && self.secondary > bus && self.secondary <= self.subordinate
    }
    /// Does the dword describe a configured bridge (firmware left
    /// secondary or subordinate non-zero)?
    #[inline]
    #[must_use]
    pub const fn is_configured(self) -> bool {
        self.secondary != 0 || self.subordinate != 0
    }
}

/// Granularity of a bridge's I/O window.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum IoGranularity {
    /// 4 KiB, the standard (`PCI_IO_RANGE_MASK`).
    K4,
    /// 1 KiB, the Intel extension (`PCI_IO_1K_RANGE_MASK`, `io_window_1k`).
    K1,
}

impl IoGranularity {
    /// The register mask (`io_mask` in `pci_read_bridge_io()`).
    #[inline]
    #[must_use]
    pub const fn mask(self) -> u8 {
        match self {
            IoGranularity::K4 => PCI_IO_RANGE_MASK,
            IoGranularity::K1 => PCI_IO_1K_RANGE_MASK,
        }
    }
    /// Bytes per step.
    #[inline]
    #[must_use]
    pub const fn bytes(self) -> u64 {
        match self {
            IoGranularity::K4 => 0x1000,
            IoGranularity::K1 => 0x400,
        }
    }
}

/// The four I/O window registers of a type 1 header.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct IoWindowRegs {
    /// `PCI_IO_BASE`.
    pub base_lo: u8,
    /// `PCI_IO_LIMIT`.
    pub limit_lo: u8,
    /// `PCI_IO_BASE_UPPER16`.
    pub base_hi: u16,
    /// `PCI_IO_LIMIT_UPPER16`.
    pub limit_hi: u16,
}

/// `pci_read_bridge_io()`: the I/O range a bridge forwards, or `None`
/// when the window is closed (`base > limit`). The upper 16 bits count
/// only when the type nibble says `PCI_IO_RANGE_TYPE_32`.
#[must_use]
pub const fn decode_io(regs: IoWindowRegs, gran: IoGranularity) -> Option<Range> {
    let mask = gran.mask();
    let mut base = ((regs.base_lo & mask) as u64) << 8;
    let mut limit = ((regs.limit_lo & mask) as u64) << 8;
    if regs.base_lo & PCI_IO_RANGE_TYPE_MASK == PCI_IO_RANGE_TYPE_32 {
        base |= (regs.base_hi as u64) << 16;
        limit |= (regs.limit_hi as u64) << 16;
    }
    if base <= limit {
        Some(Range::new(base, limit + gran.bytes() - 1))
    } else {
        None
    }
}

/// What `pci_setup_bridge_io()` writes: the 16-bit base/limit word and the
/// upper-16 dword (`io_upper16`). `None` closes the window
/// (`l = 0x00f0`, upper zero). The type nibble is read-only and must be
/// preserved from the register by the writer; this returns the address
/// bits only.
#[must_use]
pub const fn encode_io(window: Option<Range>, gran: IoGranularity) -> (u16, u32) {
    match window {
        Some(r) => {
            let mask = gran.mask();
            let base_lo = ((r.start >> 8) as u8) & mask;
            let limit_lo = ((r.end >> 8) as u8) & mask;
            let l = ((limit_lo as u16) << 8) | base_lo as u16;
            let upper = ((r.end as u32) & 0xffff_0000) | ((r.start >> 16) as u32 & 0xffff);
            (l, upper)
        }
        None => (0x00f0, 0),
    }
}

/// `pci_read_bridge_mmio()`: the non-prefetchable memory range, or `None`
/// when closed.
#[must_use]
pub const fn decode_mem(base_lo: u16, limit_lo: u16) -> Option<Range> {
    let base = ((base_lo & PCI_MEMORY_RANGE_MASK) as u64) << 16;
    let limit = ((limit_lo & PCI_MEMORY_RANGE_MASK) as u64) << 16;
    if base <= limit {
        Some(Range::new(base, limit + 0xfffff))
    } else {
        None
    }
}

/// `pci_setup_bridge_mmio()`: the dword written at `PCI_MEMORY_BASE`
/// (base in the low word, limit in the high). `None` closes the window
/// (`0x0000fff0`).
#[must_use]
pub const fn encode_mem(window: Option<Range>) -> u32 {
    match window {
        Some(r) => (((r.start >> 16) as u32) & 0xfff0) | ((r.end as u32) & 0xfff0_0000),
        None => 0x0000_fff0,
    }
}

/// The prefetchable window's registers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct PrefWindowRegs {
    /// `PCI_PREF_MEMORY_BASE`.
    pub base_lo: u16,
    /// `PCI_PREF_MEMORY_LIMIT`.
    pub limit_lo: u16,
    /// `PCI_PREF_BASE_UPPER32`.
    pub base_hi: u32,
    /// `PCI_PREF_LIMIT_UPPER32`.
    pub limit_hi: u32,
}

/// `pci_read_bridge_mmio_pref()`: the prefetchable range and whether the
/// window is 64-bit, or `None` when closed. The upper 32 bits count only
/// for a 64-bit window and only when `base_hi <= limit_hi` (some firmware
/// leaves them inverted; Linux then assumes they are unused).
#[must_use]
pub const fn decode_pref(regs: PrefWindowRegs) -> Option<(Range, bool)> {
    let is_64 = regs.base_lo & PCI_PREF_RANGE_TYPE_MASK == PCI_PREF_RANGE_TYPE_64;
    let mut base = ((regs.base_lo & PCI_PREF_RANGE_MASK) as u64) << 16;
    let mut limit = ((regs.limit_lo & PCI_PREF_RANGE_MASK) as u64) << 16;
    if is_64 && regs.base_hi <= regs.limit_hi {
        base |= (regs.base_hi as u64) << 32;
        limit |= (regs.limit_hi as u64) << 32;
    }
    if base <= limit {
        Some((Range::new(base, limit + 0xfffff), is_64))
    } else {
        None
    }
}

/// `pci_setup_bridge_mmio_pref()`: `(l, bu, lu)` for `PCI_PREF_MEMORY_BASE`,
/// `PCI_PREF_BASE_UPPER32`, `PCI_PREF_LIMIT_UPPER32`. The upper halves
/// are only non-zero for a 64-bit window; `None` closes it.
#[must_use]
pub const fn encode_pref(window: Option<Range>, is_64: bool) -> (u32, u32, u32) {
    match window {
        Some(r) => {
            let l = (((r.start >> 16) as u32) & 0xfff0) | ((r.end as u32) & 0xfff0_0000);
            if is_64 {
                (l, (r.start >> 32) as u32, (r.end >> 32) as u32)
            } else {
                (l, 0, 0)
            }
        }
        None => (0x0000_fff0, 0, 0),
    }
}

/// Is `r` a legal memory window: 1 MiB aligned start, ending on a 1 MiB
/// boundary minus one, and (for a 32-bit window) below 4 GiB?
#[inline]
#[must_use]
pub const fn mem_window_valid(r: Range, is_64: bool) -> bool {
    !r.is_empty()
        && r.start.trailing_zeros() >= 20
        && r.end & 0xfffff == 0xfffff
        && (is_64 || r.end < 1 << 32)
}

/// Is `r` a legal I/O window at granularity `gran`: aligned, ending on a
/// boundary, below 64 KiB (32-bit I/O windows) or 4 GiB?
#[inline]
#[must_use]
pub const fn io_window_valid(r: Range, gran: IoGranularity) -> bool {
    let g = gran.bytes();
    !r.is_empty() && r.start.is_multiple_of(g) && (r.end + 1).is_multiple_of(g) && r.end < 1 << 32
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn bus_numbers() {
        let b = BusNumbers::decode(0x0003_0201);
        assert_eq!(
            b,
            BusNumbers {
                primary: 1,
                secondary: 2,
                subordinate: 3,
                sec_latency: 0
            }
        );
        assert!(b.is_sane(1));
        assert!(!b.is_sane(2));
        assert!(b.is_configured());
        assert!(!BusNumbers::default().is_configured());
        assert_eq!(b.encode(), 0x0003_0201);
    }

    #[test]
    fn closed_windows() {
        assert_eq!(encode_mem(None), 0x0000_fff0);
        assert_eq!(decode_mem(0xfff0, 0x0000), None);
        assert_eq!(encode_pref(None, true), (0x0000_fff0, 0, 0));
        assert_eq!(encode_io(None, IoGranularity::K4), (0x00f0, 0));
        assert_eq!(
            decode_io(
                IoWindowRegs {
                    base_lo: 0xf0,
                    limit_lo: 0,
                    ..Default::default()
                },
                IoGranularity::K4
            ),
            None
        );
        // Inverted upper halves are ignored.
        let r = PrefWindowRegs {
            base_lo: 0x0001,
            limit_lo: 0x0ff1,
            base_hi: 5,
            limit_hi: 1,
        };
        assert_eq!(decode_pref(r), Some((Range::new(0, 0x0fff_ffff), true)));
    }

    #[test]
    fn linux_examples() {
        // A bridge window [0x10100000-0x101fffff].
        let l = encode_mem(Some(Range::new(0x1010_0000, 0x101f_ffff)));
        assert_eq!(l, 0x1010_1010);
        assert_eq!(
            decode_mem(l as u16, (l >> 16) as u16),
            Some(Range::new(0x1010_0000, 0x101f_ffff))
        );
        // I/O [0x1000-0x1fff], 4 KiB granular, 16-bit addressing.
        let (l, up) = encode_io(Some(Range::new(0x1000, 0x1fff)), IoGranularity::K4);
        assert_eq!(l, 0x1010);
        assert_eq!(up, 0);
        // 1 KiB granular [0x1400-0x17ff].
        let (l, _) = encode_io(Some(Range::new(0x1400, 0x17ff)), IoGranularity::K1);
        assert_eq!(l, 0x1414);
        assert!(mem_window_valid(
            Range::new(0x1010_0000, 0x101f_ffff),
            false
        ));
        assert!(!mem_window_valid(
            Range::new(0x1010_0000, 0x101f_fffe),
            false
        ));
        assert!(!mem_window_valid(
            Range::new(0x1_0000_0000, 0x1_000f_ffff),
            false
        ));
        assert!(mem_window_valid(
            Range::new(0x1_0000_0000, 0x1_000f_ffff),
            true
        ));
        assert!(io_window_valid(
            Range::new(0x1000, 0x1fff),
            IoGranularity::K4
        ));
        assert!(!io_window_valid(
            Range::new(0x1400, 0x17ff),
            IoGranularity::K4
        ));
        assert!(io_window_valid(
            Range::new(0x1400, 0x17ff),
            IoGranularity::K1
        ));
    }

    proptest! {
        #[test]
        fn mem_roundtrip((start_mb, len_mb) in (0u64..4096).prop_flat_map(|s| (Just(s), 1..=4096 - s))) {
            let r = Range::new(start_mb << 20, ((start_mb + len_mb) << 20) - 1);
            let l = encode_mem(Some(r));
            prop_assert_eq!(decode_mem(l as u16, (l >> 16) as u16), Some(r));
        }

        #[test]
        fn pref64_roundtrip(start_mb in 0u64..(1 << 20), len_mb in 1u64..(1 << 20)) {
            let r = Range::new(start_mb << 20, ((start_mb + len_mb) << 20) - 1);
            let (l, bu, lu) = encode_pref(Some(r), true);
            let regs = PrefWindowRegs {
                base_lo: (l as u16) | PCI_PREF_RANGE_TYPE_64,
                limit_lo: ((l >> 16) as u16) | PCI_PREF_RANGE_TYPE_64,
                base_hi: bu,
                limit_hi: lu,
            };
            prop_assert_eq!(decode_pref(regs), Some((r, true)));
        }

        #[test]
        // With 1 KiB granularity bits 3:2 of the base byte are address
        // bits that alias the type nibble, so Linux (and decode_io) only
        // trust the upper half when they read TYPE_32: K1 windows stay in
        // the 16-bit space, where P64H2-class bridges live.
        fn io_roundtrip((k1, start_k, len_k) in any::<bool>().prop_flat_map(|k1| {
            let units: u64 = if k1 { 1 << 6 } else { 1 << 20 };
            (Just(k1), 0..units).prop_flat_map(move |(k1, s)| (Just(k1), Just(s), 1..=units - s))
        })) {
            let gran = if k1 { IoGranularity::K1 } else { IoGranularity::K4 };
            let g = gran.bytes();
            let r = Range::new(start_k * g, (start_k + len_k) * g - 1);
            let (l, up) = encode_io(Some(r), gran);
            let regs = IoWindowRegs {
                base_lo: (l as u8) | PCI_IO_RANGE_TYPE_32,
                limit_lo: ((l >> 8) as u8) | PCI_IO_RANGE_TYPE_32,
                base_hi: up as u16,
                limit_hi: (up >> 16) as u16,
            };
            prop_assert_eq!(decode_io(regs, gran), Some(r));
        }

        #[test]
        fn bus_numbers_roundtrip(d in any::<u32>()) {
            prop_assert_eq!(BusNumbers::decode(d).encode(), d);
        }
    }
}
