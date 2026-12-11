//! PCI-to-PCI bridge programming over a [`PciConfig`]: window probing
//! (`pci_read_bridge_windows()`), window programming
//! (`pci_setup_bridge_io/mmio/mmio_pref()`), bus numbers
//! (`pci_scan_bridge_extend()`'s dword), and the secondary bus reset
//! (`pci_reset_secondary_bus()`).

use core::time::Duration;

use pure_hw::{Hal, PciConfig};

use crate::regs::{
    PCI_BRIDGE_CONTROL, PCI_BRIDGE_CTL_BUS_RESET, PCI_BRIDGE_CTL_MASTER_ABORT, PCI_IO_BASE,
    PCI_IO_BASE_UPPER16, PCI_IO_LIMIT, PCI_IO_LIMIT_UPPER16, PCI_MEMORY_BASE, PCI_MEMORY_LIMIT,
    PCI_PREF_BASE_UPPER32, PCI_PREF_LIMIT_UPPER32, PCI_PREF_MEMORY_BASE, PCI_PREF_MEMORY_LIMIT,
    PCI_PREF_RANGE_TYPE_64, PCI_PREF_RANGE_TYPE_MASK, PCI_PRIMARY_BUS, PCI_SEC_STATUS, PCI_STATUS,
    PCI_SUBORDINATE_BUS,
};
use crate::wire::Range;
use crate::wire::bridge::{
    BusNumbers, IoGranularity, IoWindowRegs, PrefWindowRegs, decode_io, decode_mem, decode_pref,
    encode_io, encode_mem, encode_pref,
};

/// What `pci_read_bridge_windows()` learns about a bridge.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Windows {
    /// `dev->io_window`: the I/O base register is writable.
    pub has_io: bool,
    /// The current I/O window, if open.
    pub io: Option<Range>,
    /// The current memory window, if open.
    pub mem: Option<Range>,
    /// `dev->pref_window`.
    pub has_pref: bool,
    /// `dev->pref_64_window`: the type nibble says 64-bit and the upper
    /// base register is writable.
    pub pref_64: bool,
    /// The current prefetchable window, if open.
    pub pref: Option<Range>,
}

/// `pci_read_bridge_windows()`: probe which windows the bridge has (an
/// I/O base of zero is written `0xe0f0` and read back; a prefetchable
/// base of zero is written `0xffe0fff0`; a 64-bit upper base is written
/// all ones) and read the ranges firmware left. `io_gran` is the I/O
/// granularity (`K1` only for bridges with the Intel quirk);
/// `no_prefetch` is the DECchip 21050 errata (skip prefetch entirely).
pub fn read_windows<C: PciConfig + ?Sized>(
    cfg: &C,
    io_gran: IoGranularity,
    no_prefetch: bool,
) -> Windows {
    let mut io = cfg.read16(PCI_IO_BASE);
    if io == 0 {
        cfg.write16(PCI_IO_BASE, 0xe0f0);
        io = cfg.read16(PCI_IO_BASE);
        cfg.write16(PCI_IO_BASE, 0);
    }
    let has_io = io != 0;
    let io_range = if has_io {
        decode_io(
            IoWindowRegs {
                base_lo: cfg.read8(PCI_IO_BASE),
                limit_lo: cfg.read8(PCI_IO_LIMIT),
                base_hi: cfg.read16(PCI_IO_BASE_UPPER16),
                limit_hi: cfg.read16(PCI_IO_LIMIT_UPPER16),
            },
            io_gran,
        )
    } else {
        None
    };
    let mem = decode_mem(cfg.read16(PCI_MEMORY_BASE), cfg.read16(PCI_MEMORY_LIMIT));
    let mut w = Windows {
        has_io,
        io: io_range,
        mem,
        has_pref: false,
        pref_64: false,
        pref: None,
    };
    if no_prefetch {
        return w;
    }
    let mut pmem = cfg.read32(PCI_PREF_MEMORY_BASE);
    if pmem == 0 {
        cfg.write32(PCI_PREF_MEMORY_BASE, 0xffe0_fff0);
        pmem = cfg.read32(PCI_PREF_MEMORY_BASE);
        cfg.write32(PCI_PREF_MEMORY_BASE, 0);
    }
    if pmem == 0 {
        return w;
    }
    w.has_pref = true;
    if (pmem as u16) & PCI_PREF_RANGE_TYPE_MASK == PCI_PREF_RANGE_TYPE_64 {
        let saved = cfg.read32(PCI_PREF_BASE_UPPER32);
        cfg.write32(PCI_PREF_BASE_UPPER32, u32::MAX);
        let tmp = cfg.read32(PCI_PREF_BASE_UPPER32);
        cfg.write32(PCI_PREF_BASE_UPPER32, saved);
        w.pref_64 = tmp != 0;
    }
    w.pref = decode_pref(PrefWindowRegs {
        base_lo: cfg.read16(PCI_PREF_MEMORY_BASE),
        limit_lo: cfg.read16(PCI_PREF_MEMORY_LIMIT),
        base_hi: cfg.read32(PCI_PREF_BASE_UPPER32),
        limit_hi: cfg.read32(PCI_PREF_LIMIT_UPPER32),
    })
    .map(|(r, _)| r);
    w
}

/// `pci_setup_bridge_io()`: program (or close, with `None`) the I/O
/// window. The upper-16 register is written `0x0000ffff` first to
/// disable the range while the base/limit word changes.
pub fn program_io<C: PciConfig + ?Sized>(cfg: &C, window: Option<Range>, gran: IoGranularity) {
    let (l, upper) = encode_io(window, gran);
    // Preserve the read-only type nibbles.
    let cur = cfg.read16(PCI_IO_BASE);
    let l = l | (cur & 0x0f0f);
    cfg.write32(PCI_IO_BASE_UPPER16, 0x0000_ffff);
    cfg.write16(PCI_IO_BASE, l);
    cfg.write32(PCI_IO_BASE_UPPER16, upper);
}

/// `pci_setup_bridge_mmio()`.
pub fn program_mem<C: PciConfig + ?Sized>(cfg: &C, window: Option<Range>) {
    cfg.write32(PCI_MEMORY_BASE, encode_mem(window));
}

/// `pci_setup_bridge_mmio_pref()`: the upper limit is cleared first
/// (temporarily disabling the range), then base/limit, then both upper
/// halves.
pub fn program_pref<C: PciConfig + ?Sized>(cfg: &C, window: Option<Range>, is_64: bool) {
    let (l, bu, lu) = encode_pref(window, is_64);
    cfg.write32(PCI_PREF_LIMIT_UPPER32, 0);
    cfg.write32(PCI_PREF_MEMORY_BASE, l);
    cfg.write32(PCI_PREF_BASE_UPPER32, bu);
    cfg.write32(PCI_PREF_LIMIT_UPPER32, lu);
}

/// Read the bus-number dword.
pub fn bus_numbers<C: PciConfig + ?Sized>(cfg: &C) -> BusNumbers {
    BusNumbers::decode(cfg.read32(PCI_PRIMARY_BUS))
}

/// Write all three bus numbers (and the latency timer) with one dword
/// write, as `pci_scan_bridge_extend()` does.
pub fn set_bus_numbers<C: PciConfig + ?Sized>(cfg: &C, b: BusNumbers) {
    cfg.write32(PCI_PRIMARY_BUS, b.encode());
}

/// `pci_write_config_byte(dev, PCI_SUBORDINATE_BUS, max)`: fix the
/// subordinate once the buses behind are known.
pub fn set_subordinate<C: PciConfig + ?Sized>(cfg: &C, max: u8) {
    cfg.write8(PCI_SUBORDINATE_BUS, max);
}

/// `pci_scan_bridge_extend()`'s "temporarily disable forwarding of
/// configuration cycles": zero the three bus numbers, keeping the latency
/// timer.
pub fn disable_forwarding<C: PciConfig + ?Sized>(cfg: &C) {
    let cur = cfg.read32(PCI_PRIMARY_BUS);
    cfg.write32(
        PCI_PRIMARY_BUS,
        cur & crate::regs::PCI_SEC_LATENCY_TIMER_MASK,
    );
}

/// Clear the RW1C error bits of `PCI_STATUS` and `PCI_SEC_STATUS` (the
/// `0xffff` writes in `pci_scan_bridge_extend()`).
pub fn clear_errors<C: PciConfig + ?Sized>(cfg: &C) {
    cfg.write16(PCI_STATUS, 0xffff);
    cfg.write16(PCI_SEC_STATUS, 0xffff);
}

/// Disable `PCI_BRIDGE_CTL_MASTER_ABORT` while probing behind the bridge
/// ("to avoid reporting of bus errors in some architectures"); returns the
/// original control word for [`restore_control`].
pub fn disable_master_abort<C: PciConfig + ?Sized>(cfg: &C) -> u16 {
    let bctl = cfg.read16(PCI_BRIDGE_CONTROL);
    cfg.write16(PCI_BRIDGE_CONTROL, bctl & !PCI_BRIDGE_CTL_MASTER_ABORT);
    bctl
}

/// Write back a saved `PCI_BRIDGE_CONTROL`.
pub fn restore_control<C: PciConfig + ?Sized>(cfg: &C, bctl: u16) {
    cfg.write16(PCI_BRIDGE_CONTROL, bctl);
}

/// `pci_reset_secondary_bus()`: assert `PCI_BRIDGE_CTL_BUS_RESET`, hold
/// it `trst` ("PCI spec v3.0 7.6.4.2 requires minimum Trst of 1ms.
/// Double this to 2ms"), release. The caller then waits for the secondary
/// bus (`pci_bridge_wait_for_secondary_bus()`, see
/// [`crate::device::Device::wait_for_secondary_bus`]).
pub async fn reset_secondary_bus<H: Hal + ?Sized, C: PciConfig + ?Sized>(
    hal: &H,
    cfg: &C,
    trst: Duration,
) {
    let ctrl = cfg.read16(PCI_BRIDGE_CONTROL);
    cfg.write16(PCI_BRIDGE_CONTROL, ctrl | PCI_BRIDGE_CTL_BUS_RESET);
    hal.sleep(trst).await;
    cfg.write16(PCI_BRIDGE_CONTROL, ctrl & !PCI_BRIDGE_CTL_BUS_RESET);
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::cell::Cell;
    use pure_hw::ArrayMmio;

    /// A bridge whose window registers behave: the type nibbles are
    /// read-only, I/O base writable above the nibble, prefetch 64-bit.
    struct Br {
        regs: ArrayMmio<64>,
        has_io: bool,
        has_pref: bool,
        pref_64: bool,
        writes: Cell<u32>,
    }
    impl PciConfig for Br {
        fn read32(&self, off: u16) -> u32 {
            PciConfig::read32(&self.regs, off)
        }
        fn write32(&self, off: u16, v: u32) {
            self.writes.set(self.writes.get() + 1);
            let v = match off {
                PCI_IO_BASE => {
                    // bytes: io_base, io_limit, sec_status(w1c, keep 0)
                    let io = if self.has_io { v & 0x0000_f0f0 } else { 0 };
                    io | (if self.has_io { 0x0101 } else { 0 })
                }
                PCI_MEMORY_BASE => v & 0xfff0_fff0,
                PCI_PREF_MEMORY_BASE => {
                    if self.has_pref {
                        (v & 0xfff0_fff0) | if self.pref_64 { 0x0001_0001 } else { 0 }
                    } else {
                        0
                    }
                }
                PCI_PREF_BASE_UPPER32 | PCI_PREF_LIMIT_UPPER32 => {
                    if self.pref_64 {
                        v
                    } else {
                        0
                    }
                }
                _ => v,
            };
            PciConfig::write32(&self.regs, off, v);
        }
    }
    fn br(has_io: bool, has_pref: bool, pref_64: bool) -> Br {
        let b = Br {
            regs: ArrayMmio::new(),
            has_io,
            has_pref,
            pref_64,
            writes: Cell::new(0),
        };
        if has_io {
            PciConfig::write32(&b.regs, PCI_IO_BASE, 0x0101);
        }
        if has_pref && pref_64 {
            PciConfig::write32(&b.regs, PCI_PREF_MEMORY_BASE, 0x0001_0001);
        }
        b
    }

    #[test]
    fn probes_windows() {
        let b = br(true, true, true);
        let w = read_windows(&b, IoGranularity::K4, false);
        assert!(w.has_io && w.has_pref && w.pref_64);
        // Base 0x01, limit 0x01: base <= limit, an open window at 0 of 4 KiB.
        assert_eq!(w.io, Some(Range::new(0, 0xfff)));
        // Memory base 0 limit 0: open 1 MiB at 0.
        assert_eq!(w.mem, Some(Range::new(0, 0xfffff)));
        assert_eq!(w.pref, Some(Range::new(0, 0xfffff)));
        // Probe writes are restored.
        assert_eq!(PciConfig::read32(&b, PCI_PREF_BASE_UPPER32), 0);
        // No I/O, 32-bit prefetch.
        let b = br(false, true, false);
        let w = read_windows(&b, IoGranularity::K4, false);
        assert!(!w.has_io && w.has_pref && !w.pref_64);
        assert_eq!(w.io, None);
        // No prefetch at all.
        let b = br(false, false, false);
        let w = read_windows(&b, IoGranularity::K4, false);
        assert!(!w.has_pref);
        // DEC 21050 skips the prefetch probe.
        let b = br(true, true, true);
        let w = read_windows(&b, IoGranularity::K4, true);
        assert!(!w.has_pref);
        // Firmware-closed windows read None.
        let b = br(true, true, true);
        program_io(&b, None, IoGranularity::K4);
        program_mem(&b, None);
        program_pref(&b, None, true);
        let w = read_windows(&b, IoGranularity::K4, false);
        assert_eq!((w.io, w.mem, w.pref), (None, None, None));
        assert!(w.has_io && w.has_pref && w.pref_64);
    }

    #[test]
    fn programs_windows_in_linux_order() {
        let b = br(true, true, true);
        b.writes.set(0);
        program_io(&b, Some(Range::new(0x1000, 0x2fff)), IoGranularity::K4);
        // Type nibble preserved, base 0x10 limit 0x20.
        assert_eq!(PciConfig::read16(&b, PCI_IO_BASE), 0x2111);
        assert_eq!(PciConfig::read32(&b, PCI_IO_BASE_UPPER16), 0);
        program_mem(&b, Some(Range::new(0x1010_0000, 0x101f_ffff)));
        assert_eq!(PciConfig::read32(&b, PCI_MEMORY_BASE), 0x1010_1010);
        program_pref(&b, Some(Range::new(0x1_0000_0000, 0x1_00ff_ffff)), true);
        assert_eq!(PciConfig::read32(&b, PCI_PREF_MEMORY_BASE), 0x00f1_0001);
        assert_eq!(PciConfig::read32(&b, PCI_PREF_BASE_UPPER32), 1);
        assert_eq!(PciConfig::read32(&b, PCI_PREF_LIMIT_UPPER32), 1);
        let w = read_windows(&b, IoGranularity::K4, false);
        assert_eq!(w.io, Some(Range::new(0x1000, 0x2fff)));
        assert_eq!(w.mem, Some(Range::new(0x1010_0000, 0x101f_ffff)));
        assert_eq!(w.pref, Some(Range::new(0x1_0000_0000, 0x1_00ff_ffff)));
        set_bus_numbers(
            &b,
            BusNumbers {
                primary: 0,
                secondary: 1,
                subordinate: 0xff,
                sec_latency: 0,
            },
        );
        assert_eq!(bus_numbers(&b).subordinate, 0xff);
        set_subordinate(&b, 3);
        assert_eq!(bus_numbers(&b).subordinate, 3);
        disable_forwarding(&b);
        assert_eq!(bus_numbers(&b), BusNumbers::default());
        let bctl = disable_master_abort(&b);
        assert_eq!(
            PciConfig::read16(&b, PCI_BRIDGE_CONTROL) & PCI_BRIDGE_CTL_MASTER_ABORT,
            0
        );
        restore_control(&b, bctl | 0x20);
        assert_eq!(PciConfig::read16(&b, PCI_BRIDGE_CONTROL), 0x20);
        clear_errors(&b);
    }

    #[test]
    fn secondary_bus_reset_pulses() {
        use pure_hw::dma::HostDma;
        use pure_hw::hal::{NopHal, block_on};
        let b = br(true, false, false);
        let hal = NopHal::<ArrayMmio<1>, HostDma<[u8; 4]>>::new();
        PciConfig::write16(&b, PCI_BRIDGE_CONTROL, 0x0003);
        block_on(
            reset_secondary_bus(&hal, &b, Duration::from_millis(2)),
            || {},
        );
        assert_eq!(PciConfig::read16(&b, PCI_BRIDGE_CONTROL), 0x0003);
    }
}
