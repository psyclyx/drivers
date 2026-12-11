//! The BAR sizing protocol and BAR programming over a [`PciConfig`]
//! (`probe.c`: `pci_read_bases()`, `__pci_size_bars()`, `__pci_size_rom()`,
//! `__pci_read_base()`; `setup-res.c`: `pci_std_update_resource()`).
//!
//! Decoding is disabled while BARs are written with all ones so a device
//! does not momentarily claim the whole address space (`"No printks while
//! decoding is disabled!"`); the original values are restored before
//! anything else. The arithmetic is [`crate::wire::bar`].

use hw::PciConfig;

use crate::bus::Bdf;
use crate::error::{Error, Fault, Invalid};
use crate::regs::{
    IO_SPACE_LIMIT, PCI_BASE_ADDRESS_0, PCI_COMMAND, PCI_COMMAND_DECODE_ENABLE, PCI_COMMAND_MEMORY,
    PCI_ERROR_RESPONSE, PCI_ROM_ADDRESS_MASK,
};
use crate::topology::{Bar, Resource, Rom};
use crate::wire::bar::{
    BarKind, SizingReads, decode_rom_sizing, decode_sizing, encode_bar_high, encode_bar_low,
    encode_rom,
};

/// `__pci_size_bars()`: for each of `count` dwords from `pos`, read the
/// original, write `mask`, read the size mask, restore. Returns
/// `(original, size_mask)` pairs.
fn size_dwords<C: PciConfig + ?Sized>(
    cfg: &C,
    pos: u16,
    count: u8,
    mask: u32,
    out: &mut [(u32, u32); 6],
) {
    let mut p = pos;
    for slot in out.iter_mut().take(usize::from(count)) {
        let orig = cfg.read32(p);
        cfg.write32(p, mask);
        let sz = cfg.read32(p);
        cfg.write32(p, orig);
        *slot = (orig, sz);
        p += 4;
    }
}

/// `pci_read_bases()`: size `count` standard BARs (6 for a type 0 header,
/// 2 for a bridge) and the ROM BAR at `rom` if given, with decoding
/// disabled around the writes unless `mmio_always_on` (a quirk for
/// devices whose decoding must never be turned off).
///
/// Returns the BARs (a 64-bit BAR fills its slot and marks the next
/// `UpperHalf`) and the ROM. Nothing is assigned; `addr` holds what the
/// register held, or `None` if that was zero.
pub fn read_bases<C: PciConfig + ?Sized>(
    cfg: &C,
    count: u8,
    rom: Option<u16>,
    mmio_always_on: bool,
) -> ([Bar; 6], Option<Rom>) {
    let count = count.min(6);
    let orig_cmd = cfg.read16(PCI_COMMAND);
    let decode_on = !mmio_always_on && orig_cmd & PCI_COMMAND_DECODE_ENABLE != 0;
    if decode_on {
        cfg.write16(PCI_COMMAND, orig_cmd & !PCI_COMMAND_DECODE_ENABLE);
    }
    let mut std = [(0u32, 0u32); 6];
    size_dwords(cfg, PCI_BASE_ADDRESS_0, count, u32::MAX, &mut std);
    let mut rom_pair = [(0u32, 0u32); 6];
    if let Some(r) = rom {
        size_dwords(cfg, r, 1, PCI_ROM_ADDRESS_MASK, &mut rom_pair);
    }
    if decode_on {
        cfg.write16(PCI_COMMAND, orig_cmd);
    }

    let mut bars = [Bar::Unused; 6];
    let mut i = 0usize;
    while i < usize::from(count) {
        let (lo, lo_mask) = std[i];
        // A 64-bit BAR in the last slot has no high half: Linux reads
        // `sizes[pos + 1]`, which for BAR5 is beyond the array; we treat
        // it as unsized.
        let is_64 = crate::wire::bar::decode_bar(if lo == u32::MAX { 0 } else { lo }).is_64();
        let hi = if is_64 && i + 1 < usize::from(count) {
            Some(std[i + 1])
        } else {
            None
        };
        let reads = SizingReads { lo, lo_mask, hi };
        if let Some(d) = decode_sizing(reads, IO_SPACE_LIMIT) {
            bars[i] = Bar::Res(Resource {
                kind: d.kind,
                size: d.size,
                align: d.size,
                addr: if d.base == 0 { None } else { Some(d.base) },
                fixed: false,
            });
            if d.kind.is_64() {
                bars[i + 1] = Bar::UpperHalf;
                i += 1;
            }
        } else if is_64 && hi.is_some() {
            // Unsizable 64-bit BAR still consumes two slots in Linux
            // (`__pci_read_base` returns 1 only with flags set; it returns 0
            // here, so Linux rescans the high half as a BAR: it reads as 0
            // and stays unused). Match that: leave both slots unused.
            i += 1;
        }
        i += 1;
    }
    let rom = rom.and_then(|reg| {
        let (lo, mask) = rom_pair[0];
        decode_rom_sizing(lo, mask).map(|d| Rom {
            res: Resource {
                kind: BarKind::Mem32 { prefetch: true },
                size: d.size,
                align: d.size,
                addr: if d.base == 0 { None } else { Some(d.base) },
                fixed: false,
            },
            enabled: d.enabled,
            reg,
        })
    });
    (bars, rom)
}

/// `pci_std_update_resource()` for standard BAR `index` (0..6): write
/// `addr`, read it back and compare under the kind's mask; for a 64-bit
/// BAR disable memory decoding around the two writes (unless
/// `mmio_always_on`) so a half-updated BAR never decodes. `bdf` names the
/// function in the error.
pub fn program_bar<C: PciConfig + ?Sized>(
    cfg: &C,
    bdf: Bdf,
    index: u8,
    kind: BarKind,
    addr: u64,
    mmio_always_on: bool,
) -> Result<(), Error> {
    if index >= 6 || (kind.is_64() && index == 5) {
        return Err(Invalid::BarIndex(index).into());
    }
    let reg = PCI_BASE_ADDRESS_0 + u16::from(index) * 4;
    let new = encode_bar_low(kind, addr);
    let disable = kind.is_64() && !mmio_always_on;
    let cmd = if disable {
        let c = cfg.read16(PCI_COMMAND);
        cfg.write16(PCI_COMMAND, c & !PCI_COMMAND_MEMORY);
        Some(c)
    } else {
        None
    };
    cfg.write32(reg, new);
    let check = cfg.read32(reg);
    // No BAR reads all ones (bit 0 is 0 for memory, bit 1 reserved for
    // I/O): the function left the bus, not a decode mismatch.
    let mut gone = check == PCI_ERROR_RESPONSE;
    let mut ok = (new ^ check) & kind.addr_mask() == 0;
    if kind.is_64() {
        let hi = encode_bar_high(addr);
        cfg.write32(reg + 4, hi);
        let check = cfg.read32(reg + 4);
        ok &= check == hi;
        gone |= check == PCI_ERROR_RESPONSE && hi != PCI_ERROR_RESPONSE;
    }
    if let Some(c) = cmd {
        cfg.write16(PCI_COMMAND, c);
    }
    if gone {
        Err(Error::Gone)
    } else if ok {
        Ok(())
    } else {
        Err(Fault::BarMismatch { bdf, bar: index }.into())
    }
}

/// `pci_std_update_resource()` for the ROM BAR at `reg`: Linux only
/// updates a ROM BAR that is enabled (some Matrox ROM BARs read zero when
/// disabled) or when the device's ROM overlaps another BAR
/// (`rom_bar_overlap`); callers pass `force` for the latter.
pub fn program_rom<C: PciConfig + ?Sized>(
    cfg: &C,
    bdf: Bdf,
    reg: u16,
    addr: u64,
    enable: bool,
    force: bool,
) -> Result<(), Error> {
    if !enable && !force {
        return Ok(());
    }
    let new = encode_rom(addr, enable);
    cfg.write32(reg, new);
    let check = cfg.read32(reg);
    if check == PCI_ERROR_RESPONSE {
        // Bits 10:1 are reserved: all ones is a function that left.
        Err(Error::Gone)
    } else if (new ^ check) & PCI_ROM_ADDRESS_MASK == 0 {
        Ok(())
    } else {
        Err(Fault::BarMismatch { bdf, bar: 6 }.into())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::regs::PCI_ROM_ADDRESS;
    use core::cell::Cell;
    use hw::ArrayMmio;

    /// A function with sizing behaviour: BAR writes are masked by the
    /// BAR's size, like a real device.
    struct Dev {
        regs: ArrayMmio<64>,
        sizes: [u64; 6],
        kinds: [Option<BarKind>; 6],
        rom_size: u64,
        writes: Cell<u32>,
    }
    impl PciConfig for Dev {
        fn read32(&self, off: u16) -> u32 {
            PciConfig::read32(&self.regs, off)
        }
        fn write32(&self, off: u16, v: u32) {
            self.writes.set(self.writes.get() + 1);
            if (0x10..0x28).contains(&off) {
                let i = usize::from((off - 0x10) / 4);
                // high half of a 64-bit BAR?
                if i > 0 && self.kinds[i].is_none() && self.kinds[i - 1].is_some_and(BarKind::is_64)
                {
                    let hi_mask = (!(self.sizes[i - 1] - 1) >> 32) as u32;
                    PciConfig::write32(&self.regs, off, v & hi_mask);
                    return;
                }
                if let Some(k) = self.kinds[i] {
                    let m = (!(self.sizes[i] - 1)) as u32 & k.addr_mask();
                    PciConfig::write32(&self.regs, off, (v & m) | k.low_bits());
                }
                return;
            }
            if off == PCI_ROM_ADDRESS && self.rom_size != 0 {
                let m = (!(self.rom_size - 1)) as u32 & PCI_ROM_ADDRESS_MASK;
                PciConfig::write32(&self.regs, off, (v & m) | (v & 1));
                return;
            }
            PciConfig::write32(&self.regs, off, v);
        }
    }

    fn dev() -> Dev {
        let d = Dev {
            regs: ArrayMmio::new(),
            sizes: [0x2_0000, 0, 32, 0x1000, 0, 0x1_0000_0000],
            kinds: [
                Some(BarKind::Mem32 { prefetch: false }),
                None,
                Some(BarKind::Io),
                Some(BarKind::Mem64 { prefetch: true }),
                None,
                Some(BarKind::Mem64 { prefetch: false }), // 64-bit in the last slot
            ],
            rom_size: 0x1_0000,
            writes: Cell::new(0),
        };
        // Low bits present in the registers.
        for (i, k) in d.kinds.iter().enumerate() {
            if let Some(k) = k {
                PciConfig::write32(&d.regs, 0x10 + i as u16 * 4, k.low_bits());
            }
        }
        PciConfig::write32(&d.regs, 0x10, 0xfeb0_0000);
        PciConfig::write16(&d.regs, PCI_COMMAND, 0x0007);
        d
    }

    #[test]
    fn sizes_a_type0_header() {
        let d = dev();
        let (bars, rom) = read_bases(&d, 6, Some(PCI_ROM_ADDRESS), false);
        let r0 = bars[0].resource().unwrap();
        assert_eq!(r0.size, 0x2_0000);
        assert_eq!(r0.addr, Some(0xfeb0_0000));
        assert_eq!(bars[1], Bar::Unused);
        let r2 = bars[2].resource().unwrap();
        assert_eq!(r2.kind, BarKind::Io);
        assert_eq!(r2.size, 32);
        assert_eq!(r2.addr, None);
        let r3 = bars[3].resource().unwrap();
        assert_eq!(r3.kind, BarKind::Mem64 { prefetch: true });
        assert_eq!(r3.size, 0x1000);
        assert_eq!(bars[4], Bar::UpperHalf);
        // A 64-bit BAR in slot 5 cannot be sized.
        assert_eq!(bars[5], Bar::Unused);
        let rom = rom.unwrap();
        assert_eq!(rom.res.size, 0x1_0000);
        assert!(!rom.enabled);
        assert_eq!(rom.reg, PCI_ROM_ADDRESS);
        // Decoding restored, BARs restored.
        assert_eq!(PciConfig::read16(&d, PCI_COMMAND), 0x0007);
        assert_eq!(PciConfig::read32(&d, 0x10), 0xfeb0_0000);
        assert_eq!(PciConfig::read32(&d, 0x18), 1);
        // Two command writes, two per BAR (6 + ROM).
        assert_eq!(d.writes.get(), 2 + 7 * 2);
        // With decoding off already: no command writes.
        PciConfig::write16(&d, PCI_COMMAND, 0);
        d.writes.set(0);
        let _ = read_bases(&d, 2, None, false);
        assert_eq!(d.writes.get(), 4);
        PciConfig::write16(&d, PCI_COMMAND, 3);
        d.writes.set(0);
        let _ = read_bases(&d, 1, None, true);
        assert_eq!(d.writes.get(), 2);
    }

    #[test]
    fn programs_bars() {
        let d = dev();
        let bdf = Bdf::new(0, 1, 0);
        program_bar(
            &d,
            bdf,
            0,
            BarKind::Mem32 { prefetch: false },
            0x1004_0000,
            false,
        )
        .unwrap();
        assert_eq!(PciConfig::read32(&d, 0x10), 0x1004_0000);
        // Not aligned to the size: read-back differs.
        assert_eq!(
            program_bar(
                &d,
                bdf,
                0,
                BarKind::Mem32 { prefetch: false },
                0x1001_0000,
                false
            ),
            Err(Fault::BarMismatch { bdf, bar: 0 }.into())
        );
        // 64-bit: decoding off around the two writes, then restored.
        PciConfig::write16(&d, PCI_COMMAND, 0x0007);
        program_bar(
            &d,
            bdf,
            3,
            BarKind::Mem64 { prefetch: true },
            0x1_2000_0000,
            false,
        )
        .unwrap();
        assert_eq!(PciConfig::read32(&d, 0x1c), 0x2000_000c);
        assert_eq!(PciConfig::read32(&d, 0x20), 1);
        assert_eq!(PciConfig::read16(&d, PCI_COMMAND), 0x0007);
        program_bar(&d, bdf, 2, BarKind::Io, 0xc000, false).unwrap();
        assert_eq!(PciConfig::read32(&d, 0x18), 0xc001);
        assert_eq!(
            program_bar(&d, bdf, 6, BarKind::Io, 0, false),
            Err(Error::Invalid(Invalid::BarIndex(6)))
        );
        assert_eq!(
            program_bar(&d, bdf, 5, BarKind::Mem64 { prefetch: false }, 0, false),
            Err(Error::Invalid(Invalid::BarIndex(5)))
        );
        // ROM: disabled and not forced is a no-op; enabled is written.
        program_rom(&d, bdf, PCI_ROM_ADDRESS, 0xfe00_0000, false, false).unwrap();
        assert_eq!(PciConfig::read32(&d, PCI_ROM_ADDRESS), 0);
        program_rom(&d, bdf, PCI_ROM_ADDRESS, 0xfe00_0000, true, false).unwrap();
        assert_eq!(PciConfig::read32(&d, PCI_ROM_ADDRESS), 0xfe00_0001);
        program_rom(&d, bdf, PCI_ROM_ADDRESS, 0xfe10_0000, false, true).unwrap();
        assert_eq!(PciConfig::read32(&d, PCI_ROM_ADDRESS), 0xfe10_0000);
        assert_eq!(
            program_rom(&d, bdf, PCI_ROM_ADDRESS, 0xfe00_8000, true, false),
            Err(Fault::BarMismatch { bdf, bar: 6 }.into())
        );
    }

    #[test]
    fn absent_function_sizes_nothing() {
        // All ones everywhere.
        struct Gone;
        impl PciConfig for Gone {
            fn read32(&self, _: u16) -> u32 {
                u32::MAX
            }
            fn write32(&self, _: u16, _: u32) {}
        }
        let (bars, rom) = read_bases(&Gone, 6, Some(PCI_ROM_ADDRESS), false);
        assert!(bars.iter().all(|b| *b == Bar::Unused));
        assert!(rom.is_none());
    }

    #[test]
    fn programming_a_departed_function_is_gone_not_a_mismatch() {
        // Regression (P4 removal sweep): the read-back of a BAR that
        // reads all ones was reported as `Fault::BarMismatch`.
        struct Gone;
        impl PciConfig for Gone {
            fn read32(&self, _: u16) -> u32 {
                u32::MAX
            }
            fn write32(&self, _: u16, _: u32) {}
        }
        struct HighGone<'a>(&'a Dev);
        impl PciConfig for HighGone<'_> {
            fn read32(&self, off: u16) -> u32 {
                if off == 0x20 {
                    u32::MAX
                } else {
                    self.0.read32(off)
                }
            }
            fn write32(&self, off: u16, v: u32) {
                self.0.write32(off, v);
            }
        }
        let bdf = Bdf::new(0, 1, 0);
        for kind in [
            BarKind::Mem32 { prefetch: false },
            BarKind::Io,
            BarKind::Mem64 { prefetch: true },
        ] {
            assert_eq!(
                program_bar(&Gone, bdf, 0, kind, 0xc000_0000, false),
                Err(Error::Gone)
            );
        }
        assert_eq!(
            program_rom(&Gone, bdf, PCI_ROM_ADDRESS, 0xfe00_0000, true, false),
            Err(Error::Gone)
        );
        // Gone between the two halves of a 64-bit BAR.
        let d = dev();
        assert_eq!(
            program_bar(
                &HighGone(&d),
                bdf,
                3,
                BarKind::Mem64 { prefetch: true },
                0x80_0000_0000,
                false
            ),
            Err(Error::Gone)
        );
        // A BAR genuinely placed at 0xffff_ffff_xxxx_xxxx is not gone.
        assert!(
            program_bar(
                &d,
                bdf,
                3,
                BarKind::Mem64 { prefetch: true },
                0xffff_ffff_0000_0000,
                false
            )
            .is_ok()
        );
    }
}
