//! Property tests: reads and writes against the model's memory, the
//! operation table against an independent listing of Linux's, and the
//! partition rule against a direct model.

mod common;

use common::*;
use intel_spi::wire::desc::{Access, Layout, ProtectedRange, Region, partition};
use intel_spi::wire::ops::{ERASE_64K_OPS, GENERIC_OPS, match_op};
use intel_spi::wire::{Dir, MemOp};
use intel_spi_model::ModelConfig;
use proptest::prelude::*;

fn pattern(n: usize) -> Vec<u8> {
    (0..n).map(|i| (i * 7 + (i >> 8)) as u8).collect()
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(48))]

    /// Any read inside the BIOS region returns the flash's bytes, split
    /// into 64-byte / 4 KiB cycles however it falls.
    #[test]
    fn reads_return_the_flash(off in 0u64..0x3_0000, len in 1usize..5000) {
        let (sim, mut spi, pci) = world(ModelConfig::cnl());
        let img = pattern(0x4_0000);
        sim.with_device(|d, _| {
            d.chip_mut().mem_mut()[BIOS as usize..BIOS as usize + img.len()].copy_from_slice(&img);
        });
        bring_up(&sim, &mut spi, &pci);
        let mut buf = vec![0u8; len];
        sim.run(spi.read(&sim, BIOS + off, &mut buf)).unwrap();
        prop_assert_eq!(&buf[..], &img[off as usize..off as usize + len]);
        let cycles = sim.with_device(|d, _| d.stats().hw_cycles);
        prop_assert!(cycles >= len.div_ceil(64) as u64);
    }

    /// Writes only clear bits: after an erase, a sequence of writes
    /// leaves the AND of everything written, like a NOR array.
    #[test]
    fn writes_program_like_nor(writes in proptest::collection::vec((0u64..0x2000, any::<u8>(), 1usize..300), 1..6)) {
        let (sim, mut spi, pci) = world(ModelConfig::cnl());
        bring_up(&sim, &mut spi, &pci);
        sim.run(spi.erase(&sim, BIOS, 0x3000)).unwrap();
        let mut shadow = vec![0xffu8; 0x3000];
        for (off, v, n) in writes {
            let data: Vec<u8> = (0..n).map(|i| v.rotate_left(i as u32)).collect();
            sim.run(spi.write(&sim, BIOS + off, &data)).unwrap();
            for (i, b) in data.iter().enumerate() {
                shadow[off as usize + i] &= b;
            }
        }
        let mut back = vec![0u8; 0x3000];
        sim.run(spi.read(&sim, BIOS, &mut back)).unwrap();
        prop_assert_eq!(back, shadow);
    }

    /// The table accepts exactly Linux's list: RDID/RDSR (no address, in),
    /// WRSR (no address, out), RDSFDP (3 bytes, in), READ/READ_FAST (3 or
    /// 4 bytes) and their 4-byte forms (4 bytes) at data width 1, 2 or 4,
    /// PP (3 or 4) and PP_4B (4), WREN/WRDI, the 4 KiB erases, and with
    /// the 64 KiB cycle the SE erases; all single-wire opcode, no DTR.
    #[test]
    fn the_table_is_linuxs(opcode in prop_oneof![
            Just(0x9fu8), Just(0x05), Just(0x01), Just(0x5a), Just(0x03), Just(0x0b),
            Just(0x13), Just(0x0c), Just(0x02), Just(0x12), Just(0x06), Just(0x04),
            Just(0x20), Just(0x21), Just(0xd8), Just(0xdc), any::<u8>()],
        addr in 0u8..5, d in 0u8..3, width in prop_oneof![Just(1u8), Just(2), Just(4), Just(8)],
        cmd in prop_oneof![Just(1u8), Just(2)], dtr in any::<bool>(), e64 in any::<bool>())
    {
        let dir = [Dir::None, Dir::In, Dir::Out][d as usize];
        let op = MemOp { opcode, cmd_buswidth: cmd, addr_nbytes: addr, dir, data_buswidth: width, dtr };
        let w124 = matches!(width, 1 | 2 | 4);
        let ok = cmd == 1 && !dtr && match (opcode, addr, dir) {
            // Register commands and page programs: single-wire data.
            (0x9f | 0x05, 0, Dir::In)
            | (0x01, 0, Dir::Out)
            | (0x5a, 3, Dir::In)
            | (0x02, 3 | 4, Dir::Out)
            | (0x12, 4, Dir::Out) => width == 1,
            // Reads: 1, 2 or 4 data wires.
            (0x03 | 0x0b, 3 | 4, Dir::In) | (0x13 | 0x0c, 4, Dir::In) => w124,
            // WREN, WRDI, 4 KiB erases.
            (0x06 | 0x04, 0, Dir::None) | (0x20, 3 | 4, Dir::None) | (0x21, 4, Dir::None) => true,
            (0xd8, 3 | 4, Dir::None) | (0xdc, 4, Dir::None) => e64,
            _ => false,
        };
        let table = if e64 { ERASE_64K_OPS } else { GENERIC_OPS };
        prop_assert_eq!(match_op(table, &op).is_some(), ok, "{:?}", op);
    }

    /// The partition is the descriptor block up to the furthest region
    /// end, read-only exactly when writes are off or a protected range
    /// lies inside a region (unless told to ignore it).
    #[test]
    fn partition_rule(
        regions in proptest::collection::vec((0u32..0x1000, 0u32..0x1000), 1..6),
        prs in proptest::collection::vec((0u32..0x1000, 0u32..0x1000, any::<bool>(), any::<bool>()), 0..5),
        writeable in any::<bool>(), ignore in any::<bool>(),
    ) {
        let mut l = Layout {
            regions: [Region { base: 0x7fff, limit: 0 }; 12],
            nregions: 5,
            prs: [ProtectedRange { base: 0, limit: 0, write: false, read: false }; 5],
            pr_num: 5,
            access: Access { read: 0xff, write: 0xff },
        };
        for (i, &(b, lim)) in regions.iter().enumerate().take(5) {
            l.regions[i] = Region { base: b, limit: lim };
        }
        for (i, &(b, lim, w, r)) in prs.iter().enumerate() {
            l.prs[i] = ProtectedRange { base: b, limit: lim, write: w, read: r };
        }
        let used: Vec<_> = l.regions[1..5].iter().filter(|r| r.base < r.limit).collect();
        let size = used.iter().map(|r| (u64::from(r.limit) + 1) * 4096).max().unwrap_or(0).max(4096);
        let protected = used.iter().any(|r| l.prs.iter().any(|p| (p.write || p.read) && p.base >= r.base && p.limit <= r.limit));
        let p = partition(&l, 16 << 20, writeable, ignore);
        prop_assert_eq!(p.size, Some(size));
        let ro = !used.is_empty() && (!writeable || (!ignore && protected));
        prop_assert_eq!(p.read_only, ro);
    }
}
