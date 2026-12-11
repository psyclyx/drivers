//! Property tests of the pure functions against executable models: the
//! card register decoders against an independent encoder, OCR voltage
//! selection, the CMD6 arguments, the data timeouts, the block request
//! shape, and the busy back-off.

use core::time::Duration;

use proptest::prelude::*;
use pure_sdhci::card::io::rw_shape;
use pure_sdhci::card::ops::{data_timeout, next_busy_delay};
use pure_sdhci::card::{Card, CardKind};
use pure_sdhci::wire::csd::{TAAC_EXP, TAAC_MANT, TRAN_EXP, TRAN_MANT};
use pure_sdhci::wire::ext_csd::switch_arg;
use pure_sdhci::wire::scr::switch;
use pure_sdhci::wire::{Cid, Csd, Direction, ExtCsd, Scr, SdStatus, SwitchStatus, ocr};
use pure_sdhci::{Error, Invalid, Unsupported};

/// The test's own bit packer: `v[start..start + size]` (bit 0 = LSB of
/// the 128-bit register) as the four big-endian response words.
fn pack(fields: &[(u32, u32, u64)]) -> [u32; 4] {
    let mut v: u128 = 0;
    for &(start, size, val) in fields {
        let m = if size >= 64 {
            u128::from(u64::MAX)
        } else {
            (1u128 << size) - 1
        };
        v = (v & !(m << start)) | ((u128::from(val) & m) << start);
    }
    [
        (v >> 96) as u32,
        (v >> 64) as u32,
        (v >> 32) as u32,
        v as u32,
    ]
}

proptest! {
    #[test]
    fn sd_csd_v2_decodes_capacity_and_speed(
        c_size in 0u64..(1 << 22),
        tran_e in 0u64..4,
        tran_m in 0u64..16,
        ccc in 0u64..4096,
        perm_wp: bool,
    ) {
        let w = pack(&[
            (126, 2, 1),
            (96, 3, tran_e),
            (99, 4, tran_m),
            (84, 12, ccc),
            (48, 22, c_size),
            (13, 1, u64::from(perm_wp)),
        ]);
        let csd = Csd::decode_sd(&w, false).unwrap();
        prop_assert_eq!(csd.sectors(), (c_size + 1) * 1024);
        prop_assert!(csd.blockaddr);
        prop_assert_eq!(csd.cmdclass as u64, ccc);
        prop_assert_eq!(csd.max_dtr, TRAN_EXP[tran_e as usize] * TRAN_MANT[tran_m as usize]);
        prop_assert_eq!(csd.readonly, perm_wp);
        prop_assert_eq!(csd.ext_capacity, c_size >= 0xffff);
    }

    #[test]
    fn sd_csd_v1_decodes_capacity(
        c_size in 0u64..4096,
        mult in 0u64..8,
        bl_len in 9u64..12,
        taac_e in 0u64..8,
        taac_m in 0u64..16,
        nsac: u8,
        r2w in 0u64..8,
    ) {
        let w = pack(&[
            (126, 2, 0),
            (112, 3, taac_e),
            (115, 4, taac_m),
            (104, 8, u64::from(nsac)),
            (80, 4, bl_len),
            (62, 12, c_size),
            (47, 3, mult),
            (26, 3, r2w),
            (22, 4, 9),
        ]);
        let csd = Csd::decode_sd(&w, false).unwrap();
        prop_assert_eq!(csd.capacity, (c_size + 1) << (mult + 2));
        prop_assert_eq!(csd.sectors(), ((c_size + 1) << (mult + 2)) << (bl_len - 9));
        let want_ns = (u64::from(TAAC_EXP[taac_e as usize]) * u64::from(TAAC_MANT[taac_m as usize])).div_ceil(10);
        prop_assert_eq!(u64::from(csd.taac_ns), want_ns);
        prop_assert_eq!(u32::from(csd.taac_clks), u32::from(nsac) * 100);
        prop_assert_eq!(u64::from(csd.r2w_factor), r2w);
        prop_assert!(!csd.blockaddr);
    }

    #[test]
    fn mmc_csd_erase_size(a in 0u64..32, b in 0u64..32, wbl in 9u64..12, vsn in 0u64..16) {
        let w = pack(&[(126, 2, 3), (122, 4, vsn), (42, 5, a), (37, 5, b), (22, 4, wbl)]);
        let csd = Csd::decode_mmc(&w).unwrap();
        prop_assert_eq!(u64::from(csd.erase_size), ((a + 1) * (b + 1)) << (wbl - 9));
        prop_assert_eq!(csd.can_ext_csd(), vsn > 3);
    }

    #[test]
    fn decoders_are_total(w: [u32; 4], sduc: bool, vsn in 0u8..16) {
        let _ = Csd::decode_sd(&w, sduc);
        let _ = Csd::decode_mmc(&w);
        let _ = Cid::decode_sd(&w);
        let _ = Cid::decode_mmc(&w, vsn);
    }

    #[test]
    fn scr_accepts_only_valid_structures(b: [u8; 8]) {
        if let Some(s) = Scr::decode(&b) {
            prop_assert_eq!(b[0] >> 4, 0);
            prop_assert_eq!(s.bus_widths & 0b0101, 0b0101);
            prop_assert_eq!(s.sda_vsn, b[0] & 0xf);
        } else {
            prop_assert!(b[0] >> 4 != 0 || b[1] & 0b0101 != 0b0101);
        }
    }

    #[test]
    fn sd_status_is_total_and_au_from_table(b in proptest::collection::vec(any::<u8>(), 64), spec3: bool) {
        let arr: [u8; 64] = b.clone().try_into().unwrap();
        let s = SdStatus::decode(&arr, spec3);
        let au_field = usize::from(b[10] >> 4);
        if s.au != 0 {
            prop_assert_eq!(s.au, pure_sdhci::wire::scr::SD_AU_SIZE[au_field]);
        }
    }

    #[test]
    fn switch_status_indexing(b in proptest::collection::vec(any::<u8>(), 64), g in 0u8..6) {
        let arr: [u8; 64] = b.clone().try_into().unwrap();
        let st = SwitchStatus(&arr);
        // Group g (0-based) support is bits 415 + 16g .. 400 + 16g.
        let hi = 12 - 2 * usize::from(g);
        prop_assert_eq!(st.supported(g), u16::from_be_bytes([b[hi], b[hi + 1]]));
        // Selection nibble of group g: bits 379 + 4g .. 376 + 4g.
        let bit = 376 + 4 * usize::from(g);
        let byte = 63 - bit / 8;
        let want = (b[byte] >> (bit % 8)) & 0xf;
        prop_assert_eq!(st.selected(g), want);
    }

    #[test]
    fn ext_csd_decode_is_total(b in proptest::collection::vec(any::<u8>(), 512), csd in 0u8..4, boot: bool, c23: bool) {
        if let Some(e) = ExtCsd::decode(&b[..], csd, boot, c23) {
            if e.rev >= 2 {
                prop_assert_eq!(e.sectors, u32::from_le_bytes([b[212], b[213], b[214], b[215]]));
            }
            prop_assert!(usize::from(e.nr_parts) <= e.parts.len());
        }
    }

    #[test]
    fn voltage_selection_keeps_the_top_common_pair(host: u32, card: u32) {
        let common = host & card & !0x7f;
        match ocr::select_voltage(host, card) {
            None => prop_assert_eq!(common, 0),
            Some((o, bit)) => {
                prop_assert!(common != 0);
                prop_assert_eq!(u32::from(bit), common.ilog2());
                prop_assert_eq!(o, common & (3 << (bit - 1)));
                prop_assert_eq!(o & !common, 0);
            }
        }
    }

    #[test]
    fn switch_arguments(set: bool, group in 0u8..6, value in 0u8..16, idx: u8, v: u8, cs: u8) {
        let a = switch::arg(set, group, value);
        prop_assert_eq!(a >> 31, u32::from(set));
        for g in 0..6u8 {
            let nib = (a >> (4 * g)) & 0xf;
            prop_assert_eq!(nib, if g == group { u32::from(value) } else { 0xf });
        }
        prop_assert_eq!((a >> 24) & 0x7f, 0);
        let m = switch_arg(cs, idx, v);
        prop_assert_eq!(m, (3 << 24) | (u32::from(idx) << 16) | (u32::from(v) << 8) | u32::from(cs));
    }

    #[test]
    fn data_timeout_matches_linux(
        sd: bool,
        write: bool,
        taac_ns in 0u32..100_000_000,
        taac_clks in 0u16..25_600,
        r2w in 0u32..8,
        clock in prop::sample::select(vec![0u32, 400_000, 25_000_000, 50_000_000]),
    ) {
        let mut c = Card::blank(if sd { CardKind::Sd } else { CardKind::Mmc }, 0);
        c.csd.taac_ns = taac_ns;
        c.csd.taac_clks = taac_clks;
        c.csd.r2w_factor = r2w;
        let dir = if write { Direction::Write } else { Direction::Read };
        let (ns, clks) = data_timeout(&c, dir, clock);
        // Model in u64.
        let mut mult: u64 = if sd { 100 } else { 10 };
        if write { mult <<= r2w; }
        let mut mns = u64::from(taac_ns) * mult;
        let mut mclks = u64::from(taac_clks) * mult;
        if sd {
            let mut us = mns / 1000;
            if clock != 0 { us += mclks * 1000 / u64::from(clock / 1000); }
            let limit: u64 = if write { 3_000_000 } else { 100_000 };
            if us > limit { mns = limit * 1000; mclks = 0; }
            if us == 0 { mns = limit * 1000; }
            prop_assert!(u64::from(ns) <= limit * 1000);
        }
        prop_assert_eq!(u64::from(ns), mns.min(u64::from(u32::MAX)));
        prop_assert_eq!(u64::from(clks), mclks.min(u64::from(u32::MAX)));
    }

    #[test]
    fn rw_shape_matches_model(
        sectors in 1u64..(1 << 33),
        lba in 0u64..(1 << 33),
        blocks: u16,
        blockaddr: bool,
        write: bool,
        readonly: bool,
        mmc: bool,
        host23: bool,
    ) {
        let mut c = Card::blank(if mmc { CardKind::Mmc } else { CardKind::Sd }, 0);
        c.sectors = sectors;
        c.blockaddr = blockaddr;
        c.readonly = readonly;
        let dir = if write { Direction::Write } else { Direction::Read };
        let r = rw_shape(&c, dir, lba, blocks, host23);
        let unit_ok = if blockaddr { u32::try_from(lba).is_ok() } else { lba <= u64::from(u32::MAX >> 9) };
        if blocks == 0 {
            let geom = matches!(r, Err(Error::Invalid(Invalid::BlockGeometry { .. })));
            prop_assert!(geom);
        } else if lba + u64::from(blocks) > sectors || !unit_ok {
            prop_assert_eq!(r, Err(Error::Invalid(Invalid::Address)));
        } else if write && readonly {
            prop_assert_eq!(r, Err(Error::Unsupported(Unsupported::ReadOnly)));
        } else {
            let s = r.unwrap();
            let multi = blocks > 1;
            let op = match (write, multi) { (false, false) => 17, (false, true) => 18, (true, false) => 24, (true, true) => 25 };
            prop_assert_eq!(s.cmd.opcode, op);
            prop_assert_eq!(u64::from(s.cmd.arg), if blockaddr { lba } else { lba * 512 });
            let c23 = multi && host23 && mmc;
            prop_assert_eq!(s.sbc, c23.then_some(u32::from(blocks)));
            prop_assert_eq!(s.stop, multi && !c23);
        }
    }

    #[test]
    fn busy_backoff_is_monotone_and_capped(start in 1u64..100_000, max in 1u64..100_000) {
        let max = Duration::from_micros(max);
        let mut d = Duration::from_micros(start);
        for _ in 0..40 {
            let n = next_busy_delay(d, max);
            prop_assert!(n <= max);
            prop_assert!(n >= d.min(max));
            d = n;
        }
        prop_assert_eq!(d, max);
    }
}
