//! Property tests against independent models: a BFPT/4BAIT/SMPT encoder
//! written from JESD216's table layouts (not from the decoder), and a
//! greedy erase planner written from the planner's specification.

use proptest::prelude::*;
use spi_nor::erase::{EraseMap, EraseType, Region};
use spi_nor::proto::Hwcaps;
use spi_nor::sfdp::{self, ParamHeader, Qer, SFDP_4BAIT_ID, SFDP_BFPT_ID, SFDP_SECTOR_MAP_ID};
use spi_nor::smpt::{self, SectorMap};

/// A flash as a datasheet describes it.
#[derive(Debug, Clone)]
struct Desc {
    /// Density: `Ok(bits - 1)` below 2^31 bits, `Err(n)` for 2^n bits.
    density: Result<u32, u32>,
    /// 0 = 3-byte only, 1 = 3 or 4, 2 = 4-byte only.
    addr: u32,
    /// (supported, opcode, mode clocks, wait states) for 1-1-2, 1-2-2,
    /// 2-2-2, 1-1-4, 1-4-4, 4-4-4.
    reads: [(bool, u8, u8, u8); 6],
    /// Erase types 1..4: (size exponent, 0 = absent; opcode).
    erases: [(u8, u8); 4],
    page_exp: u8,
    qer: u32,
    /// 9, 16 or 20 dwords.
    length: u8,
}

fn desc() -> impl Strategy<Value = Desc> {
    (
        prop_oneof![(0u32..0x7fff_ffff).prop_map(Ok), (0u32..64).prop_map(Err)],
        0u32..3,
        proptest::array::uniform6((any::<bool>(), any::<u8>(), 0u8..8, 0u8..32)),
        proptest::array::uniform4((prop_oneof![Just(0u8), 9u8..25], any::<u8>())),
        0u8..16,
        0u32..7,
        prop_oneof![Just(9u8), Just(16), Just(20)],
    )
        .prop_map(
            |(density, addr, reads, erases, page_exp, qer, length)| Desc {
                density,
                addr,
                reads,
                erases,
                page_exp,
                qer,
                length,
            },
        )
}

/// JESD216 Table "Basic Flash Parameter Table", written out field by field.
fn encode(d: &Desc) -> [u32; 20] {
    let mut w = [0u32; 20];
    let sup = |i: usize| u32::from(d.reads[i].0);
    let half = |i: usize| {
        let (_, op, m, ws) = d.reads[i];
        u32::from(op) << 8 | u32::from(m) << 5 | u32::from(ws)
    };
    // DWORD 1: 1-1-2 bit 16, address bytes 18:17, 1-2-2 bit 20, 1-4-4 bit 21, 1-1-4 bit 22.
    w[0] = sup(0) << 16 | d.addr << 17 | sup(1) << 20 | sup(4) << 21 | sup(3) << 22;
    w[1] = match d.density {
        Ok(bits_minus_1) => bits_minus_1,
        Err(n) => 1 << 31 | n,
    };
    // DWORD 3: 1-4-4 low, 1-1-4 high. DWORD 4: 1-1-2 low, 1-2-2 high.
    w[2] = half(4) | half(3) << 16;
    w[3] = half(0) | half(1) << 16;
    // DWORD 5: 2-2-2 bit 0, 4-4-4 bit 4. DWORD 6/7: their settings high.
    w[4] = sup(2) | sup(5) << 4;
    w[5] = half(2) << 16;
    w[6] = half(5) << 16;
    let er = |i: usize| u32::from(d.erases[i].1) << 8 | u32::from(d.erases[i].0);
    w[7] = er(0) | er(1) << 16;
    w[8] = er(2) | er(3) << 16;
    w[10] = u32::from(d.page_exp) << 4;
    w[14] = d.qer << 20;
    w
}

fn bytes(dwords: &[u32]) -> Vec<u8> {
    dwords.iter().flat_map(|d| d.to_le_bytes()).collect()
}

fn image(bfpt: &[u32], length: u8, extra: &[(u16, &[u32])]) -> Vec<u8> {
    let nph = extra.len();
    let first = 16 + 8 * nph;
    let mut img = vec![b'S', b'F', b'D', b'P', 6, 1, nph as u8, 0xff];
    let h = ParamHeader {
        id: SFDP_BFPT_ID,
        minor: 6,
        major: 1,
        length,
        pointer: first as u32,
    };
    img.extend(h.encode());
    let mut at = first + 4 * usize::from(length);
    for (id, t) in extra {
        img.extend(
            ParamHeader {
                id: *id,
                minor: 0,
                major: 1,
                length: t.len() as u8,
                pointer: at as u32,
            }
            .encode(),
        );
        at += 4 * t.len();
    }
    img.extend(bytes(&bfpt[..usize::from(length)]));
    for (_, t) in extra {
        img.extend(bytes(t));
    }
    img
}

proptest! {
    #[test]
    fn bfpt_decodes_what_was_encoded(d in desc()) {
        let img = image(&encode(&d), d.length, &[]);
        let r = sfdp::parse(&img);
        let p = match (d.density, r) {
            (Err(n), Err(_)) if n > 63 => return Ok(()),
            (_, r) => r.unwrap().params,
        };
        let bits = match d.density { Ok(b) => u64::from(b) + 1, Err(n) => 1u64 << n };
        prop_assert_eq!(p.size, bits >> 3);
        prop_assert_eq!(p.addr_nbytes, if d.addr == 2 { 4 } else { 3 });
        let caps = [
            Hwcaps::READ_1_1_2, Hwcaps::READ_1_2_2, Hwcaps::READ_2_2_2,
            Hwcaps::READ_1_1_4, Hwcaps::READ_1_4_4, Hwcaps::READ_4_4_4,
        ];
        for (i, c) in caps.iter().enumerate() {
            let (s, op, m, ws) = d.reads[i];
            prop_assert_eq!(p.hwcaps.contains(*c), s);
            let r = p.read(c.0.trailing_zeros());
            if s {
                let r = r.unwrap();
                prop_assert_eq!((r.opcode, r.mode_clocks, r.wait_states), (op, m, ws));
            } else {
                prop_assert!(r.is_none());
            }
        }
        prop_assert!(p.hwcaps.contains(Hwcaps::READ | Hwcaps::READ_FAST | Hwcaps::PP));
        // Erase types: sorted, each one of the encoded present ones.
        let mut want: Vec<(u32, u8)> = d.erases.iter()
            .filter(|(e, _)| *e != 0)
            .map(|&(e, op)| (1u32 << e, op))
            .collect();
        want.sort_by_key(|w| w.0);
        let got: Vec<(u32, u8)> = p.erase.types.iter()
            .filter(|t| t.is_present())
            .map(|t| (t.size, t.opcode))
            .collect();
        prop_assert_eq!(got, want);
        prop_assert_eq!(p.erase.uniform.size, p.size);
        if d.length > 9 {
            prop_assert_eq!(p.page_size, 1 << d.page_exp);
            prop_assert_eq!(p.qer, Some(Qer::from_dword15(d.qer << 20)));
            prop_assert!(p.sr.is_consistent());
        } else {
            prop_assert_eq!((p.page_size, p.qer), (256, None));
        }
    }

    /// The planner covers the range exactly with the erase a greedy
    /// largest-aligned-fit model picks at each address, or fails where the
    /// model fails.
    #[test]
    fn plan_is_greedy_largest_aligned(
        exps in proptest::collection::btree_set(9u32..17, 1..4),
        start in 0u64..64, len in 0u64..96,
    ) {
        let unit = 1u64 << 9;
        let (addr, len) = (start * unit, len * unit);
        let mut types = [EraseType::NONE; 4];
        for (i, e) in exps.iter().enumerate() {
            types[i] = EraseType::new(1 << e, 0x10 + *e as u8, i as u8);
        }
        let m = EraseMap::from_types(types, 1 << 20);
        let sizes: Vec<u64> = exps.iter().rev().map(|e| 1u64 << e).collect();
        let (mut pos, mut left) = (addr, len);
        let mut plan = m.plan(addr, len);
        while left > 0 {
            let pick = sizes.iter().copied().find(|s| pos % s == 0 && *s <= left);
            match (pick, plan.next()) {
                (Some(s), Some(Ok(step))) => {
                    prop_assert_eq!((step.addr, step.size), (pos, s));
                    prop_assert_eq!(u32::from(step.opcode), 0x10 + s.trailing_zeros());
                    pos += s;
                    left -= s;
                }
                (None, Some(Err(_))) => return Ok(()),
                (a, b) => prop_assert!(false, "model {a:?}, planner {b:?}"),
            }
        }
        prop_assert!(plan.next().is_none());
    }

    /// A sector map table with detection commands and several maps: the
    /// id selects the right map, its regions tile the flash in order, and
    /// applying it keeps exactly the types some region allows.
    #[test]
    fn sector_map_selects_and_tiles(
        detects in 0usize..3,
        maps in proptest::collection::vec(
            proptest::collection::vec((0u32..64, 1u8..16), 1..5), 1..4),
        pick in any::<prop::sample::Index>(),
    ) {
        let mut t = Vec::new();
        for i in 0..detects {
            t.push((1 << 24) | 0x65 << 8 | (1 << 22));
            t.push(0x800 + i as u32);
        }
        for (id, regions) in maps.iter().enumerate() {
            let last = id + 1 == maps.len();
            t.push(smpt::SMPT_DESC_TYPE_MAP
                | u32::from(last)
                | (id as u32) << 8
                | ((regions.len() - 1) as u32) << 16);
            for &(units, mask) in regions {
                t.push(units << 8 | u32::from(mask));
            }
        }
        prop_assert_eq!(smpt::detection(&t).count(), detects);
        let want = pick.index(maps.len());
        let sm = SectorMap::select(&t, want as u8).unwrap();
        let map = EraseMap::from_types([
            EraseType::new(4096, 0x20, 0),
            EraseType::new(32768, 0x52, 1),
            EraseType::new(65536, 0xd8, 2),
            EraseType::new(256, 0x81, 3),
        ], sm.size());
        let regions: Vec<Region> = sm.regions(&map).collect();
        prop_assert_eq!(regions.len(), maps[want].len());
        let mut off = 0;
        for (r, &(units, _)) in regions.iter().zip(&maps[want]) {
            prop_assert_eq!(r.offset, off);
            prop_assert_eq!(r.size, (u64::from(units) + 1) * 256);
            off += r.size;
        }
        prop_assert_eq!(off, sm.size());
        prop_assert!(SectorMap::select(&t, maps.len() as u8).is_none());
        let mut applied = map;
        sm.apply(&mut applied).unwrap();
        let any = maps[want].iter().fold(0u8, |a, &(_, m)| a | m);
        let all = maps[want].iter().fold(0xfu8, |a, &(_, m)| a & m);
        for t in &applied.types {
            prop_assert_eq!(t.is_present(), any & (1 << t.idx) != 0);
        }
        prop_assert_eq!(applied.uniform.erase_mask, map.sort_mask(all));
    }

    /// A 4BAIT behind the BFPT in a full image switches the read opcodes
    /// to their 4-byte forms exactly when it names a read, a program and
    /// an erase.
    #[test]
    fn four_bait_in_an_image(d in desc(), d1 in any::<u32>(), d2 in any::<u32>()) {
        let mut d = d;
        d.density = Ok(0x0fff_ffff);
        d.length = 16;
        let bfpt = encode(&d);
        let plain = sfdp::parse(&image(&bfpt, 16, &[])).unwrap().params;
        let with = sfdp::parse(&image(&bfpt, 16, &[(SFDP_4BAIT_ID, &[d1, d2])])).unwrap().params;
        let pps = d1 & (0b111 << 6 | 0b11 << 23) != 0;
        let erases = plain.erase.sort_mask(((d1 >> 9) & 0xf) as u8) != 0;
        let read_ok = (0..16).any(|b| plain.hwcaps.0 & (1 << b) != 0
            && sfdp::FOUR_BAIT_READS.iter().any(|r| r.hwcaps.0 == 1 << b && d1 & r.supported_bit != 0));
        prop_assert_eq!(with.four_byte_opcodes, read_ok && pps && erases);
        if with.four_byte_opcodes {
            prop_assert_eq!(with.addr_nbytes, 4);
            for (a, b) in plain.reads.iter().zip(&with.reads) {
                if let (Some(a), Some(b)) = (a, b) {
                    prop_assert_eq!(b.opcode, spi_nor::opcode::read_3to4(a.opcode));
                }
            }
        } else {
            prop_assert_eq!(with, plain);
        }
        // And a sector map is reported, not applied.
        let p = sfdp::parse(&image(&bfpt, 16, &[(SFDP_SECTOR_MAP_ID, &[3, 0xff])])).unwrap();
        prop_assert!(p.smpt.is_some());
        prop_assert_eq!(p.params, plain);
    }
}
