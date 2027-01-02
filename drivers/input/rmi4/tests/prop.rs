//! Property tests: the pure functions against references written from
//! Linux, and random fingers through the whole stack.

mod common;

use common::*;
use proptest::prelude::*;
use rmi4::wire::map::{Entry, Table};
use rmi4::wire::pdt::{Function, address};
use rmi4::wire::{f11, f12, gpio};
use rmi4_model::{CONTACTS, ModelConfig, Touch};

/// `rmi_read_register_desc`'s loop over the whole structure, transcribed:
/// (register, offset, size, parts).
fn ref_items(map: &[u8], structure: &[u8]) -> Vec<(u8, u64, u32, u32)> {
    let (mut out, mut at, mut offset) = (vec![], 0, 0u64);
    'all: for r in (0..256).filter(|r| map.get(r / 8).is_some_and(|b| b & (1 << (r % 8)) != 0)) {
        let Some(&first) = structure.get(at) else {
            break;
        };
        let mut size = u32::from(first);
        at += 1;
        for n in [2, 4] {
            if size == 0 {
                let Some(b) = structure.get(at..at + n) else {
                    break 'all;
                };
                size = b.iter().rev().fold(0, |all, b| all << 8 | u32::from(*b));
                at += n;
            }
        }
        let (mut bit, mut parts) = (0u32, 0u32);
        loop {
            let Some(&b) = structure.get(at) else {
                break 'all;
            };
            at += 1;
            for i in 0..7 {
                if b & (1 << i) != 0 {
                    if bit >= 37 * 8 {
                        break 'all;
                    }
                    parts += 1;
                }
                bit += 1;
            }
            if b & 0x80 == 0 {
                break;
            }
        }
        out.push((r as u8, offset, size, parts));
        offset += u64::from(size);
    }
    out
}

proptest! {
    #[test]
    fn structures_are_read_as_linux_reads_them(
        map in prop::collection::vec(any::<u8>(), 1..8),
        structure in prop::collection::vec(prop_oneof![Just(0u8), 1u8..40, any::<u8>()], 1..120),
    ) {
        let mut presence = vec![structure.len() as u8];
        presence.extend(&map);
        let p = f12::Presence::decode(&presence).unwrap();
        let mut s = f12::Structure::new(p);
        let got: Vec<_> = structure
            .iter()
            .filter_map(|b| s.push(*b))
            .map(|i| (i.register, u64::from(i.offset), i.size, u32::from(i.count)))
            .collect();
        let want = ref_items(&map, &structure);
        // Linux adds the sizes up in 32 bits; here such a structure ends.
        let fits = want.iter().take_while(|w| u32::try_from(w.1).is_ok()).count();
        prop_assert_eq!(&got[..], &want[..fits]);
    }

    #[test]
    fn a_table_entry_reads_back(page: u8, b: [u8; 6], i in 0u8..39) {
        if let Some(f) = Function::decode(page, b) {
            prop_assert_eq!(f.query >> 8, u16::from(page));
            prop_assert_eq!(f.encode(), [b[0], b[1], b[2], b[3], b[4] & 0x67, b[5]]);
        }
        prop_assert_eq!(address(page, i).unwrap() >> 8, u16::from(page));
    }

    /// A model of the pad's table: what the driver believes is always true.
    #[test]
    fn the_mapping_table_never_lies(
        all in prop::collection::vec((0u16..12, 1u8..4, any::<bool>(), any::<bool>()), 1..80),
    ) {
        let mut ours = Table::default();
        let mut pads = [Entry::default(); 8];
        for (at, n, write, fails) in all {
            let i = if let Some(i) = ours.find(at, n, write) { i } else {
                let i = ours.take_next();
                let e = Entry::new(at, n, write);
                // The pad may have taken it even if the transfer failed.
                pads[usize::from(i)] = Entry::decode(e.encode());
                if fails {
                    continue;
                }
                ours.set(i, e);
                i
            };
            prop_assert!(pads[usize::from(i)].serves(at, n, write));
        }
    }

    #[test]
    fn f11_queries_end_within_reach(query0: u8, all: [u8; 32]) {
        let mut q = f11::Queries::new(query0);
        let mut steps = 0;
        while let Some((at, n)) = q.next() {
            let at = usize::from(at);
            prop_assert!(n <= 4 && at + n <= 32);
            q.take(&all[at..at + n]);
            steps += 1;
            prop_assert!(steps <= 11);
        }
        prop_assert!(q.found.data_len() <= f11::MAX_DATA);
    }

    #[test]
    fn f30_controls_fit(what: u8, pins: u8, b in prop::collection::vec(any::<u8>(), 0..100)) {
        let f = gpio::F30::decode([what, pins]);
        prop_assert!(f.controls() <= gpio::F30_CONTROLS);
        let k = gpio::Keys::new(f.valid(&b), pins & 1 == 0, pins & 2 == 0);
        prop_assert!(k.down(0xff).pad == 0 && k.down(0xff).stick == 0);
    }

    #[test]
    fn touches_are_total(b in prop::collection::vec(any::<u8>(), 0..120), n: u8, max: u16) {
        let _ = f11::touches(&b, n, Some(max));
        let _ = f12::touches(&b, Some(max));
    }
}

fn touch() -> impl Strategy<Value = Option<Touch>> {
    let t = (0u16..=1936, 0u16..=1057, 1u8.., 0u8..16, 0u8..16);
    prop::option::of(t.prop_map(|(x, y, z, wx, wy)| Touch {
        x,
        y,
        z,
        wx,
        wy,
        palm: false,
    }))
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(64))]
    #[test]
    fn random_fingers_through_the_whole_stack(
        frames in prop::collection::vec(prop::array::uniform5(touch()), 1..20),
        newer: bool,
    ) {
        let cfg = if newer { ModelConfig::newer() } else { ModelConfig::clickpad() };
        let (sim, mut bus, mut pad, _) = started(cfg);
        for f in frames {
            model(&mut bus).touch(&f);
            let t = heard(&sim, &mut bus, &mut pad).unwrap().touches.unwrap();
            let got = t[..CONTACTS].iter().map(|c| {
                c.map(|c| Touch {
                    x: c.x,
                    y: 1057 - c.y,
                    z: c.z,
                    wx: c.wx,
                    wy: c.wy,
                    palm: false,
                })
            });
            prop_assert!(got.eq(f));
        }
    }
}
