//! Property tests of the HID codecs against simple models.

use hid::item::{ItemType, Items};
use hid::{HidDescriptor, ReportSizes, ReportType, Usage};
use proptest::prelude::*;

proptest! {
    /// The tokenizer splits any bytes into items that tile the input
    /// exactly (or stops at a truncated tail).
    #[test]
    fn items_tile_the_input(b in prop::collection::vec(any::<u8>(), 0..64)) {
        let mut at = 0usize;
        for it in Items::new(&b) {
            match it {
                Ok(i) => {
                    let head = if i.kind == ItemType::Long { 3 } else { 1 };
                    at += head + i.data.len();
                }
                Err(t) => { prop_assert_eq!(t.0, at); at = b.len(); }
            }
        }
        prop_assert_eq!(at, b.len());
    }

    /// A descriptor generated from a list of fields scans to the totals
    /// of that list.
    #[test]
    fn report_sizes_match_generated_fields(
        fields in prop::collection::vec((0u8..3, 1u8..6, 1u8..=32, 1u8..=8), 1..12)
    ) {
        let mut rdesc = vec![0x05, 0x01, 0x09, 0x02, 0xa1, 0x01];
        let mut want: Vec<(ReportType, u8, u32)> = Vec::new();
        for &(k, id, size, count) in &fields {
            rdesc.extend([0x85, id, 0x75, size, 0x95, count]);
            let ty = ReportType::from_bits(k + 1).unwrap();
            rdesc.extend([(ty.main_tag() << 4) | 1, 0x02]);
            let bits = u32::from(size) * u32::from(count);
            match want.iter_mut().find(|(t, i, _)| *t == ty && *i == id) {
                Some(w) => w.2 += bits,
                None => want.push((ty, id, bits)),
            }
        }
        rdesc.push(0xc0);
        let s = ReportSizes::scan(&rdesc).unwrap();
        prop_assert!(s.numbered());
        prop_assert_eq!(s.reports().len(), want.len());
        for (ty, id, bits) in want {
            let r = s.get(ty, id).unwrap();
            prop_assert_eq!(r.bits, bits);
            prop_assert_eq!(s.report_len(&r), bits.div_ceil(8) + 1);
            prop_assert!(s.buffer_size(2) >= s.report_len(&r) + 2);
        }
        prop_assert!(s.buffer_size(0) >= 64);
    }

    #[test]
    fn scan_never_panics(b in prop::collection::vec(any::<u8>(), 0..128)) {
        let _ = ReportSizes::scan(&b);
    }

    #[test]
    fn hid_descriptor_roundtrip(ver: u16, cc: u8, len in 1u16..=4096) {
        let h = HidDescriptor { hid_version: ver, country_code: cc, num_descriptors: 1,
            report_type: hid::class::descriptor::REPORT, report_length: len };
        prop_assert_eq!(HidDescriptor::parse(&h.to_bytes()[..]), Some(h));
    }

    /// A 4-byte usage item names its own page; a shorter one takes the
    /// current page.
    #[test]
    fn usage_items(page: u16, id: u16, cur: u16) {
        let [a, b] = id.to_le_bytes();
        let [c, d] = page.to_le_bytes();
        let ext = [0x0b, a, b, c, d];
        let short = [0x0a, a, b];
        let u = Usage::from_item(&Items::new(&ext).next().unwrap().unwrap(), cur);
        prop_assert_eq!(u, Usage::new(page, id));
        let s = Usage::from_item(&Items::new(&short).next().unwrap().unwrap(), cur);
        prop_assert_eq!(s, Usage::new(cur, id));
    }
}
