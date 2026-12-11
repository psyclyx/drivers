//! Property tests: every pure function in `wire` and `quirks` against a
//! reference written here from the spec and Linux, and random reports
//! through the model end to end.

mod common;

use common::*;
use proptest::prelude::*;
use pure_i2c_hid::quirks::{HidId, I2C_HID_QUIRKS, lookup};
use pure_i2c_hid::wire::cmd::{
    self, Command, MAX_COMMAND_LEN, Opcode, PowerState, ReportType, format_report,
    output_report_request, set_report_request,
};
use pure_i2c_hid::wire::input::{Frame, classify, read_size};
use pure_i2c_hid::wire::rdesc::{ItemType, Items, ReportSizes};
use pure_i2c_hid::wire::{DescError, HidDesc};
use pure_i2c_hid::{Input, Quirks};
use pure_i2c_hid_model::ModelConfig;

/// `i2c_hid_encode_command`, transcribed.
fn ref_encode(opcode: u8, report_type: u8, report_id: u8) -> Vec<u8> {
    if report_id < 0x0f {
        vec![(report_type << 4) | report_id, opcode]
    } else {
        vec![(report_type << 4) | 0x0f, opcode, report_id]
    }
}

/// `i2c_hid_format_report`, transcribed.
fn ref_format(report_id: u8, data: &[u8]) -> Vec<u8> {
    let mut b = vec![0, 0];
    if report_id != 0 {
        b.push(report_id);
    }
    b.extend_from_slice(data);
    let n = b.len() as u16;
    b[..2].copy_from_slice(&n.to_le_bytes());
    b
}

/// `i2c_hid_get_input`'s length decisions, transcribed.
fn ref_classify(ret: u16, size: u16, bogus: bool, bad: bool) -> Frame {
    if ret == 0 {
        Frame::Empty
    } else if bogus && ret == 0xffff {
        Frame::Bogus
    } else if ret > size || ret < 2 {
        if bad && size >= 2 {
            Frame::Report {
                len: size - 2,
                clamped: true,
            }
        } else {
            Frame::Incomplete { claimed: ret }
        }
    } else {
        Frame::Report {
            len: ret - 2,
            clamped: false,
        }
    }
}

fn report_type() -> impl Strategy<Value = ReportType> {
    prop_oneof![
        Just(ReportType::Input),
        Just(ReportType::Output),
        Just(ReportType::Feature)
    ]
}

proptest! {
    #[test]
    fn command_matches_linux_and_decodes(op in 0u8..16, ty in 0u8..4, id: u8) {
        let c = Command { opcode: Opcode(op), report_type: ty, report_id: id };
        let b = c.encode();
        let want = ref_encode(op, ty, id);
        prop_assert_eq!(&b[..c.len()], &want[..]);
        prop_assert!(c.len() <= MAX_COMMAND_LEN);
        prop_assert_eq!(Command::decode(&b[..c.len()]), Some((c, c.len())));
    }

    #[test]
    fn command_decode_any_bytes(b in prop::collection::vec(any::<u8>(), 0..5)) {
        match Command::decode(&b) {
            None => prop_assert!(b.len() < 2 || (b[0] & 0x0f == 0x0f && b.len() < 3)),
            Some((c, n)) => {
                prop_assert!(n <= b.len());
                prop_assert_eq!(c.opcode.0, b[1] & 0x0f);
                prop_assert_eq!(c.report_type, (b[0] >> 4) & 3);
                prop_assert_eq!(n == 3, b[0] & 0x0f == 0x0f);
            }
        }
    }

    #[test]
    fn requests_match_linux(cr: u16, dr: u16, orr: u16, ty in report_type(), id: u8,
                            data in prop::collection::vec(any::<u8>(), 0..80), room in 0usize..100) {
        let mut want = cr.to_le_bytes().to_vec();
        want.extend(ref_encode(3, ty as u8, id));
        want.extend(dr.to_le_bytes());
        want.extend(ref_format(id, &data));
        prop_assert_eq!(want.len(), cmd::set_report_request_len(id, data.len()));
        let mut out = vec![0u8; room];
        match set_report_request(&mut out, cr, dr, ty, id, &data) {
            Some(n) => { prop_assert_eq!(&out[..n], &want[..]); }
            None => prop_assert!(room < want.len()),
        }
        let mut want = orr.to_le_bytes().to_vec();
        want.extend(ref_format(id, &data));
        prop_assert_eq!(want.len(), cmd::output_report_request_len(id, data.len()));
        match output_report_request(&mut out, orr, id, &data) {
            Some(n) => { prop_assert_eq!(&out[..n], &want[..]); }
            None => prop_assert!(room < want.len()),
        }
        let g = cmd::get_report_request(cr, dr, ty, id);
        let mut want = cr.to_le_bytes().to_vec();
        want.extend(ref_encode(2, ty as u8, id));
        want.extend(dr.to_le_bytes());
        prop_assert_eq!(g.as_bytes(), &want[..]);
        let p = cmd::command_request(cr, &Command::set_power(PowerState::Sleep));
        prop_assert_eq!(p.as_bytes(), &[cr as u8, (cr >> 8) as u8, 1, 8][..]);
    }

    #[test]
    fn format_report_matches(id: u8, data in prop::collection::vec(any::<u8>(), 0..64)) {
        let mut out = vec![0u8; 70];
        let n = format_report(&mut out, id, &data).unwrap();
        prop_assert_eq!(&out[..n], &ref_format(id, &data)[..]);
    }

    #[test]
    fn classify_matches_linux(ret: u16, size: u16, bogus: bool, bad: bool) {
        let f = classify(ret, size, bogus, bad);
        prop_assert_eq!(f, ref_classify(ret, size, bogus, bad));
        if let Frame::Report { len, .. } = f {
            prop_assert!(usize::from(len) + 2 <= usize::from(size));
        }
    }

    #[test]
    fn read_size_is_the_min(max: u16, buf in 0usize..200_000) {
        prop_assert_eq!(usize::from(read_size(max, buf)), usize::from(max).min(buf));
    }

    #[test]
    fn desc_roundtrip(b in prop::array::uniform30(any::<u8>())) {
        let d = HidDesc::decode(&b).unwrap();
        prop_assert_eq!(d.encode(), b);
        prop_assert_eq!(d.vendor_id, u16::from_le_bytes([b[20], b[21]]));
        prop_assert_eq!(d.data_register, u16::from_le_bytes([b[18], b[19]]));
        let v = u16::from_le_bytes([b[2], b[3]]);
        let l = u16::from_le_bytes([b[0], b[1]]);
        let want = if v != 0x0100 { Err(DescError::Version(v)) }
            else if l != 30 { Err(DescError::Length(l)) } else { Ok(()) };
        prop_assert_eq!(d.validate(), want);
    }

    #[test]
    fn quirk_lookup_is_last_match(vendor in prop_oneof![Just(0x04f3u16), Just(0x0911), Just(0x048d), Just(0x0488), any::<u16>()], product: u16) {
        let mut want = Quirks::NONE;
        for e in I2C_HID_QUIRKS {
            if e.vendor == vendor && (e.product.is_none() || e.product == Some(product)) {
                want = e.quirks;
            }
        }
        prop_assert_eq!(lookup(HidId::new(vendor, product)), want);
    }

    /// The tokenizer splits any bytes into items that tile the input
    /// exactly (or stops at a truncated tail).
    #[test]
    fn items_tile_the_input(b in prop::collection::vec(any::<u8>(), 0..64)) {
        let mut at = 0usize;
        for it in Items::new(&b) {
            match it {
                Ok(i) => {
                    let head = if i.kind == ItemType::Long { 3 } else { 1 };
                    prop_assert_eq!(b[at..].as_ptr(), b.as_ptr().wrapping_add(at));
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
            let (main, ty) = match k {
                0 => (0x81, ReportType::Input),
                1 => (0x91, ReportType::Output),
                _ => (0xb1, ReportType::Feature),
            };
            rdesc.extend([main, 0x02]);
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
            prop_assert_eq!(s.get(ty, id).unwrap().bits, bits);
            let wl = s.wire_len(&s.get(ty, id).unwrap());
            prop_assert_eq!(wl, bits.div_ceil(8) + 3);
        }
        prop_assert!(s.buffer_size() >= 64);
    }

    #[test]
    fn scan_never_panics(b in prop::collection::vec(any::<u8>(), 0..128)) {
        let _ = ReportSizes::scan(&b);
    }
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(64))]

    /// Random reports of random lengths through the model: every one comes
    /// back byte for byte, in order, and the line drops when they are read.
    #[test]
    fn random_reports_through_the_model(
        max_in in 3u16..80,
        reports in prop::collection::vec(prop::collection::vec(any::<u8>(), 1..78), 1..8),
    ) {
        let mut cfg = ModelConfig::default();
        cfg.desc.max_input_length = max_in;
        let (sim, mut bus, mut dev) = world(cfg);
        bring_up(&sim, &mut bus, &mut dev);
        let fits: Vec<_> = reports.into_iter().filter(|r| r.len() + 2 <= usize::from(max_in)).collect();
        for r in &fits {
            model(&mut bus).queue_input(r);
        }
        for r in &fits {
            let mut buf = vec![0u8; 128];
            let i = sim.run(dev.poll_input(&mut bus, &sim, attn(&sim), &mut buf, ms(10))).unwrap();
            prop_assert_eq!(i, Input::Report { len: r.len(), clamped: false });
            prop_assert_eq!(i.report(&buf), Some(&r[..]));
        }
        prop_assert!(!attn(&sim)(&mut bus));
    }

    /// SET_REPORT then GET_REPORT of any type/id/data comes back intact,
    /// escaped ids included.
    #[test]
    fn set_get_roundtrip(ty in prop_oneof![Just(ReportType::Feature), Just(ReportType::Output)],
                         id: u8, data in prop::collection::vec(any::<u8>(), 0..40)) {
        let (sim, mut bus, mut dev) = world(ModelConfig::default());
        bring_up(&sim, &mut bus, &mut dev);
        let mut scratch = vec![0u8; 64];
        sim.run(dev.set_report(&mut bus, &sim, ty, id, &data, &mut scratch)).unwrap();
        prop_assert_eq!(model(&mut bus).report_data(ty, id), Some(&data[..]));
        prop_assert_eq!(model(&mut bus).stats().protocol_errors, 0);
        if ty == ReportType::Feature {
            let mut buf = vec![0u8; 64];
            let n = sim.run(dev.get_report(&mut bus, &sim, ty, id, &mut buf)).unwrap();
            let mut want = Vec::new();
            if id != 0 { want.push(id); }
            want.extend_from_slice(&data);
            prop_assert_eq!(&buf[..n], &want[..]);
        }
    }
}
