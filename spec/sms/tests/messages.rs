//! Known units, a round trip, and nonsense.
use proptest::prelude::*;
use sms::{Error, Message, Part, submit, text::Alphabet};

fn hex(s: &str) -> Vec<u8> {
    let s: Vec<u8> = s.bytes().filter(|b| !b.is_ascii_whitespace()).collect();
    let text = |p: &[u8]| String::from_utf8(p.to_vec()).unwrap();
    s.chunks(2)
        .map(|p| u8::from_str_radix(&text(p), 16).unwrap())
        .collect()
}
fn text(m: &Message<'_>) -> String {
    match m {
        Message::Deliver(d) => d.text.letters().collect(),
        Message::Submit(s) => s.text.letters().collect(),
        Message::Report(_) => panic!(),
    }
}

/// The example that all descriptions of the format share.
#[test]
fn a_known_message() {
    let b = hex("07 917283010010F5 04 0BC87238880900F1 0000 99309251619580 0AE8329BFD4697D9EC37");
    let m = Message::parse(&b, false).unwrap();
    let Message::Deliver(d) = m else { panic!() };
    // Of its kind only `+` for a number with a country is shown.
    assert_eq!(d.from.to_string(), "27838890001");
    assert_eq!(d.time.parts(), Some([99, 3, 29, 15, 16, 59]));
    assert_eq!(d.time.zone(), Some(8));
    assert_eq!(text(&m), "hellohello");
    assert!(!format!("{m:?}").contains("hello") && !format!("{m:?}").contains("2783"));
    // Records of a card are longer than what is in them.
    let mut record = b.clone();
    record.resize(175, 0xff);
    assert_eq!(Message::parse(&record, false), Ok(m));
}
#[test]
fn a_known_message_of_ours() {
    let mut out = [0; sms::LONGEST];
    let n = submit("+46708251358", "hellohello", &mut out).unwrap();
    assert_eq!(
        out[..n],
        hex("00 0100 0B91 6407281553F8 0000 0AE8329BFD4697D9EC37")
    );
    assert_eq!(
        submit("+46708251358", "hellohello", &mut out[..n - 1]),
        Err(Error::Room)
    );
}
#[test]
fn a_name_a_piece_and_an_escape() {
    // From "Verizon", the second of two pieces, which says "a{b".
    let name = "0D D0 D6B23CAD7FBB01";
    let b = hex(&format!(
        "00 40 {name} 0000 62214251619580 0B 050003AA0202 C21B9418"
    ));
    let m = Message::parse(&b, false);
    let Ok(Message::Deliver(d)) = m else {
        panic!("{m:?}")
    };
    assert!(d.from.is_name());
    assert_eq!(d.from.to_string(), "Verizon");
    let part = Part {
        reference: 0xaa,
        total: 2,
        number: 2,
    };
    assert_eq!(d.text.part(), Some(part));
    assert_eq!(text(&m.unwrap()), "a{b");
}
#[test]
fn what_is_no_text_is_not_shown_as_one() {
    let with = |coding, units, data: &str| {
        hex(&format!(
            "00 40 0381 21F3 00{coding} 62214251619580 {units} {data}"
        ))
    };
    // Turkish letters, and bytes for a program.
    for b in [
        with("00", "06", "03240101 E832"),
        with("04", "05", "020102 4142"),
    ] {
        let Ok(Message::Deliver(d)) = Message::parse(&b, false) else {
            panic!()
        };
        assert_eq!(d.text.alphabet(), Alphabet::Other);
        assert_eq!(d.text.letters().count(), 0);
    }
    // A header that is longer than all of it.
    assert_eq!(
        Message::parse(&with("08", "02", "0341"), false),
        Err(Error::Length)
    );
}
#[test]
fn a_report() {
    let b = hex("00 06 2A 0B91 6407281553F8 62214251619580 62214251719580 00");
    let Ok(Message::Report(r)) = Message::parse(&b, false) else {
        panic!()
    };
    assert_eq!((r.reference, r.status), (42, 0));
    assert_eq!(r.done.to_string(), "2026-12-24 15:17");
    assert_eq!(Message::parse(&b, true), Err(Error::Kind));
}
#[test]
fn what_does_not_go() {
    let mut out = [0; sms::LONGEST];
    for to in ["", "+", "12 34", "+12#", "123456789012345678901", "１"] {
        assert_eq!(submit(to, "x", &mut out), Err(Error::Address), "{to}");
    }
    assert_eq!(submit("1", "", &mut out), Err(Error::Text));
    for (letter, most) in [("a", 160), ("€", 80), ("ж", 70), ("🐈", 35)] {
        assert!(
            submit("1", &letter.repeat(most), &mut out).is_ok(),
            "{letter}"
        );
        assert_eq!(
            submit("1", &letter.repeat(most + 1), &mut out),
            Err(Error::Text)
        );
    }
}
proptest! {
    #[test]
    fn what_we_write_reads_the_same(
        to in "(\\+[0-9]{1,20}|[0-9*#]{1,20})",
        said in "([ -_a-~\n£€ÄÖÜäöüß]{1,80}|\\PC{1,35})",
    ) {
        let mut out = [0; sms::LONGEST];
        let n = submit(&to, &said, &mut out).unwrap();
        let m = Message::parse(&out[..n], true).unwrap();
        prop_assert_eq!(text(&m), said);
        let Message::Submit(s) = m else { panic!() };
        prop_assert_eq!(s.to.to_string(), to);
        for cut in 0..n {
            prop_assert!(Message::parse(&out[..cut], true).is_err());
        }
    }
    #[test]
    fn nonsense_never_panics(b in proptest::collection::vec(any::<u8>(), 0..200), ours: bool) {
        // With a beginning that gets past the first checks, too.
        for front in [&[][..], &[0, 0x40], &[0, 0x41]] {
            let b = [front, &b].concat();
            match Message::parse(&b, ours) {
                Ok(Message::Deliver(d)) => {
                    let _ = (d.from.to_string(), d.time.to_string(), d.time.zone());
                    let _ = (d.text.part(), d.text.bytes(), d.text.letters().count());
                }
                Ok(Message::Submit(s)) => { let _ = (s.to.to_string(), s.text.letters().count()); }
                Ok(Message::Report(r)) => { let _ = (r.to.to_string(), r.done.to_string()); }
                Err(_) => {}
            }
        }
    }
}
