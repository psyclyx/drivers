//! Byte accounting across scatter-list boundaries.
use super::*;

#[kani::proof]
#[kani::unwind(5)]
fn duplex_preserves_correspondence() {
    let header: u8 = kani::any();
    let tx: u8 = kani::any();
    let rx: u8 = kani::any();
    let mut buf = [0; 1];
    let header_buf = [header];
    let tx_buf = [tx];
    let mut msg = [
        Transfer::Write(&header_buf),
        Transfer::Duplex(&tx_buf, &mut buf),
    ];
    let mut cursor = Cursor::new(&mut msg).unwrap();
    assert!(!cursor.input(rx));
    assert_eq!(cursor.output(), Some(header));
    assert_eq!(cursor.output(), Some(tx));
    assert_eq!(cursor.output(), None);
    assert_eq!(cursor.pending(), 2);
    assert!(cursor.input(0));
    assert!(cursor.input(rx));
    assert!(cursor.complete());
    assert!(!cursor.input(0));
    assert_eq!(buf[0], rx);
}

#[kani::proof]
fn numeric_word_conversion() {
    let w = match kani::any::<u8>() % 5 {
        0 => Word::Byte,
        1 => Word::Be16,
        2 => Word::Le16,
        3 => Word::Be32,
        _ => Word::Le32,
    };
    let x: u32 = kani::any();
    let mask = u32::MAX >> (32 - w.bytes() * 8);
    assert_eq!(w.convert_le(w.convert_le(x)), x & mask);
    assert_eq!(w.convert_le(x) & !mask, 0);
}
/// A word goes out in the order of its bytes. Nothing comes in before it.
#[kani::proof]
#[kani::unwind(5)]
fn word_cursor_output() {
    let tx: [u8; 4] = kani::any();
    let mut rx = [0; 4];
    let mut phase = [Transfer::Duplex(&tx, &mut rx)];
    let mut stream = WordCursor::new(&mut phase, Word::Be32).unwrap();
    assert!(!stream.input(kani::any()));
    assert_eq!(stream.output(), Some(u32::from_be_bytes(tx)));
    assert_eq!(stream.remaining(), 0);
    assert_eq!(stream.pending(), 1);
}
/// The word that comes in for it is stored in the same order. A word that
/// comes in too early or as a surplus changes nothing.
#[kani::proof]
#[kani::unwind(5)]
fn word_cursor_input() {
    let tx: [u8; 4] = kani::any();
    let value: u32 = kani::any();
    let mut rx = [0; 4];
    let mut phase = [Transfer::Duplex(&tx, &mut rx)];
    let mut stream = WordCursor::new(&mut phase, Word::Be32).unwrap();
    assert!(!stream.input(kani::any()));
    assert!(stream.output().is_some());
    assert!(stream.input(value));
    assert!(stream.complete());
    assert!(!stream.input(kani::any()));
    assert_eq!(rx, value.to_be_bytes());
}
