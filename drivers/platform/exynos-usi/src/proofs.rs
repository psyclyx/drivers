//! USI parent rates and auto mode fields.
use crate::wire;

#[kani::proof]
fn automatic_fields() {
    let len: u16 = kani::any();
    let read: bool = kani::any();
    let stop: bool = kani::any();
    let v = wire::automatic(len, read, stop);
    assert_eq!(v as u16, len);
    assert_eq!(v >> 16 & 1 != 0, read);
    assert_eq!(v >> 17 & 1 != 0, stop);
    assert_eq!(v >> 18, 0);
}

#[kani::proof]
fn fast_plus_timing() {
    let mode: u8 = kani::any();
    let hz = match mode {
        0 => 390_000,
        1 => 400_000,
        _ => 950_000,
    };
    let t = wire::timing(200_000_000, hz).unwrap();
    assert_eq!(
        t.div,
        if hz == 950_000 {
            12
        } else if hz == 400_000 {
            31
        } else {
            32
        }
    );
    assert_eq!(t.high, 0xe0);
}

#[kani::proof]
fn uart_fraction() {
    let rate = if kani::any() { 115_200 } else { 3_000_000 };
    let input = if kani::any() { 200_000_000 } else { 24_576_000 };
    if let Some((div, frac)) = wire::baud(input, rate) {
        assert_eq!(u32::from(div) + 1, input / rate / 16);
        assert!(frac < 16);
    } else {
        assert!(input / rate < 16);
    }
}

#[kani::proof]
fn symmetric_spi_words() {
    use spi::Word;
    let w = match kani::any::<u8>() % 5 {
        0 => Word::Byte,
        1 => Word::Be16,
        2 => Word::Le16,
        3 => Word::Be32,
        _ => Word::Le32,
    };
    let (mode, swap) = wire::spi_words(w);
    assert_eq!((mode >> 17) & 3, (mode >> 29) & 3);
    assert_eq!(1usize << ((mode >> 17) & 3), w.bytes());
    assert_eq!((mode >> 19) & 0x3ff, 0x3ff);
    assert_eq!(mode & 0x1ffff, 0);
    assert_eq!(swap & 15, swap >> 4);
    assert_eq!(swap & 1 != 0, matches!(w, Word::Be16 | Word::Be32));
    assert_eq!(swap & 8 != 0, w == Word::Be32);
}

#[kani::proof]
fn spi_dma_packet() {
    let word = match kani::any::<u8>() {
        0 => spi::Word::Byte,
        1 => spi::Word::Be16,
        2 => spi::Word::Le16,
        3 => spi::Word::Be32,
        _ => spi::Word::Le32,
    };
    let left: usize = kani::any();
    let capacity: usize = kani::any();
    let width = word.bytes();
    if let Some(p) = wire::packet(word, left, capacity) {
        assert!(p.words > 0 && p.words as usize <= left);
        assert_eq!(p.bytes as usize, p.words as usize * width);
        assert!(p.bytes as usize <= capacity);
        if p.burst == 0 {
            assert!(p.bytes <= 64);
        } else {
            assert!(p.burst == 1 || p.burst == 4);
            assert!(p.words.is_multiple_of(p.burst as u16));
            assert!(p.bytes > 64);
        }
    } else {
        assert!(left == 0 || capacity < width);
    }
}
