//! Word and flag bounds for untrusted allocations.
use crate::{
    Channel, Mode, Plugin,
    plugins::{Detector, Scan},
    wire::{MANUAL, ONE_WAY, RESPONSE},
};
#[kani::proof]
fn allocation() {
    let words: u8 = kani::any();
    let p = Plugin {
        name: *b"MON\0",
        words,
    };
    let len: u32 = kani::any();
    let index: u32 = kani::any();
    let start: u32 = kani::any();
    let bytes: usize = kani::any();
    if let Ok(ch) = Channel::parse(p, [1, len, start, index], bytes, 1) {
        assert!(index > 0 && index < 8);
        assert_eq!(u32::from(ch.words()), len);
        assert!(len > 0 && len <= 20);
        assert_eq!(u32::from(ch.start()), start);
        assert!(start + len <= 16 || start >= 20);
        assert!(0x80 + ((start + len) * 4) as usize <= bytes);
        assert!(bytes <= 4096);
        assert!(ch.bit().is_power_of_two() && ch.bit() < 256);
    }
}
#[kani::proof]
fn flags() {
    let op: u16 = kani::any();
    let a = Mode::Polling.header(op);
    let b = Mode::Interrupt.header(op);
    let c = Mode::OneWay.header(op);
    assert_eq!(b, u32::from(op));
    assert_eq!(a, b | MANUAL);
    assert_eq!(c, b | ONE_WAY);
    assert_eq!((a | b | c) & RESPONSE, 0);
}
#[kani::proof]
fn scan_selection() {
    let index: u8 = kani::any();
    let enabled: bool = kani::any();
    let command = Scan::Block { index, enabled }.frame();
    assert_eq!(command.is_ok(), index < 64);
    if let Ok([code, flag, bit]) = command {
        assert_eq!(code, 5);
        assert_eq!(flag, u32::from(enabled));
        assert_eq!(bit, u32::from(index));
        assert!(1u64 << bit != 0);
    }
}
#[kani::proof]
fn detector_selection() {
    let cpu: u8 = kani::any();
    let counter: Option<u8> = kani::any();
    let cmd = Detector::Counter { cpu, counter }.frame();
    assert_eq!(cmd.is_ok(), cpu < 32);
    if let Ok((mode, words)) = cmd {
        assert_eq!(mode, Mode::Polling);
        assert_eq!(
            words,
            [
                11,
                u32::from(cpu),
                u32::from(counter.is_some()),
                u32::from(counter.unwrap_or(0))
            ]
        );
    }
}

#[kani::proof]
fn progress() {
    use crate::ehld::snapshot::{HANDLED, classify, shifted};
    let count: u64 = kani::any();
    let shift: u32 = kani::any();
    assert_eq!(shifted(count, shift).wrapping_sub(shift), count as u32);
    let raw: u32 = kani::any();
    if let Some(s) = classify(raw) {
        assert_eq!(s.raw, raw);
        assert_eq!(s.cause.is_some(), (1..=3).contains(&raw));
        assert!(classify(raw | HANDLED).is_none());
    } else {
        assert!(raw == 0 || raw & HANDLED != 0);
    }
}

#[kani::proof]
fn topology() {
    use crate::ehld::Config;
    let n: usize = kani::any();
    let c = Config {
        possible: kani::any(),
        interval_ms: kani::any(),
        warnings: 0,
    };
    if c.valid(n) {
        assert!(c.possible != 0 && c.interval_ms != 0 && n > 0 && n <= 16);
        let cpu: u8 = kani::any();
        if cpu < 16 && c.possible & (1 << cpu) != 0 {
            assert!(usize::from(cpu) < n);
        }
    }
}
