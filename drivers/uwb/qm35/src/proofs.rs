//! HSSPI and loader bounds.
use crate::{
    diagnostic::{Dump, Progress},
    image::{bounds, checksum},
    updater::{MAGIC, Status},
    wire::{Header, Host, Target},
};
use hw::{Instant, time::ms};

#[kani::proof]
fn pre_read() {
    let raw: [u8; 4] = kani::any();
    let reply = Header::parse(raw);
    assert_eq!(reply.bytes(), raw);
    if let Ok(Some(offer)) = reply.check(Header::PREPARE) {
        assert_eq!(reply.flags, Target::READY.0 | Target::WAITING.0);
        assert_eq!(offer.read().bytes(), [Host::READ.0, raw[1], raw[2], raw[3]]);
    }
}
#[kani::proof]
fn read_echo() {
    let offer = crate::Offer {
        id: kani::any(),
        len: kani::any(),
    };
    let reply = Header::parse(kani::any());
    if let Ok(next) = reply.check(offer.read()) {
        assert!(next.is_none());
        assert_eq!(
            reply.flags & !Target::WAITING.0,
            Target::READY.0 | Target::ACTIVE.0
        );
        assert_eq!(reply.id, offer.id);
        assert_eq!(reply.len, offer.len);
    }
}
#[kani::proof]
fn component_range() {
    let data: [u8; 16] = kani::any();
    let at: usize = kani::any();
    let min: usize = kani::any();
    if let Ok(range) = bounds(&data, at, min) {
        assert!(at <= 8);
        assert!(range.start >= min);
        assert!(!range.is_empty());
        assert!(range.end <= data.len());
    }
}
#[kani::proof]
#[kani::unwind(4)]
fn word_sum() {
    let bytes: [u8; 8] = kani::any();
    let [a, b, c, d, e, f, g, h] = bytes;
    assert_eq!(
        checksum(&bytes),
        Ok(u32::from_le_bytes([a, b, c, d]).wrapping_add(u32::from_le_bytes([e, f, g, h])))
    );
    let n: usize = kani::any();
    kani::assume(n <= bytes.len());
    assert_eq!(checksum(&bytes[..n]).is_ok(), n.is_multiple_of(4));
}
#[kani::proof]
fn status_magic() {
    let raw: [u8; 28] = kani::any();
    let magic = u32::from_le_bytes([raw[0], raw[1], raw[2], raw[3]]);
    let status = Status::parse(&raw);
    assert_eq!(status.is_ok(), magic == MAGIC);
    if let Ok(status) = status {
        assert_eq!(
            status.code,
            u32::from_le_bytes([raw[4], raw[5], raw[6], raw[7]])
        );
        assert_eq!(
            status.crypto,
            u32::from_le_bytes([raw[24], raw[25], raw[26], raw[27]])
        );
    }
}
#[kani::proof]
#[kani::unwind(4)]
fn report_integrity() {
    let mut dst = [0; 2];
    let mut dump = Dump::new(&mut dst, ms(1));
    let now = Instant::ZERO;
    let sum: u16 = kani::any();
    let [lo, hi] = sum.to_le_bytes();
    let x: u8 = kani::any();
    let y: u8 = kani::any();
    assert_eq!(
        dump.push(now, &[0, 2, 0, 0, 0, lo, hi]),
        Ok(Progress::Header(2))
    );
    assert_eq!(dump.push(now, &[1, x]), Ok(Progress::Received(1)));
    assert!(dump.report().is_none());
    let result = dump.push(now, &[1, y]);
    let valid = sum == u16::from(x) + u16::from(y);
    assert_eq!(result == Ok(Progress::Complete), valid);
    assert_eq!(dump.report().is_some(), valid);
    assert_eq!(dump.status(), Some([2, u8::from(valid)]));
}
