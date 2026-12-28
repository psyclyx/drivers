//! Wire encodings and PHY tables.
use crate::{
    Drive, Lanes, Levels, Status,
    aux::{EVENTS, header, outcome},
    phy::lane_power,
    training::{active, adjust},
    unit::Fix,
};
use dp::aux::{Command, Request};

/// The header names the full address and length, and only reads set the
/// read bit.
#[kani::proof]
fn aux_header() {
    let native: bool = kani::any();
    let read: bool = kani::any();
    let command = match (native, read) {
        (true, true) => Command::NativeRead,
        (true, false) => Command::NativeWrite,
        (false, true) => Command::Read,
        (false, false) => Command::WriteMot,
    };
    let address: u32 = kani::any();
    let count: usize = kani::any();
    kani::assume(count != 0);
    if let Ok(q) = Request::new(command, address, count) {
        let [a, b, c, n] = header(q);
        assert_eq!(u32::from_be_bytes([0, a & 15, b, c]), address);
        assert_eq!(a >> 4, u8::from(read));
        assert_eq!(usize::from(n) + 1, count);
    }
}
/// Enable and acknowledge bits never look like a completion, and success
/// needs the done bit without an error.
#[kani::proof]
fn aux_outcome() {
    let status: u32 = kani::any();
    let native: bool = kani::any();
    assert_eq!(EVENTS & (EVENTS << 1 | EVENTS << 2), 0);
    assert!(outcome(status & !EVENTS, native).is_none());
    if outcome(status, native) == Some(Ok(())) {
        assert!(status & 1 << 3 != 0 && status & (1 << 12 | 1 << 27) == 0);
        assert!(native || status & (1 << 18 | 1 << 21) == 0);
    }
}
/// Every legal drive has codes in both tables. A request for more than the
/// budget becomes a legal drive.
#[kani::proof]
#[kani::unwind(8)]
fn drive_codes() {
    let status = Status(kani::any());
    let limit: u8 = kani::any();
    kani::assume(limit == 2 || limit == 3);
    let drive = adjust(status, Lanes::Four, limit);
    assert!(drive.swing() <= limit && drive.swing() + drive.pre() <= 3);
    let (swing, pre): (u8, u8) = kani::any();
    if let Some(drive) = Drive::new(swing, pre) {
        assert!(Levels::CANOE_LOW.codes(drive).is_some());
        assert!(Levels::CANOE_HIGH.codes(drive).is_some());
    }
}
/// The working lanes are never more than the tried ones.
#[kani::proof]
#[kani::unwind(6)]
fn working_lanes() {
    let status = Status(kani::any());
    let lanes = match kani::any::<u8>() {
        0 => Lanes::One,
        1 => Lanes::Two,
        _ => Lanes::Four,
    };
    match active(status, lanes) {
        Some(n) => assert!(n <= lanes && status.clock_recovered(n)),
        None => assert!(!status.clock_recovered(Lanes::One)),
    }
    // A flipped plug swaps the lane pairs.
    let [a, b] = lane_power(lanes, false);
    assert_eq!(lane_power(lanes, true), [b, a]);
}
/// Rounding keeps integers and stays within one. Like Linux, rounding up
/// moves a negative integer to the one below.
#[kani::proof]
fn rounding() {
    let n: i64 = kani::any();
    kani::assume(n > -(1 << 30) && n < 1 << 30);
    assert_eq!(Fix::int(n).floor(), n);
    assert_eq!(Fix::int(n).ceil(), if n < 0 { n - 1 } else { n });
    let v: i64 = kani::any();
    kani::assume(v >= 0 && v < 1 << 60);
    let (low, high) = (Fix(v).floor(), Fix(v).ceil());
    assert!(low <= high && high <= low + 1);
}
