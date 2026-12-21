//! Native SMCCC calls and reset parameters.
use crate::{Operation, Reset, wire};
#[kani::proof]
fn operation() {
    let index: u8 = kani::any();
    kani::assume((index as usize) < Operation::ALL.len());
    let op = Operation::ALL[index as usize];
    let f = op.function();
    assert_eq!(f.number(), u16::from(index));
    assert_eq!(f.owner(), smccc::owner::STANDARD);
    assert_eq!(Operation::parse(f.raw()), Some(op));
    assert_eq!(op.bit().count_ones(), 1);
}
#[kani::proof]
fn parse() {
    let id: u32 = kani::any();
    if let Some(op) = Operation::parse(id) {
        assert_eq!(op.function().raw(), id);
    }
}
#[kani::proof]
#[kani::unwind(8)]
fn frame() {
    let args: [u64; 3] = kani::any();
    let index: u8 = kani::any();
    kani::assume((index as usize) < Operation::ALL.len());
    let op = Operation::ALL[index as usize];
    let frame = op.frame(args);
    let n: u8 = kani::any();
    kani::assume(n < 3);
    let v = if frame[0] & (1 << 30) == 0 {
        args[n as usize] & 0xffff_ffff
    } else {
        args[n as usize]
    };
    assert_eq!(frame[1 + n as usize], v);
    assert_eq!(frame[4] | frame[5] | frame[6] | frame[7], 0);
}
#[kani::proof]
fn reset() {
    let kind: u32 = kani::any();
    let cookie: u64 = kani::any();
    let params = Reset::Vendor { kind, cookie }.encode();
    assert_eq!(params.is_some(), kind < 1 << 31);
    if let Some([v, w, z]) = params {
        assert_eq!(v, (1 << 31) + u64::from(kind));
        assert_eq!(w, cookie);
        assert_eq!(z, 0);
    }
}
#[kani::proof]
fn signed_result() {
    let value: u64 = kani::any();
    let narrow = wire::Operation::Features.status(value);
    let wide = wire::Operation::CpuOn.status(value);
    assert_eq!(narrow.is_ok(), value & (1 << 31) == 0);
    assert_eq!(wide.is_ok(), value & (1 << 63) == 0);
    if let Ok(n) = narrow {
        assert_eq!(n, value & 0xffff_ffff);
    }
    if let Ok(n) = wide {
        assert_eq!(n, value);
    }
}
