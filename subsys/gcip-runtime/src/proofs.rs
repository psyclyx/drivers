//! DMA range checks, identity separation and notification isolation.
use crate::{Access, Grant, Signals};
use gcip::{
    image::Target,
    kci::{REVERSE, Response},
};
use hw::{BusAddr, Segment};

#[kani::proof]
fn valid_grant_is_paged() {
    if let Ok(g) = Grant::new(kani::any(), kani::any(), kani::any(), Access::ReadWrite) {
        assert!(g.device() != 0 && g.bytes() != 0);
        assert!((g.device() | g.physical() | u64::from(g.bytes())) & 4095 == 0);
        assert!(g.device() + u64::from(g.bytes()) <= 1 << 36);
        assert!(g.physical() + u64::from(g.bytes()) <= 1 << 36);
    }
}
#[kani::proof]
fn payload_inside_grant() {
    let seg = Segment::new(BusAddr(kani::any()), kani::any());
    let access = if kani::any() {
        Access::Read
    } else {
        Access::ReadWrite
    };
    let write = kani::any();
    if let Ok(g) = Grant::new(kani::any(), kani::any(), kani::any(), access)
        && g.allows(seg, write)
    {
        assert!(!seg.is_empty());
        assert!(seg.addr.0 >= g.device() && seg.end() <= g.device() + u64::from(g.bytes()));
        assert!(!write || access == Access::ReadWrite);
    }
}
#[kani::proof]
fn aliases_symmetric() {
    let a = || Grant::new(kani::any(), kani::any(), kani::any(), Access::Read);
    if let (Ok(x), Ok(y)) = (a(), a()) {
        assert!(x.conflicts(y) == y.conflicts(x));
        assert!(x.conflicts(x));
        assert!(x.aliases(y) == y.aliases(x));
        assert!(!x.aliases(y) || x.conflicts(y));
    }
}
#[kani::proof]
fn client_fault_changes_one_bit() {
    let mut flags = Signals::default();
    let response = Response {
        sequence: REVERSE,
        code: 5,
        argument: kani::any(),
        value: kani::any(),
    };
    assert!(flags.observe(Target::Dsp, response).is_some());
    if response.value < 128 {
        assert!(flags.fatal() == 1 << response.value);
    } else {
        assert!(flags.fatal() == 0);
    }
    flags.retired(response.value);
    assert!(flags.fatal() == 0);
}
#[kani::proof]
fn sentinel_power_fields_are_independent() {
    let mut flags = Signals::default();
    let response = Response {
        sequence: REVERSE,
        code: 3,
        argument: 1,
        value: kani::any(),
    };
    assert!(flags.observe(Target::Tpu, response).is_some());
    let first = flags.votes();
    assert!(first.scenario);
    let keep = Response {
        argument: u16::MAX,
        value: u32::MAX,
        ..response
    };
    assert!(flags.observe(Target::Tpu, keep).is_some());
    assert!(flags.votes() == first);
    assert!(first.memory <= 65_535_000 && first.interconnect <= 65_535_000);
}
