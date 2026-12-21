//! RT6160 voltage, register and status invariants.
use crate::{Bank, Faults, Settings, Status, Voltage, wire};

#[kani::proof]
fn voltage_round_trip() {
    let reg: u8 = kani::any();
    let v = Voltage::decode(reg);
    assert_eq!(v.code(), reg & 127);
    assert!((2_025_000..=5_200_000).contains(&v.uv()));
    assert!(Voltage::exact(v.uv()).unwrap().code() == v.code());
}

#[kani::proof]
fn fields_are_disjoint_and_preserve_every_programmable_bit() {
    let cntl: u8 = kani::any();
    let active: u8 = kani::any();
    let suspend: u8 = kani::any();
    let low: bool = kani::any();
    let s = Settings::decode(cntl, active, suspend);
    let f = s.fields(low);
    assert_eq!(f[0], (wire::CNTL, 0x0b, cntl & 0x0b));
    assert_eq!(f[1].2, suspend & 127);
    assert_eq!(f[2].2, active & 127);
    assert_ne!(f[1].0, f[2].0);
    assert_eq!(
        Bank::Active.register(low),
        if low { wire::VSELL } else { wire::VSELH }
    );
}

#[kani::proof]
fn status_flags() {
    let v: u8 = kani::any();
    let f = Status::decode(v).faults;
    assert_eq!(f.is_empty(), v & 31 == 0);
    assert_eq!(f.contains(Faults::OVER_TEMP), v & 0x12 != 0);
    assert_eq!(f.contains(Faults::FAIL), v & 1 != 0);
    assert_eq!(f.contains(Faults::UNDER_VOLTAGE), v & 8 != 0);
    assert_eq!(f.contains(Faults::OVER_CURRENT), v & 4 != 0);
}
