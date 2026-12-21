use crate::{Generation, Key, Mode, Parameters, Type};
#[kani::proof]
fn current() {
    let a: u16 = kani::any();
    let b: u16 = kani::any();
    kani::assume(a <= 8191 && b <= 8191);
    let sum = u32::from(a) + u32::from(b);
    let out = Key::Current.merge(a.into(), b.into());
    assert_eq!(out.is_ok(), sum <= 8191);
    if let Ok(v) = out {
        assert_eq!(v, sum)
    }
}
#[kani::proof]
fn ldo() {
    let high: bool = kani::any();
    let new: bool = kani::any();
    let ty = Type::Ldo(if new {
        Generation::Pmic5
    } else {
        Generation::Pmic4
    });
    let mode = if high { Mode::Normal } else { Mode::Idle };
    let p = Parameters::EMPTY.mode(ty, mode, 0).unwrap();
    assert_eq!(
        p.get(Key::LdoMode),
        Some(match (new, high) {
            (false, false) => 0,
            (false, true) => 1,
            (true, false) => 4,
            (true, true) => 7,
        })
    );
}

#[kani::proof]
fn preset_selection() {
    use crate::level::select;
    let level: u16 = kani::any();
    let table = [
        Parameters::EMPTY,
        Parameters::EMPTY
            .with(Type::Smps, Key::Voltage, 1_000_000)
            .unwrap(),
    ];
    let result = select(&table, level);
    assert_eq!(result.is_ok(), level <= 2);
    if level == 0 {
        assert_eq!(result.unwrap(), None);
    }
    if let Ok(Some(p)) = result {
        assert!(level >= 1);
        assert_eq!(p.get(Key::Enable), Some(1));
        assert_eq!(
            p.get(Key::Voltage),
            if level == 2 { Some(1_000_000) } else { None }
        );
    }
}

#[kani::proof]
fn railway() {
    let generation = if kani::any() {
        Generation::Pmic5
    } else {
        Generation::Pmic4
    };
    let ty = Type::Ldo(generation);
    let (key, limit) = match kani::any::<u8>() & 3 {
        0 => (Key::Level, 0xffff),
        1 => (Key::FloorLevel, 0xffff),
        2 => (Key::Corner, 6),
        _ => (Key::FloorCorner, 6),
    };
    let code: u32 = kani::any();
    let p = Parameters::EMPTY.with(ty, key, code);
    assert_eq!(p.is_ok(), code <= limit);
    if let Ok(p) = p {
        assert_eq!(p.get(key), Some(code));
    }
    assert!(!key.accepts(Type::Switch, code));
    assert!(!key.accepts(Type::Ncp, code));
    assert!(!key.accepts(Type::Bob(generation), code));
}
