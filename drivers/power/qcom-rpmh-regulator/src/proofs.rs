use crate::{
    ctrl::commands,
    rail::{Class, ENABLE, Mode, Registers},
};
fn registers() -> Registers {
    Registers(kani::any())
}
/// Applying the commands turns the old state into the new one, an enable
/// comes last and a disable first.
#[kani::proof]
#[kani::unwind(6)]
fn commands_reach_the_target() {
    let (old, new) = (registers(), registers());
    let all: bool = kani::any();
    let addr: u32 = kani::any();
    kani::assume(addr & 0xf == 0);
    let (c, n) = commands(addr, old, new, all);
    let mut state = old.0;
    for (at, c) in c[..n].iter().enumerate() {
        assert!(c.wait && c.addr & !0xf == addr);
        let i = (c.addr & 0xf) as usize / 4;
        state[i] = Some(c.data);
        if i == ENABLE {
            assert!(at == if c.data == 0 { 0 } else { n - 1 });
        }
    }
    for i in 0..4 {
        assert_eq!(state[i], new.0[i].or(old.0[i]));
    }
}
/// Generic modes keep their order in every family.
#[kani::proof]
fn modes_are_ordered() {
    let class = match kani::any::<u8>() % 5 {
        0 => Class::Ldo5,
        1 => Class::Ldo7,
        2 => Class::HfSmps,
        3 => Class::FtSmps,
        _ => Class::Bob,
    };
    let mode = || match kani::any::<u8>() % 5 {
        0 => Mode::Pass,
        1 => Mode::Retention,
        2 => Mode::Low,
        3 => Mode::Auto,
        _ => Mode::High,
    };
    let (a, b) = (mode(), mode());
    if let (Some(x), Some(y)) = (class.mode(a), class.mode(b)) {
        assert_eq!((a as u8).cmp(&(b as u8)), x.cmp(&y));
        assert!(x <= 7);
    }
}
