//! Firmware codes, rail bounds and hotplug admission.
use crate::{
    Band, Rail,
    isolation::{Action, Cpu},
};
#[kani::proof]
fn temperature() {
    let v: u32 = kani::any();
    let n = Band::from_state(v) as u32;
    assert!(n >= 1 && n <= 7);
    assert!(n == if v == 0 { 4 } else { v.min(7) });
}
#[kani::proof]
#[kani::unwind(4)]
fn state_bound() {
    let level: u16 = kani::any();
    let table = [16, level, 360];
    let rail = Rail::new(&table);
    assert!(rail.is_ok() == (level != 0));
    if let Ok(r) = rail {
        let i: u32 = kani::any();
        if let Ok(v) = r.level(i) {
            assert!(i < 3 && v == table[i as usize]);
        } else {
            assert!(i >= 3);
        }
    }
}
#[kani::proof]
fn hotplug() {
    let mut cpu = Cpu::new();
    let active: bool = kani::any();
    let pm: bool = kani::any();
    cpu.set(u32::from(active)).unwrap();
    let allowed = cpu.allow_online(pm);
    assert!(allowed == (pm || !active));
    if !allowed {
        assert!(cpu.action(false, false).is_none());
        cpu.set(0).unwrap();
        assert_eq!(cpu.action(false, false), Some(Action::Online));
    }
}
