//! Affinity layouts.
use super::{Cpu, HWID, mpidr_level};
#[kani::proof]
fn fields() {
    let x: u64 = kani::any();
    let c = Cpu::from_mpidr(x);
    assert_eq!(c.affinity(), x & HWID);
    assert_eq!(Cpu::from_affinity(x).is_some(), x == c.affinity());
    assert_eq!(Cpu::new(c.levels()), c);
    assert_eq!(
        c.packed(),
        x as u32 & 0x00ff_ffff | (x >> 8) as u32 & 0xff00_0000
    );
    let i: u32 = kani::any();
    let shift = if i < 3 { i * 8 } else { 32 };
    assert_eq!(mpidr_level(x, i), x >> shift & 255);
}
#[kani::proof]
fn grouping() {
    let ids: [u8; 4] = kani::any();
    let cpu = Cpu::new(ids);
    assert_eq!(cpu.levels(), ids);
    let i: u8 = kani::any();
    let g = cpu.group(i);
    assert_eq!(g.is_some(), i < 4);
    if let Some(bits) = g {
        let peer = Cpu::from_affinity(bits).unwrap();
        assert_eq!(peer.packed(), cpu.packed() & (u32::MAX << (8 * i)));
    }
}
