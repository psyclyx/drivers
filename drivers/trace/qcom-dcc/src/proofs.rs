use crate::{Bus, Counters, List, Read};
use hw::Reg;

#[kani::proof]
fn permitted_range() {
    let base: u32 = kani::any();
    let bytes: u32 = kani::any();
    let offset: u32 = kani::any();
    let words: u32 = kani::any();
    if let Ok(c) = Counters::new(Bus::Ahb, base, bytes)
        && c.read(Reg::new(offset as usize), words).is_ok()
    {
        assert_eq!((base | offset | bytes) & 3, 0);
        assert!(words > 0);
        let end = u64::from(offset) + 4 * u64::from(words);
        assert!(end <= u64::from(bytes));
        assert!(u64::from(base) + end <= 1u64 << 32);
    }
}

#[kani::proof]
#[kani::unwind(3)]
fn packed() {
    let addr: u32 = kani::any();
    kani::assume(addr & 3 == 0 && addr <= 0xffff_f000);
    let count: u8 = kani::any();
    kani::assume(count > 0 && count < 128);
    let bridge: bool = kani::any();
    let bus = if bridge { Bus::Apb } else { Bus::Ahb };
    let bank = Counters::new(bus, addr, 4096).unwrap();
    let reads: [Read; 1] = [bank.read(Reg::new(0), u32::from(count)).unwrap()];
    let list = List::new(0, &reads).unwrap();
    let mut values = [0; 3];
    let mut n = 0;
    list.encode(|v| {
        values[n] = v;
        n += 1;
    });
    assert_eq!(n, 3);
    assert_eq!(values[0], (u32::from(bridge) << 29) | (addr >> 4));
    assert_eq!(
        values[1],
        0xc000_8000 | (u32::from(count) << 8) | ((addr >> 2) & 3)
    );
    assert_eq!(values[2], 0xc000_0000);
}
