//! Bounds on division, filter indices and interrupt decoding.
use crate::{
    Channel, Irq,
    layout::{filter, step},
    regs::{IDMA_FRAME_DONE_IRQ, IDMA_RECOVERY_TRG_IRQ},
};
#[kani::proof]
fn scaler_step() {
    let a: u16 = kani::any();
    let b: u16 = kani::any();
    kani::assume((16..=4096).contains(&a) && (16..=4096).contains(&b));
    let (a, b) = (u32::from(a), u32::from(b));
    kani::assume(a <= b * 4 && b <= a * 8);
    let ratio = step(a, b);
    assert!((1 << 17..=4 << 20).contains(&ratio));
}
#[kani::proof]
fn coefficient_selection() {
    let ratio: u32 = kani::any();
    let bucket = filter(ratio);
    assert!(bucket < 7);
    assert!((bucket == 0) == (ratio <= 1 << 20));
    let id: u8 = kani::any();
    kani::assume(id < 16);
    assert!(Channel::Video(id).bank().unwrap() <= 3);
}
#[kani::proof]
fn irq_flags() {
    let v: u32 = kani::any();
    let irq = Irq {
        dma: v,
        core: 0,
        detail: 0,
    };
    assert!(irq.done() == (v & IDMA_FRAME_DONE_IRQ != 0));
    assert!(irq.recovered() == (v & IDMA_RECOVERY_TRG_IRQ != 0));
    assert!((v & Channel::Writeback.mask()) & 0xffff == 0);
}

#[kani::proof]
fn service_index() {
    let id: u8 = kani::any();
    let pair = Channel::Graphics(id).protection();
    assert_eq!(pair, Channel::Video(id).protection());
    assert_eq!(pair.is_some(), id < 14);
    if let Some((bit, prot)) = pair {
        assert_eq!(bit, id);
        assert!(1u16 << bit < 1u16 << 14);
        assert!(prot >= 3 && prot <= 9 || prot >= 25 && prot <= 31);
        assert_eq!(prot % 22, u32::from(id % 7) + 3);
    }
}

#[kani::proof]
#[kani::unwind(6)]
fn partial_inset() {
    let [a, b, c, d] = kani::any::<[u16; 4]>().map(i32::from);
    kani::assume(a <= b && b < c && c <= d);
    let reverse: bool = kani::any();
    let shift = crate::partial::inset([a, d], [b, c], reverse);
    let len = c - b;
    assert!(shift >= 0 && shift + len <= d - a);
    if reverse {
        assert_eq!(shift + len, d - b);
    } else {
        assert_eq!(shift + len, c - a);
    }
}
