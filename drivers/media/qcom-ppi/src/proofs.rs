//! IRQ and per-mode control fields.
use crate::{Irq, wire};
use csi2::{Lanes, Phy};

#[kani::proof]
fn irq_fifo_and_reset_are_independent() {
    let raw: u32 = kani::any();
    assert_eq!(Irq(raw).overflows(), ((raw >> 1) & 7) as u8);
    assert_eq!(Irq(raw | 1).overflows(), Irq(raw & !1).overflows());
}

#[kani::proof]
#[kani::unwind(6)]
fn enabled_links_for_all_lane_orders() {
    let order: [u8; 4] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= 4);
    let phy = if kani::any() { Phy::Cphy } else { Phy::Dphy };
    if let Some(lanes) = Lanes::new(phy, &order[..n]) {
        let v = wire::module(lanes);
        assert_eq!(v & 0x70, 0x70);
        assert_eq!(v & !0x73, 0);
        assert_eq!(v & 3 != 0, phy == Phy::Cphy);
    }
}
