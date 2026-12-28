//! Control register updates.
use crate::{
    Layout, Packets,
    regs::{FLUSH_DONE, FLUSH_REQUEST, PORT_ENABLE},
};
use coresight::TraceId;

fn packets() -> Packets {
    let layout = if kani::any() { Layout::V1 } else { Layout::V2 };
    let id = TraceId::new(kani::any());
    kani::assume(id.is_some());
    Packets {
        flag_time: kani::any(),
        frequency_time: kani::any(),
        ..Packets::new(layout, id.unwrap())
    }
}
/// Opening sets the chosen types, repeats no request and keeps the rest.
#[kani::proof]
fn control() {
    let (p, old) = (packets(), kani::any::<u32>());
    let l = p.layout;
    let v = p.control(old);
    assert!(v & PORT_ENABLE != 0);
    assert_eq!(v & (FLUSH_REQUEST | l.frequency_request()), 0);
    assert_eq!(v & l.flag_type() != 0, p.flag_time);
    assert_eq!(v & l.frequency_type() != 0, p.frequency_time);
    let own = p.stable() | FLUSH_REQUEST | l.frequency_request();
    assert_eq!((v ^ old) & !own, 0);
}
/// All fields of a layout are distinct bits.
#[kani::proof]
fn distinct_fields() {
    let p = packets();
    let l = p.layout;
    let fields = [
        PORT_ENABLE,
        FLUSH_REQUEST,
        FLUSH_DONE,
        l.frequency_request(),
        l.flag_type(),
        l.frequency_type(),
    ];
    assert_eq!(fields.iter().sum::<u32>().count_ones(), 6);
}
