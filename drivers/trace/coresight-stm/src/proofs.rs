//! Address, packet length and port-mask invariants.
use crate::{Packet, Port, Timing, wire};
#[kani::proof]
fn flags() {
    let channel: u16 = kani::any();
    let guaranteed: bool = kani::any();
    let port = Port {
        channel,
        timing: if guaranteed {
            Timing::Guaranteed
        } else {
            Timing::Invariant
        },
    };
    let timestamped = kani::any();
    let marked = kani::any();
    let data = port.offset(Packet::Data {
        timestamped,
        marked,
    });
    let flag = port.offset(Packet::Flag { timestamped });
    let trigger = port.offset(Packet::Trigger { timestamped });
    assert_eq!(data / 256, channel as usize);
    assert_eq!(flag / 256, channel as usize);
    assert_eq!(trigger / 256, channel as usize);
    assert_eq!(data & 128 == 0, guaranteed);
    assert_eq!(data & 8 == 0, timestamped);
    assert_eq!(data & 16 == 0, marked);
    assert!(data & 7 == 0 && flag & 7 == 0 && trigger & 7 == 0);
    assert!(data != flag && data != trigger && flag != trigger);
}
#[kani::proof]
fn native_width() {
    let len: usize = kani::any();
    let max: u8 = if kani::any() { 4 } else { 8 };
    let n = wire::width(len, max);
    assert!(n <= len && n <= max as usize);
    if len != 0 {
        assert!(n.is_power_of_two());
        assert!(2 * n > len || 2 * n > max as usize);
    } else {
        assert_eq!(n, 0)
    }
}
#[kani::proof]
fn assigned() {
    let port = Port::new(kani::any());
    let ports: u32 = kani::any();
    let mask: u32 = kani::any();
    let c = u32::from(port.channel);
    assert_eq!(
        port.validate(ports, mask).is_ok(),
        c < ports && (mask >> (c % 32)) & 1 != 0
    );
}
