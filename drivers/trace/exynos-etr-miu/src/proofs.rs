//! Transfer and USB descriptor invariants.
use crate::{
    Function, Ports,
    wire::{TRANSFER, USB2_BYTES, USB3_BYTES},
};
use hw::BusAddr;
use usb::Speed;
#[kani::proof]
fn ports() {
    let data = BusAddr(kani::any());
    let descriptors = BusAddr(kani::any());
    if let Ok(w) = (Ports { data, descriptors }).words() {
        let end = data.0 + u64::from(TRANSFER);
        let link_end = descriptors.0 + 32;
        assert!(end <= descriptors.0 || link_end <= data.0);
        assert!(descriptors.0 % 16 == 0 && data.0 % 4 == 0);
        assert_eq!(u64::from(w[0]) | (u64::from(w[1]) << 32), data.0);
        assert_eq!(u64::from(w[4]) | (u64::from(w[5]) << 32), descriptors.0);
        assert_eq!(w[2], 65_536);
        assert_eq!(w[3], 0x15);
        assert_eq!(w[6], 0);
        assert_eq!(w[7], 0x81);
    }
}
fn speed() -> Speed {
    match kani::any::<u8>() {
        0 => Speed::Low,
        1 => Speed::Full,
        2 => Speed::High,
        3 => Speed::Super,
        _ => Speed::SuperPlus,
    }
}
#[kani::proof]
fn handoff() {
    let endpoint: u8 = kani::any();
    let speed = speed();
    let result = Function {
        interface: 0,
        endpoint,
    }
    .link(speed, Ports::GS101);
    assert_eq!(
        result.is_ok(),
        (1..=15).contains(&endpoint) && speed != Speed::Low
    );
    if let Ok(link) = result {
        assert!((3..=31).contains(&link.physical) && link.physical & 1 == 1);
        assert_eq!(link.physical >> 1, endpoint);
        assert!(matches!(link.max_packet, 64 | 512 | 1024));
    }
}
#[kani::proof]
#[kani::unwind(33)]
fn descriptors() {
    let mut buf = [0; USB3_BYTES];
    let n: u8 = kani::any();
    kani::assume(n as usize <= USB3_BYTES);
    let f = Function {
        interface: kani::any(),
        endpoint: kani::any(),
    };
    let speed = speed();
    let result = f.descriptors(speed, &mut buf[..n as usize]);
    if let Ok(size) = result {
        assert!(size <= n as usize);
        assert_eq!(
            size,
            if speed.is_superspeed() {
                USB3_BYTES
            } else {
                USB2_BYTES
            }
        );
        assert_eq!(buf[2], f.interface);
        assert_eq!(buf[11], f.interface);
        assert_eq!(buf[20], f.endpoint | 0x80);
    } else {
        assert!(buf.iter().all(|&x| x == 0));
    }
}
