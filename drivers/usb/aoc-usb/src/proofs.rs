//! Firmware ABI invariants.
use crate::{
    ctrl::reply,
    wire::{Command, Device, Ring},
};
use hw::BusAddr;

#[kani::proof]
fn accepts_only_empty_mapped_rings() {
    let ring = Ring {
        first: BusAddr(kani::any()),
        segments: kani::any(),
        per_segment: kani::any(),
        max_packet: kani::any(),
        cycle: kani::any(),
        free: kani::any(),
    };
    if ring.validate().is_ok() {
        let segments = u64::from(ring.segments);
        assert!(segments > 0 && ring.per_segment == 256);
        assert!(ring.first.0 != 0 && ring.first.0 % 64 == 0);
        assert!(ring.first.0.checked_add(segments * 4096 - 1).unwrap() <= u64::from(u32::MAX));
        assert_eq!(u64::from(ring.free), segments * 255 - 1);
        let index = u64::from(kani::any::<u32>());
        kani::assume(index < segments);
        let base = ring.first.0 + index * 4096;
        assert_eq!(base >> 16, (base + 4095) >> 16);
    }
}

#[kani::proof]
#[kani::unwind(20)]
fn device_fields_are_packed() {
    let device = Device {
        bus: kani::any(),
        slot: kani::any(),
        number: kani::any(),
    };
    let mut bytes = [0xff; 18];
    let counter: u8 = kani::any();
    let connected: bool = kani::any();
    let header = Command::Connection(Some(device), connected).encode(counter, &mut bytes);
    assert_eq!(header.is_ok(), device.valid());
    if header.is_ok() {
        assert_eq!(bytes[1], counter);
        assert_eq!(&bytes[8..10], &device.bus.to_le_bytes());
        assert_eq!(&bytes[10..14], &[device.number, 0, device.slot, 0]);
        assert_eq!(&bytes[14..], &[u8::from(connected), 0, 0, 0]);
    }
}

#[kani::proof]
#[kani::unwind(12)]
fn accept_only_matching_replies() {
    let bytes: [u8; 9] = kani::any();
    let counter: u8 = kani::any();
    let request = aoc_command::Header::command(counter, 280, 1).unwrap();
    assert_eq!(
        reply(&bytes, request) == Some(Ok(())),
        bytes[..8] == [0, counter, 9, 0, 24, 1, 0, 0]
    );
}

#[kani::proof]
fn endpoint_direction_excludes_control_and_reserved_bits() {
    use crate::Direction;
    let ep: u8 = kani::any();
    let dir = Direction::from_endpoint(ep);
    assert_eq!(dir == Some(Direction::Capture), (0x81..=0x8f).contains(&ep));
    assert_eq!(dir == Some(Direction::Playback), (1..=15).contains(&ep));
}
