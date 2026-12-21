//! Transfer-ring extent and route identity validation.
use hw::BusAddr;
use usb::{DeviceHandle, Topology, host::IsochRing, wire::ch9::Speed};

const RING: IsochRing = IsochRing {
    slot: 3,
    endpoint: 0x89,
    dci: 19,
    speed: Speed::High,
    first: BusAddr(0x1000),
    segments: 2,
    per_segment: 256,
    max_packet: 192,
    cycle: true,
    free: 509,
};
#[test]
fn mapping_rejects_bad_shapes_and_aliases() {
    assert_eq!(RING.mapping().unwrap().end(), 0x3000);
    assert!(RING.matches(DeviceHandle(3), 0x89));
    assert!(!RING.matches(DeviceHandle(2), 0x89));
    assert!(!RING.matches(DeviceHandle(3), 9));
    for ring in [
        IsochRing {
            segments: u32::MAX,
            ..RING
        },
        IsochRing {
            per_segment: u32::MAX,
            ..RING
        },
        IsochRing {
            first: BusAddr(u64::MAX - 0xfff),
            ..RING
        },
        IsochRing {
            first: BusAddr(63),
            ..RING
        },
        IsochRing {
            per_segment: 1,
            ..RING
        },
        IsochRing {
            segments: 0,
            ..RING
        },
    ] {
        assert_eq!(ring.mapping(), None);
    }
}
#[test]
fn reserved_route_bits_and_invalid_parent() {
    let root = Topology::root(1);
    assert!(root.valid());
    let child = Topology {
        parent: Some(DeviceHandle(1)),
        parent_port: 28,
        depth: 1,
        route_string: root.child_route(28),
        ..root
    };
    assert!(child.valid());
    for route in [
        Topology::root(0),
        Topology {
            depth: 255,
            ..child
        },
        Topology {
            depth: 2,
            route_string: 0xf0,
            ..child
        },
        Topology {
            route_string: 0x1f,
            ..child
        },
        Topology {
            parent: None,
            ..child
        },
        Topology {
            parent_port: 1,
            ..child
        },
        Topology {
            tt: Some((DeviceHandle(1), 0, false)),
            ..child
        },
    ] {
        assert!(!route.valid());
        assert_ne!(route.child_route(0), u32::MAX);
    }
}
