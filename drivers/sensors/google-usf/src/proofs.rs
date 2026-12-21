//! Bounds, reporter identity, fragment order and clock translation.
use crate::{
    ClockPair, Compact,
    wire::{Assembly, Fragment, Frame, Key, Reply},
};

#[kani::proof]
fn compact_dimensions() {
    let data: [u8; 36] = kani::any();
    if let Ok(packet) = Compact::parse(&data) {
        assert!(packet.id != 0);
        assert!(packet.width() <= 1023);
        // Twenty bytes are exactly one row of three components. A
        // seventeen-byte header cannot leave integral rows in this buffer.
        assert!(packet.len() == 1 && packet.width() == 3);
        let row = packet.samples().next().unwrap();
        assert!(row.timestamp < 1 << 60);
        assert!(row.value(2).is_some() && row.value(3).is_none());
    }
}
#[kani::proof]
fn unaligned_row() {
    let mut data: [u8; 29] = kani::any();
    data[..4].copy_from_slice(&2u32.to_le_bytes());
    data[8..12].copy_from_slice(&7u32.to_le_bytes());
    data[14..17].copy_from_slice(&[1, 4, 0]);
    let packet = Compact::parse(&data).unwrap();
    let row = packet.samples().next().unwrap();
    assert!(row.value(0).unwrap().to_bits() == u32::from_le_bytes(data[25..].try_into().unwrap()));
    assert!(row.timestamp < 1 << 60);
}
#[kani::proof]
fn full_clock_domain() {
    let host_ns: u64 = kani::any();
    let hub_ns: u64 = kani::any();
    let stamp: u64 = kani::any();
    let translated = ClockPair { host_ns, hub_ns }.to_host(stamp);
    let exact = i128::from(host_ns) + i128::from(stamp) - i128::from(hub_ns);
    assert_eq!(translated, u64::try_from(exact).ok());
}
#[kani::proof]
fn midpoint() {
    let a: u64 = kani::any();
    let b: u64 = kani::any();
    let pair = ClockPair::midpoint(a, 0, b);
    assert_eq!(pair.is_some(), a <= b);
    if let Some(pair) = pair {
        assert_eq!(
            u128::from(pair.host_ns),
            (u128::from(a) + u128::from(b)) / 2
        );
    }
}
#[kani::proof]
fn fragment_placement() {
    let offset: u32 = kani::any();
    let total: u32 = kani::any();
    let mut memory = [0; 8];
    let mut state = Assembly::new(&mut memory);
    let first = Fragment {
        offset: 0,
        total: 8,
        bytes: &[4; 4],
    };
    assert_eq!(state.append(first), Ok(None));
    let next = Fragment {
        offset,
        total,
        bytes: &[5; 4],
    };
    let accepted = state.append(next);
    if offset == 4 && total == 8 {
        assert_eq!(accepted.unwrap().unwrap(), &[4, 4, 4, 4, 5, 5, 5, 5]);
    } else if offset == 0 && (4..=8).contains(&total) {
        assert!(accepted.is_ok());
    } else {
        assert!(accepted.is_err());
        assert_eq!(state.buffered(), 0);
    }
}
#[kani::proof]
fn fragment_budget() {
    let mtu: usize = kani::any();
    let size = Fragment::capacity(mtu);
    if mtu >= 72 {
        assert!(size > 0 && size <= mtu - 68 && size % 4 == 0);
    } else {
        assert_eq!(size, 0);
    }
}
#[kani::proof]
fn response_identity() {
    // FlatBufferBuilder C++ response. Vary exactly the transaction
    // identity and status fields across their full ranges.
    let mut packet = [
        0x0c, 0x00, 0x00, 0x00, 0x08, 0x00, 0x0c, 0x00, 0x04, 0x00, 0x08, 0x00, 0x08, 0x00, 0x00,
        0x00, 0x02, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x10, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x10, 0x00, 0x04, 0x00, 0x08, 0x00, 0x0c, 0x00, 0x0a,
        0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0xab, 0x72, 0x43, 0x65, 0x78, 0x56, 0x34, 0x12,
    ];
    let key = Key {
        opcode: kani::any(),
        request: kani::any(),
    };
    let status: u32 = kani::any();
    packet[48..52].copy_from_slice(&key.opcode.to_le_bytes());
    packet[52..56].copy_from_slice(&key.request.to_le_bytes());
    packet[56..60].copy_from_slice(&status.to_le_bytes());
    let parsed = Frame::parse(&packet);
    if key.request != 0 && key.opcode != 0 {
        let Frame::Response(reply) = parsed.unwrap() else {
            panic!()
        };
        assert_eq!(
            reply,
            Reply {
                key,
                status,
                payload: None
            }
        );
    } else {
        assert!(parsed.is_err());
    }
}

#[kani::proof]
fn fixed_point_clock() {
    let ticks: u64 = kani::any();
    let host_ns: u64 = kani::any();
    let stamp = aoc_command::clock::Stamp { ticks, host_ns };
    let product = u128::from(ticks) * 2_666_667;
    if let Some(value) = crate::ClockPair::from_aoc_24m576(stamp) {
        assert_eq!(value.host_ns, host_ns);
        let rounded = u128::from(value.hub_ns) << 16;
        assert!(rounded <= product + 0x8000 && product < rounded + 0x8000);
    } else {
        assert!(product + 0x8000 >= 1_u128 << 80);
    }
}
