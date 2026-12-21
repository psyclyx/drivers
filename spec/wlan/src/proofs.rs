//! Bounded arithmetic checks.
use crate::{Band, Channel, Width, frame::Control};

#[kani::proof]
fn exact_channel() {
    let band = match kani::any::<u8>() % 3 {
        0 => Band::Ghz2,
        1 => Band::Ghz5,
        _ => Band::Ghz6,
    };
    if let Some(c) = Channel::new(band, kani::any()) {
        assert_eq!(Channel::from_mhz(c.mhz()), Some(c));
    }
}
#[kani::proof]
fn primary_remains_enabled() {
    let width = match kani::any::<u8>() % 3 {
        0 => Width::Mhz80,
        1 => Width::Mhz160,
        _ => Width::Mhz320,
    };
    let primary: u8 = kani::any();
    let mask: u16 = kani::any();
    if width.valid_mask(primary, mask) {
        let count = width.mhz() / 20;
        assert!(u16::from(primary) < count);
        assert_eq!(mask & (1 << primary), 0);
        assert_eq!(u32::from(mask) >> count, 0);
    }
}
#[kani::proof]
fn header_bounds() {
    let control = Control(kani::any());
    assert!(control.length() >= 4 && control.length() <= 36);
    if control.qos() {
        let end = if control.distribution() == 3 { 32 } else { 26 };
        assert!(control.length() >= end);
    }
}

#[kani::proof]
#[kani::unwind(16)]
fn radiotap_padding() {
    use crate::radiotap::{Flags, Packet, Status};
    let bytes: [u8; 50] = kani::any();
    let status = Status {
        flags: Flags(kani::any()),
        ..Status::default()
    };
    let n = usize::from(kani::any::<u8>());
    kani::assume(n <= bytes.len());
    if let Ok(packet) = Packet::from_status(status, &bytes[..n]) {
        let header = packet.frame.header().len();
        let data = packet.frame.payload().len();
        let crc = usize::from(packet.fcs.is_some()) * 4;
        assert_eq!(packet.fcs.is_some(), status.flags.contains(Flags::FCS));
        let padding = n - header - data - crc;
        assert!(padding < 4);
        assert!(padding == 0 || packet.status.flags.contains(Flags::PAD));
    }
}
#[kani::proof]
#[kani::unwind(50)]
fn radio_header_extent() {
    use crate::radiotap::{Ampdu, Encoding, MAX_HEADER, Rate, Status};
    let full = Status {
        tsf: Some(kani::any()),
        legacy: Some(kani::any()),
        frequency: Some(kani::any()),
        signal: Some(kani::any()),
        noise: Some(kani::any()),
        antenna: Some(kani::any()),
        rx_flags: 1,
        rate: Some(Rate {
            encoding: Encoding::Vht,
            mcs: Some(7),
            streams: Some(2),
            width: Some(Width::Mhz80),
            guard_ns: Some(400),
        }),
        ampdu: Some(Ampdu {
            reference: kani::any(),
            flags: 0,
            crc: Some(kani::any()),
        }),
        ..Status::default()
    };
    let mut bytes = [0; MAX_HEADER];
    let len = full.encode(&mut bytes).unwrap();
    assert_eq!(len, MAX_HEADER);
    assert_eq!(usize::from(u16::from_le_bytes([bytes[2], bytes[3]])), len);
}
