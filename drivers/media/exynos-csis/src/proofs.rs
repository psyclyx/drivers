//! Packet selection, lane grouping, frame and interrupt fields.
use crate::{Interleave, Irq, PhyStatus, Receiver, Revision, Stream, Summary, regs, wire};
use csi2::{DataType, Lanes, Link, PacketId, Phy};

fn packet() -> PacketId {
    PacketId::new(
        kani::any::<u8>() & 31,
        DataType::new(kani::any::<u8>() & 63).unwrap(),
    )
    .unwrap()
}

#[kani::proof]
fn encodes_all_supported_identifiers() {
    let id = packet();
    let stream = Stream::new(id, kani::any(), kani::any());
    let rev = if kani::any() {
        Revision::V54
    } else {
        Revision::V80
    };
    if let Ok(words) = stream.words(rev) {
        assert_ne!(stream.width, 0);
        assert_ne!(stream.height, 0);
        assert_eq!(words.format & !regs::FILTER, 0);
        assert_eq!(words.format >> 16, u32::from(id.vc()));
        assert_eq!((words.format >> 2) & 63, u32::from(id.dt().bits()));
        assert_eq!(words.size >> 16, u32::from(stream.height));
        assert_eq!(words.size & 0xffff, u32::from(stream.width));
        assert_eq!(words.sync, 0);
    }
}

#[kani::proof]
fn interleave_comparisons() {
    let a = packet();
    let b = packet();
    assert!(Interleave::ChannelZero.matches(a, b));
    assert_eq!(Interleave::Both.matches(a, b), a == b);
    assert_eq!(Interleave::DataType.matches(a, b), a.dt() == b.dt());
    assert_eq!(Interleave::VirtualChannel.matches(a, b), a.vc() == b.vc());
}

#[kani::proof]
#[kani::unwind(6)]
fn enabled_physical_lanes() {
    let phy = if kani::any() { Phy::Cphy } else { Phy::Dphy };
    let n: usize = kani::any();
    kani::assume(n > 0 && n <= phy.limit() as usize);
    let lanes = Lanes::new(phy, &[0, 1, 2, 3][..n]).unwrap();
    let (mode, data) = wire::lane_words(Link::new(lanes, 1).unwrap()).unwrap();
    assert_eq!(mode & regs::TRIOS != 0, phy == Phy::Cphy);
    assert_eq!((mode >> 8) & 3, (n - 1) as u32);
    assert!(data > 0 && data < 16);
    if phy == Phy::Dphy {
        assert_eq!(data.count_ones(), n as u32);
    } else {
        assert_eq!(data, if n == 3 { 15 } else { 3 });
    }
}

#[kani::proof]
fn error_and_frame_masks_are_disjoint() {
    let a: u32 = kani::any();
    let b: u32 = kani::any();
    let irq = Irq {
        receiver: Receiver(a & 0x01ff_f1ff),
        summary: Summary(b & 0x7f),
        start: kani::any(),
        end: kani::any(),
        line: kani::any(),
        debug: kani::any(),
        ..Irq::default()
    };
    assert_eq!(irq.has_errors(), a & 0x01ff_f1ff != 0 || b & 0x78 != 0);
    assert_eq!(irq.receiver.invalid(), ((a >> 12) & 15) as u8);
    assert_eq!(irq.receiver.sot(), ((a >> 16) & 15) as u8);
    assert_eq!(irq.receiver.sync(), ((a >> 20) & 15) as u8);
}

#[kani::proof]
fn standby_ignores_inactive_lanes() {
    let v: u32 = kani::any();
    let data = kani::any::<u32>() & 15;
    let status = PhyStatus(v);
    assert_eq!(status.idle(data), data & !(v >> 4) & !(v >> 8) == 0);
    assert_eq!(status.clock_stopped(), v & 1 != 0);
    assert_eq!(status.clock_ulps(), v & 2 != 0);
}

#[kani::proof]
fn packet_geometry_respects_native_counts() {
    let dt = csi2::DataType::new(kani::any::<u8>() & 63).unwrap();
    let id = csi2::PacketId::new(0, dt).unwrap();
    let count: u16 = kani::any();
    kani::assume(count > 0);
    if let Ok(width) = crate::wire::packet_width(id, count) {
        assert!(width != 0);
        if dt.bits() == 0x12 || (0x30..=0x37).contains(&dt.bits()) {
            assert!(width == count);
        } else {
            let raw = dt.raw().unwrap();
            assert!(raw.word_count(u32::from(width)) == Some(count));
        }
    }
}
