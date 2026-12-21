//! Channel isolation and frame retirement invariants.
use super::{
    Layout, Packing, Port, Raw10, Status,
    status::{Abort, Process, ReadError, Signals, WriteError},
};

#[kani::proof]
#[kani::unwind(3)]
fn channel_isolation() {
    let a = kani::any::<u8>();
    let b = kani::any::<u8>();
    if let (Some(i), Some(j)) = (Port::new(a), Port::new(b)) {
        let map = Layout::new(0, 0, &[i, j]);
        assert!(map.is_ok() == (a != b));
        if let Ok(map) = map {
            assert!(i.bit() & j.bit() == 0);
            assert!(map.mask().count_ones() == 2);
            let readers = usize::from(a >= 28) + usize::from(b >= 28);
            assert!(map.count() == 10 - readers);
        }
    }
}

#[kani::proof]
fn retirement_requires_both_events() {
    let status = Status {
        events: Signals {
            process: Process(kani::any()),
            abort: Abort(kani::any()),
            write: WriteError(kani::any()),
            read: ReadError(kani::any()),
            ..Signals::default()
        },
        overflow: Signals {
            process: Process(kani::any()),
            abort: Abort(kani::any()),
            ..Signals::default()
        },
    };
    if status.image_complete() {
        assert!(status.events.process.0 & 0x10 == 0x10);
        assert!(status.overflow.process.0 & 0x31 == 0);
        assert!(status.events.abort.0 == 0);
        assert!(status.events.read.0 == 0 && status.events.write.0 == 0);
    }
    if status.complete() {
        assert!(status.events.process.0 & 0x30 == 0x30);
        assert!(status.overflow.process.0 & 0x31 == 0);
        assert!(status.events.abort.0 == 0);
        assert!(status.events.read.0 == 0 && status.events.write.0 == 0);
        assert!(!status.aborted());
    }
    if status.aborted() {
        assert!(status.events.abort.0 & 3 == 3);
        assert!(status.overflow.abort.0 & 3 == 0);
    }
}

#[kani::proof]
fn raw10_packet_and_stride() {
    let link: u8 = kani::any();
    let width: u16 = kani::any();
    let height: u16 = kani::any();
    let words: bool = kani::any();
    let storage = if words {
        Packing::Lsb16
    } else {
        Packing::Packed
    };
    let result = Raw10::new(link, width, height, storage);
    let valid = link < 12 && height != 0 && width != 0 && width <= 52428 && width & 3 == 0;
    assert_eq!(result.is_ok(), valid);
    if let Ok(frame) = result {
        let bytes = if words {
            u32::from(width) * 2
        } else {
            u32::from(width) * 5 / 4
        };
        assert_eq!(frame.row_bytes(), bytes);
        if let Ok(s) = frame.surface(kani::any()) {
            assert!(s.pitch >= bytes && s.pitch - bytes < 32);
            assert!(s.pitch & 31 == 0 && s.rows == u32::from(height));
            let end = s.offset + s.bytes().unwrap();
            assert!(end > s.offset);
        }
    }
}

#[kani::proof]
#[kani::unwind(2)]
fn image_pointer_owns_two_words() {
    let Some(port) = Port::new(kani::any()) else {
        return;
    };
    let origin: usize = kani::any();
    if let Ok(tree) = Layout::new(0, origin, &[port]) {
        let p = tree.image_pointer(port);
        assert_eq!(p.is_ok(), port.index() < 7);
        if let Ok(p) = p {
            let bank = origin + (usize::from(port.index()) + 1) * 1024;
            assert_eq!(p.low.offset, bank + 448);
            assert_eq!(p.high.unwrap().offset, p.low.offset + 4);
            assert!(p.high.unwrap().offset + 4 <= origin + Layout::BYTES);
        }
    }
}

#[kani::proof]
#[kani::unwind(2)]
fn raw10_arm_checks_both_address_words_before_commit() {
    use super::{Channel, Surface};
    use crate::{Buffer, Check, Direction, Entry};
    use hw::{BusAddr, dma::HostDma};
    let Some(port) = Port::image(kani::any()) else {
        return;
    };
    let layout = Layout::new(0, 0, &[port]).unwrap();
    let p = layout.image_pointer(port).unwrap();
    let address = kani::any::<u64>() & !31;
    let d = HostDma::new([0; 32], BusAddr(address));
    let b = Buffer::new(d, Direction::FromDevice).unwrap();
    let image = Surface {
        offset: 0,
        pitch: 32,
        rows: 1,
    };
    let channel = Channel::new(port, p, b, image).unwrap();
    let [
        Entry::Write(lo, a),
        Entry::Write(hi, b),
        Entry::Assert(c),
        Entry::Assert(d),
        Entry::Write(en, 1),
        Entry::Write(cfg, 1),
    ] = channel.arm(layout).unwrap()
    else {
        panic!()
    };
    assert_eq!(lo, p.low);
    assert_eq!(Some(hi), p.high);
    let mask = u64::from(u32::MAX);
    assert_eq!(c, Check::new(lo, mask, address & mask));
    assert_eq!(d, Check::new(hi, mask, address >> 32));
    assert_eq!(a, c.value);
    assert_eq!(b, d.value);
    let bank = 1024 * (usize::from(port.index()) + 1);
    assert_eq!(en.offset, bank + 0x140);
    assert_eq!(cfg.offset, bank + 0x1c);
}
