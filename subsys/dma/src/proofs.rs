//! Bounded cyclic geometry and FIFO arithmetic.
use crate::{Cyclic, Peripheral};
use hw::{BusAddr, Segment};
#[kani::proof]
fn fifo_bursts_fit() {
    let fifo = Peripheral {
        addr: BusAddr(kani::any()),
        width: kani::any(),
        burst: kani::any(),
    };
    assert!(fifo.burst_bytes() <= 255 * 255);
    assert_eq!(fifo.burst_bytes() == 0, fifo.width == 0 || fifo.burst == 0);
}
#[kani::proof]
fn ring_completion_is_previous() {
    let base = u64::from(kani::any::<u32>());
    let len = 1 << kani::any::<u8>().min(15);
    let ring = Cyclic {
        buffer: Segment::new(BusAddr(base), len * 4),
        period: len,
    };
    let current = u32::from(kani::any::<u16>());
    kani::assume(current <= len * 4);
    let part = ring.completed(BusAddr(base + u64::from(current))).unwrap();
    assert!(part.addr.0 >= base && part.end() <= ring.buffer.end());
    assert_eq!(part.len, len);
    if current < len {
        assert_eq!(part.end(), ring.buffer.end());
    }
}

#[kani::proof]
#[kani::unwind(10)]
fn immediate_lengths() {
    let n = (kani::any::<u8>() % 10) as usize;
    let bytes: [u8; 9] = kani::any();
    let value = crate::gpi::Inline::new(&bytes[..n]);
    assert_eq!(value.is_some(), n > 0 && n <= 8);
    if let Some(v) = value {
        let (w, len) = v.parts();
        let i = (kani::any::<u8>() & 7) as usize;
        assert_eq!(len as usize, n);
        assert_eq!(w.to_le_bytes()[i], if i < n { bytes[i] } else { 0 });
    }
}

/// Lengths and placement for every remainder, with and without whole
/// units. The GENI tests check the contents on the wire.
#[kani::proof]
#[kani::unwind(3)]
fn split_covers_the_payload() {
    use crate::gpi::{Split, Tx};
    let n = kani::any::<u8>() & 31;
    let bytes = [0; 32];
    let map = Segment::new(BusAddr(kani::any()), u32::from(n));
    kani::assume(map.addr.0 < 1 << 48);
    let Some(split) = Split::new(map, &bytes[..n as usize]) else {
        assert!(n == 0 || map.addr.0 & 15 != 0);
        return;
    };
    assert!(n != 0 && map.addr.0 & 15 == 0);
    // No loop over the parts: the solver would follow its iterator for most
    // of the time.
    let [unit, first, second] = Tx::Split(split).parts();
    let mut at = 0;
    match unit {
        Some(Tx::Buffer(s)) => {
            assert_eq!(s.addr, map.addr);
            assert!(s.len % 16 == 0);
            at += s.len;
        }
        None => {}
        _ => unreachable!(),
    }
    for part in [first, second] {
        match part {
            Some(Tx::Immediate(i)) => at += u32::from(i.parts().1),
            None => {}
            _ => unreachable!(),
        }
    }
    assert_eq!(at, u32::from(n));
    assert_eq!(Tx::Split(split).bytes(), at);
}

#[kani::proof]
#[kani::unwind(17)]
fn bam_command_elements() {
    use crate::bam::Command;
    let target: u32 = kani::any();
    let value: u32 = kani::any();
    let mask: u32 = kani::any();
    let dst = BusAddr(kani::any());
    let write = Command::write(target, value, mask);
    assert_eq!(write.value(), Some((value, mask)));
    assert_eq!(Command::decode(write.encode()), Some(write));
    let read = Command::read(target, dst);
    assert_eq!(read.is_some(), dst.is_aligned(4) && dst.0 < 1 << 36);
    if let Some(command) = read {
        assert_eq!(command.address(), target & 0x00ff_ffff);
        assert_eq!(command.destination(), Some(dst));
        assert_eq!(Command::decode(command.encode()), Some(command));
    }
}

#[kani::proof]
#[kani::unwind(9)]
fn bam_extended_address() {
    use crate::bam::{Descriptor, Flags, Pipe};
    let descriptor = Descriptor::new(
        Segment::new(BusAddr(kani::any()), kani::any()),
        Flags(kani::any()),
    );
    let pipe = if kani::any() {
        Pipe::Consumer
    } else {
        Pipe::Producer
    };
    if let Ok(raw) = descriptor.encode(pipe) {
        assert_eq!(Descriptor::decode(raw), descriptor);
        assert!(descriptor.segment.end() <= 1 << 36);
        if descriptor.flags.contains(Flags::CMD) {
            assert_eq!(pipe, Pipe::Consumer);
            assert_eq!(descriptor.segment.len % 16, 0);
            assert!(!descriptor.flags.contains(Flags::EOT));
        }
        if descriptor.segment.len == 0 {
            assert!(descriptor.flags.contains(Flags::CMD | Flags::UNLOCK));
        }
        assert!(!descriptor.flags.contains(Flags::LOCK | Flags::UNLOCK));
    }
}

#[kani::proof]
fn staging_ranges() {
    let a: u64 = kani::any();
    let b: u64 = kani::any();
    let len: usize = kani::any();
    let payloads = crate::Payloads {
        tx: hw::dma::HostDma::new([0; 8], BusAddr(a)),
        rx: hw::dma::HostDma::new([0; 8], BusAddr(b)),
    };
    if payloads.validate().is_ok() {
        assert!(a + 8 <= b || b + 8 <= a);
        assert_eq!(payloads.source(len).is_ok(), len >= 1 && len <= 8);
        assert_eq!(payloads.target(len).is_ok(), len >= 1 && len <= 8);
    } else {
        assert!(a.checked_add(8).is_none() || b.checked_add(8).is_none() || a.abs_diff(b) < 8);
    }
}
