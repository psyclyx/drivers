//! Scalar widths, masks, linear-window bounds and focus travel.
use crate::{Addressing, Frame, FrameQueue, Identity, Motor, Register, Width};

fn width() -> Width {
    match kani::any::<u8>() & 3 {
        0 => Width::U8,
        1 => Width::U16,
        2 => Width::U24,
        _ => Width::U32,
    }
}

#[kani::proof]
#[kani::unwind(6)]
fn scalar_round_trip() {
    let w = width();
    let n: u32 = kani::any();
    let packed = w.pack(n);
    assert_eq!(packed.is_ok(), n <= w.mask());
    if let Ok(raw) = packed {
        assert_eq!(raw.bytes().len(), w.bytes());
        assert_eq!(w.unpack(raw.bytes()), Ok(n));
    }
}

#[kani::proof]
fn spi_direction_bit_is_disjoint() {
    let w = if kani::any() { Width::U8 } else { Width::U16 };
    let n: u32 = kani::any();
    let write: bool = kani::any();
    let packed = w.address(n, true, write);
    assert_eq!(packed.is_ok(), n <= w.last(true));
    if let Ok(raw) = packed {
        assert_eq!(raw.bytes()[0] & 0x80 != 0, write);
    }
}

#[kani::proof]
fn normalized_identity() {
    let reg = Register::new(0, width());
    let id = Identity {
        reg,
        mask: kani::any(),
        expected: 0,
    };
    let raw: u32 = kani::any();
    let m = id.effective();
    assert_ne!(m, 0);
    assert_eq!(id.extract(raw) << m.trailing_zeros(), raw & m);
}

#[kani::proof]
fn linear_whole_range_fits() {
    let offset: u32 = kani::any();
    let len: usize = kani::any();
    let last: u32 = kani::any();
    let mode = Addressing::Linear;
    if mode.check(offset, len, last, 1).is_ok() {
        assert_ne!(len, 0);
        let done: usize = kani::any();
        kani::assume(done < len);
        let next = mode.next(offset, done).unwrap();
        assert!(next >= offset && next <= last);
    }
}

#[kani::proof]
fn focus_makes_progress() {
    let mut m = Motor::AK7375;
    m.step = kani::any();
    kani::assume(m.step > 0);
    let from: u16 = kani::any();
    let to: u16 = kani::any();
    let next = m.next(from, to);
    assert!(next.abs_diff(from) <= m.step);
    assert!(from == to || next.abs_diff(to) < from.abs_diff(to));
    assert!(from != to || next == to);
}

#[kani::proof]
fn focus_fields_fit() {
    let mut m = Motor::AK7375;
    m.max = kani::any();
    m.dac.width = width();
    m.fixed = kani::any();
    m.shift = kani::any();
    let pos: u16 = kani::any();
    if let Ok(w) = m.encode(pos) {
        assert!(pos <= m.max);
        assert!(w.value <= m.dac.width.mask());
        assert_eq!((w.value & !m.fixed) >> m.shift, u32::from(pos));
        assert_eq!(w.value & m.fixed, m.fixed);
    }
}

#[kani::proof]
#[kani::unwind(5)]
fn frame_slot_requires_full_id() {
    let mut q = FrameQueue::<4>::new();
    let id: u64 = kani::any();
    kani::assume(id > 0);
    let other: u64 = kani::any();
    let frame = Frame {
        id,
        hold: None,
        commands: &[],
    };
    assert!(q.enqueue(frame).is_ok());
    assert_eq!(q.take(other).is_some(), other == id);
    assert_eq!(q.take(id).is_some(), other != id);
}

#[kani::proof]
fn ois_profiles_and_enable() {
    use crate::lc898128::{Command, Mode};
    let n: u32 = kani::any();
    let mode = Mode::from_raw(n);
    assert_eq!(mode.is_some(), n < 8);
    if let Some(mode) = mode {
        let op = Command::Mode(mode).encode();
        assert_eq!(op.reg.offset, 0xf013);
        assert_eq!(op.value, n);
    }
    let retain: bool = kani::any();
    let drift: bool = kani::any();
    let op = Command::Enable { retain, drift }.encode();
    assert_eq!(op.reg.offset, 0xf012);
    assert_eq!(op.value & 1, 1);
    assert_eq!(op.value & 2 != 0, retain);
    assert_eq!(op.value & 4 != 0, drift);
    assert!(op.value < 8);
}

#[kani::proof]
fn dsp_startup_fields() {
    let first: u32 = kani::any();
    let second: u32 = kani::any();
    let metadata = crate::lc898128::Info::decode(first, second);
    assert_eq!(
        first,
        u32::from_be_bytes([
            metadata.vendor,
            metadata.user,
            metadata.model,
            metadata.version
        ])
    );
    assert_eq!(
        second,
        u32::from_be_bytes([
            metadata.calibration,
            metadata.revision,
            metadata.actuator,
            metadata.gyro
        ])
    );
}

#[kani::proof]
#[kani::unwind(6)]
fn sequenced_message_fits_with_exact_register_prefix() {
    let address = width();
    let value = width();
    let offset: u32 = kani::any();
    let bits: u32 = kani::any();
    let op = Register::new(offset, value).set(bits);
    let mut data = [0; 8];
    let result = op.encode(address, false, &mut data);
    assert_eq!(
        result.is_ok(),
        offset <= address.mask() && bits <= value.mask()
    );
    if let Ok(end) = result {
        assert_eq!(end, address.bytes() + value.bytes());
        assert_eq!(address.unpack(&data[..address.bytes()]), Ok(offset));
        assert_eq!(value.unpack(&data[address.bytes()..end]), Ok(bits));
    }
}
