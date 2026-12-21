use crate::{Endpoint, Error, Frame, Idle, Link, Sync, Timing};

#[kani::proof]
fn physical_width_and_slot_bounds() {
    let slots: u8 = kani::any();
    let width: u8 = kani::any();
    let slot: u8 = kani::any();
    if let Ok(frame) = Frame::new(Timing::DSP_A, 48_000, slots, width) {
        assert_eq!(frame.bclk(), 48_000 * u32::from(slots) * u32::from(width));
        assert!(frame.bytes() <= 512);
        assert_eq!(frame.offset(slot).is_ok(), slot < slots);
        if let Ok(offset) = frame.offset(slot) {
            assert!(offset + u16::from(width) <= frame.bits());
        }
    }
}
#[kani::proof]
fn bit_clock_overflow() {
    let rate: u32 = kani::any();
    let frame = Frame::new(Timing::DSP_B, rate, 64, 64);
    if rate == 0 {
        assert_eq!(frame, Err(Error::Geometry))
    } else if rate > u32::MAX / 4096 {
        assert_eq!(frame, Err(Error::Clock))
    } else {
        assert_eq!(frame.unwrap().bclk(), rate * 4096)
    }
}
#[kani::proof]
fn occupied_slot_is_rejected() {
    let slots: u8 = kani::any();
    let slot: u8 = kani::any();
    let mask: u64 = kani::any();
    if let Ok(frame) = Frame::new(Timing::DSP_B, 1, slots, 1) {
        if let Ok(next) = frame.add(mask, slot) {
            assert_eq!(frame.add(next, slot), Err(Error::Slot));
            assert_eq!(next & !frame.mask(), 0);
            assert_eq!(next ^ mask, 1 << slot);
        }
    }
}
#[kani::proof]
fn stereo_format() {
    let slots: u8 = kani::any();
    let delay: u8 = kani::any();
    let t = Timing {
        sync: Sync::I2s,
        delay,
        ..Timing::I2S
    };
    assert_eq!(
        Frame::new(t, 1, slots, 32).is_ok(),
        slots == 2 && delay == 1
    );
}
#[kani::proof]
#[kani::unwind(6)]
fn shared_return_wire() {
    let a: u64 = kani::any();
    let b: u64 = kani::any();
    let frame = Frame::new(Timing::DSP_A, 1, 64, 16).unwrap();
    let host = Endpoint {
        frame,
        provider: true,
        rx: a | b,
        tx: 1,
        idle: Idle::Drive,
    };
    let one = Endpoint {
        frame,
        provider: false,
        rx: 1,
        tx: a,
        idle: Idle::Release,
    };
    let two = Endpoint { tx: b, ..one };
    let link = Link::check(host, &[one, two], false);
    if a & b == 0 {
        assert_eq!(link.unwrap().capture, a | b)
    } else {
        assert_eq!(link, Err(Error::Contention))
    }
}
#[kani::proof]
#[kani::unwind(19)]
fn sign_and_padding() {
    let sample: i16 = kani::any();
    let frame = Frame::new(Timing::DSP_B, 1, 2, 17).unwrap();
    let mut bits = [0xff; 5];
    frame.write(&mut bits, 1, 16, i32::from(sample)).unwrap();
    assert_eq!(frame.read(&bits, 1, 16).unwrap(), i32::from(sample));
    assert_eq!(bits[0], 255);
    assert_eq!(bits[1], 255);
    assert_eq!(bits[2] & 128, 128);
    assert_eq!(bits[4] & 127, 63);
}
