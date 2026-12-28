//! Bounded proofs of the FIFO and command fields.
use crate::wire;

#[kani::proof]
fn rx_level_bounded() {
    let level: u32 = kani::any();
    let depth: u8 = kani::any();
    if let Some(bytes) = wire::rx_bytes(level, depth) {
        assert!(bytes <= 4 * usize::from(depth));
        assert_eq!((bytes + 3) / 4, (level & 0x01ff_ffff) as usize);
    }
}

#[kani::proof]
fn command_fields() {
    let addr: u8 = kani::any();
    let read: bool = kani::any();
    let more: bool = kani::any();
    let cmd = wire::i2c_command(addr, read, more);
    assert_eq!(cmd >> 27, if read { 2 } else { 1 });
    assert_eq!((cmd >> 9) & 127, u32::from(addr & 127));
    assert_eq!(cmd & 4 != 0, more);
    let vectors = wire::packing(more);
    assert_eq!(vectors[0] & 1, 0);
    assert_eq!(vectors[1] & 0x401, 0x400);
    assert_eq!(vectors[0] & 16 != 0, more);
}

#[kani::proof]
fn clock_fields() {
    let div: u32 = kani::any();
    if let Some(cfg) = wire::encode_clock(div) {
        assert_eq!(cfg & 15, 1);
        assert!((1..=4095).contains(&(cfg >> 4)));
        assert_eq!(cfg >> 4, div);
    } else {
        assert!(div == 0 || div > 4095);
    }
}

/// Both SM8850 tables fit the counter fields and leave time between the
/// edges.
#[kani::proof]
fn sm8850_i2c_clocks() {
    let hz: u32 = kani::any();
    let firmware = wire::i2c_timing_sm8850(hz);
    assert_eq!(firmware.is_some(), wire::i2c_timing(hz).is_some());
    if let Some((clk, counters)) = firmware {
        let (high, low, cycle) = (counters >> 20, counters >> 10 & 1023, counters & 1023);
        assert!(high > 0 && low > high && cycle >= high + low);
        // The counters alone run at most a tenth fast. The rise time of
        // the lines makes up for it.
        assert!((clk >> 4) * cycle * (hz / 100_000) >= 175);
    }
}

#[kani::proof]
fn holi_clocks() {
    let hz = if kani::any() {
        12_000_000
    } else {
        115_200 * 16
    };
    let source = if kani::any() { 19_200_000 } else { 7_372_800 };
    let divisor = wire::clock(source, hz).unwrap() >> 4;
    assert!(source / divisor <= hz);
    let speed = if kani::any() { 400_000 } else { 1_000_000 };
    let (clk, counters) = wire::i2c_timing(speed).unwrap();
    assert_eq!(clk, if speed == 400_000 { 33 } else { 17 });
    assert!(counters & 1023 >= ((counters >> 10) & 1023) + (counters >> 20));
}
