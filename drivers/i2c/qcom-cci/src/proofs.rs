//! Command and FIFO bounds.

use crate::{Master, Queue, Timing, wire};

#[kani::proof]
fn fifo_word_count() {
    let n: u16 = kani::any();
    let words = wire::read_words(n);
    assert!(words >= 1 && words <= 16384);
    assert!(4 * words > u32::from(n));
    assert!(4 * words - u32::from(n) <= 4);
}

#[kani::proof]
fn master_irq_masks() {
    let m = if kani::any() { Master::M0 } else { Master::M1 };
    let q = if kani::any() {
        Queue::Priority
    } else {
        Queue::Sync
    };
    let other = if m == Master::M0 {
        Master::M1
    } else {
        Master::M0
    };
    assert!(m.report(q) & m.events() != 0);
    assert!(m.nack(q) & m.errors() != 0);
    assert!(m.start(q) < 16);
    assert_eq!(m.events() & other.events(), 0);
    assert_eq!(m.threshold() & other.threshold(), 0);
    assert_eq!(m.events() & m.halt_ack(), 0);
}

#[kani::proof]
fn timing_words() {
    let timing = Timing {
        high: kani::any(),
        low: kani::any(),
        stop_setup: kani::any(),
        start_setup: kani::any(),
        data_hold: kani::any(),
        start_hold: kani::any(),
        bus_free: kani::any(),
        read_hold: kani::any(),
        spike: kani::any(),
        stretch: kani::any(),
    };
    if let Ok([clock, setup, hold, free, misc]) = timing.words() {
        assert!(clock >> 16 > 0 && clock as u16 > 0);
        assert_eq!(clock >> 16, u32::from(timing.high));
        assert_eq!(setup as u16, timing.start_setup);
        assert_eq!(hold >> 16, u32::from(timing.data_hold));
        assert_eq!(free, u32::from(timing.bus_free));
        assert_eq!(misc >> 8, u32::from(timing.stretch));
        assert_eq!((misc >> 4) & 15, u32::from(timing.read_hold));
        assert_eq!(misc & 15, u32::from(timing.spike));
    }
}

#[kani::proof]
#[kani::unwind(13)]
fn packet_fields() {
    let data: [u8; 11] = kani::any();
    let n: usize = kani::any();
    kani::assume(n > 0 && n <= 11);
    let more: bool = kani::any();
    if let Ok((words, used)) = wire::packet(&data[..n], more) {
        assert!(used >= 1 && used <= 3);
        assert!(n < used * 4 && used * 4 <= n + 4);
        assert_eq!(words[0] & 15, 9);
        assert_eq!((words[0] >> 4) & 15, if more { 15 } else { n as u32 });
        let i: usize = kani::any();
        kani::assume(i < n);
        let b = i + 1;
        assert_eq!((words[b / 4] >> (b % 4 * 8)) as u8, data[i]);
    } else {
        assert!(more && n != 11);
    }
}

#[kani::proof]
fn short_wait_rounds_up() {
    let hz = if kani::any() { 19_200_000 } else { 37_500_000 };
    let delay: u16 = kani::any();
    kani::assume(delay != 0);
    let w = wire::wait_word(hz, u32::from(delay)).unwrap();
    let target = (hz / 100_000) * u32::from(delay);
    let actual = (w >> 4) * 10;
    assert_eq!(w & 15, 2);
    assert!(target <= actual && actual - target < 10);
}
