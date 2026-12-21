//! Mapped producer and observer invariants.
use super::{BAD, Buffer, Cyclic, Direction, Flow, Mapped, Snapshot};
use hw::{BusAddr, Kind, Segment};

const PCM: Buffer = Buffer {
    bytes: 32,
    period: 8,
};
fn empty(flow: Flow) -> Snapshot {
    let counter = kani::any();
    Snapshot {
        generation: 1,
        channel: 0,
        flow,
        buffer: Segment::new(BusAddr(4096), 64),
        tx: counter,
        rx: counter,
        cursor: kani::any::<u32>() % 64,
    }
}
#[kani::proof]
fn wrapped_capture_conserves_all_bytes() {
    let start = empty(Flow::Input);
    let cap = Mapped::new(start, Direction::Capture, PCM, 4, false).unwrap();
    let n: u32 = kani::any();
    let next = Snapshot {
        tx: start.tx.wrapping_add(n),
        ..start
    };
    let w = cap.window(next).unwrap();
    assert_eq!(w.bytes() + w.lost(), n);
    assert!(w.bytes() <= 64 && w.offset() < 64);
    let (a, b) = w.split();
    assert_eq!(a + b, w.bytes() as usize);
    assert_eq!((w.offset() + w.bytes()) % 64, (start.cursor + n % 64) % 64);
    assert_eq!(w.progress().bytes, u64::from(n));
    assert_eq!(w.progress().periods, u64::from(n / 8));
}
#[kani::proof]
fn decoder_never_primes_beyond_the_ring_or_buffer() {
    let seen = Snapshot {
        buffer: Segment::new(BusAddr(4096), kani::any()),
        rx: kani::any(),
        cursor: kani::any(),
        ..empty(Flow::Output)
    };
    if let Ok(m) = Mapped::new(seen, Direction::Playback, PCM, 1, true) {
        let w = m.window(seen).unwrap();
        assert!(w.bytes() <= 32);
        assert!(seen.advanced(w.bytes()).is_some());
        assert_eq!(w.bytes(), 32.min(seen.buffer.len - seen.pending()));
    }
}

struct Rejected(Snapshot);
impl Cyclic for Rejected {
    type Error = Kind;
    fn snapshot(&self) -> Result<Snapshot, Kind> {
        Ok(self.0)
    }
    fn publish(&mut self, _: Snapshot, _: u32) -> Result<(), Kind> {
        Err(Kind::Gone)
    }
}
#[kani::proof]
fn rejection_preserves_the_exact_window() {
    let seen = empty(Flow::Output);
    let mut m = Mapped::new(seen, Direction::Playback, PCM, 1, true).unwrap();
    let mut peer = Rejected(seen);
    let w = m.observe(&peer).unwrap();
    assert_eq!(m.complete(&mut peer, w), Err(crate::Error::Gone));
    assert_eq!(m.observe(&peer), Ok(w));
    assert_eq!(m.observed(), 0);
}
#[kani::proof]
fn competing_consumers_cannot_move_the_capture_origin() {
    let start = empty(Flow::Input);
    let m = Mapped::new(start, Direction::Capture, PCM, 4, false).unwrap();
    let rx: u32 = kani::any();
    if rx != start.rx {
        assert_eq!(m.window(Snapshot { rx, ..start }), Err(BAD));
    }
}
