use crate::{
    Demand, Mode,
    rate::{Change, Clock, MAX_BANDWIDTH, MAX_RATE, RATES, Votes, round},
    regs::ctrl,
};
use interconnect::Bandwidth;

/// A rate is never rounded down by more than the part below one MHz.
#[kani::proof]
#[kani::unwind(11)]
fn rounding() {
    let hz: u32 = kani::any();
    match round(hz) {
        Ok(v) => {
            assert!(hz <= MAX_RATE);
            assert!(u32::from(v) >= hz / 1_000_000 && u32::from(v) <= 650);
            assert!(hz <= RATES[0] || u32::from(v) > 19);
        }
        Err(_) => assert!(hz > MAX_RATE),
    }
}
fn votes() -> Votes {
    let [average, peak]: [u16; 2] = kani::any();
    let path: [u64; 2] = kani::any();
    Votes {
        clock: Clock { average, peak },
        path: Bandwidth {
            average: path[0],
            peak: path[1],
        },
    }
}
/// What is voted during a frame covers the frame before and this one.
#[kani::proof]
fn overlap() {
    let (old, new) = (votes(), votes());
    let now = match Change::between(old, new) {
        Change::Same | Change::Down => old,
        Change::Up => new,
        Change::Mixed => old.both(new),
    };
    for v in [old, new] {
        assert!(now.clock.average >= v.clock.average && now.clock.peak >= v.clock.peak);
        assert!(now.path.average >= v.path.average && now.path.peak >= v.path.peak);
    }
}
/// Accepted demands stay within the limits.
#[kani::proof]
#[kani::unwind(11)]
fn limits() {
    let any = || {
        if kani::any() {
            Demand::Most
        } else {
            Demand::Frame {
                sum: kani::any(),
                clock: kani::any(),
                bandwidth: kani::any(),
            }
        }
    };
    let (a, b) = (any(), any());
    if let Ok(v) = Votes::calculate(a, [b].into_iter()) {
        assert!(v.clock.average <= 650 && v.clock.peak <= 650);
        assert!(v.path.average <= MAX_BANDWIDTH && v.path.peak <= MAX_BANDWIDTH);
        if a == Demand::Most {
            assert!(v.clock.peak == 650 && v.path.peak == MAX_BANDWIDTH);
        }
    }
}
/// The setup word keeps its fields apart.
#[kani::proof]
fn setup() {
    let (interface, sleep): (u8, bool) = (kani::any(), kani::any());
    kani::assume(interface < 13);
    let (mode, wait) = match kani::any::<u8>() {
        0 => (Mode::Command { interface, sleep }, 0),
        1 => (Mode::Video { interface, sleep }, 1),
        _ => (Mode::Writeback, 0),
    };
    let v = mode.setup();
    let source = if mode == Mode::Writeback {
        14
    } else {
        interface
    };
    assert_eq!(v >> 4 & 15, source.into());
    assert_eq!(v >> 1 & 3, wait);
    assert_eq!(v & ctrl::SLEEP != 0, sleep && mode != Mode::Writeback);
    assert_eq!(v & !0x1ff, 0);
    assert!(v & ctrl::GATE != 0);
}
