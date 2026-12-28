//! Selection over any limits, and the tree check.
use crate::{Domain, Idle, Timing, Topology};
use cpuidle::Limits;
use hw::Instant;
use smccc::psci::{Format, PowerState};

const fn at(ns: u64) -> Instant {
    Instant::from_nanos(ns)
}
fn limits() -> Limits {
    Limits {
        wake: if kani::any() {
            Some(at(kani::any()))
        } else {
            None
        },
        latency_us: kani::any(),
    }
}
/// The chosen state leaves in time, saves more than it costs before the next
/// wake-up, and is the deepest one that does.
#[kani::proof]
#[kani::unwind(3)]
fn a_state_keeps_the_limits() {
    let idle = || Idle {
        param: kani::any(),
        timing: Timing {
            entry_us: kani::any(),
            exit_us: kani::any(),
            minimum_us: kani::any(),
        },
    };
    let states = [idle(), idle()];
    let (now, l) = (at(kani::any()), limits());
    let left = l.remaining_ns(now);
    let good = |s: &Idle| {
        let t = s.timing;
        let need = (u64::from(t.entry_us) + u64::from(t.minimum_us)) * 1000;
        t.exit_us <= l.latency_us && need <= left
    };
    match crate::ctrl::deepest(&states, now, l) {
        Some(s) => {
            assert!(good(&s));
            assert!(s == states[1] || s == states[0] && !good(&states[1]));
        }
        None => assert!(!good(&states[0]) && !good(&states[1])),
    }
}
/// Every state of the chip is a state that keeps the context.
#[kani::proof]
#[kani::unwind(9)]
fn canoe_keeps_context() {
    let i: usize = kani::any();
    kani::assume(i < 8);
    let s = Topology::CANOE.cpus[i][0];
    let p = PowerState::decode(Format::Extended, s.param).unwrap();
    assert!(p.kind == smccc::psci::Kind::Standby);
    assert!(Topology::CANOE.leaf(i) == Some(usize::from(i >= 6)));
}
/// Two domains that share a CPU are never next to each other.
#[kani::proof]
#[kani::unwind(6)]
fn siblings_share_no_cpu() {
    let mask = || kani::any::<u64>() & 15;
    let parent = || if kani::any() { Some(kani::any()) } else { None };
    let list = [
        Domain {
            cpus: mask(),
            parent: parent(),
            states: &[],
        },
        Domain {
            cpus: mask(),
            parent: parent(),
            states: &[],
        },
    ];
    let ok = crate::table::tree(&list, 4);
    if ok && list[0].cpus & list[1].cpus != 0 {
        assert!(list[0].parent == Some(1));
        assert!(list[0].cpus & !list[1].cpus == 0);
    }
}
