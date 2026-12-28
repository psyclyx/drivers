//! Selection over any limits, and the tree check.
use crate::{Controller, Domain, Topology};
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
/// The last CPU never sleeps past a limit of any CPU, and takes a domain
/// down only with everybody idle.
#[kani::proof]
#[kani::unwind(10)]
fn last_cpu_respects_all_limits() {
    let mut c = Controller::<8>::new(Topology::CANOE, 0b1000_0001).unwrap();
    c.start(&hw::NopHal, Format::Extended, true).unwrap();
    let (a, b) = (limits(), limits());
    let first = c.enter(0, at(0), a).unwrap();
    assert!(first.domains() & 0b110 == 0);
    let last = c.enter(7, at(0), b).unwrap();
    if last.domains() & 0b100 != 0 {
        assert!(first.domains() == 1 && last.domains() == 0b110);
        let left = a.remaining_ns(at(0)).min(b.remaining_ns(at(0)));
        assert!(left >= 12_950_000);
        assert!(a.latency_us >= 4400 && b.latency_us >= 4400);
        assert!(last.state().unwrap().id == 0x0200_c354);
    }
}
/// Waking up brings back exactly the domains of the CPU.
#[kani::proof]
#[kani::unwind(10)]
fn wake_brings_domains_back() {
    let mut c = Controller::<8>::new(Topology::CANOE, 0b1000_0001).unwrap();
    c.start(&hw::NopHal, Format::Extended, kani::any()).unwrap();
    let first = c.enter(0, at(0), Limits::ANY).unwrap();
    let last = c.enter(7, at(0), Limits::ANY).unwrap();
    let down = c.down();
    let slept = kani::any();
    let up = if kani::any() {
        c.exit(first, slept).unwrap()
    } else {
        c.exit(last, slept).unwrap()
    };
    assert!(up & !down == 0);
    assert!(up & 0b100 == down & 0b100);
    assert!(c.down() == down & !up);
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
