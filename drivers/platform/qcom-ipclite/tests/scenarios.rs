//! Setup, messages, locks and crashes against the other processors.
mod common;
use common::*;
use core::cell::RefCell;
use hw::Bound;
use hw::time::{ms, us};
use proptest::prelude::*;
use qcom_ipclite::{
    Config, Controller, Error, Event, Fault, Host, Hosts, Invalid, LOCKS, Signal, Status,
    Unsupported, Wait,
};
use qcom_ipclite_model::{Broken, Memory, Peer, Wires};
use std::collections::VecDeque;

const SOCCP: Host = Host::Soccp;
const MESSAGE: (Option<u32>, u32) = (Some(4), 0);

/// Every processor finds its way by the table of contents alone, and nothing
/// overlaps.
#[test]
fn everybody_finds_their_partition() {
    let mut w = cold(3);
    assert_eq!(Peer::boot(&w.mem, 4).unwrap_err(), Broken::NotYet);
    assert_eq!(w.ipc.status(SOCCP), Status::Absent);
    w.ipc.start(&w.mem);
    assert_eq!(w.wire.take(), [(None, Signal::Ready as u32)]);
    assert_eq!(w.ipc.status(Host::Apps), Status::Ready);
    for host in Host::ALL.into_iter().skip(1) {
        let taken = Config::CANOE.hosts.contains(host);
        match Peer::boot(&w.mem, host as u32) {
            Ok(mut peer) if taken => {
                let mut end = 0;
                for (at, len) in &peer.spans {
                    assert!(*at >= end, "{at:#x} overlaps");
                    end = at + len;
                }
                assert!(end + 0x1_0000 <= LEN);
                assert_eq!(end + 0x1_0000, Config::CANOE.hosts.bytes());
                assert_eq!(w.ipc.status(host), Status::Ready);
                w.ipc.send(&w.mem, host, 7 << 40 | host as u64).unwrap();
                peer.take(9);
                assert_eq!(peer.inbox, [7 << 40 | host as u64]);
            }
            Err(Broken::NoPair) if !taken => {
                let sent = w.ipc.send(&w.mem, host, 0);
                assert_eq!(sent, Err(Invalid::Host.into()));
            }
            other => panic!("{host:?}: {other:?}"),
        }
    }
    let region = w.ipc.region();
    assert_eq!(
        (region.offset, region.len, region.custom),
        (0x2000, 252 * 1024, 0x30)
    );
}

/// Lets the other side look at every fence, before what it orders is
/// ordered.
struct Looker<F>(Memory, RefCell<F>);
impl<F: FnMut(&Memory)> hw::Barrier for Looker<F> {
    fn fence(&self, f: hw::Fence) {
        (self.1.borrow_mut())(&self.0);
        self.0.fence(f);
    }
}

/// Whatever the other side sees of the setup, it never takes a half-written
/// table of contents for a whole one. If it comes up at once, that is not
/// forgotten either.
#[test]
fn seen_too_early() {
    let mut early = 0;
    for seed in 1..200 {
        let mut w = cold(seed);
        let mut up = false;
        let look = Looker(
            w.mem.clone(),
            RefCell::new(|m: &Memory| {
                for _ in 0..16 {
                    if up {
                        break;
                    }
                    match Peer::boot(m, 4) {
                        Ok(peer) => {
                            assert_eq!(peer.spans.len(), 25);
                            up = true;
                        }
                        Err(e) => assert!(matches!(e, Broken::NotYet | Broken::Checksum)),
                    }
                }
            }),
        );
        w.ipc.start(&look);
        drop(look);
        if up {
            early += 1;
            assert_eq!(w.ipc.status(SOCCP), Status::Ready);
        }
    }
    assert!(early > 20, "{early}");
}

/// The other side polls and does not wait for the interrupt.
#[test]
fn read_too_early() {
    for seed in 1..100 {
        let (mut w, peer) = ready(seed);
        let peer = RefCell::new(peer);
        let look = Looker(
            w.mem.clone(),
            RefCell::new(|_: &Memory| {
                peer.borrow_mut().take(1);
            }),
        );
        for n in 1..=40u64 {
            w.ipc.send(&look, SOCCP, n << 32 | n).unwrap();
        }
        drop(look);
        let mut peer = peer.into_inner();
        peer.take(99);
        assert!(peer.inbox.iter().copied().eq((1..=40).map(|n| n << 32 | n)));
    }
}

/// Nothing is sent before the other side is there.
#[test]
fn not_ready() {
    let mut w = cold(1);
    let stopped = Error::from(Invalid::Stopped);
    assert_eq!(w.ipc.send(&w.mem, SOCCP, 1), Err(stopped));
    assert_eq!(w.ipc.try_lock(0), Err(stopped));
    w.ipc.start(&w.mem);
    assert_eq!(w.ipc.send(&w.mem, SOCCP, 1), Err(Invalid::NotReady.into()));
    assert_eq!(w.ipc.status(SOCCP), Status::Waiting);
    let _ = w.wire.take();
    // It asks, and is answered.
    let answer = w.ipc.on_signal(&w.mem, SOCCP, Signal::Ready);
    assert_eq!(answer, Ok(Event::Answered));
    assert_eq!(w.wire.take(), [(Some(4), 1)]);
    // The broadcast comes back to this side and is not answered.
    let own = w.ipc.on_signal(&w.mem, Host::Apps, Signal::Ready);
    assert_eq!((own, w.wire.take()), (Ok(Event::Nothing), vec![]));
}

/// A queue holds 1023 messages, and full means full.
#[test]
fn a_full_queue() {
    let (mut w, mut peer) = ready(5);
    for n in 0..1023 {
        w.ipc.send(&w.mem, SOCCP, n).unwrap();
    }
    assert_eq!(w.ipc.send(&w.mem, SOCCP, 0), Err(Invalid::Full.into()));
    assert_eq!(w.wire.take(), vec![MESSAGE; 1023]);
    assert_eq!(peer.take(1), 1);
    w.ipc.send(&w.mem, SOCCP, 1023).unwrap();
    peer.take(usize::MAX);
    assert!(peer.inbox.iter().copied().eq(0..1024));
}

/// Messages to oneself go through one queue.
#[test]
fn loopback() {
    let (mut w, _) = ready(8);
    for n in 0..3000u64 {
        w.ipc.send(&w.mem, Host::Apps, n).unwrap();
        assert_eq!(w.ipc.receive(&w.mem, Host::Apps), Ok(Some(n)));
    }
    assert_eq!(w.ipc.receive(&w.mem, Host::Apps), Ok(None));
}

/// The other side writes nonsense.
#[test]
fn an_index_of_nonsense() {
    for index in [0x2000, 4, 0x1ffc, u32::MAX, 0x8000_0000] {
        let (mut w, peer) = ready(9);
        peer.go_mad(index);
        let mad = Error::from(Fault::Index(4));
        assert_eq!(w.ipc.send(&w.mem, SOCCP, 1), Err(mad));
        assert_eq!(w.ipc.receive(&w.mem, SOCCP), Err(mad));
        // The others are not affected, and it comes back.
        let _ = w.ipc.recover(&w.mem, SOCCP).unwrap();
        let mut peer = Peer::boot(&w.mem, 4).unwrap();
        w.ipc.send(&w.mem, SOCCP, 1).unwrap();
        peer.take(1);
        assert_eq!(peer.inbox, [1]);
    }
}

#[test]
fn locks() {
    let (w, peer) = ready(11);
    let bad = Error::from(Invalid::LockIndex);
    assert_eq!(w.ipc.try_lock(LOCKS), Err(bad));
    assert_eq!(w.ipc.try_lock(LOCKS - 1), Ok(true));
    assert!(!peer.lock(LOCKS - 1));
    assert_eq!(w.ipc.try_lock(LOCKS - 1), Ok(false), "not even by the same");
    assert!(peer.lock(0));
    assert_eq!(w.ipc.unlock(0), Err(Invalid::NotOwner.into()));
    w.ipc.unlock(LOCKS - 1).unwrap();
    assert_eq!(w.ipc.unlock(LOCKS - 1), Err(Invalid::NotOwner.into()));
    assert!(peer.lock(LOCKS - 1));

    // With patience.
    let s = sim::Sim::new(sim::FlatRegs::new(4), sim::DMA_BASE);
    let bound = Bound::new(ms(1), us(1));
    let late = s
        .run_within(ms(5), w.ipc.lock(&s, 0, bound))
        .expect("bounded");
    assert!(matches!(
        late,
        Err(Error::Timeout {
            waiting_for: Wait::Lock,
            ..
        })
    ));
    peer.unlock(0);
    let now = s
        .run_within(ms(5), w.ipc.lock(&s, 0, bound))
        .expect("bounded");
    assert_eq!(now, Ok(()));
}

/// A crash with everything in flight: messages both ways, locks, the
/// hardware lock.
#[test]
fn a_crash() {
    let (mut w, peer) = ready(13);
    let mut cdsp = Peer::boot(&w.mem, Host::Cdsp as u32).unwrap();
    for n in 0..5 {
        w.ipc.send(&w.mem, SOCCP, n).unwrap();
        w.ipc.send(&w.mem, Host::Cdsp, n).unwrap();
        assert!(peer.send(n));
        assert!(cdsp.send(n));
    }
    assert!(peer.lock(7) && cdsp.lock(8));
    assert_eq!(w.ipc.try_lock(9), Ok(true));
    peer.own_hwlock();
    let _ = w.wire.take();
    drop(peer);
    let left = w.ipc.recover(&w.mem, SOCCP).unwrap();
    assert!(left.release_hwlock);
    // Only those that are there are told.
    assert_eq!(w.wire.take(), [(Some(5), Signal::Crash as u32)]);
    assert_eq!(w.ipc.status(SOCCP), Status::Waiting);
    assert_eq!(w.ipc.send(&w.mem, SOCCP, 9), Err(Invalid::NotReady.into()));
    // Its locks are free, and nobody else's.
    assert_eq!(w.ipc.try_lock(7), Ok(true));
    assert_eq!(w.ipc.try_lock(8), Ok(false));
    w.ipc.unlock(9).unwrap();
    // Nor are the others' messages gone.
    cdsp.take(9);
    assert_eq!(cdsp.inbox, [0, 1, 2, 3, 4]);
    assert_eq!(w.ipc.receive(&w.mem, Host::Cdsp), Ok(Some(0)));

    let mut peer = Peer::boot(&w.mem, 4).unwrap();
    assert_eq!(w.ipc.status(SOCCP), Status::Ready);
    assert_eq!(w.ipc.receive(&w.mem, SOCCP), Ok(None));
    w.ipc.send(&w.mem, SOCCP, 77).unwrap();
    peer.take(9);
    assert_eq!(peer.inbox, [77]);
    let again = w.ipc.recover(&w.mem, SOCCP).unwrap();
    assert!(!again.release_hwlock);
    let own = w.ipc.recover(&w.mem, Host::Apps).map(|_| ());
    assert_eq!(own, Err(Invalid::Host.into()));
}

/// Deep sleep: the memory stays, everybody else starts afresh.
#[test]
fn deep_sleep() {
    let (mut w, peer) = ready(17);
    w.ipc.send(&w.mem, SOCCP, 1).unwrap();
    assert!(peer.lock(3));
    let region = w.ipc.region().offset;
    hw::DmaBuffer::write_u32_le(w.ipc.memory(), region, 0x1234);
    let _ = w.wire.take();
    w.ipc.pause();
    assert_eq!(w.ipc.send(&w.mem, SOCCP, 1), Err(Invalid::Stopped.into()));
    assert_eq!(w.ipc.receive(&w.mem, SOCCP), Err(Invalid::Stopped.into()));
    drop(peer);
    w.ipc.resume(&w.mem).unwrap();
    assert_eq!(w.ipc.resume(&w.mem), Err(Invalid::Stopped.into()));
    assert_eq!(w.wire.take(), [(None, Signal::Ready as u32)]);
    assert_eq!(w.ipc.status(SOCCP), Status::Waiting);
    assert_eq!(w.mem.remote(region), 0x1234);
    let mut peer = Peer::boot(&w.mem, 4).unwrap();
    assert!(peer.lock(3));
    w.ipc.send(&w.mem, SOCCP, 2).unwrap();
    peer.take(9);
    assert_eq!(peer.inbox, [2]);
}

#[test]
fn what_is_refused() {
    let try_with = |len, cfg| {
        let mem = Memory::new(len, 1);
        Controller::new(mem, Wires::default(), cfg).map(|_| ())
    };
    let small = Config::CANOE.hosts.bytes() - 1;
    assert_eq!(try_with(small, Config::CANOE), Err(Invalid::Memory.into()));
    for features in [0, 0xe, 0xb, 0x7] {
        let cfg = Config {
            features,
            ..Config::CANOE
        };
        let want = Unsupported::Features(features);
        assert_eq!(try_with(LEN, cfg), Err(want.into()));
    }
    let two = Hosts::new(&[Host::Soccp]);
    assert_eq!(two.each().count(), two.pairs());
    assert_eq!(two.pairs(), 2);
    assert_eq!(Config::CANOE.hosts.pairs(), 22);
}

/// Futures move between threads.
#[test]
fn futures_are_send_and_small() {
    #[allow(clippy::needless_pass_by_value, reason = "measured, not used")]
    fn measured(f: impl Future + Send) -> usize {
        size_of_val(&f)
    }
    #[derive(Debug)]
    struct Plain([u8; 16]);
    impl hw::DmaBuffer for Plain {
        fn bus_addr(&self) -> hw::BusAddr {
            hw::BusAddr(0)
        }
        fn len(&self) -> usize {
            LEN
        }
        fn read_bytes(&self, _: usize, dst: &mut [u8]) {
            dst.fill(self.0[0]);
        }
        fn write_bytes(&mut self, _: usize, _: &[u8]) {}
    }
    impl qcom_ipclite::Shared for Plain {
        fn compare_exchange(&self, _: usize, current: u32, _: u32) -> u32 {
            current
        }
        fn fetch_add(&self, _: usize, value: u32) -> u32 {
            value
        }
    }
    struct Deaf;
    impl qcom_ipclite::Bell for Deaf {
        fn ring(&mut self, _: qcom_ipclite::To, _: Signal) {}
    }
    let c = Controller::new(Plain([0; 16]), Deaf, Config::CANOE).unwrap();
    let n = measured(c.lock(&hw::NopHal, 0, Bound::new(ms(1), us(1))));
    println!("lock: {n} bytes");
    assert!(n < 512);
}

#[derive(Debug, Clone, Copy)]
enum Step {
    Send,
    TheirSend,
    Receive,
    TheirTake(usize),
    Crash,
}

fn step() -> impl Strategy<Value = Step> {
    prop_oneof![
        30 => Just(Step::Send),
        30 => Just(Step::TheirSend),
        20 => Just(Step::Receive),
        10 => (1..40usize).prop_map(Step::TheirTake),
        1 => Just(Step::Crash),
    ]
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(48))]
    /// Every message arrives once, whole and in order, whatever part of this
    /// side's writes the other one sees early.
    #[test]
    fn like_two_queues(seed in 1u64.., steps in prop::collection::vec(step(), 1..500)) {
        let (mut w, mut peer) = ready(seed);
        let (mut out, mut back) = (VecDeque::new(), VecDeque::new());
        for (n, s) in steps.into_iter().enumerate() {
            let message = (n as u64) << 32 | !(n as u64) & 0xffff_ffff;
            match s {
                Step::Send => {
                    w.ipc.send(&w.mem, SOCCP, message).unwrap();
                    prop_assert_eq!(w.wire.take(), [MESSAGE]);
                    out.push_back(message);
                }
                Step::TheirSend => {
                    prop_assert!(peer.send(message));
                    back.push_back(message);
                }
                Step::Receive => {
                    prop_assert_eq!(w.ipc.receive(&w.mem, SOCCP).unwrap(), back.pop_front());
                }
                Step::TheirTake(most) => {
                    peer.take(most);
                    for m in peer.inbox.drain(..) {
                        prop_assert_eq!(Some(m), out.pop_front());
                    }
                }
                Step::Crash => {
                    let _ = w.ipc.recover(&w.mem, SOCCP).unwrap();
                    out.clear();
                    back.clear();
                    peer = Peer::boot(&w.mem, 4).unwrap();
                    let _ = w.wire.take();
                }
            }
        }
    }
}
