//! Counted LPASS votes and the codec clock manager.
mod common;
use audioreach::prm::{self, Clock as Rate, Core, Resource, clock};
use common::{Memory, sim};
use lpass_clock::{Clock, Clocks as _, Manager, Mask};
use q6apm::{BitClock, Clocks, Error, Fault, Invalid, State, Votes};
use q6apm_model::{Fault as Inject, Port};
const RX: Resource = Resource::Clock(Rate::new(clock::RX_CORE_MCLK, 22_579_200));
const CODEC: Resource = Resource::Core(Core::Codec);
#[test]
fn only_the_first_and_the_last_user_reach_the_dsp() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut c = c.bind(&mut port);
    let mut votes = Votes::<2>::new();
    let sent = || s.with_device(|m, _| m.peer.requests.len());
    let before = sent();
    for _ in 0..3 {
        s.run(votes.acquire(&s, &mut c, Resource::Awake)).unwrap();
    }
    assert_eq!((sent() - before, votes.users(Resource::Awake)), (1, 3));
    s.with_device(|m, _| {
        assert!(m.awake);
        assert_eq!(
            m.peer.requests.last().unwrap().header.source.port,
            gpr::service::PRM
        );
    });
    s.run(votes.acquire(&s, &mut c, RX)).unwrap();
    // Another rate on the same clock, and a third resource.
    let other = Resource::Clock(Rate::new(clock::RX_CORE_MCLK, 19_200_000));
    assert_eq!(
        s.run(votes.acquire(&s, &mut c, other)),
        Err(Error::Invalid(Invalid::Clock))
    );
    assert_eq!(
        s.run(votes.acquire(&s, &mut c, CODEC)),
        Err(Error::Invalid(Invalid::Space))
    );
    assert_eq!(
        s.run(votes.release(&s, &mut c, other)),
        Err(Error::Invalid(Invalid::Clock))
    );
    assert_eq!(c.channel().votes(), 2);
    for _ in 0..3 {
        s.run(votes.release(&s, &mut c, Resource::Awake)).unwrap();
    }
    s.with_device(|m, _| {
        assert!(!m.awake);
        assert_eq!(m.clocks[&clock::RX_CORE_MCLK], 22_579_200);
        m.peer
            .inject(prm::PRM_CMD_RELEASE_HW_RSC, Inject::Reject(4));
    });
    assert_eq!(
        s.run(votes.release(&s, &mut c, RX)),
        Err(Error::Device(Fault::Status(4)))
    );
    assert_eq!(votes.users(RX), 1);
    s.run(votes.release(&s, &mut c, RX)).unwrap();
    assert_eq!(c.channel().votes(), 0);
}
#[test]
fn an_unanswered_request_is_taken_back() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut c = c.bind(&mut port);
    let mut votes = Votes::<4>::new();
    s.with_device(|m, _| m.peer.inject(prm::PRM_CMD_REQUEST_HW_RSC, Inject::Hold));
    assert!(matches!(
        s.run(votes.acquire(&s, &mut c, RX)),
        Err(Error::Timeout { .. })
    ));
    assert_eq!(c.channel().state(), State::Running);
    assert_eq!((votes.users(RX), c.channel().votes()), (0, 0));
    // The late answer completes nothing, not even the next request.
    s.with_device(|m, _| {
        assert_eq!(m.clocks.len(), 0);
        m.peer.release(0);
    });
    s.run(votes.acquire(&s, &mut c, RX)).unwrap();
    s.with_device(|m, _| assert_eq!(m.clocks.len(), 1));
    // No answer to a release leaves the state unknown.
    s.with_device(|m, _| m.peer.inject(prm::PRM_CMD_RELEASE_HW_RSC, Inject::Missing));
    assert!(matches!(
        s.run(votes.release(&s, &mut c, RX)),
        Err(Error::Timeout { .. })
    ));
    assert_eq!(c.channel().state(), State::Failed);
}
#[test]
fn a_fractional_rate_takes_the_codec_core() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut c = c.bind(&mut port);
    let mut votes = Votes::<4>::new();
    let id = clock::PRI_MI2S_IBIT;
    let plain = BitClock::new(id, 48000, 24, true).unwrap();
    assert!(!plain.codec_core && !BitClock::new(id, 44100, 24, false).unwrap().codec_core);
    let clock = BitClock::new(id, 44100, 24, true).unwrap();
    assert_eq!((clock.rate.rate, clock.codec_core), (2_822_400, true));
    // The clock is refused, so the core goes back.
    s.with_device(|m, _| {
        m.peer
            .inject_after(prm::PRM_CMD_REQUEST_HW_RSC, 1, Inject::Reject(2));
    });
    assert_eq!(
        s.run(votes.acquire_i2s(&s, &mut c, clock)),
        Err(Error::Device(Fault::Status(2)))
    );
    s.with_device(|m, _| assert!(m.cores.is_empty() && m.clocks.is_empty()));
    // The two amplifiers share the interface.
    for _ in 0..2 {
        s.run(votes.acquire_i2s(&s, &mut c, clock)).unwrap();
    }
    s.with_device(|m, _| {
        assert_eq!((m.cores.as_slice(), m.clocks[&id]), (&[2][..], 2_822_400));
    });
    s.run(votes.release_i2s(&s, &mut c, clock)).unwrap();
    s.with_device(|m, _| assert_eq!((m.cores.len(), m.clocks.len()), (1, 1)));
    // A refused core release can be repeated on its own.
    s.with_device(|m, _| {
        m.peer
            .inject_after(prm::PRM_CMD_RELEASE_HW_RSC, 1, Inject::Reject(2));
    });
    assert!(s.run(votes.release_i2s(&s, &mut c, clock)).is_err());
    s.with_device(|m, _| assert_eq!((m.cores.len(), m.clocks.len()), (1, 0)));
    s.run(votes.release_i2s(&s, &mut c, clock)).unwrap();
    s.with_device(|m, _| assert_eq!(m.cores, [0; 0]));
}
#[test]
fn the_codec_manager_drives_shared_resources() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut votes = Votes::<4>::new();
    let mut clocks = Clocks::new(&[
        (Clock::Macro, Resource::Awake),
        (Clock::Audio, CODEC),
        (Clock::Rx, RX),
        (Clock::Tx, RX),
    ])
    .unwrap();
    let conflict = Resource::Clock(Rate::new(clock::RX_CORE_MCLK, 1));
    assert!(Clocks::new(&[(Clock::Rx, RX), (Clock::Tx, conflict)]).is_err());
    assert!(Clocks::new(&[(Clock::Rx, RX), (Clock::Rx, RX)]).is_err());
    let mut manager = Manager::<1>::new();
    let all = Clock::Macro
        .mask()
        .with(Clock::Audio.mask())
        .with(Clock::Rx.mask())
        .with(Clock::Tx.mask());
    {
        let mut port = Port(&s);
        let mut c = c.bind(&mut port);
        let mut gates = clocks.bind(&mut votes, &mut c);
        let mut slot = manager.port(&mut gates, 0).unwrap();
        s.run(slot.request(&s, all)).unwrap();
        s.with_device(|m, _| {
            assert_eq!((m.awake, m.cores.len(), m.clocks.len()), (true, 1, 1));
        });
        s.run(slot.request(&s, all.without(Clock::Tx.mask())))
            .unwrap();
        s.with_device(|m, _| assert_eq!(m.clocks.len(), 1));
        // An absent clock is a definite refusal.
        assert!(
            s.run(slot.request(&s, all.with(Clock::Wsa.mask())))
                .is_err()
        );
    }
    assert_eq!(votes.users(RX), 2);
    s.with_device(|m, _| m.reset());
    c.lost(&s);
    assert!(votes.after_reset(&c).is_err());
    c.after_reset(&s).unwrap();
    votes.after_reset(&c).unwrap();
    clocks.after_reset();
    manager.reset(&s);
    s.run(c.bind(&mut Port(&s)).start(&s)).unwrap();
    let mut port = Port(&s);
    let mut c = c.bind(&mut port);
    let mut gates = clocks.bind(&mut votes, &mut c);
    let mut slot = manager.port(&mut gates, 0).unwrap();
    s.run(slot.request(&s, Clock::Rx.mask())).unwrap();
    s.run(slot.request(&s, Mask::NONE)).unwrap();
    s.with_device(|m, _| assert_eq!(m.clocks.len(), 0));
}
#[test]
fn votes_block_a_clean_stop() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut votes = Votes::<1>::new();
    s.run(votes.acquire(&s, &mut c.bind(&mut Port(&s)), CODEC))
        .unwrap();
    assert_eq!(c.stop(&s), Err(Error::Invalid(Invalid::Busy)));
    s.run(votes.release(&s, &mut c.bind(&mut Port(&s)), CODEC))
        .unwrap();
    c.stop(&s).unwrap();
}
