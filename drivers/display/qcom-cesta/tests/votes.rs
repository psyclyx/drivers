//! Votes and state machines of all kinds of clients.
use core::future::ready;
use hw::{Kind, Window};
use interconnect::{Bandwidth, Path};
use proptest::prelude::*;
use qcom_cesta::{Demand, Error, Fault, Invalid, Mode, State, Status, Unsupported, Voter, Wait};
use qcom_cesta_model::{Bus, GATE_WINDOW, Held, Injection, Model, Votes, bind};
use rpmh::crm::{Crm, Flush};
use sim::{Ctx, DMA_BASE, Device, Sim, SimMmio, Width};

type Dut = Voter<Window<SimMmio<Model>>>;
const PANEL: Mode = Mode::Command {
    interface: 1,
    sleep: true,
};
const MONITOR: Mode = Mode::Video {
    interface: 0,
    sleep: true,
};
const GB: u64 = 1_000_000_000;

struct World {
    s: Sim<Model>,
    v: Dut,
    votes: Votes,
}
impl World {
    fn new() -> Self {
        let s = Sim::new(Model::default(), DMA_BASE);
        let mut v = bind(s.mmio());
        v.start(&s).unwrap();
        Self {
            s,
            v,
            votes: Votes::default(),
        }
    }
    fn begin(&mut self, i: u8, mode: Mode, d: Demand) -> Result<Option<Flush>, Error> {
        let mut bus = Bus(i);
        let f = self.v.begin(&self.s, &mut self.votes, &mut bus, i, mode, d);
        let f = run(&self.s, f)?;
        self.flush(f);
        Ok(f)
    }
    fn complete(&mut self, i: u8) -> Result<Option<Flush>, Error> {
        let mut bus = Bus(i);
        let f = self.v.complete(&self.s, &mut self.votes, &mut bus, i);
        let f = run(&self.s, f)?;
        self.flush(f);
        Ok(f)
    }
    fn end(&mut self, i: u8) -> Result<Flush, Error> {
        let mut bus = Bus(i);
        let f = self.v.end(&self.s, &mut self.votes, &mut bus, i);
        let f = run(&self.s, f)?;
        self.flush(Some(f));
        Ok(f)
    }
    fn flush(&self, f: Option<Flush>) {
        if let Some(f) = f {
            let now = self.s.now();
            self.s.with_device(|d, _| d.flush(now, &f));
        }
    }
    fn setup(&self, i: u8) -> u32 {
        self.s.with_device(|d, _| d.setup(i))
    }
    fn gated(&self) -> bool {
        self.s.with_device(|d, _| d.gated())
    }
    fn clean(&self) {
        self.s.with_device(|d, _| assert_eq!(d.violations, [""; 0]));
    }
}
fn run<D: Device, T>(s: &Sim<D>, f: impl Future<Output = T>) -> T {
    s.run_within(hw::time::ms(100), f).expect("stalled")
}
const fn need(clock: u32, bandwidth: u64) -> Demand {
    Demand::Frame {
        sum: 0,
        clock,
        bandwidth,
    }
}
const fn word(client: u8, word: u32, wait: bool) -> Flush {
    Flush { client, word, wait }
}
const fn forced(clock: (u32, u32), average: u64, peak: u64) -> Held {
    let path = Bandwidth { average, peak };
    Held {
        clock: [clock; 2],
        path: [path; 2],
    }
}
const fn normal(clock: (u32, u32), average: u64, peak: u64) -> Held {
    let path = Bandwidth { average, peak };
    Held {
        clock: [(0, 19), clock],
        path: [Bandwidth::ZERO, path],
    }
}

/// The words are those of sde_hw_ctl_cesta_flush, the setup words those of
/// _sde_cesta_hw_ctrl_setup and _sde_cesta_hw_force_db_update.
#[test]
fn panel_frames() {
    let mut w = World::new();
    assert_eq!(w.v.version(), [4, 3, 0]);
    // The first frame connects the client with equal votes.
    let f = w.begin(1, PANEL, Demand::Most).unwrap();
    assert_eq!(f, Some(word(1, 0x8001_0007, true)));
    assert_eq!(w.votes.held(1), forced((19, 650), 0, 30_200_000_000));
    assert_eq!((w.setup(1), w.gated()), (0x110, false));
    assert_eq!(w.s.with_device(|d, _| d.forces(1)), 1);
    assert_eq!(w.complete(1).unwrap(), None);
    assert_eq!((w.setup(1), w.gated()), (0x111, true));
    // The second one lowers the idle vote.
    let f = w.begin(1, PANEL, Demand::Most).unwrap();
    assert_eq!(f, Some(word(1, 0x4000_0003, false)));
    assert_eq!(w.votes.held(1), normal((19, 650), 0, 30_200_000_000));
    assert_eq!((w.setup(1), w.gated()), (0x110, false));
    w.complete(1).unwrap();
    // Nothing changes from then on.
    let calls = w.votes.calls;
    let f = w.begin(1, PANEL, Demand::Most).unwrap();
    assert_eq!(f, Some(word(1, 0x4000_0001, false)));
    w.complete(1).unwrap();
    assert_eq!(w.votes.calls, calls);
    // A disabled client votes for nothing.
    assert_eq!(w.end(1).unwrap(), word(1, 7, true));
    assert_eq!(w.votes.held(1), forced((0, 0), 0, 0));
    assert_eq!((w.setup(1), w.gated()), (0xf0, true));
    assert_eq!(w.end(1), Err(Error::Invalid(Invalid::State)));
    w.clean();
}
#[test]
fn votes_rise_before_and_fall_after_a_frame() {
    let mut w = World::new();
    let start = need(337_000_000, 4 * GB);
    let peak = |b: u64| b / 4 * 100 / 64;
    for _ in 0..2 {
        w.begin(3, PANEL, start).unwrap();
        w.complete(3).unwrap();
    }
    let before = normal((19, 337), 4 * GB, peak(4 * GB));
    assert_eq!(w.votes.held(3), before);
    // Both fall.
    let f = w.begin(3, PANEL, need(100_000_000, GB)).unwrap();
    assert_eq!(f, Some(word(3, 0x4000_0005, false)));
    assert_eq!(w.votes.held(3), before, "the frame still needs them");
    assert_eq!(w.complete(3).unwrap(), Some(word(3, 7, true)));
    assert_eq!(w.votes.held(3), forced((19, 100), GB, peak(GB)));
    // Clock up, bandwidth down.
    let f = w.begin(3, PANEL, need(600_000_000, GB / 2)).unwrap();
    assert_eq!(f, Some(word(3, 0x4000_0003, false)));
    assert_eq!(w.votes.held(3), normal((19, 600), GB, peak(GB)));
    assert_eq!(w.complete(3).unwrap(), Some(word(3, 7, true)));
    assert_eq!(w.votes.held(3), forced((19, 600), GB / 2, peak(GB / 2)));
    // Clock down, bandwidth up.
    w.begin(3, PANEL, need(100_000_000, 2 * GB)).unwrap();
    assert_eq!(w.votes.held(3), normal((19, 600), 2 * GB, peak(2 * GB)));
    w.complete(3).unwrap();
    assert_eq!(w.votes.held(3), forced((19, 100), 2 * GB, peak(2 * GB)));
    w.clean();
}
#[test]
fn monitor_and_writeback() {
    let mut w = World::new();
    let f = w.begin(2, MONITOR, Demand::Most).unwrap();
    assert_eq!(f, Some(word(2, 0x8001_0007, true)));
    // Panic region, wake on panic, sleep, interface 0.
    assert_eq!((w.setup(2), w.gated()), (0x10b, true));
    run(&w.s, w.v.settle(&w.s, 2)).unwrap();
    let status = Status {
        state: 1,
        handshake: 2,
        region: 0,
        missed: 0,
    };
    assert_eq!(w.v.status(2), Ok(status));
    w.s.with_device(|d, _| d.miss(2));
    assert_eq!(
        w.v.status(2),
        Ok(Status {
            missed: 1,
            ..status
        })
    );
    assert_eq!(w.v.status(2), Ok(status));
    w.complete(2).unwrap();
    assert_eq!(w.setup(2), 0x10b);
    w.begin(2, MONITOR, Demand::Most).unwrap();
    w.complete(2).unwrap();
    // A raster needs no flush without a change.
    assert_eq!(w.begin(2, MONITOR, Demand::Most).unwrap(), None);
    let write = Mode::Writeback;
    w.begin(4, write, Demand::Most).unwrap();
    assert_eq!(w.setup(4), 0x1e0);
    w.complete(4).unwrap();
    let f = w.begin(4, write, Demand::Most).unwrap();
    assert_eq!(f, Some(word(4, 0x4000_0003, false)));
    w.complete(4).unwrap();
    let f = w.begin(4, write, Demand::Most).unwrap();
    assert_eq!(f, Some(word(4, 0x4000_0001, false)));
    w.clean();
}
#[test]
fn a_panel_frame_keeps_the_clock_running() {
    let mut w = World::new();
    w.begin(1, PANEL, Demand::Most).unwrap();
    w.begin(2, MONITOR, Demand::Most).unwrap();
    let second = Mode::Command {
        interface: 2,
        sleep: false,
    };
    w.begin(5, second, Demand::Most).unwrap();
    assert!(!w.gated());
    w.complete(1).unwrap();
    assert!(!w.gated());
    w.complete(5).unwrap();
    assert!(w.gated());
    assert_eq!(w.setup(5), 0x120);
    w.begin(5, second, Demand::Most).unwrap();
    assert!(w.gated(), "this client never sleeps");
    w.begin(1, PANEL, Demand::Most).unwrap();
    assert!(!w.gated());
    w.end(1).unwrap();
    assert!(w.gated());
}
#[test]
fn the_sum_is_limited() {
    let mut w = World::new();
    let half = Demand::Frame {
        sum: 400_000_000,
        clock: 100_000_000,
        bandwidth: 20 * GB,
    };
    w.begin(1, PANEL, half).unwrap();
    assert_eq!(w.votes.held(1).clock[1], (417, 100));
    let calls = w.votes.calls;
    let invalid = |e| Err(Error::Invalid(e));
    assert_eq!(w.begin(2, MONITOR, half), invalid(Invalid::Rate));
    let much = need(100_000_000, 11 * GB);
    assert_eq!(w.begin(2, MONITOR, much), invalid(Invalid::Bandwidth));
    let fast = need(650_000_001, 0);
    assert_eq!(w.begin(2, MONITOR, fast), invalid(Invalid::Rate));
    assert_eq!(w.votes.calls, calls);
    // The peak follows the sum of both.
    w.begin(2, MONITOR, need(1, 4 * GB)).unwrap();
    assert_eq!(w.votes.held(2).path[1].peak, 24 * GB / 4 * 100 / 64);
}
#[test]
fn requests_are_checked() {
    let s = Sim::new(Model::new(0x04_0203), DMA_BASE);
    let mut old = bind(s.mmio());
    assert_eq!(
        old.start(&s),
        Err(Error::Unsupported(Unsupported::Version(0x04_0203)))
    );
    let mut w = World::new();
    assert_eq!(w.v.start(&w.s), Err(Error::Invalid(Invalid::State)));
    let invalid = |e| Err(Error::Invalid(e));
    for i in [0, 9, 255] {
        let r = w.begin(i, PANEL, Demand::Most);
        assert_eq!(r, invalid(Invalid::Client(i)));
        assert!(!w.v.busy(i));
    }
    let wrong = Mode::Command {
        interface: 13,
        sleep: false,
    };
    assert_eq!(w.begin(1, wrong, Demand::Most), invalid(Invalid::Mode));
    assert_eq!(w.complete(1), invalid(Invalid::State));
    assert!(w.v.recover(1).is_err());
    w.begin(1, PANEL, Demand::Most).unwrap();
    assert!(w.v.busy(1));
    assert_eq!(w.begin(1, PANEL, Demand::Most), invalid(Invalid::Busy(1)));
    let busy = Err(Error::Invalid(Invalid::Busy(1)));
    assert_eq!(run(&w.s, w.v.stop(&w.s)), busy);
    w.complete(1).unwrap();
    assert_eq!(w.begin(1, MONITOR, Demand::Most), invalid(Invalid::Mode));
}
/// Whichever vote fails, the next frame places all of them.
#[test]
fn a_failed_vote_is_repeated() {
    for at in 0..4 {
        let mut w = World::new();
        w.begin(1, PANEL, need(100_000_000, GB)).unwrap();
        w.complete(1).unwrap();
        w.votes.fail = Some((w.votes.calls + at, Kind::Timeout));
        let r = w.begin(1, PANEL, need(600_000_000, 2 * GB));
        assert_eq!(r, Err(Error::Device(Fault::Vote(Kind::Timeout))));
        assert_eq!(w.complete(1), Err(Error::Invalid(Invalid::State)));
        let f = w.begin(1, PANEL, need(207_000_000, GB)).unwrap();
        assert_eq!(f, Some(word(1, 0x8001_0007, true)));
        assert_eq!(w.votes.held(1), forced((19, 207), GB, GB / 4 * 100 / 64));
        w.complete(1).unwrap();
        w.votes.fail = Some((w.votes.calls + at, Kind::Gone));
        assert_eq!(w.end(1), Err(Error::Gone));
        w.end(1).unwrap();
        assert_eq!(w.votes.held(1), forced((0, 0), 0, 0));
        w.clean();
    }
}
#[test]
fn a_missing_grant() {
    let mut w = World::new();
    w.s.with_device(|d, _| d.inject(Some(Injection::Ungranted)));
    w.begin(2, MONITOR, Demand::Most).unwrap();
    let r = run(&w.s, w.v.settle(&w.s, 2));
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Grant(2),
            ..
        })
    ));
    w.s.with_device(|d, _| d.inject(None));
    w.v.recover(2).unwrap();
    assert_eq!(w.s.with_device(|d, _| d.forces(2)), 0);
    let f = w.begin(2, MONITOR, Demand::Most).unwrap();
    assert_eq!(f, Some(word(2, 0x8001_0007, true)));
    run(&w.s, w.v.settle(&w.s, 2)).unwrap();
}
#[test]
fn power_down_and_up() {
    let mut w = World::new();
    run(&w.s, w.v.hold(&w.s, &mut w.votes, 19_200_000)).unwrap();
    assert_eq!(w.votes.software, [19; 3]);
    w.begin(1, PANEL, Demand::Most).unwrap();
    w.end(1).unwrap();
    run(&w.s, w.v.hold(&w.s, &mut w.votes, 0)).unwrap();
    assert_eq!(w.votes.software, [0; 3]);
    let r = run(&w.s, w.v.stop(&w.s));
    assert_eq!(r.map_err(|e| e.kind()), Err(Kind::Timeout), "still on");
    let t = w.s.now();
    w.s.with_device(|d, _| d.release(t));
    run(&w.s, w.v.stop(&w.s)).unwrap();
    assert!(w.s.now() - t >= hw::time::us(650));
    assert_eq!(w.v.state(), State::New);
    let r = w.begin(1, PANEL, Demand::Most);
    assert_eq!(r, Err(Error::Invalid(Invalid::State)));
    w.v.start(&w.s).unwrap();
    w.begin(1, PANEL, Demand::Most).unwrap();
    assert_eq!(w.setup(1), 0x110);
    w.clean();
}
/// Client and resource manager registers on one bus.
struct Both(Model, qcom_crm_model::Model);
const CRM: usize = 0x10_0000;
impl Device for Both {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        if o < CRM {
            self.0.mmio_read(cx, o, w)
        } else {
            self.1.mmio_read(cx, o - CRM, w)
        }
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if o < CRM {
            self.0.mmio_write(cx, o, w, v);
        } else {
            self.1.mmio_write(cx, o - CRM, w, v);
        }
    }
    fn irq_asserted(&self) -> bool {
        false
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<hw::Instant> {
        self.1.tick(cx)
    }
}
struct Quiet;
impl<C: Crm> Path<C, [Bandwidth; 2]> for Quiet {
    type Error = Kind;
    fn request<H: hw::Sleep + hw::Diag + ?Sized>(
        &mut self,
        _: &mut C,
        _: &H,
        _: [Bandwidth; 2],
    ) -> impl Future<Output = Result<(), Kind>> {
        ready(Ok(()))
    }
}
/// The votes arrive in the registers of the resource manager driver.
#[test]
fn with_the_resource_manager() {
    let cfg = qcom_crm_model::ModelConfig::DISPLAY;
    let both = Both(Model::default(), qcom_crm_model::Model::new(cfg));
    let s = Sim::new(both, DMA_BASE);
    let mut crm = qcom_crm::Controller::new(Window::new(s.mmio(), CRM), cfg.platform);
    crm.start(&s).unwrap();
    let mut v = bind(s.mmio());
    v.start(&s).unwrap();
    run(&s, v.hold(&s, &mut crm, 19_200_000)).unwrap();
    let layout = cfg.platform.layout;
    let software = s.with_device(|d, _| d.1.register(layout.software(1, 1, 0, 0).offset));
    assert_eq!(software & 0x3fff, 19);
    for forced in [true, false] {
        let mut bus = Quiet;
        let f = v.begin(&s, &mut crm, &mut bus, 1, PANEL, Demand::Most);
        run(&s, f).unwrap().unwrap();
        s.with_device(|d, _| {
            d.1.frame(1);
            let vote = |state| d.1.held(1, 1, 0, state).unwrap();
            assert_eq!(vote(1), 3 << 29 | 19 << 14 | 0x28a);
            let idle = if forced { vote(1) } else { 3 << 29 | 0x13 };
            assert_eq!(vote(0), idle);
        });
        run(&s, v.complete(&s, &mut crm, &mut Quiet, 1)).unwrap();
    }
    s.with_device(|d, _| {
        assert_eq!(d.1.violations, [""; 0]);
        assert!(d.0.gated());
        assert_ne!(GATE_WINDOW, CRM);
    });
}
proptest! {
    /// During a frame the votes cover the frame before and this one. A
    /// second equal frame has exactly its own votes.
    #[test]
    fn votes_cover_the_frame(
        steps in prop::collection::vec((1u8..5, 0u32..150_000_000, 1u32..650_000_000, 0..7 * GB), 1..40),
    ) {
        let mut w = World::new();
        let mut last = [need(1, 0); 5];
        for (i, sum, clock, bandwidth) in steps {
            let mode = [PANEL, MONITOR, Mode::Writeback][usize::from(i) % 3];
            let demand = Demand::Frame { sum, clock, bandwidth };
            for round in 0..2 {
                w.begin(i, mode, demand).unwrap();
                let held = w.votes.held(i);
                for d in [last[usize::from(i)], demand] {
                    let Demand::Frame { sum, clock, bandwidth } = d else { unreachable!() };
                    prop_assert!(held.clock[1].0 >= sum / 1_000_000);
                    prop_assert!(held.clock[1].1 >= clock / 1_000_000);
                    prop_assert!(held.path[1].average >= bandwidth);
                }
                if round == 1 {
                    prop_assert_eq!(held.path[1].average, bandwidth);
                    prop_assert_eq!(held.path[0], Bandwidth::ZERO);
                    prop_assert_eq!(held.clock[0], (0, 19));
                }
                w.complete(i).unwrap();
                last[usize::from(i)] = demand;
            }
        }
        prop_assert!(w.gated());
        w.clean();
    }
}
