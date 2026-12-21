//! Signed image orchestration, partial grants, crash and shutdown.
use hw::{Bound, BusAddr, DmaBuffer, Kind, NopHal, dma::HostDma, time::ms};
use mdt::{Plan, Segment};
use proptest::prelude::*;
use qcom_pas::{
    Buffers, Config, Controller, Error, Fault, Handover, Invalid, Operation, Outcome, Ports, Setup,
    Signals, State, Stop, Timeouts, Vote, Wait,
};
use qcom_pas_model::{Firmware, Injection, Link, Model, Power, State as Monitor};
use scm::{
    Reply,
    memory::{HLOS, RW, RWX, Region},
    service::{self, Pas},
};
use sim::{DMA_BASE, FlatRegs, Sim, SimDma};
const ID: Pas = Pas(77);
const REMOTE: u8 = 9;
const FAST: Config = Config {
    vm: Some(REMOTE),
    timeouts: Timeouts {
        ready: Bound::new(ms(6), ms(1)),
        stop: Bound::new(ms(5), ms(1)),
        proxy: ms(4),
    },
    ..Config::processor(ID)
};
fn sim() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
fn firmware() -> Firmware {
    Firmware::new(0x2_0000, true, b"sample", 18)
}
struct Rig<'a> {
    sim: &'a Sim<FlatRegs>,
    controller: Controller<'static, SimDma<FlatRegs>>,
    monitor: Model<'a, FlatRegs>,
    power: Power,
    link: Link,
    plan: Plan<'a, 'a>,
}
impl<'a> Rig<'a> {
    fn new(
        s: &'a Sim<FlatRegs>,
        fw: &'a Firmware,
        scratch: &'a mut [Segment<'a>],
        cfg: Config,
    ) -> Self {
        let image = s.alloc(8192, 4096);
        let base = image.bus_addr().0;
        s.with_bus(|b| b.region_mut(BusAddr(base)).fill(0xa5));
        let memory = Buffers {
            image,
            metadata: s.alloc(4096, 4096),
            assignment: cfg.vm.map(|_| s.alloc(192, 64)),
            extra: &mut [],
        };
        let plan = fw.plan(base, scratch);
        let monitor = Model::new(s, cfg.pas, plan);
        Self {
            sim: s,
            controller: Controller::new(memory, cfg).unwrap(),
            monitor,
            power: Power::default(),
            link: Link::responding(),
            plan,
        }
    }
    fn boot(&mut self) -> qcom_pas::Result<()> {
        self.boot_within(100).expect("boot hung")
    }
    fn boot_within(&mut self, budget: u64) -> Option<qcom_pas::Result<()>> {
        let mut ports = Ports {
            secure: &mut self.monitor,
            power: &mut self.power,
            sideband: &mut self.link,
        };
        self.sim.run_within(
            ms(budget),
            self.controller.boot(&mut ports, self.sim, self.plan),
        )
    }
    fn poll(&mut self) -> qcom_pas::Result<Signals> {
        let mut ports = Ports {
            secure: &mut self.monitor,
            power: &mut self.power,
            sideband: &mut self.link,
        };
        self.sim.run(self.controller.poll(&mut ports, self.sim))
    }
    fn stop_within(&mut self, budget: u64, mode: Stop) -> Option<qcom_pas::Result<Outcome>> {
        let mut ports = Ports {
            secure: &mut self.monitor,
            power: &mut self.power,
            sideband: &mut self.link,
        };
        self.sim.run_within(
            ms(budget),
            self.controller.shutdown(&mut ports, self.sim, mode),
        )
    }
    fn stop(&mut self) -> qcom_pas::Result<Outcome> {
        self.stop_within(100, Stop::Graceful)
            .expect("shutdown hung")
    }
    fn idle(&self) {
        assert_eq!(self.controller.state(), State::Stopped);
        assert_eq!(self.controller.uncertain(), None);
        assert_eq!(self.controller.owners(), 1 << HLOS);
        assert_eq!(self.monitor.owners, 1 << HLOS);
        assert_eq!(self.power.active, [false; 3]);
        assert_eq!(self.monitor.state, Monitor::Idle);
    }
}

#[test]
fn authenticated_handoff_and_force_stop() {
    let s = sim();
    let fw = firmware();
    let mut scratch = [Segment::EMPTY];
    let mut r = Rig::new(&s, &fw, &mut scratch, Config { tail: 1024, ..FAST });
    assert_eq!(s.run(r.controller.supported(&mut r.monitor, &s)), Ok(true));
    assert_eq!(r.controller.state(), State::Attached);
    let region = r.controller.check(r.plan).unwrap();
    assert_eq!(
        region,
        Region {
            base: DMA_BASE.0,
            size: 4096
        }
    );
    r.boot().unwrap();
    assert_eq!(r.controller.state(), State::Running);
    assert_eq!(r.controller.region(), Some(region));
    assert_eq!(
        r.monitor.region,
        Some(Region {
            size: 5120,
            ..region
        })
    );
    assert_eq!(r.monitor.state, Monitor::Started);
    assert_eq!(r.monitor.owners, 1 << REMOTE);
    assert_eq!(r.controller.owners(), 1 << REMOTE);
    assert_eq!(r.power.active, [true, true, false]);
    assert_eq!(r.poll(), Ok(Signals::HANDOVER));
    assert_eq!(r.power.active, [false, true, false]);
    assert_eq!(r.boot(), Err(Error::Invalid(Invalid::State)));
    assert_eq!(r.stop(), Ok(Outcome::Acknowledged));
    assert_eq!(r.link.outputs, [true, false]);
    let events = s.events();
    assert!(events.iter().any(|v| v.contains("wait Ready ready after")));
    assert!(events.iter().any(|v| v.contains("wait Stop ready after")));
    r.idle();
    assert_eq!(
        r.monitor
            .requests
            .iter()
            .map(|request| request.command)
            .collect::<Vec<_>>(),
        [
            service::PAS_SUPPORTED,
            service::PAS_INIT_IMAGE,
            service::PAS_MEM_SETUP,
            service::ASSIGN,
            service::ASSIGN,
            service::PAS_AUTH_AND_RESET,
            service::PAS_SHUTDOWN,
            service::ASSIGN
        ]
    );
    let assignments = &r.monitor.assignments;
    assert_eq!(assignments.len(), 3);
    assert!(assignments.iter().all(|a| a.region == region));
    assert_eq!(assignments[0].owners, 1 << HLOS);
    assert_eq!(
        assignments[0].grants,
        [
            (u32::from(HLOS), u32::from(RW)),
            (u32::from(REMOTE), u32::from(RW))
        ]
    );
    assert_eq!(assignments[1].owners, (1 << HLOS) | (1 << REMOTE));
    assert_eq!(assignments[1].grants, [(u32::from(REMOTE), u32::from(RW))]);
    assert_eq!(assignments[2].grants, [(u32::from(HLOS), u32::from(RWX))]);
    let buffers = r.controller.into_buffers().ok().unwrap();
    let mut image = [0; 25];
    buffers.image.read_bytes(0, &mut image);
    assert_eq!(&image[..6], b"sample");
    assert_eq!(image[6..24], [0; 18]);
    assert_eq!(image[24], 0xa5);
}
#[test]
fn fixed_peripheral_needs_no_sideband_or_setup() {
    let s = sim();
    let fw = Firmware::new(u32::try_from(DMA_BASE.0).unwrap(), false, b"blob", 32);
    let mut scratch = [Segment::EMPTY];
    let mut r = Rig::new(
        &s,
        &fw,
        &mut scratch,
        Config {
            setup: Setup::Relocated,
            ..Config::firmware(ID)
        },
    );
    r.link.fault = Some(Kind::Gone);
    r.boot().unwrap();
    assert_eq!(r.power.active, [false, true, false]);
    assert_eq!(r.monitor.region, None);
    assert_eq!(r.monitor.requests.len(), 2);
    assert_eq!(r.stop(), Ok(Outcome::Stopped));
    assert_eq!(r.link.outputs.len(), 0);
    r.idle();
}
#[test]
fn timed_proxy_release_occurs_after_deadline() {
    let s = sim();
    let fw = firmware();
    let mut scratch = [Segment::EMPTY];
    let mut r = Rig::new(
        &s,
        &fw,
        &mut scratch,
        Config {
            handover: Handover::Timeout,
            ..FAST
        },
    );
    r.link.events.truncate(1);
    r.boot().unwrap();
    assert_eq!(r.controller.proxy_deadline(), Some(s.now() + ms(4)));
    s.advance(ms(3));
    r.poll().unwrap();
    assert!(r.controller.voted(Vote::Proxy));
    s.advance(ms(1));
    r.poll().unwrap();
    assert!(!r.controller.voted(Vote::Proxy));
    assert_eq!(r.controller.proxy_deadline(), None);
    assert_eq!(r.stop(), Ok(Outcome::Acknowledged));
    r.idle();
}
#[test]
fn handover_may_precede_readiness() {
    let s = sim();
    let fw = firmware();
    let mut scratch = [Segment::EMPTY];
    let mut r = Rig::new(&s, &fw, &mut scratch, FAST);
    r.link.events.make_contiguous().reverse();
    let now = s.now();
    r.boot().unwrap();
    assert_eq!(s.now() - now, ms(1));
    assert_eq!(r.power.active, [false, true, false]);
    assert!(
        r.controller
            .signals()
            .contains(Signals::READY | Signals::HANDOVER)
    );
    r.stop().unwrap();
    r.idle();
}
#[test]
fn boot_timeout_rolls_back_and_reboot_is_clean() {
    let s = sim();
    let fw = firmware();
    let mut scratch = [Segment::EMPTY];
    let mut r = Rig::new(&s, &fw, &mut scratch, FAST);
    r.link.events.clear();
    assert!(matches!(
        r.boot(),
        Err(Error::Timeout {
            waiting_for: Wait::Ready,
            ..
        })
    ));
    r.idle();
    r.link = Link::responding();
    r.boot().unwrap();
    r.stop().unwrap();
    r.idle();
}
#[test]
fn crash_has_priority_over_ready_and_shutdown() {
    for (signal, fault) in [
        (Signals::WATCHDOG, Fault::Watchdog),
        (Signals::FATAL, Fault::Fatal),
    ] {
        let s = sim();
        let fw = firmware();
        let mut scratch = [Segment::EMPTY];
        let mut r = Rig::new(&s, &fw, &mut scratch, FAST);
        r.link.events[0] |= signal;
        assert_eq!(r.boot(), Err(Error::Device(fault)));
        r.idle();
        r.link = Link::responding();
        r.boot().unwrap();
        r.link.events.push_front(signal | Signals::DUMP_DISABLED);
        assert_eq!(r.poll(), Err(Error::Device(fault)));
        assert_eq!(r.controller.state(), State::Crashed);
        assert!(r.controller.signals().contains(Signals::DUMP_DISABLED));
        assert_eq!(r.stop(), Ok(Outcome::Stopped));
        assert_eq!(r.link.outputs.len(), 0);
        r.idle();
    }
}
#[test]
fn stop_timeout_and_remote_failure_still_shutdown() {
    for (event, outcome) in [
        (None, Outcome::TimedOut),
        (Some(Signals::WATCHDOG), Outcome::Crashed),
    ] {
        let s = sim();
        let fw = firmware();
        let mut scratch = [Segment::EMPTY];
        let mut r = Rig::new(&s, &fw, &mut scratch, FAST);
        r.boot().unwrap();
        r.link.on_stop = event;
        assert_eq!(r.stop(), Ok(outcome));
        assert_eq!(r.link.outputs, [true, false]);
        r.idle();
    }
}
#[test]
fn stop_ack_gates_and_link_recovery() {
    for fail in [true, false] {
        let s = sim();
        let fw = firmware();
        let mut scratch = [Segment::EMPTY];
        let mut r = Rig::new(&s, &fw, &mut scratch, FAST);
        r.boot().unwrap();
        r.link.fail_output = Some(fail);
        assert_eq!(r.stop(), Err(Error::Gone));
        if !fail {
            assert_eq!(r.controller.state(), State::Failed);
            assert_eq!(r.monitor.state, Monitor::Started);
            r.stop().unwrap();
        }
        assert_eq!(r.link.outputs.last(), Some(&false));
        r.idle();
    }
}
#[test]
fn status_rejection_at_every_stage_has_rollback() {
    for command in [
        service::PAS_INIT_IMAGE,
        service::PAS_MEM_SETUP,
        service::ASSIGN,
        service::PAS_AUTH_AND_RESET,
    ] {
        let s = sim();
        let fw = firmware();
        let mut scratch = [Segment::EMPTY];
        let mut r = Rig::new(&s, &fw, &mut scratch, FAST);
        r.monitor.inject(command, Injection::Reject(13));
        assert_eq!(r.boot(), Err(Error::Device(Fault::Service(13))));
        r.idle();
    }
}
#[test]
fn lost_secure_reply_blocks_reuse_until_resolved() {
    for (cmd, operation) in [
        (service::PAS_INIT_IMAGE, Operation::Initialize),
        (service::PAS_MEM_SETUP, Operation::Setup),
        (service::ASSIGN, Operation::Share),
        (service::PAS_AUTH_AND_RESET, Operation::Start),
    ] {
        let s = sim();
        let fw = firmware();
        let mut scratch = [Segment::EMPTY];
        let mut r = Rig::new(&s, &fw, &mut scratch, FAST);
        r.monitor.inject(cmd, Injection::Lost);
        assert!(r.boot().is_err());
        assert_eq!(r.controller.state(), State::Failed);
        assert_eq!(r.controller.uncertain(), Some(operation));
        assert_eq!(r.stop(), Err(Error::Invalid(Invalid::Uncertain)));
        r.controller = match r.controller.into_buffers() {
            Ok(_) => panic!("released while uncertain"),
            Err(c) => c,
        };
        r.controller.resolve(Some(Reply::default())).unwrap();
        assert_eq!(
            r.controller.resolve(None),
            Err(Error::Invalid(Invalid::State))
        );
        r.stop().unwrap();
        r.idle();
    }
}
#[test]
fn transport_disappears_before_acceptance() {
    let s = sim();
    let fw = firmware();
    let mut scratch = [Segment::EMPTY];
    let mut r = Rig::new(&s, &fw, &mut scratch, FAST);
    r.monitor.inject(service::PAS_MEM_SETUP, Injection::Gone);
    assert_eq!(r.boot(), Err(Error::Gone));
    assert_eq!(r.controller.uncertain(), Some(Operation::Setup));
    r.controller.resolve(None).unwrap();
    r.stop().unwrap();
    r.idle();
}
#[test]
fn late_shutdown_and_memory_release_are_not_replayed() {
    for (cmd, operation) in [
        (service::PAS_SHUTDOWN, Operation::Shutdown),
        (service::ASSIGN, Operation::Reclaim),
    ] {
        let s = sim();
        let fw = firmware();
        let mut scratch = [Segment::EMPTY];
        let mut r = Rig::new(&s, &fw, &mut scratch, FAST);
        r.boot().unwrap();
        r.monitor.inject(cmd, Injection::Lost);
        assert!(r.stop().is_err());
        assert_eq!(r.controller.uncertain(), Some(operation));
        r.controller.resolve(Some(Reply::default())).unwrap();
        r.stop().unwrap();
        r.idle();
        assert_eq!(
            r.monitor
                .requests
                .iter()
                .filter(|req| req.command == service::PAS_SHUTDOWN)
                .count(),
            1
        );
        assert_eq!(r.monitor.assignments.len(), 3);
    }
}
#[test]
fn posted_vote_failures_are_unwound() {
    for group in [Vote::Proxy, Vote::Secure, Vote::Active] {
        let s = sim();
        let fw = firmware();
        let mut scratch = [Segment::EMPTY];
        let mut r = Rig::new(&s, &fw, &mut scratch, FAST);
        r.power.fault = Some((group, true));
        assert_eq!(r.boot(), Err(Error::Device(Fault::Power(Kind::Device))));
        r.idle();
    }
}
#[test]
fn interrupted_load_and_stop_retain_resources() {
    let s = sim();
    let fw = firmware();
    let mut scratch = [Segment::EMPTY];
    let mut r = Rig::new(&s, &fw, &mut scratch, FAST);
    r.monitor.latency = ms(3);
    assert!(r.boot_within(10).is_none());
    assert_eq!(r.controller.state(), State::Loading);
    assert_eq!(r.monitor.owners, (1 << HLOS) | (1 << REMOTE));
    r.stop().unwrap();
    r.idle();
    r.monitor.latency = ms(0);
    r.link = Link::responding();
    r.link.on_stop = None;
    r.boot().unwrap();
    assert!(r.stop_within(2, Stop::Graceful).is_none());
    assert_eq!(r.controller.state(), State::Stopping);
    assert_eq!(r.link.outputs, [true]);
    r.stop().unwrap();
    r.idle();
    assert_eq!(r.link.outputs, [true, false]);
}
#[test]
fn cancelled_vote_and_ready_wait_can_shutdown() {
    let s = sim();
    let fw = firmware();
    let mut scratch = [Segment::EMPTY];
    let mut r = Rig::new(&s, &fw, &mut scratch, FAST);
    r.power.latency = ms(5);
    assert!(r.boot_within(1).is_none());
    assert!(r.controller.voted(Vote::Proxy));
    r.stop().unwrap();
    r.idle();
    r.power.latency = ms(0);
    r.link.events.clear();
    assert!(r.boot_within(2).is_none());
    assert_eq!(r.controller.state(), State::Starting);
    assert_eq!(r.monitor.state, Monitor::Started);
    r.stop().unwrap();
    r.idle();
}
#[test]
fn shutdown_rejection_protects_remote_memory() {
    let s = sim();
    let fw = firmware();
    let mut scratch = [Segment::EMPTY];
    let mut r = Rig::new(&s, &fw, &mut scratch, FAST);
    r.boot().unwrap();
    r.monitor
        .inject(service::PAS_SHUTDOWN, Injection::Reject(42));
    assert_eq!(r.stop(), Err(Error::Device(Fault::Service(42))));
    assert_eq!(r.controller.state(), State::Failed);
    assert_eq!(r.controller.owners(), 1 << REMOTE);
    assert!(r.controller.voted(Vote::Active));
    r.stop().unwrap();
    r.idle();
}
#[test]
fn preflight_rejects_bad_ownership_and_memory() {
    let mem = |base: u64, meta: u64| Buffers {
        image: HostDma::new([0; 4096], BusAddr(base)),
        metadata: HostDma::new([0; 4096], BusAddr(meta)),
        assignment: None,
        extra: &mut [],
    };
    for (base, meta, err) in [
        (4096, 4096, Invalid::Window),
        (4096, 8193, Invalid::Scratch),
        (4096, u64::MAX - 4095, Invalid::Window),
    ] {
        assert!(
            matches!(Controller::new(mem(base,meta),Config::firmware(ID)),Err(Error::Invalid(v)) if err==v)
        );
    }
    for id in [HLOS, 64, 255] {
        assert!(matches!(
            Controller::new(
                mem(0, 4096),
                Config {
                    vm: Some(id),
                    ..FAST
                }
            ),
            Err(Error::Invalid(Invalid::Vm))
        ));
    }
    assert!(matches!(
        Controller::new(mem(0, 4096), FAST),
        Err(Error::Invalid(Invalid::Scratch))
    ));
    let cfg = Config {
        tail: 1,
        ..Config::firmware(ID)
    };
    let ctrl = Controller::new(mem(0, 4096), cfg).unwrap();
    let fw = firmware();
    assert_eq!(
        ctrl.check(fw.plan(0, &mut [Segment::EMPTY])),
        Err(Error::Invalid(Invalid::Window))
    );
}
#[test]
fn future_sizes_and_send() {
    let fw = firmware();
    let mut scratch = [Segment::EMPTY];
    let plan = fw.plan(0, &mut scratch);
    let mem = Buffers {
        image: HostDma::new([0; 4096], BusAddr(0)),
        metadata: HostDma::new([0; 4096], BusAddr(4096)),
        assignment: Some(HostDma::new([0; 4096], BusAddr(8192))),
        extra: &mut [],
    };
    let mut c = Controller::new(mem, FAST).unwrap();
    let mut ports = Ports {
        secure: &mut scm_model::Model::default(),
        power: &mut Power::default(),
        sideband: &mut Link::responding(),
    };
    {
        let f = c.boot(&mut ports, &NopHal, plan);
        hw::testing::assert_send(&f);
        println!("boot {}", size_of_val(&f));
    }
    {
        let f = c.poll(&mut ports, &NopHal);
        hw::testing::assert_send(&f);
        println!("poll {}", size_of_val(&f));
    }
    {
        let f = c.shutdown(&mut ports, &NopHal, Stop::Graceful);
        hw::testing::assert_send(&f);
        println!("shutdown {}", size_of_val(&f));
    }
    {
        let f = c.supported(ports.secure, &NopHal);
        hw::testing::assert_send(&f);
        println!("supported {}", size_of_val(&f));
    }
}
proptest! {
#[test]
fn event_translation_is_independent(mask:u32,pins:u32){
let lines=qcom_pas::Lines{ready:mask,watchdog:!mask,..qcom_pas::Lines::default()};
let e=lines.decode(pins);
prop_assert_eq!(e.contains(Signals::READY),mask&pins!=0);
prop_assert_eq!(e.contains(Signals::WATCHDOG),!mask&pins!=0);
prop_assert_eq!(e.is_empty(),pins==0);
}
}

#[test]
fn monitor_profile_and_persistent_removal() {
    use qcom_pas_model::ModelConfig;
    let s = sim();
    let fw = firmware();
    let mut scratch = [Segment::EMPTY];
    let r = Rig::new(&s, &fw, &mut scratch, FAST);
    let cfg = ModelConfig {
        supported: false,
        latency: ms(3),
    };
    let mut monitor = Model::with_config(&s, ID, r.plan, cfg);
    assert_eq!(monitor.config(), cfg);
    let now = s.now();
    assert_eq!(s.run(r.controller.supported(&mut monitor, &s)), Ok(false));
    assert_eq!(s.now() - now, ms(3));
    monitor.vanish();
    for _ in 0..2 {
        assert_eq!(
            s.run(r.controller.supported(&mut monitor, &s)),
            Err(Error::Gone)
        );
    }
    assert_eq!(monitor.requests.len(), 1);
}
