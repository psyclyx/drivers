//! Panel handoff, host claims and revocation across power transitions.
use core::{num::NonZeroU16, time::Duration};
use google_tbn::{
    Config, Controller, Demand, Event, Gesture, Owner, Request, Response, State, Timeouts, User,
    panel::{Active, Handoff},
};
use google_tbn_model::{Fault, Model};
use hw::{
    Bound, Kind, NopHal,
    error::BusError,
    testing::{ZeroMmio, assert_send},
    time::{ms, us},
};
use sim::{FlatRegs, Sim};
use spi_model::{SimSpi, TargetBus};
use syna_tcm::{
    Controller as Touch, Protocol,
    power::{Cold, Panel, Policy},
};
use syna_tcm_model::{CLIENT, Injection, Panel as Sensor};
use touch::power::{Mode, State as Power};
use touch_power::{Controller as Sequencer, Delivery};
use touch_power_model::{Bank, ModelConfig, Op, Pin, Supply, Votes, clock, config};

#[derive(Copy, Clone, Debug)]
enum Action {
    Prepare,
    Activate,
    Suspend,
    Service,
    Reload(bool),
    Stop,
}
use Action::{Activate, Prepare, Reload, Service, Stop, Suspend};

struct Rig {
    h: Sim<FlatRegs>,
    c: Controller,
    user: User,
    claim: Handoff,
    peer: Model,
    generation: Option<u64>,
    touch: Touch,
    spi: SimSpi,
    power: Sequencer<Pin>,
    pins: Bank,
    votes: Votes,
    events: Vec<Gesture>,
    drains: usize,
    policy: Policy,
    settings: &'static [syna_tcm::Setting],
}
fn kind(e: impl BusError) -> Kind {
    e.bus_kind()
}
const WAKE: Gesture = Gesture {
    id: 7,
    status: 0,
    x: 30,
    y: 41,
    major: 5,
    minor: 2,
    angle: -7,
};
const STALE: Event = Event::Response(Response {
    request: Request {
        id: 0,
        owner: Owner::Hub,
    },
    status: 0,
    woke: false,
});
impl Rig {
    fn new() -> Self {
        let h = clock();
        let bound = Bound::new(ms(5), ms(1));
        let mut c = Controller::new(Config {
            capacity: 3,
            timeouts: Timeouts {
                publication: bound,
                request: bound,
                release: bound,
            },
        })
        .unwrap();
        let user = c.register().unwrap();
        c.handoff(&h, Owner::Hub).unwrap();
        let claim = Handoff::new(user, NonZeroU16::new(4).unwrap());
        Self {
            h,
            c,
            user,
            claim,
            peer: Model::new(Owner::Hub),
            generation: None,
            touch: Touch::new(CLIENT, 8),
            spi: SimSpi::new(TargetBus::default().with(0, Sensor::new(Protocol::V2))),
            power: Sequencer::new(config()).unwrap(),
            pins: Bank::new(ModelConfig { high: true }),
            votes: Votes::default(),
            events: Vec::new(),
            drains: 0,
            policy: Policy::STANDARD,
            settings: &[],
        }
    }
    fn sensor(&mut self) -> &mut Sensor {
        self.spi.bus.target(0).unwrap()
    }
    fn allowed(&mut self) -> bool {
        self.claim.access(&self.c, &mut self.spi).is_ok()
    }
    fn within(&mut self, action: Action, bound: Duration) -> Option<Result<Option<Active>, Kind>> {
        let mut supplies = [Supply(0), Supply(1)];
        let mut platform = self
            .power
            .port(
                &mut self.pins,
                &mut supplies,
                &mut self.votes,
                Bank::select,
                async || {
                    self.drains += 1;
                    Ok(())
                },
            )
            .unwrap();
        let mut buf = [0; 2048];
        let mut panel = Panel::new(&mut self.touch, &mut buf, self.settings, self.policy).unwrap();
        let mut link = ipc_model::Boot {
            port: &mut self.peer,
            generation: self.generation,
        };
        let mut w = self
            .claim
            .worker(&mut self.c, &mut link, &self.h, &mut platform, |g| {
                self.events.push(g);
            });
        self.h.run_within(bound, async {
            match action {
                Activate => {
                    return w
                        .activate(&mut panel, &mut self.spi)
                        .await
                        .map(Some)
                        .map_err(kind);
                }
                Reload(asserted) => {
                    assert_eq!(
                        w.reload(&mut panel, &mut self.spi).await.map_err(kind)?,
                        asserted
                    );
                }
                Prepare => {
                    w.prepare().await.map_err(kind)?;
                }
                Suspend => {
                    w.suspend(&mut panel, &mut self.spi).await.map_err(kind)?;
                }
                Service => {
                    w.service().await.map_err(kind)?;
                }
                Stop => {
                    w.stop().await.map_err(kind)?;
                }
            }
            Ok(None)
        })
    }
    fn run(&mut self, action: Action) -> Result<Option<Active>, Kind> {
        self.within(action, ms(1000)).expect("hung")
    }
    fn start(&mut self) {
        assert!(!self.run(Activate).unwrap().unwrap().asserted);
        assert!(self.allowed());
        assert_eq!(self.power.delivery(), Delivery::Armed);
    }
    fn finish(&mut self) {
        self.run(Stop).unwrap();
        self.c.unregister(self.user).unwrap();
        self.c.stop(&self.h).unwrap();
        assert_eq!(self.peer.owner, Owner::Hub);
        assert_eq!(self.power.held(), 0);
    }
}
#[test]
fn active_attention_and_real_int2_suspend() {
    let mut r = Rig::new();
    r.policy = Policy::INT2;
    r.start();
    r.sensor().inject(Injection::Reset);
    r.run(Suspend).unwrap();
    assert_eq!(r.drains, 2);
    assert!(!r.allowed());
    assert!(r.sensor().sleeping);
    assert_eq!(r.claim.state(), Power::Asleep);
    assert_eq!(r.power.held(), 2);
    assert_eq!(r.power.delivery(), Delivery::Masked);
    assert_eq!(r.pins.log.last(), Some(&Op::Pins(Mode::Sleep)));
    r.peer.gesture(WAKE);
    r.pins.input(false);
    let active = r.run(Activate).unwrap().unwrap();
    assert!(active.grant.woke && active.grant.negotiated && active.asserted);
    assert_eq!(r.events, [WAKE]);
    assert!(!r.sensor().sleeping);
    r.finish();
    assert_eq!(r.drains, 3);
    assert_eq!(r.pins.log.last(), Some(&Op::Pins(Mode::Released)));
}

#[test]
fn rejected_or_lost_grant_does_not_touch_pins() {
    for cause in [
        Fault::Reject(-16),
        Fault::Reset,
        Fault::Missing,
        Fault::Length,
        Fault::Gone,
    ] {
        let mut r = Rig::new();
        r.peer.inject(cause);
        let failure = r.run(Activate).unwrap_err();
        assert_eq!(
            failure,
            match cause {
                Fault::Missing => Kind::Timeout,
                Fault::Gone => Kind::Gone,
                _ => Kind::Device,
            }
        );
        assert_eq!(r.pins.log.len(), 0);
        assert_eq!(r.votes.writes.len(), 0);
        assert_eq!(r.sensor().commands.len(), 0);
        assert!(!r.allowed());
    }
}
#[test]
fn cancelled_acquire_finishes_once() {
    for published in [true, false] {
        let mut r = Rig::new();
        if published {
            r.peer.latency = 2;
        } else {
            r.peer.busy = 2;
        }
        assert_eq!(r.within(Activate, us(300)), None);
        assert_eq!(
            r.c.state(),
            if published {
                State::Waiting
            } else {
                State::Publishing
            }
        );
        assert!(!r.allowed());
        assert_eq!(r.drains, 0);
        assert_eq!(r.pins.log.len(), 0);
        r.start();
        assert_eq!(r.peer.requests.len(), 1);
        r.finish();
    }
}

#[test]
fn release_refusal_and_cancelled_retry_keep_sleeping() {
    let mut r = Rig::new();
    r.start();
    r.peer.inject(Fault::Reject(-1));
    assert_eq!(r.run(Suspend), Err(Kind::Device));
    assert_eq!(r.claim.state(), Power::Asleep);
    assert_eq!(r.power.delivery(), Delivery::Masked);
    assert!(!r.allowed());
    assert_eq!(r.c.owner(), Some(Owner::Host));
    let n = r.sensor().commands.len();
    r.peer.latency = 3;
    assert_eq!(r.within(Suspend, us(30)), None);
    assert_eq!(r.c.state(), State::Waiting);
    assert_eq!(r.peer.owner, Owner::Hub);
    r.run(Suspend).unwrap();
    assert_eq!(r.peer.requests.len(), 3);
    assert_eq!(r.sensor().commands.len(), n);
    r.finish();
}
#[test]
fn lost_release_replays_last_claim_before_retry() {
    let mut r = Rig::new();
    r.start();
    r.peer.inject(Fault::Missing);
    assert_eq!(r.run(Suspend), Err(Kind::Timeout));
    assert_eq!(r.c.state(), State::Lost);
    assert_eq!(r.peer.owner, Owner::Hub);
    r.peer.latency = 2;
    assert_eq!(r.within(Suspend, us(20)), None);
    assert_eq!(r.c.pending().unwrap().owner, Owner::Host);
    assert!(!r.allowed());
    r.run(Suspend).unwrap();
    let owners: Vec<_> = r.peer.requests.iter().map(|r| r.owner).collect();
    assert_eq!(owners, [Owner::Host, Owner::Hub, Owner::Host, Owner::Hub]);
    r.finish();
}
#[test]
fn stale_packets_do_not_conceal_a_reset() {
    let mut r = Rig::new();
    r.start();
    let n = r.sensor().commands.len();
    r.peer.owner = Owner::Hub;
    r.peer.post(STALE);
    r.peer.gesture(WAKE);
    r.peer.post(Event::Reset(22, 0));
    assert_eq!(r.run(Suspend), Err(Kind::Device));
    assert_eq!(r.events, [WAKE]);
    assert_eq!(r.c.state(), State::Lost);
    assert_eq!(r.power.delivery(), Delivery::Masked);
    assert_eq!(r.sensor().commands.len(), n);
    assert!(!r.allowed());
    r.sensor().reset();
    r.start();
    assert_eq!(r.peer.requests.len(), 2);
    r.finish();
}

#[test]
fn backlog_revokes_access_and_external_replay_needs_reload() {
    let mut r = Rig::new();
    r.start();
    for _ in 0..4 {
        r.peer.post(STALE);
    }
    assert_eq!(r.run(Service), Err(Kind::Device));
    assert_eq!(r.c.state(), State::Lost);
    assert_eq!(r.power.delivery(), Delivery::Masked);
    r.h.run(r.c.change(&mut r.peer, &r.h, Demand::Replay, |_| panic!()))
        .unwrap();
    assert!(!r.allowed());
    r.sensor().reset();
    r.start();
    r.c.invalidate(&r.h);
    r.h.run(r.c.change(&mut r.peer, &r.h, Demand::Replay, |_| panic!()))
        .unwrap();
    assert!(!r.allowed());
    assert_eq!(r.run(Service), Err(Kind::Invalid));
    assert_eq!(r.power.delivery(), Delivery::Masked);
    r.finish();
}

#[test]
fn independent_user_retains_bus_and_pending_change() {
    let mut r = Rig::new();
    let pen = r.c.register().unwrap();
    r.c.begin(&r.h, Demand::Acquire(pen)).unwrap();
    let pending = r.c.pending();
    assert_eq!(r.run(Activate), Err(Kind::Invalid));
    assert_eq!(r.c.pending(), pending);
    assert_eq!(r.peer.requests.len(), 0);
    r.h.run(r.c.finish(&mut r.peer, &r.h, |_| panic!()))
        .unwrap();
    r.start();
    r.run(Suspend).unwrap();
    assert!(!r.allowed());
    assert_eq!(r.c.requested(), pen.mask());
    assert_eq!(r.peer.owner, Owner::Host);
    assert_eq!(r.peer.requests.len(), 1);
    r.h.run(r.c.change(&mut r.peer, &r.h, Demand::Release(pen), |_| panic!()))
        .unwrap();
    r.c.unregister(pen).unwrap();
    r.finish();
}

#[test]
fn cancelled_rail_vote_needs_confirmed_stop() {
    let mut r = Rig::new();
    r.votes.settle = ms(4);
    assert_eq!(r.within(Activate, us(120)), None);
    assert_eq!(r.claim.state(), Power::Busy);
    assert_eq!(r.power.held(), 1);
    assert!(!r.allowed());
    r.c.invalidate(&r.h);
    r.peer.inject(Fault::Missing);
    assert_eq!(r.run(Stop), Err(Kind::Timeout));
    assert_eq!(r.power.held(), 1);
    r.finish();
}

#[test]
fn maintenance_requires_stable_ownership() {
    let mut r = Rig::new();
    r.run(Prepare).unwrap();
    assert_eq!(r.claim.state(), Power::Ready);
    assert!(r.allowed());
    let b = r.claim.access(&r.c, &mut r.spi).unwrap();
    r.h.run(r.touch.identify(b, &r.h, &mut [0; 2048])).unwrap();
    r.policy.cold = Cold::Prepared;
    r.start();
    r.finish();
    let mut stale = Rig::new();
    stale.run(Prepare).unwrap();
    stale.c.invalidate(&stale.h);
    assert_eq!(stale.run(Activate), Err(Kind::Invalid));
    assert!(!stale.allowed());
    assert_eq!(stale.sensor().commands.len(), 0);
    stale.finish();
}
#[test]
fn real_future_sizes() {
    let mut r = Rig::new();
    let mut supplies = [Supply(0), Supply(1)];
    let mut platform = r
        .power
        .port(
            &mut r.pins,
            &mut supplies,
            &mut r.votes,
            Bank::select,
            async || Ok(()),
        )
        .unwrap();
    let mut bus = exynos_usi::Controller::new(ZeroMmio, exynos_usi_model::SPI_CONFIG).unwrap();
    let mut buf = [0; 2048];
    let mut panel = Panel::new(&mut r.touch, &mut buf, &[], Policy::INT2).unwrap();
    let mut w = r
        .claim
        .worker(&mut r.c, &mut r.peer, &NopHal, &mut platform, |_| panic!());
    size("activate", w.activate(&mut panel, &mut bus));
    size("reload", w.reload(&mut panel, &mut bus));
    size("suspend", w.suspend(&mut panel, &mut bus));
    size("service", w.service());
    size("stop", w.stop());
}
fn size(name: &str, f: impl Future + Send) {
    assert_send(&f);
    println!("{name} {}", size_of_val(&f));
    drop(f);
}

#[test]
fn changed_lease_generation_masks_the_panel_before_any_new_command() {
    let mut r = Rig::new();
    r.generation = Some(77);
    r.start();
    let commands = r.sensor().commands.len();
    r.generation = Some(78);
    r.peer = Model::new(Owner::Hub);
    // No in-band Reset is left in the freshly initialized queue.
    assert_eq!(r.run(Service), Err(Kind::Device));
    assert_eq!(r.c.state(), State::Lost);
    assert_eq!(r.power.delivery(), Delivery::Masked);
    assert_eq!(r.sensor().commands.len(), commands);
    assert!(!r.allowed());
    assert_eq!(r.peer.requests.len(), 0);
    r.sensor().reset();
    r.start();
    assert_eq!(r.peer.requests.len(), 1);
    r.finish();
}

#[test]
fn sensor_reset_reloads_before_irq_rearm_on_the_same_grant() {
    use syna_tcm::{Error, Event as Report, Fault as Trouble, Setting};
    let mut r = Rig::new();
    assert_eq!(r.run(Reload(false)), Err(Kind::Invalid));
    r.settings = &[Setting::Rate(0x129)];
    r.start();
    assert_eq!(r.sensor().parameters[0xe6], 0x129);
    r.sensor().reset();
    let mut buf = [0; 2048];
    let bus = r.claim.access(&r.c, &mut r.spi).unwrap();
    assert_eq!(
        r.h.run(r.touch.report(bus, &r.h, &mut buf)),
        Err(Error::Device(Trouble::Reset))
    );
    assert_eq!(r.sensor().parameters[0xe6], 0);
    r.sensor().reset();
    r.sensor().queue(0x11, &syna_tcm_model::touch(1, 33, 42));
    r.pins.input(false);
    r.run(Reload(true)).unwrap();
    assert_eq!(r.drains, 2);
    assert_eq!(r.peer.requests.len(), 1);
    assert_eq!(r.votes.writes.len(), 2);
    assert_eq!(r.power.delivery(), Delivery::Armed);
    assert_eq!(r.sensor().parameters[0xe6], 0x129);
    let bus = r.claim.access(&r.c, &mut r.spi).unwrap();
    assert!(matches!(
        r.h.run(r.touch.report(bus, &r.h, &mut buf)),
        Ok(Report::Touch(..))
    ));
    r.finish();
}
#[test]
fn interrupted_reload_and_transport_loss_fence_the_panel() {
    let mut r = Rig::new();
    r.start();
    assert_eq!(r.within(Reload(false), us(1)), None);
    assert_eq!(r.power.delivery(), Delivery::Masked);
    assert_eq!(r.claim.state(), Power::Busy);
    assert!(!r.allowed());
    assert_eq!(r.run(Reload(false)), Err(Kind::Invalid));
    r.finish();

    let mut r = Rig::new();
    r.start();
    let n = r.sensor().commands.len();
    r.peer.post(Event::Reset(2, 0));
    assert_eq!(r.run(Reload(false)), Err(Kind::Device));
    assert_eq!(r.sensor().commands.len(), n);
    assert_eq!(r.power.delivery(), Delivery::Masked);
    assert!(!r.allowed());
    r.start();
    r.finish();
}
