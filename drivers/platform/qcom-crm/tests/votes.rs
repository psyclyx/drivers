//! Software votes, channel switches, limits and recovery on all blocks.
use hw::{Kind, time::ms};
use proptest::prelude::*;
use qcom_crm::{Controller, Error, Fault, Invalid, State, Unsupported, regs::Channel};
use qcom_crm_model::{Injection, Model, ModelConfig};
use rpmh::{
    bcm,
    crm::{Client, Crm, Resource, Vote, state},
};
use sim::{DMA_BASE, Sim, SimMmio};

type Dut = Controller<SimMmio<Model>>;
const ALL: [ModelConfig; 3] = [ModelConfig::CAMERA, ModelConfig::DISPLAY, ModelConfig::PCIE];
const KINDS: [Resource; 3] = [Resource::Level, Resource::Bandwidth, Resource::PassThrough];

fn world(cfg: ModelConfig) -> (Sim<Model>, Dut) {
    let s = Sim::new(Model::new(cfg), DMA_BASE);
    let mut c = Controller::new(s.mmio(), cfg.platform);
    c.start(&s).unwrap();
    (s, c)
}
fn run<T>(s: &Sim<Model>, f: impl Future<Output = T>) -> T {
    s.run_within(ms(20_000), f).expect("stalled")
}
fn clean(s: &Sim<Model>) {
    s.with_device(|d, _| assert_eq!(d.violations, [""; 0]));
}
fn vote(client: Client, resource: Resource, index: u8, state: u8, data: u32) -> Vote {
    Vote {
        client,
        resource,
        index,
        state,
        data,
    }
}
fn data(kind: Resource, v: u32) -> u32 {
    if kind == Resource::Level {
        v & 7
    } else {
        bcm::Vote {
            x: v.into(),
            y: v.into(),
        }
        .arbitrated()
    }
}

#[test]
fn blocks_identify() {
    for cfg in ALL {
        let (_s, c) = world(cfg);
        assert_eq!(c.state(), State::Ready);
        assert_eq!(c.version(), (3, 1));
        let p = c.parameters();
        assert_eq!(p.resources, cfg.resources);
        assert_eq!((p.hardware, p.states), (cfg.platform.hardware, cfg.states));
    }
}
#[test]
fn start_checks_the_block() {
    let try_with = |offset: usize, v: u32| {
        let cfg = ModelConfig::PCIE;
        let s = Sim::new(Model::new(cfg), DMA_BASE);
        s.with_device(|d, _| d.poke(cfg.platform.common + offset, v));
        Controller::new(s.mmio(), cfg.platform).start(&s)
    };
    let no = |e| Err(Error::Unsupported(e));
    assert_eq!(try_with(0xc, 0), no(Unsupported::Disabled));
    let good = 5 | 2 << 4 | 2 << 6 | 2 << 14 | 1 << 18 | 6 << 26;
    assert_eq!(try_with(4, good), Ok(()));
    assert_eq!(try_with(4, good & !(3 << 14)), no(Unsupported::Clients));
    assert_eq!(try_with(4, good + (1 << 6)), no(Unsupported::Layout));
    assert_eq!(try_with(4, good + 1), no(Unsupported::Layout));
    assert_eq!(try_with(4, u32::MAX), Err(Error::Gone));
}
#[test]
fn software_votes_hold() {
    for cfg in ALL {
        let (s, mut c) = world(cfg);
        let l = cfg.platform.layout;
        let me = cfg.platform.software;
        for (k, kind) in KINDS.into_iter().enumerate() {
            for i in 0..cfg.resources[k] {
                for (st, v) in [(state::ACTIVE, 5), (state::SLEEP, 1), (state::WAKE, 4)] {
                    let v = data(kind, v);
                    run(&s, c.vote(&s, vote(Client::Software(me), kind, i, st, v))).unwrap();
                    let got = s.with_device(|d, _| d.register(l.software(me, k, i, st).offset));
                    assert_eq!(got & !(1 << 31), v);
                }
                if k == 0 {
                    assert_eq!(c.level(i), Ok(5));
                }
            }
        }
        clean(&s);
    }
}
#[test]
fn hardware_votes_wait_for_apply() {
    for cfg in ALL {
        let (s, mut c) = world(cfg);
        let last = cfg.platform.hardware - 1;
        let k = if cfg.resources[0] != 0 { 0 } else { 2 };
        let top = cfg.states - 1;
        for round in 1..5 {
            let v = data(KINDS[k], round);
            let one = vote(Client::Hardware(last), KINDS[k], 0, top, v);
            run(&s, c.vote(&s, one)).unwrap();
            s.with_device(|d, _| assert_ne!(d.held(last, k, 0, top), Some(v)));
            run(&s, c.apply(&s, last)).unwrap();
            s.with_device(|d, _| {
                if cfg.platform.deferred {
                    assert_ne!(
                        d.held(last, k, 0, top),
                        Some(v),
                        "not before the frame ends"
                    );
                    d.frame(last);
                }
                assert_eq!(d.held(last, k, 0, top), Some(v));
                assert_eq!(d.held(last, k, 0, 0), Some(0));
                assert_eq!(d.held(0, k, 0, top), None, "other clients");
            });
        }
        clean(&s);
    }
}
#[test]
fn requests_are_checked() {
    let (s, mut c) = world(ModelConfig::CAMERA);
    let hw = Client::Hardware(2);
    let mut ask = |v| run(&s, c.vote(&s, v));
    let level = |client, i, st, d| vote(client, Resource::Level, i, st, d);
    assert_eq!(ask(level(hw, 7, 1, 7)), Ok(()));
    let bad = |e| Err(Error::Invalid(e));
    assert_eq!(ask(level(hw, 8, 1, 7)), bad(Invalid::Resource(8)));
    assert_eq!(ask(level(hw, 7, 2, 7)), bad(Invalid::PowerState(2)));
    assert_eq!(ask(level(hw, 7, 1, 8)), bad(Invalid::Data(8)));
    assert_eq!(
        ask(level(Client::Hardware(3), 0, 0, 0)),
        bad(Invalid::Client)
    );
    assert_eq!(
        ask(level(Client::Software(1), 0, 0, 0)),
        bad(Invalid::Client)
    );
    assert_eq!(
        ask(vote(hw, Resource::Bandwidth, 0, 0, 5)),
        bad(Invalid::Data(5))
    );
    assert_eq!(
        ask(vote(hw, Resource::PassThrough, 0, 0, bcm::VALID)),
        Err(Error::Unsupported(Unsupported::Kind))
    );
    assert_eq!(run(&s, c.apply(&s, 3)), bad(Invalid::Client));
    assert_eq!(c.level(8), Err(Error::Invalid(Invalid::Resource(8))));
    let mut cold = Controller::new(s.mmio(), ModelConfig::CAMERA.platform);
    assert_eq!(run(&s, cold.apply(&s, 0)), bad(Invalid::State));
    // A bit outside the two channels.
    let r = ModelConfig::CAMERA
        .platform
        .layout
        .channel(0, Channel::Update);
    s.with_device(|d, _| d.poke(r.offset, 4));
    assert_eq!(
        run(&s, c.apply(&s, 0)),
        Err(Error::Device(Fault::Channel(4)))
    );
}
#[test]
fn a_late_vote_is_awaited() {
    let (s, mut c) = world(ModelConfig::PCIE);
    let me = Client::Software(0);
    let one = |v| vote(me, Resource::Level, 1, state::ACTIVE, v);
    s.with_device(|d, _| d.inject(Some(Injection::Mute)));
    assert_eq!(
        run(&s, c.vote(&s, one(3))).map_err(|e| e.kind()),
        Err(Kind::Timeout)
    );
    assert_eq!(
        run(&s, c.vote(&s, one(4))).map_err(|e| e.kind()),
        Err(Kind::Timeout),
        "the first one still counts"
    );
    assert_eq!(c.level(1), Ok(3), "the second was not sent");
    // The answer arrives after all.
    let status = ModelConfig::PCIE
        .platform
        .layout
        .irq(0, 0, 1, qcom_crm::regs::Irq::Status);
    s.with_device(|d, _| {
        d.inject(None);
        d.poke(status.offset, 1);
    });
    run(&s, c.vote(&s, one(4))).unwrap();
    assert_eq!(c.level(1), Ok(4));
    clean(&s);
}
#[test]
fn a_late_switch_is_awaited() {
    let (s, mut c) = world(ModelConfig::PCIE);
    run(&s, c.apply(&s, 0)).unwrap();
    s.with_device(|d, _| d.inject(Some(Injection::Mute)));
    for _ in 0..2 {
        let r = run(&s, c.apply(&s, 0));
        assert_eq!(r.map_err(|e| e.kind()), Err(Kind::Timeout));
    }
    clean(&s);
    s.with_device(|d, _| {
        d.inject(None);
        d.frame(0);
    });
    run(&s, c.apply(&s, 0)).unwrap();
    clean(&s);
}
#[test]
fn power_loss() {
    let (s, mut c) = world(ModelConfig::CAMERA);
    let v = vote(Client::Hardware(1), Resource::Level, 3, 1, 6);
    run(&s, c.vote(&s, v)).unwrap();
    run(&s, c.apply(&s, 1)).unwrap();
    s.with_device(|d, _| d.collapse());
    c.restore().unwrap();
    let behave = ModelConfig::CAMERA
        .platform
        .layout
        .channel(2, Channel::Behave);
    s.with_device(|d, _| {
        assert_eq!(d.register(behave.offset), 1);
        assert_eq!(d.held(1, 0, 3, 1), None);
    });
    run(&s, c.apply(&s, 1)).unwrap();
    s.with_device(|d, _| assert_eq!(d.held(1, 0, 3, 1), Some(6)));
}
proptest! {
    /// After an apply the hardware follows the last votes of that client,
    /// and only of that client.
    #[test]
    fn hardware_votes(
        block in 0usize..3,
        ops in prop::collection::vec((0u8..9, 0u8..20, 0u8..5, 0u32..8, any::<bool>()), 1..60),
    ) {
        let cfg = ALL[block];
        let (s, mut c) = world(cfg);
        let slots: Vec<(usize, u8)> = (0..3)
            .flat_map(|k| (0..cfg.resources[k]).map(move |i| (k, i)))
            .collect();
        let mut want = std::collections::BTreeMap::new();
        let mut held = want.clone();
        for (client, slot, st, v, apply) in ops {
            let client = client % cfg.platform.hardware;
            let (k, i) = slots[usize::from(slot) % slots.len()];
            let st = st % cfg.states;
            let v = data(KINDS[k], v);
            run(&s, c.vote(&s, vote(Client::Hardware(client), KINDS[k], i, st, v))).unwrap();
            want.insert((client, k, i, st), v);
            if apply {
                run(&s, c.apply(&s, client)).unwrap();
                s.with_device(|d, _| d.frame(client));
                for (key, v) in want.iter().filter(|(key, _)| key.0 == client) {
                    held.insert(*key, *v);
                }
            }
        }
        s.with_device(|d, _| {
            for ((c, k, i, st), v) in &held {
                assert_eq!(d.held(*c, *k, *i, *st), Some(*v));
            }
        });
        clean(&s);
    }
}
