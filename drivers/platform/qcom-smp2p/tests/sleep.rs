//! System suspend with a peer wake source on a shared SMP2P word.
mod common;
use common::world;
use hw::{Mmio, testing::ZeroMmio, time::ms};
use proptest::prelude::*;
use qcom_smp2p::{
    Edges, Error, Invalid,
    sleep::{AWAKE, Config, Phase, SleepState},
};
use qcom_smp2p_model::Peer;
use qcom_smp2p_model::fixture::World;

const WAKE: u32 = 4;
const CONFIG: Config = Config::linux(WAKE);

fn output(w: &World) -> u32 {
    w.s.with_bus(|b| Peer::output(b, w.c.items().0.unwrap(), 0))
}

fn attach(w: &mut World, cfg: Config) -> SleepState {
    let mut pm = SleepState::new(0, 0, cfg).unwrap();
    w.c.configure(0, cfg.edges(w.c.edges(0).unwrap())).unwrap();
    pm.start(&w.c, &w.s, w.mem.memory().unwrap()).unwrap();
    pm
}
fn post(w: &mut World, p: &mut Peer, word: u32) {
    p.set("state", word);
    w.signal(p);
    w.s.run(w.c.poll(&w.s, &mut w.mem)).unwrap().unwrap();
}

#[test]
fn bad_configuration_does_not_change_output() {
    let mut w = world();
    for cfg in [
        Config::linux(0),
        Config::linux(5),
        Config {
            hold: ms(0),
            ..CONFIG
        },
        Config { awake: 3, ..CONFIG },
    ] {
        assert!(matches!(
            SleepState::new(0, 0, cfg),
            Err(Error::Invalid(Invalid::Config))
        ));
    }
    let mut pm = SleepState::new(0, 0, CONFIG).unwrap();
    assert_eq!(
        pm.start(&w.c, &w.s, w.mem.memory().unwrap()),
        Err(Error::Invalid(Invalid::Config))
    );
    assert_eq!(pm.phase(), Phase::Detached);
    assert!(pm.on_irq(&mut w.c, &w.s).is_err());
    w.c.configure(0, CONFIG.edges(Edges::default())).unwrap();
    let mut absent = SleepState::new(0, 1, CONFIG).unwrap();
    assert_eq!(
        absent.start(&w.c, &w.s, w.mem.memory().unwrap()),
        Err(Error::Invalid(Invalid::Index))
    );
    assert_eq!(output(&w), 0x10);
}

#[test]
fn rising_edge_extends_hold_and_preserves_neighbors() {
    let mut w = world();
    let mut pm = attach(&mut w, CONFIG);
    assert_eq!(output(&w), 0x10 | AWAKE);
    let mut peer = w.peer();
    post(&mut w, &mut peer, WAKE | 1);
    assert!(!pm.prepare(&mut w.c, &w.s, w.mem.memory().unwrap()).unwrap());
    assert_eq!(pm.remaining(w.s.now()), ms(200));
    assert_eq!(w.c.take(0).unwrap().unwrap().pins, 1);
    w.s.advance(ms(100));
    post(&mut w, &mut peer, 1);
    assert!(!pm.on_irq(&mut w.c, &w.s).unwrap());
    assert_eq!(pm.remaining(w.s.now()), ms(100));
    post(&mut w, &mut peer, WAKE | 1);
    // A second sample can drop before dispatch. Preserve the earlier rise.
    post(&mut w, &mut peer, 1);
    assert!(pm.on_irq(&mut w.c, &w.s).unwrap());
    w.s.advance(ms(199));
    assert!(pm.pending(w.s.now()));
    assert_eq!(output(&w), 0x10 | AWAKE);
    w.s.advance(ms(1));
    assert!(pm.prepare(&mut w.c, &w.s, w.mem.memory().unwrap()).unwrap());
    assert_eq!(output(&w), 0x10);
    assert!(pm.prepare(&mut w.c, &w.s, w.mem.memory().unwrap()).is_err());
    assert!(pm.stop(&w.c, &w.s, w.mem.memory().unwrap()).is_err());
    w.c.update(&w.s, w.mem.memory().unwrap(), 0, 0x80, 0x80)
        .unwrap();
    assert!(!pm.resume(&mut w.c, &w.s, w.mem.memory().unwrap()).unwrap());
    assert_eq!(output(&w), 0x90 | AWAKE);
    pm.stop(&w.c, &w.s, w.mem.memory().unwrap()).unwrap();
    assert_eq!(output(&w), 0x90);
    assert_eq!(pm.phase(), Phase::Detached);
}

#[test]
fn interrupted_suspend_is_latched_until_resume() {
    let mut w = world();
    let mut pm = attach(
        &mut w,
        Config {
            hold: ms(3),
            awake: 0x80,
            ..CONFIG
        },
    );
    assert_eq!(output(&w), 0x90);
    assert!(pm.prepare(&mut w.c, &w.s, w.mem.memory().unwrap()).unwrap());
    let mut peer = w.peer();
    post(&mut w, &mut peer, WAKE);
    assert!(pm.on_irq(&mut w.c, &w.s).unwrap());
    assert_eq!(pm.phase(), Phase::Interrupted);
    w.s.advance(ms(4));
    assert!(pm.remaining(w.s.now()).is_zero());
    assert!(pm.pending(w.s.now()));
    assert!(pm.resume(&mut w.c, &w.s, w.mem.memory().unwrap()).unwrap());
    assert!(!pm.pending(w.s.now()));
}

#[test]
fn system_pm_commit_and_abort() {
    use qcom_lpm::{Controller, Instruction, Limits, Mode, Request};
    use sim::{DMA_BASE, Sim};
    let h = Sim::new(qcom_mpm_model::Model::default(), DMA_BASE);
    let m = h.mmio();
    let mut wake = qcom_mpm::Controller::new(
        m.window(0),
        m.window(qcom_mpm_model::IPC_BASE),
        qcom_mpm::Config::HOLI,
    );
    wake.start(&h).unwrap();
    let mut votes = rpm_model::Model::default();
    let mut power =
        Controller::<ZeroMmio, 1, 1>::new([None], qcom_lpm_model::fixture::config([1], 1)).unwrap();
    power.start(&h).unwrap();
    let mut w = world();
    let mut peer = w.peer();
    let mut pm = attach(&mut w, CONFIG);
    for early in [true, false] {
        post(&mut w, &mut peer, 0);
        assert!(pm.prepare(&mut w.c, &w.s, w.mem.memory().unwrap()).unwrap());
        let mut req = Request::idle(0, Limits::ANY);
        req.mode = Mode::Suspend;
        assert!(power.begin(&h, &votes, &wake, req).unwrap().notify);
        h.run(power.prepare_system(&h, &mut votes, &mut wake, None, 1))
            .unwrap();
        if early {
            post(&mut w, &mut peer, WAKE);
            pm.on_irq(&mut w.c, &w.s).unwrap();
        }
        let pending = u64::from(pm.pending(w.s.now()));
        let result = power.commit(&h, 0, &votes, &mut wake, pending);
        if early {
            assert_eq!(result, Err(qcom_lpm::Invalid::Pending.into()));
        } else {
            assert!(matches!(result, Ok(Instruction::Suspend(_))));
            post(&mut w, &mut peer, WAKE);
        }
        assert!(power.exit(&h, 0, &mut wake).unwrap().is_some());
        assert!(pm.resume(&mut w.c, &w.s, w.mem.memory().unwrap()).unwrap());
        assert_eq!(output(&w), 0x10 | AWAKE);
        assert!(pm.pending(w.s.now()));
        w.s.advance(CONFIG.hold);
    }
    pm.stop(&w.c, &w.s, w.mem.memory().unwrap()).unwrap();
    assert_eq!(h.with_device(|m, _| m.requests), 1);
}

proptest! {
    #[test]
    fn shared_edges(bit in 0u8..32, rise in any::<u32>(), fall in any::<u32>(), enabled in any::<u32>()){
        let wake=1<<bit;
        let edges=Config::linux(wake).edges(Edges{rising:rise,falling:fall,enabled});
        prop_assert_eq!(edges.rising,rise|wake);
        prop_assert_eq!(edges.falling,fall&!wake);
        prop_assert_eq!(edges.enabled,enabled|wake);
    }
}

#[test]
fn masked_client_keeps_the_wake_signal() {
    use ipc::Signals;
    let mut w = world();
    let mut pm = attach(&mut w, CONFIG);
    let mut peer = w.peer();
    post(&mut w, &mut peer, WAKE | 3);
    {
        let mut p = w.c.port_masked(&mut w.mem, 0, 0, 2, 3).unwrap();
        assert_eq!(w.s.run(p.take(&w.s)), Ok(2));
        assert_eq!(w.s.run(p.take(&w.s)), Ok(0));
        assert_eq!(
            p.update(&w.s, 3 | AWAKE, 1),
            Err(Error::Invalid(Invalid::Config))
        );
        assert_eq!(p.update(&w.s, 3, 1), Ok(AWAKE | 0x11));
    }
    assert!(pm.on_irq(&mut w.c, &w.s).unwrap());
    assert_eq!(w.c.take(0).unwrap().unwrap().pins, 1);
    assert_eq!(w.c.take(0).unwrap(), None);
}
