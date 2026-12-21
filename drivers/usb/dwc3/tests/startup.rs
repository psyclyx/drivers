//! Interrupt a gadget reconnect at the soft reset and each command
//! between reset and Run/Stop.
mod common;
use common::{G, World, config_for, world};
use dwc3::{
    Controller, EpCmd, Error, EventBuffer, GadgetState, Invalid, Wait,
    regs::{DWC3, GEVNTSIZ, Gevntsiz},
};
use dwc3_model::{Dwc3Model, ModelConfig};
use hw::{
    Mmio,
    time::{ms, us},
};
use probe::{
    audit,
    fault::{Faulty, Removal},
};
use sim::{DMA_BASE, Sim};

fn config() -> ModelConfig {
    ModelConfig {
        cmd_latency: us(10),
        soft_reset_latency: us(10),
        ..ModelConfig::default()
    }
}
fn ready(model: ModelConfig) -> (World, G) {
    let mut w = world(model);
    let s = &w.sim;
    s.run(w.ctrl.init(s, &mut w.ev)).unwrap();
    s.run(w.ctrl.start(s, &mut w.ev)).unwrap();
    let g = w.ctrl.gadget(s.mmio(), s.alloc(2048, 64)).unwrap();
    (w, g)
}
fn clean(w: &World) {
    let s = &w.sim;
    s.with_device(|m, _| assert!(m.violations().is_empty(), "{:?}", m.violations()));
    let t = s.records();
    assert_eq!(audit::fences(&t, DWC3).count(), 0);
    assert_eq!(audit::sync(&t, DWC3).count(), 0);
}

#[test]
fn resume_each_command_once_with_its_original_phy_guard_and_dma() {
    let (mut w, mut g) = ready(config());
    let s = &w.sim;
    let mut wrong = EventBuffer::new(s.mmio(), s.alloc(w.ev.len() as usize, 64), 1).unwrap();
    for issued in 0..=6 {
        assert_eq!(s.run_within(us(1), g.connect(s, &mut w.ev)), None);
        assert!(g.starting());
        assert_eq!(s.with_device(|m, _| m.commands.len()), issued);
        assert_eq!(g.phy_guard().depth(), u8::from(issued != 0));
        assert!(g.poll(0).is_none());
        assert!(g.poll(1).is_none());
        assert!(matches!(
            g.submit(s, 0, EpCmd::SetTransferResource),
            Err(Error::Invalid(Invalid::CommandBusy(0)))
        ));
        assert_eq!(
            s.run(g.generic_command(s, 0, 0)),
            Err(Invalid::TransferInFlight.into())
        );
        assert_eq!(
            s.run(g.connect(s, &mut wrong)),
            Err(Invalid::DmaRange.into())
        );
        assert_eq!(
            s.run(g.disconnect(s, &mut wrong, &mut |_| {})),
            Err(Invalid::DmaRange.into())
        );
        assert_eq!(
            w.ctrl.exit_checked(s),
            Err(Invalid::TransferInFlight.into())
        );
        s.advance(us(11));
    }
    s.run(g.connect(s, &mut w.ev)).unwrap();
    assert!(!g.starting());
    assert_eq!(g.state(), GadgetState::Connected);
    assert_eq!(g.phy_guard().depth(), 0);
    s.with_device(|m, _| {
        assert_eq!(m.stats.soft_resets, 2);
        assert_eq!(m.commands.len(), 6);
        assert!(m.started(0));
    });
    assert_eq!(
        s.run(g.disconnect(s, &mut wrong, &mut |_| {})),
        Err(Invalid::DmaRange.into())
    );
    s.run(g.disconnect(s, &mut w.ev, &mut |_| {})).unwrap();
    w.ctrl.exit_checked(s).unwrap();
    clean(&w);
}

#[test]
fn abort_without_attaching_at_every_startup_stage() {
    for stage in 0..=6 {
        let (mut w, mut g) = ready(config());
        let s = &w.sim;
        assert_eq!(
            s.run_within(us(stage * 10 + 1), g.connect(s, &mut w.ev)),
            None
        );
        assert!(g.starting());
        assert_eq!(
            s.run_within(us(1), g.disconnect(s, &mut w.ev, &mut |_| {})),
            None
        );
        assert_eq!(
            s.run(g.connect(s, &mut w.ev)),
            Err(Invalid::WrongRole.into())
        );
        s.run(g.disconnect(s, &mut w.ev, &mut |_| {})).unwrap();
        assert!(!g.starting());
        assert_eq!(g.phy_guard().depth(), 0);
        assert_eq!(g.state(), GadgetState::Disconnected);
        assert!(s.mmio().read(GEVNTSIZ).is_set(Gevntsiz::INTMASK));
        s.with_device(|m, _| {
            assert!(!m.is_running() && !m.started(0));
            assert_eq!(m.commands.len() as u64, stage);
            assert_eq!(m.stats.soft_resets, if stage == 0 { 2 } else { 3 });
        });
        s.run(g.connect(s, &mut w.ev)).unwrap();
        assert!(s.with_device(|m, _| m.is_running() && m.started(0)));
        s.run(g.disconnect(s, &mut w.ev, &mut |_| {})).unwrap();
        clean(&w);
    }
}

#[test]
fn late_setup_command_remains_owned_until_disconnect() {
    let (mut w, mut g) = ready(ModelConfig {
        cmd_latency: us(260),
        ..config()
    });
    let s = &w.sim;
    assert!(matches!(
        s.run(g.connect(s, &mut w.ev)),
        Err(Error::Timeout {
            waiting_for: Wait::EpCommand(0),
            ..
        })
    ));
    assert_eq!(g.state(), GadgetState::Failed);
    assert!(g.starting());
    assert_eq!(g.phy_guard().depth(), 1);
    s.run(g.disconnect(s, &mut w.ev, &mut |_| {})).unwrap();
    assert!(!g.starting());
    assert_eq!(g.phy_guard().depth(), 0);
    assert_eq!(s.with_device(|m, _| m.commands.len()), 1);
    assert_eq!(g.state(), GadgetState::Disconnected);
    clean(&w);
}

#[test]
fn surprise_removal_while_aborting_a_posted_setup() {
    fn run(k: u64) -> (u64, u64) {
        let model = config();
        let cfg = config_for(&model);
        let s = Sim::new(Dwc3Model::new(model), DMA_BASE);
        let plan = Removal::after(k);
        let regs = Faulty::new(s.mmio(), &plan);
        let mut ctrl = Controller::new(&regs, cfg).unwrap();
        let mut ev = EventBuffer::new(&regs, s.alloc(512, 64), 1).unwrap();
        s.run(ctrl.init(&s, &mut ev)).unwrap();
        s.run(ctrl.start(&s, &mut ev)).unwrap();
        let mut gadget = ctrl.gadget(&regs, s.alloc(2048, 64)).unwrap();
        assert_eq!(s.run_within(us(62), gadget.connect(&s, &mut ev)), None);
        assert!(s.with_device(|m, _| m.started(0)));
        let start = plan.accesses();
        let result = s
            .run_within(ms(5), async {
                gadget.disconnect(&s, &mut ev, &mut |_| {}).await?;
                ctrl.exit_checked(&s)
            })
            .expect("bounded");
        if k < plan.accesses() {
            assert_eq!(result, Err(Error::Gone), "at {k}");
        } else {
            result.unwrap();
        }
        (start, plan.accesses())
    }
    let (start, end) = run(u64::MAX);
    for k in start..=end {
        run(k);
    }
    println!("abort {} accesses", end - start);
}
