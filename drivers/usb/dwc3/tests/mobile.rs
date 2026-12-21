//! Runtime PM, wake signaling, fixed FIFOs and offload clients.
mod common;
use common::{config_for, configured_with, control, events, fast, world_with};
use dwc3::{
    Config, Controller, DrMode, Error, EventBuffer, Fault, GadgetState, Handled, IncrBurst,
    Invalid, LinkState, Offload, Properties, Quirks, State, Wait,
    regs::{self as r, Dctl, Devten, Gctl, Gsbuscfg0, Gusb2phycfg},
    wire::{
        cmd::{self, EpType, dgcmd},
        fifo,
    },
};
use dwc3_model::{Dwc3Model, Fault as Inject, ModelConfig};
use hw::{Mmio, time::ms};
use probe::{
    audit,
    fault::{Faulty, Removal},
};
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};
use usb::wire::ch9::{SetupPacket, Speed, feature};

fn host_config() -> Config {
    let mut props = Properties::LINUX
        .dr_mode(DrMode::Host)
        .with(Quirks::DIS_U2_SUSPHY | Quirks::DIS_ENBLSLPM | Quirks::DISABLE_CLK_GATING);
    props.incr_burst = IncrBurst::from_sizes(&[4, 64, 8]);
    props.gsbuscfg0_reqinfo = Some(0x369c);
    let mut cfg = Config::new(props);
    cfg.timeouts = fast();
    cfg
}

#[test]
fn host_retention_restores_quirks_and_keeps_bus_attributes() {
    let mut w = world_with(ModelConfig::default(), &host_config());
    let sim = &w.sim;
    let ctrl = &mut w.ctrl;
    sim.run(ctrl.init(sim, &mut w.ev)).unwrap();
    sim.run(ctrl.start(sim, &mut w.ev)).unwrap();
    let mmio = sim.mmio();
    let bus = mmio.read(r::GSBUSCFG0);
    assert_eq!(bus.get(Gsbuscfg0::INCRBRST), 0x21);
    assert_eq!(bus.get(Gsbuscfg0::REQINFO), 0x369c);
    assert!(mmio.read(r::GCTL).is_set(Gctl::DSBLCLKGTNG));
    assert_eq!(ctrl.resume_host(sim), Err(Invalid::WrongRole.into()));
    ctrl.host_started();
    let before = sim.now();
    sim.run(ctrl.suspend_host(sim)).unwrap();
    assert_eq!(ctrl.state(), State::HostSuspended);
    assert!(sim.now().since(before) >= fast().host_suspend);
    let cfg = mmio.read(r::GUSB2PHYCFG);
    assert!(cfg.is_set(Gusb2phycfg::SUSPHY));
    assert!(cfg.is_set(Gusb2phycfg::ENBLSLPM));
    ctrl.resume_host(sim).unwrap();
    assert_eq!(ctrl.state(), State::Host);
    let active = mmio.read(r::GUSB2PHYCFG);
    assert!(!active.is_set(Gusb2phycfg::SUSPHY));
    assert!(!active.is_set(Gusb2phycfg::ENBLSLPM));
}

#[test]
fn retained_host_catches_removal() {
    let run = |k| {
        let s = Sim::new(Dwc3Model::new(ModelConfig::default()), DMA_BASE);
        let remove = Removal::after(k);
        let mut ctrl = Controller::new(Faulty::new(s.mmio(), &remove), host_config()).unwrap();
        let mut ev = EventBuffer::new(s.mmio(), s.alloc(4096, 64), 0).unwrap();
        let result = s
            .run_within(ms(20), async {
                ctrl.init(&s, &mut ev).await?;
                ctrl.start(&s, &mut ev).await?;
                let start = remove.accesses();
                ctrl.suspend_host(&s).await?;
                ctrl.resume_host(&s)?;
                Ok::<_, Error>(start)
            })
            .unwrap();
        if remove.lost_reads() != 0 {
            assert_eq!(result, Err(Error::Gone));
        }
        (result.ok(), remove.accesses())
    };
    let (start, end) = run(u64::MAX);
    for k in start.unwrap()..=end {
        run(k);
    }
}

#[test]
fn gadget_power_loss_reconnects_only_a_live_pullup() {
    let model = ModelConfig::default();
    let (mut w, mut g, mut f) = configured_with(model.clone(), &config_for(&model), Speed::High);
    let s = &w.sim;
    assert_eq!(
        s.run(g.suspend(s, &mut w.ev, &mut |_| {})),
        Err(Invalid::TransferInFlight.into())
    );
    f.unconfigure(s, &mut g);
    s.run(g.suspend(s, &mut w.ev, &mut |_| {})).unwrap();
    assert_eq!(g.state(), GadgetState::Quiesced);
    w.ev.cleanup().unwrap();
    w.ctrl.exit(s);
    s.run(w.ctrl.init(s, &mut w.ev)).unwrap();
    s.run(w.ctrl.start(s, &mut w.ev)).unwrap();
    s.run(g.resume(s, &mut w.ev)).unwrap();
    assert_eq!(g.state(), GadgetState::Connected);
    s.run(g.disconnect(s, &mut w.ev, &mut |_| {})).unwrap();
    s.run(g.suspend(s, &mut w.ev, &mut |_| {})).unwrap();
    s.run(g.resume(s, &mut w.ev)).unwrap();
    assert_eq!(g.state(), GadgetState::Disconnected);
}

#[test]
fn remote_wake_waits_for_host_arm_and_recovers_after_busy_controller() {
    let cfg = ModelConfig::default();
    let (mut w, mut g, mut f) = configured_with(cfg.clone(), &config_for(&cfg), Speed::High);
    g.set_wakeup_configured(true);
    assert_eq!(
        w.sim.run(g.remote_wakeup(&w.sim)),
        Err(Invalid::Wakeup.into())
    );
    let setup = SetupPacket::set_device_feature(feature::DEVICE_REMOTE_WAKEUP);
    assert_eq!(control(&mut w, &mut g, &mut f, setup, &[]), Some(vec![]));
    let s = &w.sim;
    assert_eq!(s.run(g.remote_wakeup(s)), Err(Invalid::Wakeup.into()));
    s.with_device(|m, cx| m.link_change(cx, LinkState::U3));
    assert!(!g.can_retain(&w.ev).unwrap());
    assert_eq!(events(s, &mut g, &mut w.ev), [Handled::Suspended]);
    assert!(g.can_retain(&w.ev).unwrap());
    s.with_device(|m, _| m.inject(Inject::ControllerNotReady));
    assert!(matches!(
        s.run(g.remote_wakeup(s)),
        Err(Error::Timeout {
            waiting_for: Wait::LinkState,
            ..
        })
    ));
    assert!(!s.mmio().read(r::DEVTEN).is_set(Devten::ULSTCNGEN));
    s.with_device(|m, _| m.clear_faults());
    s.run(g.remote_wakeup(s)).unwrap();
    assert_eq!(g.link_state(), LinkState::Recovery);
    assert_eq!(s.mmio().read(r::DCTL).get(Dctl::ULSTCHNGREQ), 8);
    s.with_device(|m, cx| m.link_change(cx, LinkState::U0));
    assert_eq!(events(s, &mut g, &mut w.ev), [Handled::Resumed]);
    assert!(!g.can_retain(&w.ev).unwrap());
    assert!(!s.mmio().read(r::DEVTEN).is_set(Devten::ULSTCNGEN));
    assert_eq!(s.run(g.function_wakeup(s, 1)), Err(Invalid::Wakeup.into()));
}

#[test]
fn function_wake_coalesces_and_retries_only_pending_interfaces() {
    let cfg = ModelConfig::default();
    let (mut w, mut g, _) = configured_with(cfg.clone(), &config_for(&cfg), Speed::Super);
    let s = &w.sim;
    g.set_wakeup_configured(true);
    s.run(g.function_wakeup(s, 4)).unwrap();
    s.with_device(|m, cx| m.link_change(cx, LinkState::U3));
    assert_eq!(events(s, &mut g, &mut w.ev), [Handled::Suspended]);
    for i in [200, 0, 200, 255, 127] {
        s.run(g.function_wakeup(s, i)).unwrap();
    }
    assert!(!g.can_retain(&w.ev).unwrap());
    s.with_device(|m, cx| {
        m.inject(Inject::GenericStatus(4));
        m.link_change(cx, LinkState::U0);
    });
    let event = w.ev.batch(s).unwrap().next().unwrap();
    assert_eq!(
        s.run(g.handle(s, event)),
        Err(Fault::GenericCommand(4).into())
    );
    s.run(g.flush_function_wakes(s)).unwrap();
    s.run(g.flush_function_wakes(s)).unwrap();
    let sent = s.with_device(|m, _| {
        m.generic
            .iter()
            .filter_map(|&(cmd, param)| (cmd == dgcmd::DEV_NOTIFICATION).then_some(param))
            .collect::<Vec<_>>()
    });
    assert_eq!(sent, [0x41, 1, 1, 0x7f1, 0xc81, 0xff1]);
}

#[test]
fn reset_invalidates_pending_wakes() {
    let cfg = ModelConfig::default();
    let (mut w, mut g, _) = configured_with(cfg.clone(), &config_for(&cfg), Speed::Super);
    let s = &w.sim;
    g.set_wakeup_configured(true);
    s.with_device(|m, cx| m.link_change(cx, LinkState::U3));
    events(s, &mut g, &mut w.ev);
    s.run(g.function_wakeup(s, 25)).unwrap();
    s.with_device(Dwc3Model::bus_reset);
    events(s, &mut g, &mut w.ev);
    s.run(g.flush_function_wakes(s)).unwrap();
    s.with_device(|m, _| assert!(m.generic.iter().all(|cmd| cmd.0 != dgcmd::DEV_NOTIFICATION)));
}

#[test]
fn offload_endpoints_route_events_and_accept_external_chains() {
    let mut model = ModelConfig::default();
    model.hwparams[1] = (model.hwparams[1] & !(0x3f << 15)) | (3 << 15);
    let mut cfg = config_for(&model);
    cfg.props.reserved_endpoints = 1 << 5;
    let (w, mut g, _) = configured_with(model, &cfg, Speed::Super);
    let sim = &w.sim;
    let off = Offload {
        number: 5,
        max_packet: 1024,
        max_burst: 3,
        interrupt: 2,
        streams: false,
    };
    for bad in [
        Offload {
            interrupt: 3,
            ..off
        },
        Offload { number: 1, ..off },
        Offload { number: 3, ..off },
    ] {
        assert_eq!(
            sim.run(g.enable_offload(sim, bad)),
            Err(Invalid::Offload.into())
        );
    }
    sim.run(g.enable_offload(sim, off)).unwrap();
    assert!(g.is_enabled(5));
    assert_eq!(g.update_offload(sim, 5), Err(Invalid::NotStarted.into()));
    let addr = 0x00a2_0001_0000_5000;
    let started = sim.run(g.start_offload(sim, 5, addr, false)).unwrap();
    assert!(started.resource > 0);
    assert_eq!(
        sim.run(g.start_offload(sim, 5, addr, false)),
        Err(Invalid::TransferInFlight.into())
    );
    g.update_offload(sim, 5).unwrap();
    sim.run(g.disable_offload(sim, 5)).unwrap();
    assert!(!g.is_enabled(5));
    sim.with_device(|m, _| {
        let commands = m
            .commands
            .iter()
            .filter(|cmd| cmd.0 == 5)
            .collect::<Vec<_>>();
        assert_eq!(commands[0].1, cmd::DEPCMD_SETEPCONFIG);
        assert_eq!(commands[0].2[1] & 0xfff, 0xb02);
        assert_eq!(commands[2].2, [0x00a2_0001, 0x5000, 0]);
        assert!(!m.started(5));
    });
    let dbm = Offload {
        number: 4,
        interrupt: 0,
        ..off
    };
    sim.run(g.enable_offload(sim, dbm)).unwrap();
    sim.run(g.start_offload(sim, 4, 0x8000, true)).unwrap();
    assert!(w.ev.pending().unwrap() >= 4);
    sim.run(g.disable_offload(sim, 4)).unwrap();
    let trace = sim.records();
    assert!(audit::fences(&trace, r::DWC3).next().is_none());
    assert!(audit::sync(&trace, r::DWC3).next().is_none());
}

#[test]
fn fixed_byte_budget_preserves_the_last_byte_and_control_fifo() {
    let model = ModelConfig::default();
    let mut cfg = config_for(&model);
    cfg.props = cfg.props.with(Quirks::TX_FIFO_RESIZE);
    let used = 0x42 + 130;
    cfg.props.tx_fifo_bytes = used * 8;
    let mut w = world_with(model.clone(), &cfg);
    let mut g = common::bring_up(&mut w);
    for _ in 0..2 {
        assert!(matches!(
            g.check_config(1),
            Err(Error::Invalid(Invalid::TxFifo { .. }))
        ));
    }
    cfg.props.tx_fifo_bytes += 1;
    let (w, mut g, _) = configured_with(model, &cfg, Speed::High);
    assert_eq!(g.check_config(1), Ok(()));
    assert_eq!(
        w.sim.mmio().read(r::GTXFIFOSIZ.at(1, 4)),
        (0x42 << 16) | 0x82
    );
    assert_eq!(
        fifo::fixed_words(64, EpType::Bulk, 7, true),
        Some(6 * 129 + 1)
    );
    assert_eq!(
        fifo::fixed_words(64, EpType::Bulk, 7, false),
        Some(3 * 129 + 1)
    );
    assert_eq!(
        fifo::fixed_words(64, EpType::Isochronous, 7, false),
        Some(6 * 129 + 1)
    );
}

proptest! {
    #[test]
    fn bursts_and_notifications(index in 0u32..9,interface:u8){
        let beats=1<<index;
        let incr=IncrBurst::new(beats,true);
        prop_assert_eq!(incr.is_some(),index!=1);
        if let Some(incr)=incr{
            let expect=if index==0{1}else{1|(1<<(index-1))};
            prop_assert_eq!(incr.bits(),expect);
        }
        prop_assert_eq!(dgcmd::function_wake(interface),1|(u32::from(interface)<<4));
    }

    #[test]
    fn fixed_fifos(first:u32,used in 0u32..0x10000,size in 0u32..4096,limit in 0u32..0x1ffff){
        let placed=fifo::place_fixed(first,used,size,limit);
        let start=(first>>16)+used;
        prop_assert_eq!(placed.is_some(),size>0&&start+size<=0x1_0000&&used+size<limit);
        if let Some((reg,last))=placed{
            prop_assert_eq!(reg>>16,start);
            prop_assert_eq!(reg&0x7fff,size);
            prop_assert_eq!(last,used+size);
        }
    }
}
