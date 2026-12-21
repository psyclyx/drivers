//! AP-owned USB bridge rings, modem-owned endpoint processing.
#[path = "bridge/audit.rs"]
mod audit;
#[path = "bridge/restart.rs"]
mod restart;
#[path = "bridge/usb.rs"]
mod usb;
use super::{
    begin,
    external::{link, wifi},
    pending, stop,
};
use hw::{BusAddr, Mmio, Reg, Segment, time::us};
use qcom_gsi::{
    self as gsi, QueueState, Remote, RemoteOp, Slot,
    offload::{Peer, Xdci},
    regs::GENERIC_CMD,
};
use qcom_gsi_model::Fault as EngineFault;
use qcom_ipa::{
    Buffer, Delay, Fault, Invalid, Pipe,
    external::{Clearance, Client, External},
    modem::Event,
    regs::{
        ENDP_INIT_AGGR, ENDP_INIT_CFG, ENDP_INIT_CTRL, ENDP_INIT_CTRL_SCND, ENDP_INIT_HDR,
        ENDP_INIT_HDR_METADATA, ENDP_INIT_HOL_BLOCK_EN, ENDP_INIT_HOL_BLOCK_TIMER, ENDP_INIT_NAT,
        ENDP_INIT_RSRC_GRP, ENDP_INIT_SEQ, ENDP_STATUS, STRIDE,
    },
};
use qcom_ipa_model::{
    Fault as Inject, GSI,
    fixture::{self as f, DOWN, UP},
};

fn pipes() -> [Pipe; 7] {
    let mut pipes = f::pipes();
    pipes[2] = Pipe::bridge(UP, pipes[2].channel, 1, true).filtered();
    pipes[3] = Pipe::bridge(DOWN, pipes[3].channel, 2, false);
    pipes
}

fn fixture(delay: Delay, test: impl FnOnce(&f::System, &f::Core<'_>, &mut f::Engine)) {
    let pipes = pipes();
    let s = f::system(&pipes);
    let mut cfg = f::config(&pipes);
    cfg.delay = delay;
    let modem = [
        up(ENDP_INIT_HDR),
        down(ENDP_INIT_HDR),
        up(ENDP_INIT_CFG),
        up(ENDP_INIT_NAT),
        up(ENDP_INIT_HDR_METADATA),
        up(ENDP_STATUS),
        down(ENDP_STATUS),
        down(ENDP_INIT_AGGR),
    ];
    s.with_device(|m, _| {
        for (i, r) in modem.iter().enumerate() {
            m.set(*r, 1 + i as u32);
        }
    });
    let (mut c, mut g) = f::boot_with(&s, cfg);
    let mut slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&s, &mut c, &mut g, &mut slots);
    let mut slots = [Slot::new(); 8];
    let mut pool = [Buffer::new(s.alloc(512, 64))];
    let mut lan = f::start(&s, &mut c, &mut g, &mut slots, &mut pool);
    test(&s, &c, &mut g);
    stop(&s, &mut c, &mut g, &mut cmd, &mut lan);
    s.with_device(|m, _| {
        for (i, r) in modem.iter().enumerate() {
            assert_eq!(m.get(*r), 1 + i as u32);
            assert!(!m.writes.iter().any(|(offset, _)| *offset == r.offset));
        }
        if delay != Delay::Endpoint {
            assert!(
                !m.writes
                    .iter()
                    .any(|(offset, _)| *offset == up(ENDP_INIT_CTRL).offset)
            );
        }
    });
}

fn up(reg: Reg<u32>) -> Reg<u32> {
    reg.at(UP as usize, STRIDE)
}
fn down(reg: Reg<u32>) -> Reg<u32> {
    reg.at(DOWN as usize, STRIDE)
}
fn peer(producer: bool) -> Peer {
    let index = u64::from(!producer);
    Peer::Usb(Xdci {
        producer,
        trbs: Segment::new(BusAddr(0x2_0000_4000 + 256 * index), 256),
        command: BusAddr(0x1_0000_3210 + 16 * index),
        count: BusAddr(0x1_0000_1240 + 16 * index),
        kilobytes: 8,
        resource: 1,
    })
}
fn enable() -> Remote {
    Remote::new(0, pipes()[2].channel, RemoteOp::EnableFlow)
}
fn commands(s: &f::System) -> Vec<u32> {
    s.with_device(|m, _| {
        m.gsi
            .commands
            .iter()
            .filter_map(|&(r, v)| (r == GENERIC_CMD).then_some(v))
            .collect()
    })
}

#[test]
fn reject_bad_bindings_and_all_lost_endpoint_writes_before_start() {
    let mut bad = pipes();
    bad[2] = Pipe::bridge(UP, 5, 3, true);
    assert_eq!(f::config(&bad).validate(), Err(Invalid::Resource.into()));
    fixture(Delay::Flow, |s, c, g| {
        let a = link(pipes()[2]);
        let b = link(pipes()[3]);
        assert_eq!(
            External::new(c, UP, a, wifi(true)).unwrap_err(),
            Invalid::Endpoint.into()
        );
        assert_eq!(
            External::new(c, UP, a, peer(false)).unwrap_err(),
            Invalid::Direction.into()
        );
        assert_eq!(c.metadata(UP, 0), Err(Invalid::Direction.into()));
        assert_eq!(c.restore_status(1 << UP), Err(Invalid::Direction.into()));
        assert_eq!(c.delay(UP, true), Err(Invalid::Direction.into()));
        let mut tx = External::new(c, UP, a, peer(true)).unwrap();
        let mut rx = External::new(c, DOWN, b, peer(false)).unwrap();
        for (ext, reg, stale) in [
            (&mut tx, up(ENDP_INIT_SEQ), 0),
            (&mut rx, down(ENDP_INIT_CFG), 0x100),
        ] {
            s.with_device(|m, _| {
                m.set(reg, stale);
                m.inject(Inject::Discard(reg));
            });
            assert_eq!(
                s.run(ext.connect(s, c, g)),
                Err(Fault::Endpoint(reg.offset).into())
            );
            assert_eq!(ext.state(), QueueState::New);
        }
        for (reg, stale) in [
            (down(ENDP_INIT_RSRC_GRP), 0),
            (down(ENDP_INIT_HOL_BLOCK_EN), 1),
            (down(ENDP_INIT_HOL_BLOCK_TIMER), 0),
        ] {
            s.with_device(|m, _| {
                m.set(reg, stale);
                m.inject(Inject::Discard(reg));
            });
            assert_eq!(
                s.run(rx.connect(s, c, g)),
                Err(Fault::Endpoint(reg.offset).into())
            );
            assert_eq!(rx.state(), QueueState::New);
        }
        s.run(rx.connect(s, c, g)).unwrap();
        s.run(rx.release(s, g)).unwrap();
    });
}

#[test]
fn interrupted_primary_hold_requires_both_reply_and_hardware_state() {
    fixture(Delay::Flow, |s, c, g| {
        let mut ext = External::new(c, UP, link(pipes()[2]), peer(true)).unwrap();
        s.run(ext.connect(s, c, g)).unwrap();
        assert_eq!(s.run_within(us(11), ext.start(s, c, g)), None);
        assert_eq!(g.pending_remote(), Some(enable()));
        assert_eq!(ext.state(), QueueState::Starting);
        assert_eq!(s.run(ext.release(s, g)), Err(Invalid::Busy.into()));
        assert!(ext.resource(g, 2).is_err());
        s.with_device(|m, _| m.inject(Inject::Gsi(EngineFault::State(2))));
        assert_eq!(
            s.run(ext.start(s, c, g)),
            Err(Fault::Flow(enable().channel).into())
        );
        assert_eq!(commands(s), [enable().encode().unwrap()]);
        for code in [2, 6] {
            s.with_device(|m, _| m.inject(Inject::Gsi(EngineFault::Reply(code, 0))));
            assert_eq!(
                s.run(ext.start(s, c, g)),
                Err(Fault::Gsi(gsi::Fault::Remote(code)).into())
            );
            assert_eq!(ext.state(), QueueState::Starting);
        }
        s.run(ext.start(s, c, g)).unwrap();
        assert_eq!(commands(s), [enable().encode().unwrap(); 4]);
        assert_eq!(ext.state(), QueueState::Running);
        assert!(g.flow_controlled(enable().channel).unwrap());
        s.run(ext.stop(s, c, g)).unwrap();
        assert_eq!(s.run_within(us(11), ext.start(s, c, g)), None);
        pending(ext.stop(s, c, g));
        assert_eq!(ext.state(), QueueState::Starting);
        s.run(ext.stop(s, c, g)).unwrap();
        assert_eq!(commands(s), [enable().encode().unwrap(); 5]);
        assert_eq!(ext.state(), QueueState::Paused);
        s.run(ext.release(s, g)).unwrap();
    });
}

#[test]
fn producer_offline_uses_secondary_register_during_cancelled_start_or_modem_clear() {
    fn ignore(_: Event<'_>) {}
    for interrupted in [false, true] {
        fixture(Delay::UsbFlow, |s, c, g| {
            let mut ext = External::new(c, UP, link(pipes()[2]), peer(true)).unwrap();
            s.run(ext.connect(s, c, g)).unwrap();
            if interrupted {
                assert_eq!(s.run_within(us(11), ext.start(s, c, g)), None);
                pending(ext.offline(s, c, g));
                assert_eq!(ext.clearance(), Clearance::Recovering);
                assert_eq!(ext.state(), QueueState::Starting);
            } else {
                s.run(ext.start(s, c, g)).unwrap();
                let (mut service, mut port, _) = begin(s);
                port.stalled = true;
                let mut client = Client {
                    link: &mut service,
                    port: &mut port,
                    event: ignore,
                };
                pending(ext.suspend(s, c, g, &mut client));
                assert_eq!(ext.clearance(), Clearance::Enabling);
                service.disconnect(s);
            }
            let reg = up(ENDP_INIT_CTRL_SCND);
            s.with_device(|m, _| {
                m.set(reg, 2);
                m.inject(Inject::Discard(reg));
            });
            assert_eq!(
                s.run(ext.offline(s, c, g)),
                Err(Fault::Endpoint(reg.offset).into())
            );
            assert_eq!(ext.clearance(), Clearance::Recovering);
            s.run(ext.offline(s, c, g)).unwrap();
            assert_eq!(s.mmio().read(reg), 0);
            assert!(ext.pending().is_none());
            assert_eq!(ext.state(), QueueState::Paused);
            assert_eq!(commands(s), [enable().encode().unwrap()]);
            s.run(ext.start(s, c, g)).unwrap();
            assert_eq!(commands(s), [enable().encode().unwrap(); 2]);
            s.run(ext.stop(s, c, g)).unwrap();
            s.run(ext.release(s, g)).unwrap();
        });
    }
}

#[test]
fn direct_or_external_hold_never_issues_generic_commands() {
    for policy in [Delay::Endpoint, Delay::External] {
        fixture(policy, |s, c, g| {
            let mut ext = External::new(c, UP, link(pipes()[2]), peer(true)).unwrap();
            if policy == Delay::Endpoint {
                let r = up(ENDP_INIT_CTRL);
                s.with_device(|m, _| m.inject(Inject::Discard(r)));
                assert_eq!(
                    s.run(ext.connect(s, c, g)),
                    Err(Fault::Endpoint(r.offset).into())
                );
                assert_eq!(ext.state(), QueueState::New);
            }
            s.run(ext.connect(s, c, g)).unwrap();
            for _ in 0..2 {
                s.run(ext.start(s, c, g)).unwrap();
                assert_eq!(
                    s.mmio().read(up(ENDP_INIT_CTRL)),
                    if policy == Delay::Endpoint { 2 } else { 0 }
                );
                if policy == Delay::Endpoint {
                    s.with_device(|m, _| m.set(up(ENDP_INIT_CTRL), 0));
                }
                s.run(ext.stop(s, c, g)).unwrap();
            }
            assert_eq!(commands(s), Vec::<u32>::new());
            s.run(ext.release(s, g)).unwrap();
        });
    }
}

#[test]
fn modem_loss_during_local_start_stops_without_issuing_a_hold() {
    fixture(Delay::Flow, |s, c, g| {
        let mut ext = External::new(c, UP, link(pipes()[2]), peer(true)).unwrap();
        s.run(ext.connect(s, c, g)).unwrap();
        pending(ext.start(s, c, g));
        assert_eq!(ext.state(), QueueState::Starting);
        let reg = up(ENDP_INIT_CTRL_SCND);
        s.with_device(|m, _| m.set(reg, 2));
        s.run(ext.offline(s, c, g)).unwrap();
        assert_eq!(s.mmio().read(reg), 0);
        assert_eq!(commands(s), Vec::<u32>::new());
        assert_eq!(ext.state(), QueueState::Paused);
        s.run(ext.release(s, g)).unwrap();
    });
}
