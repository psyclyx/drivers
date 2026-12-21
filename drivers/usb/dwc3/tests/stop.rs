//! End Transfer races with control transfers, late commands and cancellation.
mod common;

use common::{Ep, Function, G, World, config_for, configured_with, events, settle};
use core::{
    pin::pin,
    task::{Context, Waker},
    time::Duration,
};
use dwc3::gadget::{Ep0Phase, Handled};
use dwc3::regs::DWC3;
use dwc3::wire::cmd::DEPCMD_ENDTRANSFER;
use dwc3::{CmdStatus, Error, Invalid, Request, Status, Wait};
use dwc3_model::{Fault, HostResult, ModelConfig};
use hw::{DmaBuffer, Segment, time::us};
use probe::audit;
use usb::wire::ch9::{SetupPacket, Speed};

fn configured(latency: Duration) -> (World, G, Function) {
    let cfg = ModelConfig {
        cmd_latency: latency,
        ..ModelConfig::default()
    };
    let c = config_for(&cfg);
    configured_with(cfg, &c, Speed::High)
}

fn end_count(w: &World, number: u8) -> usize {
    w.sim.with_device(|m, _| {
        m.commands
            .iter()
            .filter(|&&(ep, cmd, _)| ep == number && cmd == DEPCMD_ENDTRANSFER)
            .count()
    })
}

fn clean(w: &World) {
    w.sim
        .with_device(|m, _| assert!(m.violations().is_empty(), "{:?}", m.violations()));
    let t = w.sim.records();
    assert_eq!(audit::fences(&t, DWC3).count(), 0);
    assert_eq!(audit::sync(&t, DWC3).count(), 0);
}

fn drop_wait(f: impl Future) {
    assert!(
        pin!(f)
            .as_mut()
            .poll(&mut Context::from_waker(Waker::noop()))
            .is_pending()
    );
}

fn preempt(w: &mut World, g: &mut G, f: &mut Function, status: bool) {
    let setup = if status {
        SetupPacket::new(0x40, 0x43, 0, 0, 0)
    } else {
        SetupPacket::new(0x40, 0x42, 0, 0, 7)
    };
    w.sim.with_device(|m, _| {
        m.inject(Fault::SetupPending);
        m.control(setup, &[3; 7]);
        m.control(SetupPacket::get_device_status(), &[]);
    });
    for _ in 0..6 {
        w.sim.tick();
        for h in events(&w.sim, g, &mut w.ev) {
            f.route(&w.sim, g, h);
        }
        if g.ep0_phase()
            == if status {
                Ep0Phase::Status
            } else {
                Ep0Phase::Data
            }
        {
            return;
        }
    }
    panic!("control stage not armed");
}

fn pending(w: &World, g: &mut G, ep: &mut Ep, cookie: u32) {
    let n = ep.number();
    let before = end_count(w, n);
    assert_eq!(
        w.sim.run(g.disable(&w.sim, ep, &mut |_| panic!())),
        Err(Invalid::Ep0Phase.into())
    );
    assert!(ep.is_enabled());
    w.sim.run(g.dequeue(&w.sim, ep, cookie)).unwrap();
    assert!(ep.end_pending());
    assert_eq!(end_count(w, n), before);
    assert_ne!(g.delayed_stops() & (1 << n), 0);
    assert_eq!(
        w.sim.run(g.flush(&w.sim, ep, &mut |_| panic!())),
        Err(Invalid::CommandBusy(n).into())
    );
    assert!(w.sim.with_device(|m, _| m.started(n)));
}

#[test]
fn setup_preempts_data_and_status_before_two_transfers_end() {
    for status in [false, true] {
        let (mut w, mut g, mut f) = configured(Duration::ZERO);
        f.receive(&w.sim, &mut g, 512, 20);
        f.transmit(&w.sim, &mut g, &[4; 200], 21, false);
        let old = f.ep0_done.len();
        preempt(&mut w, &mut g, &mut f, status);
        pending(&w, &mut g, f.out.as_mut().unwrap(), 20);
        pending(&w, &mut g, f.inp.as_mut().unwrap(), 21);
        assert_eq!(f.done, []);
        assert_eq!(g.delayed_stops(), 0b1100);
        assert_eq!(
            w.sim
                .run(g.disconnect(&w.sim, &mut w.ev, &mut |_| panic!())),
            Err(Invalid::TransferInFlight.into())
        );
        let replies = settle(&mut w, &mut g, &mut f);
        assert_eq!(replies.len(), 2);
        assert_eq!(replies[0], HostResult::Control(None));
        assert!(matches!(&replies[1],HostResult::Control(Some(v)) if v.len()==2));
        if !status {
            assert_eq!(f.ep0_done[old].status, Status::ConnReset);
        }
        assert_eq!(g.ep0_phase(), Ep0Phase::Setup);
        assert_eq!(g.delayed_stops(), 0);
        assert_eq!(f.done.len(), 2);
        for i in 0..2 {
            assert_eq!(end_count(&w, i + 2), 1);
            let completion = &f.done[usize::from(i)];
            assert_eq!(
                (completion.cookie, completion.status),
                (u32::from(i) + 20, Status::ConnReset)
            );
        }
        f.receive(&w.sim, &mut g, 512, 22);
        w.sim.with_device(|m, _| m.bulk_out(2, &[3; 9], false));
        settle(&mut w, &mut g, &mut f);
        assert_eq!(f.done[2].actual, 9);
        clean(&w);
    }
}

#[test]
fn flush_collects_an_unpolled_start_before_releasing_the_ring() {
    let (mut w, mut g, mut f) = configured(us(5));
    f.receive(&w.sim, &mut g, 512, 1);
    w.sim
        .run(g.dequeue(&w.sim, f.out.as_mut().unwrap(), 1))
        .unwrap();
    settle(&mut w, &mut g, &mut f);
    f.receive(&w.sim, &mut g, 512, 2);
    let ep = f.out.as_mut().unwrap();
    assert!(!ep.is_started());
    let mut done = Vec::new();
    w.sim
        .run(g.flush(&w.sim, ep, &mut |c| done.push(c)))
        .unwrap();
    assert_eq!(end_count(&w, 2), 2);
    assert_eq!((done[0].cookie, done[0].status), (2, Status::Shutdown));
    assert!(!w.sim.with_device(|m, _| m.started(2)));
    assert_eq!(g.phy_guard().depth(), 0);
    clean(&w);
}

#[test]
fn cancelled_interrupting_end_is_collected_without_a_second_command() {
    for dispatch in [true, false] {
        let (mut w, mut g, mut f) = configured(us(10));
        f.receive(&w.sim, &mut g, 512, 5);
        let ep = f.out.as_mut().unwrap();
        drop_wait(g.dequeue(&w.sim, ep, 5));
        assert_eq!(g.delayed_stops(), 4);
        assert_eq!(g.phy_guard().depth(), 1);
        if !dispatch {
            w.sim.run(g.resume_stops(&w.sim)).unwrap();
        }
        for h in events(&w.sim, &mut g, &mut w.ev) {
            assert!(matches!(h, Handled::Endpoint(_)));
            f.route(&w.sim, &mut g, h);
        }
        assert_eq!(g.delayed_stops(), 0);
        assert_eq!(g.phy_guard().depth(), 0);
        assert_eq!(end_count(&w, 2), 1);
        assert_eq!((f.done[0].cookie, f.done[0].status), (5, Status::ConnReset));
        clean(&w);
    }
}

#[test]
fn interrupted_silent_end_preserves_the_lease_through_the_settle_delay() {
    for latency in [us(6), Duration::ZERO] {
        let (w, mut g, mut f) = configured(latency);
        f.receive(&w.sim, &mut g, 512, 6);
        let ep = f.out.as_mut().unwrap();
        drop_wait(g.flush(&w.sim, ep, &mut |_| panic!()));
        assert_eq!(ep.in_flight(), 1);
        assert_eq!(g.kick(&w.sim, ep), Err(Invalid::CommandBusy(2).into()));
        let s = Segment::new(f.out_buf.bus_addr(), 32);
        assert_eq!(
            ep.queue(&w.sim, &Request::new(&[s], 7)),
            Err(Invalid::CommandBusy(2).into())
        );
        w.sim.advance(us(9));
        let before = w.sim.now();
        let mut done = Vec::new();
        w.sim
            .run(g.disable(&w.sim, ep, &mut |c| done.push(c)))
            .unwrap();
        assert_eq!(end_count(&w, 2), 1);
        assert!(w.sim.now() >= before + common::fast().end_transfer_settle);
        assert_eq!((done[0].cookie, done[0].status), (6, Status::Shutdown));
        assert_eq!(ep.in_flight(), 0);
        assert_eq!(g.phy_guard().depth(), 0);
        clean(&w);
    }
}

#[test]
fn rejected_end_can_retry_while_keeping_payload_owned() {
    for interrupt in [true, false] {
        let (mut w, mut g, mut f) = configured(Duration::ZERO);
        f.receive(&w.sim, &mut g, 512, 23);
        w.sim
            .with_device(|m, _| m.inject(Fault::CommandStatus(2, 1)));
        let ep = f.out.as_mut().unwrap();
        let result = if interrupt {
            w.sim.run(g.dequeue(&w.sim, ep, 23))
        } else {
            w.sim.run(g.flush(&w.sim, ep, &mut |_| panic!()))
        };
        assert_eq!(
            result,
            Err(Error::Device(dwc3::Fault::Command {
                ep: 2,
                status: CmdStatus::NoResource
            }))
        );
        assert_eq!(ep.in_flight(), 1);
        assert!(w.sim.with_device(|m, _| m.started(2)));
        assert_eq!(f.done, []);
        if interrupt {
            w.sim.run(g.resume_stops(&w.sim)).unwrap();
            settle(&mut w, &mut g, &mut f);
            assert_eq!(f.done[0].status, Status::ConnReset);
        } else {
            w.sim
                .run(g.flush(&w.sim, ep, &mut |c| f.done.push(c)))
                .unwrap();
            assert_eq!(f.done[0].status, Status::Shutdown);
        }
        assert_eq!(end_count(&w, 2), 2);
        assert_eq!(f.done[0].cookie, 23);
        clean(&w);
    }
}

#[test]
fn timeout_holds_dma_and_repolls_the_existing_end() {
    let (w, mut g, mut f) = configured(Duration::ZERO);
    f.receive(&w.sim, &mut g, 512, 10);
    w.sim.with_device(|m, _| m.inject(Fault::StuckCommand(2)));
    let ep = f.out.as_mut().unwrap();
    for _ in 0..2 {
        let result = w.sim.run(g.flush(&w.sim, ep, &mut |_| panic!()));
        assert!(matches!(
            result,
            Err(Error::Timeout {
                waiting_for: Wait::EpCommand(2),
                ..
            })
        ));
        assert_eq!(ep.in_flight(), 1);
        assert!(w.sim.with_device(|m, _| m.started(2)));
        assert_eq!(g.phy_guard().depth(), 1);
    }
    assert_eq!(end_count(&w, 2), 1);
}
#[test]
fn unpolled_enable_priming_transfer_is_quiesced_by_disable() {
    let (w, mut g, _) = configured(us(10));
    let desc = usb::wire::ch9::EndpointDescriptor::bulk(Speed::High, 2).unwrap();
    let mut ep = Ep::new(w.sim.alloc(4096, 64), desc, 1).unwrap();
    assert_eq!(w.sim.run_within(us(25), g.enable(&w.sim, &mut ep)), None);
    assert!(w.sim.with_device(|m, _| m.started(4)));
    assert_eq!(g.phy_guard().depth(), 1);
    w.sim
        .run(g.disable(&w.sim, &mut ep, &mut |_| panic!()))
        .unwrap();
    assert_eq!(g.phy_guard().depth(), 0);
    assert!(!w.sim.with_device(|m, _| m.started(4)));
    assert_eq!(end_count(&w, 4), 1);
    clean(&w);
}

#[test]
fn offload_start_and_stop_keep_the_external_ring_pinned_across_dropped_polls() {
    for finish in [false, true] {
        let (w, mut g, _) = configured(us(10));
        let s = &w.sim;
        let cfg = dwc3::Offload {
            number: 4,
            max_packet: 512,
            max_burst: 1,
            interrupt: 0,
            streams: false,
        };
        s.run(g.enable_offload(s, cfg)).unwrap();
        let dma = s.alloc(4096, 64);
        let trb = dma.bus_addr().0;
        drop_wait(g.start_offload(s, 4, trb, true));
        assert!(s.with_device(|m, _| m.started(4)));
        assert_eq!(
            s.run(g.start_offload(s, 4, trb, true)),
            Err(Invalid::TransferInFlight.into())
        );
        if finish {
            let started = s.run(g.finish_offload_start(s, 4)).unwrap();
            assert_ne!(started.resource, 0);
            g.update_offload(s, 4).unwrap();
            drop_wait(g.disable_offload(s, 4));
            assert_eq!(g.update_offload(s, 4), Err(Invalid::CommandBusy(4).into()));
        }
        s.run(g.disable_offload(s, 4)).unwrap();
        assert!(!s.with_device(|m, _| m.started(4)));
        assert_eq!(g.phy_guard().depth(), 0);
        assert_eq!(end_count(&w, 4), 1);
        clean(&w);
    }
}

#[test]
fn cancelled_run_stop_does_not_claim_early_halt_or_lose_resume_intent() {
    use dwc3::GadgetState;
    let (mut w, mut g, mut f) = configured(Duration::ZERO);
    let s = &w.sim;
    f.unconfigure(s, &mut g);
    drop_wait(g.suspend(s, &mut w.ev, &mut |_| {}));
    assert_eq!(g.phy_guard().depth(), 1);
    assert_eq!(
        s.run(g.connect(s, &mut w.ev)),
        Err(Invalid::WrongRole.into())
    );
    s.run(g.suspend(s, &mut w.ev, &mut |_| {})).unwrap();
    assert_eq!(g.state(), GadgetState::Quiesced);
    assert_eq!(g.phy_guard().depth(), 0);
    assert!(!s.with_device(|m, _| m.is_running()));
    assert_eq!(s.run_within(us(100), g.resume(s, &mut w.ev)), None);
    assert_eq!(g.phy_guard().depth(), 1);
    s.run(g.resume(s, &mut w.ev)).unwrap();
    assert_eq!(g.state(), GadgetState::Connected);
    assert_eq!(g.phy_guard().depth(), 0);
    assert!(s.with_device(|m, _| m.is_running()));
    clean(&w);
}
