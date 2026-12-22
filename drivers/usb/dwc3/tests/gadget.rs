//! Device role against the model's host: bring-up, enumeration through
//! the ep0 machine (driver-answered and delegated requests, IN and OUT data
//! stages, stalls), bulk transfers on TRB rings, halts, bus reset,
//! disconnect, and the soft disconnect.

#![allow(
    clippy::std_instead_of_core,
    clippy::missing_panics_doc,
    clippy::many_single_char_names
)]

mod common;

use common::*;
use dwc3::gadget::{Ep0Phase, GadgetState, Handled, UsbState};
use dwc3::regs::{DCTL, DEVTEN, Dctl, GCTL, GUID, Gctl};
use dwc3::{CmdStatus, Status};
use dwc3_model::{HostResult, ModelConfig};
use hw::Mmio;
use usb::wire::ch9::{SetupPacket, Speed, feature};

fn configured(speed: Speed) -> (World, G, Function) {
    let mut w = world(ModelConfig::default());
    let mut g = bring_up(&mut w);
    let seen = plug(&mut w, &mut g, speed);
    assert!(seen.contains(&Handled::Reset), "{seen:?}");
    let mut f = Function::new(&w.sim);
    for h in seen {
        f.route(&w.sim, &mut g, h);
    }
    enumerate(&mut w, &mut g, &mut f);
    assert_eq!(g.usb_state(), UsbState::Configured);
    (w, g, f)
}

#[test]
fn bring_up_programs_the_core() {
    let mut w = world(ModelConfig::default());
    let g = bring_up(&mut w);
    let r = w.sim.mmio();
    assert_eq!(r.read(GUID), dwc3::ctrl::GUID_VALUE);
    assert_eq!(
        r.read(GCTL).get(Gctl::PRTCAPDIR),
        dwc3::regs::GCTL_PRTCAP_DEVICE
    );
    assert!(r.read(DCTL).is_set(Dctl::RUN_STOP));
    assert!(r.read(DEVTEN).is_set(dwc3::regs::Devten::USBRSTEN));
    assert_eq!(g.state(), GadgetState::Connected);
    assert_eq!(g.ep0_phase(), Ep0Phase::Setup);
    // ep0 OUT has a SETUP TRB started; ep0/ep1 enabled.
    assert!(w.sim.with_device(|m, _| m.started(0)));
    assert_eq!(r.read(dwc3::regs::DALEPENA) & 3, 3);
    let ev = w.sim.events();
    assert!(
        ev.iter()
            .any(|e| e.contains("Configured") || e.contains("Running")),
        "{ev:?}"
    );
}

/// A 3.30a in a Snapdragon 480 has no Command Complete or Event Buffer
/// Overflow enable. Nothing depends on them.
#[test]
fn error_reports_are_optional_and_state_events_are_not() {
    use dwc3::regs::Devten;
    let without = |field: hw::Field<u32>| 0x1fff & !Devten(0).with(field, 1).0;
    let mut w = world(ModelConfig {
        devten: without(Devten::CMDCMPLTEN) & without(Devten::EVNTOVERFLOWEN),
        ..ModelConfig::default()
    });
    let mut g = bring_up(&mut w);
    assert_eq!(w.sim.mmio().read(DEVTEN).0 & 0xc00, 0);
    let seen = plug(&mut w, &mut g, Speed::High);
    assert!(seen.contains(&Handled::Reset), "{seen:?}");
    let mut f = Function::new(&w.sim);
    enumerate(&mut w, &mut g, &mut f);
    assert_eq!(g.usb_state(), UsbState::Configured);

    for needed in [
        Devten::DISCONNEVTEN,
        Devten::USBRSTEN,
        Devten::CONNECTDONEEN,
        Devten::WKUPEVTEN,
    ] {
        let mut w = world(ModelConfig {
            devten: without(needed),
            ..ModelConfig::default()
        });
        let World { sim, ctrl, ev } = &mut w;
        sim.run(ctrl.init(&*sim, ev)).unwrap();
        sim.run(ctrl.start(&*sim, ev)).unwrap();
        let mem = sim.alloc(dwc3::gadget::EP0_MEM_BYTES, 64);
        let mut g = ctrl.gadget(sim.mmio(), mem).unwrap();
        assert_eq!(
            sim.run(g.connect(&*sim, ev)),
            Err(dwc3::Fault::Protocol.into())
        );
    }
}

#[test]
fn high_speed_enumeration() {
    let mut w = world(ModelConfig::default());
    let mut g = bring_up(&mut w);
    let seen = plug(&mut w, &mut g, Speed::High);
    assert_eq!(
        seen,
        [
            Handled::Reset,
            Handled::Connected {
                speed: Speed::High,
                ep0_max_packet: 64
            }
        ]
    );
    let mut f = Function::new(&w.sim);
    enumerate(&mut w, &mut g, &mut f);
    assert_eq!(w.sim.with_device(|m, _| m.address()), 7);
    assert_eq!(g.usb_state(), UsbState::Configured);
    assert!(f.out.as_ref().unwrap().is_started());
    // GET_STATUS(device) is answered by the driver: bus powered, no wakeup.
    let st = control(
        &mut w,
        &mut g,
        &mut f,
        SetupPacket::get_device_status(),
        &[],
    );
    assert_eq!(st, Some(vec![0, 0]));
    // GET_CONFIGURATION is delegated.
    let c = control(
        &mut w,
        &mut g,
        &mut f,
        SetupPacket::get_configuration(),
        &[],
    );
    assert_eq!(c, Some(vec![1]));
}

#[test]
fn superspeed_connect_uses_512_byte_ep0() {
    let mut w = world(ModelConfig::default());
    let mut g = bring_up(&mut w);
    let seen = plug(&mut w, &mut g, Speed::Super);
    assert!(seen.contains(&Handled::Connected {
        speed: Speed::Super,
        ep0_max_packet: 512
    }));
    let mut f = Function::new(&w.sim);
    f.mps = 1024;
    enumerate(&mut w, &mut g, &mut f);
    // SuperSpeed GET_STATUS(device) reports U1/U2 from DCTL.
    let st = control(
        &mut w,
        &mut g,
        &mut f,
        SetupPacket::get_device_status(),
        &[],
    );
    assert_eq!(st, Some(vec![0, 0]));
    assert!(
        control(
            &mut w,
            &mut g,
            &mut f,
            SetupPacket::set_device_feature(feature::U1_ENABLE),
            &[]
        )
        .is_some()
    );
    assert!(w.sim.mmio().read(DCTL).is_set(Dctl::INITU1ENA));
    let st = control(
        &mut w,
        &mut g,
        &mut f,
        SetupPacket::get_device_status(),
        &[],
    );
    assert_eq!(st, Some(vec![1 << 2, 0]));
    // SET_SEL: a six-byte OUT data stage the driver receives itself.
    let sel = [10, 20, 0x30, 0, 0x40, 0];
    assert!(control(&mut w, &mut g, &mut f, SetupPacket::set_sel(), &sel).is_some());
    let t = g.sel().expect("SEL");
    assert_eq!((t.u1sel, t.u1pel, t.u2sel, t.u2pel), (10, 20, 0x30, 0x40));
    assert_eq!(
        w.sim.with_device(|m, _| m.generic.last().copied()),
        Some((dwc3::wire::cmd::dgcmd::SET_PERIODIC_PAR, 20))
    );
}

#[test]
fn unsupported_request_stalls_and_ep0_recovers() {
    let (mut w, mut g, mut f) = configured(Speed::High);
    let bogus = SetupPacket::new(0xc0, 0x99, 0, 0, 4);
    assert_eq!(control(&mut w, &mut g, &mut f, bogus, &[]), None);
    assert_eq!(g.ep0_phase(), Ep0Phase::Setup);
    // A bad SET_ADDRESS is refused by the driver itself.
    assert_eq!(
        control(&mut w, &mut g, &mut f, SetupPacket::set_address(7), &[]),
        None
    );
    let c = control(
        &mut w,
        &mut g,
        &mut f,
        SetupPacket::get_configuration(),
        &[],
    );
    assert_eq!(c, Some(vec![1]));
}

#[test]
fn vendor_out_data_stage_unaligned_uses_the_bounce_buffer() {
    let (mut w, mut g, mut f) = configured(Speed::High);
    let data = pattern(10, 3);
    let s = SetupPacket::new(0x40, 0x42, 0, 0, 10);
    assert!(control(&mut w, &mut g, &mut f, s, &data).is_some());
    assert_eq!(
        f.ep0_done.last().map(|d| (d.actual, d.status)),
        Some((10, Status::Ok))
    );
    let mut got = [0u8; 10];
    hw::DmaBuffer::sync_for_cpu(&f.reply, 0, 10);
    hw::DmaBuffer::read_bytes(&f.reply, 0, &mut got);
    assert_eq!(got.as_slice(), data.as_slice());
    // A two-stage vendor request acknowledged by the function.
    assert!(
        control(
            &mut w,
            &mut g,
            &mut f,
            SetupPacket::new(0x40, 0x43, 0, 0, 0),
            &[]
        )
        .is_some()
    );
}

#[test]
fn bulk_out_and_in() {
    let (mut w, mut g, mut f) = configured(Speed::High);
    // OUT: a 512-byte receive, the host sends a short 100-byte transfer.
    f.receive(&w.sim, &mut g, 512, 1);
    let data = pattern(100, 9);
    w.sim.with_device(|m, _| m.bulk_out(2, &data, false));
    let r = settle(&mut w, &mut g, &mut f);
    assert_eq!(r, [HostResult::BulkOut { ep: 2, sent: 100 }]);
    assert_eq!(f.done.len(), 1);
    assert_eq!(
        (f.done[0].cookie, f.done[0].actual, f.done[0].status),
        (1, 100, Status::Ok)
    );
    let mut got = vec![0u8; 100];
    hw::DmaBuffer::sync_for_cpu(&f.out_buf, 0, 100);
    hw::DmaBuffer::read_bytes(&f.out_buf, 0, &mut got);
    assert_eq!(got, data);
    // OUT, unaligned request (300 bytes: an extra TRB into the bounce
    // buffer), the host sends exactly 300.
    f.receive(&w.sim, &mut g, 300, 2);
    w.sim
        .with_device(|m, _| m.bulk_out(2, &pattern(300, 1), false));
    settle(&mut w, &mut g, &mut f);
    assert_eq!(f.done.last().map(|c| (c.cookie, c.actual)), Some((2, 300)));
    // IN: 1000 bytes, a whole number of packets plus a short one.
    let tx = pattern(1000, 5);
    f.transmit(&w.sim, &mut g, &tx, 3, false);
    w.sim.with_device(|m, _| m.bulk_in(3));
    let r = settle(&mut w, &mut g, &mut f);
    assert_eq!(r, [HostResult::BulkIn { ep: 3, data: tx }]);
    assert_eq!(f.done.last().map(|c| (c.cookie, c.actual)), Some((3, 1000)));
    // IN with ZLP: 1024 bytes and `zero` adds a zero-length TRB.
    f.transmit(&w.sim, &mut g, &pattern(1024, 2), 4, true);
    w.sim.with_device(|m, _| m.bulk_in(3));
    let r = settle(&mut w, &mut g, &mut f);
    assert!(matches!(&r[..], [HostResult::BulkIn { data, .. }] if data.len() == 1024));
    assert_eq!(f.done.last().map(|c| (c.cookie, c.actual)), Some((4, 1024)));
}

#[test]
fn many_transfers_wrap_the_ring() {
    let (mut w, mut g, mut f) = configured(Speed::High);
    for i in 0..300u32 {
        f.receive(&w.sim, &mut g, 512, i);
        let d = pattern(64 + (i as usize % 400), i as u8);
        w.sim.with_device(|m, _| m.bulk_out(2, &d, false));
        settle(&mut w, &mut g, &mut f);
        let c = f.done.last().copied().expect("completion");
        assert_eq!((c.cookie, c.actual as usize), (i, d.len()));
    }
    // 300 requests of one TRB each went round the 255-slot ring.
    let (enq, deq) = f.out.as_ref().unwrap().indices();
    assert_eq!(enq, deq);
}

#[test]
fn endpoint_halt_through_ep0() {
    let (mut w, mut g, mut f) = configured(Speed::High);
    let halt = SetupPacket::new(0x02, 0x03, feature::ENDPOINT_HALT, 0x81, 0);
    assert!(control(&mut w, &mut g, &mut f, halt, &[]).is_some());
    assert!(w.sim.with_device(|m, _| m.stalled(3)));
    assert!(g.is_halted(3));
    let st = control(
        &mut w,
        &mut g,
        &mut f,
        SetupPacket::get_endpoint_status(0x81),
        &[],
    );
    assert_eq!(st, Some(vec![1, 0]));
    let clear = SetupPacket::clear_endpoint_halt(0x81);
    assert!(control(&mut w, &mut g, &mut f, clear, &[]).is_some());
    assert!(!w.sim.with_device(|m, _| m.stalled(3)));
    // The endpoint works again: the halt ended its transfer, so the
    // next kick starts one.
    f.transmit(&w.sim, &mut g, &pattern(64, 1), 9, false);
    w.sim.with_device(|m, _| m.bulk_in(3));
    settle(&mut w, &mut g, &mut f);
    assert_eq!(
        f.done.last().map(|c| (c.cookie, c.status)),
        Some((9, Status::Ok))
    );
}

#[test]
fn dequeue_cancels_through_end_transfer() {
    let (mut w, mut g, mut f) = configured(Speed::High);
    f.receive(&w.sim, &mut g, 512, 10);
    f.receive(&w.sim, &mut g, 512, 11);
    let ep = f.out.as_mut().unwrap();
    w.sim.run(g.dequeue(&w.sim, ep, 11)).expect("dequeue");
    assert!(ep.end_pending());
    settle(&mut w, &mut g, &mut f);
    let st: Vec<_> = f.done.iter().map(|c| (c.cookie, c.status)).collect();
    assert_eq!(st, [(10, Status::ConnReset), (11, Status::ConnReset)]);
    // Queue again: Start Transfer at the next TRB.
    f.receive(&w.sim, &mut g, 512, 12);
    w.sim.with_device(|m, _| m.bulk_out(2, &[1, 2, 3], false));
    settle(&mut w, &mut g, &mut f);
    assert_eq!(f.done.last().map(|c| (c.cookie, c.actual)), Some((12, 3)));
}

#[test]
fn bus_reset_and_disconnect() {
    let (mut w, mut g, mut f) = configured(Speed::High);
    f.receive(&w.sim, &mut g, 512, 20);
    w.sim.with_device(dwc3_model::Dwc3Model::bus_reset);
    let hs = events(&w.sim, &mut g, &mut w.ev);
    assert!(hs.contains(&Handled::Reset));
    for h in hs {
        f.route(&w.sim, &mut g, h);
    }
    assert_eq!(
        f.done.last().map(|c| (c.cookie, c.status)),
        Some((20, Status::Shutdown))
    );
    assert_eq!(g.usb_state(), UsbState::Default);
    assert_eq!(w.sim.with_device(|m, _| m.address()), 0);
    w.sim.with_device(dwc3_model::Dwc3Model::detach);
    let hs = events(&w.sim, &mut g, &mut w.ev);
    assert_eq!(hs, [Handled::Disconnected]);
    assert!(!g.is_connected());
}

#[test]
fn soft_disconnect_halts_the_controller() {
    let (mut w, mut g, mut f) = configured(Speed::High);
    for e in [f.inp.as_mut(), f.out.as_mut()].into_iter().flatten() {
        w.sim.run(g.flush(&w.sim, e, &mut |_| {})).unwrap();
    }
    let mut late = Vec::new();
    w.sim
        .run(g.disconnect(&w.sim, &mut w.ev, &mut |h| late.push(h)))
        .expect("disconnect");
    assert_eq!(g.state(), GadgetState::Disconnected);
    assert!(!w.sim.with_device(|m, _| m.is_running()));
    assert_eq!(w.sim.with_device(|m, _| m.event_count()), 0);
    // And back.
    w.sim.run(g.connect(&w.sim, &mut w.ev)).expect("reconnect");
    assert_eq!(g.state(), GadgetState::Connected);
}

#[test]
fn command_failure_is_reported() {
    let (w, mut g, mut f) = configured(Speed::High);
    w.sim
        .with_device(|m, _| m.inject(dwc3_model::Fault::CommandStatus(3, 1)));
    let ep = f.inp.as_mut().unwrap();
    let e = w.sim.run(g.set_halt(&w.sim, ep, false)).unwrap_err();
    assert_eq!(
        e,
        dwc3::Error::Device(dwc3::Fault::Command {
            ep: 3,
            status: CmdStatus::NoResource
        })
    );
}
