//! Firmware and device faults, the control queue primitives, events, the
//! mailbox.

mod common;

use common::*;
use hw::error::Kind;
use hw::time::ms;
use ice::cq::ControlQueue;
use ice::ctrl::State;
use ice::regs::MAILBOXQ;
use ice::wire::aq::opc;
use ice::{Error, Fault, Invalid, Unsupported, Wait};
use ice_model::{Fault as MFault, ModelConfig};
use libie::cq::{Data, Geometry};
use libie::{AqRc, Desc};

#[test]
fn a_hung_firmware_times_out_after_the_retry_ladder() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(MFault::AqHang));
    let t0 = sim.now();
    let e = sim.run(ctrl.reset(&sim)).unwrap_err();
    assert!(
        matches!(
            e,
            Error::Timeout {
                waiting_for: Wait::Command {
                    opcode: libie::opc::GET_VER
                },
                ..
            }
        ),
        "{e:?}"
    );
    assert_eq!(ctrl.state(), State::Failed);
    // eleven attempts, ten pauses of 100 ms between them
    assert!(sim.now().since(t0) >= ms(1000));
    let shutdowns = sim
        .events()
        .iter()
        .filter(|e| e.contains("QueueShutdown"))
        .count();
    assert_eq!(shutdowns, 10, "{:?}", sim.events());
}

#[test]
fn a_critical_queue_is_reported_as_such() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(MFault::AqCritical));
    let e = sim.run(ctrl.reset(&sim)).unwrap_err();
    assert_eq!(e, Error::Device(Fault::QueueCritical));
}

#[test]
fn a_firmware_refusal_names_opcode_and_code() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| {
        m.inject(MFault::Command {
            opcode: opc::CLEAR_PF_CFG,
            rc: AqRc::Eio,
        });
    });
    let e = sim.run(ctrl.reset(&sim)).unwrap_err();
    assert_eq!(
        e,
        Error::Device(Fault::Command {
            opcode: opc::CLEAR_PF_CFG,
            rc: AqRc::Eio
        })
    );
    assert_eq!(e.kind(), Kind::Device);
    // a refused Clear PXE Mode is ignored, as Linux does
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| {
        m.inject(MFault::Command {
            opcode: opc::CLEAR_PXE_MODE,
            rc: AqRc::Eperm,
        });
    });
    sim.run(ctrl.reset(&sim)).expect("PXE refusal ignored");
    assert!(
        sim.events().iter().any(|e| e.contains("ignored")),
        "{:?}",
        sim.events()
    );
}

#[test]
fn reset_faults() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(MFault::PfResetStuck));
    let e = sim.run(ctrl.reset(&sim)).unwrap_err();
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: Wait::PfReset,
            ..
        }
    ));
    // a global reset in progress at probe is waited out instead of a PF reset
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(MFault::GlobalResetAtStart(ms(250))));
    sim.run(ctrl.reset(&sim))
        .expect("reset after the global reset");
    assert!(sim.now().since(hw::Instant::ZERO) >= ms(250));
    assert!(sim::trace::find_write(&sim.trace(), ice::regs::PFGEN_CTRL.offset, |_| true).is_none());
}

#[test]
fn a_blank_nvm_is_unsupported() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(MFault::BlankNvm));
    sim.run(ctrl.reset(&sim)).unwrap();
    let e = sim.run(ctrl.discover(&sim)).unwrap_err();
    assert_eq!(e, Error::Unsupported(Unsupported::BlankNvm));
}

#[test]
fn a_stuck_rx_queue_times_out() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| m.inject(MFault::RxQueueStuck));
    let rx = ice::rx::RxQueue::new(
        sim.alloc(64 * 32, 4096),
        ctrl.mmio_handle(),
        0,
        64,
        8160,
        ice::rx::RxOptions::default(),
    )
    .unwrap();
    ctrl.configure_rx_queue(&sim, &rx).unwrap();
    let e = sim.run(ctrl.enable_rx_queue(&sim, 0)).unwrap_err();
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: Wait::RxQueue { queue: 0 },
            ..
        }
    ));
}

#[test]
fn phy_firmware_loading_is_waited_for() {
    let cfg = ModelConfig {
        phy_fw_load: ms(200),
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world(cfg);
    sim.run(ctrl.reset(&sim)).unwrap();
    sim.run(ctrl.discover(&sim))
        .expect("discover after the PHY firmware");
    assert!(sim.now().since(hw::Instant::ZERO) >= ms(200));
    assert!(sim.logs().iter().any(|(_, l)| l.contains("PHY firmware")));
}

#[test]
fn the_sync_primitives_take_one_command_at_a_time() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.run(ctrl.reset(&sim)).unwrap();
    sim.with_device(|m, _| m.inject(MFault::AqHang));
    let t = ctrl
        .submit_command(&sim, Desc::direct(libie::opc::GET_VER), Data::None)
        .unwrap();
    assert_eq!(t.opcode, libie::opc::GET_VER);
    assert_eq!(
        ctrl.submit_command(&sim, Desc::direct(libie::opc::GET_VER), Data::None)
            .unwrap_err(),
        Error::Invalid(Invalid::CommandInFlight)
    );
    assert_eq!(ctrl.poll_command(&sim).unwrap(), None);
    // firmware wakes up and catches up when the tail is written again: a
    // second look after clearing the fault and kicking it
    sim.with_device(|m, _| m.clear_faults());
    sim.with_device(|m, cx| {
        use sim::Device;
        let t = m.reg(ice::regs::PF_FW_ATQT.offset);
        m.mmio_write(
            cx,
            ice::regs::PF_FW_ATQT.offset,
            sim::Width::W32,
            u64::from(t),
        );
    });
    let c = ctrl.poll_command(&sim).unwrap().expect("completed");
    assert_eq!(c.desc.opcode, libie::opc::GET_VER);
    assert_eq!(c.desc.rc(), AqRc::Ok);
}

#[test]
fn event_overflow_is_reported() {
    // the NVM enables the link: no PHY configuration needed to flap it
    let (sim, mut ctrl) = world(ModelConfig {
        link_enabled_at_boot: true,
        ..ModelConfig::default()
    });
    bring_up(&sim, &mut ctrl);
    sim.run(ctrl.enable_link_events(&sim)).unwrap();
    // flap the link without servicing: 15 posted slots, then overflow
    for i in 0..20 {
        sim.with_device(|m, cx| m.set_partner(cx, i % 2 == 1));
    }
    let s = ctrl.service(&sim).unwrap();
    assert!(s.queue_errors.overflow());
    assert_eq!(s.events, 15);
    let s = ctrl.service(&sim).unwrap();
    assert_eq!(s.events, 0);
    assert!(!s.queue_errors.any());
}

#[test]
fn the_mailbox_is_a_second_control_queue() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let geo = Geometry {
        sq_len: 8,
        rq_len: 8,
        sq_buf: 512,
        rq_buf: 512,
        ..ice::cq::ADMIN
    };
    let mut mbx = ControlQueue::new(
        MAILBOXQ,
        sim.alloc(geo.sq_bytes(), 4096),
        sim.alloc(geo.rq_bytes(), 4096),
        geo,
    )
    .unwrap();
    mbx.start(&sim, ctrl.mmio()).unwrap();
    assert!(sim.with_device(|m, cx| m.vf_message(cx, 2, 0x1234, b"hello")));
    let got = mbx
        .receive(&sim, ctrl.mmio(), |ev, msg| {
            let mut b = [0u8; 5];
            hw::ByteSource::read_into(msg, 0, &mut b);
            (ev.desc.opcode, ev.desc.cookie_high, ev.desc.p16(0), b)
        })
        .unwrap();
    assert_eq!(got, Some((opc::MBX_SEND_MSG_TO_PF, 0x1234, 2, *b"hello")));
    let reply = Desc {
        cookie_high: 0x1234,
        ..Desc::direct(opc::MBX_SEND_MSG_TO_VF).with_p16(0, 2)
    };
    mbx.submit(&sim, ctrl.mmio(), reply, Data::Write(b"ok"))
        .unwrap();
    let c = mbx.poll(&sim, ctrl.mmio()).unwrap().expect("consumed");
    assert_eq!(c.desc.opcode, opc::MBX_SEND_MSG_TO_VF);
    assert_eq!(sim.with_device(|m, _| m.mailbox_sent().len()), 1);
    mbx.stop(ctrl.mmio());
}

#[test]
fn a_vanished_device_is_gone_everywhere() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| m.vanish());
    assert_eq!(
        sim.run(ctrl.discover(&sim)).unwrap_err().kind(),
        Kind::Invalid
    );
    let e = sim
        .run(ctrl.command(&sim, Desc::direct(libie::opc::GET_VER), Data::None))
        .unwrap_err();
    assert_eq!(e, Error::Gone);
    assert_eq!(ctrl.service(&sim).unwrap_err(), Error::Gone);
    let irq = ctrl.irq_handle(0);
    let ev = ctrl.on_irq(irq.take_irq());
    assert!(ev.gone);
    assert_eq!(ctrl.state(), State::Failed);
}

#[test]
fn a_reset_warning_fails_the_controller() {
    let (sim, mut ctrl, _tx, _rx, _b) = live(ModelConfig::default());
    let irq = ctrl.irq_handle(0);
    irq.rearm();
    // another function triggers a core reset: the OICR warning arrives
    sim.with_device(|m, cx| {
        use sim::Device;
        m.mmio_write(cx, ice::regs::GLGEN_RTRIG.offset, sim::Width::W32, 1);
    });
    assert_eq!(sim.asserted_vectors(), [0]);
    let ev = ctrl.on_irq(irq.take_irq());
    assert_eq!(ev.reset, Some(ice::irq::ResetType::Core));
    assert_eq!(ctrl.state(), State::Failed);
    // recovery: wait for the device, rebuild
    sim.advance(ms(400));
    bring_up(&sim, &mut ctrl);
    assert_eq!(ctrl.state(), State::Ready);
}
