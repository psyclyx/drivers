//! The message channel after boot: IPC3 and IPC4 requests and replies,
//! the sync submit/poll primitives, notifications, D0i3, and crashes with
//! their decode and recovery.

mod common;

use common::*;
use sof::wire::ipc3::{self, CmdHdr, PanicCode};
use sof::wire::ipc4::{self, Header, Notification as N4, Status};
use sof::{Error, Escalation, Fault, Inbound, Notification, Reply, Request, State, Wait};
use sof_model::{DSP_BAR, ModelConfig};

fn msg3(cmd: u32, body: &[u8]) -> Vec<u8> {
    let mut m = CmdHdr::new((8 + body.len()) as u32, cmd)
        .to_bytes()
        .to_vec();
    m.extend_from_slice(body);
    m
}

fn up(cfg: ModelConfig) -> (S, Ctrl) {
    let (sim, mut ctrl, pci) = world(cfg);
    bring_up(&sim, &mut ctrl, &pci);
    (sim, ctrl)
}

#[test]
fn ipc3_requests_and_replies() {
    for cfg in [ModelConfig::tgl(), ModelConfig::apl()] {
        let (sim, mut ctrl) = up(cfg);
        let mut reply = [0u8; 128];
        let flood = msg3(ipc3::glb::TEST_MSG | ipc3::cmd::TEST_IPC_FLOOD, &[]);
        let n = sim
            .run(ctrl.ipc(
                &sim,
                Request::Ipc3(&flood),
                &mut reply,
                &mut sof::ignore_inbound,
            ))
            .unwrap();
        assert_eq!(n, 12);
        assert_eq!(ipc3::Reply::read(&reply[..], 0).hdr.cmd, ipc3::glb::REPLY);
        // A reply with a payload.
        let mem = msg3(ipc3::glb::DEBUG | ipc3::cmd::DEBUG_MEM_USAGE, &[]);
        let n = sim
            .run(ctrl.ipc(
                &sim,
                Request::Ipc3(&mem),
                &mut reply,
                &mut sof::ignore_inbound,
            ))
            .unwrap();
        assert_eq!(n, 12 + 16 + 4 + 40);
        assert_eq!(u32::from_le_bytes(reply[28..32].try_into().unwrap()), 2);
        // An unknown command: the firmware's -EINVAL.
        let bad = msg3(ipc3::glb::TPLG_MSG | ipc3::cmd_type(0x77), &[]);
        let e = sim
            .run(ctrl.ipc(
                &sim,
                Request::Ipc3(&bad),
                &mut reply,
                &mut sof::ignore_inbound,
            ))
            .unwrap_err();
        assert_eq!(e, Error::Device(Fault::Ipc3Reply(-22)));
        assert_eq!(ctrl.escalation(&e), Escalation::None);
        let got = sim.with_device(|m, _| m.received().to_vec());
        assert_eq!(got.len(), 3);
        assert_eq!(got[0].payload, flood);
    }
}

#[test]
fn ipc3_reply_too_large_for_the_buffer() {
    let (sim, mut ctrl) = up(ModelConfig::cnl());
    let mem = msg3(ipc3::glb::DEBUG | ipc3::cmd::DEBUG_MEM_USAGE, &[]);
    let mut small = [0u8; 16];
    let e = sim
        .run(ctrl.ipc(
            &sim,
            Request::Ipc3(&mem),
            &mut small,
            &mut sof::ignore_inbound,
        ))
        .unwrap_err();
    assert_eq!(e, Error::Device(Fault::ReplyTooLarge { size: 72 }));
}

#[test]
fn ipc4_requests_and_replies() {
    let (sim, mut ctrl) = up(ModelConfig::mtl());
    let dx = ipc4::DxState::core(1, true).to_bytes();
    let n = sim
        .run(ctrl.ipc(
            &sim,
            Request::Ipc4 {
                header: Header::set_dx(),
                payload: &dx,
            },
            &mut [],
            &mut sof::ignore_inbound,
        ))
        .unwrap();
    assert_eq!(n, 0);
    let got = sim.with_device(|m, _| m.received().last().cloned().unwrap());
    assert_eq!(got.primary, Header::set_dx().primary);
    assert_eq!(got.payload, dx);
    // A global message the firmware does not know: status 2.
    let e = sim
        .run(ctrl.ipc(
            &sim,
            Request::Ipc4 {
                header: Header::global(ipc4::GlobalType::BootConfig, 0, 0),
                payload: &[],
            },
            &mut [],
            &mut sof::ignore_inbound,
        ))
        .unwrap_err();
    assert_eq!(e, Error::Device(Fault::Ipc4Reply(Status(2))));
    // The wrong IPC flavour is refused before anything is written.
    let e = ctrl.submit(Request::Ipc3(&[0; 12]), 0).unwrap_err();
    assert_eq!(e, sof::Invalid::WrongIpc.into());
}

#[test]
fn submit_and_poll_by_hand() {
    let (sim, mut ctrl) = up(ModelConfig::tgl_ipc4());
    let h = Header::fw_config(64);
    assert!(
        ctrl.submit(
            Request::Ipc4 {
                header: h,
                payload: &[]
            },
            64
        )
        .unwrap()
    );
    // A second message while one is outstanding is refused.
    assert_eq!(
        ctrl.submit(
            Request::Ipc4 {
                header: h,
                payload: &[]
            },
            0
        ),
        Err(sof::Invalid::Pending.into())
    );
    let mut buf = [0u8; 64];
    let mut got = None;
    for _ in 0..1000 {
        sim.advance(core::time::Duration::from_micros(5));
        if let Some(ev) = ctrl.poll(&mut buf).unwrap() {
            got = Some(ev);
            break;
        }
    }
    let Some(Inbound::Reply(r @ Reply::Ipc4 { header, len })) = got else {
        panic!("{got:?}");
    };
    assert!(header.answers(h));
    assert_eq!(r.result(), Ok(len));
    assert!(len > 0);
    assert!(!ctrl.channel().is_pending());
}

#[test]
fn notifications_reach_the_owner() {
    // IPC3: a stream position message while waiting for a reply.
    let (sim, mut ctrl) = up(ModelConfig::tgl());
    let body = [7u8; 24];
    sim.with_device(|m, _| {
        m.notify3(
            ipc3::glb::STREAM_MSG | ipc3::cmd::STREAM_POSITION | 3,
            &body,
        );
    });
    let mut seen = Vec::new();
    let flood = msg3(ipc3::glb::TEST_MSG | ipc3::cmd::TEST_IPC_FLOOD, &[]);
    let mut reply = [0u8; 64];
    sim.run(ctrl.ipc(
        &sim,
        Request::Ipc3(&flood),
        &mut reply,
        &mut |ev, data: &[u8]| {
            seen.push((ev, data.to_vec()));
        },
    ))
    .unwrap();
    assert_eq!(seen.len(), 1);
    let (Inbound::Notification(Notification::Ipc3 { hdr, len }), data) = &seen[0] else {
        panic!("{seen:?}");
    };
    assert_eq!(hdr.id(), 3);
    assert_eq!(*len, 32);
    assert_eq!(&data[8..], &body);

    // IPC4: a resource event read by poll alone.
    let (sim, mut ctrl) = up(ModelConfig::lnl());
    let payload: Vec<u8> = (0..40u8).collect();
    sim.with_device(|m, _| m.notify4(Header::notification(5, 0), &payload));
    let mut buf = [0u8; 64];
    let mut ev = None;
    for _ in 0..100 {
        sim.advance(core::time::Duration::from_micros(5));
        if let Some(e) = ctrl.poll(&mut buf).unwrap() {
            ev = Some(e);
            break;
        }
    }
    let Some(Inbound::Notification(Notification::Ipc4 { kind, len, .. })) = ev else {
        panic!("{ev:?}");
    };
    assert_eq!(kind, N4::ResourceEvent);
    assert_eq!(&buf[..len], &payload[..]);
}

#[test]
fn d0i3_round_trip() {
    // IPC3 on cAVS 1.8+: the compact PM_GATE in the doorbell registers.
    let (sim, mut ctrl) = up(ModelConfig::tgl());
    sim.run(ctrl.set_d0i3(&sim, true)).unwrap();
    assert!(ctrl.detected().d0i3);
    assert!(sim.with_device(|m, _| m.in_d0i3()));
    let got = sim.with_device(|m, _| m.received().last().cloned().unwrap());
    assert_eq!(
        got.primary,
        ipc3::compact::MSG_COMPACT | ipc3::compact::PM_GATE
    );
    assert_eq!(got.extension, ipc3::pm_flags::NO_DMA_TRACE);
    // The next message leaves D0i3 first (PPG), then goes out.
    let flood = msg3(ipc3::glb::TEST_MSG | ipc3::cmd::TEST_IPC_FLOOD, &[]);
    sim.run(ctrl.ipc(
        &sim,
        Request::Ipc3(&flood),
        &mut [0; 16],
        &mut sof::ignore_inbound,
    ))
    .unwrap();
    assert!(!ctrl.detected().d0i3);
    assert!(!sim.with_device(|m, _| m.in_d0i3()));
    let got = sim.with_device(|m, _| m.received().to_vec());
    assert_eq!(got[got.len() - 2].extension, ipc3::pm_flags::PPG);

    // IPC4: MOD_SET_D0IX; on cAVS 1.5 IPC3 the gate goes by mailbox.
    let (sim, mut ctrl) = up(ModelConfig::mtl());
    sim.run(ctrl.set_d0i3(&sim, true)).unwrap();
    let got = sim.with_device(|m, _| m.received().last().cloned().unwrap());
    assert_eq!(got.primary, Header::set_d0ix(0).primary);
    let (sim, mut ctrl) = up(ModelConfig::apl());
    sim.run(ctrl.set_d0i3(&sim, true)).unwrap();
    let got = sim.with_device(|m, _| m.received().last().cloned().unwrap());
    assert_eq!(
        &got.payload[..],
        &ipc3::pm_gate(ipc3::pm_flags::NO_DMA_TRACE)[..]
    );
}

#[test]
fn ipc3_panic_decodes_and_reboots() {
    let cfg = ModelConfig::tgl();
    let (sim, mut ctrl, pci) = world(cfg.clone());
    let mut ld = bring_up(&sim, &mut ctrl, &pci);
    sim.with_device(|m, _| m.panic(PanicCode::Stack));
    let flood = msg3(ipc3::glb::TEST_MSG | ipc3::cmd::TEST_IPC_FLOOD, &[]);
    let e = sim
        .run(ctrl.ipc(
            &sim,
            Request::Ipc3(&flood),
            &mut [0; 16],
            &mut sof::ignore_inbound,
        ))
        .unwrap_err();
    assert_eq!(e, Error::Device(Fault::Panic(PanicCode::Stack)));
    assert_eq!(ctrl.state(), State::Crashed);
    assert_eq!(ctrl.escalation(&e), Escalation::Reboot);
    let crash = ctrl.detected().crash.unwrap();
    assert_eq!(crash.oops_offset, Some(0xc0800));
    let r = ctrl.crash_report();
    let oops = r.oops.expect("an oops");
    assert_eq!(oops.cause().unwrap().0, "LoadStoreAlignmentCause");
    let p = r.panic.expect("panic info");
    assert_eq!((p.file(), p.linenum), ("src/ipc/ipc.c", 412));
    assert_eq!(p.code, PanicCode::Stack.value());
    assert_eq!(r.stack[1], 0xbe0f_f004);
    assert!(format!("{}", r.rom).contains("FW_ENTERED"), "{}", r.rom);
    // Nothing more goes out until a reboot.
    assert!(ctrl.submit(Request::Ipc3(&flood), 0).is_err());
    // The recovery: power down, boot again.
    sim.run(ctrl.power_down(&sim)).unwrap();
    let f = file(&cfg, 0x2000);
    let img = image(&ctrl, &f);
    sim.run(ctrl.boot(&sim, &pci, &mut ld, &img)).unwrap();
    assert_eq!(ctrl.state(), State::Running);
    assert!(ctrl.detected().crash.is_none());
    sim.run(ctrl.ipc(
        &sim,
        Request::Ipc3(&flood),
        &mut [0; 16],
        &mut sof::ignore_inbound,
    ))
    .unwrap();
}

#[test]
fn ipc4_exception_is_a_crash() {
    let (sim, mut ctrl) = up(ModelConfig::ptl());
    sim.with_device(|m, _| m.panic(PanicCode::Exception));
    let e = sim
        .run(ctrl.ipc(
            &sim,
            Request::Ipc4 {
                header: Header::set_dx(),
                payload: &ipc4::DxState::core(0, true).to_bytes(),
            },
            &mut [],
            &mut sof::ignore_inbound,
        ))
        .unwrap_err();
    assert_eq!(e, Error::Device(Fault::Exception));
    assert_eq!(ctrl.state(), State::Crashed);
    let r = ctrl.crash_report();
    assert!(r.oops.is_none());
    assert_eq!(r.rom.error.0, 0xBEEF_0000);
    assert!(format!("{}", r.rom).contains("user exception"));
    assert_eq!(r.ext_rom_status[1], 0xBEEF_0000);
}

#[test]
fn reply_timeouts_and_statuses() {
    use sof_model::Fault as M;
    let (sim, mut ctrl) = up(ModelConfig::tgl_ipc4());
    sim.with_device(|m, _| m.inject(M::NoReply));
    let req = Request::Ipc4 {
        header: Header::set_dx(),
        payload: &ipc4::DxState::core(0, true).to_bytes(),
    };
    let e = sim
        .run(ctrl.ipc(&sim, req, &mut [], &mut sof::ignore_inbound))
        .unwrap_err();
    assert!(
        matches!(
            e,
            Error::Timeout {
                waiting_for: Wait::Reply,
                ..
            }
        ),
        "{e:?}"
    );
    assert_eq!(ctrl.escalation(&e), Escalation::None);
    assert!(!ctrl.channel().is_pending());
    sim.with_device(|m, _| {
        m.clear_faults();
        m.inject(M::ReplyStatus(13));
    });
    let e = sim
        .run(ctrl.ipc(&sim, req, &mut [], &mut sof::ignore_inbound))
        .unwrap_err();
    assert_eq!(e, Error::Device(Fault::Ipc4Reply(Status(13))));
    assert!(e.to_string().contains("power transition"));
    sim.with_device(|m, _| m.clear_faults());
    sim.run(ctrl.ipc(&sim, req, &mut [], &mut sof::ignore_inbound))
        .unwrap();
}

#[test]
fn the_doorbell_is_only_rung_when_free() {
    let (sim, mut ctrl) = up(ModelConfig::mtl());
    // Hold the doorbell busy as if the firmware had not taken a message.
    let req = sof::IpcLayout::Ace.req().offset;
    sim.with_device(|m, cx| {
        use sim::Device;
        m.inject(sof_model::Fault::NoReply);
        m.mmio_write(
            cx,
            DSP_BAR + req,
            sim::Width::W32,
            u64::from(sof::quirks::IPC_BUSY),
        );
        m.clear_faults();
    });
    assert!(ctrl.tx_busy().unwrap());
    let h = Request::Ipc4 {
        header: Header::set_d0ix(0),
        payload: &[],
    };
    assert_eq!(ctrl.submit(h, 0), Ok(false));
}
