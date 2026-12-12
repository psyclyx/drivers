//! Bring-up against the model: identification, the PCIe reset, the MHI
//! boot to mission mode, QMI to `FW_READY`, the Copy Engines, HTC and WMI.

#![allow(clippy::many_single_char_names, clippy::large_types_passed_by_value)]

mod common;

use ath11k::Rx;
use ath11k::ctrl::State;
use ath11k::quirks::HwRev;
use ath11k::wire::htc::svc;
use ath11k::wire::wmi;
use common::*;
use hw::Instant;

#[test]
fn qca6390_comes_up() {
    let (sim, mut ctrl) = world(model(HwRev::Qca6390Hw20));
    let mut fw = Fw::load(&sim);
    let (_q, mut link, eid) = bring_up(&sim, &mut ctrl, &mut fw);
    assert_eq!(ctrl.state(), State::Running);
    assert_eq!(ctrl.chip().unwrap().rev, HwRev::Qca6390Hw20);
    let ready = ctrl.detected().ready.unwrap();
    assert_eq!(ready.mac_addr, [0x00, 0x03, 0x7f, 0x11, 0x22, 0x33]);
    // The firmware learnt the CE layout and the shadow registers.
    let (pipes, shadow) = sim.with_device(|d, _| (d.wlfw().pipes, d.wlfw().shadow.len()));
    assert_eq!(pipes, 9);
    assert_eq!(shadow, 30);
    // A WMI command round trip (the model echoes unknown commands).
    let mut buf = vec![0u8; 4096];
    let mut ignore = |_: Rx, _: &[u8]| {};
    let m = ctrl.mmio().clone();
    sim.run(link.wmi_send(
        &sim,
        &m,
        eid,
        0x5001,
        &[(0x100, &[1, 2, 3, 4])],
        fast().wmi_send,
        &mut buf,
        &mut ignore,
    ))
    .unwrap();
    let (a, z) = sim
        .run(link.wmi_event(&sim, &m, 0x5001, fast().wmi_event, &mut buf, &mut ignore))
        .unwrap();
    let t: Vec<_> = wmi::Tlvs::new(&buf[a..z])
        .collect::<Result<_, _>>()
        .unwrap();
    assert_eq!(t[0].value, &[1, 2, 3, 4]);
    let _ = Instant::ZERO;
}

#[test]
fn qcn9074_static_windows_come_up() {
    let (sim, mut ctrl) = world(model(HwRev::Qcn9074Hw10));
    let mut fw = Fw::load(&sim);
    let (_q, mut link, _eid) = bring_up(&sim, &mut ctrl, &mut fw);
    assert_eq!(ctrl.state(), State::Running);
    // Static windows: CE and UMAC pages pinned.
    let w = sim.with_device(|d, _| d.window());
    assert_eq!((w >> 6) & 0x3f, 0x37);
    assert_eq!((w >> 12) & 0x3f, 0x14);
    // HTT echo through CE4 → CE1.
    let m = ctrl.mmio().clone();
    let mut buf = vec![0u8; 4096];
    let eid = sim
        .run(link.connect(&sim, &m, svc::HTT_DATA_MSG, fast().htc_connect, &mut buf))
        .unwrap();
    let mut scratch = vec![0u8; 512];
    link.send(&sim, &m, eid, b"htt round trip", &mut scratch)
        .unwrap();
    sim.tick();
    let mut got = None;
    for _ in 0..4 {
        if let Some(Rx::Data { start, end, .. }) = link.poll(&sim, &m, &mut buf).unwrap() {
            got = Some(buf[start..end].to_vec());
            break;
        }
        sim.tick();
    }
    assert_eq!(got.as_deref(), Some(&b"htt round trip"[..]));
}
