//! CRB bring-up and commands against the model: `crb_map_io`'s layout
//! probe, attach writes nothing, `cmdReady`/`goIdle` around every command,
//! the `wmb()` before `CTRL_START`, locality, random and PCRs, a separate
//! response buffer, the start methods this driver declines.

mod common;

use common::*;
use pure_hw::{Fence, Mmio};
use pure_sim::{Access, Width};
use pure_tpm::crb::{Crb, CrbLayout, CrbRegion, StartMethod};
use pure_tpm::ctrl::{Interface, Kind};
use pure_tpm::regs::crb;
use pure_tpm::wire::cmd::pt;
use pure_tpm::wire::header::cc;
use pure_tpm::{Alg, Digest, Error, Invalid, Unsupported};
use pure_tpm_model::{CrbConfig, ModelConfig};

#[test]
fn layout_probe_matches_crb_map_io() {
    let (sim, ctrl) = world_crb(ModelConfig::crb());
    let layout = *ctrl.interface().layout();
    assert_eq!(layout, CrbLayout::canonical(0xf80));
    assert_eq!(layout.head, Some(0));
    assert_eq!(layout.control, 0x40);
    assert_eq!(layout.cmd, 0x80);
    assert_eq!(layout.rsp, 0x80);
    // The probe requested locality 0, asserted cmdReady, went idle and
    // relinquished: the model is idle and unassigned again.
    assert!(sim.with_device(|m, _| m.crb().is_idle()));
    assert!(!sim.with_device(|m, _| m.crb().locality_assigned()));
    let trace = sim.trace();
    let req = find_write(&trace, 0x08, |v| v == crb::LOC_CTRL_REQUEST_ACCESS as u64).unwrap();
    let ready = find_write(&trace, 0x40, |v| v == crb::CTRL_REQ_CMD_READY as u64).unwrap();
    let idle = find_write(&trace, 0x40, |v| v == crb::CTRL_REQ_GO_IDLE as u64).unwrap();
    let rel = find_write(&trace, 0x08, |v| v == crb::LOC_CTRL_RELINQUISH as u64).unwrap();
    assert!(req < ready && ready < idle && idle < rel, "{trace:?}");
    assert_eq!(ctrl.interface().kind(), Kind::Crb);
    assert_eq!(ctrl.interface().start_method(), StartMethod::CommandBuffer);
    assert_eq!(ctrl.interface().intf_id(), Some(0x0001_6111));
}

#[test]
fn separate_response_buffer_and_bad_layouts() {
    let cfg = ModelConfig {
        crb: CrbConfig {
            separate_rsp: true,
            buffer_size: 0x400,
            ..CrbConfig::default()
        },
        ..ModelConfig::crb()
    };
    let (sim, mut ctrl) = world_crb(cfg);
    let layout = *ctrl.interface().layout();
    assert_eq!(layout.cmd, 0x80);
    assert_eq!(layout.rsp, 0x480);
    assert_eq!(layout.cmd_size, 0x400);
    let mut b = buf();
    bring_up(&sim, &mut ctrl, &mut b);
    let mut out = [0u8; 16];
    assert_eq!(
        sim.run(ctrl.get_random(&sim, &mut b, &mut out)).unwrap(),
        16
    );

    // A control address outside the region is refused before any access.
    let sim2 = pure_sim::Sim::new(
        pure_tpm_model::TpmModel::new(ModelConfig::crb()),
        pure_sim::BusAddr(0x1000_0000),
    );
    let regs = sim2.mmio();
    let r = sim2.run(CrbLayout::probe(
        &sim2,
        &pure_tpm::Timeouts::LINUX,
        &regs,
        CrbRegion {
            pa: 0xFED4_0000,
            len: 0x1000,
            control_pa: 0xFED4_1000,
        },
        StartMethod::CommandBuffer,
    ));
    assert!(matches!(
        r,
        Err(Error::Invalid(Invalid::BufferMisaligned { .. }))
    ));
    // A start method without a head: probe skips the locality registers
    // and warns about the layout.
    let r = sim2.run(CrbLayout::probe(
        &sim2,
        &pure_tpm::Timeouts::LINUX,
        &regs,
        CrbRegion::canonical(0xFED4_0000, 0x1000),
        StartMethod::CommandBufferWithAcpiStart,
    ));
    let l = r.expect("acpi-start layout");
    assert_eq!(l.head, None);
    assert_eq!(l.cmd, 0x80);
    assert_eq!(count_writes(&sim2.trace(), 0x08), 0, "no locality writes");
}

#[test]
fn attach_reads_only_and_init_declines_memory_mapped() {
    let sim = pure_sim::Sim::new(
        pure_tpm_model::TpmModel::new(ModelConfig::crb()),
        pure_sim::BusAddr(0x1000_0000),
    );
    sim.clear_trace();
    let crb = Crb::new(
        sim.mmio(),
        CrbLayout::canonical(0xf80),
        StartMethod::CommandBuffer,
        false,
    );
    let mut ctrl = CrbCtrl::new(crb, pure_tpm::Config::LINUX).unwrap();
    assert!(sim.trace().iter().all(|a| matches!(a, Access::Read { .. })));
    sim.run(ctrl.init(&sim)).unwrap();
    let crb = Crb::new(
        sim.mmio(),
        CrbLayout::canonical(0xf80),
        StartMethod::MemoryMapped,
        false,
    );
    let mut mm = CrbCtrl::new(crb, pure_tpm::Config::LINUX).unwrap();
    assert!(matches!(
        sim.run(mm.init(&sim)),
        Err(Error::Unsupported(Unsupported::StartMethod(6)))
    ));
    sim.with_device(|m, _| m.vanish());
    let crb = Crb::new(
        sim.mmio(),
        CrbLayout::canonical(0xf80),
        StartMethod::CommandBuffer,
        false,
    );
    assert!(matches!(
        CrbCtrl::new(crb, pure_tpm::Config::LINUX),
        Err(Error::ControllerGone)
    ));
}

#[test]
fn transmit_sequence_is_crb_send_recv() {
    let (sim, mut ctrl) = world_crb(ModelConfig::crb());
    let mut b = buf();
    bring_up(&sim, &mut ctrl, &mut b);
    sim.clear_trace();
    let v = sim
        .run(ctrl.get_tpm_pt(&sim, &mut b, pt::MANUFACTURER))
        .unwrap();
    assert_eq!(v, Some(pure_tpm_model::responder::MANUFACTURER));
    let trace = sim.trace();
    // cmdReady, cancel cleared, the command (22 bytes = 5 dwords + 2 bytes),
    // the fence, start, ..., goIdle.
    let ready = find_write(&trace, 0x40, |v| v == 1).expect("cmdReady");
    let cancel0 = find_write(&trace, 0x48, |v| v == 0).expect("cancel = 0");
    let first_cmd = find_write(&trace, 0x80, |_| true).expect("command dword 0");
    let fence = trace
        .iter()
        .position(|a| matches!(a, Access::Fence(Fence::DmaWrite)))
        .expect("wmb");
    let start = find_write(&trace, 0x4c, |v| v == 1).expect("start");
    let idle = find_write(&trace, 0x40, |v| v == 2).expect("goIdle");
    assert!(
        ready < cancel0
            && cancel0 < first_cmd
            && first_cmd < fence
            && fence < start
            && start < idle,
        "{trace:?}"
    );
    // Dword stores for the aligned part, bytes for the tail.
    let cmd_writes: Vec<(Width, u64)> = (0x80..0x80 + 22).flat_map(|o| writes(&trace, o)).collect();
    assert_eq!(
        cmd_writes.iter().filter(|(w, _)| *w == Width::W32).count(),
        5
    );
    assert_eq!(
        cmd_writes.iter().filter(|(w, _)| *w == Width::W8).count(),
        2
    );
    assert_eq!(sim.with_device(|m, _| m.crb().starts), 5);
    // The response overwrote the command buffer (overlapping buffers).
    assert_eq!(
        sim.mmio().read16(0x80),
        0x0180,
        "TPM2_ST_NO_SESSIONS big-endian"
    );
}

#[test]
fn start_stop_hold_the_locality() {
    let (sim, mut ctrl) = world_crb(ModelConfig::crb());
    sim.run(ctrl.init(&sim)).unwrap();
    sim.run(ctrl.start(&sim)).unwrap();
    assert!(sim.with_device(|m, _| m.crb().locality_assigned()));
    sim.run(ctrl.start(&sim)).unwrap();
    sim.run(ctrl.stop(&sim)).unwrap();
    assert!(sim.with_device(|m, _| m.crb().locality_assigned()));
    sim.run(ctrl.stop(&sim)).unwrap();
    assert!(!sim.with_device(|m, _| m.crb().locality_assigned()));
}

#[test]
fn pcrs_and_random_over_crb() {
    let (sim, mut ctrl) = world_crb(ModelConfig::crb());
    let mut b = buf();
    let st = bring_up(&sim, &mut ctrl, &mut b);
    assert!(!st.started_manually);
    assert_eq!(ctrl.banks().count, 2);
    let d = [0x5au8; 32];
    let digests = [
        Digest::new(Alg::SHA1, &d[..20]),
        Digest::new(Alg::SHA256, &d),
    ];
    sim.run(ctrl.pcr_extend(&sim, &mut b, 0, &digests)).unwrap();
    let mut got = Digest::zero(Alg::SHA256);
    sim.run(ctrl.pcr_read(&sim, &mut b, 0, &mut got)).unwrap();
    assert_eq!(got.as_slice(), &chain256(&[d])[..]);
    let expected = sim.with_device(|m, _| m.responder().peek_random(100));
    let mut out = [0u8; 100];
    assert_eq!(
        sim.run(ctrl.get_random(&sim, &mut b, &mut out)).unwrap(),
        100
    );
    assert_eq!(out.to_vec(), expected);
    // Every command went idle afterwards.
    assert!(sim.with_device(|m, _| m.crb().is_idle()));
    let executed = sim.with_device(|m, _| m.responder().executed.clone());
    assert!(executed.contains(&cc::PCR_EXTEND) && executed.contains(&cc::PCR_READ));
}

#[test]
fn firmware_start_methods_are_the_callers() {
    let sim = pure_sim::Sim::new(
        pure_tpm_model::TpmModel::new(ModelConfig::crb()),
        pure_sim::BusAddr(0x1000_0000),
    );
    for sm in [
        StartMethod::AcpiStart,
        StartMethod::CommandBufferWithAcpiStart,
        StartMethod::ArmSmc,
        StartMethod::ArmFfa,
        StartMethod::Pluton,
    ] {
        let mut layout = CrbLayout::canonical(0xf80);
        if !sm.has_head() {
            layout.head = None;
        }
        let crb = Crb::new(sim.mmio(), layout, sm, false);
        let mut ctrl = CrbCtrl::new(crb, pure_tpm::Config::LINUX).unwrap();
        sim.run(ctrl.init(&sim)).unwrap();
        sim.run(ctrl.start(&sim)).unwrap();
        let mut b = buf();
        let r = sim.run(ctrl.get_tpm_pt(&sim, &mut b, pt::MANUFACTURER));
        assert_eq!(
            r,
            Err(Error::Unsupported(Unsupported::StartMethod(sm.acpi()))),
            "{sm:?}"
        );
        sim.run(ctrl.stop(&sim)).unwrap();
    }
    // The MSFT0101 quirk: an ACPI-start device still gets CTRL_START.
    let crb = Crb::new(
        sim.mmio(),
        CrbLayout::canonical(0xf80),
        StartMethod::CommandBufferWithAcpiStart,
        true,
    );
    let mut ctrl = CrbCtrl::new(crb, pure_tpm::Config::LINUX).unwrap();
    sim.run(ctrl.init(&sim)).unwrap();
    sim.run(ctrl.start(&sim)).unwrap();
    sim.clear_trace();
    let mut b = buf();
    let _ = sim.run(ctrl.get_tpm_pt(&sim, &mut b, pt::MANUFACTURER));
    assert!(find_write(&sim.trace(), 0x4c, |v| v == 1).is_some());
}
