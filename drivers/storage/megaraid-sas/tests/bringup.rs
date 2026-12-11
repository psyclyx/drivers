//! Bring-up against the model: the firmware handoff through every state
//! that needs the host, INIT, the controller info and device list DCMDs,
//! their Linux fallbacks, and what fails how.

mod common;

use core::time::Duration;

use common::*;
use hw::{Kind, PciId, PciKey};
use megaraid_sas::ctrl::{Config, Controller, State};
use megaraid_sas::error::{Error, Fault, Unsupported, Wait};
use megaraid_sas::quirks::{Chip, LSI_LOGIC, id};
use megaraid_sas::regs::{
    FwState, INBOUND_DOORBELL, INBOUND_QUEUE_PORT, MFI_INIT_CLEAR_HANDSHAKE, MFI_INIT_HOTPLUG,
    MFI_RESET_FLAGS, MFI_STOP_ADP, OUTBOUND_INTR_MASK,
};
use megaraid_sas::wire::dcmd::{
    LD_LIST_SIZE, MR_DCMD_CTRL_GET_INFO, MR_DCMD_LD_GET_LIST, MR_DCMD_LD_LIST_QUERY,
    MR_DCMD_PD_LIST_QUERY,
};
use megaraid_sas::wire::frame::cmd;
use megaraid_sas::wire::{MfiStatus, SgeFormat};
use megaraid_sas_model::{BootStep, Inject, ModelConfig};
use sim::trace::find_write;

fn step(state: FwState, ms: u64) -> BootStep {
    BootStep {
        state,
        lasts: Duration::from_millis(ms),
    }
}

#[test]
fn qemu_defaults_bring_up() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let up = bring_up(&sim, &mut ctrl, 32);
    let geo = ctrl.geometry();
    assert_eq!(geo.fw_cmds, 1008);
    assert_eq!(geo.max_sge, 80);
    assert_eq!(geo.sge, SgeFormat::Skinny);
    assert_eq!(ctrl.state(), State::Running);
    assert_eq!(up.info.product(), b"PURE MegaRAID SAS model");
    assert_eq!(up.lds.iter().collect::<Vec<_>>(), [0]);
    assert!(up.pds.is_empty());
    assert!(!ctrl.detected().is_imr);
    // 42 strips of 8 sectors < 1024 < 80 SGEs of 8 sectors.
    assert_eq!(ctrl.detected().max_sectors, 336);
    sim.with_device(|m, _| {
        let (entries, _) = m.reply_queue().unwrap();
        assert_eq!(entries, 1008);
        let ops: Vec<_> = m.executed().iter().map(|e| (e.cmd, e.opcode)).collect();
        assert_eq!(
            ops,
            [
                (cmd::INIT, None),
                (cmd::DCMD, Some(MR_DCMD_CTRL_GET_INFO)),
                (cmd::DCMD, Some(MR_DCMD_PD_LIST_QUERY)),
                (cmd::DCMD, Some(MR_DCMD_LD_LIST_QUERY)),
            ]
        );
        assert!(m.interrupts_enabled());
    });
    // Interrupts masked before INIT is posted (megasas_issue_init_mfi()).
    let t = sim.trace();
    let mask = find_write(&t, OUTBOUND_INTR_MASK.offset, |v| v == 0xffff_ffff).unwrap();
    let post = find_write(&t, INBOUND_QUEUE_PORT.offset, |_| true).unwrap();
    assert!(mask < post);
    let ev = sim.events();
    assert!(ev.iter().any(|e| e.contains("Ready")), "{ev:?}");
}

#[test]
fn handoff_rings_each_doorbell() {
    let m = ModelConfig {
        boot: vec![
            step(FwState::FwInit, 50),
            step(FwState::WaitHandshake, 10),
            step(FwState::BootMessagePending, 10),
            step(FwState::DeviceScan, 30),
            step(FwState::Operational, 10),
        ],
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world(m);
    sim.run(ctrl.make_ready(&sim)).expect("ready");
    let t = sim.trace();
    let db = |want: u32| {
        find_write(&t, INBOUND_DOORBELL.offset, move |v| v == u64::from(want)).expect("doorbell")
    };
    let hs = db(MFI_INIT_CLEAR_HANDSHAKE | MFI_INIT_HOTPLUG);
    let hp = db(MFI_INIT_HOTPLUG);
    let rd = db(MFI_RESET_FLAGS);
    assert!(hs < hp && hp < rd);
    assert_eq!(ctrl.state(), State::Ready);
    assert!(sim.now().since(hw::Instant::ZERO).as_millis() >= 110);
}

#[test]
fn fault_at_handoff_fails_without_reset() {
    // ppc resets through configuration space, which this driver does not do.
    let cfg = Config {
        board: megaraid_sas::Board {
            chip: Chip::Ppc,
            ..config().board
        },
        ..fast()
    };
    let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
    sim.with_device(|m, cx| m.inject(cx, Inject::Fault { code: 0x123 }));
    let e = sim.run(ctrl.make_ready(&sim)).unwrap_err();
    assert_eq!(
        e,
        Error::from(Fault::Firmware {
            code: 0x123,
            subcode: 0
        })
    );
    assert_eq!(ctrl.state(), State::Failed);
}

#[test]
fn fault_at_handoff_is_reset_on_gen2() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast());
    sim.with_device(|m, cx| m.inject(cx, Inject::Fault { code: 0x123 }));
    sim.run(ctrl.make_ready(&sim))
        .expect("ready after the diagnostic reset");
    assert_eq!(ctrl.state(), State::Ready);
}

#[test]
fn stuck_firmware_is_reset_and_retried() {
    // FW_INIT that never ends: the handoff times out, the gen2 diagnostic
    // reset runs, the firmware boots again (reset_boot) and comes READY.
    let m = ModelConfig {
        boot: vec![step(FwState::FwInit, 3_600_000)],
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world_with(m, fast());
    sim.run(ctrl.make_ready(&sim))
        .expect("ready after adapter reset");
    let ev = sim.events();
    assert!(
        ev.iter()
            .any(|e| e.contains("FwState") && e.contains("timed out")),
        "{ev:?}"
    );
    assert!(ev.iter().any(|e| e.contains("DiagReset")), "{ev:?}");
    assert_eq!(sim.with_device(|m, _| m.state()), FwState::Ready);
}

#[test]
fn stuck_firmware_without_reset_times_out() {
    let m = ModelConfig {
        boot: vec![step(FwState::FwInit, 3_600_000)],
        ..ModelConfig::default()
    };
    let cfg = Config {
        board: megaraid_sas::Board {
            chip: Chip::Ppc,
            ..config().board
        },
        ..fast()
    };
    let (sim, mut ctrl) = world_with(m, cfg);
    let e = sim.run(ctrl.make_ready(&sim)).unwrap_err();
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: Wait::FwState {
                state: FwState::FwInit
            },
            ..
        }
    ));
}

#[test]
fn ld_list_query_falls_back_to_get_list() {
    let m = ModelConfig {
        ld_list_query: false,
        lds: 3,
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world(m);
    let up = bring_up(&sim, &mut ctrl, 8);
    assert_eq!(up.lds.iter().collect::<Vec<_>>(), [0, 1, 2]);
    sim.with_device(|m, _| {
        let ops: Vec<_> = m.executed().iter().filter_map(|e| e.opcode).collect();
        assert!(ops.ends_with(&[MR_DCMD_LD_LIST_QUERY, MR_DCMD_LD_GET_LIST]));
    });
}

#[test]
fn pd_list_failure_is_remembered() {
    let m = ModelConfig {
        pd_list_query: false,
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world(m);
    let up = bring_up(&sim, &mut ctrl, 8);
    assert!(up.pds.is_empty());
    assert!(ctrl.detected().pd_list_not_supported);
    let mut buf = sim.alloc(8192, 4096);
    let before = sim.with_device(|m, _| m.executed().len());
    assert!(sim.run(ctrl.pd_list(&sim, &mut buf)).unwrap().is_empty());
    assert_eq!(sim.with_device(|m, _| m.executed().len()), before);
}

#[test]
fn system_pds_are_listed() {
    let m = ModelConfig {
        pds: 2,
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world(m);
    let up = bring_up(&sim, &mut ctrl, 8);
    assert_eq!(up.pds.iter().collect::<Vec<_>>(), [0, 1]);
}

#[test]
fn ctrl_info_failure_kills_the_adapter() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast());
    sim.run(ctrl.make_ready(&sim)).unwrap();
    let mut q = queue(&sim, &ctrl, 4);
    sim.run(ctrl.init_firmware(&sim, q.reset())).unwrap();
    sim.with_device(|m, cx| {
        m.inject(
            cx,
            Inject::DcmdStatus {
                opcode: MR_DCMD_CTRL_GET_INFO,
                status: MfiStatus::INVALID_PARAMETER,
            },
        );
    });
    let mut buf = sim.alloc(4096, 4096);
    let e = sim.run(ctrl.ctrl_info(&sim, &mut buf)).unwrap_err();
    assert_eq!(
        e,
        Error::from(Fault::Dcmd {
            opcode: MR_DCMD_CTRL_GET_INFO,
            status: MfiStatus::INVALID_PARAMETER
        })
    );
    assert_eq!(ctrl.state(), State::Failed);
    assert!(sim.with_device(|m, _| m.killed()));
    assert!(
        find_write(&sim.trace(), INBOUND_DOORBELL.offset, |v| v
            == u64::from(MFI_STOP_ADP))
        .is_some()
    );
}

#[test]
fn polled_command_timeout_kills_the_adapter() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast());
    sim.run(ctrl.make_ready(&sim)).unwrap();
    let mut q = queue(&sim, &ctrl, 4);
    sim.run(ctrl.init_firmware(&sim, q.reset())).unwrap();
    sim.with_device(|m, cx| m.inject(cx, Inject::Hang));
    let mut buf = sim.alloc(LD_LIST_SIZE, 4096);
    let e = sim.run(ctrl.ld_list(&sim, &mut buf)).unwrap_err();
    assert_eq!(e.kind(), Kind::Timeout);
    assert_eq!(ctrl.state(), State::Failed);
    assert!(sim.with_device(|m, _| m.killed()));
}

#[test]
fn firmware_fault_during_a_polled_command() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast());
    sim.run(ctrl.make_ready(&sim)).unwrap();
    let mut q = queue(&sim, &ctrl, 4);
    sim.run(ctrl.init_firmware(&sim, q.reset())).unwrap();
    sim.with_device(|m, cx| {
        m.inject(cx, Inject::Hang);
        m.inject(cx, Inject::Fault { code: 7 });
    });
    let mut buf = sim.alloc(4096, 4096);
    let e = sim.run(ctrl.ctrl_info(&sim, &mut buf)).unwrap_err();
    assert_eq!(
        e,
        Error::from(Fault::Firmware {
            code: 7,
            subcode: 0
        })
    );
    assert!(
        sim.now().since(hw::Instant::ZERO).as_millis() < 100,
        "noticed at the fault check"
    );
}

#[test]
fn qemu_quirks_do_not_break_bring_up() {
    let m = ModelConfig {
        qemu: true,
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world(m);
    let up = bring_up(&sim, &mut ctrl, 16);
    assert_eq!(up.lds.len(), 1);
}

#[test]
fn fusion_and_unknown_ids() {
    let inv = Config::for_pci(PciKey::new(PciId::new(LSI_LOGIC, id::INVADER))).unwrap();
    let sim = sim::Sim::new(
        megaraid_sas_model::MegasasModel::new(ModelConfig::default()),
        sim::DMA_BASE,
    );
    let e = Controller::new(sim.mmio(), sim.alloc(256, 256), inv)
        .err()
        .unwrap();
    assert_eq!(
        e,
        Error::from(Unsupported::Fusion {
            device: id::INVADER
        })
    );
    assert!(Config::for_pci(PciKey::new(PciId::new(0x8086, 0x0079))).is_none());
}

#[test]
fn shutdown_flushes_and_stops() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl, 4);
    sim.run(ctrl.flush_cache(&sim)).unwrap();
    sim.run(ctrl.shutdown(&sim, megaraid_sas::wire::dcmd::MR_DCMD_CTRL_SHUTDOWN))
        .unwrap();
    assert_eq!(ctrl.state(), State::Stopped);
    assert_eq!(sim.with_device(|m, _| m.flushes_and_shutdowns()), (1, 1));
}

#[test]
fn attach_to_a_vanished_device_is_gone() {
    let sim = sim::Sim::new(
        megaraid_sas_model::MegasasModel::new(ModelConfig::default()),
        sim::DMA_BASE,
    );
    sim.with_device(|m, _| m.vanish());
    let e = Controller::new(sim.mmio(), sim.alloc(256, 256), config())
        .err()
        .unwrap();
    assert_eq!(e, Error::Gone);
}
