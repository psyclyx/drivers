//! Bring-up, disable and global bypass against the model.

mod common;

use common::*;
use hw::Kind;
use hw::Stage;
use hw::{DmaBuffer, Mmio};
use smmu_v3::regs::{
    ARM_SMMU_CMDQ_BASE, ARM_SMMU_CR0, ARM_SMMU_CR1, ARM_SMMU_CR2, ARM_SMMU_GBPA,
    ARM_SMMU_STRTAB_BASE, ARM_SMMU_STRTAB_BASE_CFG, Cr0, Gbpa,
};
use smmu_v3::wire::cmd::{
    CMDQ_OP_CFGI_ALL, CMDQ_OP_CMD_SYNC, CMDQ_OP_TLBI_EL2_ALL, CMDQ_OP_TLBI_NSNH_ALL,
};
use smmu_v3::{Error, Features, State, Wait};
use smmu_v3_model::{Fault, ModelConfig};

#[test]
fn enable_follows_linux_device_reset() {
    let mut w = world(ModelConfig::default());
    assert_eq!(w.ctrl.state(), State::New);
    assert!(w.ctrl.caps().features.contains(Features::TWO_LVL_STRTAB));
    bring_up(&mut w);
    assert_eq!(w.ctrl.state(), State::Enabled);
    let mmio = w.sim.mmio();
    let cr0: Cr0 = mmio.read(ARM_SMMU_CR0);
    assert!(cr0.is_set(Cr0::SMMUEN) && cr0.is_set(Cr0::CMDQEN) && cr0.is_set(Cr0::EVTQEN));
    assert_eq!(
        mmio.read(ARM_SMMU_CR1).raw(),
        0xd75,
        "ISH, WB/WB for tables and queues"
    );
    assert_eq!(mmio.read(ARM_SMMU_CR2).raw(), 0b110, "PTM | RECINVSID");
    assert_eq!(mmio.read(ARM_SMMU_STRTAB_BASE), w.st.base_reg());
    assert_eq!(mmio.read(ARM_SMMU_STRTAB_BASE_CFG), w.st.base_cfg());
    assert_eq!(mmio.read(ARM_SMMU_CMDQ_BASE), w.cmdq.q_base());

    // CFGI_ALL, (no HYP) TLBI_NSNH_ALL, each followed by a CMD_SYNC.
    let ops: Vec<u8> = w
        .sim
        .with_device(|m, _| m.commands.iter().map(|c| c[0] as u8).collect());
    assert_eq!(
        ops,
        [
            CMDQ_OP_CFGI_ALL,
            CMDQ_OP_CMD_SYNC,
            CMDQ_OP_TLBI_NSNH_ALL,
            CMDQ_OP_CMD_SYNC
        ]
    );
    assert!(!ops.contains(&CMDQ_OP_TLBI_EL2_ALL));

    // The lifecycle went through the shared stages.
    let events = w.sim.events();
    assert!(
        events.iter().any(|e| e.contains("New -> Disabled")),
        "{events:?}"
    );
    assert!(
        events.iter().any(|e| e.contains("Disabled -> Enabled")),
        "{events:?}"
    );
    assert_eq!(hw::Staged::stage(&State::Enabled), Stage::Running);
    assert!(
        w.sim
            .logs()
            .iter()
            .any(|(_, l)| l.contains("enabled: 16 StreamID bits (2-level table)"))
    );
}

#[test]
fn hypervisor_capable_smmu_also_invalidates_el2() {
    let mut w = world(ModelConfig {
        idr0: smmu_v3_model::qemu::IDR0 | (1 << 9),
        ..ModelConfig::default()
    });
    bring_up(&mut w);
    let ops: Vec<u8> = w
        .sim
        .with_device(|m, _| m.commands.iter().map(|c| c[0] as u8).collect());
    assert!(ops.contains(&CMDQ_OP_TLBI_EL2_ALL));
}

#[test]
fn linear_table_and_disable() {
    let mut w = world_linear(ModelConfig::default());
    assert!(!w.st.is_two_level());
    assert_eq!(w.st.log2size(), 8);
    bring_up(&mut w);
    // Abort STEs everywhere: a device's DMA goes nowhere, silently.
    assert_eq!(
        dev_write(&w.sim, 3, 0x1000_0000, &[1]),
        Err(smmu_v3_model::Abort::Terminated)
    );
    // A StreamID past the table is C_BAD_STREAMID (recorded: RECINVSID).
    assert_eq!(
        dev_write(&w.sim, 0x100, 0x1000_0000, &[1]),
        Err(smmu_v3_model::Abort::Event(0x02))
    );
    let e = w.evtq.pop(&w.sim).unwrap().expect("event");
    assert_eq!((e.id.name(), e.sid), ("C_BAD_STREAMID", 0x100));

    w.sim.run(w.ctrl.disable(&w.sim)).expect("disable");
    assert_eq!(w.ctrl.state(), State::Disabled);
    assert_eq!(w.sim.mmio().read(ARM_SMMU_CR0).raw(), 0);
    // Disabled with GBPA clear: bypass.
    let buf = w.sim.alloc(8, 8);
    dev_write(&w.sim, 3, buf.bus_addr().0, &[7; 8]).expect("bypass");
    // GBPA abort: traffic stops.
    w.sim.run(w.ctrl.set_gbpa(&w.sim, true)).expect("gbpa");
    let g: Gbpa = w.sim.mmio().read(ARM_SMMU_GBPA);
    assert!(g.is_set(Gbpa::ABORT) && !g.is_set(Gbpa::UPDATE));
    assert_eq!(
        dev_write(&w.sim, 3, buf.bus_addr().0, &[7; 8]),
        Err(smmu_v3_model::Abort::Terminated)
    );
}

#[test]
fn smmu_left_enabled_is_reset_behind_gbpa_abort() {
    let mut w = world(ModelConfig {
        enabled_at_reset: true,
        ..ModelConfig::default()
    });
    assert!(w.ctrl.enabled_at_attach());
    bring_up(&mut w);
    assert!(
        w.sim
            .logs()
            .iter()
            .any(|(_, l)| l.contains("SMMU currently enabled! Resetting..."))
    );
    let g: Gbpa = w.sim.mmio().read(ARM_SMMU_GBPA);
    assert!(g.is_set(Gbpa::ABORT));
}

#[test]
fn stuck_cr0ack_times_out_and_fails() {
    let mut w = world_with(ModelConfig::default(), fast());
    w.sim.with_device(|m, _| m.inject(Fault::StuckAck));
    let World {
        sim,
        ctrl,
        cmdq,
        evtq,
        st,
    } = &mut w;
    let sim = &*sim;
    let e = sim.run(ctrl.enable(sim, cmdq, evtq, st)).unwrap_err();
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: Wait::Cr0Ack { cr0: 0x8 },
            ..
        }
    ));
    assert_eq!(ctrl.state(), State::Failed);
}

#[test]
fn stalled_command_queue_times_out_the_sync() {
    let mut w = world_with(ModelConfig::default(), fast());
    w.sim.with_device(|m, _| m.inject(Fault::StallCmdq));
    let World {
        sim,
        ctrl,
        cmdq,
        evtq,
        st,
    } = &mut w;
    let sim = &*sim;
    let e = sim.run(ctrl.enable(sim, cmdq, evtq, st)).unwrap_err();
    assert!(
        matches!(
            e,
            Error::Timeout {
                waiting_for: Wait::CmdSync,
                ..
            }
        ),
        "{e:?}"
    );
}

#[test]
fn stuck_gbpa_update_times_out() {
    let mut w = world_with(ModelConfig::default(), fast());
    w.sim.with_device(|m, _| m.inject(Fault::StuckGbpa));
    let e = w.sim.run(w.ctrl.set_gbpa(&w.sim, true)).unwrap_err();
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: Wait::Gbpa,
            ..
        }
    ));
}

#[test]
fn a_vanished_smmu_is_gone() {
    let sim = sim::Sim::new(
        smmu_v3_model::SmmuModel::new(ModelConfig::default()),
        sim::DMA_BASE,
    );
    sim.with_device(|m, _| m.vanish());
    let Err(e) = smmu_v3::Controller::new(sim.mmio(), config()) else {
        panic!("attached to a vanished SMMU")
    };
    assert_eq!(e.kind(), Kind::Gone);

    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    w.sim.with_device(|m, _| m.vanish());
    assert_eq!(w.sim.run(w.ctrl.disable(&w.sim)).unwrap_err(), Error::Gone);
    assert_eq!(w.evtq.pop(&w.sim).unwrap_err(), Error::Gone);
    let irq = w.ctrl.irq_handle().take_irq();
    assert!(irq.gone);
}
