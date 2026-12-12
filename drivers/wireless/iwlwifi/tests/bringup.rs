//! Bring-up against the model: ownership, power-up, the context-info
//! self-load of each generation, the alive notification, stop and a
//! software reset (stop + start again).

mod common;

use common::*;
use iwlwifi::ctrl::State;
use iwlwifi::regs::{
    CSR_AUTO_FUNC_BOOT_ENA, CSR_CTXT_INFO_ADDR, CSR_CTXT_INFO_BA, CSR_HW_IF_CONFIG_REG,
    CSR_IML_SIZE_ADDR, HBUS_TARG_PRPH_WDAT, RFH_Q0_FRBDCB_WIDX_TRG,
};
use iwlwifi::{Error, Family, Fault, UcodeType, Unsupported};
use iwlwifi_model::{FwState, ModelConfig};
use sim::trace;

fn boots(m: ModelConfig) -> World {
    let mut w = world(m);
    let a = w.bring_up();
    assert!(a.is_ok(), "alive status {:#x}", a.status);
    assert_eq!(w.ctrl.state(), State::Running);
    w.sim.with_device(|d, _| {
        assert_eq!(d.fw_state(), FwState::Running);
        assert_eq!(d.stats().boots, 1);
        assert_eq!(d.stats().boot_error, None);
    });
    w
}

#[test]
fn ax210_self_loads_to_alive() {
    let w = boots(ModelConfig::ax210());
    let d = w.ctrl.detected();
    let alive = d.alive.expect("alive kept");
    assert!(alive.lmac2.is_some(), "version 8 layout");
    assert_eq!(d.error_tables.lmac[0], Some(0x0080_0000));
    // FW_ADDR_CACHE_CONTROL bits masked off.
    assert_eq!(d.error_tables.umac, Some(0x0080_4000));
    assert!(d.reset_handshake);
    let t = w.sim.trace();
    // Context info v2, IML size, then the self-load enable bit.
    let ctxt =
        trace::find_write(&t, CSR_CTXT_INFO_ADDR.offset, |_| true).expect("context info address");
    let iml = trace::find_write(&t, CSR_IML_SIZE_ADDR.offset, |v| v == 1500).expect("IML size");
    assert!(ctxt < iml);
    let boot_ena = trace::find_write(&t, CSR_HW_IF_CONFIG_REG.offset, |v| {
        v & u64::from(CSR_AUTO_FUNC_BOOT_ENA) != 0
    })
    .expect("AUTO_FUNC_BOOT_ENA");
    assert!(iml < boot_ena);
    // RX restocked after ALIVE: 63 RBs posted, write index 56 (multiple of 8).
    assert_eq!(w.ctrl.rx_queue().posted(), u32::from(RBS));
    assert!(trace::find_write(&t, RFH_Q0_FRBDCB_WIDX_TRG.offset, |v| v == 56).is_some());
}

#[test]
fn ax200_boots_with_context_info_v1() {
    let w = boots(ModelConfig::ax200());
    let d = w.ctrl.detected();
    let alive = d.alive.unwrap();
    assert!(alive.lmac2.is_none(), "version 3 layout by size");
    let t = w.sim.trace();
    assert!(trace::find_write(&t, CSR_CTXT_INFO_BA.offset, |_| true).is_some());
    // UREG_CPU_INIT_RUN through the periphery window.
    assert!(trace::find_write(&t, HBUS_TARG_PRPH_WDAT.offset, |v| v == 1).is_some());
}

#[test]
fn bz_boots_with_rom_start() {
    let w = boots(ModelConfig::bz());
    assert_eq!(w.ctrl.info().family, Family::Bz);
    // Bz publishes the RX write index through HBUS_TARG_WRPTR.
    let t = w.sim.trace();
    assert!(trace::find_write(&t, 0x460, |v| v == 0x38 | (0x200 << 16)).is_some());
}

#[test]
fn stop_then_start_again_is_a_software_reset() {
    let mut w = boots(ModelConfig::ax210());
    w.sim.run(w.ctrl.stop_device(&w.sim)).expect("stop");
    assert_eq!(w.ctrl.state(), State::Stopped);
    w.sim.with_device(|d, _| {
        assert_eq!(d.stats().handshakes, 1, "reset handshake on stop");
        assert!(d.stats().resets >= 2);
    });
    let World {
        sim,
        ctrl,
        fw,
        dram,
    } = &mut w;
    let file = parsed(fw);
    let a = sim
        .run(ctrl.start_fw(&*sim, &file, UcodeType::Regular, dram, nothing_else))
        .expect("restart");
    assert!(a.is_ok());
    assert_eq!(ctrl.state(), State::Running);
    sim.with_device(|d, _| assert_eq!(d.stats().boots, 2));
}

#[test]
fn the_9000_family_attaches_but_does_not_self_load() {
    // 9260 (0x2526) is a 9000-family id: multi-queue RX, section-loaded firmware.
    let m = ModelConfig {
        device_id: 0x2526,
        subsystem: 0x0014,
        ..ModelConfig::ax200()
    };
    let mut w = world(m);
    assert_eq!(w.ctrl.info().family, Family::F9000);
    let World {
        sim,
        ctrl,
        fw,
        dram,
    } = &mut w;
    let sim = &*sim;
    sim.run(ctrl.start_hw(sim)).expect("start_hw works on 9000");
    let file = parsed(fw);
    let r = sim.run(ctrl.start_fw(sim, &file, UcodeType::Regular, dram, nothing_else));
    assert_eq!(
        r.unwrap_err(),
        Error::Unsupported(Unsupported::Family(Family::F9000))
    );
}

#[test]
fn rf_kill_refuses_to_start() {
    let mut w = world(ModelConfig {
        rfkill: true,
        ..ModelConfig::ax210()
    });
    let World {
        sim,
        ctrl,
        fw,
        dram,
    } = &mut w;
    let sim = &*sim;
    sim.run(ctrl.start_hw(sim)).expect("start_hw");
    assert!(ctrl.detected().rfkill);
    let file = parsed(fw);
    let r = sim.run(ctrl.start_fw(sim, &file, UcodeType::Regular, dram, nothing_else));
    assert_eq!(r.unwrap_err(), Error::Device(Fault::RfKill));
    assert_eq!(ctrl.state(), State::Failed);
}

#[test]
fn init_pci_reads_aspm_and_ltr() {
    let w = world(ModelConfig::ax210());
    assert_eq!(w.ctrl.detected().pm_support, Some(true));
    assert_eq!(w.ctrl.detected().ltr_enabled, Some(true));
}

#[test]
fn events_name_every_wait_and_transition() {
    let w = boots(ModelConfig::ax210());
    let ev = w.sim.events();
    assert!(ev.iter().any(|e| e.contains("Alive")), "{ev:?}");
    assert!(
        ev.iter()
            .any(|e| e.contains("Booting") && e.contains("Running")),
        "{ev:?}"
    );
}
