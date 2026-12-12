//! Device and firmware failures: asserts decoded from the error tables,
//! forced NMIs, DMA hardware errors, unanswered commands, bad RB ids, bad
//! or missing alive notifications, the ME holding the NIC, RF-kill
//! toggles, a ROM that rejects the image, MSI with the ICT table, and the
//! restart escalation each failure leads to.

mod common;

use common::*;
use hw::Instant;
use hw::time::s;
use iwlwifi::ctrl::{Config, State};
use iwlwifi::irq::{Ict, IntMode};
use iwlwifi::wire::cmd::{CmdId, op};
use iwlwifi::wire::fw_error::AssertKind;
use iwlwifi::{Error, Escalation, Fault, FwError, UcodeType, Wait};
use iwlwifi_model::{Fault as Inject, ModelConfig};

fn up(m: ModelConfig) -> World {
    let mut w = world(m);
    w.bring_up();
    w
}

#[test]
fn firmware_assert_is_decoded_and_escalates() {
    for m in [
        ModelConfig::ax200(),
        ModelConfig::ax210(),
        ModelConfig::bz(),
    ] {
        let mut w = up(m);
        let irq = w.ctrl.irq_handle();
        w.sim.with_device(|d, cx| {
            d.inject(
                cx,
                Inject::Assert {
                    lmac: 0x35,
                    umac: 0x2000_0071,
                },
            );
        });
        assert!(w.sim.irq_asserted());
        let i = irq.take_irq();
        let a = w.ctrl.on_irq(&w.sim, i);
        assert_eq!(a.fw_error, Some(FwError::SwError));
        assert_eq!(w.ctrl.state(), State::Failed);
        assert!(!w.sim.irq_asserted(), "causes acknowledged");
        let dump = w.sim.run(w.ctrl.read_error_dump(&w.sim)).expect("dump");
        assert_eq!(dump.lmac[0].unwrap().error_id, 0x35);
        assert_eq!(dump.umac.unwrap().error_id, 0x2000_0071);
        assert_eq!(dump.kind(), AssertKind::Assert);
        assert_eq!(dump.to_string(), "0x00000035 | SYSASSERT");
        assert!(dump.iml.is_some());
        // First error: a software reset; the ladder climbs from there.
        let t0 = Instant::ZERO + s(1);
        assert_eq!(w.ctrl.escalation(t0, false), Escalation::SwReset);
        assert_eq!(w.ctrl.escalation(t0 + s(1), false), Escalation::Reprobe);
        // The software reset itself: stop, start the firmware again.
        w.sim.run(w.ctrl.stop_device(&w.sim)).expect("stop");
        let World {
            sim,
            ctrl,
            fw,
            dram,
            ..
        } = &mut w;
        let file = parsed(fw);
        sim.run(ctrl.start_fw(&*sim, &file, UcodeType::Regular, dram, nothing_else))
            .expect("restart after assert");
        assert_eq!(ctrl.state(), State::Running);
    }
}

#[test]
fn forced_nmi_is_reported_as_a_host_nmi() {
    let mut w = up(ModelConfig::ax210());
    w.sim.run(w.ctrl.sync_nmi(&w.sim)).expect("nmi");
    assert_eq!(w.ctrl.state(), State::Failed);
    w.sim.with_device(|d, _| assert_eq!(d.stats().nmis, 1));
    let dump = w.sim.run(w.ctrl.read_error_dump(&w.sim)).expect("dump");
    assert_eq!(dump.kind(), AssertKind::HostNmi);
}

#[test]
fn hw_error_disables_interrupts() {
    let mut w = up(ModelConfig::ax210());
    let irq = w.ctrl.irq_handle();
    w.sim.with_device(|d, cx| d.inject(cx, Inject::HwError));
    let a = w.ctrl.on_irq(&w.sim, irq.take_irq());
    assert_eq!(a.fw_error, Some(FwError::HwError));
    w.sim.with_device(|d, _| d.set_rfkill(true));
    let _ = &w;
    assert!(!w.sim.irq_asserted(), "every cause masked after a HW error");
}

#[test]
fn an_unanswered_command_times_out_and_fails_the_controller() {
    let mut w = up(ModelConfig::ax210());
    w.sim
        .with_device(|d, cx| d.inject(cx, Inject::MuteCommands(1)));
    let mut resp = [0u8; 4];
    let r = w.sim.run(w.ctrl.send_cmd(
        &w.sim,
        CmdId::legacy(op::ECHO_CMD),
        &[1, 2, 3, 4],
        &mut resp,
        nothing_else,
    ));
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Command {
                opcode: 3,
                group: 0
            },
            ..
        })
    ));
    assert_eq!(w.ctrl.state(), State::Failed);
    assert_eq!(w.ctrl.detected().fw_error, Some(FwError::CommandTimeout));
    assert_eq!(w.ctrl.escalation(Instant::ZERO, false), Escalation::SwReset);
}

#[test]
fn a_firmware_error_ends_a_command_wait_early() {
    let mut w = up(ModelConfig::ax210());
    w.sim.with_device(|d, cx| {
        d.inject(cx, Inject::MuteCommands(1));
        d.inject(
            cx,
            Inject::Assert {
                lmac: 0x3D,
                umac: 0,
            },
        );
    });
    let mut resp = [0u8; 4];
    let r = w.sim.run(w.ctrl.send_cmd(
        &w.sim,
        CmdId::legacy(op::ECHO_CMD),
        &[0; 4],
        &mut resp,
        nothing_else,
    ));
    assert_eq!(r, Err(Error::Device(Fault::FwError(FwError::SwError))));
    assert_eq!(w.ctrl.state(), State::Failed);
}

#[test]
fn a_bad_rb_id_is_a_fault() {
    let mut w = up(ModelConfig::ax210());
    w.sim.with_device(|d, cx| {
        d.inject(cx, Inject::BadRb);
        d.notify(cx, 0x10, 0, b"x");
    });
    let r = w.ctrl.poll(&w.sim, |_| {});
    assert_eq!(r, Err(Error::Device(Fault::BadRb(0))));
}

#[test]
fn a_bad_alive_status_fails_the_boot() {
    let mut w = world(ModelConfig::ax210());
    w.sim
        .with_device(|d, cx| d.inject(cx, Inject::AliveStatus(0xDEAD)));
    let World {
        sim,
        ctrl,
        fw,
        dram,
        ..
    } = &mut w;
    let sim = &*sim;
    sim.run(ctrl.start_hw(sim)).unwrap();
    let file = parsed(fw);
    let r = sim.run(ctrl.start_fw(sim, &file, UcodeType::Regular, dram, nothing_else));
    assert_eq!(
        r.unwrap_err(),
        Error::Device(Fault::AliveStatus { status: 0xDEAD })
    );
    assert_eq!(ctrl.state(), State::Failed);
}

#[test]
fn no_alive_times_out() {
    let mut w = world(ModelConfig::ax200());
    w.sim.with_device(|d, cx| d.inject(cx, Inject::NoAlive));
    let World {
        sim,
        ctrl,
        fw,
        dram,
        ..
    } = &mut w;
    let sim = &*sim;
    sim.run(ctrl.start_hw(sim)).unwrap();
    let file = parsed(fw);
    let r = sim.run(ctrl.start_fw(sim, &file, UcodeType::Regular, dram, nothing_else));
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Alive,
            ..
        })
    ));
}

#[test]
fn the_rom_rejects_a_wrong_image() {
    let mut w = world(ModelConfig::ax210());
    // The model expects different section contents than the file carries.
    w.sim.with_device(|_, _| {});
    let mut other = firmware(true);
    other.file[200] ^= 0xff;
    let World {
        sim, ctrl, dram, ..
    } = &mut w;
    let sim = &*sim;
    sim.run(ctrl.start_hw(sim)).unwrap();
    let file = ctrl
        .parse_firmware(&other.file)
        .expect("still a valid file");
    let r = sim.run(ctrl.start_fw(sim, &file, UcodeType::Regular, dram, nothing_else));
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Alive,
            ..
        })
    ));
    sim.with_device(|d, _| assert_eq!(d.stats().boot_error, Some("section contents differ")));
}

#[test]
fn the_me_holding_the_nic_is_waited_out() {
    let mut w = world(ModelConfig {
        me_refusals: 5,
        ..ModelConfig::ax210()
    });
    w.bring_up();
    let mut w = world(ModelConfig {
        me_refusals: 100_000,
        ..ModelConfig::ax210()
    });
    let r = w.sim.run(w.ctrl.start_hw(&w.sim));
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::PrepareCard,
            ..
        })
    ));
    assert_eq!(w.ctrl.state(), State::Failed);
}

#[test]
fn rf_kill_toggle_is_reported() {
    let mut w = up(ModelConfig::ax210());
    let irq = w.ctrl.irq_handle();
    w.sim.with_device(|d, _| d.set_rfkill(true));
    let a = w.ctrl.on_irq(&w.sim, irq.take_irq());
    assert_eq!(a.rfkill, Some(true));
    assert!(w.ctrl.detected().rfkill);
}

#[test]
#[allow(clippy::many_single_char_names)]
fn msi_with_the_ict_table() {
    let m = ModelConfig::ax210();
    let fw = firmware(true);
    let m = model(m, &fw);
    let cfg = Config {
        int_mode: IntMode::Msi,
        ..config_for(&m)
    };
    let mut w = world_with(m, cfg, fw);
    w.bring_up();
    // linux: iwl_pcie_reset_ict() at alive: the table zeroed, then enabled.
    let mut ict = Ict::new(w.sim.alloc(4096, 4096)).unwrap();
    ict.reset();
    w.ctrl.enable_ict(&w.sim, ict.bus_addr());
    let irq = w.ctrl.irq_handle();
    // A notification raises FH_RX, mirrored into the ICT table.
    w.sim.with_device(|d, cx| d.notify(cx, 0x22, 0, b"ict"));
    assert!(w.sim.irq_asserted());
    irq.mask();
    let i = irq.take_irq_ict(&mut ict, &w.sim);
    assert!(i.rx(0), "{i:?}");
    let a = w.ctrl.on_irq(&w.sim, i);
    assert!(a.poll_rx);
    let mut n = 0;
    w.ctrl
        .poll(&w.sim, |ib| {
            assert_eq!(payload(&ib), b"ict");
            n += 1;
        })
        .unwrap();
    assert_eq!(n, 1);
    w.ctrl.enable_interrupts();
    assert!(!w.sim.irq_asserted());
}

#[test]
fn removal_mid_run_is_gone() {
    let mut w = up(ModelConfig::ax210());
    let irq = w.ctrl.irq_handle();
    w.sim.with_device(|d, _| d.vanish());
    let i = irq.take_irq();
    assert!(i.gone);
    w.ctrl.on_irq(&w.sim, i);
    assert_eq!(w.ctrl.state(), State::Failed);
    let mut resp = [0u8; 4];
    let r = w.sim.run(w.ctrl.stop_device(&w.sim));
    assert_eq!(r, Err(Error::Gone));
    let _ = &mut resp;
}
