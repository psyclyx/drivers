//! Device faults the model can express, each ending in the error Linux
//! would report (as data), and the retries Linux makes.

mod common;

use common::*;
use hw::Kind;
use rtw89::State;
use rtw89::error::{Error, Fault as F, Wait};
use rtw89::wire::fw::FwError;
use rtw89_model::{Fault, ModelConfig, test_firmware};

fn up_with(fault: Fault) -> (S, Ctrl, Result<rtw89::wire::fw::FwVersion, Error>) {
    let (sim, mut ctrl, pci, mut rings) = world(ModelConfig::rtl8852b());
    sim.with_device(|m, _| m.inject(fault));
    let plans = rings.plans();
    let fw = test_firmware();
    let r = sim.run(ctrl.bring_up(&sim, &pci, &plans, &mut rings.fwcmd, &fw));
    (sim, ctrl, r)
}

#[test]
fn a_checksum_failure_is_reported_after_linux_s_retries() {
    let (sim, ctrl, r) = up_with(Fault::FwdlChecksum);
    assert_eq!(r, Err(Error::Device(F::Fwdl(2))));
    assert_eq!(ctrl.state(), State::Failed);
    // rtw89_fw_download(): five whole attempts, each sending the header.
    sim.with_device(|m, _| {
        let headers = m.h2cs.iter().filter(|(h, _)| h.class == 3).count();
        assert_eq!(headers, 5);
    });
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("fwdl failed: FW status"))
    );
}

#[test]
fn a_download_that_never_finishes_times_out() {
    let (_sim, _ctrl, r) = up_with(Fault::FwdlHang);
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::FwReady,
                ..
            })
        ),
        "{r:?}"
    );
}

#[test]
fn no_h2c_path_times_out() {
    let (_sim, _ctrl, r) = up_with(Fault::NoH2cPath);
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::H2cPathReady,
                ..
            })
        ),
        "{r:?}"
    );
}

#[test]
fn no_power_times_out_on_the_power_poll() {
    let (_sim, ctrl, r) = up_with(Fault::NoPower);
    // R_AX_SYS_PW_CTRL's RDY_SYSPWR.
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::PowerPoll(4),
                ..
            })
        ),
        "{r:?}"
    );
    assert_eq!(ctrl.state(), State::Failed);
}

#[test]
fn a_stuck_dle_times_out() {
    let (_sim, _ctrl, r) = up_with(Fault::DleStuck);
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::WdeReady,
                ..
            })
        ),
        "{r:?}"
    );
}

#[test]
fn unacknowledged_h2cs_time_out() {
    let (sim, mut ctrl, pci, mut rings) = world(ModelConfig::rtl8852b());
    bring_up(&sim, &mut ctrl, &pci, &mut rings);
    sim.with_device(|m, _| m.inject(Fault::NoAcks));
    let r = sim.run(ctrl.h2c_command(
        &sim,
        &mut rings.fwcmd,
        &mut rings.rxq,
        1,
        8,
        1,
        &[],
        |_, _| {},
    ));
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::H2cDone { class: 8, func: 1 },
                ..
            })
        ),
        "{r:?}"
    );
}

#[test]
fn a_bad_firmware_file_is_invalid() {
    let (sim, mut ctrl, pci, mut rings) = world(ModelConfig::rtl8852b());
    let plans = rings.plans();
    let mut fw = test_firmware();
    fw.truncate(fw.len() - 1);
    let r = sim.run(ctrl.bring_up(&sim, &pci, &plans, &mut rings.fwcmd, &fw));
    assert_eq!(
        r,
        Err(Error::Invalid(rtw89::Invalid::Firmware(FwError::BinSize)))
    );
    assert_eq!(r.unwrap_err().kind(), Kind::Invalid);
}

#[test]
fn a_device_that_vanishes_is_gone() {
    let (sim, mut ctrl, pci, mut rings) = world(ModelConfig::rtl8852b());
    bring_up(&sim, &mut ctrl, &pci, &mut rings);
    sim.with_device(|m, _| m.vanish());
    assert!(ctrl.irq_handle().take_irq().gone);
    assert_eq!(rings.rxq.poll(&sim), Err(Error::Gone));
    assert_eq!(rings.ach0.reclaim(), Err(Error::Gone));
    let r = sim.run(ctrl.h2c_command(
        &sim,
        &mut rings.fwcmd,
        &mut rings.rxq,
        1,
        8,
        1,
        &[],
        |_, _| {},
    ));
    assert_eq!(r, Err(Error::Gone));
}

#[test]
fn operations_out_of_order_are_refused() {
    let (sim, mut ctrl, _pci, mut rings) = world(ModelConfig::rtl8852b());
    let plans = rings.plans();
    assert_eq!(
        sim.run(ctrl.prepare(&sim, &plans)),
        Err(Error::Invalid(rtw89::Invalid::State))
    );
    let r = sim.run(ctrl.download_firmware(&sim, &mut rings.fwcmd, &test_firmware()));
    assert_eq!(r, Err(Error::Invalid(rtw89::Invalid::State)));
}

/// The BE download handshake's failures end as on AX: a checksum status
/// (`fwdl_status_map[4]`) after Linux's five attempts, no H2C path a
/// timeout on `H2C_PATH_RDY`.
#[test]
fn rtl8922a_download_faults() {
    for (fault, want) in [
        (Fault::FwdlChecksum, "checksum"),
        (Fault::NoH2cPath, "path"),
        (Fault::FwdlHang, "hang"),
    ] {
        let (sim, mut ctrl, pci, mut rings) = world(ModelConfig::rtl8922a());
        sim.with_device(|m, _| m.inject(fault));
        let plans = rings.plans();
        let fw = rtw89_model::test_firmware_for(ctrl.chip());
        let r = sim.run(ctrl.bring_up(&sim, &pci, &plans, &mut rings.fwcmd, &fw));
        match want {
            "checksum" => {
                assert_eq!(r, Err(Error::Device(F::Fwdl(2))));
                sim.with_device(|m, _| {
                    let headers = m.h2cs.iter().filter(|(h, _)| h.class == 3).count();
                    assert_eq!(headers, 5);
                });
            }
            "path" => assert!(
                matches!(
                    r,
                    Err(Error::Timeout {
                        waiting_for: Wait::H2cPathReady,
                        ..
                    })
                ),
                "{r:?}"
            ),
            _ => assert!(
                matches!(
                    r,
                    Err(Error::Timeout {
                        waiting_for: Wait::FwdlDone,
                        ..
                    })
                ),
                "{r:?}"
            ),
        }
        assert_eq!(ctrl.state(), State::Failed);
    }
}
