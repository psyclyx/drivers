//! System error recovery against the model: the level-1 handshake (with
//! and without the pre-M0 step), escalation to level 2 when the firmware
//! stops answering, the watchdog, an unrecognized code.

mod common;

use common::*;
use hw::time::ms;
use hw::{DmaBuffer, Segment};
use rtw89::State;
use rtw89::ser::{self, Escalation, SerAction, SerState};
use rtw89::wire::txwd::TxDesc;
use rtw89::{IrqHandle, RxNext};
use rtw89_model::{Fault, ModelConfig};

/// Take the interrupt, read the firmware's code, run SER; the caller-side
/// actions reset the rings and switch the interrupt masks.
fn step(
    sim: &S,
    ctrl: &mut Ctrl,
    rings: &mut Rings,
    irq: &mut IrqHandle<M>,
) -> (u32, Vec<SerAction>, Escalation) {
    let ev = irq.take_irq();
    assert!(ev.fw_error, "{ev:?}");
    let err = sim.run(ctrl.fw_error(sim)).unwrap();
    let mut caller = Vec::new();
    let plan = sim
        .run(ctrl.ser_handle(sim, err, |a| {
            if a == SerAction::ResetRings {
                rings.fwcmd.reset();
                rings.rxq.reset();
                rings.rpq.reset();
                rings.ach0.reset(|_| {});
            }
            caller.push(a);
        }))
        .unwrap()
        .unwrap();
    for a in plan.actions() {
        if let Some(mode) = ctrl.irq_mode_for(a) {
            *irq = irq.with_mode(mode);
        }
    }
    irq.enable();
    (err, caller, plan.escalation)
}

fn wait_for_answer(sim: &S) {
    sim.advance(ms(1));
}

#[test]
fn a_level_1_error_is_recovered_by_the_handshake() {
    let (sim, mut ctrl, pci, mut rings) = world(ModelConfig::rtl8852b());
    bring_up(&sim, &mut ctrl, &pci, &mut rings);
    let mut irq = ctrl.irq_handle();
    sim.with_device(|m, cx| m.raise_error(cx.now(), ser::ERR_L1_ERR_DMAC));

    let (err, caller, esc) = step(&sim, &mut ctrl, &mut rings, &mut irq);
    assert_eq!(err, ser::ERR_L1_ERR_DMAC);
    assert_eq!(
        caller,
        [
            SerAction::RecoveryStart,
            SerAction::StopTx,
            SerAction::StopRx,
            SerAction::ResetRings
        ]
    );
    assert_eq!(
        (esc, ctrl.state(), ctrl.ser().state()),
        (Escalation::L1, State::Recovering, SerState::ResetTrx)
    );
    wait_for_answer(&sim);

    let (err, caller, _) = step(&sim, &mut ctrl, &mut rings, &mut irq);
    assert_eq!(err, ser::ERR_L1_RESET_DISABLE_DMAC_DONE);
    assert_eq!(caller, [SerAction::ResumeRx, SerAction::ResumeTx]);
    wait_for_answer(&sim);

    let (err, caller, esc) = step(&sim, &mut ctrl, &mut rings, &mut irq);
    assert_eq!(err, ser::ERR_L1_RESET_RECOVERY_DONE);
    assert_eq!(
        caller,
        [SerAction::EnableErrImr, SerAction::RecoveryComplete]
    );
    assert_eq!(
        (esc, ctrl.state(), ctrl.ser().deadline()),
        (Escalation::None, State::Running, None)
    );
    sim.with_device(|m, _| {
        assert_eq!(
            m.stats.ser_messages,
            [ser::SET_L1_DISABLE_EN, ser::SET_L1_RCVY_EN]
        );
    });

    // The data path works on the reset rings.
    let mut b = sim.alloc(64, 8);
    b.write_bytes(0, &[0x42; 64]);
    b.sync_for_device(0, 64);
    let body = TxDesc {
        wd_page: true,
        pkt_size: 64,
        ..TxDesc::default()
    }
    .encode_v0();
    rings
        .ach0
        .transmit(&body, Segment::new(b.bus_addr(), 64))
        .unwrap();
    rings.ach0.kick(&sim);
    rings.rxq.poll(&sim).unwrap();
    let RxNext::Buf(rx) = rings.rxq.next_buf().unwrap() else {
        panic!("no echo")
    };
    assert_eq!(rx.len, 64);
}

#[test]
fn a_pre_m0_runs_the_handshake_without_triggers() {
    let (sim, mut ctrl, pci, mut rings) = world(ModelConfig::rtl8852b());
    bring_up(&sim, &mut ctrl, &pci, &mut rings);
    let mut irq = ctrl.irq_handle();
    sim.with_device(|m, cx| m.raise_error(cx.now(), ser::ERR_L1_PREERR_DMAC));
    let (_, caller, _) = step(&sim, &mut ctrl, &mut rings, &mut irq);
    assert_eq!(caller, [SerAction::RecoveryStart]);
    assert!(ctrl.ser().prehandle_l1());
    for want in [
        ser::ERR_L1_ERR_DMAC,
        ser::ERR_L1_RESET_DISABLE_DMAC_DONE,
        ser::ERR_L1_RESET_RECOVERY_DONE,
    ] {
        wait_for_answer(&sim);
        let (err, _, _) = step(&sim, &mut ctrl, &mut rings, &mut irq);
        assert_eq!(err, want);
    }
    assert_eq!(ctrl.state(), State::Running);
    sim.with_device(|m, _| {
        assert_eq!(
            m.stats.ser_messages,
            [
                ser::SET_L1_RESET_START_DMAC,
                ser::SET_L1_DISABLE_EN,
                ser::SET_L1_RCVY_EN
            ]
        );
    });
}

#[test]
fn a_silent_firmware_escalates_to_level_2() {
    let (sim, mut ctrl, pci, mut rings) = world(ModelConfig::rtl8852b());
    bring_up(&sim, &mut ctrl, &pci, &mut rings);
    let mut irq = ctrl.irq_handle();
    sim.with_device(|m, cx| {
        m.inject(Fault::SerSilent);
        m.raise_error(cx.now(), ser::ERR_L1_ERR_DMAC);
    });
    step(&sim, &mut ctrl, &mut rings, &mut irq);
    let deadline = ctrl.ser_deadline().expect("M3 alarm");
    sim.advance_to(deadline);
    let mut caller = Vec::new();
    let plan = sim
        .run(ctrl.ser_tick(&sim, |a| caller.push(a)))
        .unwrap()
        .unwrap();
    assert_eq!(plan.escalation, Escalation::L2);
    assert!(caller.contains(&SerAction::RestartHw));
    assert_eq!(ctrl.state(), State::Failed);
    // The caller restarts the device and says so.
    sim.with_device(|m, _| m.clear_faults());
    let p = ctrl.ser_restarted(sim.now());
    assert!(p.contains(SerAction::RecoveryComplete));
    assert_eq!(
        (ctrl.ser().state(), ctrl.ser().l2_count),
        (SerState::Idle, 1)
    );
}

#[test]
fn the_watchdog_is_a_level_2_error() {
    let (sim, mut ctrl, pci, mut rings) = world(ModelConfig::rtl8852b());
    bring_up(&sim, &mut ctrl, &pci, &mut rings);
    // RTL8852B's normal masks leave the watchdog off (B_AX_HALT_C2H_INT_EN only).
    let irq = ctrl.irq_handle();
    sim.with_device(|m, _| m.watchdog());
    assert!(!irq.take_irq().wdt);
    let plan = sim
        .run(ctrl.ser_handle(&sim, ser::ERR_L2_WDT_TIMEOUT, |_| {}))
        .unwrap()
        .unwrap();
    assert_eq!(plan.escalation, Escalation::L2);
}

#[test]
fn an_unknown_code_changes_nothing() {
    let (sim, mut ctrl, pci, mut rings) = world(ModelConfig::rtl8852b());
    bring_up(&sim, &mut ctrl, &pci, &mut rings);
    assert!(
        sim.run(ctrl.ser_handle(&sim, 0x7777, |_| panic!()))
            .unwrap()
            .is_none()
    );
    assert_eq!(ctrl.state(), State::Running);
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("cannot recognize"))
    );
}

#[test]
fn a_crash_code_folds_and_dumps() {
    let (sim, mut ctrl, pci, mut rings) = world(ModelConfig::rtl8852b());
    bring_up(&sim, &mut ctrl, &pci, &mut rings);
    let irq = ctrl.irq_handle();
    sim.with_device(|m, cx| m.raise_error(cx.now(), 0x3000_0123));
    assert!(irq.take_irq().fw_error);
    let err = sim.run(ctrl.fw_error(&sim)).unwrap();
    assert_eq!(err, ser::ERR_ASSERTION);
    let d = ctrl.fw_dump();
    assert_eq!(d.halt_c2h, 0x3000_0123);
    assert!(d.to_string().contains("HALT_C2H 0x30000123"));
    let plan = sim
        .run(ctrl.ser_handle(&sim, err, |_| {}))
        .unwrap()
        .unwrap();
    assert_eq!(plan.escalation, Escalation::L2);
}
