//! The command channel and recovery against the model: H2C mailboxes in
//! turn and their busy bits, H2C packets and their sequence numbers, an H2C
//! query answered by a C2H (others delivered meanwhile), reserved pages
//! after bring-up, the firmware-crash interrupt and its restart, LPS deep
//! power-mode handshakes, ASPM L1 users.

mod common;

use common::*;
use rtw88::ctrl::{C2hWait, DeepMode, Escalation, State};
use rtw88::regs::{self, bits::*};
use rtw88::wire::h2c::{self, c2h, pkt};
use rtw88::{Error, Wait};
use rtw88_model::{Fault, ModelConfig};

#[test]
fn mailboxes_are_used_in_turn() {
    let (sim, mut ctrl, _pci, mut r) = world(ModelConfig::rtl8822b());
    bring_up(&sim, &mut ctrl, &mut r);
    for i in 0..6u8 {
        let cmd = h2c::command(0x40 + i, &[i, 2, 3, 4, 5, 6, 7]).unwrap();
        sim.run(ctrl.h2c_command(&sim, &cmd)).unwrap();
    }
    sim.with_device(|m, _| {
        let ids: Vec<_> = m.h2c_cmds.iter().map(|c| c[0]).collect();
        assert_eq!(ids, [0x40, 0x41, 0x42, 0x43, 0x44, 0x45]);
        assert_eq!(
            m.h2c_cmds[5],
            [0x45, 5, 2, 3, 4, 5, 6, 7],
            "extension word too"
        );
    });
    // The write order: extension first, then the box (rtw_fw_send_h2c_command()).
    let t = sim.trace();
    let ext = find_write(&t, regs::hmebox_ex(1).offset, |_| true).unwrap();
    let boxw = find_write(&t, regs::hmebox(1).offset, |_| true).unwrap();
    assert!(ext < boxw);
}

#[test]
fn a_busy_mailbox_is_waited_for_and_times_out() {
    let (sim, mut ctrl, _pci, mut r) = world(ModelConfig::rtl8822c());
    bring_up(&sim, &mut ctrl, &mut r);
    sim.with_device(|m, _| m.inject(Fault::BoxStuck));
    let cmd = [0x61, 1, 0, 0, 0, 0, 0, 0];
    // Four boxes take four commands; the fifth finds box 0 still owned.
    for _ in 0..4 {
        assert!(ctrl.try_h2c_command(&cmd).unwrap());
    }
    assert!(!ctrl.try_h2c_command(&cmd).unwrap());
    let e = sim.run(ctrl.h2c_command(&sim, &cmd)).unwrap_err();
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: Wait::H2cBox(0),
            ..
        }
    ));
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("failed to send h2c command"))
    );
}

#[test]
fn h2c_packets_carry_a_sequence() {
    let (sim, mut ctrl, _pci, mut r) = world(ModelConfig::rtl8821c());
    bring_up(&sim, &mut ctrl, &mut r);
    // bring-up sent general info (0) and PHY-DM info (1).
    assert_eq!(ctrl.h2c_seq(), 2);
    for i in 0..40u16 {
        let s = ctrl
            .submit_h2c_packet(&sim, &mut r.h2cq, pkt::IQK, &i.to_le_bytes())
            .unwrap();
        assert_eq!(s, 2 + i);
        // The H2C queue is reaped on H2CDOK; reap as the interrupt would.
        if i % 3 == 0 {
            r.h2cq.reclaim().unwrap();
        }
    }
    sim.with_device(|m, _| {
        assert_eq!(m.h2c_pkts.len(), 42);
        let (h, p) = &m.h2c_pkts[41];
        assert_eq!((h.sub_cmd, h.seq, h.total_len), (pkt::IQK, 41, 10));
        assert_eq!(p, &39u16.to_le_bytes());
        // linux: PHYDM_INFO for a 1T1R part (FW_RF_1T1R), cut 1, RFE 1 from the e-fuse? (not probed: 0)
        let (h, p) = &m.h2c_pkts[1];
        assert_eq!(h.sub_cmd, pkt::PHYDM_INFO);
        assert_eq!(&p[..4], &[0, h2c::fw_rf::T1R1, 1, 0x11]);
    });
    // The H2C descriptors say what Linux's do: size and the H2C queue select.
    let t = sim.trace();
    assert!(count_writes(&t, regs::TXBD_IDX_H2CQ.offset) >= 42);
}

#[test]
fn an_h2c_query_is_answered_by_its_c2h() {
    let (sim, mut ctrl, _pci, mut r) = world(ModelConfig::rtl8822b());
    bring_up(&sim, &mut ctrl, &mut r);
    // An unrelated C2H is already waiting.
    sim.with_device(|m, cx| m.send_c2h(cx, c2h::WLAN_INFO, 9, &[1, 2, 3]));
    let mut other = Vec::new();
    let mut answer = None;
    let q = h2c::query_bt_mp_info(5, 0x10, 0, 0, 0);
    sim.run(ctrl.h2c_query(
        &sim,
        &q,
        &mut r.rxq,
        C2hWait {
            id: c2h::BT_MP_INFO,
            seq: Some(5),
        },
        |ring, b, c| {
            let mut v = vec![0u8; usize::from(c.len) + 2];
            ring.read(b, 0, &mut v);
            answer = Some(v);
        },
        |ring, b| other.push(ring.c2h(b).map(|c| c.id)),
    ))
    .unwrap();
    assert_eq!(other, [Some(c2h::WLAN_INFO)]);
    let a = answer.unwrap();
    assert_eq!((a[0], a[2] >> 4, a[3]), (c2h::BT_MP_INFO, 5, 0x10));
    // No answer: the bounded wait times out.
    sim.with_device(|m, _| m.inject(Fault::NoC2h));
    let e = sim
        .run(ctrl.h2c_query(
            &sim,
            &q,
            &mut r.rxq,
            C2hWait {
                id: c2h::BT_MP_INFO,
                seq: None,
            },
            |_, _, _| {},
            |_, _| {},
        ))
        .unwrap_err();
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: Wait::C2h(0x0b),
            ..
        }
    ));
}

#[test]
fn reserved_pages_after_bring_up_restore_the_boundary() {
    let (sim, mut ctrl, _pci, mut r) = world(ModelConfig::rtl8822b());
    bring_up(&sim, &mut ctrl, &mut r);
    let page = ctrl.fifo().unwrap().rsvd_drv_addr;
    let beacon = [0x80u8, 0, 0, 0, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 1, 2];
    sim.run(ctrl.write_rsvd_page(&sim, &mut r.rsvd, page, &beacon, true))
        .unwrap();
    let fp = sim.with_device(|m, _| m.reg(regs::FIFOPAGE_CTRL_2.offset));
    assert_eq!(fp & 0xfff, u32::from(ctrl.fifo().unwrap().rsvd_boundary));
    // The restore writes the boundary back with the valid bit (to clear it).
    let t = sim.trace();
    let last = writes(&t, regs::FIFOPAGE_CTRL_2.offset)
        .into_iter()
        .last()
        .unwrap();
    assert_eq!(last.1, u64::from(page) | 0x8000);
    let _ = page_write_check(&t);
    // Three firmware parts (two DMEM, one IMEM), then the beacon.
    assert_eq!(sim.with_device(|m, _| m.stats.rsvd_pages), 3 + 1);
}

#[test]
fn a_firmware_crash_escalates_to_a_restart() {
    let (sim, mut ctrl, _pci, mut r) = world(ModelConfig::rtl8822b());
    bring_up(&sim, &mut ctrl, &mut r);
    let irq = ctrl.irq_handle();
    sim.with_device(|m, _| m.crash());
    assert!(sim.irq_asserted());
    let ev = irq.take_irq();
    assert!(ev.c2h_cmd());
    assert_eq!(ctrl.on_c2h_cmd(&sim), Ok(Escalation::Restart));
    assert_eq!(ctrl.state(), State::Failed);
    assert_eq!(
        sim.with_device(|m, _| m.reg(regs::MCU_TST_CFG.offset)) & 0xff,
        0
    );
    // A C2HCMD without the trigger is only "unhandled".
    assert_eq!(ctrl.on_c2h_cmd(&sim), Ok(Escalation::None));
    // Restart: stop, reset the rings, bring up again.
    sim.run(ctrl.stop(&sim)).unwrap();
    r.reset();
    bring_up(&sim, &mut ctrl, &mut r);
    assert_eq!(ctrl.state(), State::Running);
    // linux: rtw_pci_io_slot_reset() recovers the same way.
    assert_eq!(ctrl.on_slot_reset(&sim), Escalation::Restart);
    assert_eq!(ctrl.state(), State::Failed);
}

#[test]
fn lps_deep_power_modes_are_acknowledged() {
    let (sim, mut ctrl, _pci, mut r) = world(ModelConfig::rtl8822c());
    bring_up(&sim, &mut ctrl, &mut r);
    // The test firmware has PG, LCLK and TX wake; RTL8822C supports PG.
    assert_eq!(ctrl.deep_mode(), DeepMode::Pg);
    assert!(ctrl.tx_wakes());
    assert_eq!(
        sim.run(ctrl.deep_ps(&sim, true, false)),
        Ok(Escalation::None)
    );
    assert!(ctrl.in_deep_ps());
    assert_eq!(
        sim.run(ctrl.deep_ps(&sim, true, false)),
        Ok(Escalation::None),
        "no change"
    );
    assert_eq!(
        sim.run(ctrl.deep_ps(&sim, false, false)),
        Ok(Escalation::None)
    );
    sim.with_device(|m, _| {
        let want_enter =
            BIT_RPWM_TOGGLE | POWER_MODE_LCLK | POWER_MODE_PG | POWER_MODE_ACK | POWER_TX_WAKE;
        assert_eq!(m.rpwm, [want_enter, POWER_MODE_ACK | POWER_TX_WAKE]);
    });
    // The firmware never answers: Linux warns and carries on.
    sim.with_device(|m, _| m.inject(Fault::CpwmSilent));
    assert_eq!(sim.run(ctrl.power_mode(&sim, true)), Ok(Escalation::None));
    assert!(sim.logs().iter().any(|(_, l)| l.contains("failed to ack")));
}

#[test]
fn deep_ps_waits_for_an_idle_tx_path_without_tx_wake() {
    let mut config = config_for(&ModelConfig::rtl8822b());
    config.quirks = rtw88::quirks::Quirks::NO_LPS_DEEP;
    let (sim, mut ctrl, _pci, mut r) = world_with(ModelConfig::rtl8822b(), config);
    bring_up(&sim, &mut ctrl, &mut r);
    assert_eq!(ctrl.deep_mode(), DeepMode::None);
    // Without TX wake a busy TX path keeps the device awake.
    let (sim2, mut ctrl2, _p, mut r2) = world(ModelConfig::rtl8822b());
    let fw = rtw88_model::firmware_3081((9, 9, 1), 0b0101, &[&[1; 64], &[2; 64]]);
    let plans = r2.plans();
    let Rings { rsvd, h2cq, .. } = &mut r2;
    sim2.run(ctrl2.bring_up(&sim2, &plans, rsvd, h2cq, &fw))
        .unwrap();
    assert!(!ctrl2.tx_wakes());
    assert_eq!(ctrl2.deep_mode(), DeepMode::Lclk);
    assert_eq!(
        sim2.run(ctrl2.deep_ps(&sim2, true, false)),
        Ok(Escalation::None)
    );
    assert!(!ctrl2.in_deep_ps());
    assert_eq!(
        sim2.run(ctrl2.deep_ps(&sim2, true, true)),
        Ok(Escalation::None)
    );
    assert!(ctrl2.in_deep_ps());
    let _ = &sim;
}

#[test]
fn aspm_l1_follows_its_users() {
    let cfg = ModelConfig {
        lnkctl: 0x0102,
        ..ModelConfig::rtl8821c()
    };
    let (sim, mut ctrl, pci, _r) = world(cfg);
    sim.run(ctrl.init_pci(&sim, &pci)).unwrap();
    // One user at start: entering drops it to zero and enables L1.
    sim.run(ctrl.link_ps(&sim, true)).unwrap();
    assert_eq!(
        sim.with_device(|m, _| m.dbi(0x0719)) & BIT_L1_SW_EN,
        BIT_L1_SW_EN
    );
    sim.run(ctrl.link_ps(&sim, true)).unwrap();
    sim.run(ctrl.link_ps(&sim, false)).unwrap();
    assert_eq!(sim.with_device(|m, _| m.dbi(0x0719)) & BIT_L1_SW_EN, 0);
    sim.run(ctrl.link_ps(&sim, false)).unwrap();
    sim.run(ctrl.link_ps(&sim, true)).unwrap();
    assert_eq!(
        sim.with_device(|m, _| m.dbi(0x0719)) & BIT_L1_SW_EN,
        0,
        "still one user"
    );
}

/// The beacon doorbell comes after the page address was set.
fn page_write_check(t: &[sim::Access]) -> bool {
    let set = find_write(t, regs::FIFOPAGE_CTRL_2.offset, |v| v & 0x8000 != 0).unwrap();
    let bell = find_write(t, regs::TXBD_BCN_WORK.offset, |v| v & 0x10 != 0).unwrap();
    assert!(set < bell);
    true
}
