//! BT scenarios against the model: `bt_detect` (reset_flags, capabilities),
//! framing and sequence numbers, the control-register sequence of
//! `ipmi_bt_sm.c`, geometry, attention and the B2H interrupt.

mod common;

use common::*;
use ipmi::regs::{
    BT_B2H_ATN, BT_BMC_HWRST, BT_CLR_RD_PTR, BT_CLR_WR_PTR, BT_H_BUSY, BT_H2B_ATN, BT_INTMASK,
    BT_INTMASK_B2H_IRQEN, BT_SMS_ATN, RegLayout,
};
use ipmi::wire::{CompletionCode, Request, cmd, netfn};
use ipmi::{BtState, Config, Error, SmResult, SystemInterface};
use ipmi_model::ModelConfig;

#[test]
fn detect_resets_flags_and_reads_device_id() {
    let (sim, mut bt) = world_bt(ModelConfig::default());
    sim.clear_trace();
    let id = bring_up_bt(&sim, &mut bt);
    assert_eq!(id, ModelConfig::QEMU_DEVICE_ID);
    let t = sim.trace();
    // reset_flags: CLR_WR_PTR, SMS_ATN to the control register, BMC_HWRST
    // to the interrupt mask, before anything else.
    let c: Vec<u8> = writes(&t, BT_CTRL_OFF).iter().map(|w| w.1 as u8).collect();
    assert_eq!(&c[..2], &[BT_CLR_WR_PTR, BT_SMS_ATN]);
    assert_eq!(
        writes(&t, BT_INTMASK_OFF).first().map(|w| w.1 as u8),
        Some(BT_BMC_HWRST)
    );
    sim.with_device(|m, _| {
        assert_eq!(m.bmc.stats.hw_resets, 1);
        assert_eq!(m.bmc.stats.requests, 1);
        assert_eq!(m.bmc.stats.responses_read, 1);
    });
    assert_eq!(bt.sm().seq(), 1);
    assert!(bt.sm().is_idle());
}

/// `bt_event`'s write and read halves: `CLR_WR_PTR`, the framed bytes,
/// `H2B_ATN`; then `H_BUSY`, `B2H_ATN` (ack), `CLR_RD_PTR`, the read, and
/// `H_BUSY` again to release.
#[test]
fn control_sequence_is_linux_order() {
    let (sim, mut bt) = world_bt(ModelConfig::default());
    bring_up_bt(&sim, &mut bt);
    sim.clear_trace();
    let mut buf = [0u8; 16];
    let req = Request::new(netfn::APP_REQUEST, cmd::GET_SELF_TEST_RESULTS);
    let d = sim.run(bt.command(&sim, &req, &mut buf)).unwrap();
    assert_eq!(d, &[0x55, 0]);
    let t = sim.trace();
    let c: Vec<u8> = writes(&t, BT_CTRL_OFF).iter().map(|w| w.1 as u8).collect();
    assert_eq!(
        c,
        vec![
            BT_CLR_WR_PTR,
            BT_H2B_ATN,
            BT_H_BUSY,
            BT_B2H_ATN,
            BT_CLR_RD_PTR,
            BT_H_BUSY
        ]
    );
    // [len = 3, netfn/lun, seq = 1, cmd]
    let data: Vec<u8> = writes(&t, BT_DATA_OFF).iter().map(|w| w.1 as u8).collect();
    assert_eq!(data, vec![3, 0x18, 1, cmd::GET_SELF_TEST_RESULTS]);
}

#[test]
fn capabilities_are_applied() {
    let (sim, mut bt) = world_bt(ModelConfig::default());
    bt.reset_flags();
    assert_eq!(bt.sm().req2rsp_us(), 5_000_000);
    assert_eq!(bt.sm().retries(), 2);
    let caps = sim.run(bt.read_bt_capabilities(&sim)).unwrap();
    assert_eq!(caps, ModelConfig::QEMU_BT_CAPABILITIES);
    assert_eq!(bt.sm().req2rsp_us(), 10_000_000);
    assert_eq!(bt.sm().retries(), 0);
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.starts_with("BT req2rsp=10 secs retries=0"))
    );
}

/// A BMC that rejects Get BT Capabilities: Linux keeps its defaults.
#[test]
fn capabilities_failure_keeps_defaults() {
    let (sim, mut bt) = world_bt(ModelConfig::default());
    sim.with_device(|m, _| m.inject(ipmi_model::Fault::Completion(0xc1)));
    let r = sim.run(bt.read_bt_capabilities(&sim));
    assert!(
        matches!(r, Err(Error::Device(ipmi::Fault::Completion { code, .. })) if code == CompletionCode::INVALID_COMMAND)
    );
    assert_eq!(bt.sm().retries(), 2);
}

#[test]
fn sequence_numbers_advance_and_wrap() {
    let (sim, mut bt) = world_bt(ModelConfig::default());
    let mut buf = [0u8; 16];
    for i in 0..300u32 {
        assert_eq!(u32::from(bt.sm().seq()), i % 256);
        sim.run(bt.command(&sim, &Request::GET_BMC_GLOBAL_ENABLES, &mut buf))
            .unwrap();
    }
    sim.with_device(|m, _| assert_eq!(m.bmc.stats.requests, 300));
}

#[test]
fn wide_and_shifted_registers() {
    for layout in [
        RegLayout {
            regspacing: 4,
            regsize: 4,
            regshift: 0,
        },
        RegLayout {
            regspacing: 4,
            regsize: 2,
            regshift: 8,
        },
        RegLayout {
            regspacing: 8,
            regsize: 1,
            regshift: 0,
        },
    ] {
        let (sim, mut bt) = world_bt_with(
            ModelConfig {
                layout,
                ..ModelConfig::default()
            },
            Config::isa_bt().with_layout(layout),
        );
        assert_eq!(bring_up_bt(&sim, &mut bt), ModelConfig::QEMU_DEVICE_ID);
        sim.with_device(|m, _| assert_eq!(m.bmc.stats.bad_width, 0, "{layout:?}"));
    }
}

#[test]
fn sms_attention_is_reported_and_cleared() {
    let (sim, mut bt) = world_bt(ModelConfig {
        attention: true,
        ..ModelConfig::default()
    });
    assert_eq!(bt.step(sim.now()), SmResult::Attn);
    sim.with_device(|m, _| assert_eq!(m.status() & BT_SMS_ATN, 0));
    assert_eq!(bt.step(sim.now()), SmResult::Idle);
}

/// The B2H interrupt: a caller that enables it (Linux `BT_INTMASK_W`
/// with `B2H_IRQ_EN` once an IRQ is wired) sees the line assert when a
/// response is ready; the polled driver works the same either way.
#[test]
fn b2h_interrupt_line() {
    let (sim, mut bt) = world_bt(ModelConfig::default());
    bring_up_bt(&sim, &mut bt);
    let layout = bt.config().layout;
    layout.write(bt.regs(), BT_INTMASK, BT_INTMASK_B2H_IRQEN);
    assert!(!sim.irq_asserted());
    bt.sm_mut().start(&[0x18, 0x01]).unwrap();
    let mut saw_irq = false;
    for _ in 0..100 {
        sim.tick();
        saw_irq |= sim.irq_asserted();
        if bt.step(sim.now()) == SmResult::TransactionComplete {
            break;
        }
        sim.advance(us(100));
    }
    assert!(saw_irq);
    assert_eq!(bt.sm().state(), BtState::Idle);
}

#[test]
fn short_buffer_truncates() {
    let (sim, mut bt) = world_bt(ModelConfig::default());
    let mut out = [0u8; 5];
    let n = sim.run(bt.exec(&sim, &[0x18, 0x01], &mut out)).unwrap();
    assert_eq!(n, 3);
    assert_eq!(out[..3], [0x1c, 0x01, CompletionCode::MSG_TRUNCATED.0]);
}

/// The BT length byte caps a request at 254 bytes (`MAX_BT_REQUEST`);
/// the longest goes through whole, one more is refused before any
/// register is touched (Linux would wrap the length byte).
#[test]
fn longest_request() {
    let (sim, mut bt) = world_bt(ModelConfig::default());
    let mut req = vec![0x18u8, 0x99];
    req.resize(ipmi::bt::MAX_BT_REQUEST, 0xa5);
    let mut out = [0u8; 8];
    let n = sim.run(bt.exec(&sim, &req, &mut out)).unwrap();
    assert_eq!(out[..n], [0x1c, 0x99, CompletionCode::INVALID_COMMAND.0]);
    sim.with_device(|m, _| assert_eq!(m.bmc.log.last().unwrap().3.len(), 252));
    req.push(0);
    sim.clear_trace();
    assert_eq!(
        sim.run(bt.exec(&sim, &req, &mut out)),
        Err(Error::Invalid(ipmi::Invalid::Refused(
            ipmi::StartError::TooLong
        )))
    );
    assert_eq!(sim.trace(), vec![]);
}
