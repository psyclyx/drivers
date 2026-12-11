//! KCS scenarios against the model: bring-up, commands, the register
//! sequence of `ipmi_kcs_sm.c`, geometry, attention, and the caller's own
//! loop.

mod common;

use common::*;
use ipmi::regs::{KCS_READ_BYTE, KCS_WRITE_END, KCS_WRITE_START, RegLayout};
use ipmi::wire::{AdditionalSupport, CompletionCode, DeviceId, Request, cmd, netfn};
use ipmi::{Config, Error, Interface, Invalid, KcsState, SmResult, SystemInterface};
use ipmi_model::{KcsModel, ModelConfig};
use sim::{DMA_BASE, Sim};

#[test]
fn detect_reads_qemu_device_id() {
    let (sim, mut kcs) = world(ModelConfig::default());
    let id = bring_up(&sim, &mut kcs);
    assert_eq!(id, ModelConfig::QEMU_DEVICE_ID);
    assert_eq!((id.ipmi_major(), id.ipmi_minor()), (2, 0));
    assert!(
        id.additional_device_support
            .contains(AdditionalSupport::SEL)
    );
    sim.with_device(|m, _| {
        assert_eq!(m.bmc.stats.requests, 1);
        assert_eq!(m.bmc.stats.responses_read, 1);
        assert_eq!(m.bmc.stats.protocol_errors, 0);
        assert_eq!(m.bmc.stats.aborts, 0);
        assert_eq!(
            m.bmc.log[0],
            (netfn::APP_REQUEST, 0, cmd::GET_DEVICE_ID, vec![])
        );
    });
    assert!(kcs.sm().is_idle());
    assert!(!kcs.is_hosed());
    // The one transaction is one labelled wait (`wait::Paced`).
    let ev = sim.events();
    assert_eq!(
        ev.iter()
            .filter(|e| e.starts_with("ipmi: wait Transaction ready after"))
            .count(),
        1,
        "{ev:?}"
    );
}

/// §9.15 / `kcs_event`: `WRITE_START` on the command register, every
/// request byte but the last on data, `WRITE_END`, the last byte, then
/// `READ` acknowledgements on data, one per response byte plus the dummy.
#[test]
fn register_sequence_is_the_spec_flow() {
    let (sim, mut kcs) = world(ModelConfig::default());
    let mut buf = [0u8; 32];
    let req = Request::new(netfn::APP_REQUEST, 0x99).with_data(&[0xaa, 0xbb]);
    sim.clear_trace();
    let _ = sim.run(kcs.transaction(&sim, &req, &mut buf)).unwrap();
    let t = sim.trace();
    let cmdw = writes(&t, KCS_CMD_OFF);
    assert_eq!(
        cmdw.iter().map(|w| w.1 as u8).collect::<Vec<_>>(),
        vec![KCS_WRITE_START, KCS_WRITE_END]
    );
    let data = writes(&t, KCS_DATA_OFF);
    let bytes: Vec<u8> = data.iter().map(|w| w.1 as u8).collect();
    // 4 request bytes, then READ for each of the 3 response bytes + the dummy.
    assert_eq!(&bytes[..4], &[0x18, 0x99, 0xaa, 0xbb]);
    assert!(bytes[4..].iter().all(|b| *b == KCS_READ_BYTE));
    assert_eq!(bytes.len() - 4, 3);
    // WRITE_END precedes the last request byte.
    let end = find_write(&t, KCS_CMD_OFF, |v| v as u8 == KCS_WRITE_END).unwrap();
    let last = find_write(&t, KCS_DATA_OFF, |v| v as u8 == 0xbb).unwrap();
    assert!(end < last);
}

#[test]
fn commands_and_completion_codes() {
    let (sim, mut kcs) = world(ModelConfig::default());
    bring_up(&sim, &mut kcs);
    let mut buf = [0u8; 32];
    let st = sim
        .run(kcs.command(&sim, &Request::GET_SELF_TEST_RESULTS, &mut buf))
        .unwrap();
    assert_eq!(st, &[0x55, 0x00]);
    let r = sim.run(kcs.command(&sim, &Request::new(netfn::APP_REQUEST, 0x99), &mut buf));
    assert_eq!(
        r,
        Err(Error::Device(ipmi::Fault::Completion {
            cmd: 0x99,
            code: CompletionCode::INVALID_COMMAND
        }))
    );
    // `transaction` hands back the non-zero code without failing.
    let rsp = sim
        .run(kcs.transaction(&sim, &Request::new(netfn::APP_REQUEST, 0x99), &mut buf))
        .unwrap();
    assert_eq!(rsp.completion, CompletionCode::INVALID_COMMAND);
    // Many in a row: every transaction leaves the machine idle.
    for _ in 0..10 {
        let w = sim
            .run(kcs.command(&sim, &Request::GET_WATCHDOG, &mut buf))
            .unwrap();
        assert_eq!(w.len(), 8);
        assert!(kcs.sm().is_idle());
    }
    sim.with_device(|m, _| assert_eq!(m.bmc.stats.protocol_errors, 0));
}

#[test]
fn full_device_id_with_aux_and_ids() {
    let id = DeviceId {
        device_id: 0x20,
        device_revision: 0x81,
        firmware_revision_1: 0x02,
        firmware_revision_2: 0x15,
        ipmi_version: 0x51,
        additional_device_support: AdditionalSupport(0xbf),
        manufacturer_id: 0x00_2a7c,
        product_id: 0x1234,
        aux_firmware_revision: Some([1, 2, 3, 4]),
    };
    let (sim, mut kcs) = world(ModelConfig {
        device_id: id,
        ..ModelConfig::default()
    });
    let got = bring_up(&sim, &mut kcs);
    assert_eq!(got, id);
    assert_eq!((got.firmware_major(), got.firmware_minor()), (2, Some(15)));
    assert_eq!((got.ipmi_major(), got.ipmi_minor()), (1, 5));
    assert!(got.provides_sdrs());
}

#[test]
fn long_request_reaches_the_bmc_intact() {
    let (sim, mut kcs) = world(ModelConfig::default());
    let data: Vec<u8> = (0..250u8).collect();
    let mut buf = [0u8; 8];
    let r = sim.run(kcs.command(
        &sim,
        &Request::new(netfn::STORAGE_REQUEST, cmd::ADD_SEL_ENTRY).with_data(&data),
        &mut buf,
    ));
    assert!(matches!(
        r,
        Err(Error::Device(ipmi::Fault::Completion { .. }))
    ));
    sim.with_device(|m, _| {
        let (nf, _, c, d) = m.bmc.log.last().unwrap().clone();
        assert_eq!((nf, c), (netfn::STORAGE_REQUEST, cmd::ADD_SEL_ENTRY));
        assert_eq!(d, data);
    });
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
            regsize: 4,
            regshift: 24,
        },
        RegLayout {
            regspacing: 2,
            regsize: 2,
            regshift: 8,
        },
        RegLayout {
            regspacing: 16,
            regsize: 1,
            regshift: 0,
        },
    ] {
        let (sim, mut kcs) = world_with(
            ModelConfig {
                layout,
                ..ModelConfig::default()
            },
            Config::isa_kcs().with_layout(layout),
        );
        assert_eq!(
            bring_up(&sim, &mut kcs),
            ModelConfig::QEMU_DEVICE_ID,
            "{layout:?}"
        );
        sim.with_device(|m, _| assert_eq!(m.bmc.stats.bad_width, 0, "{layout:?}"));
    }
}

#[test]
fn invalid_layout_and_buffers_are_rejected() {
    let bad = RegLayout {
        regspacing: 2,
        regsize: 2,
        regshift: 12,
    };
    let sim = Sim::new(KcsModel::new(ModelConfig::default()), DMA_BASE);
    let r = Interface::kcs(sim.mmio(), Config::isa_kcs().with_layout(bad));
    assert!(matches!(r, Err(Error::Invalid(Invalid::RegLayout(l))) if l == bad));

    let (sim, mut kcs) = world(ModelConfig::default());
    let mut two = [0u8; 2];
    assert_eq!(
        sim.run(kcs.exec(&sim, &[0x18, 0x01], &mut two)),
        Err(Error::Invalid(Invalid::BufferTooSmall { need: 3, have: 2 }))
    );
    let mut buf = [0u8; 8];
    assert_eq!(
        sim.run(kcs.exec(&sim, &[0x18], &mut buf)),
        Err(Error::Invalid(ipmi::Invalid::Refused(
            ipmi::StartError::TooShort
        )))
    );
    let long = [0u8; 273];
    assert_eq!(
        sim.run(kcs.exec(&sim, &long, &mut buf)),
        Err(Error::Invalid(ipmi::Invalid::Refused(
            ipmi::StartError::TooLong
        )))
    );
    // Nothing reached the device.
    assert!(
        sim.trace()
            .iter()
            .all(|a| !matches!(a, sim::Access::Write { .. }))
    );
}

/// A response longer than the caller's buffer comes back cut, with
/// `IPMI_ERR_MSG_TRUNCATED` in the completion byte (`get_kcs_result`).
#[test]
fn short_buffer_truncates() {
    let (sim, mut kcs) = world(ModelConfig::default());
    let mut out = [0u8; 5];
    let n = sim.run(kcs.exec(&sim, &[0x18, 0x01], &mut out)).unwrap();
    assert_eq!(n, 5);
    assert_eq!(out[..3], [0x1c, 0x01, CompletionCode::MSG_TRUNCATED.0]);
}

#[test]
fn attention_is_reported_when_idle() {
    let (sim, mut kcs) = world(ModelConfig {
        attention: true,
        ..ModelConfig::default()
    });
    assert_eq!(kcs.step(sim.now()), SmResult::Attn);
    sim.with_device(|m, _| m.set_attention(false));
    assert_eq!(kcs.step(sim.now()), SmResult::Idle);
    // Attention does not get in the way of a transaction.
    sim.with_device(|m, _| m.set_attention(true));
    assert_eq!(bring_up(&sim, &mut kcs), ModelConfig::QEMU_DEVICE_ID);
}

/// The state machine on its own, driven by a caller's loop (an interrupt
/// handler or a kernel's timer), as `smi_event_handler` drives it.
#[test]
fn callers_own_loop() {
    let (sim, mut kcs) = world(ModelConfig::default());
    kcs.sm_mut().start(&[0x18, 0x01]).unwrap();
    let mut steps = 0;
    loop {
        sim.tick();
        match kcs.step(sim.now()) {
            SmResult::TransactionComplete => break,
            r @ (SmResult::CallWithoutDelay
            | SmResult::CallWithDelay
            | SmResult::CallWithTickDelay) => {
                if let Some(d) = kcs.config().timeouts.delay(r) {
                    sim.advance(d);
                }
            }
            r => panic!("{r:?}"),
        }
        steps += 1;
        assert!(steps < 10_000);
    }
    let mut out = [0u8; 32];
    let n = kcs.sm_mut().take_result(&mut out);
    assert_eq!(n, 3 + 11);
    assert_eq!(out[..3], [0x1c, 0x01, 0x00]);
    assert_eq!(kcs.sm().state(), KcsState::Idle);
}

/// `init_data` in the middle of a write: the next transaction starts with
/// `WRITE_START`, which resets the BMC side too.
#[test]
fn reset_mid_transaction_then_continue() {
    let (sim, mut kcs) = world(ModelConfig::default());
    kcs.sm_mut().start(&[0x18, 0x04, 1, 2, 3]).unwrap();
    for _ in 0..3 {
        sim.tick();
        kcs.step(sim.now());
        sim.advance(us(100));
    }
    assert!(!kcs.sm().is_idle());
    kcs.reset();
    assert!(kcs.sm().is_idle());
    assert_eq!(bring_up(&sim, &mut kcs), ModelConfig::QEMU_DEVICE_ID);
}

#[test]
fn transaction_bound_is_linux_sum() {
    let c = Config::isa_kcs();
    // KCS: 3 rounds of (5 + 5 + 2) s = 36 s; BT: 5 * 4 + 6 = 26 s; + 5 s slack.
    assert_eq!(c.transaction_bound(), ms(41_000));
}
