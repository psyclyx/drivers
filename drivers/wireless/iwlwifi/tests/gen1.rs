//! The transport before 22000 against the model: 7000 (MSI, single-queue
//! RX, `CSR_RESET` release), 8000 (the secure-boot handshake, a section
//! in two service-channel chunks) and 9000 (MSI-X, host-configured RFH,
//! paging) brought up to alive, the command channel with narrow and wide
//! headers, hardware TX queues enabled through `SCD_QUEUE_CFG` with frames
//! echoed and reclaimed, stop and restart, and the model refusing a
//! firmware the ROM does not expect.

mod common;

use common::*;
use hw::{DmaBuffer, Segment};
use iwlwifi::ctrl::{Inbound, State};
use iwlwifi::family::{Boot, RxFormat};
use iwlwifi::irq::{Ict, IntMode};
use iwlwifi::regs::{
    CSR_RESET, FH_RSCSR_CHNL0_WPTR, FH_TCSR_CHNL_TX_CONFIG_REG, FH_UCODE_LOAD_STATUS,
    HBUS_TARG_PRPH_WDAT, RFH_Q0_FRBDCB_WIDX_TRG,
};
use iwlwifi::wire::cmd::{CmdId, group, op};
use iwlwifi::{Error, Family, Invalid, UcodeType, Wait};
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
        assert_eq!(d.stats().violations, Vec::<&str>::new());
    });
    w
}

#[test]
fn ac7260_loads_sections_and_releases_the_cpu() {
    let w = boots(ModelConfig::ac7260());
    assert_eq!(w.ctrl.info().family, Family::F7000);
    assert_eq!(w.ctrl.info().boot, Boot::SectionLoad);
    assert_eq!(w.ctrl.config().int_mode, IntMode::Msi);
    let t = w.sim.trace();
    // Three sections, one chunk each, then CSR_RESET = 0.
    w.sim.with_device(|d, _| assert_eq!(d.stats().chunks, 3));
    let enables: Vec<_> = trace::writes(&t, FH_TCSR_CHNL_TX_CONFIG_REG.offset + 9 * 0x20)
        .into_iter()
        .filter(|(_, v)| *v != 0)
        .collect();
    assert_eq!(enables.len(), 3);
    let release = trace::find_write(&t, CSR_RESET.offset, |v| v == 0).expect("CPU released");
    let last_chunk =
        trace::find_write(&t, FH_TCSR_CHNL_TX_CONFIG_REG.offset + 9 * 0x20, |v| v != 0).unwrap();
    assert!(last_chunk < release);
    // No secure handshake on a 7000.
    assert!(trace::find_write(&t, FH_UCODE_LOAD_STATUS.offset, |_| true).is_none());
    // The single RX queue was stocked before the load through the FH.
    assert_eq!(w.ctrl.rx_queue().format(), RxFormat::Legacy);
    assert_eq!(w.ctrl.rx_queue().posted(), u32::from(RBS));
    assert!(trace::find_write(&t, FH_RSCSR_CHNL0_WPTR.offset, |v| v == 56).is_some());
    assert!(w.ctrl.detected().scd_base.is_some());
}

#[test]
fn ac8260_secure_boot_handshake() {
    let w = boots(ModelConfig::ac8260());
    assert_eq!(w.ctrl.info().boot, Boot::SecureSectionLoad);
    let t = w.sim.trace();
    // The 140 000-byte section goes in two chunks: 5 in all.
    w.sim.with_device(|d, _| assert_eq!(d.stats().chunks, 5));
    let status: Vec<u64> = trace::writes(&t, FH_UCODE_LOAD_STATUS.offset)
        .into_iter()
        .map(|(_, v)| v)
        .collect();
    assert_eq!(status, [0x1, 0x3, 0x7, 0xFFFF, 0x1_FFFF, 0xFFFF_FFFF]);
    // RELEASE_CPU_RESET before the first chunk.
    let release = trace::find_write(&t, HBUS_TARG_PRPH_WDAT.offset, |v| v == 1 << 24).unwrap();
    let first =
        trace::find_write(&t, FH_TCSR_CHNL_TX_CONFIG_REG.offset + 9 * 0x20, |v| v != 0).unwrap();
    assert!(release < first);
}

#[test]
fn ac9260_boots_with_paging_and_msix() {
    let w = boots(ModelConfig::ac9260());
    assert_eq!(w.ctrl.info().family, Family::F9000);
    assert_eq!(w.ctrl.config().int_mode, IntMode::MsiX);
    w.sim.with_device(|d, _| {
        // 9 pages: a full 8-page block and a 1-page block.
        assert_eq!(d.stats().paging_blocks, Some(2));
        assert_eq!(d.stats().chunks, 4);
    });
    // The RFH the host configured: 512 entries, written index 56.
    let t = w.sim.trace();
    assert!(trace::find_write(&t, RFH_Q0_FRBDCB_WIDX_TRG.offset, |v| v == 56).is_some());
    let need = w
        .ctrl
        .fw_dram_bytes(&parsed_for(&w.fw, true), UcodeType::Regular)
        .unwrap();
    // CSS block + two 32 KiB blocks + one 8 KiB bounce buffer.
    assert_eq!(need, 4096 + 2 * 32768 + 8192);
}

fn parsed_for(fw: &Firmware, gen1: bool) -> iwlwifi::FwFile<'_> {
    iwlwifi::FwFile::parse(&fw.file, !gen1).expect("parses")
}

#[test]
fn commands_with_narrow_and_wide_headers() {
    for m in [
        ModelConfig::ac7260(),
        ModelConfig::ac8260(),
        ModelConfig::ac9260(),
    ] {
        let mut w = boots(m);
        let window = w.ctrl.cmd_queue().window();
        for i in 0..(2 * window + 3) {
            let payload: Vec<u8> = (0..=((i % 40) as u8)).collect();
            let mut resp = [0u8; 64];
            let r = w
                .sim
                .run(w.ctrl.send_cmd(
                    &w.sim,
                    CmdId::legacy(op::ECHO_CMD),
                    &payload,
                    &mut resp,
                    nothing_else,
                ))
                .expect("echo");
            assert_eq!(&resp[..r.len], &payload[..]);
        }
        // A wide command (group 2): a 4-byte status back.
        let mut resp = [0u8; 8];
        let r = w
            .sim
            .run(w.ctrl.send_cmd(
                &w.sim,
                CmdId::wide(group::SYSTEM, 0x30),
                &[1, 2, 3, 4, 5, 6, 7, 8],
                &mut resp,
                nothing_else,
            ))
            .expect("wide command");
        assert_eq!(r.len, 4);
        w.sim.with_device(|d, _| {
            let c = d.stats().commands.last().unwrap();
            assert_eq!(c, &(group::SYSTEM, 0x30, vec![1, 2, 3, 4, 5, 6, 7, 8]));
            assert_eq!(d.stats().violations, Vec::<&str>::new());
        });
        // Gen1 pointers wrap at 256, the TFD ring is indexed by them (the
        // 9000 also sent its paging command).
        let sent = w.sim.with_device(|d, _| d.stats().commands.len() as u32);
        assert!(sent >= 2 * window + 4);
        assert_eq!(w.ctrl.cmd_queue().pointers().write(), sent % 256);
    }
}

/// Frames on a hardware queue: TX command (56 bytes + a 24-byte header),
/// payload segment; the model checks the byte counts and the scratch
/// pointer, echoes the frame and answers with the SSN to reclaim to.
fn frames_round_trip(model: ModelConfig, ssn: u16) {
    let mut w = boots(model);
    let (mut q, start) = txq_gen1(&mut w, 5, 1, ssn);
    assert_eq!(q.qid(), Some(5));
    w.sim
        .with_device(|d, _| assert_eq!(d.stats().scd_queues, [5]));
    let mut frame = w.sim.alloc(1500, 64);
    let body: Vec<u8> = (0..1500u32).map(|i| (i * 3) as u8).collect();
    frame.write_bytes(0, &body);
    frame.sync_for_device(0, 1500);
    let mut tx_cmd = [0u8; 80];
    tx_cmd[..2].copy_from_slice(&1524u16.to_le_bytes());
    tx_cmd[16] = 1; // sta_id
    let frames = 70;
    let mut echoed = 0;
    let mut sent = 0;
    while sent < frames {
        let s = q.transmit(
            &w.sim,
            &tx_cmd,
            1524,
            &[Segment::new(frame.bus_addr(), 1500)],
        );
        match s {
            Ok(_) => sent += 1,
            Err(e) => panic!("transmit: {e:?}"),
        }
        let mut ssn_now = None;
        w.ctrl
            .poll(&w.sim, |ib| match header(&ib).opcode {
                op::TX_CMD => {
                    assert!(matches!(ib, Inbound::Notification(_)));
                    let p = payload(&ib);
                    ssn_now = Some(u16::from_le_bytes([p[44], p[45]]) & 0xfff);
                }
                op::REPLY_RX_MPDU_CMD => {
                    assert_eq!(payload(&ib), body);
                    echoed += 1;
                }
                o => panic!("unexpected opcode {o:#x}"),
            })
            .unwrap();
        if let Some(s) = ssn_now {
            assert!(q.reclaim(&w.sim, s).is_some());
        }
    }
    assert_eq!(echoed, frames);
    assert_eq!(q.in_flight(), 0);
    assert_eq!(q.state().write, u32::from(start + frames as u16) & 0xff);
    w.sim.with_device(|d, _| {
        assert_eq!(d.stats().frames.len(), frames);
        assert_eq!(d.stats().violations, Vec::<&str>::new());
    });
}

#[test]
fn hardware_queue_frames_echo_and_reclaim() {
    frames_round_trip(ModelConfig::ac7260(), 0);
    frames_round_trip(ModelConfig::ac8260(), 0x10);
    frames_round_trip(ModelConfig::ac9260(), 0xf0);
}

/// 7000/8000: a start 0x40 on from the write pointer would stick the
/// scheduler; the queue starts one later and the firmware is told so.
#[test]
fn scd_bug_moves_the_start() {
    let mut w = boots(ModelConfig::ac8260());
    let (q, ssn) = txq_gen1(&mut w, 3, 2, 0x40);
    assert_eq!(ssn, 0x41);
    assert_eq!(q.state().write, 0x41);
    w.sim.with_device(|d, _| {
        let c = d.stats().commands.last().unwrap();
        assert_eq!(c.1, op::SCD_QUEUE_CFG);
        assert_eq!(u16::from_le_bytes([c.2[8], c.2[9]]), 0x41);
    });
    let mut w = boots(ModelConfig::ac9260());
    assert_eq!(txq_gen1(&mut w, 3, 2, 0x40).1, 0x40);
}

#[test]
fn enable_txq_refuses_reserved_queues_and_foreign_tables() {
    let mut w = boots(ModelConfig::ac9260());
    let mac = w.ctrl.config().mac;
    let mut q = iwlwifi::queue::txq::TxQueue::new(
        w.ctrl.mmio_handle(),
        w.sim.alloc(Txq::tfd_bytes(mac, 256), 4096),
        w.sim.alloc(256 * 256, 4096),
        w.sim.alloc(640, 1024),
        256,
        mac,
    )
    .unwrap();
    let cfg = iwlwifi::wire::txq::ScdTxqCfg {
        sta_id: 0,
        tid: 0,
        scd_queue: 4,
        action: 1,
        aggregate: false,
        tx_fifo: 1,
        window: 64,
        ssn: 0,
    };
    // Its byte-count table is not queue 4's region.
    let r = w
        .sim
        .run(w.ctrl.enable_txq(&w.sim, &mut q, cfg, nothing_else));
    assert_eq!(r, Err(Error::Invalid(Invalid::TxQueue(4))));
    let r = w.sim.run(w.ctrl.enable_txq(
        &w.sim,
        &mut q,
        iwlwifi::wire::txq::ScdTxqCfg {
            scd_queue: 0,
            ..cfg
        },
        nothing_else,
    ));
    assert_eq!(r, Err(Error::Invalid(Invalid::TxQueue(0))));
}

#[test]
fn stop_and_restart() {
    for m in [ModelConfig::ac7260(), ModelConfig::ac9260()] {
        let mut w = boots(m);
        w.sim.run(w.ctrl.stop_device(&w.sim)).expect("stop");
        assert_eq!(w.ctrl.state(), State::Stopped);
        w.sim.with_device(|d, _| {
            // No reset handshake before 22000.
            assert_eq!(d.stats().handshakes, 0);
            assert!(d.stats().resets >= 2);
        });
        let World {
            sim,
            ctrl,
            fw,
            dram,
            ..
        } = &mut w;
        let file = ctrl.parse_firmware(&fw.file).unwrap();
        let a = sim
            .run(ctrl.start_fw(&*sim, &file, UcodeType::Regular, dram, nothing_else))
            .expect("restart");
        assert!(a.is_ok());
        sim.with_device(|d, _| {
            assert_eq!(d.stats().boots, 2);
            assert_eq!(d.stats().violations, Vec::<&str>::new());
        });
        let mut resp = [0u8; 4];
        sim.run(ctrl.send_cmd(
            &*sim,
            CmdId::legacy(op::ECHO_CMD),
            &[1, 2, 3, 4],
            &mut resp,
            nothing_else,
        ))
        .expect("echo after restart");
    }
}

#[test]
fn msi_with_the_ict_table() {
    let mut w = boots(ModelConfig::ac7260());
    let irq = w.ctrl.irq_handle();
    let mut ict = Ict::new(w.sim.alloc(4096, 4096)).unwrap();
    ict.reset();
    w.ctrl.enable_ict(&w.sim, ict.bus_addr());
    w.sim
        .with_device(|d, cx| d.notify(cx, 0xf7, group::LEGACY, b"hello"));
    assert!(w.sim.irq_asserted());
    let i = irq.take_irq_ict(&mut ict, &w.sim);
    assert!(i.rx(0));
    let a = w.ctrl.on_irq(&w.sim, i);
    assert!(a.poll_rx);
    let mut got = Vec::new();
    w.ctrl.poll(&w.sim, |ib| got.push(payload(&ib))).unwrap();
    assert_eq!(got, [b"hello".to_vec()]);
}

#[test]
fn the_rom_refuses_a_different_image() {
    for m in [ModelConfig::ac7260(), ModelConfig::ac8260()] {
        let fw = firmware_of(&m);
        let mut other = fw.clone();
        other.file[300] ^= 0xff;
        let mut w = world_with(m.clone().expecting(&fw), config_for(&m), other);
        let World {
            sim,
            ctrl,
            fw,
            dram,
            ..
        } = &mut w;
        let sim = &*sim;
        sim.run(ctrl.start_hw(sim)).unwrap();
        let file = ctrl.parse_firmware(&fw.file).unwrap();
        let r = sim.run(ctrl.start_fw(sim, &file, UcodeType::Regular, dram, nothing_else));
        assert!(
            matches!(
                r,
                Err(Error::Timeout {
                    waiting_for: Wait::Alive,
                    ..
                })
            ),
            "{r:?}"
        );
        sim.with_device(|d, _| {
            assert_eq!(d.stats().boot_error, Some("section contents differ"));
            assert_eq!(d.stats().boots, 0);
        });
    }
}

#[test]
fn start_fw_needs_the_byte_count_tables() {
    let fw = firmware_of(&ModelConfig::ac9260());
    let m = ModelConfig::ac9260().expecting(&fw);
    let cfg = config_for(&m);
    let pci = iwlwifi_model::pci_config(&m);
    let sim = sim::Sim::new(iwlwifi_model::IwlModel::new(m), sim::DMA_BASE);
    let (cmdq, rxq, boot) = parts(&sim, &cfg);
    let mut ctrl = iwlwifi::Controller::new(sim.mmio(), cmdq, rxq, boot, cfg).unwrap();
    ctrl.init_pci(&pci);
    let mut dram = sim.alloc(256 * 1024, 4096);
    sim.run(ctrl.start_hw(&sim)).unwrap();
    let file = ctrl.parse_firmware(&fw.file).unwrap();
    let r = sim.run(ctrl.start_fw(&sim, &file, UcodeType::Regular, &mut dram, nothing_else));
    assert_eq!(r, Err(Error::Invalid(Invalid::NoByteCountTables)));
    assert_eq!(
        ctrl.set_byte_count_tables(hw::BusAddr(0x1_0000_0400 + 0x200)),
        Err(Error::Invalid(Invalid::BufferMisaligned { align: 1024 }))
    );
    assert_eq!(
        ctrl.set_byte_count_tables(hw::BusAddr(1 << 36)),
        Err(Error::Invalid(Invalid::AddressBits {
            addr: 1 << 36,
            bits: 36
        }))
    );
}

#[test]
fn firmware_assert_dump_and_software_reset() {
    for m in [ModelConfig::ac7260(), ModelConfig::ac9260()] {
        let mut w = boots(m);
        let irq = w.ctrl.irq_handle();
        w.sim.with_device(|d, cx| {
            d.inject(
                cx,
                iwlwifi_model::Fault::Assert {
                    lmac: 0x35,
                    umac: 0x2000_0071,
                },
            );
        });
        let i = irq.take_irq();
        let a = w.ctrl.on_irq(&w.sim, i);
        assert_eq!(a.fw_error, Some(iwlwifi::FwError::SwError));
        let dump = w.sim.run(w.ctrl.read_error_dump(&w.sim)).expect("dump");
        assert_eq!(dump.lmac[0].unwrap().error_id, 0x35);
        assert_eq!(dump.umac.unwrap().error_id, 0x2000_0071);
        // 7000 has no ROM status registers to dump; 9000 does.
        assert_eq!(dump.iml.is_some(), w.ctrl.info().family == Family::F9000);
        assert_eq!(
            w.ctrl.escalation(hw::Instant::ZERO + hw::time::s(1), false),
            iwlwifi::Escalation::SwReset
        );
        w.sim.run(w.ctrl.stop_device(&w.sim)).expect("stop");
        let World {
            sim,
            ctrl,
            fw,
            dram,
            ..
        } = &mut w;
        let file = ctrl.parse_firmware(&fw.file).unwrap();
        sim.run(ctrl.start_fw(&*sim, &file, UcodeType::Regular, dram, nothing_else))
            .expect("restart after assert");
        assert_eq!(ctrl.state(), State::Running);
    }
}

/// Before 9000 the NMI goes through `DEVICE_SET_NMI_REG`, with access
/// held for a millisecond first.
#[test]
fn forced_nmi_before_9000() {
    let mut w = boots(ModelConfig::ac8260());
    let t0 = w.sim.now();
    w.sim.run(w.ctrl.sync_nmi(&w.sim)).expect("nmi");
    assert!(w.sim.now() - t0 >= hw::time::ms(1));
    assert_eq!(w.ctrl.state(), State::Failed);
    w.sim.with_device(|d, _| assert_eq!(d.stats().nmis, 1));
}
