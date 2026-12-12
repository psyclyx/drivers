//! Bring-up against the model: ownership, chip id, subsystem reset, the
//! WFDMA programmed and enabled, the ROM patch and RAM code downloaded
//! byte for byte, the firmware running, the command channel answering,
//! and an rx/tx echo; then stop.

mod common;

use common::*;
use mt76::Inbound;
use mt76::ctrl::State;
use mt76::regs::{self, GloCfg, int};
use mt76::wire::fw::{self, Patch, Ram};
use mt76::wire::mcu::{Cmd, eid};
use mt76_model::ModelConfig;
use probe::query;
use sim::{Device, Width};

#[test]
fn start_downloads_both_images_and_runs() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    assert_eq!(w.ctrl.state(), State::Running);
    let d = *w.ctrl.detected();
    assert_eq!(d.chip.name, "mt7921");
    assert_eq!(d.rev, 0x7961_0000);
    let p = d.patch.expect("patch downloaded");
    assert_eq!(p.hw_sw_ver, 0x8a10_8a10);
    assert_eq!(&d.ram.unwrap().fw_ver, b"____000000");

    // Every download arrived whole, in order, with Linux's mode words.
    let patch = Patch::parse(&w.fw.0, true).unwrap();
    let ram = Ram::parse(&w.fw.1, true, false).unwrap();
    let want: Vec<(u32, Vec<u8>, u32)> = patch
        .downloads()
        .map(|d| (d.addr, w.fw.0[d.data.clone()].to_vec(), d.mode))
        .chain(
            ram.downloads()
                .map(|d| (d.addr, w.fw.1[d.data.clone()].to_vec(), d.mode)),
        )
        .collect();
    let log = w.sim.with_device(|m, _| m.log().clone());
    assert_eq!(log.downloads.len(), 4);
    assert_eq!(log.downloads, want);
    assert_eq!(log.stray_scatter, 0);
    // FW_START_REQ: the override region's address.
    assert_eq!(log.started, Some((fw::start::OVERRIDE, 0x30_0000)));
    // The patch's AES section and the plain one.
    assert_eq!(log.downloads[0].2, fw::dl_mode::NEED_RSP);
    assert_eq!(
        log.downloads[1].2 & fw::dl_mode::ENCRYPT,
        fw::dl_mode::ENCRYPT
    );
    // Commands: NIC_POWER_CTRL, sem get, (start, scatter..)x2, finish,
    // sem release, (target, ..)x2, FW_START; scatter is not a command.
    let ids: Vec<u16> = log.commands.iter().map(|c| c.0).collect();
    assert_eq!(ids, [0x04, 0x10, 0x05, 0x05, 0x07, 0x10, 0x01, 0x01, 0x02]);
    // Sequence numbers never zero.
    assert!(log.commands.iter().all(|c| (1..=15).contains(&c.2)));
    assert!(w.sim.with_device(|m, cx| m.running(cx.now())));

    // The WFDMA is on with Linux's configuration.
    let t = w.sim.trace();
    let glo = query::writes(&t, regs::MT_WFDMA0_GLO_CFG.offset);
    let last = GloCfg(glo.last().unwrap().1 as u32);
    assert!(last.is_set(GloCfg::TX_DMA_EN) && last.is_set(GloCfg::RX_DMA_EN));
    assert_eq!(last.0 & GloCfg::ENABLE_CONFIG.0, GloCfg::ENABLE_CONFIG.0);
    assert_eq!(
        query::writes(&t, regs::MT_WFDMA0_HOST_INT_ENA.offset)
            .last()
            .map(|w| w.1),
        Some(u64::from(mt76::chip::MT7921.irq.all()))
    );
    // Lifecycle events in order.
    let ev = w.sim.events();
    assert!(ev.iter().any(|e| e.contains("New -> Owned")), "{ev:?}");
    assert!(
        ev.iter().any(|e| e.contains("DmaReady -> Running")),
        "{ev:?}"
    );
}

#[test]
fn a_preloaded_patch_is_not_downloaded_again() {
    let mut w = world(ModelConfig {
        patch_preloaded: true,
        ..ModelConfig::default()
    });
    bring_up(&mut w);
    assert_eq!(w.ctrl.detected().patch, None);
    let log = w.sim.with_device(|m, _| m.log().clone());
    // NIC_POWER_CTRL, the semaphore (IS_DL), then the RAM code only.
    let ids: Vec<u16> = log.commands.iter().map(|c| c.0).collect();
    assert_eq!(ids, [0x04, 0x10, 0x01, 0x01, 0x02]);
}

#[test]
fn reg_read_through_the_firmware() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    let mut req = [0u8; 8];
    req[..4].copy_from_slice(&0x1234_0000u32.to_le_bytes());
    let mut seen = 0;
    let (v, len) = w
        .sim
        .run(w.ctrl.mcu(&w.sim, Cmd::REG_READ, &req, &mut |_| seen += 1))
        .unwrap();
    assert_eq!(v, 0x1234_0000 ^ 0x5a5a_5a5a);
    assert_eq!(len, 36 + 8);
    assert_eq!(
        &w.ctrl.last_event(len)[36..40],
        &0x1234_0000u32.to_le_bytes()
    );
    assert_eq!(seen, 0);
}

#[test]
fn unsolicited_events_reach_deliver_while_waiting() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    w.sim
        .with_device(|m, cx| m.unsolicited(cx, eid::SCAN_DONE, b"scan"));
    let mut got = Vec::new();
    w.sim
        .run(w.ctrl.mcu(&w.sim, Cmd::uni(0x07), &[0; 8], &mut |ib| {
            if let Inbound::Unsolicited { rxd, event } = ib {
                got.push((rxd.eid, event[36..].to_vec()));
            }
        }))
        .unwrap();
    assert_eq!(got, [(eid::SCAN_DONE, b"scan".to_vec())]);
}

#[test]
fn sync_submit_and_poll() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    let p = w
        .ctrl
        .submit_mcu(&w.sim, Cmd::THERMAL_CTRL, &[0; 8], true)
        .unwrap();
    assert_eq!(w.ctrl.pending(), Some(p));
    assert!(
        w.ctrl.poll_mcu(&w.sim).is_none(),
        "nothing before the latency"
    );
    // A second waiting command while one is pending is refused.
    assert!(
        w.ctrl
            .submit_mcu(&w.sim, Cmd::REG_READ, &[0; 8], true)
            .is_err()
    );
    w.sim.advance(core::time::Duration::from_micros(100));
    match w.ctrl.poll_mcu(&w.sim) {
        Some(Inbound::Response { cmd, rxd, .. }) => {
            assert_eq!(cmd, Cmd::THERMAL_CTRL);
            assert_eq!(rxd.seq, p.seq);
            assert_eq!(rxd.eid, eid::EXT);
        }
        other => panic!("{other:?}"),
    }
    assert_eq!(w.ctrl.pending(), None);
}

#[test]
fn a_stale_answer_is_skipped() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    w.sim
        .with_device(|m, _| m.inject(mt76_model::Fault::WrongSeqFirst));
    let mut strays = 0;
    w.sim
        .run(w.ctrl.mcu(&w.sim, Cmd::THERMAL_CTRL, &[0; 8], &mut |ib| {
            if matches!(ib, Inbound::Stray { .. }) {
                strays += 1;
            }
        }))
        .unwrap();
    assert_eq!(strays, 1);
}

#[test]
fn data_echo_round_trip() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    let hdr = [0xabu8; 40];
    let payload: Vec<u8> = (0..1400u32).map(|i| i as u8).collect();
    let (_bufs, segs) = w.frame(&[&hdr, &payload]);
    let tok = w.tx.push(&segs).unwrap();
    w.tx.kick(&w.sim);
    w.sim.advance(core::time::Duration::from_micros(100));
    let r = w.tx.reclaim().unwrap();
    assert!(r.covers(tok.last));
    let f = w.rx.take(&w.sim).expect("echoed frame");
    assert!(!f.done.more && !f.done.drop);
    assert_eq!(f.done.len, 1440);
    let got = w.rx_bytes(f.slot.0, 1440);
    assert_eq!(&got[..40], &hdr);
    assert_eq!(&got[40..], &payload[..]);
    // Interrupt status names the data rings.
    let irq = w.ctrl.irq_handle().take_irq();
    let work = w.ctrl.on_irq(irq);
    assert!(work.rx_data && work.tx_done && !work.gone);
}

#[test]
fn a_frame_longer_than_a_buffer_spans_descriptors() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    let big = vec![7u8; 3000];
    let (_b, segs) = w.frame(&[&big]);
    w.tx.push(&segs).unwrap();
    w.tx.kick(&w.sim);
    w.sim.advance(core::time::Duration::from_micros(100));
    let a = w.rx.take(&w.sim).unwrap();
    let b = w.rx.take(&w.sim).unwrap();
    assert!(a.done.more && !b.done.more);
    assert_eq!(a.done.len + b.done.len, 3000);
}

#[test]
fn interrupts_mask_ack_and_rearm() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    let h = w.ctrl.irq_handle();
    let _ = h.take_irq();
    h.rearm();
    w.sim
        .with_device(|m, cx| m.unsolicited(cx, eid::DBG_MSG, b"hi"));
    w.sim.advance(core::time::Duration::from_micros(100));
    assert!(w.sim.irq_asserted());
    let irq = h.take_irq();
    assert!(!w.sim.irq_asserted(), "masked until rearmed");
    let work = w.ctrl.on_irq(irq);
    assert!(work.rx_events);
    assert!(matches!(
        w.ctrl.poll_mcu(&w.sim),
        Some(Inbound::Unsolicited { .. })
    ));
    h.rearm();
    assert!(!w.sim.irq_asserted(), "acknowledged");
    // MT_MCU_CMD: WAKE_RX_PCIE asks for the data ring.
    w.sim.with_device(|m, _| m.mcu_cmd(1));
    let work = w.ctrl.on_irq(h.take_irq());
    assert!(work.rx_data);
    assert_eq!(work.fault, None);
    assert_eq!(irq.status & int::RX_DONE_4, int::RX_DONE_4);
}

#[test]
fn stop_then_start_again() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    w.sim
        .run(w.ctrl.stop(&w.sim, &mut w.tx, &mut w.rx, None))
        .unwrap();
    assert_eq!(w.ctrl.state(), State::Stopped);
    let glo = w
        .sim
        .with_device(|m, cx| m.mmio_read(cx, regs::MT_WFDMA0_GLO_CFG.offset, Width::W32));
    assert_eq!(glo & 0b101, 0, "engines off");
    bring_up(&mut w);
    assert_eq!(w.ctrl.state(), State::Running);
}

#[test]
fn mt7902_uses_its_layout() {
    let mut w = world(ModelConfig {
        device_id: 0x7902,
        chip_id: 0x7902,
        ..ModelConfig::default()
    });
    bring_up(&mut w);
    assert_eq!(w.ctrl.detected().chip.name, "mt7902");
    let t = w.sim.trace();
    // Commands went to ring 15, events stayed on ring 0.
    assert!(query::count_writes(&t, regs::tx_ring(15).cpu_idx.offset) > 0);
    assert_eq!(query::count_writes(&t, regs::tx_ring(17).cpu_idx.offset), 0);
}

#[test]
fn an_mt7920_behind_an_mt7961_id() {
    let mut w = world(ModelConfig {
        hw_bound: 1 << 7,
        ..ModelConfig::default()
    });
    bring_up(&mut w);
    assert_eq!(w.ctrl.detected().chip.name, "mt7920");
}
