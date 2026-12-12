//! The MT7915 family against the model: MT7915 (two WFDMA engines) and
//! MT7916 (one) brought up through the ROM patch, the WM and the WA
//! images; commands routed to WA once the firmware runs; the second PCIe
//! function; the SER handshake; a watchdog's full restart; stop and start
//! again; and the sequences the chip refuses.

mod common;

use core::time::Duration;

use common::*;
use hw::Window;
use mt76::ctrl::{Escalation, State};
use mt76::regs::{self, ap, ap_chip};
use mt76::wire::fw::{self, Patch, Ram};
use mt76::wire::mcu::Cmd;
use mt76::{Error, Fault, Wait};
use mt76_model::{Fault as Inject, HIF2_BAR, ModelConfig};
use probe::query;

fn waited(e: &Error) -> Option<Wait> {
    match e {
        Error::Timeout { waiting_for, .. } => Some(*waiting_for),
        _ => None,
    }
}

fn rejected(w: &World) -> Vec<&'static str> {
    w.sim.with_device(|m, _| m.log().rejected.clone())
}

#[test]
fn mt7915_boots_wm_and_wa_on_two_engines() {
    let mut w = world(ModelConfig::mt7915());
    bring_up(&mut w);
    assert_eq!(w.ctrl.state(), State::Running);
    let d = *w.ctrl.detected();
    assert_eq!(d.chip.name, "mt7915");
    assert_eq!(d.rev, 0x7915_0000);
    assert!(d.dbdc, "MT_HW_BOUND bit 5");
    assert_eq!(&d.wa.unwrap().fw_ver, b"WA_0000001");
    assert_eq!(rejected(&w), [] as [&str; 0]);

    // Every download whole and in order: the patch (plain: not connac2),
    // the WM regions, then the WA regions with DL_MODE_WORKING_PDA_CR4.
    let patch = Patch::parse(&w.fw.0, false).unwrap();
    let ram = Ram::parse(&w.fw.1, false, false).unwrap();
    let wa = Ram::parse(&w.wa, false, true).unwrap();
    let want: Vec<(u32, Vec<u8>, u32)> = patch
        .downloads()
        .map(|d| (d.addr, w.fw.0[d.data.clone()].to_vec(), d.mode))
        .chain(
            ram.downloads()
                .map(|d| (d.addr, w.fw.1[d.data.clone()].to_vec(), d.mode)),
        )
        .chain(
            wa.downloads()
                .map(|d| (d.addr, w.wa[d.data.clone()].to_vec(), d.mode)),
        )
        .collect();
    let log = w.sim.with_device(|m, _| m.log().clone());
    assert_eq!(log.downloads, want);
    assert!(
        log.downloads[4..]
            .iter()
            .all(|d| d.2 & fw::dl_mode::WORKING_PDA_CR4 != 0)
    );
    assert_eq!(log.stray_scatter, 0);
    assert_eq!(
        log.started_wa,
        Some((
            fw::start::OVERRIDE | fw::start::WORKING_PDA_CR4,
            0x0081_0000
        ))
    );
    // mt7915_load_firmware(): semaphore release, restart, semaphore get,
    // PATCH_START (MCU_PATCH_ADDRESS) then TARGET_ADDRESS_LEN (0x900000 is
    // not a patch start on MT7915), finish, release, WM (2) + start, WA
    // (2) + start; all on the WM ring.
    let ids: Vec<u16> = log.commands.iter().map(|c| c.0).collect();
    assert_eq!(
        ids,
        [
            0x10, 0x04, 0x10, 0x05, 0x01, 0x07, 0x10, 0x01, 0x01, 0x02, 0x01, 0x01, 0x02
        ]
    );
    assert!(log.rings.iter().all(|&r| r == 'M'));

    // Both engines run with Linux's mt7915_dma_start() bits.
    let (g0, g1) = w.sim.with_device(|m, _| {
        (
            m.glo_cfg(regs::MT_WFDMA0_BASE).unwrap(),
            m.glo_cfg(0xd5000).unwrap(),
        )
    });
    assert_eq!(g0 & 0b101, 0b101);
    assert_eq!(g1 & 0b101, 0b101);
    // OMIT_RX_INFO_PFET2 on WFDMA0, OMIT_RX_INFO on WFDMA1.
    assert_eq!((g0 >> 21 & 1, g1 >> 27 & 1), (1, 1));
    // Interrupts: MT_INT_MASK_CSR at 0xd7014 with the MCU rings and band 0.
    let t = w.sim.trace();
    assert_eq!(
        query::writes(&t, ap::MT7915_INT_MASK_CSR.offset)
            .last()
            .map(|w| w.1),
        Some(u64::from(mt76::chip::MT7915.irq.all()))
    );
    // The prefetch rows went to WFDMA1's EXT_CTRL.
    assert!(query::count_writes(&t, 0xd5644) > 0);
    // Band 0 is the driver's.
    assert!(!w.sim.with_device(|m, cx| m.band_fw_owned(0, cx.now())));
}

#[test]
fn once_running_commands_go_to_wa() {
    let mut w = world(ModelConfig::mt7915());
    bring_up(&mut w);
    let n = w.sim.with_device(|m, _| m.log().commands.len());
    // A WM-bound command travels on the WA ring; its answer on WM's ring.
    let (v, _) = w
        .sim
        .run(w.ctrl.mcu(&w.sim, Cmd::THERMAL_CTRL, &[0; 8], &mut |_| {}))
        .unwrap();
    assert_eq!(v, 0);
    // A WA command (MCU_WA_EXT_CMD) answered on the WA event ring.
    w.sim
        .run(
            w.ctrl
                .mcu(&w.sim, Cmd::ext(0x30).wa(), &[0; 4], &mut |_| {}),
        )
        .unwrap();
    let log = w.sim.with_device(|m, _| m.log().clone());
    assert_eq!(&log.rings[n..], ['A', 'A']);
    let t = w.sim.trace();
    let wa_ring = mt76::chip::MT7915.layout.rx_mcu_wa.unwrap().regs();
    assert!(query::count_writes(&t, wa_ring.cpu_idx.offset) > 1);
}

#[test]
fn mt7916_boots_on_one_engine_with_its_wa_ring() {
    let mut w = world(ModelConfig::mt7916());
    bring_up(&mut w);
    assert_eq!(w.ctrl.detected().chip.name, "mt7916");
    assert!(w.ctrl.detected().dbdc);
    assert_eq!(rejected(&w), [] as [&str; 0]);
    let t = w.sim.trace();
    // MT_RXQ_MAIN_WA (ring 2) programmed; MT7916's mask at 0xd4204.
    let main_wa = mt76::chip::MT7916.layout.rx_main_wa.unwrap().regs();
    assert!(query::count_writes(&t, main_wa.desc_base.offset) > 0);
    assert_eq!(
        query::writes(&t, ap::MT7916_INT_MASK_CSR.offset)
            .last()
            .map(|w| w.1),
        Some(u64::from(mt76::chip::MT7916.irq.all()))
    );
    // Data through receive ring 4.
    let (_b, segs) = w.frame(&[&[0x42u8; 300]]);
    w.tx.push(&segs).unwrap();
    w.tx.kick(&w.sim);
    w.sim.advance(Duration::from_micros(100));
    let f = w.rx.take(&w.sim).expect("echo");
    assert_eq!(w.rx_bytes(f.slot.0, 300), vec![0x42u8; 300]);
}

#[test]
fn the_second_function_pairs_and_takes_band_1() {
    let cfg = ModelConfig {
        second_function: true,
        ..ModelConfig::mt7915()
    };
    let mut w = world(cfg);
    let hif2 = Window::new(w.sim.mmio(), HIF2_BAR);
    assert!(w.ctrl.pair_hif2(&hif2, 1).unwrap());
    assert_eq!(w.ctrl.detected().hif2, Some(1));
    bring_up(&mut w);
    assert_eq!(rejected(&w), [] as [&str; 0]);
    let (g0p1, g1p1, pdma_band) = w.sim.with_device(|m, _| {
        (
            m.glo_cfg(0xd8000).unwrap(),
            m.glo_cfg(0xd9000).unwrap(),
            m.chip_reg(ap_chip::MT_WFDMA_HOST_CONFIG),
        )
    });
    assert_eq!(g0p1 & 0b101, 0b101, "PCIe1 copy of WFDMA0 enabled");
    assert_eq!(g1p1 & 0b101, 0b101, "PCIe1 copy of WFDMA1 enabled");
    assert_eq!(pdma_band & ap_chip::MT_WFDMA_HOST_CONFIG_PDMA_BAND, 1);
    assert!(!w.sim.with_device(|m, cx| m.band_fw_owned(1, cx.now())));
    // The interrupt handle masks and reads MT_INT1_*.
    w.sim.clear_trace();
    let _ = w.ctrl.irq_handle().take_irq();
    let t = w.sim.trace();
    assert_eq!(query::count_writes(&t, ap::MT7915_INT1_MASK_CSR.offset), 1);
    // Without a second function, its BAR reads all ones.
    let mut lone = world(ModelConfig::mt7915());
    let none = Window::new(lone.sim.mmio(), HIF2_BAR);
    assert_eq!(lone.ctrl.pair_hif2(&none, 1), Err(Error::Gone));
    // Not on another family.
    let mut c = world(ModelConfig::default());
    let h = Window::new(c.sim.mmio(), HIF2_BAR);
    assert!(matches!(
        c.ctrl.pair_hif2(&h, 1),
        Err(Error::Unsupported(_))
    ));
}

#[test]
fn ser_handshake_recovers_without_a_download() {
    let mut w = world(ModelConfig::mt7915());
    bring_up(&mut w);
    let downloads = w.sim.with_device(|m, _| m.log().downloads.len());
    let h = w.ctrl.irq_handle();
    w.sim.with_device(|m, _| m.ser_trigger());
    let work = w.ctrl.on_irq(h.take_irq());
    let Some(f @ Fault::Ser { mcu_cmd }) = work.fault else {
        panic!("{work:?}");
    };
    let e = Error::Device(f);
    assert_eq!(w.ctrl.escalation(&e), Escalation::Ser { mcu_cmd });
    w.sim
        .run(w.ctrl.ser(&w.sim, &mut w.tx, &mut w.rx, None, mcu_cmd))
        .unwrap();
    assert_eq!(w.ctrl.state(), State::Running);
    let log = w.sim.with_device(|m, _| m.log().clone());
    // DMA_STOPPED, DMA_INIT, RESET_DONE, in order.
    assert_eq!(log.ser_events, [1, 2, 8]);
    assert_eq!(log.rejected, [] as [&str; 0]);
    assert_eq!(log.downloads.len(), downloads);
    assert!(w.sim.with_device(|m, _| m.ser_idle()));
    // Rings re-programmed: post, echo, command.
    w.post_rx();
    let (_b, segs) = w.frame(&[&[7u8; 64]]);
    w.tx.push(&segs).unwrap();
    w.tx.kick(&w.sim);
    w.sim.advance(Duration::from_micros(100));
    assert!(w.rx.take(&w.sim).is_some());
    w.sim
        .run(w.ctrl.mcu(&w.sim, Cmd::THERMAL_CTRL, &[0; 8], &mut |_| {}))
        .unwrap();
    // A report without STOP_DMA is not a partial reset.
    w.sim
        .run(w.ctrl.ser(&w.sim, &mut w.tx, &mut w.rx, None, 1 << 4))
        .unwrap();
}

#[test]
fn a_stuck_ser_step_is_carried_on_from_as_linux_does() {
    let mut w = world(ModelConfig::mt7915());
    bring_up(&mut w);
    w.sim.with_device(|m, _| {
        m.inject(Inject::SerStuck);
        m.ser_trigger();
    });
    let irq = w.ctrl.irq_handle().take_irq();
    w.sim
        .run(w.ctrl.ser(&w.sim, &mut w.tx, &mut w.rx, None, irq.mcu_cmd))
        .unwrap();
    let log = w.sim.with_device(|m, _| m.log().clone());
    // No RESET_DONE: no DMA reset, straight to the host's RESET_DONE.
    assert_eq!(log.ser_events, [1, 8]);
    assert!(
        w.sim.events().iter().any(|e| e.contains("SerStep")),
        "{:?}",
        w.sim.events()
    );
}

#[test]
fn a_watchdog_is_a_full_restart() {
    let mut w = world(ModelConfig::mt7915());
    bring_up(&mut w);
    w.sim.with_device(|m, _| m.watchdog(true));
    let work = w.ctrl.on_irq(w.ctrl.irq_handle().take_irq());
    let e = Error::Device(work.fault.unwrap());
    assert!(matches!(e, Error::Device(Fault::Watchdog { .. })));
    assert_eq!(w.ctrl.escalation(&e), Escalation::FullRestart);
    let fw = mt76::ctrl::Firmware::with_wa(&w.fw.0, &w.fw.1, &w.wa);
    let (ctrl, tx, rx, sim) = (&mut w.ctrl, &mut w.tx, &mut w.rx, &w.sim);
    sim.run(ctrl.recover(sim, tx, rx, None, &fw)).unwrap();
    assert_eq!(w.ctrl.state(), State::Running);
    let log = w.sim.with_device(|m, _| m.log().clone());
    assert_eq!(log.wfsys_resets, 2);
    assert_eq!(log.rejected, [] as [&str; 0]);
    // The watchdogs are back on.
    let t = w.sim.trace();
    let ena: Vec<_> = query::writes(&t, ap::MT_WFDMA0_MCU_HOST_INT_ENA.offset).collect();
    assert_eq!(ena.first().map(|w| w.1 & (3 << 30)), Some(0));
    assert_eq!(ena.last().map(|w| w.1 & (3 << 30)), Some(3 << 30));
    w.post_rx();
    w.sim
        .run(w.ctrl.mcu(&w.sim, Cmd::THERMAL_CTRL, &[0; 8], &mut |_| {}))
        .unwrap();
}

#[test]
fn stop_hands_the_band_back_then_start_again() {
    let mut w = world(ModelConfig::mt7916());
    bring_up(&mut w);
    w.sim
        .run(w.ctrl.stop(&w.sim, &mut w.tx, &mut w.rx, None))
        .unwrap();
    assert_eq!(w.ctrl.state(), State::Stopped);
    assert!(w.sim.with_device(|m, cx| m.band_fw_owned(0, cx.now())));
    assert_eq!(
        w.sim
            .with_device(|m, _| m.glo_cfg(regs::MT_WFDMA0_BASE).unwrap())
            & 0b101,
        0
    );
    // The restart went to WA (MT76_STATE_MCU_RUNNING still held).
    assert_eq!(
        w.sim.with_device(|m, _| m.log().rings.last().copied()),
        Some('A')
    );
    bring_up(&mut w);
    assert_eq!(w.ctrl.state(), State::Running);
    assert_eq!(rejected(&w), [] as [&str; 0]);
}

#[test]
fn the_chip_refuses_wrong_sequences() {
    // A command before band 0 is driver-owned: no answer.
    let mut w = world(ModelConfig::mt7915());
    w.sim.run(w.ctrl.power_on(&w.sim)).unwrap();
    w.sim
        .run(w.ctrl.dma_init(&w.sim, &mut w.tx, &mut w.rx, None))
        .unwrap();
    let e = w
        .sim
        .run(w.ctrl.mcu(&w.sim, Cmd::THERMAL_CTRL, &[0; 8], &mut |_| {}))
        .unwrap_err();
    assert_eq!(waited(&e), Some(Wait::Response(Cmd::THERMAL_CTRL)));
    // Sent twice (`max_retry` 1), refused twice.
    assert_eq!(rejected(&w), ["command while band 0 is firmware-owned"; 2]);

    // A subsystem reset the ROM never comes back from: the firmware never
    // enters its download state.
    let mut w = world(ModelConfig::mt7915());
    w.sim.with_device(|m, _| m.inject(Inject::WfsysStuck));
    let fw = mt76::ctrl::Firmware::with_wa(&w.fw.0, &w.fw.1, &w.wa);
    let e = w
        .sim
        .run(w.ctrl.start(&w.sim, &mut w.tx, &mut w.rx, None, &fw))
        .unwrap_err();
    assert_eq!(waited(&e), Some(Wait::FwState));
    assert!(rejected(&w).contains(&"command before the ROM restarted"));
    assert!(w.sim.events().iter().any(|e| e.contains("RomReset")));
}

#[test]
fn band_ownership_that_never_comes_fails_mcu_init() {
    let mut w = world(ModelConfig::mt7916());
    w.sim.with_device(|m, _| m.inject(Inject::OwnStuck));
    let fw = mt76::ctrl::Firmware::with_wa(&w.fw.0, &w.fw.1, &w.wa);
    let e = w
        .sim
        .run(w.ctrl.start(&w.sim, &mut w.tx, &mut w.rx, None, &fw))
        .unwrap_err();
    assert_eq!(waited(&e), Some(Wait::DriverOwn));
    assert_eq!(w.ctrl.state(), State::Failed);
    assert_eq!(w.ctrl.escalation(&e), Escalation::Reset);
}

#[test]
fn a_wa_download_without_its_mode_is_refused_by_the_chip() {
    // Once WM runs, the chip takes downloads only for WA
    // (`DL_MODE_WORKING_PDA_CR4`): a WM image sent again is refused.
    let mut w = world(ModelConfig::mt7915());
    bring_up(&mut w);
    // mt7915_mcu_parse_response() reads no status for a download
    // request: the driver cannot tell, the chip drops the data.
    let ram = w.fw.1.clone();
    w.sim.run(w.ctrl.load_ram(&w.sim, &ram)).unwrap();
    let log = w.sim.with_device(|m, _| m.log().clone());
    assert!(
        log.rejected
            .iter()
            .all(|r| *r == "WA download without DL_MODE_WORKING_PDA_CR4")
    );
    assert_eq!(log.rejected.len(), 2);
    assert!(log.stray_scatter > 0);
    // The WA image itself is accepted.
    let wa = w.wa.clone();
    w.sim.run(w.ctrl.load_ram_wa(&w.sim, &wa)).unwrap();
}
