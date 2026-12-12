//! MT7925 (connac3) against the model: the 2 MiB BAR's remap with its
//! selector put back, `MT_HW_EMI_CTL_SLPPROT_EN` before the subsystem
//! reset, the MT7925 DMA layout and prefetch, connac3 command descriptors
//! and 44-byte event headers, unified-command answers, a core dump and the
//! reset, stop and start again; and the rows that get it wrong, which the
//! chip refuses.

mod common;

use common::*;
use hw::{PciId, PciKey};
use mt76::chip::{Caps, Chip, MT7925};
use mt76::ctrl::{Config, Escalation, State};
use mt76::regs;
use mt76::remap::{MT7925_REMAP, Remap};
use mt76::wire::fw::{Patch, Ram};
use mt76::wire::mcu::{Cmd, MCU_UNI_EVENT_COREDUMP, Parse};
use mt76::{Error, Fault, Inbound, Wait};
use mt76_model::ModelConfig;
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
fn mt7925_boots_with_connac3_framing() {
    let mut w = world(ModelConfig::mt7925());
    bring_up(&mut w);
    assert_eq!(w.ctrl.state(), State::Running);
    let d = *w.ctrl.detected();
    assert_eq!(d.chip.name, "mt7925");
    assert_eq!(d.rev, 0x7925_0000);
    assert_eq!(rejected(&w), [] as [&str; 0]);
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
    assert_eq!(log.downloads, want);
    let ids: Vec<u16> = log.commands.iter().map(|c| c.0).collect();
    assert_eq!(ids, [0x04, 0x10, 0x05, 0x05, 0x07, 0x10, 0x01, 0x01, 0x02]);
    let t = w.sim.trace();
    // Commands on transmit ring 15, none on 17.
    assert!(query::count_writes(&t, regs::tx_ring(15).cpu_idx.offset) > 0);
    assert_eq!(query::count_writes(&t, regs::tx_ring(17).cpu_idx.offset), 0);
    // mt7925_dma_prefetch_setup(), RST_DRX_PTR, mt7925_wfdma_setup().
    assert_eq!(
        query::writes(&t, regs::MT_WFDMA0_TX_RING_EXT_CTRL.offset + 4 * 15)
            .last()
            .map(|w| w.1),
        Some(u64::from(regs::prefetch(0x500, 0x4)))
    );
    assert!(query::count_writes(&t, regs::MT_WFDMA0_RST_DRX_PTR.offset) > 0);
    assert_eq!(
        query::writes(&t, regs::MT_WFDMA0_INT_RX_PRI.offset)
            .last()
            .map(|w| w.1 & 0x0f00),
        Some(0x0f00)
    );
    // The selector at 0x155024 was used, and put back each time.
    let sel: Vec<_> = query::writes(&t, regs::MT7925_HIF_REMAP_L1.offset).collect();
    assert!(sel.len() >= 2);
    assert_eq!(sel.last().map(|w| w.1), Some(0));
}

#[test]
fn unified_commands_and_events() {
    let mut w = world(ModelConfig::mt7925());
    bring_up(&mut w);
    w.sim.with_device(|m, cx| m.unsolicited(cx, 0x0e, b"scan"));
    let mut news = Vec::new();
    let (v, len) = w
        .sim
        .run(w.ctrl.mcu(&w.sim, Cmd::uni(0x01), &[0; 8], &mut |ib| {
            if let Inbound::Unsolicited { rxd, event } = ib {
                news.push((rxd.eid, event[44..].to_vec()));
            }
        }))
        .unwrap();
    assert_eq!(v, 0);
    assert_eq!(len, 44 + 8);
    assert_eq!(w.ctrl.last_event(len)[44], 0x01, "the unified event's cid");
    assert_eq!(news, [(0x0e, b"scan".to_vec())]);
    // HIF_CTRL asks no ACK: the firmware does not answer.
    w.sim
        .run(w.ctrl.mcu_send(&w.sim, Cmd::UNI_HIF_CTRL, &[0; 4]))
        .unwrap();
    let log = w.sim.with_device(|m, _| m.log().clone());
    assert_eq!(log.commands.last().map(|c| (c.0, c.3)), Some((0x07, true)));
    assert_eq!(log.rejected, [] as [&str; 0]);
}

#[test]
fn a_core_dump_then_the_reset() {
    let mut w = world(ModelConfig::mt7925());
    bring_up(&mut w);
    w.sim
        .with_device(|m, cx| m.assert_fw(cx, &[0xcd; 3000], 1000));
    let mut frags = 0;
    let e = w
        .sim
        .run(w.ctrl.mcu(&w.sim, Cmd::uni(0x02), &[0; 8], &mut |ib| {
            if matches!(ib, Inbound::Coredump(ev) if ev.len() == 44 + 1000 && ev[36] == MCU_UNI_EVENT_COREDUMP)
            {
                frags += 1;
            }
        }))
        .unwrap_err();
    assert_eq!(e, Error::Device(Fault::FirmwareAssert));
    assert_eq!(frags, 1);
    assert_eq!(w.ctrl.escalation(&e), Escalation::Reset);
    let fw = mt76::ctrl::Firmware::new(&w.fw.0, &w.fw.1);
    let (ctrl, tx, rx, sim) = (&mut w.ctrl, &mut w.tx, &mut w.rx, &w.sim);
    sim.run(ctrl.recover(sim, tx, rx, None, &fw)).unwrap();
    assert_eq!(w.ctrl.state(), State::Running);
    assert!(!w.ctrl.detected().fw_assert);
    assert_eq!(rejected(&w), [] as [&str; 0]);
    w.post_rx();
    w.sim
        .run(w.ctrl.mcu(&w.sim, Cmd::uni(0x02), &[0; 8], &mut |_| {}))
        .unwrap();
}

#[test]
fn stop_then_start_again_and_data() {
    let mut w = world(ModelConfig::mt7925());
    bring_up(&mut w);
    let (_b, segs) = w.frame(&[&[1u8; 40], &[2u8; 400]]);
    w.tx.push(&segs).unwrap();
    w.tx.kick(&w.sim);
    w.sim.advance(core::time::Duration::from_micros(100));
    let f = w.rx.take(&w.sim).expect("echo");
    assert_eq!(f.done.len, 440);
    w.sim
        .run(w.ctrl.stop(&w.sim, &mut w.tx, &mut w.rx, None))
        .unwrap();
    assert_eq!(w.ctrl.state(), State::Stopped);
    bring_up(&mut w);
    assert_eq!(w.ctrl.state(), State::Running);
    assert_eq!(rejected(&w), [] as [&str; 0]);
}

/// A world around the MT7925 model driven with a different row.
fn with_row(chip: &'static Chip) -> World {
    let mcfg = ModelConfig::mt7925();
    let mut c = Config::with_chip(PciKey::new(PciId::new(0x14c3, 0x7925)), chip);
    c.timeouts = fast();
    c.geometry = GEOMETRY;
    world_with(mcfg, &c)
}

fn start(w: &mut World) -> mt76::Result<()> {
    let fw = mt76::ctrl::Firmware::new(&w.fw.0, &w.fw.1);
    w.sim
        .run(w.ctrl.start(&w.sim, &mut w.tx, &mut w.rx, None, &fw))
}

static CONNAC2_FRAMING: Chip = Chip {
    parse: Parse::Mt7921,
    ..MT7925
};
static NO_RESTORE: Chip = Chip {
    remap: Remap {
        restore: false,
        ..MT7925_REMAP
    },
    ..MT7925
};
static NO_SLPPROT: Chip = Chip {
    caps: Caps(MT7925.caps.0 & !Caps::EMI_SLPPROT.0),
    ..MT7925
};

#[test]
fn connac2_descriptors_are_refused() {
    let mut w = with_row(&CONNAC2_FRAMING);
    let e = start(&mut w).unwrap_err();
    assert_eq!(waited(&e), Some(Wait::Response(Cmd::PATCH_SEM_CONTROL)));
    assert!(rejected(&w).contains(&"command descriptor of the other generation"));
}

#[test]
fn a_selector_left_open_is_refused() {
    let mut w = with_row(&NO_RESTORE);
    let _ = start(&mut w);
    assert!(rejected(&w).contains(&"remap selector left open"));
}

#[test]
fn a_reset_without_sleep_protection_never_finishes() {
    let mut w = with_row(&NO_SLPPROT);
    let e = start(&mut w).unwrap_err();
    assert_eq!(waited(&e), Some(Wait::WfsysInit));
    assert_eq!(
        rejected(&w),
        ["subsystem released without MT_HW_EMI_CTL_SLPPROT_EN"]
    );
}
