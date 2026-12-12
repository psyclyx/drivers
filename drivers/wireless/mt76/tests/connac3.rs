//! MT7927 and MT7928 (the rest of `mt7925_pci_device_table`) against the
//! model: MT7927's semaphore-guarded combo-chip subsystem reset, its
//! receive layout, prefetch and `mt7927_wfdma_setup()`, ASPM off;
//! MT7928's fixed map, `GLO_CFG`/`GLO_CFG_EXT0`, light DMA scheduler and
//! four-file firmware (CBMCU patch, ROM patch, PHY RAM, WM RAM); both
//! forced to their chip id; and the rows that get them wrong, which the
//! chip refuses.
#![allow(clippy::many_single_char_names)]

mod common;

use core::time::Duration;

use common::*;
use hw::pci::PciConfig;
use hw::pci::pcie::{ExpCap, Lnkctl};
use hw::{PciId, PciKey};
use mt76::chip::{Caps, Chip, MT7927, MT7928, WfdmaSetup, Wfsys};
use mt76::ctrl::{Config, Firmware, State};
use mt76::regs::{self, GloCfg, mt7927, mt7928};
use mt76::wire::cbpatch::CbPatch;
use mt76::wire::fw::{self, Patch, Ram};
use mt76::{Error, Fault, Wait};
use mt76_model::{ModelConfig, pci_config};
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

fn echo(w: &mut World) -> Vec<u8> {
    let (_b, segs) = w.frame(&[&[0x31u8; 64], &[0x32u8; 200]]);
    w.tx.push(&segs).unwrap();
    w.tx.kick(&w.sim);
    w.sim.advance(Duration::from_micros(100));
    let f = w.rx.take(&w.sim).expect("echo");
    w.rx_bytes(f.slot.0, f.done.len as usize)
}

fn last(t: &[sim::Access], offset: usize) -> Option<u64> {
    query::writes(t, offset).last().map(|a| a.1)
}

#[test]
fn mt7927_resets_through_the_combo_chip_and_boots() {
    let mut w = world(ModelConfig::mt7927());
    bring_up(&mut w);
    assert_eq!(w.ctrl.state(), State::Running);
    let d = *w.ctrl.detected();
    assert_eq!(d.chip.name, "mt7927");
    // MT_HW_CHIPID reads the die's 0x6639: "forcing chip=0x7927".
    assert_eq!(d.rev >> 16, 0x7927);
    assert_eq!(rejected(&w), [] as [&str; 0]);
    let log = w.sim.with_device(|m, _| m.log().clone());
    // mt7927_wfsys_reset(): the semaphore status before and after.
    assert_eq!(
        log.sema_reads,
        [mt7927::SEMA_OWN_STA, mt7927::SEMA_OWN_STA_REP]
    );
    let t = w.sim.trace();
    let rgu: Vec<u64> = query::writes(&t, regs::MT7927_CBINFRA_RGU_WF_RST.offset)
        .map(|a| a.1)
        .collect();
    assert_eq!(rgu, [u64::from(mt7927::CBINFRA_RGU_WF_RST_WF_SUBSYS), 0]);
    assert_eq!(last(&t, regs::MT7927_CBINFRA_MCU_OWN_SET.offset), Some(1));
    // The remap window put back after each status read.
    assert_eq!(last(&t, regs::MT7927_PCIE2AP_REMAP_WF_0_54.offset), Some(0));
    // mt7927_dma_prefetch_setup(): PREFETCH_CTRL written back, CFG0..3.
    assert_eq!(
        query::count_writes(&t, regs::MT_WFDMA_PREFETCH_CTRL.offset),
        1
    );
    assert_eq!(
        last(&t, regs::MT_WFDMA_PREFETCH_CFG.offset),
        Some(0x0066_0077)
    );
    // mt7927_wfdma_setup(): ADDR_EXT_EN, FW_DWLD_BYPASS_DMASHDL, no
    // loopback queue select; GLO_CFG_EXT1 bit 28.
    let g = GloCfg(last(&t, regs::MT_WFDMA0_GLO_CFG.offset).unwrap() as u32);
    assert!(g.is_set(GloCfg::ADDR_EXT_EN) && g.is_set(GloCfg::FW_DWLD_BYPASS_DMASHDL));
    assert!(!g.is_set(GloCfg::CSR_LBK_RX_Q_SEL_EN));
    assert_eq!(
        last(&t, regs::MT_WFDMA0_GLO_CFG_EXT1.offset).unwrap() & (1 << 28),
        1 << 28
    );
    // mt792x_dma_disable(): both pointer resets (is_mt7927()); no
    // RST_DRX_PTR in enable.
    assert_eq!(
        query::count_writes(&t, regs::MT_WFDMA0_RST_DRX_PTR.offset),
        1
    );
    assert_eq!(
        last(&t, regs::MT_WFDMA0_HOST_INT_ENA.offset),
        Some(u64::from(MT7927.irq.all()))
    );
    // Data on receive ring 4, events on 6.
    assert_eq!(echo(&mut w).len(), 264);
    assert!(query::count_writes(&t, regs::rx_ring(6).cpu_idx.offset) > 0);
    let (v, _) = w
        .sim
        .run(w.ctrl.mcu(
            &w.sim,
            mt76::Cmd::REG_READ,
            &[4, 0, 0, 0, 0, 0, 0, 0],
            &mut |_| {},
        ))
        .unwrap();
    // mt7925_mcu_parse_response() reads no register value (0).
    assert_eq!(v, 0);
}

#[test]
fn mt7927_turns_aspm_off() {
    let mcfg = ModelConfig::mt7927();
    let w = world(mcfg.clone());
    // `world` ran init_pci on its own copy; run it on one we keep.
    let pci = pci_config(&mcfg);
    let cap = ExpCap::find(&pci).unwrap();
    assert_eq!(cap.lnkctl(&pci).get(Lnkctl::ASPMC), 0b10);
    w.ctrl.init_pci(&pci);
    assert_eq!(cap.lnkctl(&pci).get(Lnkctl::ASPMC), 0);
    // MT7925 leaves it.
    let mcfg = ModelConfig::mt7925();
    let w = world(mcfg.clone());
    let pci = pci_config(&mcfg);
    w.ctrl.init_pci(&pci);
    assert_eq!(cap.lnkctl(&pci).get(Lnkctl::ASPMC), 0b10);
    assert_ne!(pci.read16(0x04) & 0b110, 0);
}

#[test]
fn mt7928_boots_from_four_files() {
    let mut w = world(ModelConfig::mt7928());
    bring_up(&mut w);
    assert_eq!(w.ctrl.state(), State::Running);
    let d = *w.ctrl.detected();
    assert_eq!(d.chip.name, "mt7928");
    assert_eq!(d.rev >> 16, 0x7928);
    assert_eq!(d.cb_patch, Some(0x7935_0101));
    assert_eq!(&d.phy_ram.unwrap().fw_ver, b"PHY0000001");
    assert_eq!(rejected(&w), [] as [&str; 0]);
    let log = w.sim.with_device(|m, _| m.log().clone());
    // The CBMCU patch: the signature image, then each section, whole.
    let cb = CbPatch::parse(&w.cb).unwrap();
    let want: Vec<Vec<u8>> = core::iter::once(cb.cert())
        .chain(cb.sections())
        .map(|r| w.cb[r].to_vec())
        .collect();
    assert_eq!(log.cb_downloads, want);
    // Then the ROM patch, the PHY RAM (in the WA mode), the WM RAM.
    let patch = Patch::parse(&w.fw.0, true).unwrap();
    let phy = Ram::parse(&w.phy, true, true).unwrap();
    let ram = Ram::parse(&w.fw.1, true, false).unwrap();
    let want: Vec<(u32, Vec<u8>, u32)> = patch
        .downloads()
        .map(|d| (d.addr, w.fw.0[d.data.clone()].to_vec(), d.mode))
        .chain(
            phy.downloads()
                .map(|d| (d.addr, w.phy[d.data.clone()].to_vec(), d.mode)),
        )
        .chain(
            ram.downloads()
                .map(|d| (d.addr, w.fw.1[d.data.clone()].to_vec(), d.mode)),
        )
        .collect();
    assert_eq!(log.downloads, want);
    assert!(
        log.downloads[2..4]
            .iter()
            .all(|d| d.2 & fw::dl_mode::WORKING_PDA_CR4 != 0)
    );
    assert_eq!(
        log.started_phy,
        Some((
            fw::start::OVERRIDE | fw::start::WORKING_PDA_DSP,
            0x00a1_0000
        ))
    );
    // CB semaphore get, (start, finish), (start, start, finish), release;
    // then the connac2 patch flow and the two RAM images.
    let ids: Vec<u16> = log.commands.iter().map(|c| c.0).collect();
    assert_eq!(
        &ids[..9],
        [0x04, 0x30, 0x31, 0x32, 0x31, 0x31, 0x32, 0x30, 0x10]
    );
    let t = w.sim.trace();
    // GLO_CFG and GLO_CFG_EXT0 written whole, the pause thresholds, the
    // interrupt priorities zeroed.
    assert!(
        query::writes(&t, regs::MT_WFDMA0_GLO_CFG.offset)
            .any(|a| a.1 == u64::from(mt7928::GLO_CFG.0))
    );
    assert_eq!(
        last(&t, regs::MT_WFDMA0_GLO_CFG_EXT0.offset),
        Some(u64::from(mt7928::GLO_CFG_EXT0))
    );
    for i in 0..4 {
        assert_eq!(
            last(&t, regs::MT_WFDMA0_WPDMA_PAUSE_RXQ_TH.at(i, 4).offset),
            Some(u64::from(mt7928::RXQ_TH))
        );
    }
    assert_eq!(last(&t, regs::MT_WFDMA0_INT_RX_PRI.offset), Some(0));
    // The light scheduler: groups 0..5 and 15 enabled, their quotas.
    let lite = regs::MT_DMASHDL_LITE.offset;
    assert_eq!(last(&t, lite + 0x10), Some(0xffff_7fc0));
    assert_eq!(last(&t, lite + 0x100 + 15 * 4), Some(0x30 << 16));
    // MT7928's PCIe MAC through its fixed map.
    assert_eq!(
        last(&t, regs::MT7928_PCIE_MAC_INT_ENABLE.offset),
        Some(0xff)
    );
    assert_eq!(
        last(&t, regs::MT_WFDMA0_HOST_INT_ENA.offset),
        Some(u64::from(MT7928.irq.all()))
    );
    // Data on receive ring 0.
    assert_eq!(echo(&mut w).len(), 264);
    // `skip_wpdma_reinit`: a lost configuration is left alone.
    w.sim.with_device(|m, _| m.lose_config());
    let r = w
        .sim
        .run(w.ctrl.reinit_if_needed(&w.sim, &mut w.tx, &mut w.rx));
    assert_eq!(r, Ok(false));
}

#[test]
fn mt7928_reloads_everything_on_reset_and_skips_a_preloaded_cb_patch() {
    let mut w = world(ModelConfig::mt7928());
    bring_up(&mut w);
    let fw = Firmware::with_cb(&w.cb, &w.fw.0, &w.phy, &w.fw.1);
    let (ctrl, tx, rx, sim) = (&mut w.ctrl, &mut w.tx, &mut w.rx, &w.sim);
    sim.run(ctrl.reset(sim, tx, rx, None, &fw)).unwrap();
    let log = w.sim.with_device(|m, _| m.log().clone());
    assert_eq!(log.cb_downloads.len(), 6);
    assert_eq!(rejected(&w), [] as [&str; 0]);
    w.post_rx();
    assert_eq!(echo(&mut w).len(), 264);

    let mut w = world(ModelConfig {
        patch_preloaded: true,
        ..ModelConfig::mt7928()
    });
    bring_up(&mut w);
    let d = *w.ctrl.detected();
    assert_eq!((d.cb_patch, d.patch), (None, None));
    assert!(w.sim.with_device(|m, _| m.log().cb_downloads.is_empty()));
}

/// A world around the `mcfg` model driven with a different row.
fn with_row(mcfg: ModelConfig, chip: &'static Chip) -> World {
    let mut c = Config::with_chip(PciKey::new(PciId::new(0x14c3, mcfg.device_id)), chip);
    c.timeouts = fast();
    c.geometry = GEOMETRY;
    world_with(mcfg, &c)
}

fn start(w: &mut World) -> mt76::Result<()> {
    let fw = Firmware::with_cb(&w.cb, &w.fw.0, &w.phy, &w.fw.1);
    w.sim
        .run(w.ctrl.start(&w.sim, &mut w.tx, &mut w.rx, None, &fw))
}

static MT7927_DEFAULT_RESET: Chip = Chip {
    wfsys: Wfsys::Default(regs::chip::MT_WFSYS_SW_RST_B_CONNAC3),
    ..MT7927
};
static MT7927_NO_SETUP: Chip = Chip {
    wfdma: WfdmaSetup::Mt7925,
    ..MT7927
};
static MT7928_NO_CB: Chip = Chip {
    cb_patch: None,
    ..MT7928
};
static MT7928_NO_PHY: Chip = Chip {
    phy_ram: None,
    ..MT7928
};
static MT7928_NO_LITE: Chip = Chip {
    caps: Caps(MT7928.caps.0 & !Caps::DMASHDL_LITE.0),
    ..MT7928
};

#[test]
fn mt7927_without_its_reset_or_setup_is_refused() {
    // MT7925's reset: the combo chip's ROM never comes back.
    let mut w = with_row(ModelConfig::mt7927(), &MT7927_DEFAULT_RESET);
    let e = start(&mut w).unwrap_err();
    assert_eq!(waited(&e), Some(Wait::WfsysInit));
    // MT7925's WFDMA setup: the download goes through the scheduler and
    // is dropped; the patch never completes.
    let mut w = with_row(ModelConfig::mt7927(), &MT7927_NO_SETUP);
    let e = start(&mut w).unwrap_err();
    assert!(matches!(e, Error::Device(Fault::Mcu { .. })), "{e:?}");
    assert!(rejected(&w).contains(&"firmware download through the DMA scheduler"));
    // A ROM that never idles: Wait::RomIdle.
    let mut w = world(ModelConfig::mt7927());
    w.sim
        .with_device(|m, _| m.inject(mt76_model::Fault::WfsysStuck));
    let e = start(&mut w).unwrap_err();
    assert_eq!(waited(&e), Some(Wait::RomIdle));
    assert_eq!(w.ctrl.state(), State::Failed);
}

#[test]
fn mt7928_without_its_files_or_scheduler_is_refused() {
    // No CBMCU patch: the ROM refuses the WM patch semaphore.
    let mut w = with_row(ModelConfig::mt7928(), &MT7928_NO_CB);
    let e = start(&mut w).unwrap_err();
    assert_eq!(e, Error::Device(Fault::PatchSemaphore(0)));
    assert_eq!(rejected(&w), ["ROM patch before the CBMCU patch"]);
    // No PHY RAM: the WM RAM is refused (mt7925_mcu_parse_response() reads
    // no status for FW_START_REQ, so the driver learns it as a firmware
    // that never reports ready).
    let mut w = with_row(ModelConfig::mt7928(), &MT7928_NO_PHY);
    let e = start(&mut w).unwrap_err();
    assert_eq!(waited(&e), Some(Wait::N9Ready));
    assert_eq!(rejected(&w), ["WM RAM started before the PHY RAM"]);
    // No light scheduler: it boots, but no data frame is admitted.
    let mut w = with_row(ModelConfig::mt7928(), &MT7928_NO_LITE);
    let r = start(&mut w);
    assert_eq!(r, Ok(()), "{:?}", rejected(&w));
    w.post_rx();
    let (_b, segs) = w.frame(&[&[1u8; 64]]);
    w.tx.push(&segs).unwrap();
    w.tx.kick(&w.sim);
    w.sim.advance(Duration::from_micros(100));
    assert!(w.rx.take(&w.sim).is_none());
    assert_eq!(rejected(&w), ["transmit without a DMASHDL_LITE quota"]);
    // A malformed CBMCU file fails before any download, the semaphore
    // released.
    let mut w = world(ModelConfig::mt7928());
    let bad = vec![0u8; 50];
    let fw = Firmware::with_cb(&bad, &w.fw.0, &w.phy, &w.fw.1);
    let e = w
        .sim
        .run(w.ctrl.start(&w.sim, &mut w.tx, &mut w.rx, None, &fw))
        .unwrap_err();
    assert!(
        matches!(e, Error::Invalid(mt76::Invalid::Firmware(_))),
        "{e:?}"
    );
    let log = w.sim.with_device(|m, _| m.log().clone());
    assert_eq!(log.cb_downloads.len(), 0);
    let ids: Vec<u16> = log.commands.iter().map(|c| c.0).collect();
    assert_eq!(ids, [0x04, 0x30, 0x30]);
}
