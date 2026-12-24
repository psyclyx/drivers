//! Host and card bring-up against the model: SD (SDHC and v1 SDSC) and
//! eMMC, across controller versions and DMA engines, with the register
//! order Linux uses.

mod common;

use common::*;
use sdhci::card::{self, CardKind};
use sdhci::regs;
use sdhci::wire::Direction;
use sdhci::{BusWidth, Error, Timing};
use sdhci_model::{CardConfig, ModelConfig, State};
use sim::{DmaBuffer, Width};

#[test]
fn attach_reads_capabilities_and_writes_nothing() {
    let (sim, ctrl) = world(ModelConfig::default());
    let info = ctrl.info();
    assert_eq!(info.version, regs::SPEC_300);
    // "SDMA does not support 64-bit DMA if v4 mode not set".
    assert!(info.use_adma && !info.use_sdma && info.dma64);
    assert_eq!(info.clock.max_clk, 200_000_000);
    // Capabilities bit 18 is not consulted: 8-bit comes from the board row.
    assert!(!info.can_8bit() && info.can_4bit());
    assert!(
        sim.trace()
            .iter()
            .all(|a| matches!(a, sim::Access::Read { .. }))
    );
}

#[test]
fn add_host_resets_all_then_enables_interrupts() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let t = sim.trace();
    let reset = find_write(&t, 0x2f, |v| v == 1).expect("RESET_ALL written");
    let ier = find_write(&t, 0x34, |v| v != 0).expect("INT_ENABLE written");
    assert!(reset < ier);
    assert_eq!(sim.with_device(|d, _| d.stats().resets[0]), 1);
    // Card detection armed for removal (a card is present).
    assert_ne!(ctrl.ier() & (1 << 7), 0);
}

#[test]
fn sdhc_comes_up_high_speed_four_bit() {
    let (sim, ctrl, c) = sd_ready(ModelConfig::default());
    assert_eq!(c.kind, CardKind::Sd);
    assert!(c.blockaddr);
    assert_eq!(c.sectors, 1 << 16);
    assert_eq!(c.cid.name(), "PURE5");
    assert_eq!(c.timing, Timing::SdHs);
    assert_eq!(c.bus_width, BusWidth::W4);
    assert_eq!(c.clock, 50_000_000);
    assert!(c.scr.is_some() && c.ssr.is_some());
    assert_eq!(c.ssr.unwrap().au, 8192);
    assert!(!c.readonly);
    assert_eq!(ctrl.actual_clock(), 50_000_000);
    sim.with_device(|d, _| {
        let card = d.card().unwrap();
        assert_eq!(card.state(), State::Tran);
        assert_eq!(card.width(), 4);
        assert!(card.high_speed());
        assert_eq!(d.host_width(), 4);
        assert!(d.bus_on());
    });
    // The identification phase ran at 400 kHz or below: divider 250 at
    // 200 MHz is the first clock written.
    let t = sim.trace();
    let first_clk = writes(&t, 0x2c)
        .into_iter()
        .map(|(_, v)| v)
        .find(|v| v & 1 != 0)
        .unwrap();
    let div = ((first_clk >> 8) & 0xff) | (((first_clk >> 6) & 3) << 8);
    assert!(200_000_000 / (2 * div) <= 400_000, "div {div}");
}

#[test]
fn sdsc_v1_card_is_byte_addressed_default_speed() {
    let (sim, _ctrl, c) = sd_ready(with_card(CardConfig::sdsc_v1(4096)));
    assert!(!c.blockaddr);
    assert_eq!(c.sectors, 4096);
    assert_eq!(c.timing, Timing::Legacy);
    assert_eq!(c.clock, 25_000_000);
    assert_eq!(c.data_arg(2), 1024);
    // ACMD6 only: no CMD6 switch read for a v1.x SCR.
    assert_eq!(sim.with_device(|d, _| d.card().unwrap().seen[6]), 1);
}

#[test]
fn qemu_v2_controller_brings_up_sd() {
    let (sim, ctrl, c) = sd_ready(ModelConfig::qemu_v2());
    assert_eq!(ctrl.info().version, regs::SPEC_200);
    assert!(ctrl.info().use_adma && !ctrl.info().dma64);
    assert_eq!(c.bus_width, BusWidth::W4);
    // 52 MHz base: 50 MHz needs divider 1 (26 MHz) on a v2 host.
    assert_eq!(ctrl.actual_clock(), 26_000_000);
    let _ = sim;
}

#[test]
fn v4_controller_uses_v4_mode_and_64_bit_adma() {
    let mut cfg = config();
    cfg.v4_mode = true;
    let (sim, mut ctrl) = world_with(ModelConfig::v4(), cfg);
    assert_eq!(ctrl.info().adma_layout, sdhci::wire::AdmaLayout::Addr64V4);
    bring_up(&sim, &mut ctrl);
    let mut s = scratch(&sim);
    let c = sim
        .run(card::sd::attach(&mut ctrl, &sim, &mut s))
        .expect("attach");
    let t = sim.trace();
    assert!(find_write(&t, 0x3e, |v| v & (1 << 12) != 0).is_some());
    let mut buf = alloc(&sim, 4096);
    let want = fill(&mut buf, 7);
    let seg = [sdhci::Segment::new(buf.bus_addr(), 4096)];
    sim.run(card::io::write(&mut ctrl, &sim, &c, 100, 8, &seg))
        .expect("write");
    assert_eq!(card_bytes(&sim, 100, 8), want);
}

#[test]
fn emmc_comes_up_high_speed_eight_bit_with_features() {
    let (sim, ctrl, c) = emmc_ready(with_card(CardConfig::mmc(1 << 15)));
    assert_eq!(c.kind, CardKind::Mmc);
    assert_eq!(c.rca, 1);
    assert!(c.blockaddr);
    assert_eq!(c.sectors, 1 << 15);
    assert_eq!(c.timing, Timing::MmcHs);
    assert_eq!(c.clock, 52_000_000);
    assert_eq!(c.bus_width, BusWidth::W8);
    assert!(c.cache_on && c.hpi_en && c.poweroff_notify_on);
    assert_eq!(c.cid.name(), "PURE66");
    sim.with_device(|d, _| {
        let card = d.card().unwrap();
        assert_eq!(card.width(), 8);
        assert_eq!(card.ext_csd()[33], 1); // CACHE_CTRL
        assert_eq!(card.ext_csd()[161], 1); // HPI_MGMT
        assert_eq!(card.ext_csd()[34], 1); // POWER_OFF_NOTIFICATION
        assert_eq!(card.ext_csd()[185], 1); // HS_TIMING
    });
    let _ = ctrl;
}

#[test]
fn emmc_falls_back_to_four_bits_when_eight_are_not_wired() {
    let cfg = ModelConfig {
        slot_lines: 4,
        ..with_card(CardConfig::mmc(1 << 15))
    };
    let (sim, _ctrl, c) = emmc_ready(cfg);
    assert_eq!(c.bus_width, BusWidth::W4);
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("switch to bus width 8 failed"))
    );
}

#[test]
fn emmc_boot_partition_is_switched_back_to_user() {
    let card = CardConfig {
        mmc_part_config: 0x49, // boot ack, boot from boot0, access boot0
        ..CardConfig::mmc(1 << 15)
    };
    let (sim, _ctrl, c) = mmc_ready(with_card(card));
    assert_eq!(c.ext_csd.unwrap().part_config, 0x48);
    assert_eq!(
        sim.with_device(|d, _| d.card().unwrap().ext_csd()[179]),
        0x48
    );
}

#[test]
fn byte_addressed_emmc_uses_the_csd_capacity() {
    let card = CardConfig {
        mmc_sector_mode: false,
        ..CardConfig::mmc(8192)
    };
    let (_sim, _ctrl, c) = mmc_ready(with_card(card));
    assert!(!c.blockaddr);
    assert_eq!(c.sectors, 8192);
    assert_eq!(c.data_arg(1), 512);
}

#[test]
fn sd_attach_on_an_emmc_fails_and_mmc_attach_follows() {
    let (sim, mut ctrl) = world(with_card(CardConfig::mmc(1 << 15)));
    bring_up(&sim, &mut ctrl);
    let mut s = scratch(&sim);
    let e = sim
        .run(card::sd::attach(&mut ctrl, &sim, &mut s))
        .unwrap_err();
    assert!(
        matches!(e, Error::Device(sdhci::Fault::Command(_))),
        "{e:?}"
    );
    let c = sim
        .run(card::mmc::attach(&mut ctrl, &sim, &mut s))
        .expect("mmc attach after sd fails");
    assert_eq!(c.kind, CardKind::Mmc);
}

#[test]
fn write_protect_switch_marks_card_read_only() {
    let card = CardConfig {
        write_protect: true,
        ..CardConfig::sdhc(1 << 16)
    };
    let (sim, mut ctrl, c) = sd_ready(with_card(card));
    assert!(c.readonly);
    let buf = alloc(&sim, 512);
    let seg = [sdhci::Segment::new(buf.bus_addr(), 512)];
    let e = sim
        .run(card::io::write(&mut ctrl, &sim, &c, 0, 1, &seg))
        .unwrap_err();
    assert_eq!(e, Error::Unsupported(sdhci::Unsupported::ReadOnly));
}

#[test]
fn a_card_that_protects_itself_is_read_only() {
    let card = CardConfig {
        csd_protect: true,
        ..CardConfig::sdhc(1 << 16)
    };
    let (sim, mut ctrl, c) = sd_ready(with_card(card));
    // The switch of the slot does not say so.
    assert!(!ctrl.read_only() && c.readonly);
    let buf = alloc(&sim, 512);
    let seg = [sdhci::Segment::new(buf.bus_addr(), 512)];
    let e = sim
        .run(card::io::write(&mut ctrl, &sim, &c, 0, 1, &seg))
        .unwrap_err();
    assert_eq!(e, Error::Unsupported(sdhci::Unsupported::ReadOnly));
}

#[test]
fn power_off_and_reattach() {
    let (sim, mut ctrl, c) = sd_ready(ModelConfig::default());
    sim.run(card::ops::power_off(&mut ctrl, &sim)).expect("off");
    sim.with_device(|d, _| {
        assert!(!d.bus_on());
        assert_eq!(d.card().unwrap().state(), State::Idle);
    });
    let mut s = scratch(&sim);
    let c2 = sim
        .run(card::sd::attach(&mut ctrl, &sim, &mut s))
        .expect("reattach");
    assert_eq!(c2.raw_cid, c.raw_cid);
}

#[test]
fn data_timeout_values_follow_the_csd() {
    let (sim, ctrl, c) = sd_ready(ModelConfig::default());
    let (ns, clks) = card::ops::data_timeout(&c, Direction::Read, ctrl.ios().clock);
    assert_eq!((ns, clks), (100_000_000, 0));
    // Narrow accesses only: COMMAND is a 16-bit write.
    let t = sim.trace();
    assert!(writes(&t, 0x0e).iter().all(|(w, _)| *w == Width::W16));
}

#[test]
fn class_matched_host_brings_emmc_up_four_bit() {
    let (_sim, ctrl, c) = mmc_ready(with_card(CardConfig::mmc(1 << 15)));
    assert!(!ctrl.info().can_8bit());
    assert_eq!(c.bus_width, BusWidth::W4);
}

#[test]
fn jmicron_rev0_adma_check_is_resolved_at_attach() {
    // jmicron_probe_slot: revision 0 and vendor version < 0xAC: no ADMA.
    let jm = |rev: u8, vendor_version: u8| {
        let key = hw::pci::PciKey::new(sdhci::PciId::new(sdhci::quirks::vendor::JMICRON, 0x2381))
            .with_class(0x08_0501)
            .with_revision(rev);
        let cfg = sdhci::Config {
            timeouts: fast(),
            ..sdhci::Config::for_pci(key).expect("table row")
        };
        let model = ModelConfig {
            vendor_version,
            ..ModelConfig::default()
        };
        let (_sim, ctrl) = world_with(model, cfg);
        (ctrl.info().use_adma, ctrl.quirks())
    };
    let (adma, q) = jm(0, 0xab);
    assert!(!adma);
    // The quirk set is the table's, never mutated by the check.
    assert!(!q.contains(sdhci::Quirks::BROKEN_ADMA));
    assert!(jm(0, 0xac).0);
    assert!(jm(1, 0).0);
}

#[test]
fn control_futures_are_send_and_their_sizes_are_known() {
    use hw::dma::HostDma;
    use hw::testing::ZeroMmio as M;
    use hw::testing::assert_send;
    use hw::{BusAddr, NopHal};
    // `ZeroMmio` is `Sync`, as a real MMIO mapping is (a control future
    // holds `&M` across its sleeps, so it is `Send` iff `M: Sync`).
    type D = HostDma<Vec<u8>>;
    let hal = NopHal::new();
    let mut cfg = config();
    cfg.base_clock_hz = Some(50_000_000);
    cfg.timeout_clk_khz = Some(1000);
    cfg.ocr_mask = Some(1 << 20);
    let mut ctrl: sdhci::Controller<M, D> =
        sdhci::Controller::new(M, Some(HostDma::new(vec![0; 4096], BusAddr(0))), cfg)
            .expect("attach");
    let mut scratch = HostDma::new(vec![0u8; 512], BusAddr(0x1000));
    let card = card::Card::blank(CardKind::Sd, 0);
    let segs = [sdhci::Segment::new(BusAddr(0x2000), 512)];
    let add_host = ctrl.add_host(&hal);
    assert_send(&add_host);
    let n_add_host = core::mem::size_of_val(&add_host);
    drop(add_host);
    let attach = card::sd::attach(&mut ctrl, &hal, &mut scratch);
    assert_send(&attach);
    let n_sd = core::mem::size_of_val(&attach);
    drop(attach);
    let attach = card::mmc::attach(&mut ctrl, &hal, &mut scratch);
    let n_mmc = core::mem::size_of_val(&attach);
    drop(attach);
    let write = card::io::write(&mut ctrl, &hal, &card, 0, 1, &segs);
    assert_send(&write);
    let n_write = core::mem::size_of_val(&write);
    drop(write);
    eprintln!(
        "future sizes: add_host {n_add_host}, sd::attach {n_sd}, mmc::attach {n_mmc}, io::write {n_write}"
    );
    assert!(n_sd < 16 * 1024);
}

/// The ACMD41 power-up poll runs under `hw::wait::Paced`, so it reports
/// its outcome as a wait event like every register wait (it used to be a
/// hand-written loop that emitted none).
#[test]
fn op_cond_poll_reports_a_wait_event() {
    let (sim, _ctrl, _c) = sd_ready(ModelConfig::default());
    let events = sim.events();
    assert!(
        events
            .iter()
            .any(|e| e.starts_with("sdhci: wait OpCond ready")),
        "{events:#?}"
    );
}
