//! Bring-up against the model: attach writes nothing, `enable` follows
//! `hpet_enable()`'s order (sanitise, restart, counting check, legacy
//! routing), the counter runs at the period, `disable` restores the boot
//! configuration.

mod common;

use common::*;
use hpet::regs::{self, Cfg, TnCfg};
use hpet::{Config, Error, Unsupported};
use hpet_model::ModelConfig;
use hw::Mmio;
use sim::{Access, Width};

#[test]
fn attach_reads_only_and_decodes_qemu() {
    let (sim, ctrl) = world(ModelConfig::default());
    let trace = sim.trace();
    assert!(
        trace.iter().all(|a| matches!(a, Access::Read { .. })),
        "Controller::new wrote: {trace:?}"
    );
    assert!(
        trace.iter().all(|a| matches!(
            a,
            Access::Read {
                width: Width::W32,
                ..
            }
        )),
        "every access is a dword"
    );
    let caps = ctrl.caps();
    assert_eq!(caps.timers, 3);
    assert_eq!(caps.vendor, 0x8086);
    assert_eq!(caps.revision, 1);
    assert!(caps.counter_64bit && caps.legacy_routing);
    assert_eq!(caps.period_fs, PERIOD_FS);
    assert_eq!(ctrl.frequency_hz(), FREQ_HZ);
    assert!(!ctrl.is_enabled());
    assert_eq!(ctrl.boot_cfg(), Cfg(0));
    let t = ctrl.timer_caps(0).unwrap();
    assert!(t.periodic && t.bits64 && !t.fsb);
    assert!(t.can_route(2) && t.can_route(8));
    assert!(matches!(
        ctrl.timer_caps(3),
        Err(Error::Invalid(hpet::Invalid::Timer(3)))
    ));
    assert_eq!(ctrl.ns_to_ticks(1_000_000), 100_000);
    assert_eq!(ctrl.ticks_to_ns(100_000), 1_000_000);
}

#[test]
fn attach_rejects_bad_period_gone_and_policy() {
    let sim = sim::Sim::new(
        hpet_model::HpetModel::new(ModelConfig {
            period_fs: 0,
            ..ModelConfig::default()
        }),
        sim::BusAddr(0),
    );
    assert!(matches!(
        hpet::Controller::new(sim.mmio(), Config::LINUX),
        Err(Error::Unsupported(Unsupported::Period(0)))
    ));
    let sim = sim::Sim::new(
        hpet_model::HpetModel::new(ModelConfig {
            period_fs: 100_000_001,
            ..ModelConfig::default()
        }),
        sim::BusAddr(0),
    );
    assert!(matches!(
        hpet::Controller::new(sim.mmio(), Config::LINUX),
        Err(Error::Unsupported(Unsupported::Period(100_000_001)))
    ));
    let sim = sim::Sim::new(
        hpet_model::HpetModel::new(ModelConfig::default()),
        sim::BusAddr(0),
    );
    sim.with_device(|m, _| m.vanish());
    assert!(matches!(
        hpet::Controller::new(sim.mmio(), Config::LINUX),
        Err(Error::Gone)
    ));
    // hpet=disable
    let sim = sim::Sim::new(
        hpet_model::HpetModel::new(ModelConfig::default()),
        sim::BusAddr(0),
    );
    let mut cfg = Config::LINUX;
    cfg.policy.disable = true;
    assert!(matches!(
        hpet::Controller::new(sim.mmio(), cfg),
        Err(Error::Unsupported(Unsupported::Disabled))
    ));
    // CONFIG_HPET_EMULATE_RTC with one timer.
    let sim = sim::Sim::new(
        hpet_model::HpetModel::new(ModelConfig {
            timers: 1,
            ..ModelConfig::default()
        }),
        sim::BusAddr(0),
    );
    assert!(matches!(
        hpet::Controller::new(sim.mmio(), Config::LINUX),
        Err(Error::Unsupported(Unsupported::NoLegacyRouting))
    ));
    let mut cfg = Config::LINUX;
    cfg.emulate_rtc = false;
    assert!(hpet::Controller::new(sim.mmio(), cfg).is_ok());
}

#[test]
fn enable_follows_hpet_enable_order() {
    let (sim, mut ctrl) = world(ModelConfig {
        boot_cfg: 3,
        boot_route: 2,
        boot_unknown_bits: 0x80,
        ..ModelConfig::default()
    });
    sim.clear_trace();
    bring_up(&sim, &mut ctrl);
    assert!(ctrl.is_enabled());
    let trace = sim.trace();
    // Global config sanitised first: ENABLE and LEGACY cleared (unknown bit 7 kept).
    let gcfg = writes(&trace, regs::HPET_CFG.offset);
    assert_eq!(gcfg[0], (Width::W32, 0x80), "sanitised write {gcfg:?}");
    // Per-timer: ENABLE/LEVEL/FSB cleared, route and caps kept.
    for n in 0..3 {
        let w = writes(&trace, regs::hpet_tn_cfg(n).offset);
        assert_eq!(w.len(), 1, "timer {n}: {w:?}");
        let v = TnCfg(w[0].1 as u32);
        assert!(!v.is_set(TnCfg::ENABLE) && !v.is_set(TnCfg::LEVEL) && !v.is_set(TnCfg::FSB));
        assert_eq!(v.get(TnCfg::ROUTE), 2);
        assert!(v.is_set(TnCfg::PERIODIC_CAP));
    }
    // Then restart: stop (ENABLE clear), reset counter lo+hi, start.
    let stop = gcfg.len() - 3;
    assert_eq!(gcfg[stop].1 & 1, 0);
    let reset_lo = find_write(&trace, regs::HPET_COUNTER.offset, |v| v == 0).unwrap();
    let reset_hi = find_write(&trace, regs::HPET_COUNTER_HI.offset, |v| v == 0).unwrap();
    let start = gcfg[stop + 1];
    assert_eq!(start.1 & 1, 1);
    assert!(reset_lo < reset_hi);
    let last_tcfg = trace
        .iter()
        .rposition(|a| matches!(a, Access::Write { offset, .. } if *offset >= 0x100))
        .unwrap();
    assert!(last_tcfg < reset_lo, "timers sanitised before the restart");
    // Finally legacy routing on.
    assert_eq!(gcfg.last().unwrap().1 & 3, 3);
    assert!(ctrl.legacy_routing());
    assert!(sim.with_device(|m, _| m.running()));
    let logs = sim.logs();
    assert!(
        logs.iter()
            .any(|(_, l)| l.contains("Global config: Unknown bits 0x80"))
    );
    assert!(
        logs.iter()
            .any(|(_, l)| l.contains("Channel #0 config: Unknown bits 0x80"))
    );
    assert!(sim.device_logs().iter().all(|(_, d, _)| *d == "hpet"));
    assert!(
        sim.events()
            .iter()
            .any(|e| e == "hpet: Attached -> Enabled (Running)"),
        "{:?}",
        sim.events()
    );
}

#[test]
fn counter_runs_at_the_period() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let c0 = ctrl.read_counter();
    let c64_0 = ctrl.read_counter64();
    sim.advance(ms(10));
    let c1 = ctrl.read_counter();
    let c64_1 = ctrl.read_counter64();
    assert_eq!(c1.wrapping_sub(c0), 1_000_000, "10 ms at 100 MHz");
    assert_eq!(c64_1 - c64_0, 1_000_000);
    assert_eq!(ctrl.ticks_to_ns(u64::from(c1 - c0)), 10_000_000);
    // Stopping freezes it; restarting zeroes it.
    ctrl.stop_counter();
    let frozen = ctrl.read_counter();
    sim.advance(ms(1));
    assert_eq!(ctrl.read_counter(), frozen);
    ctrl.restart_counter();
    assert!(ctrl.read_counter() < 10);
    sim.advance(us(100));
    assert_eq!(ctrl.read_counter(), 10_000);
}

#[test]
fn counter64_hi_lo_hi_is_consistent_across_wrap() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    // Put the counter just below a 32-bit wrap.
    ctrl.stop_counter();
    sim.mmio().write(regs::HPET_COUNTER, 0xffff_ff00);
    sim.mmio().write(regs::HPET_COUNTER_HI, 0);
    ctrl.start_counter();
    sim.advance(us(100)); // 10000 ticks -> wraps the low dword
    let c = ctrl.read_counter64();
    assert_eq!(c, 0xffff_ff00 + 10_000);
    assert_eq!(c >> 32, 1);
}

#[test]
fn disable_restores_boot_configuration() {
    // Firmware left it running with legacy routing and timer 0 routed to 2.
    let (sim, mut ctrl) = world(ModelConfig {
        boot_cfg: 3,
        boot_route: 2,
        ..ModelConfig::default()
    });
    assert_eq!(ctrl.boot_cfg(), Cfg(3));
    bring_up(&sim, &mut ctrl);
    let mut t0 = timer(&sim, &ctrl, 0);
    t0.set_state_oneshot();
    sim.clear_trace();
    ctrl.disable(&sim);
    assert!(!ctrl.is_enabled());
    let trace = sim.trace();
    let gcfg = writes(&trace, regs::HPET_CFG.offset);
    // Boot config with ENABLE cleared, timers restored, then boot config as it was.
    assert_eq!(gcfg[0].1, 2);
    assert_eq!(gcfg[1].1, 3);
    let t0w = find_write(&trace, regs::hpet_tn_cfg(0).offset, |_| true).unwrap();
    let g1 = find_write(&trace, regs::HPET_CFG.offset, |v| v == 3).unwrap();
    assert!(t0w < g1, "timers restored before the block is re-enabled");
    assert_eq!(sim.with_device(|m, _| m.timer_cfg(0)) & 0x4, 0);
    assert_eq!(sim.with_device(|m, _| m.timer_cfg(0) >> 9) & 0x1f, 2);
    assert!(sim.with_device(|m, _| m.running()));

    // A block that was stopped at boot stays stopped.
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    ctrl.disable(&sim);
    assert!(!sim.with_device(|m, _| m.running()));
}

#[test]
fn legacy_routing_policy() {
    let mut cfg = Config::LINUX;
    cfg.legacy_routing = false;
    let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
    bring_up(&sim, &mut ctrl);
    assert!(!ctrl.legacy_routing());
    ctrl.set_legacy_routing(true).unwrap();
    assert!(ctrl.legacy_routing());
    ctrl.set_legacy_routing(false).unwrap();
    assert!(!ctrl.legacy_routing());

    let (sim, mut ctrl) = world(ModelConfig {
        legacy_cap: false,
        ..ModelConfig::default()
    });
    bring_up(&sim, &mut ctrl);
    assert!(!ctrl.legacy_routing());
    assert!(matches!(
        ctrl.set_legacy_routing(true),
        Err(Error::Unsupported(Unsupported::NoLegacyRouting))
    ));
}

#[test]
fn status_is_rw1c() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let mut t = timer(&sim, &ctrl, 2);
    t.set_trigger(hpet::Trigger::Level);
    t.set_state_oneshot();
    t.set_next_event(1000).unwrap();
    sim.advance(us(20));
    assert_eq!(ctrl.irq_status(), 1 << 2);
    assert!(t.irq_status());
    assert_eq!(
        ctrl.take_irq(),
        1 << 2,
        "reads and acknowledges what it saw"
    );
    assert_eq!(ctrl.irq_status(), 0);
    assert!(!t.take_irq(), "nothing left for the timer");
    assert_eq!(sim.with_device(|m, _| m.stats().status_acks), 1);
}

/// Registers that are `Sync` (unlike `ArrayMmio`): every HPET block
/// answers with a valid period here, so attach succeeds.
struct SyncRegs;
impl hw::Mmio for SyncRegs {
    fn read32(&self, offset: usize) -> u32 {
        // HPET_PERIOD: QEMU's 10 ns; everything else zero.
        if offset == hpet::regs::HPET_PERIOD.offset {
            PERIOD_FS
        } else {
            0
        }
    }
    fn write32(&self, _: usize, _: u32) {}
    fn read16(&self, _: usize) -> u16 {
        0
    }
    fn write16(&self, _: usize, _: u16) {}
    fn read8(&self, _: usize) -> u8 {
        0
    }
    fn write8(&self, _: usize, _: u8) {}
}

#[test]
fn control_futures_are_send() {
    let cfg = Config {
        legacy_routing: false,
        ..Config::LINUX
    };
    let mut ctrl = hpet::Controller::new(SyncRegs, cfg).unwrap();
    let hal = hw::NopHal::<SyncRegs, hw::dma::HostDma<[u8; 0]>>::new();
    let mut t = ctrl.timer(0, SyncRegs).unwrap();
    let periodic = t.set_state_periodic(&hal, 1_000_000);
    hw::testing::assert_send(&periodic);
    println!(
        "set_state_periodic future: {} bytes",
        size_of_val(&periodic)
    );
    drop(periodic);
    let enable = ctrl.enable(&hal);
    hw::testing::assert_send(&enable);
    println!("enable future: {} bytes", size_of_val(&enable));
}
