//! The driver against the model: attach writes nothing, every Linux
//! sequence hits the registers in Linux's order, BCD/binary and 12/24-hour
//! forms decode, the century register is used when the platform has one,
//! the NMI bit rides on every index write, alarms, interrupts, NVRAM.

mod common;

use common::*;
use rtc_cmos::regs::{
    PC_CENTURY_REG, RTC_AIE, RTC_CONTROL, RTC_DAY_OF_MONTH, RTC_DIV_RESET2, RTC_FREQ_SELECT,
    RTC_HOURS, RTC_HOURS_ALARM, RTC_INTR_FLAGS, RTC_MINUTES, RTC_MINUTES_ALARM, RTC_MONTH,
    RTC_SECONDS, RTC_SECONDS_ALARM, RTC_SET, RTC_VALID, RTC_YEAR,
};
use rtc_cmos::{AlarmRange, Config, Controller, Encoding, Error, Invalid, RtcTime, Unsupported};
use rtc_cmos_model::ModelConfig;

#[test]
fn attach_writes_nothing_but_the_index_for_register_d() {
    let (sim, ctrl) = world(ModelConfig::default());
    let trace = sim.trace();
    assert_eq!(ops(&trace), vec![Op::Rd(RTC_VALID, 0x80)]);
    assert!(ctrl.is_valid());
    assert_eq!(*ctrl.config(), Config::pc());
    assert_eq!(
        ctrl.encoding(),
        Encoding {
            bcd: true,
            h24: true
        }
    );
}

#[test]
fn read_time_is_mc146818_get_time_in_linux_order() {
    let (sim, ctrl) = world(ModelConfig::default());
    sim.clear_trace();
    let t = sim.run(ctrl.read_time(&sim)).unwrap();
    assert_eq!(t, RtcTime::new(2024, 11, 14, 12, 34, 56));
    assert_eq!(t.to_secs(), START);
    // mc146818_avoid_UIP: seconds, A (UIP), seconds; the callback:
    // minutes, hours, mday, month, year, century, control; then A and
    // seconds again.
    assert_eq!(
        indices(&sim.trace()),
        vec![
            RTC_SECONDS,
            RTC_FREQ_SELECT,
            RTC_SECONDS,
            RTC_MINUTES,
            RTC_HOURS,
            RTC_DAY_OF_MONTH,
            RTC_MONTH,
            RTC_YEAR,
            PC_CENTURY_REG,
            RTC_CONTROL,
            RTC_FREQ_SELECT,
            RTC_SECONDS,
        ]
    );
    assert!(reg_writes(&sim.trace()).is_empty(), "a read writes nothing");
}

#[test]
fn bring_up_and_the_clock_runs() {
    let (sim, ctrl) = world(ModelConfig::default());
    let t0 = bring_up(&sim, &ctrl);
    sim.advance(ms(90_500));
    let t1 = sim.run(ctrl.read_time(&sim)).unwrap();
    assert_eq!(t1.to_secs() - t0.to_secs(), 90);
}

#[test]
fn read_time_waits_out_the_update_window() {
    let (sim, ctrl) = world(ModelConfig::default());
    // 1 ms before the update: UIP is up (2.228 ms window).
    sim.advance(ms(999));
    let t0 = sim.now();
    let t = sim.run(ctrl.read_time(&sim)).unwrap();
    let waited = sim.now().since(t0);
    assert!(waited >= ms(1), "{waited:?}");
    assert!(waited < ms(3), "{waited:?}");
    assert_eq!(t.to_secs(), START + 1, "read after the update");
}

#[test]
fn set_time_is_mc146818_set_time_in_linux_order() {
    let (sim, ctrl) = world(ModelConfig::default());
    sim.clear_trace();
    let t = RtcTime::new(2031, 2, 3, 4, 5, 6);
    ctrl.set_time(&t).unwrap();
    let w = reg_writes(&sim.trace());
    // B | SET, A | DIV_RESET2, year first ... seconds last, century, then
    // B and A restored; all BCD.
    assert_eq!(
        w,
        vec![
            (RTC_CONTROL, 0x02 | RTC_SET),
            (RTC_FREQ_SELECT, 0x20 | RTC_DIV_RESET2),
            (RTC_YEAR, 0x31),
            (RTC_MONTH, 0x02),
            (RTC_DAY_OF_MONTH, 0x03),
            (RTC_HOURS, 0x04),
            (RTC_MINUTES, 0x05),
            (RTC_SECONDS, 0x06),
            (PC_CENTURY_REG, 0x20),
            (RTC_CONTROL, 0x02),
            (RTC_FREQ_SELECT, 0x20),
        ]
    );
    // Control is read twice, as Linux does (once for the encoding, once
    // under the lock).
    let reads_b = ops(&sim.trace())
        .iter()
        .filter(|o| matches!(o, Op::Rd(RTC_CONTROL, _)))
        .count();
    assert_eq!(reads_b, 2);
    assert_eq!(sim.with_device(|m, _| m.time()), t.to_secs());
    assert_eq!(sim.run(ctrl.read_time(&sim)).unwrap(), t);
    // The first update is a full second after the seconds write.
    sim.advance(ms(900));
    assert_eq!(sim.run(ctrl.read_time(&sim)).unwrap(), t);
    sim.advance(ms(110));
    assert_eq!(
        sim.run(ctrl.read_time(&sim)).unwrap().to_secs(),
        t.to_secs() + 1
    );
}

#[test]
fn amd_register_a_clears_bank_select_instead_of_resetting_divider() {
    let cfg = Config {
        amd_register_a: true,
        ..Config::pc()
    };
    let (sim, ctrl) = world_with(
        ModelConfig {
            divider: 0x30,
            ..ModelConfig::default()
        },
        cfg,
    );
    sim.clear_trace();
    ctrl.set_time(&RtcTime::new(2025, 1, 1, 0, 0, 0)).unwrap();
    let w = reg_writes(&sim.trace());
    assert_eq!(w[1], (RTC_FREQ_SELECT, 0x20), "0x30 & !RTC_AMD_BANK_SELECT");
    assert_eq!(*w.last().unwrap(), (RTC_FREQ_SELECT, 0x30));
}

#[test]
fn binary_mode_reads_and_writes_binary() {
    let cfg = Config {
        always_bcd: false,
        ..Config::pc()
    };
    let (sim, ctrl) = world_with(
        ModelConfig {
            binary: true,
            ..ModelConfig::default()
        },
        cfg,
    );
    assert_eq!(
        ctrl.encoding(),
        Encoding {
            bcd: false,
            h24: true
        }
    );
    assert_eq!(
        sim.run(ctrl.read_time(&sim)).unwrap(),
        RtcTime::new(2024, 11, 14, 12, 34, 56)
    );
    sim.clear_trace();
    ctrl.set_time(&RtcTime::new(2042, 12, 31, 23, 59, 58))
        .unwrap();
    let w = reg_writes(&sim.trace());
    assert!(w.contains(&(RTC_YEAR, 42)));
    assert!(w.contains(&(RTC_HOURS, 23)));
    assert!(w.contains(&(PC_CENTURY_REG, 20)));
    sim.advance(ms(2500));
    assert_eq!(
        sim.run(ctrl.read_time(&sim)).unwrap(),
        RtcTime::new(2043, 1, 1, 0, 0, 0)
    );
}

#[test]
fn twelve_hour_mode_decodes_pm_and_refuses_alarms() {
    let (sim, mut ctrl) = world(ModelConfig {
        h24: false,
        start_time: START + 3600 * 11, // 23:34:56
        ..ModelConfig::default()
    });
    let t = sim.run(ctrl.read_time(&sim)).unwrap();
    assert_eq!(t.hour, 23);
    sim.clear_trace();
    ctrl.set_time(&RtcTime::new(2024, 11, 14, 0, 30, 0))
        .unwrap();
    // Midnight is 12 AM.
    assert!(reg_writes(&sim.trace()).contains(&(RTC_HOURS, 0x12)));
    assert_eq!(sim.run(ctrl.read_time(&sim)).unwrap().hour, 0);
    // cmos_do_probe: "only 24-hr supported".
    let at = RtcTime::new(2024, 11, 14, 1, 0, 0);
    assert_eq!(
        sim.run(ctrl.set_alarm(&sim, &at, true)),
        Err(Unsupported::Alarm12Hour.into())
    );
    assert_eq!(
        sim.run(ctrl.read_alarm(&sim)),
        Err(Unsupported::Alarm12Hour.into())
    );
}

#[test]
fn without_a_century_register_years_are_1970_to_2069() {
    let cfg = Config::for_fadt(0, 0, 0);
    assert_eq!(cfg.century_reg, None);
    let (sim, ctrl) = world_with(
        ModelConfig {
            century_reg: None,
            ..ModelConfig::default()
        },
        cfg,
    );
    sim.clear_trace();
    let t = sim.run(ctrl.read_time(&sim)).unwrap();
    assert_eq!(t.year, 2024);
    assert!(!indices(&sim.trace()).contains(&PC_CENTURY_REG));
    assert_eq!(
        ctrl.set_time(&RtcTime::new(2070, 1, 1, 0, 0, 0)),
        Err(Invalid::Year(2070).into())
    );
    ctrl.set_time(&RtcTime::new(1999, 12, 31, 0, 0, 0)).unwrap();
    assert_eq!(sim.run(ctrl.read_time(&sim)).unwrap().year, 1999);
}

#[test]
fn century_register_carries_past_2069() {
    let (sim, ctrl) = world(ModelConfig::default());
    let t = RtcTime::new(2099, 6, 1, 0, 0, 0);
    ctrl.set_time(&t).unwrap();
    assert_eq!(sim.run(ctrl.read_time(&sim)).unwrap(), t);
    assert_eq!(
        ctrl.set_time(&RtcTime::new(2156, 1, 1, 0, 0, 0)),
        Err(Invalid::Year(2156).into())
    );
}

#[test]
fn nmi_bit_rides_on_every_index_write() {
    let cfg = Config {
        nmi_mask: 0x80,
        ..Config::pc()
    };
    let (sim, ctrl) = world_with(ModelConfig::default(), cfg);
    bring_up(&sim, &ctrl);
    ctrl.set_time(&RtcTime::new(2030, 1, 1, 0, 0, 0)).unwrap();
    ctrl.nvram_write(0, 1).unwrap();
    let idx = writes(&sim.trace(), 0);
    assert!(idx.len() > 10, "{idx:?}");
    assert!(idx.iter().all(|&(_, v)| v & 0x80 != 0), "{idx:?}");
    // The model ignores the bit; the time still landed.
    assert_eq!(
        sim.run(ctrl.read_time(&sim)).unwrap(),
        RtcTime::new(2030, 1, 1, 0, 0, 0)
    );
}

#[test]
fn alarm_is_cmos_set_alarm_and_fires_once() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let now = bring_up(&sim, &ctrl);
    let at = RtcTime::from_secs(now.to_secs() + 3);
    sim.clear_trace();
    sim.run(ctrl.set_alarm(&sim, &at, true)).unwrap();
    // After the time read: AIE off, hours, minutes, seconds, AIE on.
    let w = reg_writes(&sim.trace());
    assert_eq!(
        w,
        vec![
            (RTC_CONTROL, 0x02),
            (RTC_HOURS_ALARM, 0x12),
            (RTC_MINUTES_ALARM, 0x34),
            (RTC_SECONDS_ALARM, 0x59),
            (RTC_CONTROL, 0x02 | RTC_AIE),
        ]
    );
    assert_eq!(ctrl.alarm_expires(), Some(START + 3));
    let a = sim.run(ctrl.read_alarm(&sim)).unwrap();
    assert!(a.enabled);
    assert_eq!(
        (a.time.hour, a.time.min, a.time.sec, a.time.day),
        (Some(12), Some(34), Some(59), None)
    );

    sim.advance(ms(2500));
    assert!(!sim.irq_asserted());
    sim.advance(ms(1000));
    assert!(sim.irq_asserted());
    let st = ctrl.take_irq();
    assert!(st.alarm && st.irqf && st.is_intr(), "{st:?}");
    assert!(!st.update, "UIE is off: UF masked");
    assert!(!sim.irq_asserted());
    // One-shot: AIE cleared, alarm_expires forgotten.
    assert_eq!(sim.with_device(|m, _| m.reg_b()) & RTC_AIE, 0);
    assert_eq!(ctrl.alarm_expires(), None);
    assert!(!sim.run(ctrl.read_alarm(&sim)).unwrap().enabled);
}

#[test]
fn alarm_range_follows_the_fadt_registers() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let now = bring_up(&sim, &ctrl);
    let two_days = RtcTime::from_secs(now.to_secs() + 2 * 86_400);
    assert_eq!(
        sim.run(ctrl.set_alarm(&sim, &two_days, true)),
        Err(Invalid::AlarmTooFar {
            max: AlarmRange::Day
        }
        .into())
    );

    // With FADT day and month alarm registers, two days (and 300 days)
    // are in reach; the enhanced registers are written.
    let cfg = Config::for_fadt(0x32, 0x7d, 0x7e);
    assert_eq!(cfg.alarm_range(), AlarmRange::Year);
    let (sim, mut ctrl) = world_with(
        ModelConfig {
            day_alarm_reg: Some(0x7d),
            mon_alarm_reg: Some(0x7e),
            ..ModelConfig::default()
        },
        cfg,
    );
    sim.clear_trace();
    sim.run(ctrl.set_alarm(&sim, &two_days, true)).unwrap();
    let w = reg_writes(&sim.trace());
    assert!(w.contains(&(0x7d, 0x16)), "{w:x?}");
    assert!(w.contains(&(0x7e, 0x11)), "{w:x?}");
    let a = sim.run(ctrl.read_alarm(&sim)).unwrap();
    assert_eq!(
        (a.time.day, a.time.month),
        (Some(16), Some(11)),
        "months are 1-based"
    );
    let far = RtcTime::from_secs(now.to_secs() + 300 * 86_400);
    sim.run(ctrl.set_alarm(&sim, &far, false)).unwrap();
    let too_far = RtcTime::from_secs(now.to_secs() + 400 * 86_400);
    assert!(matches!(
        sim.run(ctrl.set_alarm(&sim, &too_far, false)),
        Err(Error::Invalid(Invalid::AlarmTooFar {
            max: AlarmRange::Year
        }))
    ));
}

#[test]
fn periodic_and_update_interrupts() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let a = ctrl.set_periodic_rate(Some(1024)).unwrap();
    assert_eq!(a.raw(), 0x26);
    assert_eq!(ctrl.periodic_rate_select(), 6);
    assert_eq!(
        ctrl.set_periodic_rate(Some(1000)),
        Err(Invalid::Rate(1000).into())
    );
    sim.clear_trace();
    ctrl.periodic_irq_enable(true);
    // cmos_irq_enable: read B, read C (flush), write B, read C.
    let o = ops(&sim.trace());
    assert_eq!(o.len(), 4);
    assert!(matches!(o[0], Op::Rd(RTC_CONTROL, _)));
    assert!(matches!(o[1], Op::Rd(RTC_INTR_FLAGS, _)));
    assert_eq!(o[2], Op::Wr(RTC_CONTROL, 0x02 | 0x40));
    assert!(matches!(o[3], Op::Rd(RTC_INTR_FLAGS, _)));
    sim.advance(ms(2));
    assert!(sim.irq_asserted());
    let st = ctrl.take_irq();
    assert!(st.periodic && !st.alarm && st.is_intr(), "{st:?}");

    ctrl.periodic_irq_enable(false);
    ctrl.set_periodic_rate(None).unwrap();
    assert_eq!(ctrl.periodic_rate_select(), 0);
    ctrl.update_irq_enable(true);
    sim.advance(ms(1001));
    assert!(sim.irq_asserted());
    let st = ctrl.take_irq();
    assert!(st.update && !st.periodic, "{st:?}");
    ctrl.update_irq_enable(false);
    sim.advance(ms(1001));
    assert!(!sim.irq_asserted());
    assert!(!ctrl.check_intr().is_intr());
}

#[test]
fn nvram_reads_writes_and_skips_rtc_registers() {
    let (sim, ctrl) = world(ModelConfig::default());
    assert_eq!(ctrl.config().nvram_size(), 114);
    ctrl.nvram_write(0, 0xa5).unwrap();
    assert_eq!(sim.with_device(|m, _| m.ram()[14]), 0xa5);
    assert_eq!(ctrl.nvram_read(0).unwrap(), 0xa5);
    // The century byte is "don't trash RTC registers".
    let off = u16::from(PC_CENTURY_REG) - 14;
    let before = sim.with_device(|m, _| m.ram()[0x32]);
    ctrl.nvram_write(off, 0x99).unwrap();
    assert_eq!(sim.with_device(|m, _| m.ram()[0x32]), before);
    assert_eq!(ctrl.nvram_read(113).map(|_| ()), Ok(()));
    assert_eq!(ctrl.nvram_read(114), Err(Unsupported::Bank2.into()));
    assert_eq!(
        ctrl.nvram_write(500, 0),
        Err(Invalid::NvramOffset(500).into())
    );
}

#[test]
fn nvram_bank2_with_256_bytes() {
    let cfg = Config {
        address_space: 256,
        ..Config::pc()
    };
    let (sim, ctrl) = world_with(
        ModelConfig {
            nvram_size: 256,
            ..ModelConfig::default()
        },
        cfg,
    );
    ctrl.nvram_write(200, 0x5a).unwrap();
    assert_eq!(sim.with_device(|m, _| m.ram()[214]), 0x5a);
    assert_eq!(ctrl.nvram_read(200).unwrap(), 0x5a);
    // Bank 2 goes through bytes 2/3, never the primary pair.
    assert!(count_writes(&sim.trace(), 2) >= 2);
    // The same offset on a 128-byte configuration is in a bank the chip
    // does not have.
    let (_, small) = world(ModelConfig::default());
    assert_eq!(small.nvram_read(200), Err(Unsupported::Bank2.into()));
}

#[test]
fn irq_handle_acknowledges_and_the_controller_applies() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let now = bring_up(&sim, &ctrl);
    let at = RtcTime::from_secs(now.to_secs() + 2);
    sim.run(ctrl.set_alarm(&sim, &at, true)).unwrap();
    assert_eq!(ctrl.alarm_expires(), Some(at.to_secs()));
    let irq = ctrl.irq_handle();
    sim.advance(ms(2500));
    assert!(sim.irq_asserted());
    let st = irq.take_irq();
    assert!(st.alarm && st.is_intr());
    assert!(!sim.irq_asserted(), "acknowledged and AIE cleared");
    assert_eq!(ctrl.alarm_expires(), Some(at.to_secs()), "not applied yet");
    ctrl.on_irq(st);
    assert_eq!(ctrl.alarm_expires(), None);
}

/// Registers that are `Sync` (unlike `ArrayMmio`): `read_time` borrows the
/// controller, so its future is `Send` iff `M: Sync`.
struct SyncRegs;
impl hw::Mmio for SyncRegs {
    fn read32(&self, _: usize) -> u32 {
        0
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
    let mut rtc = Controller::new(SyncRegs, Config::pc()).unwrap();
    let hal = hw::NopHal::<SyncRegs, hw::dma::HostDma<[u8; 0]>>::new();
    let read = rtc.read_time(&hal);
    hw::testing::assert_send(&read);
    // The README records these (debug build).
    assert!(
        size_of_val(&read) <= 1024,
        "read_time {}",
        size_of_val(&read)
    );
    println!("read_time future: {} bytes", size_of_val(&read));
    drop(read);
    let at = RtcTime::new(2030, 1, 1, 0, 0, 0);
    let set = rtc.set_alarm(&hal, &at, true);
    hw::testing::assert_send(&set);
    println!("set_alarm future: {} bytes", size_of_val(&set));
}
