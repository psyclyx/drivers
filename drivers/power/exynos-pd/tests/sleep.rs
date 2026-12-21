//! AP-side entry, normal exit and early return.
mod common;
use common::{fast, pmu, world};
use exynos_pd::{
    Banks, Domain, Error, Invalid, Mode, SleepState, System, Timings, Unit,
    regs::{self, INTR_BID_PEND, TOP_OUT},
    system,
};
use exynos_pd_model::{banks, base};
use hw::{Reg, Window};
use syscon::Syscon;

#[test]
fn initialization() {
    let h = world(Domain::Mfc);
    let mut pmu = pmu(&h);
    let views = banks(&h, system::init_uses);
    let map = Banks::new(&views).unwrap();
    let t = Timings {
        tcxo: 0x10_0000,
        ..Timings::LINUX
    };
    assert_eq!(
        system::initialize(&map, &mut pmu, t),
        Err(Error::Invalid(Invalid::Timing))
    );
    h.with_device(|d, _| assert_eq!(d.writes.len(), 0));
    system::initialize(&map, &mut pmu, Timings::LINUX).unwrap();
    h.with_device(|d, _| {
        assert_eq!(d.writes.len(), 99);
        assert_eq!(d.pmu(regs::EXT_REGULATOR_DURATION), 580);
        assert_eq!(d.pmu(regs::EXT_REGULATOR_DURATION.at(6, 4)), 1644);
        assert_eq!(d.word(Unit::CmuTop, Reg::new(0x898)), 254);
        assert_eq!(d.word(Unit::SysHsi0, Reg::new(0x104)), u32::MAX);
    });
}
#[test]
fn sleep_and_early() {
    for early in [false, true] {
        for mode in [Mode::Sicd, Mode::Sleep, Mode::SlcMonitor, Mode::Stop] {
            assert_eq!(Mode::from_id(mode as u8), Ok(mode));
            let h = world(Domain::Mfc);
            let mut pmu = pmu(&h);
            let views = banks(&h, |u| mode.uses(u));
            let map = Banks::new(&views).unwrap();
            let mut storage = vec![0; mode.words()];
            let mut sys = System::new(mode, &mut storage, fast()).unwrap();
            let interrupt = INTR_BID_PEND.at(27, 256);
            let mask = 0x1234_5678;
            h.with_device(|d, _| {
                d.set(Unit::Interrupt, interrupt, mask);
                d.set(Unit::Interrupt, INTR_BID_PEND.at(1, 256), 3);
                d.set(Unit::Interrupt, INTR_BID_PEND.at(2, 256), 3);
                d.set_pmu(regs::SYSTEM_CTRL, 1 << 14);
                d.set(Unit::CmuPeric0, Reg::new(0x1810), 7);
            });
            sys.prepare(&map, &mut pmu, &h).unwrap();
            assert_eq!(sys.state(), SleepState::Suspended);
            if mode.words() != 0 {
                h.with_device(|d, _| d.reset(Unit::CmuPeric0));
                assert_eq!(sys.retained(Unit::CmuPeric0, Reg::new(0x1810)), Some(7));
            }
            h.run(sys.resume(&map, &mut pmu, &h, early)).unwrap();
            assert_eq!(sys.state(), SleepState::Running);
            h.with_device(|d, _| {
                assert_eq!(d.word(Unit::Interrupt, interrupt), 0);
                assert_eq!(d.word(Unit::CmuPeric0, Reg::new(0x1810)), 7);
                assert_eq!(d.pmu(regs::SYSTEM_CTRL), if early { 0 } else { 1 << 14 });
                assert_eq!(
                    d.pmu(TOP_OUT),
                    if !early && mode.words() != 0 {
                        0x7a80
                    } else {
                        0
                    }
                );
                if mode != Mode::Sicd {
                    assert_eq!(d.word(Unit::Interrupt, INTR_BID_PEND.at(1, 256)), 2);
                    assert_eq!(
                        d.word(Unit::Interrupt, INTR_BID_PEND.at(2, 256)),
                        if early { 3 } else { 2 }
                    );
                }
            });
        }
    }
    assert!(Mode::from_id(13).is_err());
    assert!(system::early_wakeup(7, 7));
    assert!(!system::early_wakeup(u32::MAX, 0));
}
#[test]
fn optional_retention_vote() {
    use exynos_pd::{Unsupported, suspend::Modes};
    let modes = Modes {
        normal: Mode::Sleep as u8,
        pcie_on: Some(13),
    };
    assert_eq!(modes.select(None), Ok(Mode::Sleep));
    assert_eq!(modes.select(Some(false)), Ok(Mode::Sleep));
    assert_eq!(
        modes.select(Some(true)),
        Err(Error::Unsupported(Unsupported::Mode))
    );
    let alternate = Modes {
        pcie_on: Some(Mode::SlcMonitor as u8),
        ..modes
    };
    assert_eq!(alternate.select(Some(true)), Ok(Mode::SlcMonitor));
}
#[test]
fn conditional_restore() {
    let h = world(Domain::Mfc);
    let mut pmu = pmu(&h);
    let views = banks(&h, |u| Mode::Sleep.uses(u));
    let map = Banks::new(&views).unwrap();
    let mut storage = [0; Mode::Sleep.words()];
    let mut sys = System::new(Mode::Sleep, &mut storage, fast()).unwrap();
    let option = regs::CONTROLLER_OPTION;
    h.with_device(|d, _| {
        d.set(Unit::CmuCpu1, option, 0xa1);
        d.set(Unit::CmuCpu2, option, 0xa2);
    });
    pmu.write(Reg::new(0x1504), 1).unwrap();
    sys.prepare(&map, &mut pmu, &h).unwrap();
    assert_eq!(sys.retained(Unit::CmuCpu1, option), Some(0xa1));
    assert_eq!(sys.retained(Unit::CmuCpu2, option), None);
    h.with_device(|d, _| {
        d.reset(Unit::CmuCpu1);
        d.reset(Unit::CmuCpu2);
    });
    pmu.write(Reg::new(0x1504), 0).unwrap();
    pmu.write(Reg::new(0x1704), 1).unwrap();
    h.run(sys.resume(&map, &mut pmu, &h, false)).unwrap();
    h.with_device(|d, _| {
        assert_eq!(d.word(Unit::CmuCpu1, option), 0);
        assert_eq!(d.word(Unit::CmuCpu2, option), 0);
    });
}
#[test]
fn clock_provider_survives_sleep() {
    use exynos_cmu::{
        Bank, Cmu, Config, Controller, Demand, Provider, id::VDOUT_CLK_PERIC0_USI1_USI as SERIAL,
    };
    let h = world(Domain::Mfc);
    let mut pmu = pmu(&h);
    let views = banks(&h, |u| Mode::Sleep.uses(u));
    let map = Banks::new(&views).unwrap();
    let cmus = [(Unit::CmuPeric0, Cmu::Peric0), (Unit::CmuTop, Cmu::Top)]
        .map(|(u, c)| Bank::new(c, Window::new(h.mmio(), base(u)), u.bytes()).unwrap());
    let mut clock = Controller::new(&cmus, Config::LINUX).unwrap();
    h.with_device(|d, _| d.set(Unit::CmuTop, Reg::new(0x10ec), 1));
    clock.start(&h).unwrap();
    h.run(clock.request(&mut pmu, &h, SERIAL, Demand::Rate(50_000_000)))
        .unwrap();
    assert_eq!(clock.rate(SERIAL), Ok(50_000_000));
    let mut storage = [0; Mode::Sleep.words()];
    let mut sys = System::new(Mode::Sleep, &mut storage, fast()).unwrap();
    sys.prepare(&map, &mut pmu, &h).unwrap();
    h.with_device(|d, _| d.reset(Unit::CmuPeric0));
    h.run(sys.resume(&map, &mut pmu, &h, false)).unwrap();
    assert_eq!(clock.rate(SERIAL), Ok(50_000_000));
    h.run(clock.request(&mut pmu, &h, SERIAL, Demand::Off))
        .unwrap();
    clock.stop(&h).unwrap();
}

// Disconnect all windows when the specified register is next accessed.
// An intact map of the same model lets the host resume the operation.
struct LostAt(usize, core::cell::Cell<bool>);

impl LostAt {
    fn absent(&self, offset: usize) -> bool {
        if offset == self.0 {
            self.1.set(true);
        }
        self.1.get()
    }
}

impl probe::Plan for LostAt {
    fn read(&self, _: u64, offset: usize, _: hw::regmap::Width, read: impl FnOnce() -> u64) -> u64 {
        if self.absent(offset) {
            u64::from(u32::MAX)
        } else {
            read()
        }
    }
    fn write(&self, _: u64, offset: usize, _: hw::regmap::Width, value: u64) -> Option<u64> {
        (!self.absent(offset)).then_some(value)
    }
}

#[test]
fn incomplete_cmu_image_is_not_published() {
    interrupted_image(false);
}

#[test]
fn interrupted_cmu_restore_replays_the_unconfirmed_section() {
    interrupted_image(true);
}

fn interrupted_image(on_return: bool) {
    let h = world(Domain::Mfc);
    let mode = Mode::Sleep;
    let mut storage = [0; Mode::Sleep.words()];
    let mut sys = System::new(mode, &mut storage, fast()).unwrap();
    let good = banks(&h, |u| mode.uses(u));
    let map = Banks::new(&good).unwrap();
    let mut pmu = pmu(&h);
    let first = Unit::CmuMif0;
    let last = Unit::CmuMif3;
    let reg = Reg::new(0x0820);
    h.with_device(|d, _| {
        d.set(first, reg, u32::MAX);
        d.set(last, reg, 0x1234);
    });
    let lost = LostAt(base(last) + reg.offset, false.into());
    let mmio = probe::Faulty::new(h.mmio(), &lost);
    let views = Unit::ALL
        .iter()
        .copied()
        .filter(|&u| mode.uses(u))
        .map(|u| exynos_pd::Bank::new(u, Window::new(&mmio, base(u)), u.bytes()).unwrap())
        .collect::<Vec<_>>();
    let broken = Banks::new(&views).unwrap();
    let mut direct = syscon::Direct::new(&mmio, 0x4000);
    if !on_return {
        assert_eq!(sys.prepare(&broken, &mut direct, &h), Err(Error::Gone));
        assert!(lost.1.get());
        assert_eq!(sys.state(), SleepState::Running);
        assert_eq!(sys.retained(last, reg), None);
    }
    sys.prepare(&map, &mut pmu, &h).unwrap();
    assert_eq!(sys.retained(first, reg), Some(u32::MAX));
    assert_eq!(sys.retained(last, reg), Some(0x1234));
    h.with_device(|d, _| {
        d.reset(first);
        d.reset(last);
    });
    if on_return {
        assert_eq!(
            h.run(sys.resume(&broken, &mut direct, &h, true)),
            Err(Error::Gone)
        );
        assert!(lost.1.get());
        assert_eq!(sys.state(), SleepState::Restoring);
        assert_eq!(sys.retained(last, reg), Some(0x1234));
        assert_eq!(h.with_device(|d, _| d.word(last, reg)), 0);
    }
    h.run(sys.resume(&map, &mut pmu, &h, true)).unwrap();
    h.with_device(|d, _| {
        assert_eq!(d.word(first, reg), u32::MAX);
        assert_eq!(d.word(last, reg), 0x1234);
    });
}

#[test]
fn interrupted_wake_ack_retries_only_the_sampled_sources() {
    use exynos_pd::regs::INTR_BID_CLEAR;
    for group in [27, 31] {
        let h = world(Domain::Mfc);
        let good = banks(&h, |u| u == Unit::Interrupt);
        let map = Banks::new(&good).unwrap();
        let mut pmu = pmu(&h);
        let mut sys = System::new(Mode::Sicd, &mut [], fast()).unwrap();
        sys.prepare(&map, &mut pmu, &h).unwrap();
        let pending = INTR_BID_PEND.at(group, 256);
        let clear = INTR_BID_CLEAR.at(group, 256);
        h.with_device(|d, _| d.set(Unit::Interrupt, pending, 0x81));
        let lost = LostAt(base(Unit::Interrupt) + clear.offset, false.into());
        let mmio = probe::Faulty::new(h.mmio(), &lost);
        let views = [exynos_pd::Bank::new(
            Unit::Interrupt,
            Window::new(&mmio, base(Unit::Interrupt)),
            Unit::Interrupt.bytes(),
        )
        .unwrap()];
        let broken = Banks::new(&views).unwrap();
        let mut direct = syscon::Direct::new(&mmio, 0x4000);
        assert_eq!(
            h.run(sys.resume(&broken, &mut direct, &h, false)),
            Err(Error::Gone)
        );
        // A different source arrives after the first sample.
        h.with_device(|d, _| {
            assert_eq!(d.word(Unit::Interrupt, pending), 0x81);
            d.set(Unit::Interrupt, pending, 0xc1);
        });
        h.run(sys.resume(&map, &mut pmu, &h, false)).unwrap();
        assert_eq!(h.with_device(|d, _| d.word(Unit::Interrupt, pending)), 0x40);
    }
}
