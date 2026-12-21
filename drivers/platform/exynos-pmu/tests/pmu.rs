//! Atomic aliases, sharing, monitor errors and wake masks.
use exynos_pmu::{Controller, Error, Fault, Gate, WakeMask, regs};
use exynos_pmu_model::{Firmware, PmuModel};
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};

#[test]
fn gates() {
    for gate in [
        Gate::Nfc,
        Gate::Display,
        Gate::Camera,
        Gate::Usb2,
        Gate::Usb3,
        Gate::Ufs,
        Gate::Pcie0,
        Gate::Pcie1,
    ] {
        let sim = Sim::new(PmuModel::default(), DMA_BASE);
        let mut c = Controller::new(sim.mmio(), Firmware(&sim), exynos_pmu_model::CONFIG);
        let reg = gate.field().0;
        sim.with_device(|d, _| d.set(reg, 0x200));
        c.acquire(gate).unwrap();
        c.acquire(gate).unwrap();
        assert!(c.enabled(gate).unwrap());
        c.release(gate).unwrap();
        sim.with_device(|d, _| {
            assert_eq!(d.calls.len(), 1);
            d.inject(-4);
        });
        assert_eq!(c.release(gate), Err(Error::Device(Fault::Firmware(-4))));
        c.release(gate).unwrap();
        sim.with_device(|d, _| assert_eq!(d.reg(reg), 0x200));
        assert!(c.release(gate).is_err());
    }
}
#[test]
fn handoff_and_wake() {
    let sim = Sim::new(PmuModel::default(), DMA_BASE);
    let mut c = Controller::new(sim.mmio(), Firmware(&sim), exynos_pmu_model::CONFIG);
    sim.with_device(|d, _| {
        d.set(regs::MIPI_PHY_CONTROL, 1);
        d.set(regs::PMU_CPU_IN.at(12, 128), 2);
    });
    assert!(c.cpu_on(7).unwrap());
    assert!(!c.cpu_on(6).unwrap());
    assert!(c.cpu_on(8).is_err());
    c.acquire(Gate::Display).unwrap();
    c.release(Gate::Display).unwrap();
    assert!(c.enabled(Gate::Display).unwrap());
    let mut mask = WakeMask::MASKED;
    mask.enable(18, true).unwrap();
    mask.enable(57, true).unwrap();
    assert!(mask.enable(192, true).is_err());
    c.prepare(mask).unwrap();
    sim.with_device(|d, _| {
        assert_eq!(d.calls.len(), 7);
        assert_eq!(d.reg(regs::EINT_WAKEUP_MASK), !(1 << 18));
        assert_eq!(d.reg(regs::EINT_WAKEUP_MASK.at(1, 4)), !(1 << 25));
        d.wake([0x31, 0xff]);
    });
    let status = c.wake_status().unwrap();
    assert!(status.rtc() && status.external());
    assert_eq!(status.0[1], 0xf0);
}
proptest! {
    #[test]
    fn mask(words in any::<[u32;3]>(),line in 0..96u8){
        let mut mask=WakeMask(words);
        mask.enable(line,true).unwrap();
        let i=usize::from(line/32);
        prop_assert_eq!(mask.0[i],words[i]&!(1<<(line%32)));
        mask.enable(line,false).unwrap();
        prop_assert_eq!(mask.0[i],words[i]|1<<(line%32));
    }
}

#[test]
fn ordered_watchdog_routing() {
    use watchdog::{Route, Router};
    let s = Sim::new(
        PmuModel::new(exynos_pmu_model::ModelConfig { reset: 2 }),
        DMA_BASE,
    );
    let mut c = Controller::new(s.mmio(), Firmware(&s), exynos_pmu_model::CONFIG);
    assert!(!c.reset_cause(0).unwrap());
    assert!(c.reset_cause(1).unwrap());
    assert!(c.route(2).is_err());
    s.with_device(|d, _| d.set(regs::CL1_NONCPU_OUT, 0x80));
    let armed = Route {
        count: true,
        reset: true,
    };
    c.set_route(1, armed).unwrap();
    assert_eq!(c.route(1), Ok(armed));
    s.with_device(|d, _| {
        assert_eq!(d.reg(regs::CL1_NONCPU_OUT), 0x90);
        assert_eq!(d.reg(regs::CL1_NONCPU_INT_EN), 4);
        assert_eq!(d.calls[0].args()[1] & 0xffff, 0xd520);
        assert_eq!(d.calls[1].args()[1] & 0xffff, 0xd544);
        d.inject(-2);
    });
    assert_eq!(
        c.set_route(1, Route::default()),
        Err(Fault::Firmware(-2).into())
    );
    assert_eq!(c.route(1), Ok(armed));
    c.set_route(1, Route::default()).unwrap();
    assert_eq!(c.route(1), Ok(Route::default()));
}
#[test]
fn conduit_errors() {
    let s = Sim::new(PmuModel::default(), DMA_BASE);
    let mut monitor = smccc_model::Model::default();
    monitor.status(0xffff_ffff_0000_0000);
    monitor.status(0xffff_fffe);
    monitor.replies.push_back(Err(hw::Kind::Gone));
    let mut c = Controller::new(s.mmio(), monitor, exynos_pmu_model::CONFIG);
    let gate = Gate::Camera;
    // This scripted conduit returns success without touching the PMU.
    assert_eq!(
        c.acquire(gate),
        Err(Fault::Readback(gate.field().0.offset).into())
    );
    assert_eq!(c.acquire(gate), Err(Fault::Firmware(-2).into()));
    assert_eq!(c.acquire(gate), Err(Error::Gone));
    assert!(c.gate_pending(gate));
    c.recover_gate(gate).unwrap();
    assert!(!c.gate_pending(gate));
    let mut frame = c.into_monitor().calls[0];
    assert_eq!(
        exynos_pmu::Call::decode(frame),
        Some(Gate::Camera.request(true))
    );
    frame[5] = 1;
    assert_eq!(exynos_pmu::Call::decode(frame), None);
}

#[test]
fn syscon_range_and_rejection() {
    use syscon::Syscon;
    let s = Sim::new(PmuModel::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), Firmware(&s), exynos_pmu_model::CONFIG);
    for off in [2, 0x4000, 0x8000, 0xc000, usize::MAX] {
        let r = hw::Reg::new(off);
        assert!(c.read(r).is_err());
        assert!(c.write(r, 0).is_err());
        assert!(c.update(r, 1, 0).is_err());
    }
    let r = regs::CLKOUT_PAD;
    s.with_device(|d, _| {
        assert_eq!(d.calls.len(), 0);
        d.inject(-2);
    });
    assert_eq!(c.update(r, 7, 6), Err(Error::Device(Fault::Firmware(-2))));
    assert_eq!(c.read(r), Ok(0));
    c.update(r, 7, 6).unwrap();
    assert_eq!(c.read(r), Ok(6));
    s.with_device(|d, _| d.vanish());
    assert_eq!(c.status(r), Err(hw::Kind::Gone));
    assert_eq!(c.write(r, 0), Err(Error::Gone));
}
proptest! {
    #[test]
    fn shared_register(old in any::<u32>(),mask in any::<u32>(),value in any::<u32>()){
        use syscon::Syscon;
        let s=Sim::new(PmuModel::default(),DMA_BASE);
        let mut c=Controller::new(s.mmio(),Firmware(&s),exynos_pmu_model::CONFIG);
        let r=regs::CLKOUT_PAD;
        let mask=mask & !(1<<16);
        c.write(r,old&!(1<<16)).unwrap();
        c.acquire(Gate::Nfc).unwrap();
        c.update(r,mask,value).unwrap();
        prop_assert!(c.enabled(Gate::Nfc).unwrap());
        prop_assert_eq!(c.read(r),Ok(syscon::merge(old|(1<<16),mask,value)));
        c.release(Gate::Nfc).unwrap();
        prop_assert_eq!(s.with_device(|d,_|d.calls.len()),mask.count_ones() as usize+3);
    }
}

#[test]
fn idle_and_suspend() {
    use cpuidle::exynos::{Route, Wake};
    let sim = Sim::new(PmuModel::default(), DMA_BASE);
    let cfg = exynos_pmu_model::CONFIG;
    let mut c = Controller::new(sim.mmio(), Firmware(&sim), cfg);
    let mask = WakeMask([1, 2, 3]);
    let idle = Route::Sicd([0x1234, 0x4567]);
    sim.with_device(|d, _| d.inject(-1));
    assert_eq!(c.arm(mask, idle), Err(Fault::Firmware(-1).into()));
    c.arm(mask, idle).unwrap();
    sim.with_device(|d, _| {
        assert_eq!(
            d.calls[1].args()[1] & 0x3fff,
            regs::WAKEUP_STAT.offset as u32
        );
        assert_eq!(
            d.calls[5].args()[1] & 0x3fff,
            regs::EINT_WAKEUP_MASK.offset as u32
        );
        d.wake([u32::MAX; 2]);
    });
    assert_eq!(c.wake_reason().unwrap().0, [0x1234, 0x4567]);
    c.arm(mask, Route::Suspend).unwrap();
    assert_eq!(c.wake_reason().unwrap().0, [0; 2]);
    sim.with_device(|d, _| {
        assert_eq!(
            d.calls[8].args()[1] & 0x3fff,
            regs::EINT_WAKEUP_MASK.offset as u32
        );
        d.wake([u32::MAX; 2]);
    });
    assert_eq!(c.wake_reason().unwrap().0, cfg.enables);
}
