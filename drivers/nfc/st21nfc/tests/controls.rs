//! Clock and GPIO control on real PMU and TLMM drivers.
use exynos_pmu::{
    Controller as Pmu, Gate,
    regs::{CLKOUT_PAD, PMU},
};
use exynos_pmu_model::{Firmware, PmuModel};
use gpio::{Bias, Level, Line};
use probe::{Faulty, Removal, audit};
use qcom_tlmm::{Controller as Tlmm, Mode, Pin, regs::TLMM};
use qcom_tlmm_model::TlmmModel;
use sim::{DMA_BASE, Sim};
use st21nfc::{
    ADDRESS, Config, Controller, Error, Invalid, Result,
    clock::{Pad, Route},
    irq::{IrqHandle, Mode as Delivery, Source},
    reset::Lines,
};
fn clocks(plan: &Removal) -> (Sim<PmuModel>, Result<()>) {
    let h = Sim::new(PmuModel::default(), DMA_BASE);
    h.with_device(|m, _| m.set(CLKOUT_PAD, 0x52));
    let mut pmu = Pmu::new(
        Faulty::new(h.mmio(), plan),
        Firmware(&h),
        exynos_pmu_model::CONFIG,
    );
    let direct = Pad::new(CLKOUT_PAD.offset, Route::Direct).unwrap();
    let request = Pad::new(CLKOUT_PAD.offset, Route::External).unwrap();
    let result = (|| {
        assert!(!direct.enable(&mut pmu, true)?.external);
        assert!(direct.status(&pmu)?.clock);
        assert!(!direct.enable(&mut pmu, false)?.clock);
        assert!(request.enable(&mut pmu, true)?.external);
        assert!(!request.enable(&mut pmu, false)?.external);
        assert_eq!(h.with_device(|d, _| d.reg(CLKOUT_PAD)), 0x52);
        Ok(())
    })();
    (h, result)
}
#[test]
fn clock_audit() {
    let plan = Removal::after(u64::MAX);
    let (h, r) = clocks(&plan);
    r.unwrap();
    let trace = h.records();
    assert_eq!(audit::fences(&trace, PMU).count(), 0);
    assert_eq!(audit::sync(&trace, PMU).count(), 0);
    println!("PMU {} accesses", plan.accesses());
    assert!(plan.accesses() > 4);
    for k in 0..=plan.accesses() {
        let p = Removal::after(k);
        match clocks(&p).1 {
            Ok(()) => assert_eq!(p.lost_reads(), 0),
            Err(e) => assert_eq!(e, Error::Gone),
        }
    }
}
#[test]
fn clock_ownership() {
    let h = Sim::new(PmuModel::default(), DMA_BASE);
    let mut pmu = Pmu::new(h.mmio(), Firmware(&h), exynos_pmu_model::CONFIG);
    let pad = Pad::new(CLKOUT_PAD.offset, Route::External).unwrap();
    assert!(Pad::new(CLKOUT_PAD.offset + 1, Route::Direct).is_err());
    pmu.acquire(Gate::Nfc).unwrap();
    assert!(pad.status(&pmu).unwrap().external);
    pmu.release(Gate::Nfc).unwrap();
    assert!(!pad.status(&pmu).unwrap().external);
    h.with_device(|m, _| m.inject(-1));
    assert!(pad.enable(&mut pmu, true).is_err());
    assert!(!pad.status(&pmu).unwrap().external);
    h.with_device(|m, _| m.vanish());
    assert_eq!(pad.enable(&mut pmu, true), Err(Error::Gone));
}
fn gone(e: qcom_tlmm::Error) -> Error {
    assert_eq!(e, qcom_tlmm::Error::Gone);
    Error::Gone
}
fn pins(plan: &Removal) -> (Sim<TlmmModel>, Result<()>) {
    let h = Sim::new(TlmmModel::default(), DMA_BASE);
    let regs = Faulty::new(h.mmio(), plan);
    let mut g = Tlmm::new(&regs);
    let handle = g.irq_handle();
    let result = h
        .run_within(hw::time::ms(300), async {
            let rst = Pin::new(22).unwrap();
            let irq = Pin::new(23).unwrap();
            let data = Line {
                pin: irq,
                active_low: false,
            };
            let pads = Lines {
                reset: Line {
                    pin: rst,
                    active_low: true,
                },
                data,
            };
            let input = IrqHandle { data, pidle: None };
            g.configure(rst, Mode::Output(true), Bias::None, 4)
                .map_err(gone)?;
            g.configure(irq, Mode::Input, Bias::None, 4).map_err(gone)?;
            let mut c = Controller::new(Config::new(ADDRESS));
            c.configure(&mut g, input, pads.reset)?;
            c.recover(pads, &mut g, &h).await?;
            // Read data-ready through the independent handle during
            // maintenance, which holds a mutable reset-line borrow.
            let mut target = st21nfc_model::St21::new(st21nfc_model::ModelConfig::default());
            let mut profile = [0; 30];
            profile[..6].copy_from_slice(&[1, 0, 0x20, 2, 25, 6]);
            target.queue(nci::Tag::Notification(nci::op::RESET), &profile);
            let mut bus = i2c_model::SimI2c::new(i2c_model::TargetBus::new().with(ADDRESS, target));
            let mut scratch = [0; 258];
            let mut io =
                st21nfc::Port::new(&mut bus, &h, &mut scratch).sample(data, |p| handle.level(p));
            h.with_device(|d, _| d.input(irq, true));
            let boot = c
                .maintenance(&mut g, pads.reset)
                .inspect(&mut io, |_| panic!())
                .await?;
            assert_eq!(boot.chip(), st21nfc::firmware::Chip::ST54L);
            h.with_device(|d, _| d.input(irq, false));
            c.handoff(&h);
            c.arm_pidle(&mut g, input)?;
            assert_eq!(c.arm_data(&mut g, input, Delivery::Level)?, Level::Armed);
            c.suspend(&g, &h, input)?;
            h.with_device(|d, _| d.input(irq, true));
            if let Some(event) = input.take_irq(&g, Source::Data)? {
                c.on_irq(event)?;
            }
            assert!(input.mask_data(&mut g)?.is_some());
            assert!(c.resume(&g, &h, input)?);
            assert_eq!(c.arm_data(&mut g, input, Delivery::Rising)?, Level::Pending);
            h.with_device(|d, _| d.input(irq, false));
            assert!(!c.resample(&g, input)?);
            assert_eq!(c.arm_data(&mut g, input, Delivery::Rising)?, Level::Armed);
            input.mask(&mut g)?;
            c.stop(&h);
            Ok(())
        })
        .expect("timed out");
    (h, result)
}
#[test]
fn recovery_retains_exclusive_irq_pin() {
    let h = Sim::new(TlmmModel::default(), DMA_BASE);
    let mut g = Tlmm::new(h.mmio());
    let reset = Line {
        pin: Pin::new(12).unwrap(),
        active_low: true,
    };
    let data = Line {
        pin: Pin::new(23).unwrap(),
        active_low: false,
    };
    for p in [reset, data] {
        g.configure(p.pin, Mode::Input, Bias::None, 4).unwrap();
    }
    let pads = Lines { reset, data };
    let input = IrqHandle { data, pidle: None };
    let mut c = Controller::new(Config::new(ADDRESS));
    let start = h.trace().len();
    for bad in [reset, data] {
        assert_eq!(
            c.configure(
                &mut g,
                IrqHandle {
                    pidle: Some(bad),
                    data
                },
                reset
            ),
            Err(Invalid::Pins.into())
        );
    }
    assert_eq!(c.configure(&mut g, input, data), Err(Invalid::Pins.into()));
    assert_eq!(h.trace().len(), start);
    c.configure(&mut g, input, reset).unwrap();
    assert_eq!(
        h.run_within(hw::time::ms(15), c.recover(pads, &mut g, &h)),
        None
    );
    assert!(c.irq_driven());
    let n = h.trace().len();
    c.stop(&h);
    assert_eq!(c.configure(&mut g, input, reset), Err(Invalid::Pins.into()));
    c.handoff(&h);
    assert_eq!(
        c.arm_data(&mut g, input, Delivery::Level),
        Err(Invalid::Interrupted.into())
    );
    assert_eq!(c.arm_pidle(&mut g, input), Err(Invalid::Interrupted.into()));
    assert_eq!(h.trace().len(), n);
    c.release_irq(&mut g, pads).unwrap();
    assert!(c.must_reset());
    h.run(c.recover(pads, &mut g, &h)).unwrap();
    c.handoff(&h);
    assert_eq!(c.arm_data(&mut g, input, Delivery::Level), Ok(Level::Armed));
}
#[test]
fn gpio_audit() {
    let plan = Removal::after(u64::MAX);
    let (h, r) = pins(&plan);
    r.unwrap();
    let trace = h.records();
    assert_eq!(audit::fences(&trace, TLMM).count(), 0);
    assert_eq!(audit::sync(&trace, TLMM).count(), 0);
    println!("GPIO {} accesses", plan.accesses());
    assert!(plan.accesses() > 10);
    for k in 0..=plan.accesses() {
        let p = Removal::after(k);
        match pins(&p).1 {
            Ok(()) => assert_eq!(p.lost_reads(), 0),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
