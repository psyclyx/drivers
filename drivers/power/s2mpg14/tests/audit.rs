//! Register ordering and surprise removal on every access boundary.
use probe::{Faulty, Removal, audit};
use s2mpg14::{Error, irq};
use s2mpg14_model::{Fault, ModelConfig, Parent};
use sim::{DMA_BASE, Sim};
const MAP: hw::RegMap = &[irq::SYSREG[0], irq::VGPIO[0]];

fn run(plan: &Removal) -> (Sim<Parent>, Result<(), Error>) {
    let s = Sim::new(
        Parent::new(ModelConfig {
            pending: 0x34,
            ibi: 0x102,
        }),
        DMA_BASE,
    );
    let m = Faulty::new(s.mmio(), plan);
    let result = (|| {
        if let Some(summary) = irq::take(&m, &m, 0x14)? {
            assert_eq!(summary.pending, 0x14);
            assert!(summary.asserted(s2mpg14::Chip::S2mpg14));
            assert!(summary.asserted(s2mpg14::Chip::S2mpg15));
        }
        assert_eq!(irq::take(&m, &m, 0x14)?, None);
        s.with_device(|dev, _| assert_eq!(dev.pending, 0x20));
        Ok(())
    })();
    (s, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, MAP).count(), 0);
    assert_eq!(audit::sync(&trace, MAP).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}

#[test]
fn parent_level_and_receiver_loss() {
    let cfg = ModelConfig {
        pending: 0x34,
        ibi: 0x102,
    };
    let s = Sim::new(Parent::new(cfg), DMA_BASE);
    let m = s.mmio();
    s.with_device(|dev, _| {
        assert_eq!(dev.config(), cfg);
        dev.inject(Some(Fault::Reassert(0x10)));
    });
    assert_eq!(irq::take(&m, &m, 0x14).unwrap().unwrap().pending, 0x14);
    assert!(s.irq_asserted());
    s.with_device(|dev, _| {
        assert_eq!(dev.pending, 0x30);
        dev.inject(Some(Fault::ReceiverGone));
    });
    assert_eq!(irq::take(&m, &m, 0x14), Err(Error::Gone));
    // The parent acknowledgement succeeded before the second mapping failed.
    s.with_device(|dev, _| {
        assert_eq!(dev.pending, 0x20);
        dev.vanish();
    });
    assert!(!s.irq_asserted());
    assert_eq!(irq::take(&m, &m, 0x20), Err(Error::Gone));
}

type Bus = gs_acpm_model::Firmware<i2c_acpm_model::Speedy>;
fn flags_run(plan: &Removal) -> (Sim<Bus>, Result<(), Error>) {
    use gs_acpm_model::{CONFIG, Firmware, bind};
    use i2c_acpm::{Config, Controller as Adapter};
    use i2c_acpm_model::Speedy;
    use s2mpg14::{Chip::S2mpg14, Controller, bank::RTC, calendar::Retained};
    use s2mpg14_model::{bank, bus, config};
    let mut main = bus(S2mpg14);
    bank(&mut main, RTC).reg[0x2d] = 0xab;
    let mut fw = Firmware::new(Speedy::default().with(0, main));
    fw.add(4, gs_acpm::Kind::Queue, 8, 4, true);
    let sim = Sim::new(fw, DMA_BASE);
    let mapped = Faulty::new(sim.mmio(), plan);
    let gone = |e| {
        assert_eq!(e, gs_acpm::Error::Gone);
        Error::Gone
    };
    let result = sim
        .run_within(hw::time::ms(1000), async {
            let mut ipc = bind(&mapped, CONFIG).map_err(gone)?;
            ipc.start(&sim).map_err(gone)?;
            let port = ipc.channel::<4, _>(4, &sim).unwrap();
            let mut adapter = Adapter::new(port, Config { channel: 0 }).unwrap();
            let mut pmic = Controller::new(config(S2mpg14));
            pmic.start(&mut adapter, &sim).await?;
            assert_eq!(pmic.retained(&mut adapter, &sim).await?, Retained::USB);
            let timeout = Retained::OVERCURRENT;
            assert_eq!(
                pmic.update_retained(&mut adapter, &sim, timeout, timeout)
                    .await?,
                Retained::MASK
            );
            pmic.update_retained(&mut adapter, &sim, Retained::USB, Retained::NONE)
                .await?;
            assert_eq!(pmic.retained(&mut adapter, &sim).await?, timeout);
            Ok(())
        })
        .expect("unbounded ACPM transaction");
    (sim, result)
}
#[test]
fn retained_acpm() {
    let plan = Removal::after(u64::MAX);
    let (sim, result) = flags_run(&plan);
    result.unwrap();
    let trace = sim.records();
    assert_eq!(audit::fences(&trace, gs_acpm::regs::MBOX).count(), 0);
    assert_eq!(audit::sync(&trace, gs_acpm::regs::MBOX).count(), 0);
    assert!(plan.accesses() > 2);
    println!("retained {} accesses", plan.accesses());
    for n in 0..=plan.accesses() {
        let removal = Removal::after(n);
        match flags_run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "cut {n}"),
            Err(e) => assert_eq!(e, Error::Gone, "cut {n}"),
        }
    }
}
