//! Register ordering and surprise removal on every access boundary.
use exynos_pmu::restart::{BootMode, Mirror};
use exynos_usi::{Controller, regs::HSI2C};
use exynos_usi_model::{I2C_CONFIG, ModelConfig, UsiModel};
use i2c_model::SimI2c;
use max77779::{Error, Scratch};
use max77779_model::SP;
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<UsiModel>, Result<(), Error>) {
    let s = Sim::new(
        UsiModel::new(ModelConfig {
            protocol: I2C_CONFIG.protocol,
        }),
        DMA_BASE,
    );

    let mut p = Scratch::new(SP, 0, 8).unwrap();
    let slot = Mirror::new(0).unwrap();
    let mut bus = SimI2c::new(max77779_model::ModelConfig::default().bus());
    s.run(slot.save(&mut p, &mut bus, &s, BootMode::Charge))
        .unwrap();
    s.with_device(|d, _| d.i2c = bus.bus);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut b = Controller::new(m, I2C_CONFIG).unwrap();
            b.start(&s).await.map_err(|e| {
                assert_eq!(e, exynos_usi::Error::Gone);
                Error::Gone
            })?;
            slot.save(&mut p, &mut b, &s, BootMode::Recovery).await?;
            assert_eq!(
                slot.load(&mut p, &mut b, &s).await?,
                Some(BootMode::Recovery)
            );
            b.stop(&s);
            Ok(())
        })
        .expect("hung");
    // Reconnect to the target independently of the missing adapter.
    let mut after = SimI2c::new(s.with_device(|d, _| core::mem::take(&mut d.i2c)));
    let mut words = [0; 8];
    s.run(p.read(&mut after, &s, 0, &mut words)).unwrap();
    assert_eq!(&words[4..], &[0xaa, 0x55, 0xaa, 0x55]);
    let raw = u32::from_le_bytes(words[..4].try_into().unwrap());
    if raw >> 31 != 0 {
        assert!(raw == BootMode::Charge.tagged() || raw == BootMode::Recovery.tagged());
    }
    if result.is_ok() {
        assert_eq!(raw, BootMode::Recovery.tagged());
    }
    (s, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, HSI2C).count(), 0);
    assert_eq!(audit::sync(&trace, HSI2C).count(), 0);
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
fn futures() {
    let h = hw::NopHal;
    let mut b = Controller::new(hw::testing::ZeroMmio, I2C_CONFIG).unwrap();
    let mut p = Scratch::new(SP, 0, 4).unwrap();
    let slot = Mirror::new(0).unwrap();
    {
        let f = slot.save(&mut p, &mut b, &h, BootMode::Recovery);
        hw::testing::assert_send(&f);
        println!("save {}", size_of_val(&f));
    }
    {
        let f = slot.load(&mut p, &mut b, &h);
        hw::testing::assert_send(&f);
        println!("load {}", size_of_val(&f));
    }
}
