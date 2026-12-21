//! Removal and tracing over handoff plus FIFO service.
mod common;
use common::*;
use exynos_usi::{Config, Controller, Error, Protocol, Result, regs};
use hw::time::ms;
use probe::{Faulty, Removal, audit};

fn run(cfg: Config, plan: &Removal) -> (World, Result<()>) {
    let s = world(cfg);
    let r = s
        .run_within(ms(150), async {
            let mut c = Controller::new(Faulty::new(s.mmio(), plan), fast(cfg))?;
            c.start(&s).await?;
            match cfg.protocol {
                Protocol::Spi { .. } => {
                    SPI.write_read(&mut c, &s, &[2], &mut [0; 70], 255).await?;
                }
                Protocol::I2c { .. } => {
                    EEPROM.write_read(&mut c, &s, &[10], &mut [0; 67]).await?;
                }
                Protocol::Uart { .. } => {
                    c.put(42)?;
                    c.flush(&s).await?;
                }
            }
            c.stop(&s);
            Ok(())
        })
        .expect("hung");
    (s, r)
}
#[test]
fn audit_and_removal() {
    for (cfg, map) in [
        (exynos_usi_model::SPI_CONFIG, regs::SPI),
        (exynos_usi_model::I2C_CONFIG, regs::HSI2C),
        (UART, regs::UART),
    ] {
        let plan = Removal::after(u64::MAX);
        let (s, r) = run(cfg, &plan);
        r.unwrap();
        let trace = s.records();
        assert_eq!(audit::fences(&trace, map).count(), 0);
        assert_eq!(audit::sync(&trace, map).count(), 0);
        assert!(plan.accesses() > 12);
        println!("{:?} {} accesses", cfg.protocol, plan.accesses());
        for k in 0..=plan.accesses() {
            let removal = Removal::after(k);
            match run(cfg, &removal).1 {
                Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
                Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
            }
        }
    }
}
