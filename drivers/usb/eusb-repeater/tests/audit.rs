//! Removal on every register access of a real HSI2C adapter.
mod common;
use common::{ADDRESS, TUNES};
use eusb_repeater::{Config, Controller, Error};
use eusb_repeater_model::{ModelConfig, Repeater};
use exynos_usi::regs::HSI2C;
use exynos_usi_model::{I2C_CONFIG, UsiModel};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn transport(e: exynos_usi::Error) -> Error {
    assert_eq!(e, exynos_usi::Error::Gone);
    Error::Gone
}

#[test]
fn every_mmio_boundary() {
    let run = |k| {
        let mut adapter = UsiModel::new(exynos_usi_model::ModelConfig {
            protocol: I2C_CONFIG.protocol,
        });
        // This wire-level USI model clocks the target one byte at a time,
        // without propagating wall time. SimI2c checks readiness separately.
        adapter.i2c = Repeater::new(ModelConfig {
            ready: core::time::Duration::ZERO,
            ..ModelConfig::default()
        })
        .bus(ADDRESS);
        let s = Sim::new(adapter, DMA_BASE);
        let remove = Removal::after(k);
        let bar = Faulty::new(s.mmio(), &remove);
        let result = s
            .run_within(hw::time::ms(80), async {
                let mut bus = exynos_usi::Controller::new(bar, I2C_CONFIG).map_err(transport)?;
                bus.start(&s).await.map_err(transport)?;
                let mut c = Controller::new(Config::new(ADDRESS, &TUNES[..1]))?;
                c.supply(&mut bus, &s, true, true).await?;
                c.start(&mut bus, &s).await?;
                c.stop(&mut bus, &s).await?;
                bus.stop(&s);
                Ok(())
            })
            .expect("bounded");
        if remove.lost_reads() > 0 {
            assert_eq!(result, Err(Error::Gone), "k={k}");
        } else {
            result.unwrap();
            let records = s.records();
            assert!(audit::fences(&records, HSI2C).next().is_none());
            assert!(audit::sync(&records, HSI2C).next().is_none());
        }
        remove.accesses()
    };
    let n = run(u64::MAX);
    assert!(n > 10);
    for k in 0..=n {
        run(k);
    }
}
