//! Audit handoff and actual transfers on all three interfaces.
mod common;
use common::*;
use core::time::Duration;
use probe::{Faulty, Removal, audit};
use qcom_geni::{Controller, Error, Protocol, Result, regs::GENI};

fn run(p: Protocol, removal: &Removal) -> (World, Result<()>) {
    let s = world(p);
    let r = s
        .run_within(Duration::from_millis(80), async {
            let mut c = Controller::new(Faulty::new(s.mmio(), removal), fast(p))?;
            c.start(&s).await?;
            match p {
                Protocol::Spi => {
                    SPI.write_read(&mut c, &s, &[1, 2], &mut [0; 19], 255)
                        .await?;
                }
                Protocol::I2c { .. } => EEPROM.write_read(&mut c, &s, &[2], &mut [0; 22]).await?,
                Protocol::Uart { .. } => {
                    c.put(0xaa)?;
                    c.flush(&s).await?;
                }
            }
            c.stop(&s).await
        })
        .expect("hung");
    (s, r)
}
#[test]
fn audit_and_removal() {
    for p in [Protocol::Spi, I2C, UART] {
        let clean = Removal::after(u64::MAX);
        let (s, r) = run(p, &clean);
        r.unwrap();
        let records = s.records();
        assert_eq!(audit::fences(&records, GENI).count(), 0);
        assert_eq!(audit::sync(&records, GENI).count(), 0);
        assert!(clean.accesses() > 30);
        println!("{p:?} {} accesses", clean.accesses());
        for k in 0..=clean.accesses() {
            let plan = Removal::after(k);
            let (_, out) = run(p, &plan);
            match out {
                Ok(()) => assert_eq!(plan.lost_reads(), 0, "{p:?} {k}"),
                Err(e) => assert_eq!(e, Error::Gone, "{p:?} {k}"),
            }
        }
    }
}
