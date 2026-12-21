//! Audit payload publication and surprise removal with both traffic directions.
mod common;
use common::{EEPROM, I2C, SPI, World, fast, world};
use probe::{Faulty, Removal, audit};
use qcom_geni::{DmaController, Error, Payloads, Protocol, Result, SeDma, regs::GENI};
fn run(protocol: Protocol, plan: &Removal) -> (World, Result<()>) {
    let s = world(protocol);
    let data = Payloads {
        tx: s.alloc(64, 64),
        rx: s.alloc(64, 64),
    };
    let result = s
        .run_within(hw::time::ms(50), async {
            let mut controller = DmaController::new(
                Faulty::new(s.mmio(), plan),
                SeDma::new(),
                &s,
                data,
                fast(protocol),
            )?;
            controller.start(&s).await?;
            if protocol == Protocol::Spi {
                SPI.write_read(&mut controller, &s, &[1, 2, 3], &mut [0; 12], 0xaa)
                    .await?;
            } else {
                EEPROM
                    .write_read(&mut controller, &s, &[18], &mut [0; 5])
                    .await?;
            }
            controller.stop(&s).await
        })
        .expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    for protocol in [I2C, Protocol::Spi] {
        let clean = Removal::after(u64::MAX);
        let (s, r) = run(protocol, &clean);
        r.unwrap();
        let records = s.records();
        assert_eq!(audit::fences(&records, GENI).count(), 0);
        assert_eq!(audit::sync(&records, GENI).count(), 0);
        println!("{protocol:?} {} accesses", clean.accesses());
        for k in 0..=clean.accesses() {
            let plan = Removal::after(k);
            match run(protocol, &plan).1 {
                Ok(()) => assert_eq!(plan.lost_reads(), 0, "{protocol:?} {k}"),
                Err(e) => assert_eq!(e, Error::Gone, "{protocol:?} {k}"),
            }
        }
    }
}
