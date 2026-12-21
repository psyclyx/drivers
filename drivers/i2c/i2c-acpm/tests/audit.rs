//! Register ordering and surprise removal on every access boundary.
use gs_acpm::{Kind, regs::MBOX};
use gs_acpm_model::{CONFIG, Firmware, bind};
use i2c::{Addr, Client};
use i2c_acpm::{Config, Controller, Error};
use i2c_acpm_model::Speedy;
use i2c_model::{Eeprom, TargetBus};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
fn firmware() -> Firmware<Speedy> {
    let mut fw = Firmware::new(Speedy::default().with(
        0,
        TargetBus::new().with(Addr::new(0), Eeprom::from_fn(|i| i)),
    ));
    fw.add(6, Kind::Queue, 8, 4, true);
    fw
}

fn run(plan: &Removal) -> (Sim<Firmware<Speedy>>, Result<(), Error>) {
    let s = Sim::new(firmware(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut ipc = bind(&m, CONFIG).map_err(|e| {
                assert_eq!(e, gs_acpm::Error::Gone);
                Error::Gone
            })?;
            ipc.start(&s).map_err(|e| {
                assert_eq!(e, gs_acpm::Error::Gone);
                Error::Gone
            })?;
            let port = ipc.channel::<4, _>(6, &s).unwrap();
            let mut adapter = Controller::new(port, Config { channel: 0 })?;
            adapter.update(&s, Addr::new(0), 4, 7, 0xff).await?;
            assert_eq!(
                Client::new(Addr::new(0))
                    .read_reg8(&mut adapter, &s, 4)
                    .await?,
                7
            );
            Ok(())
        })
        .expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, MBOX).count(), 0);
    assert_eq!(audit::sync(&trace, MBOX).count(), 0);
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
