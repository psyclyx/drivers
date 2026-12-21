//! Clockless CS for external reset and wakeup.
mod common;
use common::*;
use exynos_usi::{Controller, Error, Invalid, Result, State, Unsupported, regs};
use exynos_usi_model::SPI_CONFIG;
use probe::{Faulty, Removal, audit};
use spi::{Client, Mode, Select};

#[test]
fn hold_is_exclusive_and_stop_releases() {
    let (s, mut c) = up(SPI_CONFIG);
    let mode3 = Client {
        mode: Mode::Mode3,
        ..SPI
    };
    let other = Client { cs: 1, ..mode3 };
    assert_eq!(c.set_cs(&s, other, true), Err(Unsupported::Select.into()));
    c.set_cs(&s, mode3, true).unwrap();
    assert_eq!(c.state(), State::Selected);
    assert_eq!(c.set_cs(&s, mode3, true), Err(Invalid::State.into()));
    assert_eq!(c.set_cs(&s, other, false), Err(Unsupported::Select.into()));
    assert_eq!(
        s.run(mode3.write(&mut c, &s, &[2])),
        Err(Invalid::State.into())
    );
    s.with_device(|m, _| assert_eq!(m.spi.active(), Some(SPI.cs)));
    c.set_cs(&s, mode3, false).unwrap();
    c.set_cs(&s, mode3, false).unwrap();
    assert_eq!(c.state(), State::Running);
    s.run(mode3.write(&mut c, &s, &[2])).unwrap();
    c.set_cs(&s, mode3, true).unwrap();
    c.stop(&s);
    s.with_device(|m, _| {
        assert!(m.spi.active().is_none());
        assert_eq!(m.spi.messages, [(0, vec![]), (0, vec![2]), (0, vec![])]);
    });
    let (s, mut uart) = up(UART);
    assert_eq!(uart.set_cs(&s, SPI, true), Err(Invalid::State.into()));
}

fn exercise(plan: &Removal) -> Result<()> {
    let s = world(SPI_CONFIG);
    let mut c = Controller::new(Faulty::new(s.mmio(), plan), fast(SPI_CONFIG))?;
    s.run(c.start(&s))?;
    c.set_cs(&s, SPI, true)?;
    c.set_cs(&s, SPI, false)?;
    c.stop(&s);
    let records = s.records();
    assert_eq!(audit::fences(&records, regs::SPI).count(), 0);
    assert_eq!(audit::sync(&records, regs::SPI).count(), 0);
    Ok(())
}
#[test]
fn clockless_removal() {
    let clean = Removal::after(u64::MAX);
    exercise(&clean).unwrap();
    let n = clean.accesses();
    println!("Clockless CS {n} accesses");
    assert!(n > 10);
    for i in 0..=n {
        let plan = Removal::after(i);
        let result = exercise(&plan);
        let expected = if plan.lost_reads() == 0 {
            Ok(())
        } else {
            Err(Error::Gone)
        };
        assert_eq!(result, expected, "i={i}");
    }
}
