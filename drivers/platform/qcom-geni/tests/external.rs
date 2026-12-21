//! Independent chip-select polarity, validation and release on GENI.
mod common;
use common::{SPI, fast, up, world};
use hw::{Kind, Mmio, time::us};
use probe::{Faulty, Removal, audit};
use qcom_geni::{Controller, Invalid, Protocol, regs};
use spi::{
    Client, Mode, Word,
    external::{Config, Preflight, Select, State},
};

pub(crate) const CFG: Config = Config {
    cs: SPI.cs,
    setup: us(5),
    hold: us(1),
};
fn run(plan: &Removal) -> Result<(), Kind> {
    let s = world(Protocol::Spi);
    let mut c =
        Controller::new(Faulty::new(s.mmio(), plan), fast(Protocol::Spi)).map_err(|e| e.kind())?;
    s.run(c.start(&s)).map_err(|e| e.kind())?;
    let mut sel = Select::new(CFG);
    for mode in [Mode::Mode3, Mode::Mode0] {
        let client = Client { mode, ..SPI };
        let mut edges = vec![];
        let mut port = sel.port(&mut c, |on| {
            assert_eq!(
                s.mmio().read(regs::SE_SPI_CPOL),
                u32::from(mode.cpol()) << 2
            );
            edges.push(on);
            Ok::<(), Kind>(())
        });
        let mut out = [0; 5];
        let result = s.run(client.write_read(&mut port, &s, &[1, 2], &mut out, 0x55));
        assert_eq!(sel.state(), State::Idle);
        if result.is_ok() || !edges.is_empty() {
            assert_eq!(edges, [true, false]);
        }
        result?;
        assert_eq!(out, [0x55; 5]);
    }
    s.run(c.stop(&s)).map_err(|e| e.kind())?;
    let records = s.records();
    assert_eq!(audit::fences(&records, regs::GENI).count(), 0);
    assert_eq!(audit::sync(&records, regs::GENI).count(), 0);
    Ok(())
}
#[test]
fn paired_modes_and_removal() {
    let clean = Removal::after(u64::MAX);
    run(&clean).unwrap();
    println!("External select {} accesses", clean.accesses());
    for i in 0..=clean.accesses() {
        let one = Removal::after(i);
        let result = run(&one);
        if one.lost_reads() == 0 {
            result.unwrap();
        } else {
            assert_eq!(result, Err(Kind::Gone), "i={i}");
        }
    }
}
#[test]
fn reject_before_driving() {
    let (s, mut c) = up(Protocol::Spi);
    let n = s.trace().len();
    for (client, word, bytes, reason) in [
        (SPI, Word::Byte, 1 << 24, Invalid::Length),
        (SPI, Word::Be16, 2, Invalid::Length),
        (Client { cs: 4, ..SPI }, Word::Byte, 2, Invalid::Select),
        (Client { max_hz: 1, ..SPI }, Word::Byte, 2, Invalid::Clock),
    ] {
        assert_eq!(c.preflight(client, word, bytes), Err(reason.into()));
    }
    assert_eq!(s.trace().len(), n);
}
