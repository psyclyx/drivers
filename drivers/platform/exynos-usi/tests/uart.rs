//! Running USI serial adapter, dynamic line settings and removal.
mod common;
use common::*;
use exynos_usi::{Config, Controller, Error, Fault, Invalid, Protocol, Result, regs};
use hw::{
    Mmio, NopHal,
    testing::{ZeroMmio, assert_send},
    time::ms,
};
use probe::{Faulty, Removal, audit};
use uart::{Flow, Line, Uart};

const RADIO: Config = Config::zumapro(
    Protocol::Uart {
        baud: 115_200,
        flow: true,
        debug: false,
    },
    96_000_000,
);

#[test]
fn line_switch_and_character_fault() {
    let (s, mut c) = up(RADIO);
    let m = s.mmio();
    let line = Line::new(3_000_000, Flow::Hold);
    s.run(c.set_line(&s, line)).unwrap();
    assert_eq!(m.read(regs::S3C2410_UMCON) & 0x11, 0);
    assert_eq!(m.read(regs::S3C2410_UBRDIV), 1);
    assert_eq!(m.read(regs::S3C2443_DIVSLOT), 0);
    assert_eq!(c.write(&[0xff, 0x55]), Ok(2));
    assert_eq!(c.tx_idle(), Ok(true));
    s.with_device(|m, _| {
        assert_eq!(m.console, [0xff, 0x55]);
        m.receive(0xff, 0);
        m.receive(0x15, 2);
        m.receive(0x20, 0);
    });
    s.run(c.set_line(
        &s,
        Line {
            flow: Flow::Ready,
            ..line
        },
    ))
    .unwrap();
    assert_eq!(m.read(regs::S3C2410_UMCON) & 0x11, 1);
    let mut bytes = [0; 3];
    assert_eq!(c.read(&mut bytes[..1]), Ok(1));
    assert_eq!(bytes[0], 255);
    assert_eq!(c.read(&mut bytes), Err(Error::Device(Fault::Line(2))));
    assert_eq!(c.read(&mut bytes), Ok(1));
    assert_eq!(bytes[0], 32);
    s.run(c.set_line(
        &s,
        Line {
            flow: Flow::RtsCts,
            ..line
        },
    ))
    .unwrap();
    assert_eq!(m.read(regs::S3C2410_UMCON) & 0x11, 16);
    assert_eq!(
        s.run(c.set_line(&s, Line::new(0, Flow::Ready))),
        Err(Error::Invalid(Invalid::Clock))
    );
    assert_eq!(m.read(regs::S3C2410_UMCON) & 0x11, 16);
    c.stop(&s);
    assert_eq!(c.write(&[]), Err(Error::Invalid(Invalid::State)));
}

fn exercise(plan: &Removal) -> Result<()> {
    let s = world(RADIO);
    let r = s
        .run_within(ms(20), async {
            let mut c = Controller::new(Faulty::new(s.mmio(), plan), fast(RADIO))?;
            c.start(&s).await?;
            c.set_line(&s, Line::new(4_000_000, Flow::RtsCts)).await?;
            c.write(&[1, 2, 3])?;
            s.with_device(|m, _| m.receive(0xff, 0));
            let mut byte = [0];
            c.read(&mut byte)?;
            assert_eq!(byte, [255]);
            c.tx_idle()?;
            c.stop(&s);
            Ok(())
        })
        .expect("bounded");
    assert_eq!(audit::fences(&s.records(), regs::UART).count(), 0);
    assert_eq!(audit::sync(&s.records(), regs::UART).count(), 0);
    r
}
#[test]
fn adapter_removal() {
    let clean = Removal::after(u64::MAX);
    exercise(&clean).unwrap();
    println!("serial accesses {}", clean.accesses());
    for k in 0..=clean.accesses() {
        let plan = Removal::after(k);
        let expected = exercise(&plan);
        if plan.lost_reads() != 0 {
            assert_eq!(expected, Err(Error::Gone), "{k}");
        } else {
            expected.unwrap();
        }
    }
}
#[test]
fn line_send() {
    let mut c = Controller::new(ZeroMmio, RADIO).unwrap();
    let h = NopHal::new();
    let f = c.set_line(&h, Line::new(3_000_000, Flow::RtsCts));
    assert_send(&f);
    println!("set_line {}", size_of_val(&f));
}
