//! Stable display fields, transient reset and removal.
use dsi::handoff::{Error, Setup};
use hw::{Mmio, Reg};
use sim::{Access, DMA_BASE, FlatRegs, Sim};

const CONTROL: Reg<u32> = Reg::new(0);
const ENABLE: Reg<u32> = Reg::new(4);

fn configure(m: &Setup<impl Mmio>) -> Result<(), Error> {
    m.transient(ENABLE, 1);
    m.write(CONTROL, 0x65)?;
    m.update(ENABLE, 0x1c, 0xfc)?;
    m.window(8).set(CONTROL, 0xff, 0x32)
}

#[test]
fn live_fields_ignore_volatility_and_never_write() {
    let s = Sim::new(FlatRegs::new(16), DMA_BASE);
    let m = s.mmio();
    configure(&Setup::Program(&m)).unwrap();
    assert_eq!(m.read(ENABLE), 0x1d);
    assert_eq!(m.read(Reg::<u32>::new(8)), 0x32);
    m.write(ENABLE, 0x9c);
    m.write(Reg::<u32>::new(8), 0x432);
    let start = s.trace().len();
    let live = Setup::Verify(&m);
    configure(&live).unwrap();
    assert_eq!(live.update(ENABLE, 4, 0), Err(Error::Mismatch(ENABLE)));
    assert_eq!(live.write(CONTROL, 0x64), Err(Error::Mismatch(CONTROL)));
    assert_eq!(s.trace().len(), start + 5);
    assert!(
        s.trace()[start..]
            .iter()
            .all(|a| matches!(a, Access::Read { .. }))
    );
}

#[test]
fn removal_is_not_a_successful_masked_comparison() {
    let s = Sim::new(FlatRegs::new(16), DMA_BASE);
    let m = s.mmio();
    m.write(CONTROL, u32::MAX);
    let start = s.trace().len();
    for setup in [Setup::Program(&m), Setup::Verify(&m)] {
        assert_eq!(setup.update(CONTROL, 0xff, 0xff), Err(Error::Gone));
    }
    assert_eq!(s.trace().len(), start + 2);
    assert_eq!(m.read(CONTROL), u32::MAX);
}
