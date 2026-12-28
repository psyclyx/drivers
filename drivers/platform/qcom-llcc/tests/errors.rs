//! ECC reports and read counters.
mod common;
use common::{edac, world};
use hw::Mmio;
use qcom_llcc::{Edac, Error, Fault, Invalid, Pmu, pmu::CANOE_CPUS};
use qcom_llcc_model::{ANY, Injection, LAGG};

fn error(bank: usize, tag: bool, double: bool, way: u8) -> Injection {
    Injection::Ecc {
        bank,
        tag,
        double,
        way,
    }
}
#[test]
fn errors_of_several_banks_survive_the_common_clear() {
    let s = world();
    let m = s.mmio();
    let e = edac(&m);
    e.enable().unwrap();
    assert!(!s.irq_asserted());
    assert!(e.take_irq().unwrap().is_empty());
    s.with_device(|d, _| {
        d.inject(error(0, false, false, 5));
        d.inject(error(0, false, false, 6));
        d.inject(error(3, true, false, 1));
        d.inject(error(3, true, true, 9));
    });
    assert!(s.irq_asserted());
    let r = e.take_irq().unwrap();
    let data = r.0[0].data.corrected.unwrap();
    assert_eq!((data.count, data.ways), (2, 0x60));
    assert_eq!(data.syndrome[0], 0x5a06);
    let tag = r.0[3].tag;
    assert_eq!(tag.corrected.unwrap().ways, 2);
    assert_eq!(tag.uncorrected.unwrap().ways, 1 << 9);
    assert!(r.is_fatal());
    assert!(!s.irq_asserted());
    assert!(e.take_irq().unwrap().is_empty());
}
#[test]
fn a_wrong_bank_count_is_an_error() {
    let s = world();
    let m = s.mmio();
    let e = Edac::new([m.window(0), m.window(0)], m.window(ANY));
    assert_eq!(e.enable(), Err(Fault::Banks(4).into()));
}
#[test]
fn reads_add_up_over_samples() {
    let s = world();
    let m = s.mmio();
    let mut p = Pmu::new(m.window(LAGG), CANOE_CPUS);
    p.enable(0).unwrap();
    // CPU 0 has counter 2. Counter 0 belongs to CPU 6, which is off.
    s.with_device(|d, _| {
        d.reads(2, 100);
        d.reads(0, 7);
    });
    assert_eq!(p.sample(0), Ok(800));
    s.with_device(|d, _| d.reads(2, 0xff_ffff));
    assert_eq!(p.sample(0), Ok(800 + 0xff_ffff * 8));
    assert_eq!(p.sample(6), Ok(0));
    p.disable(0).unwrap();
    s.with_device(|d, _| d.reads(2, 5));
    assert_eq!(p.sample(0), Ok(800 + 0xff_ffff * 8));
    assert_eq!(p.sample(8), Err(Invalid::Cpu(8).into()));
    s.with_device(|d, _| d.vanish());
    assert_eq!(p.sample(0), Err(Error::Gone));
}
