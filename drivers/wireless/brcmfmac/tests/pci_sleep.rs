//! Restore both Broadcom apertures before enabling endpoint DMA.
mod common;
use brcmfmac::{
    Error, Fault, Flow, Invalid, Slot,
    regs::config::{BAR0_WIN, BAR0_WIN2, BAR1_WIN, SUBSYSTEM_CONTROL},
};
use brcmfmac_model::Fault as Inject;
use common::*;
use hw::PciConfig;

#[test]
fn retained_d3_and_vendor_selectors() {
    let mut flows = [Flow::EMPTY; 2];
    let mut slots = [Slot::EMPTY; 8];
    let (s, mut d, p) = active(&mut flows, &mut slots);
    assert_eq!(d.save_pci(&p), Err(Invalid::State.into()));
    let fields = [BAR0_WIN, BAR0_WIN2, BAR1_WIN, SUBSYSTEM_CONTROL];
    let expected = fields.map(|f| p.read32(f));
    p.write32(0x10, 0x0120_0000);
    let cmd = p.read16(4);
    s.run(d.suspend(&s, |_| {})).unwrap();
    d.save_pci(&p).unwrap();
    assert!(d.controller().pci_saved());
    assert_eq!(p.read16(4) & 7, 0);
    assert_eq!(s.run(d.resume(&s)), Err(Invalid::State.into()));
    assert_eq!(s.run(d.stop(&s, &p)), Err(Invalid::State.into()));
    for f in fields {
        p.write32(f, 0);
    }
    p.write32(0x10, 0);
    d.restore_pci(&p).unwrap();
    assert_eq!(p.read16(4), cmd);
    assert_eq!(p.read32(0x10), 0x0120_0000);
    assert_eq!(fields.map(|f| p.read32(f)), expected);
    assert!(!d.controller().pci_saved());
    s.run(d.resume(&s)).unwrap();
    s.run(d.stop(&s, &p)).unwrap();
}
#[test]
fn rejected_aperture_can_retry_without_mastering() {
    let mut flows = [Flow::EMPTY; 2];
    let mut slots = [Slot::EMPTY; 8];
    let (s, mut d, p) = active(&mut flows, &mut slots);
    s.run(d.suspend(&s, |_| {})).unwrap();
    d.save_pci(&p).unwrap();
    p.write32(BAR1_WIN, 1);
    s.with_device(|m, _| m.inject(Inject::Window));
    assert!(matches!(
        d.restore_pci(&p),
        Err(Error::Device(Fault::Config {
            offset: BAR1_WIN,
            ..
        }))
    ));
    assert_eq!(p.read16(4) & 7, 0);
    assert!(d.controller().pci_saved());
    s.with_device(|m, _| m.inject(Inject::None));
    d.restore_pci(&p).unwrap();
    s.run(d.resume(&s)).unwrap();
}
#[test]
fn retained_function_removed() {
    let mut flows = [Flow::EMPTY; 2];
    let mut slots = [Slot::EMPTY; 8];
    let (s, mut d, p) = active(&mut flows, &mut slots);
    s.run(d.suspend(&s, |_| {})).unwrap();
    d.save_pci(&p).unwrap();
    s.with_device(|m, _| m.vanish());
    assert_eq!(d.restore_pci(&p), Err(Error::Gone));
    d.release_removed(&s);
    assert!(!d.controller().pci_saved());
}
