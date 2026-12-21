//! PMU boot codes and EL3 failure handling.
use exynos_pmu::{Controller, Error, Fault, Invalid, regs::SYSIP_DAT0, restart::BootMode};
use exynos_pmu_model::{CONFIG, Firmware, PmuModel};
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};
const CODES: &[(u32, BootMode)] = &[
    (0x00, BootMode::Normal),
    (0x0a, BootMode::Charge),
    (0x50, BootMode::VerityCorrupted),
    (0x51, BootMode::Thermal),
    (0x52, BootMode::Update),
    (0xf9, BootMode::Rescue),
    (0xfa, BootMode::Fastboot),
    (0xfc, BootMode::Bootloader),
    (0xfd, BootMode::Factory),
    (0xff, BootMode::Recovery),
];
proptest! {
 #[test]
 fn codes(raw:u8,flags:u32){
 let code=u32::from(raw);
 let want=CODES.iter().find(|(k,_)|*k==code).map(|&(_,m)|m);
 prop_assert_eq!(BootMode::decode(code),want);
 prop_assert_eq!(BootMode::from_tagged(code|1<<31),want);
 prop_assert!(BootMode::from_tagged(code).is_none());
 if flags & 0x7fff_ff00 != 0 { prop_assert!(BootMode::from_tagged(flags).is_none()); }
 }
}
#[test]
fn record() {
    let s = Sim::new(PmuModel::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), Firmware(&s), CONFIG);
    for &(code, mode) in CODES {
        c.record_boot(SYSIP_DAT0, mode).unwrap();
        assert_eq!(s.with_device(|d, _| d.reg(SYSIP_DAT0)), code);
    }
    s.with_device(|d, _| d.inject(-5));
    assert_eq!(
        c.record_boot(SYSIP_DAT0, BootMode::Normal),
        Err(Error::Device(Fault::Firmware(-5)))
    );
    assert_eq!(s.with_device(|d, _| d.reg(SYSIP_DAT0)), 255);
    assert_eq!(
        c.record_boot(hw::Reg::new(5), BootMode::Normal),
        Err(Error::Invalid(Invalid::Offset(5)))
    );
    s.with_device(|d, _| d.vanish());
    assert_eq!(
        c.record_boot(SYSIP_DAT0, BootMode::Normal),
        Err(Error::Gone)
    );
}
