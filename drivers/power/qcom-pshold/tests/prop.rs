//! Route programming and persistence compared to a byte reference.
use proptest::prelude::*;
use qcom_pshold::{Config, Controller, Mode, Reason, Request, Storage, Trigger};
use qcom_pshold_model::{Model, ModelConfig, PRIMARY, Pon, windows};
use sim::{DMA_BASE, Sim};
const REASONS: [(Reason, u32, u8); 7] = [
    (Reason::Normal, 0x7766_5501, 0),
    (Reason::Bootloader, 0x7766_5500, 2),
    (Reason::Recovery, 0x7766_5502, 1),
    (Reason::Rtc, 0x7766_5503, 3),
    (Reason::VerityCorrupted, 0x7766_5508, 4),
    (Reason::VerityEnforcing, 0x7766_5509, 5),
    (Reason::KeysClear, 0x7766_550a, 6),
];
#[test]
fn triggers() {
    for (source, mask) in [
        (Trigger::Rtc, 4),
        (Trigger::DcCharger, 8),
        (Trigger::UsbCharger, 16),
        (Trigger::Pon1, 32),
        (Trigger::Cable, 64),
        (Trigger::PowerKey, 128),
    ] {
        assert_eq!(source.field(), (0x80, mask));
    }
    assert_eq!(Trigger::MomentaryLoss.field(), (0x7f, 128));
}
proptest! {
 #[test]
 fn reset(index in 0usize..8,spare:u8,id:u8,warm:bool,legacy:bool,retained:bool,subtype in prop::sample::select(vec![4u8,5,8,9])){
 let cfg=ModelConfig{spare,subtype,..ModelConfig::default()};
 let mut b=cfg.bus();
 let (reason,expected,small)=REASONS.get(index).copied().unwrap_or((Reason::Oem(id),0x6f65_6d00+u32::from(id),0));
 prop_assert_eq!(Reason::decode(expected),Some(reason));
 let s=Sim::new(Model::new(cfg),DMA_BASE);
 let m=s.mmio();
 let (hold,imem)=windows(&m);
 let storage=if retained{Storage::spare(PRIMARY,legacy)}else{Storage::none()};
 let mut c=Controller::new(hold,imem,storage,Config::single(PRIMARY)).unwrap();
 s.run(c.start(&mut b,&s)).unwrap();
 let r=Request::reboot(Some(reason),warm,c.persistent());
 prop_assert_eq!(r.mode,if warm||!retained{Mode::Warm}else{Mode::Hard});
 s.run(c.prepare(&mut b,&s,r)).unwrap();
 let p=b.target::<Pon>(PRIMARY).unwrap();
 let next=if legacy{spare%4+4*small}else{spare%2+2*small};
 prop_assert_eq!(p.page[0x8f],if retained{next}else{spare});
 prop_assert_eq!(p.route(),[if warm||!retained{0x91}else{0x97},0x99]);
 prop_assert_eq!(s.with_device(|d,_|d.word),expected);
 s.run(c.cancel(&mut b,&s)).unwrap();
 let p=b.target::<Pon>(PRIMARY).unwrap();
 prop_assert!(p.valid);
 prop_assert_eq!(p.page[0x8f],spare);
 prop_assert_eq!(p.route(),[0x91,0x99]);
 prop_assert_eq!(s.with_device(|d,_|d.word),cfg.word);
 }
}
