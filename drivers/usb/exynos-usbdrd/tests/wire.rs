//! Analogue field and data-path properties.
use dp::{Drive, Rate};
use exynos_usbdrd::{
    EusbTune, UsbTune,
    regs::eusb::{Rx, Tx},
    wire::{equalizer, mpllb},
};
use proptest::prelude::*;

proptest! {
    #[test]
    fn tune_fields_have_exact_widths(value in any::<u8>(),tx in any::<u32>(),rx in any::<u32>()){
        let v=EusbTune::Crossing(value).apply(Tx(tx),Rx(rx));
        prop_assert_eq!(v.is_some(),value<4);
        if let Some((a,b))=v{
            prop_assert_eq!(b.0,rx);
            prop_assert_eq!((tx^a.0)&!0x180,0);
            prop_assert_eq!(a.get(Tx::HS_XV),u32::from(value));
        }
        let v=EusbTune::Receive(value).apply(Tx(tx),Rx(rx));
        prop_assert_eq!(v.is_some(),value<8);
        if let Some((a,b))=v{
            prop_assert_eq!(a.0,tx);
            prop_assert_eq!((rx^b.0)&!0x700,0);
            prop_assert_eq!(b.get(Rx::HS_TUNE),u32::from(value));
        }
    }
    #[test]
    fn gen1_and_gen2_limits(v in any::<u8>(),detect in any::<u16>()){
        prop_assert_eq!(UsbTune::Pre1(v).valid(),v<64);
        prop_assert_eq!(UsbTune::Post2(v).valid(),v<64);
        prop_assert_eq!(UsbTune::Gain(v).valid(),v<16);
        prop_assert_eq!(UsbTune::RxTerm(v).valid(),v<8);
        prop_assert_eq!(UsbTune::Detect(detect).valid(),detect<1024);
    }
    #[test]
    fn display_taps_and_downspread(request in any::<u8>(),spread in any::<bool>()){
        let drive=Drive::request(request);
        for rate in [Rate::Rbr,Rate::Hbr,Rate::Hbr2,Rate::Hbr3]{
            let tx=equalizer(rate,drive);
            prop_assert_eq!(tx.main-tx.post,[21,31,43,62][usize::from(drive.swing())]);
            prop_assert_eq!(tx.post==0,drive.pre()==0);
            let p=mpllb(rate,spread);
            prop_assert_eq!(p.peak!=0,spread);
            prop_assert_eq!(p.step!=0,spread);
        }
    }
}
