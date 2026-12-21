//! Transport and PCM encoding invariants.
use dp::{Lanes, Link, Rate};
use exynos_dp::{
    Audio, Depth, Format, Sampling, aux,
    wire::{Transport, symbol_hz},
};
use hw::BusAddr;
use proptest::prelude::*;

proptest! {
    #[test]
    fn native_range_has_no_partial_tail(addr in 0u32..=0x10_0000,count in 0usize..=0x10_0000){
        prop_assert_eq!(aux::valid_range(addr,count),count>0&&u64::from(addr)+count as u64<=0x10_0000);
    }
    #[test]
    fn active_symbols_use_exact_khz(khz in 1u32..1_500_000,rate in 0usize..4,lanes in 0usize..3,depth in 0usize..3,
        spread in any::<bool>(),fec in any::<bool>()){
        let rate=[Rate::Rbr,Rate::Hbr,Rate::Hbr2,Rate::Hbr3][rate];
        let depth=[Depth::Six,Depth::Eight,Depth::Ten][depth];
        let lanes=[Lanes::One,Lanes::Two,Lanes::Four][lanes];
        let link=Link{rate,lanes,fec,spread,enhanced:true};
        let bw=u128::from(symbol_hz(link)/1000)*8*lanes as u128*if fec{976}else{1000}/1000;
        let input=u128::from(khz)*u128::from(depth.bpp());
        let result=Transport::new(link,khz,depth);
        prop_assert_eq!(result.is_ok(),input<=bw);
        if let Ok(t)=result{
            prop_assert_eq!(u128::from(t.whole)*1_000_000_000+u128::from(t.fraction),input*32*1_000_000_000/bw);
            prop_assert!(t.whole<=32&&t.fraction<1_000_000_000);
            prop_assert!((7..=9).contains(&t.threshold));
        }
    }
    #[test]
    fn audio_burst_and_packet_agree(n in 0u8..=12,format in 0usize..4,rate in 0usize..7){
        let format=[Format::Packed16,Format::Word16,Format::Word20,Format::Word24][format];
        let rate=[Sampling::Hz32000,Sampling::Hz44100,Sampling::Hz48000,Sampling::Hz88200,
            Sampling::Hz96000,Sampling::Hz176400,Sampling::Hz192000][rate];
        let f=Audio{channels:n,format,rate,allocation:0};
        let packet=f.packet();
        let fifo=f.fifo(BusAddr(0));
        let valid=(2..=8).contains(&n)&&(format!=Format::Packed16||n.is_multiple_of(2));
        prop_assert_eq!(valid,packet.is_ok());
        prop_assert_eq!(valid,fifo.is_ok());
        if let(Ok(p),Ok(peripheral))=(packet,fifo){
            prop_assert_eq!((p[0]&7)+1,n);
            prop_assert_eq!(p[1]>>2,rate as u8+1);
            prop_assert_eq!(peripheral.burst_bytes(),u32::from(n)*if format==Format::Packed16{2}else{4});
        }
    }
    #[test]
    fn arbitrary_cta_has_bounded_descriptors(data in any::<[u8;128]>()){
        let mut cta=data;
        cta[0]=2;
        let f=Audio::stereo(Sampling::Hz48000,Format::Word24);
        if f.supported(&cta){prop_assert!(cta[2]>=8);}
    }
}
#[test]
fn async_maud_is_rounded_at_the_actual_rate() {
    for (rate, expected) in [
        (Rate::Rbr, 9942),
        (Rate::Hbr, 5965),
        (Rate::Hbr2, 2983),
        (Rate::Hbr3, 1988),
    ] {
        assert_eq!(
            Sampling::Hz96000.mn(Link::new(rate, Lanes::Two)),
            [expected, 32768]
        );
    }
}
