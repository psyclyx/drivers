//! Serial oracle, Linux display masks and extended camera headers.
use mipi::{Crc, crc, ecc24, ecc26, repair26};
use proptest::prelude::*;

#[test]
fn all_single_and_double_error_positions() {
    let header = 0x4001_f037;
    assert_eq!(ecc26(header), 2);
    let word = 0x4201_f037;
    assert_eq!(repair26(word), Ok((word, None)));
    for i in 0..32 {
        let single = word ^ (1 << i);
        assert_eq!(repair26(single), Ok((word, Some(i))));
        for j in 0..i {
            let e = repair26(single ^ (1 << j)).unwrap_err();
            assert!(e != 0 && e.count_ones().is_multiple_of(2));
        }
    }
}
#[test]
fn payload_bit_order() {
    assert_eq!(crc(&[]), 0xffff);
    assert_eq!(crc(b"123456789"), 0x6f91);
    assert_eq!(
        Crc::INITIAL
            .extend(b"123456789")
            .extend(&[0x91, 0x6f])
            .value(),
        0
    );
}

proptest! {
    #[test]
    fn display_matches_sun6i(header in any::<u32>()){
        let mut check=0;
        for (i,mask) in [0xf1_2cb7,0xf2_555b,0x74_9a6d,0xb8_e38e,0xdf_03f0,0xef_fc00].into_iter().enumerate(){
            check|=(((header&mask).count_ones()&1) as u8)<<i;
        }
        prop_assert_eq!(ecc24(header),check);
    }
    #[test]
    fn arbitrary_chunks_match_serial(
        a in prop::collection::vec(any::<u8>(),0..81),b in prop::collection::vec(any::<u8>(),0..81)
    ){
        let mut expected=0xffffu16;
        for &v in a.iter().chain(&b){
            for i in 0..8{
                let bit=expected as u8 ^ (v>>i);
                expected=(expected>>1)^if bit&1==0{0}else{0x8408};
            }
        }
        prop_assert_eq!(Crc::INITIAL.extend(&a).extend(&b).value(),expected);
    }
    #[test]
    fn display_and_camera_repair(data in any::<u32>(),pos in 0..32u8){
        let raw=(data&0xc0ff_ffff)|(u32::from(ecc26(data))<<24);
        prop_assert_eq!(repair26(raw^(1<<pos)),Ok((raw,Some(pos))));
    }
}
