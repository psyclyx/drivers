//! Blend fields, windows, FIFO allocation and timing arithmetic.
mod common;
use exynos_decon::{
    Source, Window,
    ctrl::sram_word,
    mixer::{blend_words, color_words, mux, validate},
    quality::Grid,
    timing::{compressed_width, wake_cycles},
};
use proptest::prelude::*;
use scanout::{Alpha, Blend, Rect};
proptest! {
    #[test]
    fn ownership(a in 0..18_u8,b in 0..18_u8,ca in 0..18_u8,cb in 0..18_u8,mask:u16){
        let bounds=Rect::from_size(128,128);
        let windows=[Window::new(a,Source::Channel(ca),bounds),Window::new(b,Source::Channel(cb),bounds)];
        let valid=a<14&&b<14&&ca<14&&cb<14&&a!=b&&ca!=cb&&mask&(1<<a)!=0&&mask&(1<<b)!=0;
        prop_assert_eq!(validate(&windows,mask,bounds).is_ok(),valid);
        prop_assert_eq!(mux(ca).is_some(),ca<14);
    }
    #[test]
    fn packed_color(v:u32,ten:bool,opacity:u8,n in 0..3_usize){
        let (ar,gb)=color_words(v,ten);
        let shift=if ten{2}else{0};
        prop_assert_eq!(ar>>16,v>>24);
        prop_assert_eq!((ar&1023)>>shift,(v>>16)&255);
        prop_assert_eq!(gb>>(16+shift),(v>>8)&255);
        prop_assert_eq!((gb&1023)>>shift,v&255);
        let alpha=[Alpha::Opaque,Alpha::Premultiplied,Alpha::Coverage][n];
        let (control,coeff)=blend_words(Blend{alpha,opacity});
        prop_assert_eq!(control>>16,u32::from(opacity));
        prop_assert_eq!(coeff>>16,coeff&0xffff);
        prop_assert_eq!(coeff&0xff,if n==0{0}else{11});
    }
    #[test]
    fn fifo(w:u16,a:u8){
        let units=compressed_width(w);
        prop_assert_eq!(units,u32::from(w).div_ceil(3).next_multiple_of(2));
        let enable=(0..8).fold(0,|v,n|v|(u32::from(a>>n&1)<<(4*n)));
        prop_assert_eq!(sram_word(a),enable);
    }
    #[test]
    fn grids(w in 1..8191_u16,h in 1..8191_u16,fps in 1..=1000_u32,lead in 0..2000_u32){
        let grid=Grid::calculate(w,h).unwrap();
        prop_assert_eq!(grid.primary&0xffff,16384/u32::from(w).div_ceil(8));
        prop_assert_eq!(grid.secondary>>16,32768/u32::from(h).div_ceil(16));
        prop_assert_eq!(grid.cdf&0xfff0_c000,0);
        let cycles=(1_000_000/fps).checked_sub(lead).filter(|n|*n>0).map(|n|26*n);
        prop_assert_eq!(wake_cycles(fps,lead),cycles);
    }
}
