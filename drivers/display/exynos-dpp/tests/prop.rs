//! Storage layouts against explicit block grids and wide arithmetic.
mod common;
use common::{rgb, yuv};
use exynos_dpp::{Afbc, Channel, Frame, Layout, Plan, Sbwc, layout::filter};
use hw::BusAddr;
use proptest::prelude::*;
use scanout::{Format, Rect};
const VIDEO: Channel = Channel::Video(1);
proptest! {
    #[test]
    fn ratios(w in 16..=512_u32,h in 16..=512_u32){
        let mut l=rgb();
        l.dst=Rect::new(1,3,w,h);
        let p=Plan::calculate(VIDEO,&Frame::linear(&l)).unwrap();
        prop_assert_eq!(p.horizontal,(64<<20)/w);
        prop_assert_eq!(p.vertical,(64<<20)/h);
        for (s,d) in [(p.horizontal,w),(p.vertical,h)]{
            let expected=(3..=8_u32).filter(|n|n*64>8*d).count();
            prop_assert_eq!(filter(s),expected);
        }
    }
    #[test]
    fn sbwc_layout(ten:bool,small:bool,h in 16..=128_u32,block in 2..=6_u8){
        let mut l=yuv();
        let height=h*2;
        l.image.height=height;
        l.image.format=if ten{Format::P010}else{Format::Nv12};
        l.src=Rect::from_size(128,height);
        l.dst=l.src;
        let rows=if ten&&!small{height.div_ceil(8)*2}else{height.div_ceil(16)*4};
        let line=if ten{if small{640}else{768}}else{512};
        let byte_count=rows*line;
        l.image.planes[0].data.len=byte_count+64+16*rows+256;
        l.image.planes[1].data.addr=BusAddr(0x10_0000);
        l.image.planes[1].data.len=byte_count/2+64+8*rows+128;
        let layout=Layout::Sbwc(Sbwc{block,lossy:false,align32:small});
        let f=Frame{layout,..Frame::linear(&l)};
        let p=Plan::calculate(VIDEO,&f).unwrap();
        prop_assert_eq!(p.address,[0x1040+byte_count,0x1000,0x10_0040+byte_count/2,0x10_0000]);
        prop_assert_eq!(&p.stride[2..4],&[16,16]);
        l.image.planes[1].data.len-=1;
        let bad=Frame{layout,..Frame::linear(&l)};prop_assert!(Plan::calculate(VIDEO,&bad).is_err());
    }
    #[test]
    fn last_byte(addr in 0xffff_0000..=0xffff_ffff_u64){
        let mut l=rgb();
        l.image.planes[0].data.addr=BusAddr(addr);
        prop_assert_eq!(Plan::calculate(VIDEO,&Frame::linear(&l)).is_ok(),addr<=0xffff_c000);
    }
    #[test]
    fn reflections(x:bool,y:bool,rotate:bool){
        let mut l=yuv();
        l.transform.reflect_x=x;
        l.transform.reflect_y=y;
        l.transform.rotate=rotate;
        let p=Plan::calculate(VIDEO,&Frame::linear(&l)).unwrap();
        prop_assert_eq!((p.control>>4)&7,u32::from(x)+2*u32::from(y)+4*u32::from(rotate));
        prop_assert!(Plan::calculate(Channel::Graphics(0),&Frame::linear(&l)).is_err());
    }
}
#[test]
fn afbc_and_split() {
    let mut l = rgb();
    l.image.planes[0].data.len += 1024;
    let mut f = Frame::linear(&l);
    for shape in [Afbc::Square, Afbc::Wide, Afbc::ExtraWide] {
        f.layout = Layout::Afbc(shape);
        let p = Plan::calculate(VIDEO, &f).unwrap();
        assert_eq!(p.address[0], p.address[1]);
    }
    l.image.format = Format::Rgb(fb::Format::Argb2101010);
    let f = Frame {
        layout: Layout::Afbc(Afbc::Square),
        ..Frame::linear(&l)
    };
    assert!(Plan::calculate(VIDEO, &f).is_err());
    let mut l = yuv();
    l.image.format = Format::P010;
    let p = Plan::calculate(
        VIDEO,
        &Frame {
            layout: Layout::Split10,
            ..Frame::linear(&l)
        },
    )
    .unwrap();
    assert_eq!(p.address, [0x1000, 0x9000, 0x3100, 0xa100]);
    assert_eq!(p.format.dma, 27);
}

#[test]
fn afbc_ten_bit_extent() {
    let mut l = yuv();
    l.image.format = Format::P010;
    let check = |l: &scanout::Layer| {
        Plan::calculate(
            VIDEO,
            &Frame {
                layout: Layout::Afbc(Afbc::Wide),
                ..Frame::linear(l)
            },
        )
    };
    // Linux AFBC_10B_Y_SIZE with a small 128-byte header.
    l.image.width = 64;
    l.image.height = 32;
    l.src = Rect::from_size(64, 32);
    l.dst = l.src;
    l.image.planes[0].data.len = 128 + 8 * 512;
    check(&l).unwrap();
    l.image.planes[0].data.len -= 1;
    assert!(check(&l).is_err());
    // A 15-bit body would leave 12,800 bytes of this mapping missing.
    l.image.width = 640;
    l.image.height = 160;
    l.src = Rect::from_size(640, 160);
    l.dst = l.src;
    l.image.planes[0].data.len = 6400 + 400 * 480;
    assert!(check(&l).is_err());
    l.image.planes[0].data.len = 6400 + 400 * 512;
    check(&l).unwrap();
}
