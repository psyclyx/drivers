//! Pitched memory, rotation and scaling against wide arithmetic.
use hw::{BusAddr, Segment, dma::HostDma};
use proptest::prelude::*;
use scanout::{Format, Image, Invalid, Layer, Plane, Rect};

fn plane(bytes: u32, pitch: u32) -> Plane {
    Plane::new(Segment::new(BusAddr(0), bytes), pitch)
}
proptest! {
    #[test]
    fn pitches(w in 1..65536_u32,h in 1..65536_u32,pitch in 1..100_000_u32,len:u32,addr:u32){
        let p=Plane::new(Segment::new(BusAddr(u64::from(addr)),len),pitch);
        let n=u64::from(h)*u64::from(pitch);
        let valid=w<=pitch&&n<=u64::from(len)&&u64::from(addr)+n<=(1<<32);
        prop_assert_eq!(p.rows(u64::from(w),h,u64::from(u32::MAX)).is_ok(),valid);
    }
    #[test]
    fn chroma_planes(w in 2..200_u32,h in 2..200_u32,chroma in 0..30000_u32,kind in 0..5_usize){
        let (format,stride,rows,planes)=[(Format::Nv12,w,h/2,2),(Format::Nv61,w,h,2),(Format::P010,2*w,h/2,2),(Format::Yuv420,w/2,h/2,3),(Format::Yuyv,0,0,1)][kind];
        let img=Image{width:w,height:h,format,planes:[plane(w*h*2,w*2),plane(chroma,stride),plane(chroma,stride),Plane::EMPTY]};
        let aligned=w%2==0 && (kind==1||kind==4||h%2==0);
        prop_assert_eq!(format.planes(),planes);
        prop_assert_eq!(img.check_linear(u64::MAX).is_ok(),aligned&&chroma>=stride*rows);
    }
    #[test]
    fn scales(x in -10..400_i32,y in -10..400_i32,w in 0..600_u32,h in 0..600_u32,rotate:bool,up in 1..5_u32,down in 1..5_u32){
        let geo=fb::Geometry::packed(64,128,fb::Format::Xrgb8888).unwrap();
        let mut layer=Layer::full(Image::rgb(geo,Segment::new(BusAddr(0),32768)));
        layer.dst=Rect::new(x,y,w,h);
        layer.transform.rotate=rotate;
        let (s,t)=if rotate{(128,64)}else{(64,128)};
        prop_assert_eq!(layer.check(Rect::from_size(400,400),up,down).is_ok(),x>=0&&y>=0&&x+i32::try_from(w).unwrap()<=400&&y+i32::try_from(h).unwrap()<=400&&s<=w*down&&w<=s*up&&t<=h*down&&h<=t*up);
    }
}
#[test]
fn prepare_complete() {
    let d = HostDma::new([0u8; 128], BusAddr(0x8000));
    let p = Plane::prepare(&d, 32, 96, 16).unwrap();
    assert_eq!(p.data.addr, BusAddr(0x8020));
    p.complete(&d).unwrap();
    assert_eq!(Plane::prepare(&d, 33, 96, 16), Err(Invalid::Mapping));
    assert_eq!(plane(4, 4).complete(&d), Err(Invalid::Mapping));
    let edge = HostDma::new([0u8; 32], BusAddr(u64::MAX - 4));
    assert_eq!(Plane::prepare(&edge, 1, 6, 1), Err(Invalid::Address));
    assert!(Plane::prepare(&edge, 1, 4, 1).is_ok());
}
