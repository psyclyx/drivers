//! SMFC geometry and register preparation properties.
use exynos_smfc::{
    Bursts, Error, Format, Image, Invalid, Layout, Plane, Quantization, Rect, Sampling, Stream,
    Unsupported, Variant, capacity, image::sampling_bits, wire::selectors,
};
use hw::{BusAddr, Segment};
use jpeg::Frame;
use proptest::prelude::*;

fn segment(a: u64, n: u32) -> Segment {
    Segment::new(BusAddr(a), n)
}

#[test]
fn dma_edges_and_overlap() {
    let bottom = segment(0, 1);
    let end = segment(u64::from(u32::MAX), 1);
    let valid = Layout::new(bottom, end).unwrap();
    assert_eq!(valid.input(), bottom);
    assert_eq!(valid.output(), end);
    for bad in [
        segment(0, 0),
        segment(1 << 32, 1),
        segment(u64::MAX, 2),
        segment(u64::from(u32::MAX), 2),
    ] {
        assert_eq!(
            Layout::new(bottom, bad),
            Err(Error::Invalid(Invalid::Buffer))
        );
    }
    assert_eq!(
        Layout::new(bottom, segment(0, 2)),
        Err(Error::Invalid(Invalid::Overlap))
    );
    assert!(Layout::new(bottom, segment(1, u32::MAX)).is_ok());
}

#[test]
fn padded_planar_crop() {
    let mut raw = Image::packed(Format::Yuv420, 32, 20, 0).unwrap();
    raw.planes = [
        Plane {
            offset: 3,
            stride: 36,
        },
        Plane {
            offset: 750,
            stride: 18,
        },
        Plane {
            offset: 1000,
            stride: 19,
        },
    ];
    let crop = Rect {
        left: 4,
        top: 6,
        width: 18,
        height: 12,
    };
    let p = raw.addresses(crop, 1200).unwrap();
    assert_eq!(p.map(|a| a.initial), [220, 56, 59]);
    assert_eq!(p.map(|a| a.skip), [18, 9, 10]);
    assert_eq!(p.map(|a| a.rows), [12, 6, 6]);
    assert_eq!(p.map(|a| a.row), [18, 9, 9]);
    assert!(raw.addresses(Rect { left: 3, ..crop }, 1200).is_err());
    assert!(raw.addresses(Rect { top: 10, ..crop }, 1200).is_err());
    assert!(raw.addresses(crop, 1189).is_err());
    raw.planes[1].offset = 722;
    assert_eq!(
        raw.addresses(crop, 1200),
        Err(Error::Invalid(Invalid::Overlap))
    );
    raw.planes[1].stride = 15;
    assert_eq!(
        raw.addresses(crop, 1200),
        Err(Error::Invalid(Invalid::Geometry))
    );
}

#[test]
fn formats_and_sampling_are_distinct() {
    for (i, f) in Format::ALL.iter().copied().enumerate() {
        assert!(!Format::ALL[..i].iter().any(|s| s.bits() == f.bits()));
        assert_eq!(f.bits() & 0x0700_0000, 0);
        assert!(f.check_sampling(f.sampling()).is_ok());
        let raw = Image::packed(f, 16368, 16368, 0).unwrap();
        raw.addresses(raw.full(), u32::MAX).unwrap();
        assert!(Image::packed(f, 16369, 8, 0).is_err());
        assert!(Image::packed(f, 8, 7, 0).is_err());
        assert!(Image::packed(f, 8, 8, u32::MAX - 1).is_err());
    }
    assert_eq!(
        Format::Nv12.check_sampling(Sampling::Y422),
        Err(Error::Unsupported(Unsupported::Sampling))
    );
    assert_eq!(
        Format::Yuyv.check_sampling(Sampling::Y422V),
        Err(Error::Unsupported(Unsupported::Sampling))
    );
    let samplings = [
        Sampling::Gray,
        Sampling::Y444,
        Sampling::Y422,
        Sampling::Y420,
        Sampling::Y422V,
        Sampling::Y411,
    ];
    for (i, s) in samplings.iter().enumerate() {
        assert_eq!(sampling_bits(*s), (i as u32) << 24);
    }
}

#[test]
fn selector_and_quantizer_vectors() {
    let mut f = Frame::new(8, 8, Sampling::Y420);
    assert_eq!(selectors(&f), Ok(0x303d4));
    f.components[2].quant = 3;
    assert_eq!(
        selectors(&f),
        Err(Error::Unsupported(Unsupported::Selectors))
    );
    f.components[1].quant = 3;
    assert_eq!(selectors(&f), Ok(0x303fc));
    f.components[0].id = 0;
    assert!(selectors(&f).is_err());
    let table = [[71; 64]; 2];
    assert_eq!(Quantization::Custom(&table).tables().unwrap(), table);
    assert!(Quantization::Custom(&[[0; 64]; 2]).tables().is_err());
    assert_eq!(Quantization::Quality(50).tables().unwrap(), jpeg::QUANT);
    assert_eq!(Quantization::Quality(100).tables().unwrap(), [[1; 64]; 2]);
    for q in [0, 101, 255] {
        assert!(Quantization::Quality(q).tables().is_err());
    }
}

#[test]
fn unaligned_decoder_requires_full_bursts() {
    let layout = Layout::new(segment(0x1011, 127), segment(0x3000, 32)).unwrap();
    let src = Stream::new(0, 126);
    assert!(Bursts::new(layout, Variant::Exynos8890, src, 0).is_err());
    assert_eq!(
        Bursts::new(layout, Variant::Exynos8890, src, 20),
        Ok(Bursts {
            base: 0x1025,
            count: 7
        })
    );
    assert!(Bursts::new(layout, Variant::Exynos7420, src, 20).is_err());
    assert!(Bursts::new(layout, Variant::Exynos8890, src, 126).is_err());
}

proptest! {
    #[test]
    fn every_active_row_fits(idx in 0usize..Format::ALL.len(),w in 8u16..=16368,h in 8u16..=16368,
        left in 0u16..80,top in 0u16..80,pad in any::<u8>()){
        let f=Format::ALL[idx];
        let (hs,vs)=f.alignment();
        let w=w-w%u16::from(hs);
        let h=h-h%u16::from(vs);
        let x=(left%(w-7))&!1;
        let y=(top%(h-7))&!1;
        let crop=Rect{left:x,top:y,width:w-x,height:h-y};
        let mut raw=Image::packed(f,w,h,0).unwrap();
        let mut end=0;
        for (i,p) in raw.planes[..f.planes()].iter_mut().enumerate(){
            p.stride+=u32::from(pad);
            p.offset=end;
            end+=p.stride*f.dimensions(w,h,i).unwrap().1;
        }
        let a=raw.addresses(crop,end).unwrap();
        for (i,v) in a[..f.planes()].iter().enumerate(){
            let step=v.row+v.skip;
            prop_assert_eq!(step,raw.planes[i].stride);
            prop_assert_eq!(v.initial+step*(v.rows-1)+v.row,v.span-u32::from(pad));
        }
        prop_assert!(raw.addresses(crop,end-1).is_err());
    }

    #[test]
    fn burst_formula(offset in 0u32..=1024,n in 1u32..65536,within in any::<u32>(),wide in any::<bool>()){
        let variant=if wide{Variant::Exynos7420}else{Variant::Exynos7870};
        let layout=Layout::new(segment(0x1000,0x20000),segment(0x40000,32)).unwrap();
        let s=Stream::new(offset,n);
        let sos=within%n;
        let b=Bursts::new(layout,variant,s,sos).unwrap();
        let bytes=variant.burst();
        prop_assert_eq!(b.base,0x1000+offset+sos);
        prop_assert_eq!(b.count,(n-sos+b.base%bytes).div_ceil(bytes));
    }

    #[test]
    fn capacity_covers_markers(w in any::<u16>(),h in any::<u16>(),r in any::<u16>(),quality in 1u8..=100){
        let mut f=Frame::new(w,h,Sampling::Y420);f.restart=r;
        let cap=capacity(&f);
        prop_assert_eq!(cap%64,0);
        prop_assert!((1024..1088).contains(&(cap-f.scan_bound())));
        let q=Quantization::Quality(quality).tables().unwrap();
        let t=jpeg::Tables::quality(quality).unwrap();
        prop_assert_eq!(t.quant,[Some(q[0]),Some(q[1]),None,None]);
    }
}
